//===- MemoryGraph.cpp - Memory-op view of a region for MLP ---------------===//
//
// See MemoryGraph.h and llvm/docs/AMDGPUMemoryGraphDesign.md.
//
//===----------------------------------------------------------------------===//

#include "MemoryGraph.h"

#include <utility>

#include "AMDGPU.h"
#include "GCNSubtarget.h"
#include "HwPipeClass.h"
#include "MlpTracker.h"
#include "SIInstrInfo.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleGraph.h"
#include "Utils/AMDGPUBaseInfo.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineMemOperand.h"
#include "llvm/Support/ErrorHandling.h"

namespace llvm::hierarchical_scheduler {

// Whether a FLAT op may touch global memory, and so counts in vmcnt.
// Local copy of SIInsertWaitcnts::mayAccessVMEMThroughFlat: an op with no
// memory info may touch anything, and only info saying LDS rules it out.
static bool MayTouchGlobalMemory(const MachineInstr &mi) {
  if (mi.memoperands_empty()) {
    return true;
  }
  for (const MachineMemOperand *memop : mi.memoperands()) {
    if (memop->getAddrSpace() != AMDGPUAS::LOCAL_ADDRESS) {
      return true;
    }
  }
  return false;
}

// Whether a FLAT op may touch LDS, and so counts in lgkmcnt.
// Local copy of SIInsertWaitcnts::mayAccessLDSThroughFlat.
static bool MayTouchLds(const MachineInstr &mi, const GCNSubtarget &st) {
  // Only FLAT ops whose instruction definition uses lgkmcnt can reach LDS.
  // global_* and scratch_* don't, so they never count in lgkmcnt.
  if (!SIInstrInfo::usesLGKM_CNT(mi)) {
    return false;
  }
  // In tgsplit mode a FLAT op can't reach LDS.
  if (st.isTgSplitEnabled()) {
    return false;
  }
  // No memory info: it may touch anything, LDS included.
  if (mi.memoperands_empty()) {
    return true;
  }
  // Info saying LDS, or the generic flat address space (which includes LDS).
  for (const MachineMemOperand *memop : mi.memoperands()) {
    unsigned address_space = memop->getAddrSpace();
    if (address_space == AMDGPUAS::LOCAL_ADDRESS ||
        address_space == AMDGPUAS::FLAT_ADDRESS) {
      return true;
    }
  }
  return false;
}

// SIInsertWaitcnts::updateByEvent records a counted operation against each
// register it defines, including implicit definitions. Use the same test to
// decide whether a later instruction can wait for the result.
static MemAccess AccessOf(const MachineInstr &mi) {
  for (const MachineOperand &operand : mi.operands()) {
    if (operand.isReg() && operand.isDef()) {
      return MemAccess::kLoad;
    }
  }
  return MemAccess::kStore;
}

// Mirrors SIInsertWaitcnts::updateEventWaitcntAfter, which decides which
// counters each instruction counts in: the same families, in the same order,
// with the same conditions. The comments below note where this differs.
// Branches of that function not handled here (s_sendmsg, exports, calls) are
// listed in the implementation plan's "Left out" table or don't occur in
// compute kernels.
std::optional<MemOpInfo> ClassifyMemOp(const MachineInstr &mi,
                                       const GCNSubtarget &st) {
  const SIInstrInfo &tii = *st.getInstrInfo();

  // DS: LDS and GDS ops (ds_read, ds_write, ds_add, ...). They count only in
  // lgkmcnt. GDS is told apart as the compiler does: an always-GDS opcode, or
  // the gds bit set. A DS op that doesn't use lgkmcnt matches none of the
  // compiler's other branches either, so it isn't counted.
  if (SIInstrInfo::isDS(mi)) {
    if (!SIInstrInfo::usesLGKM_CNT(mi)) {
      return std::nullopt;
    }
    const bool is_gds = tii.isAlwaysGDS(mi.getOpcode()) ||
                        tii.hasModifiersSet(mi, AMDGPU::OpName::gds);
    return MemOpInfo{AccessOf(mi), is_gds ? MemType::kGds : MemType::kLds,
                     /*counts_in_vmcnt=*/false, /*counts_in_lgkmcnt=*/true};
  }

  // FLAT encoding. The counters come from the two helpers above, exactly as
  // the compiler decides them. isFLAT is true for two kinds of instruction:
  //   - global_* and scratch_*: they share the FLAT instruction encoding, but
  //     can only touch global memory or scratch, never LDS, so the helpers give
  //     vmcnt only, like a buffer load. We label them vector ops;
  //     SIInsertWaitcnts::updateVMCntOnly also groups them with vector memory.
  //   - flat_*: may touch global memory or LDS, depending on its memory info.
  //     One that counts in both counters turns on cautious mode (design doc
  //     section 5.2).
  if (SIInstrInfo::isFLAT(mi)) {
    const MemType type =
        SIInstrInfo::isFLATGlobal(mi) || SIInstrInfo::isFLATScratch(mi)
            ? MemType::kVector
            : MemType::kFlat;
    return MemOpInfo{AccessOf(mi), type, MayTouchGlobalMemory(mi),
                     MayTouchLds(mi, st)};
  }

  // Vector memory other than FLAT: buffer and image ops (MUBUF, MTBUF, MIMG).
  // They count only in vmcnt. Buffer cache invalidates are excluded, as in the
  // compiler: they aren't loads or stores, and it doesn't count them.
  if (SIInstrInfo::isVMEM(mi) &&
      !AMDGPU::getMUBUFIsBufferInv(mi.getOpcode())) {
    return MemOpInfo{AccessOf(mi), MemType::kVector,
                     /*counts_in_vmcnt=*/true, /*counts_in_lgkmcnt=*/false};
  }

  // Scalar memory (s_load, s_buffer_load, ...). Counts only in lgkmcnt. This
  // family also includes s_memtime, a clock read that isn't a memory access;
  // we model it as a load because later code can wait for its result.
  if (SIInstrInfo::isSMRD(mi)) {
    return MemOpInfo{AccessOf(mi), MemType::kScalar,
                     /*counts_in_vmcnt=*/false, /*counts_in_lgkmcnt=*/true};
  }

  return std::nullopt;
}

bool LoadTypes::Includes(const MemoryNode &node) const {
  if (!node.IsLoad()) {
    return false;
  }

  switch (node.GetMemOpInfo()->type) {
    case MemType::kVector: {
      return vector;
    }
    case MemType::kFlat: {
      return flat;
    }
    case MemType::kScalar: {
      return scalar;
    }
    case MemType::kLds: {
      return lds;
    }
    case MemType::kGds: {
      return gds;
    }
  }
  llvm_unreachable("LoadTypes::Includes: unknown MemType");
}

MemoryNode &MemoryGraph::AddNode(MemoryNodeKind kind,
                                 const ScheduleNode *original_node,
                                 std::optional<MemOpInfo> mem_op_info,
                                 int llvm_latency) {
  if ((kind == MemoryNodeKind::kMemOp) != mem_op_info.has_value()) {
    report_fatal_error("MemoryGraph::AddNode: a node has MemOpInfo exactly "
                       "when its kind is kMemOp");
  }
  if (kind == MemoryNodeKind::kMemOp && llvm_latency <= 0) {
    report_fatal_error("MemoryGraph::AddNode: memory operations must have "
                       "positive latency");
  }

  // Nodes point at each other, so nodes_ must never move. It's reserved
  // before the first node is added; growing it here would break every pointer.
  if (nodes_.size() == nodes_.capacity()) {
    report_fatal_error("MemoryGraph::AddNode would reallocate nodes_; reserve "
                       "more space before adding nodes");
  }
  nodes_.emplace_back();
  MemoryNode &node = nodes_.back();
  node.id_ = static_cast<int>(nodes_.size()) - 1;
  node.kind_ = kind;
  node.original_node_ = original_node;
  node.mem_op_info_ = mem_op_info;
  node.llvm_latency_ = mem_op_info ? llvm_latency : 0;
  if (original_node != nullptr) {
    if (original_node->IsRealInstruction()) {
      node.original_instr_ = original_node->GetSUnit()->getInstr();
    }
    memory_node_by_graph_local_id_[original_node->GetGraphLocalId()] = &node;
  }
  return node;
}

void MemoryGraph::AddEdge(MemoryNode &from, MemoryNode &to,
                          bool waits_for_data) {
  from.successors_.push_back(MemoryEdge{&to, waits_for_data});
  to.predecessors_.push_back(MemoryEdge{&from, waits_for_data});
}

std::unique_ptr<MemoryGraph> MemoryGraph::BuildWithRoleClassifier(
    ScheduleGraph &original,
    function_ref<NodeRole(const ScheduleNode &)> role_classifier) {
  PrepareOriginalGraph(original);
  std::unique_ptr<MemoryGraph> graph(new MemoryGraph());
  // Each memory node stands for at most one original node, plus the sink.
  graph->nodes_.reserve(original.GetTopoOrder().size() + 1);
  graph->memory_node_by_graph_local_id_.resize(original.GetNumGraphLocalIds(),
                                               nullptr);
  graph->AddMemOpAndBarrierNodes(original, role_classifier);
  graph->AddUsers(original);
  graph->AddEdges(original);
  graph->AddSink();
  graph->ComputeTopologicalOrder();
  return graph;
}

void MemoryGraph::PrepareOriginalGraph(ScheduleGraph &original) {
  // Reachability relies on the topological order, so that comes first.
  if (!original.IsTopoSorted()) {
    original.ValidateAndComputeTopologicalOrder();
  }
  if (!original.HasReachability()) {
    original.ComputeTransitiveReductionAndReachability();
  }
}

void MemoryGraph::AddMemOpAndBarrierNodes(
    const ScheduleGraph &original,
    function_ref<NodeRole(const ScheduleNode &)> role_classifier) {
  for (const ScheduleNode *node : original.GetTopoOrder()) {
    const NodeRole role = role_classifier(*node);
    if (role.mem_op) {
      AddNode(MemoryNodeKind::kMemOp, node, role.mem_op, role.llvm_latency);
    } else if (role.is_barrier) {
      AddNode(MemoryNodeKind::kBarrier, node);
    }
  }
}

void MemoryGraph::AddUsers(const ScheduleGraph &original) {
  SmallVector<MemoryNode *> loads;
  for (MemoryNode &node : nodes_) {
    if (node.IsLoad()) {
      loads.push_back(&node);
    }
  }

  // A user reads a load's data through a kData edge in the original graph.
  // The original exit node isn't one: it stands for code after the region,
  // and the sink covers the region's end.
  const ScheduleNode *original_exit = original.GetExitNode();
  for (MemoryNode *load : loads) {
    for (const ScheduleEdge &edge : load->original_node_->Successors()) {
      if (!edge.IsDataEdge() || edge.node_ == original_exit) {
        continue;
      }
      const int id = edge.node_->GetGraphLocalId();
      MemoryNode *user = memory_node_by_graph_local_id_[id];
      if (!user) {
        user = &AddNode(MemoryNodeKind::kUserOnly, edge.node_);
      }
      // A user can read several registers from one load; list the load once.
      if (!is_contained(user->loads_used_, load)) {
        user->loads_used_.push_back(load);
      }
    }
  }
}

void MemoryGraph::AddEdges(const ScheduleGraph &original) {
  // The edge waits for data when the later node reads the earlier load's data
  // (design doc section 3).
  for (MemoryNode &from : nodes_) {
    for (MemoryNode &to : nodes_) {
      if (&from == &to ||
          !original.IsReachableInDag(from.original_node_, to.original_node_)) {
        continue;
      }
      const bool waits_for_data =
          from.IsLoad() && is_contained(to.loads_used_, &from);
      AddEdge(from, to, waits_for_data);
    }
  }
}

void MemoryGraph::AddSink() {
  // The sink follows every node and waits for every load, even if no other
  // instruction in the region uses its result.
  MemoryNode &sink = AddNode(MemoryNodeKind::kSink, nullptr);
  sink_ = &sink;
  for (MemoryNode &node : nodes_) {
    if (&node == &sink) {
      continue;
    }
    if (node.IsLoad()) {
      sink.loads_used_.push_back(&node);
    }
    AddEdge(node, sink, /*waits_for_data=*/node.IsLoad());
  }
}

void MemoryGraph::ComputeTopologicalOrder() {
  // Every edge A -> B exists because B is reachable from A in the original
  // graph, so ordering the nodes by their original nodes' topological order is
  // a valid order here too. The sink has no original node and goes last.
  topo_order_.clear();
  for (MemoryNode &node : nodes_) {
    topo_order_.push_back(&node);
  }
  llvm::sort(topo_order_, [](const MemoryNode *a, const MemoryNode *b) {
    if (a->original_node_ == nullptr || b->original_node_ == nullptr) {
      // Only the sink has no original node: a comes first iff b is the sink.
      return b->original_node_ == nullptr && a->original_node_ != nullptr;
    }
    return a->original_node_->GetTopoIndex() <
           b->original_node_->GetTopoIndex();
  });
  for (int index = 0; index < static_cast<int>(topo_order_.size()); ++index) {
    topo_order_[index]->topo_index_ = index;
  }
}

std::unique_ptr<MemoryGraph> MemoryGraph::Build(ScheduleGraph &original) {
  const GCNSubtarget &st = original.GetSubtarget();
  return BuildWithRoleClassifier(original, [&](const ScheduleNode &node) {
    NodeRole role;
    // The entry and exit nodes and subgraph proxies have no instruction, so
    // they play no role.
    if (!node.IsRealInstruction() || node.GetSUnit()->getInstr() == nullptr) {
      return role;
    }
    const MachineInstr &mi = *node.GetSUnit()->getInstr();
    const std::optional<MemOpInfo> info = ClassifyMemOp(mi, st);
    if (info) {
      role.mem_op = info;
      role.llvm_latency = LlvmLatencyOf(mi, *node.GetSUnit());
    } else if (IsWaveRendezvous(mi)) {
      role.is_barrier = true;
    }
    return role;
  });
}

const MemoryNode *
MemoryGraph::GetMemoryNode(const ScheduleNode *original_node) const {
  if (!original_node) {
    return nullptr;
  }
  const MemoryNode *node =
      GetMemoryNodeByGraphLocalId(original_node->GetGraphLocalId());
  if (node && node->GetOriginalNode() != original_node) {
    return nullptr;
  }
  return node;
}

const MemoryNode *
MemoryGraph::GetMemoryNodeByGraphLocalId(int graph_local_id) const {
  const int size = static_cast<int>(memory_node_by_graph_local_id_.size());
  if (graph_local_id < 0 || graph_local_id >= size) {
    return nullptr;
  }
  return memory_node_by_graph_local_id_[graph_local_id];
}

std::vector<const MemoryNode *>
MemoryGraph::OrderFromSchedule(ArrayRef<const ScheduleNode *> schedule) const {
  std::vector<const MemoryNode *> order;
  for (const ScheduleNode *original_node : schedule) {
    if (const MemoryNode *node = GetMemoryNode(original_node)) {
      order.push_back(node);
    }
  }
  // The sink stands for the end of the region, so it comes last.
  order.push_back(sink_);
  return order;
}

// The MLP of a set of memory op flights (MLP doc, section 2.3):
//
//   summed_load_flight_time: every flight's length, added up. Time when two
//     flights overlap counts twice.
//   any_load_in_flight_time: the time during which at least one flight is in
//     flight. Time when two flights overlap counts once.
//   mlp: summed / any, the average number of flights in flight while any is.
//
// Example: flights [0, 100), [50, 150) and [200, 300) add up to 300. At least
// one is in flight during [0, 150) and [200, 300), which is 150 + 100 = 250,
// so mlp is 300 / 250 = 1.2.
MlpMeasure MeasureMlp(std::vector<MemOpFlight> flights) {
  MlpMeasure measure;

  // Step 1: every flight's length, added up.
  for (const MemOpFlight &flight : flights) {
    measure.summed_load_flight_time += flight.stop_time - flight.start_time;
  }

  // Step 2: the time during which at least one flight is in flight.
  //
  // Sort the flights by start time, then sweep through them while keeping one
  // "stretch": a span of time in which some flight is always in flight. Each
  // flight either overlaps the current stretch, or starts after it stops.
  llvm::sort(flights, [](const MemOpFlight &a, const MemOpFlight &b) {
    return a.start_time < b.start_time;
  });

  bool have_stretch = false;  // false until the first flight
  int stretch_start_time = 0;
  int stretch_stop_time = 0;

  for (const MemOpFlight &flight : flights) {
    // The flight starts before the stretch stops, so it overlaps the stretch.
    // The stretch now lasts until the later of the two stop times.
    if (have_stretch && flight.start_time <= stretch_stop_time) {
      stretch_stop_time = std::max(stretch_stop_time, flight.stop_time);
      continue;
    }

    // The flight starts after the stretch stops, so between them nothing is
    // in flight. The stretch is finished: count its length, then start a new
    // stretch with this flight.
    if (have_stretch) {
      measure.any_load_in_flight_time += stretch_stop_time - stretch_start_time;
    }
    have_stretch = true;
    stretch_start_time = flight.start_time;
    stretch_stop_time = flight.stop_time;
  }

  // No later flight finishes the last stretch, so count it here.
  if (have_stretch) {
    measure.any_load_in_flight_time += stretch_stop_time - stretch_start_time;
  }

  // Step 3: the ratio. With nothing in flight there's nothing to overlap, so
  // mlp stays 0 rather than dividing by zero.
  if (measure.any_load_in_flight_time > 0) {
    measure.mlp = static_cast<float>(measure.summed_load_flight_time) /
                  measure.any_load_in_flight_time;
  }

  return measure;
}

IdealScore
MemoryGraph::ScoreIdeal(LatencySetting setting,
                        const LoadTypes &load_types) const {
  // The earliest time each node can run, indexed by node id. Filled in
  // topological order, so a node's predecessors are always done before it.
  std::vector<int> earliest_start_by_node_id(nodes_.size(), 0);

  // Each tracked load's flight: from its earliest start until its data is
  // back.
  std::vector<MemOpFlight> tracked_load_flights;

  for (const MemoryNode *node : topo_order_) {
    // A barrier waits for every memory op issued before it to finish, loads
    // and stores: the s_waitcnt 0 before s_barrier, which the walk's drain
    // models. Here that means the ops with an edge into the barrier, which
    // every order must issue before it. An op with no ordering to the
    // barrier, such as an invariant load, could issue after it instead, so
    // the barrier doesn't wait for it.
    const bool is_barrier = node->GetKind() == MemoryNodeKind::kBarrier;

    // A node can start once every predecessor allows it.
    int earliest_start = 0;
    for (const MemoryEdge &edge : node->Predecessors()) {
      const MemoryNode &predecessor = *edge.node;
      const int predecessor_start =
          earliest_start_by_node_id[predecessor.GetId()];

      // An ordering-only edge into a node that isn't a barrier only keeps the
      // node from starting before the predecessor. An edge that waits for
      // data, or any edge into a barrier, also waits for the predecessor to
      // finish. For a barrier, every predecessor's latency is added without
      // checking that it's a memory op: one that isn't, like a user, has
      // latency 0, so it adds nothing.
      int allowed_from = predecessor_start;
      if (edge.waits_for_data || is_barrier) {
        allowed_from += predecessor.GetLatency(setting);
      }

      earliest_start = std::max(earliest_start, allowed_from);
    }
    earliest_start_by_node_id[node->GetId()] = earliest_start;

    if (load_types.Includes(*node)) {
      tracked_load_flights.push_back(MemOpFlight{
          earliest_start, earliest_start + node->GetLatency(setting)});
    }
  }

  IdealScore score;

  // The sink waits for every load, tracked or not, so the earliest it can
  // start is when the last load's data is back.
  score.elapsed_time = earliest_start_by_node_id[sink_->GetId()];

  score.latency_based_mlp = MeasureMlp(std::move(tracked_load_flights));

  // Every node's earliest start, for callers that show it per op.
  score.earliest_start_by_node_id = std::move(earliest_start_by_node_id);
  return score;
}

MemoryTiers MemoryGraph::GetIdealTiers() const {
  return ComputeIdealTiers(/*load_types=*/nullptr);
}

MemoryTiers MemoryGraph::GetIdealTiers(const LoadTypes &load_types) const {
  return ComputeIdealTiers(&load_types);
}

static bool IsSelectedLoad(const MemoryNode &node,
                           const std::optional<LoadTypes> &load_types) {
  return load_types ? load_types->Includes(node) : node.IsLoad();
}

static bool WaitsForSelectedLoad(const MemoryNode &node,
                                 const std::optional<LoadTypes> &load_types) {
  // A barrier consumes no load results. Return true only if the graph
  // requires a selected load to precede it. Loads that can move across
  // the barrier are absent from its predecessor list.
  if (node.GetKind() == MemoryNodeKind::kBarrier) {
    for (const MemoryEdge &edge : node.Predecessors()) {
      if (IsSelectedLoad(*edge.node, load_types)) {
        return true;
      }
    }
    return false;
  }

  // Every direct user of a selected load must be in a later tier than
  // that load. This includes the sink, which AddSink makes a user of
  // every load.
  for (const MemoryNode *load : node.GetLoadsUsed()) {
    if (IsSelectedLoad(*load, load_types)) {
      return true;
    }
  }
  return false;
}

// Without a filter, every node gets a tier. With a filter, include the
// selected loads and every node that waits for at least one of them.
static bool ShouldAssignTier(const MemoryNode &node,
                             const std::optional<LoadTypes> &load_types) {
  return !load_types || IsSelectedLoad(node, load_types) ||
         WaitsForSelectedLoad(node, load_types);
}

MemoryTiers MemoryGraph::ComputeIdealTiers(const LoadTypes *load_types) const {
  MemoryTiers tiers;
  if (load_types) {
    tiers.load_types = *load_types;
  }
  tiers.tier_by_node_id.assign(nodes_.size(), MemoryTiers::kUntiered);
  for (const MemoryNode &node : nodes_) {
    if (ShouldAssignTier(node, tiers.load_types)) {
      tiers.tier_by_node_id[node.GetId()] = 0;
    }
  }
  PropagateTierConstraints(tiers);
  return tiers;
}

// The earliest tier allowed by this node's predecessors. Visit them first
// so their tiers already reflect any load we moved.
static int EarliestTier(const MemoryNode &node, const MemoryTiers &tiers) {
  const bool is_barrier = node.GetKind() == MemoryNodeKind::kBarrier;
  int tier = 0;
  for (const MemoryEdge &edge : node.Predecessors()) {
    const MemoryNode &predecessor = *edge.node;
    const int predecessor_tier = tiers.tier_by_node_id[predecessor.GetId()];
    // AddEdges connects every reachable pair. If A precedes B through
    // untiered instructions, B still has a direct edge from A.
    if (predecessor_tier == MemoryTiers::kUntiered) {
      continue;
    }

    // Even an ordering-only edge prevents this node from moving to an
    // earlier tier than its predecessor.
    tier = std::max(tier, predecessor_tier);

    // A barrier waits for the memory operations the graph requires to
    // precede it. Other instructions wait for loads whose results they use.
    const bool waits_for_predecessor =
        (edge.waits_for_data || is_barrier) &&
        predecessor.GetKind() == MemoryNodeKind::kMemOp;
    if (!waits_for_predecessor) {
      continue;
    }

    // With a filter, only waits for selected loads require a later tier.
    if (tiers.load_types && !tiers.load_types->Includes(predecessor)) {
      continue;
    }

    tier = std::max(tier, predecessor_tier + 1);
  }
  return tier;
}

void MemoryGraph::PropagateTierConstraints(MemoryTiers &tiers) const {
  for (const MemoryNode *node : topo_order_) {
    int &tier = tiers.tier_by_node_id[node->GetId()];
    if (tier != MemoryTiers::kUntiered) {
      tier = std::max(tier, EarliestTier(*node, tiers));
    }
  }
}

MemoryTiers MemoryGraph::ToMemoryTiers(const ScheduleTiers &tiers) const {
  MemoryTiers result;
  result.load_types = tiers.load_types;
  result.tier_by_node_id.assign(nodes_.size(), MemoryTiers::kUntiered);
  for (int tier = 0;
       tier < static_cast<int>(tiers.graph_local_ids_by_tier.size()); ++tier) {
    for (int id : tiers.graph_local_ids_by_tier[tier]) {
      const MemoryNode *node = GetMemoryNodeByGraphLocalId(id);
      if (!node) {
        report_fatal_error("MemoryGraph::ToMemoryTiers: unknown instruction");
      }
      int &assigned_tier = result.tier_by_node_id[node->GetId()];
      if (assigned_tier != MemoryTiers::kUntiered) {
        report_fatal_error("MemoryGraph::ToMemoryTiers: duplicate instruction");
      }
      assigned_tier = tier;
    }
  }

  for (const MemoryNode &node : nodes_) {
    if (&node == sink_) {
      continue;
    }
    const bool assigned =
        result.tier_by_node_id[node.GetId()] != MemoryTiers::kUntiered;
    const bool expected = ShouldAssignTier(node, tiers.load_types);
    if (expected && !assigned) {
      report_fatal_error("MemoryGraph::ToMemoryTiers: missing instruction");
    }
    if (!expected && assigned) {
      report_fatal_error("MemoryGraph::ToMemoryTiers: unexpected instruction");
    }
  }

  // ScheduleTiers omits the sink. Once all instructions have their tiers,
  // we can recover the sink's tier from the loads it waits for.
  if (ShouldAssignTier(*sink_, tiers.load_types)) {
    result.tier_by_node_id[sink_->GetId()] = EarliestTier(*sink_, result);
  }
  return result;
}

// Fails hard if `tiers` breaks a rule that the code using them relies on.
// Bit k of `tier_has_load` says whether tier k contains a selected load.
static void ValidateScheduleTiers(const ScheduleTiers &tiers,
                                  const BitVector &tier_has_load) {
  const int num_tiers = tiers.GetNumTiersIncludingEmpty();
  for (int tier = 0; tier < num_tiers; ++tier) {
    // An empty tier would shift later tiers without ordering anything. For
    // example, moving the last instruction out of a tier can shift a whole
    // chain one tier later without changing the order of any instructions.
    if (tiers.graph_local_ids_by_tier[tier].empty()) {
      report_fatal_error("ValidateScheduleTiers: tier " + Twine(tier) +
                         " of " + Twine(num_tiers) + " is empty");
    }

    // With a load selection, an instruction gets a tier after tier 0 only
    // because it, or something before it, waits for a selected load in the
    // tier before. Every tier except the last therefore needs a selected load.
    // A move breaks this if it takes the last selected load out of a tier.
    //
    // With no selection, stores get tiers too. A barrier that waits for a
    // store can start a new tier, so a tier may hold only stores.
    const bool has_load_selection = tiers.load_types.has_value();
    const bool is_last = tier == num_tiers - 1;
    if (has_load_selection && !is_last && !tier_has_load.test(tier)) {
      report_fatal_error("ValidateScheduleTiers: tier " + Twine(tier) +
                         " of " + Twine(num_tiers) +
                         " has no selected loads. Only the last tier can have "
                         "none");
    }
  }
}

ScheduleTiers MemoryGraph::ToScheduleTiers(const MemoryTiers &tiers) const {
  if (tiers.tier_by_node_id.size() != nodes_.size()) {
    report_fatal_error("MemoryGraph::ToScheduleTiers: the tiers must have one "
                       "entry per node of this graph");
  }

  ScheduleTiers result;
  result.load_types = tiers.load_types;
  result.roles_by_graph_local_id.resize(memory_node_by_graph_local_id_.size());
  BitVector load_tiers;
  for (const MemoryNode &node : nodes_) {
    // The sink has no instruction, so there's nothing to order.
    if (node.GetKind() == MemoryNodeKind::kSink) {
      continue;
    }

    const int id = node.GetOriginalNode()->GetGraphLocalId();
    ScheduleTiers::NodeRoles &roles = result.roles_by_graph_local_id[id];
    roles.is_selected_load = IsSelectedLoad(node, tiers.load_types);
    roles.waits_for_selected_load =
        WaitsForSelectedLoad(node, tiers.load_types);
    roles.is_barrier = node.GetKind() == MemoryNodeKind::kBarrier;

    const int tier = tiers.tier_by_node_id[node.GetId()];
    if (tier == MemoryTiers::kUntiered) {
      continue;
    }

    // Grow the list of tiers as higher tier numbers show up.
    if (tier >= static_cast<int>(result.graph_local_ids_by_tier.size())) {
      result.graph_local_ids_by_tier.resize(tier + 1);
      load_tiers.resize(tier + 1);
    }

    result.graph_local_ids_by_tier[tier].push_back(id);
    if (roles.is_selected_load) {
      load_tiers.set(tier);
    }
  }

  result.num_load_tiers = static_cast<int>(load_tiers.count());
  ValidateScheduleTiers(result, load_tiers);
  return result;
}

ScheduleTiers MemoryGraph::GetIdealTiersInOriginalGraph() const {
  return ToScheduleTiers(GetIdealTiers());
}

ScheduleTiers
MemoryGraph::GetIdealScheduleTiers(const LoadTypes &load_types) const {
  return ToScheduleTiers(GetIdealTiers(load_types));
}

MemoryTiers MemoryGraph::MoveLoadToTier(MemoryTiers tiers,
                                        const MemoryNode &load,
                                        int target_tier) const {
  if (!IsSelectedLoad(load, tiers.load_types)) {
    report_fatal_error("MemoryGraph::MoveLoadToTier: expected a selected load");
  }
  int &tier = tiers.tier_by_node_id[load.GetId()];
  if (target_tier <= tier) {
    report_fatal_error("MemoryGraph::MoveLoadToTier: target must be later "
                       "than the load's current tier");
  }
  tier = target_tier;
  PropagateTierConstraints(tiers);
  return tiers;
}

ScheduleTiers MemoryGraph::BumpLoadToNextTier(const ScheduleTiers &current,
                                              const ScheduleNode &load) const {
  // The scheduler may pass a load from a clone of the original ScheduleGraph.
  // Both copies of the load have the same graph-local ID.
  const MemoryNode *memory_load =
      GetMemoryNodeByGraphLocalId(load.GetGraphLocalId());
  if (!memory_load) {
    report_fatal_error("MemoryGraph::BumpLoadToNextTier: instruction missing "
                       "from the memory graph");
  }

  MemoryTiers tiers = ToMemoryTiers(current);
  const int target_tier = tiers.tier_by_node_id[memory_load->GetId()] + 1;
  const MemoryTiers moved =
      MoveLoadToTier(std::move(tiers), *memory_load, target_tier);
  return ToScheduleTiers(moved);
}

ScheduleTiers
MemoryGraph::GetTiersOfOrder(ArrayRef<const ScheduleNode *> order,
                             const LoadTypes &load_types) const {
  MemoryTiers tiers;
  tiers.load_types = load_types;
  tiers.tier_by_node_id.assign(nodes_.size(), MemoryTiers::kUntiered);

  // The order never returns to an earlier tier, so each node is in the current
  // tier unless it has to wait for a load there.
  int current_tier = 0;
  for (const MemoryNode *node : OrderFromSchedule(order)) {
    if (ShouldAssignTier(*node, tiers.load_types)) {
      current_tier = std::max(current_tier, EarliestTier(*node, tiers));
      tiers.tier_by_node_id[node->GetId()] = current_tier;
    }
  }
  return ToScheduleTiers(tiers);
}

// For example, merge tiers 0 and 1 of these four instructions:
//
//                     current   after step 1   after step 2
//   load A               0           0              0
//   load C               1           0              0
//   add (uses A)         1           0              1
//   multiply (uses C)    2           1              1
//
// Step 1 moves everything after tier 0 one tier earlier. That brings C into
// tier 0, where it can overlap A. It also brings in the add, which can't be
// there because it waits for A. Step 2 puts the add back in tier 1. The loads
// were in two tiers and are now in one, so the merge worked.
//
// Step 2 can push back loads too. If C used A's result as its address, it would
// return to tier 1. The loads would still be in two tiers, so the merge failed.
//
// A merge can work even if one of its loads is pushed back. Suppose tier 1
// also has a load D that uses A's result, and tier 2 has a load E that uses
// C's. Then D returns to tier 1, but E moves from tier 2 to tier 1 and can
// overlap D. The loads were in three tiers and are now in two.
std::optional<ScheduleTiers>
MemoryGraph::GetMergedTiers(const ScheduleTiers &current, int tier) const {
  // ScheduleTiers lists the instructions in each tier. MemoryTiers has a tier
  // number for each node instead, which is easier to change.
  MemoryTiers tiers = ToMemoryTiers(current);

  // Step 1: move every node after `tier` one tier earlier. The next tier joins
  // `tier`, and the tiers after it close the gap in the numbering. Nodes
  // without a tier have a negative number, so they don't change.
  for (int &node_tier : tiers.tier_by_node_id) {
    if (node_tier > tier) {
      node_tier = node_tier - 1;
    }
  }

  // Step 2: step 1 ignored dependencies, so some nodes may now share a tier
  // with a load they have to wait for. Move those, and whatever depends on
  // them, as many tiers later as they need.
  PropagateTierConstraints(tiers);

  // The merge is only useful if the loads are now in fewer tiers.
  ScheduleTiers merged = ToScheduleTiers(tiers);
  if (merged.GetNumLoadTiers() >= current.GetNumLoadTiers()) {
    return std::nullopt;
  }
  return merged;
}

// Fails hard unless `order` holds every node of `graph` once, each after its
// predecessors. The sink comes after every other node, so this also puts it
// last.
static void ValidateOrder(const MemoryGraph &graph,
                          ArrayRef<const MemoryNode *> order) {
  const ArrayRef<MemoryNode *> topo_order = graph.GetTopoOrder();
  if (order.size() != topo_order.size()) {
    report_fatal_error("MemoryGraph::ScoreOrder: the order must hold every "
                       "node once");
  }

  // Whether each node has come up in the order yet, indexed by topo index.
  std::vector<bool> placed_by_topo_index(topo_order.size(), false);

  for (const MemoryNode *node : order) {
    // The node must be one of this graph's, and come up only once. With the
    // size check above, that means every node comes up.
    const int topo_index = node->GetTopoIndex();
    if (topo_index < 0 || topo_index >= static_cast<int>(topo_order.size()) ||
        topo_order[topo_index] != node) {
      report_fatal_error("MemoryGraph::ScoreOrder: the order holds a node "
                         "from another graph");
    }
    if (placed_by_topo_index[topo_index]) {
      report_fatal_error("MemoryGraph::ScoreOrder: the order holds a node "
                         "twice");
    }

    // Every predecessor must come before it.
    for (const MemoryEdge &edge : node->Predecessors()) {
      if (!placed_by_topo_index[edge.node->GetTopoIndex()]) {
        report_fatal_error("MemoryGraph::ScoreOrder: the order puts a node "
                           "before one of its predecessors");
      }
    }

    placed_by_topo_index[topo_index] = true;
  }
}

OrderScore
MemoryGraph::ScoreOrder(ArrayRef<const MemoryNode *> order,
                        LatencySetting setting,
                        const LoadTypes &load_types,
                        std::vector<WalkStep> *steps) const {
  // The tracker doesn't check that each node comes after its predecessors,
  // so the whole order is checked here first.
  ValidateOrder(*this, order);

  MlpTracker tracker(this, setting, load_types);
  for (const MemoryNode *node : order) {
    tracker.Schedule(node);
  }

  if (steps != nullptr) {
    const ArrayRef<WalkStep> tracker_steps = tracker.GetSteps();
    steps->assign(tracker_steps.begin(), tracker_steps.end());
  }
  return tracker.GetScore();
}

OrderScore
MemoryGraph::ScoreSchedule(ArrayRef<const ScheduleNode *> schedule,
                           LatencySetting setting,
                           const LoadTypes &load_types,
                           std::vector<WalkStep> *steps) const {
  return ScoreOrder(OrderFromSchedule(schedule), setting, load_types, steps);
}

} // namespace llvm::hierarchical_scheduler
