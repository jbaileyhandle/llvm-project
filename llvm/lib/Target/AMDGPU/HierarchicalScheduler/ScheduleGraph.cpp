//===- ScheduleGraph.cpp - Hierarchical scheduling graph ------------------===//
//
// Implementation of ScheduleGraph and ScheduleNode.
//
//===----------------------------------------------------------------------===//

#include "ScheduleGraph.h"

#include <algorithm>
#include <queue>

#include "DominatorTree.h"
#include "GCNRegPressure.h"
#include "GCNSubtarget.h"
#include "HierarchicalConfig.h"
#include "MemoryGraph.h"
#include "NodeRegInfo.h"
#include "RegionInfo.h"
#include "RegisterOccupancyModel.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "SubgraphInfo.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/ADT/Twine.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/MC/MCSchedule.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

// Process-unique id counter shared by ScheduleNode, ScheduleGraph, and
// SubgraphInfo (declared in ScheduleGraph.h). Not atomic: codegen runs
// single-threaded per function here.
int64_t llvm::hierarchical_scheduler::GetAndIncrementScheduleId() {
  static int64_t next_id = 0;
  return next_id++;
}

namespace {

/// Map an SDep edge to our ScheduleEdge::Kind. Preserves the full
/// distinction between SDep::Kind and SDep::OrderKind so no information
/// is lost.
///
/// SDep::Kind has four values: Data, Anti, Output, Order.
/// When Kind == Order, SDep::OrderKind further distinguishes:
///   Barrier, MayAliasMem, MustAliasMem, Artificial, Weak, Cluster.
/// We map each combination to a unique ScheduleEdge::Kind.
ScheduleEdge::Kind MapSDepToEdgeKind(const SDep &dep) {
  switch (dep.getKind()) {
  case SDep::Data:
    return ScheduleEdge::kData;
  case SDep::Anti:
    return ScheduleEdge::kAnti;
  case SDep::Output:
    return ScheduleEdge::kOutput;
  case SDep::Order:
    // Order edges have a sub-kind (OrderKind). SDep doesn't expose
    // OrderKind directly, so we use the query methods. We check Cluster
    // before Weak because isWeak() returns true for both Weak and Cluster
    // (it checks OrdKind >= Weak, and Cluster comes after Weak in the
    // enum). Every OrderKind has an explicit check; if none match, we hit
    // llvm_unreachable.
    if (dep.isCluster()) {
      return ScheduleEdge::kCluster;
    }
    if (dep.isWeak()) {
      return ScheduleEdge::kWeak;
    }
    if (dep.isBarrier()) {
      return ScheduleEdge::kBarrier;
    }
    if (dep.isMustAlias()) {
      return ScheduleEdge::kMustAliasMem;
    }
    if (dep.isArtificial()) {
      return ScheduleEdge::kArtificial;
    }
    if (dep.isNormalMemory()) {
      return ScheduleEdge::kMayAliasMem;
    }
    llvm_unreachable("Unknown SDep::OrderKind");
  }
  llvm_unreachable("Unknown SDep::Kind");
}

// Verify a structural invariant of the graph: under the given edge
// filter, exactly one node has no predecessors (the source) and
// exactly one has no successors (the sink). Downstream consumers
// (e.g., GetCriticalPathLength reading topo_order_[0] as the unique
// source) rely on this for the strong-edge interpretation; checking
// the include-weak interpretation too catches accidental disconnection
// or stray weak-only ends. report_fatal_error if violated.
void CheckSingleSourceSingleSink(const ScheduleGraph &graph,
                                 bool include_weak_edges) {
  int source_count = 0;
  int sink_count = 0;
  for (const ScheduleNode &node : graph.Nodes()) {
    bool has_pred = false;
    for (const ScheduleEdge &pred : node.Predecessors()) {
      if (include_weak_edges || pred.IsStrongEdge()) {
        has_pred = true;
        break;
      }
    }
    if (!has_pred) {
      ++source_count;
    }
    bool has_succ = false;
    for (const ScheduleEdge &succ : node.Successors()) {
      if (include_weak_edges || !succ.IsWeakEdge()) {
        has_succ = true;
        break;
      }
    }
    if (!has_succ) {
      ++sink_count;
    }
  }
  if (source_count == 1 && sink_count == 1) {
    return;
  }
  std::string msg =
      graph.ToString() +
      ": expected exactly one source and one sink (include_weak_edges=" +
      (include_weak_edges ? "true" : "false") + "), got " +
      std::to_string(source_count) + " sources and " +
      std::to_string(sink_count) + " sinks";
  report_fatal_error(llvm::StringRef(msg));
}

} // anonymous namespace

// --- ScheduleNode ---

ScheduleNode::ScheduleNode(SUnit *su, ScheduleGraph *top_level_graph)
    : id_(GetAndIncrementScheduleId()),
      graph_local_id_(top_level_graph->GetAndIncrementGraphLocalId()),
      content_(su) {
  ExtractRegInfo();
}

ScheduleNode::ScheduleNode(SUnit *su, std::string debug_name,
                           ScheduleGraph *top_level_graph)
    : id_(GetAndIncrementScheduleId()),
      graph_local_id_(top_level_graph->GetAndIncrementGraphLocalId()),
      content_(su), debug_name_(std::move(debug_name)) {
  ExtractRegInfo();
}

ScheduleNode::ScheduleNode(SubgraphInfo *info,
                           ScheduleGraph *top_level_graph)
    : id_(GetAndIncrementScheduleId()),
      graph_local_id_(top_level_graph->GetAndIncrementGraphLocalId()),
      content_(info) {}

SubgraphInfo *ScheduleNode::GetSubgraphInfo() const {
  if (!IsSubgraphProxy()) {
    report_fatal_error(
        "GetSubgraphInfo called on scheduling-unit node " +
        Twine(id_));
  }
  // Both start and end proxies carry the same raw back-reference.
  return std::get<SubgraphInfo *>(content_);
}

void ScheduleNode::ExtractRegInfo() {
  if (!IsSchedulingUnit()) {
    return;
  }
  SUnit *su = GetSUnit();
  if (!su || !su->getInstr()) {
    return;
  }
  for (const MachineOperand &mo : su->getInstr()->operands()) {
    if (!mo.isReg() || !mo.getReg().isVirtual()) {
      continue;
    }
    // Full lane mask as default — the GCNRegisterTracker computes
    // accurate lane masks directly from the MachineInstr operands,
    // so these are only used by the old RegisterTracker.
    if (mo.isDef()) {
      reg_defs_.push_back({mo.getReg(), LaneBitmask::getAll()});
    } else if (mo.isUse() && !mo.isUndef()) {
      reg_uses_.push_back({mo.getReg(), LaneBitmask::getAll()});
    }
  }
}

std::string ScheduleNode::ToString() const {
  std::string result = "[" + std::to_string(id_);

  if (IsSubgraphProxy()) {
    SubgraphInfo *info = GetSubgraphInfo();
    const char *kind = IsSubgraphStartProxy() ? "start" : "end";
    result += ":proxy_" + std::string(kind) + "(" + info->debug_name +
              "," + std::to_string(info->members.size()) + ")]";
    return result;
  }

  if (!debug_name_.empty()) {
    result += ":" + debug_name_ + "]";
    return result;
  }

  SUnit *su = std::get<SUnit *>(content_);
  if (su && su->getInstr()) {
    std::string mi_str;
    raw_string_ostream os(mi_str);
    // IsStandalone=true: print without context (self-contained).
    // SkipOpers=false: include all operands.
    // SkipDebugLoc=true: omit source location noise.
    // AddNewLine=false: no trailing newline.
    su->getInstr()->print(os, /*IsStandalone=*/true, /*SkipOpers=*/false,
                          /*SkipDebugLoc=*/true, /*AddNewLine=*/false);
    // Trim leading whitespace from MachineInstr::print output.
    size_t start = mi_str.find_first_not_of(" \t\n");
    if (start != std::string::npos) {
      mi_str = mi_str.substr(start);
    }
    result += "] " + mi_str;
    return result;
  }

  result += "]";
  return result;
}

// --- ScheduleGraph ---

ScheduleGraph::ScheduleGraph(
    const MachineFunction *mf,
    const RegisterOccupancyModel *register_occupancy_model)
    : mf_(mf), register_occupancy_model_(register_occupancy_model),
      id_(GetAndIncrementScheduleId()),
      graph_local_id_(GetAndIncrementGraphLocalId()) {
  if ((mf_ == nullptr) != (register_occupancy_model_ == nullptr)) {
    report_fatal_error("ScheduleGraph requires both a machine function and "
                       "a register occupancy model or neither");
  }
}

ScheduleGraph::~ScheduleGraph() = default;

const MachineFunction &ScheduleGraph::GetMachineFunction() const {
  if (mf_ == nullptr) {
    report_fatal_error("ScheduleGraph::GetMachineFunction: the graph was "
                       "built without a machine function. Pass &mf to the "
                       "test graph factory.");
  }
  return *mf_;
}

const GCNSubtarget &ScheduleGraph::GetSubtarget() const {
  return GetMachineFunction().getSubtarget<GCNSubtarget>();
}

const RegisterOccupancyModel &ScheduleGraph::GetRegisterOccupancyModel() const {
  if (register_occupancy_model_ == nullptr) {
    report_fatal_error("ScheduleGraph::GetRegisterOccupancyModel: the graph "
                       "was built without a machine function. Pass &mf to "
                       "the test graph factory.");
  }
  return *register_occupancy_model_;
}

// std::unique_ptr's default constructor value-initializes the stored
// pointer to nullptr (C++ standard guarantee, [unique.ptr.single.ctor]),
// so node_reg_info_table_ is null until SetNodeRegInfoTable installs
// one. The null check below catches the "factory forgot to install"
// bug at first read rather than crashing on the dereference.
const NodeRegInfoTable &ScheduleGraph::GetNodeRegInfoTable() const {
  if (node_reg_info_table_ == nullptr) {
    report_fatal_error("ScheduleGraph::GetNodeRegInfoTable: table "
                       "not yet installed by the graph factory");
  }
  return *node_reg_info_table_;
}

void ScheduleGraph::SetNodeRegInfoTable(NodeRegInfoTable table) {
  node_reg_info_table_ =
      std::make_unique<NodeRegInfoTable>(std::move(table));
}

std::string ScheduleGraph::ToString() const {
  return "graph[" + std::to_string(id_) + "](" +
         std::to_string(Size()) + " nodes)";
}

ScheduleNode &ScheduleGraph::GetNodeByGraphLocalId(int graph_local_id) {
  // The graph itself takes ID 0, and each node takes the next ID when it's
  // added to the end of nodes_. So the node with ID k is at position k - 1.
  // This holds as long as nodes are never removed or reordered, and graphs
  // don't share one numbering through top_level_.
  const int position = graph_local_id - 1;
  if (position < 0 || position >= Size()) {
    report_fatal_error("ScheduleGraph::GetNodeByGraphLocalId: ID " +
                       Twine(graph_local_id) +
                       " is out of range. This graph's nodes should have IDs "
                       "1 to " +
                       Twine(Size()));
  }

  ScheduleNode &node = nodes_[position];
  if (node.GetGraphLocalId() != graph_local_id) {
    report_fatal_error("ScheduleGraph::GetNodeByGraphLocalId: expected ID " +
                       Twine(graph_local_id) + " at position " +
                       Twine(position) + " but found ID " +
                       Twine(node.GetGraphLocalId()) +
                       ". Were nodes removed or reordered, or do graphs now "
                       "share IDs?");
  }
  return node;
}

const ScheduleNode &ScheduleGraph::GetNodeByDebugName(StringRef name) const {
  const ScheduleNode *match = nullptr;
  for (const ScheduleNode &node : nodes_) {
    if (node.GetDebugName() != name) {
      continue;
    }
    if (match) {
      report_fatal_error("GetNodeByDebugName: multiple nodes named '" + name +
                         "'");
    }
    match = &node;
  }
  if (!match) {
    report_fatal_error("GetNodeByDebugName: no node named '" + name + "'");
  }
  return *match;
}

int ScheduleGraph::NumSchedulingUnits() const {
  if (!cached_num_scheduling_units_.has_value()) {
    cached_num_scheduling_units_ =
        static_cast<int>(llvm::count_if(nodes_, [](const ScheduleNode &n) {
          return n.IsSchedulingUnit();
        }));
  }
  return *cached_num_scheduling_units_;
}

int ScheduleGraph::NumRealInstructions() const {
  return static_cast<int>(llvm::count_if(
      nodes_, [](const ScheduleNode &n) { return n.IsRealInstruction(); }));
}

namespace {

/// Precondition for installing subgraphs (run by registerSubgraphs, so
/// it guards both InsertSubgraphProxies and InstallSubgraphsFlat): every
/// member of every SubgraphInfo is a scheduling unit. Nested subgraphs
/// are deferred to a future phase; until then a subgraph proxy appearing
/// as a member is treated as a malformed input.
void CheckNoNestedMembers(
    ArrayRef<std::unique_ptr<SubgraphInfo>> infos) {
  for (const auto &info : infos) {
    for (ScheduleNode *m : info->members) {
      if (!m->IsSchedulingUnit()) {
        report_fatal_error(
            "registerSubgraphs: SubgraphInfo \"" +
            Twine(info->debug_name) +
            "\" has a member that is itself a subgraph proxy "
            "(node " +
            Twine(m->GetId()) +
            "); nested subgraphs are not yet supported");
      }
    }
  }
}

/// Precondition for installing subgraphs (run by registerSubgraphs, so
/// it guards both installs): each node appears as a member of at most
/// one SubgraphInfo.
void CheckMembersDisjoint(
    ArrayRef<std::unique_ptr<SubgraphInfo>> infos) {
  SmallPtrSet<ScheduleNode *, 32> seen;
  for (const auto &info : infos) {
    for (ScheduleNode *m : info->members) {
      if (!seen.insert(m).second) {
        report_fatal_error(
            "registerSubgraphs: node " + Twine(m->GetId()) +
            " appears as a member of more than one SubgraphInfo");
      }
    }
  }
}

} // anonymous namespace

// Mutation step for one SubgraphInfo: emplace BOTH its start and
// end proxy nodes (each holds a raw back-pointer to `info`, which is
// owned by subgraph_infos_), set parent_subgraph_proxy on members and
// on the end proxy itself,
// and add four families of kSubgraphOrderEdge artificials:
//   - ext_predecessor → start_proxy  (gates start on external preds)
//   - start_proxy → member           (gates members on start being scheduled)
//   - member → end_proxy             (gates end on every member being scheduled)
//   - end_proxy → ext_successor      (gates external succs on subgraph exit)
//
// Original member↔external real edges are NOT touched — they keep
// their data latencies for the length tracker. The artificials are
// purely additive.
//
// Member function (rather than anonymous-namespace helper) because
// EmplaceNode is private — only ScheduleGraph members can call it.
//
// Note on parent_subgraph_proxy assignment under the flat (two-level)
// shape:
//   - start_proxy's own parent_subgraph_proxy_ stays at default
//     nullptr — every subgraph is top-level under flat Phase 2,
//     so the start proxy lives in the base scope.
//   - end_proxy's parent_subgraph_proxy_ is set to start_proxy so
//     the end proxy lives INSIDE the subgraph scope (it gets
//     released into that scope and is the node whose Schedule call
//     pops the scope).
// When nesting lands in a future phase, the enclosing subgraph's
// InsertSubgraphProxies pass will overwrite the start proxy's
// parent_subgraph_proxy if the start proxy appears as one of its
// members. The flat case never produces that situation
// (CheckNoNestedMembers rules it out).
void ScheduleGraph::EmplaceProxyAndWireEdges(SubgraphInfo *info) {
  // `info` is already owned by subgraph_infos_; both proxies hold a raw
  // back-reference to it (the object stays at a stable heap address).
  ScheduleNode &start_proxy = EmplaceNode(info, this);
  info->subgraph_proxy = &start_proxy;
  for (ScheduleNode *m : info->members) {
    m->SetParentSubgraphProxy(&start_proxy);
  }
  for (ScheduleNode *p : info->ext_predecessors) {
    AddEdge(p, &start_proxy, ScheduleEdge::kSubgraphOrderEdge,
            /*latency=*/0);
  }
  for (ScheduleNode *m : info->members) {
    AddEdge(&start_proxy, m, ScheduleEdge::kSubgraphOrderEdge,
            /*latency=*/0);
  }

  // End proxy: takes a raw SubgraphInfo* (ownership stays with the
  // start proxy). Lives inside the subgraph scope, so its
  // parent_subgraph_proxy is the start proxy.
  ScheduleNode &end_proxy = EmplaceNode(info, this);
  info->end_proxy = &end_proxy;
  end_proxy.SetParentSubgraphProxy(&start_proxy);
  for (ScheduleNode *m : info->members) {
    AddEdge(m, &end_proxy, ScheduleEdge::kSubgraphOrderEdge,
            /*latency=*/0);
  }
  for (ScheduleNode *s : info->ext_successors) {
    AddEdge(&end_proxy, s, ScheduleEdge::kSubgraphOrderEdge,
            /*latency=*/0);
  }
}

SmallVector<SubgraphInfo *> ScheduleGraph::registerSubgraphs(
    std::vector<std::unique_ptr<SubgraphInfo>> infos) {
  // Preconditions, shared by both installs and independent of proxies:
  // members are scheduling units, not nested subgraphs
  // (CheckNoNestedMembers), and disjoint across subgraphs
  // (CheckMembersDisjoint).
  CheckNoNestedMembers(infos);
  CheckMembersDisjoint(infos);

  subgraph_infos_.reserve(subgraph_infos_.size() + infos.size());
  SmallVector<SubgraphInfo *> added;
  added.reserve(infos.size());
  for (auto &info_ptr : infos) {
    // The subgraph_infos_ vector owns the info; everything else (proxies,
    // members' parent pointers) back-references it by raw pointer, which
    // stays valid for the graph's lifetime.
    added.push_back(info_ptr.get());
    subgraph_infos_.push_back(std::move(info_ptr));
  }

  // Sort by member count descending so consumers (telemetry, debug
  // dumps) see the largest subgraphs first. The returned raw pointers
  // stay valid across the sort — the SubgraphInfo objects don't move.
  std::sort(subgraph_infos_.begin(), subgraph_infos_.end(),
            [](const std::unique_ptr<SubgraphInfo> &a,
               const std::unique_ptr<SubgraphInfo> &b) {
              return a->members.size() > b->members.size();
            });
  return added;
}

void ScheduleGraph::InsertSubgraphProxies(
    std::vector<std::unique_ptr<SubgraphInfo>> infos) {
  if (infos.empty()) {
    return;
  }

  // Register the subgraphs (ownership + preconditions; see
  // registerSubgraphs), then emplace a start/end proxy pair per
  // newly-added subgraph.
  SmallVector<SubgraphInfo *> added = registerSubgraphs(std::move(infos));
  for (SubgraphInfo *info : added) {
    EmplaceProxyAndWireEdges(info);
  }

  // Keep the per-node register-info table aligned with the new graph
  // size: the proxies just emplaced have graph_local_ids past the
  // original table bounds. New entries are default-constructed (no
  // defs, no uses) — proxies have no register effect.
  if (node_reg_info_table_) {
    node_reg_info_table_->EnsureSize(GetNumGraphLocalIds());
  }

  // Proxies added nodes + edges; re-derive topo order and critical
  // paths. The topo recompute also re-runs cycle detection, our
  // re-entrancy catch for the just-inserted subgraphs.
  ValidateAndComputeTopologicalOrder();
  ComputeCriticalPaths();
}

void ScheduleGraph::InstallSubgraphsFlat(
    std::vector<std::unique_ptr<SubgraphInfo>> infos) {
  if (infos.empty()) {
    return;
  }
  // Register the subgraphs (ownership + preconditions, see
  // registerSubgraphs) without emplacing proxies. Members stay ordinary
  // nodes, so the graph's nodes and edges are unchanged — no
  // topo/critical-path recompute is needed here. The chosen interiors
  // are locked later by AddSubgraphOrderEdges (which does its own
  // re-derive). Interleaving mode; see §8 of
  // AMDGPUSubgraphSchedulingDesign.md.
  registerSubgraphs(std::move(infos));
}

void ScheduleGraph::AddSubgraphOrderEdges() {
  for (const std::unique_ptr<SubgraphInfo> &info_ptr : subgraph_infos_) {
    SubgraphInfo *info = info_ptr.get();
    // A subgraph with no recorded schedule is left free — its members
    // keep whatever ordering freedom the real edges allow.
    if (!info->schedule_result.has_value()) {
      continue;
    }
    ArrayRef<ScheduleNode *> order = info->schedule_result->order;
    assert(order.size() == info->members.size() &&
           "AddSubgraphOrderEdges: schedule_result.order must list "
           "all subgraph members");
    // Chain consecutive members. Each kSubgraphOrderEdge is the last
    // of order[i+1]'s predecessors to be satisfied (a valid topo
    // order places every other predecessor in order[0..i]), so
    // ReleaseSuccessors releases order[i+1] exactly when order[i] is
    // scheduled — one member ready at a time, in the chosen order.
    for (int i = 0; i + 1 < static_cast<int>(order.size()); ++i) {
      AddEdge(order[i], order[i + 1], ScheduleEdge::kSubgraphOrderEdge,
              /*latency=*/0);
    }
  }

  // AddEdge invalidated the topo order and critical paths; re-derive
  // them so the graph is queryable for the proxied-graph search. The
  // topo recompute also re-runs cycle detection: a recorded order
  // that contradicts the real edges surfaces here as a graph cycle.
  // Both calls are cache-aware — a no-op when no edge was added.
  ValidateAndComputeTopologicalOrder();
  ComputeCriticalPaths();
}

void ScheduleGraph::PrintSubgraphInfos(raw_ostream &os,
                                       StringRef indent) const {
  int total_members_covered = 0;
  for (const std::unique_ptr<SubgraphInfo> &info : subgraph_infos_) {
    total_members_covered += static_cast<int>(info->members.size());
  }
  os << indent << "subgraphs: count=" << subgraph_infos_.size()
     << " covered=" << total_members_covered
     << "/" << NumSchedulingUnits() << "\n";
  for (size_t i = 0; i < subgraph_infos_.size(); ++i) {
    const SubgraphInfo *info = subgraph_infos_[i].get();
    os << indent << "\t[" << i << "] members=" << info->members.size()
       << " name=" << info->debug_name << "\n";
  }
}

// Kahn's algorithm: iteratively remove nodes with no unmet predecessors.
void ScheduleGraph::ValidateAndComputeTopologicalOrder(
    bool include_weak_edges) {
  // Cache-aware: skip if a current order exists AND it was computed
  // with the same include_weak_edges mode. Cleared by any graph
  // mutation via InvalidateDerivedData.
  if (IsTopoSorted() &&
      topo_order_include_weak_edges_ == include_weak_edges) {
    return;
  }
  ComputeTopologicalOrder(include_weak_edges);
  topo_order_include_weak_edges_ = include_weak_edges;
  CheckSingleSourceSingleSink(*this, /*include_weak_edges=*/false);
  CheckSingleSourceSingleSink(*this, /*include_weak_edges=*/true);
}

// Produces a forward topological order (sources first, sinks last).
// If not all nodes are placed, the graph contains a cycle.
void ScheduleGraph::ComputeTopologicalOrder(bool include_weak_edges) {
  // Re-sorting (e.g., with a different `include_weak_edges`) would
  // produce a different topo_order_, silently invalidating any
  // downstream caches keyed by topo index. Clear them up front.
  InvalidateDerivedData();
  topo_order_.reserve(nodes_.size());

  // Count the number of relevant predecessors for each node. We use a
  // separate counter rather than modifying the graph.
  DenseMap<ScheduleNode *, int> in_degree;
  for (ScheduleNode &node : nodes_) {
    int count = 0;
    for (const ScheduleEdge &pred : node.Predecessors()) {
      if (include_weak_edges || pred.IsStrongEdge()) {
        ++count;
      }
    }
    in_degree[&node] = count;
  }

  // Seed the queue with all nodes that have no relevant predecessors.
  std::queue<ScheduleNode *> ready;
  for (ScheduleNode &node : nodes_) {
    if (in_degree[&node] == 0) {
      ready.push(&node);
    }
  }

  // Process: remove a ready node, decrement its successors' in-degrees,
  // and add any that reach zero to the queue.
  while (!ready.empty()) {
    ScheduleNode *node = ready.front();
    ready.pop();

    node->SetTopoIndex(static_cast<int>(topo_order_.size()));
    topo_order_.push_back(node);

    for (const ScheduleEdge &succ : node->Successors()) {
      if (!include_weak_edges && succ.IsWeakEdge()) {
        continue;
      }
      int &deg = in_degree[succ.node_];
      --deg;
      if (deg == 0) {
        ready.push(succ.node_);
      }
    }
  }

  if (static_cast<int>(topo_order_.size()) != Size()) {
    std::string msg = "Cycle detected in " + ToString();
    report_fatal_error(llvm::StringRef(msg));
  }

  // Sort each node's successor list by ascending topo index. Required by
  // the transitive reduction algorithm (process closest successors first).
  for (ScheduleNode &node : nodes_) {
    node.SortSuccessorsByTopoIndex();
  }
}

void ScheduleGraph::InvalidateDerivedData() {
  topo_order_.clear();
  topo_order_include_weak_edges_.reset();
  ClearCriticalPaths();
  reduced_graph_.reset();
  reachability_by_topo_index_.clear();
  dom_tree_.reset();
  cached_num_scheduling_units_.reset();
  // input_schedule_constructor_ is NOT cleared; it's a Phase-4 artifact
  // tied to the original SUnit emplacement order, not a structural
  // derivation that changes when the graph mutates.
}

void ScheduleGraph::ComputeCriticalPathFromExit() {
  // Cache-aware: skip if cp is already current. Cleared by any
  // graph mutation via InvalidateDerivedData (which also clears
  // topo, so the not-topo-sorted check below would re-trigger if
  // anything got invalidated).
  if (HasCriticalPathFromExit()) {
    return;
  }
  if (!IsTopoSorted()) {
    std::string msg = "ComputeCriticalPathFromExit called on " + ToString() +
                      " before ComputeTopologicalOrder";
    report_fatal_error(llvm::StringRef(msg));
  }

  // One slot per node, indexed by topo_index. Default-initialized to 0
  // so the exit node's base case is implicit.
  critical_path_from_exit_by_topo_index_.assign(Size(), 0);

  // Walk in reverse topological order: successors are visited before
  // predecessors, so cp_from_exit[succ] is ready when we compute
  // cp_from_exit[node].
  for (ScheduleNode *node : llvm::reverse(topo_order_)) {
    int max_cp = 0;
    for (const ScheduleEdge &edge : node->Successors()) {
      if (!edge.IsLatencyEdge()) {
        continue;
      }
      // Per-edge cycle delta: max of the edge's modeled latency
      // and the source's IssueWidth=1 issue-slot consumption.
      int weight = std::max(edge.Latency(), node->IssueSlotsConsumed());
      int cp = weight +
               critical_path_from_exit_by_topo_index_[edge.node_->GetTopoIndex()];
      if (cp > max_cp) {
        max_cp = cp;
      }
    }
    critical_path_from_exit_by_topo_index_[node->GetTopoIndex()] = max_cp;
  }
  // Single-source graphs: topo_index 0 is always the source (Kahn's
  // emits roots first, and we have exactly one root). cp at the source
  // is the longest latency-weighted path through the whole graph.
  critical_path_length_ = critical_path_from_exit_by_topo_index_[0];
}

void ScheduleGraph::ComputeTotalIssueCyclesByUnit() {
  total_issue_cycles_by_unit_.clear();
  for (const ScheduleNode &node : nodes_) {
    for (const UnitIssueCycles &issue : node.GetUnitIssueCycles()) {
      // Grow the table to cover this unit's index.
      if (issue.unit >= static_cast<int>(total_issue_cycles_by_unit_.size())) {
        total_issue_cycles_by_unit_.resize(issue.unit + 1, 0);
      }
      total_issue_cycles_by_unit_[issue.unit] += issue.issue_cycles;
    }
  }
}

void ScheduleGraph::ComputeGraphLengthFloor() {
  // The floor uses the critical path length.
  if (!critical_path_length_.has_value()) {
    std::string msg = "ComputeGraphLengthFloor called on " + ToString() +
                      " before ComputeCriticalPathFromExit";
    report_fatal_error(llvm::StringRef(msg));
  }

  // How long the wave takes just to issue every instruction, one after
  // another (see GetTotalCyclesUntilNextIssue).
  total_cycles_until_next_issue_ = 0;
  for (const ScheduleNode &node : nodes_) {
    if (node.IsSchedulingUnit()) {
      total_cycles_until_next_issue_ += node.GetCyclesUntilNextIssue();
    }
  }

  // The floor: issuing every instruction, or the longest latency chain,
  // whichever takes longer.
  graph_length_floor_ =
      std::max(total_cycles_until_next_issue_, *critical_path_length_ + 1);
}

void ScheduleGraph::ComputeCriticalPathFromEntry() {
  // Cache-aware: skip if cp is already current. Cleared by any
  // graph mutation via InvalidateDerivedData.
  if (HasCriticalPathFromEntry()) {
    return;
  }
  if (!IsTopoSorted()) {
    std::string msg = "ComputeCriticalPathFromEntry called on " + ToString() +
                      " before ComputeTopologicalOrder";
    report_fatal_error(llvm::StringRef(msg));
  }

  // One slot per node, indexed by topo_index. Default-initialized to 0
  // so the entry node's base case is implicit.
  critical_path_from_entry_by_topo_index_.assign(Size(), 0);

  // Walk in forward topological order: predecessors are visited before
  // successors, so cp_from_entry[pred] is ready when we compute
  // cp_from_entry[node].
  for (ScheduleNode *node : topo_order_) {
    int max_cp = 0;
    for (const ScheduleEdge &edge : node->Predecessors()) {
      if (!edge.IsLatencyEdge()) {
        continue;
      }
      ScheduleNode *predecessor = edge.node_;
      // Per-edge cycle delta: max of the edge's modeled latency
      // and the predecessor's IssueWidth=1 issue-slot consumption.
      // Mirrors the weight rule in ComputeCriticalPathFromExit.
      int weight = std::max(edge.Latency(), predecessor->IssueSlotsConsumed());
      int cp = weight +
               critical_path_from_entry_by_topo_index_[predecessor->GetTopoIndex()];
      if (cp > max_cp) {
        max_cp = cp;
      }
    }
    critical_path_from_entry_by_topo_index_[node->GetTopoIndex()] = max_cp;
  }
}

void ScheduleGraph::ComputeTransitiveReductionAndReachability() {
  // Cache-aware: skip if reduced graph + reachability are already
  // current. They're populated together and cleared together in
  // InvalidateDerivedData, so HasReducedGraph is the right gate.
  if (HasReducedGraph()) {
    return;
  }
  if (!IsTopoSorted()) {
    std::string msg = "ComputeTransitiveReductionAndReachability called on " + ToString() +
                      " before ComputeTopologicalOrder";
    report_fatal_error(llvm::StringRef(msg));
  }

  int num_nodes = Size();

  // One BitVector per node, each of size num_nodes.
  // reachability_by_topo_index_[i] tracks which nodes are reachable
  // from the node at topo index i (including itself). Built up here
  // as a working set for redundancy detection, then kept as a graph
  // member (subgraph formation in particular consumes it; see
  // AMDGPUSubgraphFormationDesign.md §4.3).
  reachability_by_topo_index_.assign(num_nodes, BitVector(num_nodes, false));
  for (int topo_idx = 0; topo_idx < num_nodes; ++topo_idx) {
    reachability_by_topo_index_[topo_idx].set(topo_idx);
  }

  auto reduced = std::make_unique<ReducedGraph>(num_nodes);

  // Process nodes in reverse topo order (sinks first, sources last).
  // For each node, iterate its successors in ascending topo order (closest
  // first, guaranteed by SortSuccessorsByTopoIndex in ComputeTopologicalOrder).
  //
  // If a successor is already in our reachable set, it means we can reach
  // it through a closer successor we already processed — the direct edge
  // is redundant. Otherwise, the edge is essential: we keep it and merge
  // the successor's reachable set into ours.
  for (int curr_topo_idx = num_nodes - 1; curr_topo_idx >= 0;
       --curr_topo_idx) {
    ScheduleNode *curr_node = topo_order_[curr_topo_idx];

    for (const ScheduleEdge &succ_edge : curr_node->Successors()) {
      // Weak edges are scheduling hints, not dependences: they never
      // make a node reachable and never appear in the reduced graph.
      if (succ_edge.IsWeakEdge()) {
        continue;
      }
      int succ_topo_idx = succ_edge.node_->GetTopoIndex();

      if (reachability_by_topo_index_[curr_topo_idx].test(succ_topo_idx)) {
        // Already reachable via a closer path — edge is redundant.
        continue;
      }

      // Essential edge — keep it in the reduced graph.
      reduced->successors_by_topo_index[curr_topo_idx].push_back(succ_topo_idx);
      reduced->predecessors_by_topo_index[succ_topo_idx].push_back(curr_topo_idx);

      // Merge the successor's reachable set into ours.
      reachability_by_topo_index_[curr_topo_idx] |=
          reachability_by_topo_index_[succ_topo_idx];
    }
  }

  reduced_graph_ = std::move(reduced);
}

void ScheduleGraph::ComputeDominatorTree() {
  // Cache-aware: skip if dom tree already current.
  if (HasDominatorTree()) {
    return;
  }
  if (!HasReducedGraph()) {
    std::string msg = "ComputeDominatorTree called on " + ToString() +
                      " before ComputeTransitiveReductionAndReachability";
    report_fatal_error(llvm::StringRef(msg));
  }

  dom_tree_ = std::make_unique<DominatorTree>(
      DominatorTree::Build(*reduced_graph_));
}

std::string ScheduleGraph::DominatorTreeToString() const {
  if (!HasDominatorTree()) {
    return "DominatorTree not computed\n";
  }
  return dom_tree_->ToString(*this);
}

std::unique_ptr<ScheduleGraph>
ScheduleGraph::BuildFromSUnits(MutableArrayRef<SUnit> sunits,
                               const MachineFunction &mf,
                               const LiveIntervals &lis,
                               const MachineRegisterInfo &mri,
                               const RegionInfo &region,
                               int latency_divisor,
                               bool count_live_out_latency) {
  auto graph = std::make_unique<ScheduleGraph>(
      &mf, &region.GetRegisterOccupancyModel());

  // ReserveNodes provides 2x SUnits + 2 entry/exit nodes of
  // capacity — the 2x covers the worst-case subgraph-proxy count
  // (one proxy per real instruction). See ReserveNodes for why
  // this matters (preventing nodes_ reallocation that would
  // invalidate stored ScheduleNode * pointers in ScheduleEdges).
  graph->ReserveNodes(static_cast<int>(sunits.size()));

  // Slot indices at the region's top and bottom. Used by Phase 3 to
  // query LiveIntervals for live-in/live-out registers at the
  // boundaries.
  //
  // getMBBEndIdx is where the next block starts, so a region that ends its
  // block uses the slot before it, as LiveIntervals::isLiveOutOfMBB does. A
  // register can be live at the start of the next block but not at the end
  // of this one, when only another path into the next block sets it.
  SlotIndex region_begin_idx = lis.getInstructionIndex(*region.Begin());
  SlotIndex region_end_idx = region.End() == region.GetBlock()->end()
      ? lis.getMBBEndIdx(region.GetBlock()).getPrevSlot()
      : lis.getInstructionIndex(*region.End());

  // Local across phases: maps each non-boundary SUnit to the
  // ScheduleNode created for it in Phase 1. Used by Phase 2 (edges).
  DenseMap<const SUnit *, ScheduleNode *> sunit_to_node;

  graph->CreateLeafNodesFromSUnits(sunits, sunit_to_node);

  // Each instruction's issue cycles. Before ComputeCriticalPaths, which
  // uses them for the floor.
  graph->SetIssueCyclesFromSchedModel();

  // latency_divisor is a caller-owned policy (see the header): each
  // data-dependency edge latency becomes ceil(latency / divisor),
  // floored at 1. divisor == 1 leaves latencies raw. The builder does
  // not consult any config here — callers decide (the scheduler from
  // the ScaleEdgeLatencies option, the analyzer from its lens).
  graph->AddEdgesBetweenLeafNodes(sunit_to_node, latency_divisor);
  graph->CreateEntryAndExitNodes(lis, mri, region_begin_idx, region_end_idx);

  // The exit's latency edges come before the wiring: an instruction that
  // gets one then has a strong edge out, so the wiring doesn't give it a
  // second, latency-0 edge to the exit.
  if (count_live_out_latency) {
    graph->AddLiveOutLatencyEdges(latency_divisor);
  }
  graph->WireEntryAndExit();
  // Compute topo and both critical-path directions before Phase 4 so
  // the ScheduleLengthTracker inside input_schedule_constructor_
  // satisfies its precondition (cp_from_exit must be available at
  // tracker construction) and so window-based length feasibility (a
  // future tracker addition reading cp_from_entry) is also ready.
  // ValidateAndComputeTopologicalOrder also enforces single-source /
  // single-sink (entry / exit must each be unique by construction).
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  // Install the per-node register-operand info table. Must come
  // AFTER ValidateAndComputeTopologicalOrder (BuildForGraph indexes
  // entries by topo_index, which the topo order assigns) and BEFORE
  // PopulateInputScheduleConstructor (the input constructor builds
  // a GCNRegisterTracker, which now reads from this table).
  graph->SetNodeRegInfoTable(
      NodeRegInfoTable::BuildForGraph(*graph, mf, lis));

  graph->PopulateInputScheduleConstructor(region);

  return graph;
}

// Helpers below are defined in BuildFromNodeSubset's call order; the
// orchestrator itself follows them. See ScheduleGraph.h for the
// member/subgraph-node vocabulary and the per-helper contracts.

// Return the members in the order they appear in parent_graph's input
// schedule: scan that schedule once, keeping the nodes in member_set.
// No sort — the scan yields input order directly. Order is taken from
// the schedule (not graph-local-id order) so a member that is itself
// parent_graph's entry/exit still lands consistently with the
// subgraph's edges.
static SmallVector<ScheduleNode *> MembersInParentInputOrder(
    const SmallPtrSetImpl<const ScheduleNode *> &member_set,
    const ScheduleGraph &parent_graph) {
  SmallVector<ScheduleNode *> ordered;
  ordered.reserve(member_set.size());
  for (const ScheduleNode *node :
       parent_graph.GetInputScheduleConstructor().GetScheduleOrder()) {
    if (member_set.contains(node)) {
      // const_cast is sound: parent_graph's nodes are non-const
      // objects — the caller passed non-const member pointers to the
      // same objects; GetScheduleOrder only hands back a const view.
      ordered.push_back(const_cast<ScheduleNode *>(node));
    }
  }
  return ordered;
}

void ScheduleGraph::CreateLeafNodesFromMembers(
    ArrayRef<ScheduleNode *> members,
    DenseMap<const ScheduleNode *, ScheduleNode *>
        &parent_member_to_subgraph_node,
    DenseMap<const ScheduleNode *, ScheduleNode *>
        &subgraph_node_to_parent_member) {
  for (ScheduleNode *member : members) {
    if (!member->IsSchedulingUnit()) {
      report_fatal_error(
          "ScheduleGraph::BuildFromNodeSubset: a member is a subgraph "
          "proxy; only scheduling-unit members are supported");
    }
    ScheduleNode &subgraph_node = EmplaceNode(
        member->GetSUnit(), member->GetDebugName().str(), this);
    // Same instruction, so the same issue cycles.
    subgraph_node.SetUnitIssueCycles(member->GetUnitIssueCycles());
    subgraph_node.SetCyclesUntilNextIssue(member->GetCyclesUntilNextIssue());
    parent_member_to_subgraph_node[member] = &subgraph_node;
    subgraph_node_to_parent_member[&subgraph_node] = member;
  }
}

void ScheduleGraph::CopyIntraSubgraphEdges(
    ArrayRef<ScheduleNode *> members,
    const DenseMap<const ScheduleNode *, ScheduleNode *>
        &parent_member_to_subgraph_node) {
  for (ScheduleNode *member : members) {
    ScheduleNode *from = parent_member_to_subgraph_node.lookup(member);
    for (const ScheduleEdge &edge : member->Successors()) {
      auto it = parent_member_to_subgraph_node.find(edge.node_);
      if (it == parent_member_to_subgraph_node.end()) {
        continue;  // boundary edge — the successor is not a member
      }
      AddEdge(from, it->second, edge.kind_, edge.latency_);
    }
  }
}

// Compute the subgraph's register boundary from parent_graph's
// NodeRegInfoTable. Fills live_in (lanes the subgraph consumes from
// outside) and live_out (lanes it produces for outside). Per-lane
// masks make the set arithmetic exact — each (vreg, lane) has a
// single definition.
static void ComputeSubgraphRegisterBoundary(
    const SmallPtrSetImpl<const ScheduleNode *> &member_set,
    const ScheduleGraph &parent_graph,
    DenseMap<unsigned, LaneBitmask> &live_in,
    DenseMap<unsigned, LaneBitmask> &live_out) {
  const NodeRegInfoTable &parent_reg_table =
      parent_graph.GetNodeRegInfoTable();

  // Union the lanes defined and used across all member nodes.
  DenseMap<unsigned, LaneBitmask> member_defs;
  DenseMap<unsigned, LaneBitmask> member_uses;
  for (const ScheduleNode *member : member_set) {
    const NodeRegInfo &info = parent_reg_table.GetForNode(member);
    for (const RegMask &def : info.defs) {
      member_defs[def.reg] |= def.mask;
    }
    for (const RegMask &use : info.uses) {
      member_uses[use.reg] |= use.mask;
    }
  }

  // Union the lanes used by every non-member node of parent_graph.
  DenseMap<unsigned, LaneBitmask> nonmember_uses;
  for (const ScheduleNode &node : parent_graph.Nodes()) {
    if (member_set.contains(&node)) {
      continue;
    }
    for (const RegMask &use : parent_reg_table.GetForNode(&node).uses) {
      nonmember_uses[use.reg] |= use.mask;
    }
  }

  // live_in = member-used lanes minus member-defined lanes. When no
  // member defines `reg`, member_defs.lookup(reg) is a default
  // LaneBitmask — i.e. none — so ~it is all lanes and the whole
  // use_mask survives: a register no member produces is fully live
  // into the subgraph.
  for (const auto &[reg, use_mask] : member_uses) {
    LaneBitmask mask = use_mask & ~member_defs.lookup(reg);
    if (mask.any()) {
      live_in[reg] = mask;
    }
  }
  // live_out = member-defined lanes that some non-member uses. When
  // no non-member uses `reg`, nonmember_uses.lookup(reg) is none, the
  // masked result is empty, and the register is correctly omitted.
  for (const auto &[reg, def_mask] : member_defs) {
    LaneBitmask mask = def_mask & nonmember_uses.lookup(reg);
    if (mask.any()) {
      live_out[reg] = mask;
    }
  }
}

void ScheduleGraph::CreateSubgraphBoundaryNodes(
    const DenseMap<unsigned, LaneBitmask> &live_in,
    const DenseMap<unsigned, LaneBitmask> &live_out) {
  ScheduleNode &entry =
      EmplaceNode(static_cast<SUnit *>(nullptr), "SubgraphEntry", this);
  ScheduleNode &exit =
      EmplaceNode(static_cast<SUnit *>(nullptr), "SubgraphExit", this);
  entry_node_ = &entry;
  exit_node_ = &exit;
  for (const auto &[reg, mask] : live_in) {
    entry.AddRegDef(Register(reg), mask);
  }
  for (const auto &[reg, mask] : live_out) {
    exit.AddRegUse(Register(reg), mask);
  }
  WireEntryAndExit();
}

const ScheduleNode *ScheduleGraph::GetEntryNode() const {
  if (!entry_node_) {
    report_fatal_error("GetEntryNode: graph has no entry sentinel (built "
                       "without CreateEntryAndExitNodes / boundary setup)");
  }
  return entry_node_;
}

const ScheduleNode *ScheduleGraph::GetExitNode() const {
  if (!exit_node_) {
    report_fatal_error("GetExitNode: graph has no exit sentinel (built "
                       "without CreateEntryAndExitNodes / boundary setup)");
  }
  return exit_node_;
}

// Returns the registers that hold the given values, each with the lanes they
// use.
static DenseMap<unsigned, LaneBitmask>
GetRegistersOfValues(const NodeRegInfoTable &table, ArrayRef<int> value_ids) {
  // Add each value's lane to its register's lanes.
  DenseMap<unsigned, LaneBitmask> reg_to_lanes;
  for (int value_id : value_ids) {
    const RegisterValue &value = table.GetValue(value_id);
    const RegisterLane &register_lane =
        table.GetRegisterLane(value.register_lane_id);
    reg_to_lanes[register_lane.reg] |= register_lane.lane;
  }
  return reg_to_lanes;
}

DenseMap<unsigned, LaneBitmask> ScheduleGraph::GetLiveOutRegs() const {
  const NodeRegInfoTable &table = GetNodeRegInfoTable();
  return GetRegistersOfValues(table,
                              table.GetForNode(GetExitNode()).values_read);
}

void ScheduleGraph::BuildSubgraphRegInfoTable(
    const ScheduleGraph &parent_graph,
    const DenseMap<const ScheduleNode *, ScheduleNode *>
        &subgraph_node_to_parent_member,
    const ValuesLiveAroundWindow *live_around_window) {
  const NodeRegInfoTable &parent_reg_table =
      parent_graph.GetNodeRegInfoTable();
  NodeRegInfoTable table(GetNumGraphLocalIds());

  // Each member's graph_local_id in the parent, mapped to its
  // graph_local_id in this graph.
  DenseMap<int, int> parent_id_to_subgraph_id;

  for (const ScheduleNode &node : nodes_) {
    auto it = subgraph_node_to_parent_member.find(&node);
    if (it != subgraph_node_to_parent_member.end()) {
      // A member: copy its whole entry from the parent's table, since the
      // instruction uses the same registers in both graphs. The ILP tracker
      // needs its defs and uses. CopyValuesFromParent sets its value lists
      // again below.
      //
      // TODO: Delete this copy in step 7 of AMDGPURegisterValuesPlan.md, when
      // defs and uses are removed.
      const ScheduleNode *parent_member = it->second;
      table.SetEntry(&node, parent_reg_table.GetForNode(parent_member));
      parent_id_to_subgraph_id[parent_member->GetGraphLocalId()] =
          node.GetGraphLocalId();
    } else {
      // SubgraphEntry / SubgraphExit: the boundary register info
      // CreateSubgraphBoundaryNodes installed on the node.
      for (const RegWithLaneMask &def : node.RegDefs()) {
        table.AddDef(&node, def.reg.id(), def.mask);
      }
      for (const RegWithLaneMask &use : node.RegUses()) {
        table.AddUse(&node, use.reg.id(), use.mask);
      }
    }
  }

  // Fill in the values, including the ones the entry node writes and the
  // exit node reads.
  const int entry_id = GetEntryNode()->GetGraphLocalId();
  const int exit_id = GetExitNode()->GetGraphLocalId();
  if (live_around_window != nullptr) {
    table.CopyValuesForWindow(parent_reg_table, parent_id_to_subgraph_id,
                              entry_id, exit_id, live_around_window->live_in,
                              live_around_window->live_out);
  } else {
    table.CopyValuesFromParent(parent_reg_table, parent_id_to_subgraph_id,
                               entry_id, exit_id);
  }
  SetNodeRegInfoTable(std::move(table));
}

void ScheduleGraph::PopulateSubgraphInputScheduleConstructor() {
  // nodes_ holds the subgraph nodes in input order, then the entry and exit.
  const int member_count = static_cast<int>(nodes_.size()) - 2;
  if (member_count < 0 || &nodes_[member_count] != GetEntryNode() ||
      &nodes_[member_count + 1] != GetExitNode()) {
    report_fatal_error("PopulateSubgraphInputScheduleConstructor: the entry "
                       "and exit aren't the last two nodes");
  }

  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);
  input_schedule_constructor_->Schedule(GetEntryNode());
  for (int i = 0; i < member_count; ++i) {
    input_schedule_constructor_->Schedule(&nodes_[i]);
  }
  input_schedule_constructor_->Schedule(GetExitNode());
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildFromNodeSubset(
    ArrayRef<ScheduleNode *> members, const ScheduleGraph &parent_graph,
    DenseMap<const ScheduleNode *, ScheduleNode *>
        &subgraph_node_to_parent_member) {
  if (members.empty()) {
    report_fatal_error(
        "ScheduleGraph::BuildFromNodeSubset: members is empty");
  }
  // Membership set, built once and shared by the helpers below.
  SmallPtrSet<const ScheduleNode *, 32> member_set;
  for (const ScheduleNode *member : members) {
    member_set.insert(member);
  }
  SmallVector<ScheduleNode *> ordered_members =
      MembersInParentInputOrder(member_set, parent_graph);

  auto graph = std::make_unique<ScheduleGraph>(
      &parent_graph.GetMachineFunction(),
      &parent_graph.GetRegisterOccupancyModel());

  // ReserveNodes over-reserves (3N+2) for subgraph-proxy headroom this
  // graph will not use — harmless, and the sanctioned way to size
  // nodes_ before emplacing into a graph whose edges store raw node
  // pointers (a reallocation would invalidate them).
  graph->ReserveNodes(static_cast<int>(ordered_members.size()));

  DenseMap<const ScheduleNode *, ScheduleNode *>
      parent_member_to_subgraph_node;
  graph->CreateLeafNodesFromMembers(ordered_members,
                                    parent_member_to_subgraph_node,
                                    subgraph_node_to_parent_member);
  graph->CopyIntraSubgraphEdges(ordered_members,
                                parent_member_to_subgraph_node);

  DenseMap<unsigned, LaneBitmask> live_in;
  DenseMap<unsigned, LaneBitmask> live_out;
  ComputeSubgraphRegisterBoundary(member_set, parent_graph, live_in,
                                  live_out);
  graph->CreateSubgraphBoundaryNodes(live_in, live_out);

  // The input ScheduleConstructor's trackers read the critical paths
  // and the register table, so finalize both before it; the critical
  // paths in turn require the topological order.
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->BuildSubgraphRegInfoTable(parent_graph,
                                   subgraph_node_to_parent_member);

  // Record the current order of the instructions, as the search's starting
  // point.
  graph->PopulateSubgraphInputScheduleConstructor();

  return graph;
}

// A value is live just before a position if it's written before that position
// and read at or after it. So the live-ins are the values live just before
// `begin`, and the live-outs are the ones live just before `end`.
ScheduleGraph::ValuesLiveAroundWindow
ScheduleGraph::FindValuesLiveAroundWindow(
    const NodeRegInfoTable &table, ArrayRef<const ScheduleNode *> order,
    int begin, int end) {
  // Find each value's writer and its last reader, as positions in `order`.
  const int num_values = table.GetNumValues();
  std::vector<int> value_id_to_write_position(num_values, -1);
  std::vector<int> value_id_to_last_read_position(num_values, -1);
  for (int position = 0; position < static_cast<int>(order.size());
       ++position) {
    const NodeRegInfo &info = table.GetForNode(order[position]);
    for (int value_id : info.values_written) {
      value_id_to_write_position[value_id] = position;
    }
    for (int value_id : info.values_read) {
      value_id_to_last_read_position[value_id] = position;
    }
  }

  ValuesLiveAroundWindow result;
  for (int value_id = 0; value_id < num_values; ++value_id) {
    const int write = value_id_to_write_position[value_id];
    const int last_read = value_id_to_last_read_position[value_id];
    if (write < begin && last_read >= begin) {
      result.live_in.push_back(value_id);
    }
    if (write < end && last_read >= end) {
      result.live_out.push_back(value_id);
    }
  }
  return result;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildFromOrderWindow(
    const ScheduleGraph &parent_graph, ArrayRef<const ScheduleNode *> order,
    int begin, int end,
    DenseMap<const ScheduleNode *, ScheduleNode *>
        &subgraph_node_to_parent_member) {
  // The first and last positions hold the entry and exit nodes.
  const int last_position = static_cast<int>(order.size()) - 1;
  if (begin < 1 || begin >= end || end > last_position) {
    report_fatal_error("ScheduleGraph::BuildFromOrderWindow: the window is "
                       "empty or includes the entry or exit node");
  }

  std::vector<ScheduleNode *> members;
  for (const ScheduleNode *node : order.slice(begin, end - begin)) {
    // The parent's nodes aren't const objects. `order` is only a const view
    // of them.
    members.push_back(const_cast<ScheduleNode *>(node));
  }

  auto graph = std::make_unique<ScheduleGraph>(
      &parent_graph.GetMachineFunction(),
      &parent_graph.GetRegisterOccupancyModel());
  graph->ReserveNodes(static_cast<int>(members.size()));

  // Make a node in the new graph for each of the window's nodes, for the same
  // instruction. This fills in two maps between the old and new nodes:
  //   - Parent to new, which is only needed below, to copy the edges.
  //   - New to parent, which the caller gets. It needs that to turn a new order
  //     of the window back into an order of the parent's nodes.
  DenseMap<const ScheduleNode *, ScheduleNode *>
      parent_member_to_subgraph_node;
  graph->CreateLeafNodesFromMembers(members, parent_member_to_subgraph_node,
                                    subgraph_node_to_parent_member);

  // Copy the edges between two nodes of the window. An edge to or from a node
  // outside it isn't needed: that node stays where it is, before or after the
  // whole window, so the order between the two can't change.
  graph->CopyIntraSubgraphEdges(members, parent_member_to_subgraph_node);

  // The entry and exit nodes stand for the rest of `order`.
  const NodeRegInfoTable &parent_table = parent_graph.GetNodeRegInfoTable();
  const ValuesLiveAroundWindow live =
      FindValuesLiveAroundWindow(parent_table, order, begin, end);

  // `live` lists value ids, but the entry and exit nodes' lists hold registers
  // and their lanes. So look up which registers those values are in.
  graph->CreateSubgraphBoundaryNodes(
      GetRegistersOfValues(parent_table, live.live_in),
      GetRegistersOfValues(parent_table, live.live_out));

  // The input schedule's trackers need the critical paths and the register
  // table, and the critical paths need the topological order.
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->BuildSubgraphRegInfoTable(parent_graph, subgraph_node_to_parent_member,
                                   &live);

  // Record the current order of the instructions, as the search's starting
  // point.
  graph->PopulateSubgraphInputScheduleConstructor();
  return graph;
}

void ScheduleGraph::CreateLeafNodesFromSUnits(
    MutableArrayRef<SUnit> sunits,
    DenseMap<const SUnit *, ScheduleNode *> &sunit_to_node) {
  // SUnits are populated by LLVM's buildSchedGraph in MachineFunction
  // instruction order. Emplacing nodes_ in the same iteration order
  // is what makes Phase 4's iteration-of-nodes_ approach work — Phase
  // 4 verifies the resulting MF order at runtime via SUnit::NodeNum
  // and ScheduleNode::id_ monotonicity.
  //
  // Register defs/uses are extracted automatically by the
  // ScheduleNode constructor.
  for (SUnit &su : sunits) {
    if (su.isBoundaryNode()) {
      continue;
    }
    ScheduleNode &n = EmplaceNode(&su, this);
    sunit_to_node[&su] = &n;
  }
}

namespace {

// Returns the number of cycles from when an instruction issues until its wave
// can issue another instruction (see ScheduleNode::GetCyclesUntilNextIssue).
// `sched_class` is the instruction's timing class in the active timing model
// of `st`, and must be valid.
//
// Where the timing model keeps this number depends on the model:
//   - measured_high_fidelity: in the micro-op count, for every kind of
//     instruction. For example, global_load_dword has 3 micro-ops, so its wave
//     issues again 3 cycles later. Instructions that weren't measured have
//     LLVM's own count, usually 1.
//   - Every other model: only vector ALU instructions have one, their issue
//     cycles on the vector ALU. Anything else gets 1. The micro-op count isn't
//     an issue delay in these models.
int CyclesUntilNextIssue(const MCSubtargetInfo &st,
                         const MCSchedClassDesc &sched_class) {
  using TimingModel = MachineInstrSchedulerConfig::TimingModel;
  const TimingModel timing_model =
      MachineInstrSchedulerConfig::GetConfig().GetGlobalSettings().timing_model;

  if (timing_model == TimingModel::kMeasuredHighFidelity) {
    // At least 1, because a wave issues at most one instruction per cycle.
    return std::max(1, static_cast<int>(sched_class.NumMicroOps));
  }

  int cycles_until_next_issue = 1;
  for (const MCWriteProcResEntry &entry :
       make_range(st.getWriteProcResBegin(&sched_class),
                  st.getWriteProcResEnd(&sched_class))) {
    // On the vector ALU, the issue cycles also delay the wave's next
    // instruction (see ScheduleNode::GetCyclesUntilNextIssue). The unit is
    // found by name because its index differs between timing models;
    // release builds keep the names too.
    const MCProcResourceDesc *unit_desc =
        st.getSchedModel().getProcResource(entry.ProcResourceIdx);
    if (unit_desc->Name != nullptr && StringRef(unit_desc->Name) == "HWVALU") {
      cycles_until_next_issue =
          std::max(cycles_until_next_issue, static_cast<int>(entry.Cycles));
    }
  }
  return cycles_until_next_issue;
}

} // anonymous namespace

void ScheduleGraph::SetIssueCyclesFromSchedModel() {
  const MCSubtargetInfo &st = GetSubtarget();
  for (ScheduleNode &node : nodes_) {
    // Entry/exit nodes and subgraph proxies have no instruction (no SUnit).
    if (!node.IsSchedulingUnit() || node.GetSUnit() == nullptr) {
      continue;
    }

    // The instruction's timing class, looked up by LLVM when it built the
    // SUnits. Null when the subtarget has no per-instruction timing model.
    const MCSchedClassDesc *sched_class = node.GetSUnit()->SchedClass;
    if (sched_class == nullptr || !sched_class->isValid()) {
      continue;
    }

    // The timing class lists each unit the instruction uses, with its issue
    // cycles there (the model's ResourceCycles, in `entry.Cycles`).
    SmallVector<UnitIssueCycles, 2> unit_issue_cycles;
    for (const MCWriteProcResEntry &entry :
         make_range(st.getWriteProcResBegin(sched_class),
                    st.getWriteProcResEnd(sched_class))) {
      UnitIssueCycles issue;
      issue.unit = static_cast<int>(entry.ProcResourceIdx);
      issue.issue_cycles = static_cast<int>(entry.Cycles);
      unit_issue_cycles.push_back(issue);
    }
    node.SetUnitIssueCycles(unit_issue_cycles);
    node.SetCyclesUntilNextIssue(CyclesUntilNextIssue(st, *sched_class));
  }
}

namespace {

// An edge latency divided by `latency_divisor`, the caller-owned scaling
// BuildFromSUnits applies to its edges. A divisor of 1 or less leaves
// the latency as it is.
int ScaleLatency(int latency, int latency_divisor) {
  if (latency_divisor <= 1) {
    return latency;
  }

  // Wave-visible latency = ceil(SIMD-cycles / wave-issue-rate).
  // Round-up (vs round-to-nearest) is the conservative choice: the load
  // takes a fixed number of SIMD cycles, so the wave wakes up no earlier
  // than ceil(latency / divisor) wave-slots later. Round-down would let
  // the consumer issue before the load's result is ready. Floor of 1
  // preserves the IssueWidth=1 ordering invariant.
  float scaled =
      static_cast<float>(latency) / static_cast<float>(latency_divisor);
  return std::max(1, static_cast<int>(std::ceil(scaled)));
}

} // anonymous namespace

void ScheduleGraph::AddEdgesBetweenLeafNodes(
    const DenseMap<const SUnit *, ScheduleNode *> &sunit_to_node,
    int latency_divisor) {
  for (ScheduleNode &node : nodes_) {
    SUnit *su = node.GetSUnit();
    if (!su) {
      continue;
    }
    for (const SDep &sdep : su->Succs) {
      const SUnit *succ_su = sdep.getSUnit();
      if (succ_su->isBoundaryNode()) {
        continue;
      }

      ScheduleNode *succ_node = sunit_to_node.lookup(succ_su);
      if (!succ_node) {
        continue;
      }

      ScheduleEdge::Kind kind = MapSDepToEdgeKind(sdep);
      int latency =
          ScaleLatency(static_cast<int>(sdep.getLatency()), latency_divisor);
      AddEdge(&node, succ_node, kind, latency);
    }
  }
}

void ScheduleGraph::PopulateInputScheduleConstructorByTopoOrder() {
  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);
  for (ScheduleNode *node : topo_order_) {
    input_schedule_constructor_->Schedule(node);
  }
}

// Appends `node` to `repaired_order` unless it's there already. First it
// places the node's ancestors that aren't placed yet, in input order, each
// the same way, so each one's own unplaced ancestors come right before it.
// A step of RepairInputScheduleToObeyEdges.
//
// Why all unplaced ancestors, not just direct predecessors: handling the
// predecessors one at a time would place each one's whole ancestry as a
// block. With predecessors A and B, A's ancestors A1, A2 and B's ancestors
// B1, B2, that gives A1 A2 A B1 B2 B even when the input order interleaved
// them as A1 B1 A2 B2. Sorting all of them by input position keeps that
// interleaving.
//
// Why it calls itself: the input order among those ancestors can itself
// break an edge. That's the case it exists for: with U before S in the input
// order and a tier edge S -> U, placing by input position alone would put U
// first. The call for U places U's own unplaced ancestors, S among them,
// right before U.
//
// Why nothing is placed twice: every call first checks whether its node is
// already placed, and a node is marked placed as it is appended. An ancestor
// that an earlier call already placed is skipped when its own turn comes.
// The ancestor walks of different calls do overlap; on the largest regions
// (about 1,400 instructions) that costs at most tens of milliseconds.
static void PlaceAfterAncestors(
    const ScheduleNode *node, ArrayRef<int> graph_local_id_to_input_position,
    std::vector<bool> &graph_local_id_to_placed,
    std::vector<const ScheduleNode *> &repaired_order) {
  if (graph_local_id_to_placed[node->GetGraphLocalId()]) {
    return;
  }

  // The node's unplaced ancestors: walk strong edges (the edges a schedule
  // must obey) back from the node, stopping at nodes already placed.
  std::vector<const ScheduleNode *> unplaced_ancestors;
  std::vector<bool> graph_local_id_to_seen(graph_local_id_to_placed.size(),
                                           false);
  std::vector<const ScheduleNode *> to_visit = {node};
  while (!to_visit.empty()) {
    const ScheduleNode *current = to_visit.back();
    to_visit.pop_back();
    for (const ScheduleEdge &edge : current->Predecessors()) {
      const int predecessor_id = edge.node_->GetGraphLocalId();
      if (!edge.IsStrongEdge() || graph_local_id_to_placed[predecessor_id] ||
          graph_local_id_to_seen[predecessor_id]) {
        continue;
      }
      graph_local_id_to_seen[predecessor_id] = true;
      unplaced_ancestors.push_back(edge.node_);
      to_visit.push_back(edge.node_);
    }
  }

  // Place them in input order, each after its own unplaced ancestors.
  std::sort(unplaced_ancestors.begin(), unplaced_ancestors.end(),
            [&](const ScheduleNode *a, const ScheduleNode *b) {
              return graph_local_id_to_input_position[a->GetGraphLocalId()] <
                     graph_local_id_to_input_position[b->GetGraphLocalId()];
            });
  for (const ScheduleNode *ancestor : unplaced_ancestors) {
    PlaceAfterAncestors(ancestor, graph_local_id_to_input_position,
                        graph_local_id_to_placed, repaired_order);
  }

  // Then the node itself.
  graph_local_id_to_placed[node->GetGraphLocalId()] = true;
  repaired_order.push_back(node);
}

void ScheduleGraph::RepairInputScheduleToObeyEdges() {
  // The current input order, copied because the input schedule is replaced
  // below, and each node's position in it.
  const ArrayRef<const ScheduleNode *> current_order =
      GetInputScheduleConstructor().GetScheduleOrder();
  const std::vector<const ScheduleNode *> input_order(current_order.begin(),
                                                      current_order.end());
  std::vector<int> graph_local_id_to_input_position(GetNumGraphLocalIds(), 0);
  for (int position = 0; position < static_cast<int>(input_order.size());
       ++position) {
    graph_local_id_to_input_position[input_order[position]
                                         ->GetGraphLocalId()] = position;
  }

  // Walk the input order, placing each node after its unplaced ancestors.
  std::vector<bool> graph_local_id_to_placed(GetNumGraphLocalIds(), false);
  std::vector<const ScheduleNode *> repaired_order;
  repaired_order.reserve(input_order.size());
  for (const ScheduleNode *node : input_order) {
    PlaceAfterAncestors(node, graph_local_id_to_input_position,
                        graph_local_id_to_placed, repaired_order);
  }

  // Schedule the repaired order as the new input schedule. Schedule() fails
  // hard on a node whose predecessors aren't all scheduled, so a wrong order
  // can't go unnoticed.
  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);
  for (const ScheduleNode *node : repaired_order) {
    input_schedule_constructor_->Schedule(node);
  }
}

void ScheduleGraph::SetInputScheduleForTest(
    ArrayRef<const ScheduleNode *> order) {
  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);
  for (const ScheduleNode *node : order) {
    input_schedule_constructor_->Schedule(node);
  }
}

// Whether `tiers` marks the node with this graph-local ID as a selected load.
static bool IsSelectedLoad(const ScheduleTiers &tiers, int graph_local_id) {
  return tiers.roles_by_graph_local_id[graph_local_id].is_selected_load;
}

// The nodes of `tier` that must issue before every node of later tiers.
static std::vector<int> GetNodesOrderedBeforeLaterTiers(
    const ScheduleTiers &tiers, const std::vector<int> &tier,
    TierEdgePolicy edge_policy) {
  if (edge_policy == TierEdgePolicy::kFull) {
    return tier;
  }

  std::vector<int> selected_loads;
  for (int graph_local_id : tier) {
    if (IsSelectedLoad(tiers, graph_local_id)) {
      selected_loads.push_back(graph_local_id);
    }
  }
  return selected_loads;
}

void ScheduleGraph::AddTierEdges(const ScheduleTiers &tiers,
                                 TierEdgePolicy edge_policy) {
  // Subgraphs with proxy nodes must issue without interruption. A tier edge
  // could require an outside instruction to issue between two members, and
  // the cycle check below wouldn't notice the conflict. Add the tiers first,
  // so that subgraph formation sees their edges.
  if (!subgraph_infos_.empty()) {
    report_fatal_error("ScheduleGraph::AddTierEdges: tiers must be added "
                       "before subgraphs are formed");
  }

  // Without the roles we can't tell which nodes are selected loads.
  if (edge_policy == TierEdgePolicy::kOrderedLoads &&
      static_cast<int>(tiers.roles_by_graph_local_id.size()) !=
          GetNumGraphLocalIds()) {
    report_fatal_error("ScheduleGraph::AddTierEdges: ordering only the loads "
                       "requires the role of every node");
  }

  // Order each tier after the tier before it. Tiers further apart are ordered
  // through the tiers between them. With kOrderedLoads, that works because
  // every tier except the last contains a selected load.
  const std::vector<int> *previous_tier = nullptr;
  for (const std::vector<int> &tier : tiers.graph_local_ids_by_tier) {
    if (previous_tier != nullptr) {
      const std::vector<int> must_issue_first =
          GetNodesOrderedBeforeLaterTiers(tiers, *previous_tier, edge_policy);
      for (int from_id : must_issue_first) {
        for (int to_id : tier) {
          AddEdge(&GetNodeByGraphLocalId(from_id),
                  &GetNodeByGraphLocalId(to_id), ScheduleEdge::kMemoryTier);
        }
      }
    }

    previous_tier = &tier;
  }

  // Adding edges cleared the topological order and critical paths, so
  // recompute them, as InsertSubgraphProxies does. The topological sort
  // fails hard if the new edges formed a cycle.
  ValidateAndComputeTopologicalOrder();
  ComputeCriticalPaths();
}

// Whether `order` keeps the tiers: walking it, the tier of each tiered node
// never goes below the highest tier seen before it. Nodes in no tier are
// skipped.
//
// With kOrderedLoads, a selected load must still issue before every node of
// later tiers, but other nodes needn't. So going below the highest tier only
// matters if the node is a selected load. For example, suppose load A is in
// tier 0, and load B and an add are in tier 1. The order "add, A, B" breaks
// the tiers. We find out at A, even though the add is what issued too early.
static bool OrderRespectsTiers(ArrayRef<const ScheduleNode *> order,
                               const ScheduleTiers &tiers,
                               TierEdgePolicy edge_policy) {
  // Each tiered node's tier, by graph-local id.
  DenseMap<int, int> tier_by_graph_local_id;
  for (int tier = 0;
       tier < static_cast<int>(tiers.graph_local_ids_by_tier.size()); ++tier) {
    for (int graph_local_id : tiers.graph_local_ids_by_tier[tier]) {
      tier_by_graph_local_id[graph_local_id] = tier;
    }
  }

  int highest_tier_seen = 0;
  for (const ScheduleNode *node : order) {
    auto tier_it = tier_by_graph_local_id.find(node->GetGraphLocalId());
    if (tier_it == tier_by_graph_local_id.end()) {
      continue;
    }

    const int tier = tier_it->second;
    if (tier < highest_tier_seen) {
      if (edge_policy == TierEdgePolicy::kFull ||
          IsSelectedLoad(tiers, node->GetGraphLocalId())) {
        return false;
      }
      continue;
    }
    highest_tier_seen = tier;
  }

  return true;
}

void ScheduleGraph::EnforceMemoryTiers(const ScheduleTiers &tiers,
                                       TierEdgePolicy edge_policy) {
  AddTierEdges(tiers, edge_policy);

  // The input schedule (the region's current order) was built before the
  // tier edges existed, so it may put a node of a later tier before one of
  // an earlier tier. If it does, repair it: keep the region's order, moving
  // nodes earlier only where an edge, tier edges included, requires it. An
  // input that already obeys the tiers is kept, since nothing about it needs
  // fixing.
  if (!OrderRespectsTiers(GetInputScheduleConstructor().GetScheduleOrder(),
                          tiers, edge_policy)) {
    RepairInputScheduleToObeyEdges();
  }
}

void ScheduleGraph::EnforceMemoryTiers(const ScheduleTiers &tiers,
                                       TierEdgePolicy edge_policy,
                                       ArrayRef<MachineInstr *> input_order) {
  AddTierEdges(tiers, edge_policy);
  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(
      MakeConstructorForInstrOrder(input_order));
}

void ScheduleGraph::EnforceIdealMemoryTiers() {
  std::unique_ptr<MemoryGraph> memory_graph = MemoryGraph::Build(*this);
  EnforceMemoryTiers(memory_graph->GetIdealTiersInOriginalGraph(),
                     TierEdgePolicy::kFull);
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::Clone() const {
  // Each SubgraphInfo points to its members and any proxy nodes. The
  // proxies point back to it. Cloning an installed subgraph would require
  // copying its SubgraphInfo and redirecting both sets of pointers.
  if (!subgraph_infos_.empty()) {
    report_fatal_error(
        "ScheduleGraph::Clone does not support installed subgraphs");
  }

  auto clone = std::make_unique<ScheduleGraph>(mf_, register_occupancy_model_);
  const auto copy_by_local_id = clone->CopyNodesAndEdges(*this);
  clone->CopyGraphAnalyses(*this, copy_by_local_id);
  clone->CopyInputSchedule(*this, copy_by_local_id);
  return clone;
}

std::vector<ScheduleNode *> ScheduleGraph::CopyNodesAndEdges(
    const ScheduleGraph &source) {
  ReserveNodes(source.Size());
  std::vector<ScheduleNode *> copy_by_local_id(source.GetNumGraphLocalIds(),
                                               nullptr);
  for (const ScheduleNode &node : source.nodes_) {
    // The copy constructor preserves both IDs. Only the global ID changes.
    ScheduleNode &copy = EmplaceNode(node);
    copy.id_ = GetAndIncrementScheduleId();
    copy_by_local_id[node.GetGraphLocalId()] = &copy;
  }
  // The copy constructor doesn't advance the graph-local ID counter.
  // Resume where the source left off so new nodes get unused IDs.
  next_graph_local_id_ = source.GetNumGraphLocalIds();

  // The copied edges still point into the original graph. Redirect both
  // lists in place to preserve the order of predecessors and successors.
  auto copied_node = [&copy_by_local_id](const ScheduleNode *node) {
    return node ? copy_by_local_id[node->GetGraphLocalId()] : nullptr;
  };
  for (ScheduleNode &node : nodes_) {
    for (ScheduleEdge &edge : node.predecessors_) {
      edge.node_ = copied_node(edge.node_);
    }
    for (ScheduleEdge &edge : node.successors_) {
      edge.node_ = copied_node(edge.node_);
    }
  }
  entry_node_ = copied_node(source.entry_node_);
  exit_node_ = copied_node(source.exit_node_);
  if (source.node_reg_info_table_) {
    SetNodeRegInfoTable(*source.node_reg_info_table_);
  }
  return copy_by_local_id;
}

void ScheduleGraph::CopyGraphAnalyses(
    const ScheduleGraph &source, ArrayRef<ScheduleNode *> copy_by_local_id) {
  topo_order_.reserve(source.topo_order_.size());
  for (const ScheduleNode *node : source.topo_order_) {
    topo_order_.push_back(copy_by_local_id[node->GetGraphLocalId()]);
  }
  topo_order_include_weak_edges_ = source.topo_order_include_weak_edges_;

  // The remaining analyses refer to nodes by topological index. Each
  // copied node has the same index as its original.
  critical_path_from_exit_by_topo_index_ =
      source.critical_path_from_exit_by_topo_index_;
  critical_path_from_entry_by_topo_index_ =
      source.critical_path_from_entry_by_topo_index_;
  critical_path_length_ = source.critical_path_length_;
  graph_length_floor_ = source.graph_length_floor_;
  total_issue_cycles_by_unit_ = source.total_issue_cycles_by_unit_;
  total_cycles_until_next_issue_ = source.total_cycles_until_next_issue_;
  if (source.reduced_graph_) {
    reduced_graph_ = std::make_unique<ReducedGraph>(*source.reduced_graph_);
    reachability_by_topo_index_ = source.reachability_by_topo_index_;
  }
  if (source.dom_tree_) {
    dom_tree_ = std::make_unique<DominatorTree>(*source.dom_tree_);
  }
}

void ScheduleGraph::CopyInputSchedule(
    const ScheduleGraph &source, ArrayRef<ScheduleNode *> copy_by_local_id) {
  if (!source.input_schedule_constructor_) {
    return;
  }

  // Replaying the input order builds a new ScheduleConstructor. Its ready
  // list uses topological indices to track each node's remaining predecessors.
  // ScheduleLengthTracker uses critical paths from the entry to find each
  // node's earliest issue cycle and paths to the exit to compute a lower
  // bound on the schedule length.
  //
  // AddEdge clears these analyses but keeps the input order. For example,
  // adding A -> B can leave an input order that still puts B before A.
  // Recomputing the analyses here would leave that order invalid. The
  // caller must finish updating the graph and repair the order if needed.
  if (!IsTopoSorted() || !HasCriticalPaths()) {
    report_fatal_error(
        "ScheduleGraph::Clone requires a topological order and critical "
        "paths from both entry and exit to replay the input schedule");
  }

  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);
  for (const ScheduleNode *node :
       source.GetInputScheduleConstructor().GetScheduleOrder()) {
    const ScheduleNode *copy = copy_by_local_id[node->GetGraphLocalId()];
    input_schedule_constructor_->Schedule(copy);
  }
}

void ScheduleGraph::PopulateInputScheduleConstructor(
    const RegionInfo &region) {
  input_schedule_constructor_ = std::make_unique<ScheduleConstructor>(*this);

  // For IsDone() (which requires every node in nodes_ to be
  // scheduled), the order is: Entry, then leaves in MF order, then
  // Exit. Entry has kArtificial edges TO the root leaves (they need
  // entry scheduled first); Exit has kArtificial edges FROM the tail
  // leaves and, with count_live_out_latency, from the instructions
  // that write live-out registers (it becomes ready once all its
  // predecessors are scheduled).
  const ScheduleNode *entry_node = GetEntryNode();
  const ScheduleNode *exit_node = GetExitNode();

  // Schedule entry to release the root leaves.
  input_schedule_constructor_->Schedule(entry_node);

  // Schedule leaves in MF order (Phase 1 emplacement order). Two
  // monotonicity checks verify the ordering at runtime against the
  // previous leaf node:
  //
  //   1. ScheduleNode::id_ — assigned from a global counter at
  //      construction. Consecutive Phase 1 emplacements get
  //      consecutive ids, so monotonicity confirms we're iterating
  //      nodes in their emplacement order.
  //
  //   2. SUnit::NodeNum — assigned by buildSchedGraph at the *current*
  //      call site. SUnits are transient: every WithRegionGraph call
  //      rebuilds them fresh, with NodeNums numbered 0..N-1 in
  //      current MF order (so any prior pass's reordering is already
  //      reflected). Monotonicity confirms Phase 1's emplacement
  //      order matches that current MF order — i.e., Phase 1 didn't
  //      sort/shuffle/filter sunits before emplacing.
  //
  // Schedule()'s ready-list check is a third, separate guard against
  // non-topological orderings (which would indicate an LLVM bug in
  // buildSchedGraph or a Phase 2 edge bug).
  const ScheduleNode *prev_node = nullptr;
  for (ScheduleNode &node : nodes_) {
    SUnit *su = node.GetSUnit();
    if (!su) {
      continue;
    }
    if (prev_node) {
      if (node.GetId() <= prev_node->GetId()) {
        report_fatal_error("PopulateInputScheduleConstructor: ScheduleNode "
                           "ids not strictly increasing — nodes_ is not in "
                           "Phase 1 emplacement order");
      }
      if (su->NodeNum <= prev_node->GetSUnit()->NodeNum) {
        report_fatal_error("PopulateInputScheduleConstructor: SUnit NodeNums "
                           "not strictly increasing — Phase 1 emplaced nodes "
                           "out of MachineFunction order");
      }
    }
    prev_node = &node;
    input_schedule_constructor_->Schedule(&node);
  }

  // Schedule exit last; all its predecessor leaves are now scheduled,
  // so its strong-pred count is 0 and it's in the ready list.
  input_schedule_constructor_->Schedule(exit_node);

  VerifyInputScheduleMatchesMFOrder(region);
}

ScheduleConstructor ScheduleGraph::MakeConstructorForInstrOrder(
    ArrayRef<MachineInstr *> order) const {
  DenseMap<const MachineInstr *, const ScheduleNode *> instr_to_node;
  for (const ScheduleNode &node : nodes_) {
    if (node.IsRealInstruction()) {
      instr_to_node[node.GetSUnit()->getInstr()] = &node;
    }
  }
  if (order.size() != instr_to_node.size()) {
    report_fatal_error("MakeConstructorForInstrOrder: order size does not "
                       "match the graph's real-instruction count");
  }

  ScheduleConstructor sc(*this);
  sc.Schedule(GetEntryNode());
  for (MachineInstr *mi : order) {
    auto it = instr_to_node.find(mi);
    if (it == instr_to_node.end()) {
      report_fatal_error("MakeConstructorForInstrOrder: instruction in "
                         "`order` is not one of this graph's real "
                         "instructions");
    }
    // A duplicate in `order` (possible despite the size check when some
    // other instruction is missing to make room) dies in Schedule()'s
    // ready-list check: the second occurrence is no longer ready.
    sc.Schedule(it->second);
  }
  sc.Schedule(GetExitNode());
  return sc;
}

void ScheduleGraph::VerifyInputScheduleMatchesMFOrder(
    const RegionInfo &region) const {
  // Walk the schedule we built (skipping entry/exit) and the
  // region's MF iterator range (skipping debug/pseudo MIs, which
  // have no SUnit) in lockstep, comparing MachineInstr pointers.
  MachineBasicBlock::iterator mf_iter = region.Begin();
  MachineBasicBlock::iterator mf_end = region.End();
  int position = 0;
  for (const ScheduleNode *node :
       input_schedule_constructor_->GetScheduleOrder()) {
    SUnit *su = node->GetSUnit();
    if (!su) {
      continue;  // entry / exit
    }

    while (mf_iter != mf_end && mf_iter->isDebugOrPseudoInstr()) {
      ++mf_iter;
    }
    if (mf_iter == mf_end) {
      report_fatal_error("VerifyInputScheduleMatchesMFOrder: schedule has "
                         "more leaves than MF iterator range");
    }
    if (su->getInstr() != &*mf_iter) {
      report_fatal_error("VerifyInputScheduleMatchesMFOrder: schedule order "
                         "diverges from MF order at leaf position " +
                         Twine(position));
    }
    ++mf_iter;
    ++position;
  }

  while (mf_iter != mf_end && mf_iter->isDebugOrPseudoInstr()) {
    ++mf_iter;
  }
  if (mf_iter != mf_end) {
    report_fatal_error("VerifyInputScheduleMatchesMFOrder: MF iterator range "
                       "has more real instructions than the schedule");
  }
}

// See the header. Picks the setting the way
// GCNSubtarget::adjustSchedDependency does.
int hierarchical_scheduler::LlvmLatencyOf(const MachineInstr &mi,
                                          const SUnit &su) {
  if (mi.mayLoad()) {
    const MachineInstrSchedulerConfig::GlobalSettings &settings =
        MachineInstrSchedulerConfig::GetConfig().GetGlobalSettings();
    const MachineInstrSchedulerConfig::KernelLatencies *kernel =
        mi.getMF()->getInfo<SIMachineFunctionInfo>()->getKernelLatencyOverrides();
    std::optional<int> setting;
    if (SIInstrInfo::isVMEM(mi) || SIInstrInfo::isFLAT(mi)) {
      setting = kernel && kernel->vmem_load_latency ? kernel->vmem_load_latency
                                                    : settings.vmem_load_latency;
    } else if (SIInstrInfo::isSMRD(mi)) {
      setting = kernel && kernel->smem_load_latency ? kernel->smem_load_latency
                                                    : settings.smem_load_latency;
    } else if (SIInstrInfo::isDS(mi)) {
      setting = kernel && kernel->lds_load_latency ? kernel->lds_load_latency
                                                   : settings.lds_load_latency;
    }
    if (setting) {
      return *setting;
    }
  }
  return static_cast<int>(su.Latency);
}

namespace {

// Whether any edge into `node` is strong. Weak edges (cluster and weak
// hints) don't order anything, so they don't count.
bool HasStrongPredecessor(const ScheduleNode &node) {
  for (const ScheduleEdge &edge : node.Predecessors()) {
    if (edge.IsStrongEdge()) {
      return true;
    }
  }
  return false;
}

// Whether any edge out of `node` is strong. See HasStrongPredecessor.
bool HasStrongSuccessor(const ScheduleNode &node) {
  for (const ScheduleEdge &edge : node.Successors()) {
    if (edge.IsStrongEdge()) {
      return true;
    }
  }
  return false;
}

} // anonymous namespace

void ScheduleGraph::WireEntryAndExit() {
  for (ScheduleNode &node : nodes_) {
    // The entry and exit are what the other nodes get wired to.
    if (&node == entry_node_ || &node == exit_node_) {
      continue;
    }

    // A root: nothing has to come before it, so the entry does.
    if (!HasStrongPredecessor(node)) {
      AddEdge(entry_node_, &node, ScheduleEdge::kArtificial);
    }

    // A leaf: nothing has to come after it, so the exit does. Latency 0:
    // this edge only keeps the exit last. Waiting for values that leave
    // the region is AddLiveOutLatencyEdges's job; when it ran, a node
    // writing such a value already has a strong edge out and doesn't
    // get here.
    if (!HasStrongSuccessor(node)) {
      AddEdge(&node, exit_node_, ScheduleEdge::kArtificial);
    }
  }
}

namespace {

// Whether `node` writes any lane of a register in `live_outs`.
// Instruction nodes record their writes with a full lane mask, so in
// practice this is a match on the register.
bool WritesLiveOutRegister(const ScheduleNode &node,
                           ArrayRef<RegWithLaneMask> live_outs) {
  for (const RegWithLaneMask &def : node.RegDefs()) {
    for (const RegWithLaneMask &live_out : live_outs) {
      if (def.reg == live_out.reg && (def.mask & live_out.mask).any()) {
        return true;
      }
    }
  }
  return false;
}

} // anonymous namespace

// See the header for what these edges are for, and why there are none
// out of the entry.
void ScheduleGraph::AddLiveOutLatencyEdges(int latency_divisor) {
  // The registers that leave the region, as CreateEntryAndExitNodes put
  // them on the exit.
  const ArrayRef<RegWithLaneMask> live_outs = exit_node_->RegUses();

  for (ScheduleNode &node : nodes_) {
    // Only real instructions write registers.
    if (!node.IsRealInstruction() || !node.GetSUnit()->getInstr()) {
      continue;
    }
    if (!WritesLiveOutRegister(node, live_outs)) {
      continue;
    }

    // The instruction's latency, scaled the way data edges are. Minus 1
    // because the exit takes a cycle itself, so the schedule ends on the
    // cycle the value is ready.
    const SUnit &su = *node.GetSUnit();
    const int latency =
        ScaleLatency(LlvmLatencyOf(*su.getInstr(), su), latency_divisor) - 1;
    if (latency <= 0) {
      continue;
    }
    AddEdge(&node, exit_node_, ScheduleEdge::kArtificial, latency);
  }
}

void ScheduleGraph::CreateEntryAndExitNodes(const LiveIntervals &lis,
                                            const MachineRegisterInfo &mri,
                                            SlotIndex region_begin_idx,
                                            SlotIndex region_end_idx) {
  ScheduleNode &entry_node =
      EmplaceNode(static_cast<SUnit *>(nullptr), "Entry", this);
  ScheduleNode &exit_node =
      EmplaceNode(static_cast<SUnit *>(nullptr), "Exit", this);
  entry_node_ = &entry_node;
  exit_node_ = &exit_node;

  // Populate register defs/uses from LiveIntervals with per-lane
  // accuracy. getLiveLaneMask queries sub-range liveness to determine
  // exactly which lanes are live at the given slot index, rather than
  // treating the whole register as live whenever any lane is.
  for (int i = 0, num_virt_regs = mri.getNumVirtRegs(); i < num_virt_regs;
       ++i) {
    Register reg = Register::index2VirtReg(i);
    if (!lis.hasInterval(reg)) {
      continue;
    }

    LaneBitmask live_in_mask =
        getLiveLaneMask(reg, region_begin_idx, lis, mri);
    if (live_in_mask.any()) {
      entry_node.AddRegDef(reg, live_in_mask);
    }

    LaneBitmask live_out_mask =
        getLiveLaneMask(reg, region_end_idx, lis, mri);
    if (live_out_mask.any()) {
      exit_node.AddRegUse(reg, live_out_mask);
    }
  }
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::CreateTestGraph(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  if (mf == nullptr) {
    if (buffers != nullptr) {
      report_fatal_error("ScheduleGraph::CreateTestGraph: register buffers "
                         "require a machine function");
    }
    return std::make_unique<ScheduleGraph>(nullptr, nullptr);
  }

  // Synthetic tests choose their own register budgets independently of
  // misched.txt. By default they can use the full hardware allowance.
  const GCNSubtarget &st = mf->getSubtarget<GCNSubtarget>();
  const RegisterBufferConfig no_buffers{};
  const RegisterOccupancyModel &model = RegisterOccupancyModel::Get(
      st, buffers == nullptr ? no_buffers : *buffers);
  return std::make_unique<ScheduleGraph>(mf, &model);
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 7 nodes: A, C, D, E, F, G, H (leaves wrapping nullptr since we
  // have no real SUnits).
  graph->ReserveNodes(7);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());
  ScheduleNode &d = graph->EmplaceNode(nullptr, "D", graph.get());
  ScheduleNode &e = graph->EmplaceNode(nullptr, "E", graph.get());
  ScheduleNode &f = graph->EmplaceNode(nullptr, "F", graph.get());
  ScheduleNode &g = graph->EmplaceNode(nullptr, "G", graph.get());
  ScheduleNode &h = graph->EmplaceNode(nullptr, "H", graph.get());

  // Edges (all kData). Latencies are chosen so cp_from_exit exercises
  // 3-way max at A (1+5=6 vs 3+4=7 vs 2+7=9 → 9), 2-way max at C
  // (1+4=5 vs 4+3=7 → 7), and a unique critical path A→C→E→F→G of
  // length 9. See BuildTestDAG docstring for expected cp values.
  graph->AddEdge(&a, &h, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &c, ScheduleEdge::kData, /*latency=*/2);
  graph->AddEdge(&a, &d, ScheduleEdge::kData, /*latency=*/3);
  graph->AddEdge(&c, &d, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&c, &e, ScheduleEdge::kData, /*latency=*/4);
  graph->AddEdge(&d, &f, ScheduleEdge::kData, /*latency=*/2);
  graph->AddEdge(&e, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&h, &g, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&f, &g, ScheduleEdge::kData, /*latency=*/2);

  // Empty reg-info table sized for the graph so any tracker
  // constructed over this DAG (test mode or otherwise) can hold a
  // valid pointer to the table. All entries default to no defs / no
  // uses, which matches the "synthetic node with no MachineInstr"
  // case the tracker already handles.
  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildMemoryGraphTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // See the declaration for the drawing. Nodes are created in a topological
  // order. Edge latencies don't matter: MemoryGraph takes latency from the
  // roles the test gives.
  graph->ReserveNodes(11);
  ScheduleNode &n = graph->EmplaceNode(nullptr, "N", graph.get());
  ScheduleNode &l1 = graph->EmplaceNode(nullptr, "L1", graph.get());
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &l2 = graph->EmplaceNode(nullptr, "L2", graph.get());
  ScheduleNode &u = graph->EmplaceNode(nullptr, "U", graph.get());
  ScheduleNode &s = graph->EmplaceNode(nullptr, "S", graph.get());
  ScheduleNode &l3 = graph->EmplaceNode(nullptr, "L3", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &l4 = graph->EmplaceNode(nullptr, "L4", graph.get());
  ScheduleNode &x = graph->EmplaceNode(nullptr, "X", graph.get());
  ScheduleNode &e = graph->EmplaceNode(nullptr, "E", graph.get());

  graph->AddEdge(&n, &l1, ScheduleEdge::kData);
  graph->AddEdge(&n, &x, ScheduleEdge::kData);
  graph->AddEdge(&x, &e, ScheduleEdge::kData);
  graph->AddEdge(&l1, &a, ScheduleEdge::kData);
  graph->AddEdge(&a, &l2, ScheduleEdge::kData);
  graph->AddEdge(&l2, &u, ScheduleEdge::kData);
  graph->AddEdge(&l2, &s, ScheduleEdge::kMayAliasMem);
  graph->AddEdge(&u, &s, ScheduleEdge::kCluster);
  graph->AddEdge(&s, &l3, ScheduleEdge::kMayAliasMem);
  graph->AddEdge(&u, &b, ScheduleEdge::kBarrier);
  graph->AddEdge(&l3, &b, ScheduleEdge::kBarrier);
  graph->AddEdge(&b, &l4, ScheduleEdge::kBarrier);
  graph->AddEdge(&l3, &e, ScheduleEdge::kData);
  graph->AddEdge(&l4, &e, ScheduleEdge::kData);

  graph->entry_node_ = &n;
  graph->exit_node_ = &e;

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));
  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildLoadTierTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);
  graph->ReserveNodes(10);
  ScheduleNode &entry = graph->EmplaceNode(nullptr, "N", graph.get());
  ScheduleNode &l1 = graph->EmplaceNode(nullptr, "L1", graph.get());
  ScheduleNode &l2 = graph->EmplaceNode(nullptr, "L2", graph.get());
  ScheduleNode &l3 = graph->EmplaceNode(nullptr, "L3", graph.get());
  ScheduleNode &barrier = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &l4 = graph->EmplaceNode(nullptr, "L4", graph.get());
  ScheduleNode &store = graph->EmplaceNode(nullptr, "S", graph.get());
  ScheduleNode &scalar = graph->EmplaceNode(nullptr, "X", graph.get());
  ScheduleNode &user = graph->EmplaceNode(nullptr, "U", graph.get());
  ScheduleNode &exit = graph->EmplaceNode(nullptr, "E", graph.get());

  graph->AddEdge(&entry, &l1, ScheduleEdge::kData);
  graph->AddEdge(&entry, &l2, ScheduleEdge::kData);
  graph->AddEdge(&l1, &l3, ScheduleEdge::kData);
  graph->AddEdge(&l2, &barrier, ScheduleEdge::kBarrier);
  graph->AddEdge(&l3, &barrier, ScheduleEdge::kBarrier);
  graph->AddEdge(&barrier, &l4, ScheduleEdge::kBarrier);
  graph->AddEdge(&l4, &store, ScheduleEdge::kData);
  graph->AddEdge(&store, &exit, ScheduleEdge::kData);

  graph->AddEdge(&entry, &scalar, ScheduleEdge::kData);
  graph->AddEdge(&scalar, &user, ScheduleEdge::kData);
  graph->AddEdge(&user, &exit, ScheduleEdge::kData);

  graph->entry_node_ = &entry;
  graph->exit_node_ = &exit;
  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));
  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildEntryExitWiringTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // Three instructions plus the entry and exit. See the declaration for
  // the drawing.
  graph->ReserveNodes(5);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());

  // The weak cluster edge is A's only edge out and B's only edge in.
  graph->AddEdge(&a, &b, ScheduleEdge::kCluster);
  graph->AddEdge(&b, &c, ScheduleEdge::kData, /*latency=*/1);

  // The entry and exit, created and wired the way the real builders do
  // it.
  ScheduleNode &entry = graph->EmplaceNode(nullptr, "Entry", graph.get());
  ScheduleNode &exit = graph->EmplaceNode(nullptr, "Exit", graph.get());
  graph->entry_node_ = &entry;
  graph->exit_node_ = &exit;
  graph->WireEntryAndExit();

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));
  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildLengthLowerBoundTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  graph->ReserveNodes(6);
  ScheduleNode &n0 = graph->EmplaceNode(nullptr, "N0", graph.get());
  ScheduleNode &n1 = graph->EmplaceNode(nullptr, "N1", graph.get());
  ScheduleNode &n2 = graph->EmplaceNode(nullptr, "N2", graph.get());
  ScheduleNode &n3 = graph->EmplaceNode(nullptr, "N3", graph.get());
  ScheduleNode &n4 = graph->EmplaceNode(nullptr, "N4", graph.get());
  ScheduleNode &n5 = graph->EmplaceNode(nullptr, "N5", graph.get());

  // Two parallel chains converging at N5. N0->N1->N3->N5 is the
  // heavy chain; N0->N2->N4->N5 is lighter. The latency-5 edge
  // N1->N3 and the latency-2 edge N4->N5 force bubbles during
  // forward scheduling, which makes the LB transition multiple
  // times.
  graph->AddEdge(&n0, &n1, ScheduleEdge::kData, /*latency=*/3);
  graph->AddEdge(&n0, &n2, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&n1, &n3, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&n2, &n4, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&n3, &n5, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&n4, &n5, ScheduleEdge::kData, /*latency=*/2);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildIssueCyclesTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  graph->ReserveNodes(6);
  ScheduleNode &entry = graph->EmplaceNode(nullptr, "E", graph.get());
  ScheduleNode &fma1 = graph->EmplaceNode(nullptr, "F1", graph.get());
  ScheduleNode &fma2 = graph->EmplaceNode(nullptr, "F2", graph.get());
  ScheduleNode &load = graph->EmplaceNode(nullptr, "L", graph.get());
  ScheduleNode &use = graph->EmplaceNode(nullptr, "M", graph.get());
  ScheduleNode &exit = graph->EmplaceNode(nullptr, "X", graph.get());

  // The default timing model's numbers: 1 issue cycle on each instruction's
  // unit (unit 1 stands for the vector ALU, unit 2 for the LDS). Every node's
  // cycles until next issue is already 1.
  const UnitIssueCycles vector_alu_1 = {/*unit=*/1, /*issue_cycles=*/1};
  const UnitIssueCycles lds_1 = {/*unit=*/2, /*issue_cycles=*/1};
  fma1.SetUnitIssueCycles(vector_alu_1);
  fma2.SetUnitIssueCycles(vector_alu_1);
  load.SetUnitIssueCycles(lds_1);
  use.SetUnitIssueCycles(vector_alu_1);

  graph->AddEdge(&entry, &fma1, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&entry, &fma2, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&entry, &load, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&fma1, &exit, ScheduleEdge::kData, /*latency=*/4);
  graph->AddEdge(&fma2, &exit, ScheduleEdge::kData, /*latency=*/4);
  graph->AddEdge(&load, &use, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&use, &exit, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildContiguityTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 6 nodes: A, X, Y, B, C, E. E is a synthetic exit so the graph
  // has exactly one source (A) and one sink (E) —
  // ValidateAndComputeTopologicalOrder requires this. Emplacement
  // order does not affect the test outcome.
  graph->ReserveNodes(6);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &x = graph->EmplaceNode(nullptr, "X", graph.get());
  ScheduleNode &y = graph->EmplaceNode(nullptr, "Y", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());
  ScheduleNode &e = graph->EmplaceNode(nullptr, "E", graph.get());

  // X, Y depend only on A (latency 0 — they become ready the cycle
  // after A is scheduled). The chain A→B→C carries latency 5
  // between each link. All non-chain leaves funnel into E with
  // latency 0 so the graph has a single sink.
  graph->AddEdge(&a, &x, ScheduleEdge::kData, /*latency=*/0);
  graph->AddEdge(&a, &y, ScheduleEdge::kData, /*latency=*/0);
  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&b, &c, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&x, &e, ScheduleEdge::kData, /*latency=*/0);
  graph->AddEdge(&y, &e, ScheduleEdge::kData, /*latency=*/0);
  graph->AddEdge(&c, &e, ScheduleEdge::kData, /*latency=*/0);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildSubgraphFormationTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 10 nodes: A (source), P, Q, P2, Q2, S (splitter), D, E, F, Exit
  // (sink). Emplacement order is also the natural Kahn's-FIFO topo
  // order seed, but the test asserts on node identity (via pointer
  // lookup) rather than on topo index, so the emplacement order is
  // not load-bearing.
  graph->ReserveNodes(10);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &p = graph->EmplaceNode(nullptr, "P", graph.get());
  ScheduleNode &q = graph->EmplaceNode(nullptr, "Q", graph.get());
  ScheduleNode &p2 = graph->EmplaceNode(nullptr, "P2", graph.get());
  ScheduleNode &q2 = graph->EmplaceNode(nullptr, "Q2", graph.get());
  ScheduleNode &s = graph->EmplaceNode(nullptr, "S", graph.get());
  ScheduleNode &d = graph->EmplaceNode(nullptr, "D", graph.get());
  ScheduleNode &e = graph->EmplaceNode(nullptr, "E", graph.get());
  ScheduleNode &f = graph->EmplaceNode(nullptr, "F", graph.get());
  ScheduleNode &exit = graph->EmplaceNode(nullptr, "Exit", graph.get());

  // S→D has latency 50, exceeding the default formation threshold
  // of 32 — that single edge makes S the unique splitter on this DAG.
  // All other edges latency 1 so they fall well below threshold.
  graph->AddEdge(&a, &p, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &q, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&p, &p2, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&p, &s, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&q, &q2, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&q, &s, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&s, &d, ScheduleEdge::kData, /*latency=*/50);
  graph->AddEdge(&s, &e, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&d, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&e, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&p2, &exit, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&q2, &exit, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&f, &exit, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildHistoryPruneTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 4 nodes: A, B, C, D. Diamond with both A→{B,C} edges weighted at
  // latency 5; both {B,C}→D edges at latency 1. See header docstring
  // for the design rationale (floor < optimum, two orderings of
  // {A,B,C} reach the same dominating state).
  graph->ReserveNodes(4);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());
  ScheduleNode &d = graph->EmplaceNode(nullptr, "D", graph.get());

  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&a, &c, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&b, &d, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&c, &d, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildSlowInputOrderTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // X is created before A, so it comes first in topo order.
  graph->ReserveNodes(5);
  ScheduleNode &first = graph->EmplaceNode(nullptr, "First", graph.get());
  ScheduleNode &x = graph->EmplaceNode(nullptr, "X", graph.get());
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &last = graph->EmplaceNode(nullptr, "Last", graph.get());

  graph->AddEdge(&first, &x, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&first, &a, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/5);
  graph->AddEdge(&x, &last, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&b, &last, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildPressureHistoryPruneTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers,
    MutableArrayRef<SUnit> instructions) {
  if (!instructions.empty() && instructions.size() != 4) {
    report_fatal_error("BuildPressureHistoryPruneTestDAG: needs an SUnit for "
                       "each of B, C, D and E, or none");
  }
  auto get_sunit = [&](int i) {
    return instructions.empty() ? nullptr : &instructions[i];
  };
  auto graph = CreateTestGraph(mf, buffers);

  // 6 nodes A, B, C, D, E, F. Two parallel two-step chains between
  // A and F: A→B→D→F and A→C→E→F. See header for the rationale.
  graph->ReserveNodes(6);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(get_sunit(0), "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(get_sunit(1), "C", graph.get());
  ScheduleNode &d = graph->EmplaceNode(get_sunit(2), "D", graph.get());
  ScheduleNode &e = graph->EmplaceNode(get_sunit(3), "E", graph.get());
  ScheduleNode &f = graph->EmplaceNode(nullptr, "F", graph.get());

  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &c, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&b, &d, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&c, &e, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&d, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&e, &f, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildAreaTiebreakTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 6 nodes A→B→M→{X,Y}→T. The A→B chain raises pressure to the peak;
  // M gates the frees X,Y, which drop below the peak in either order;
  // T is the single sink. See header for the rationale. Created in
  // topo order so creation index == topo index (the test deltas are
  // indexed by topo index); X before Y so a peak-only DFS explores the
  // lower-area order first.
  graph->ReserveNodes(6);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &m = graph->EmplaceNode(nullptr, "M", graph.get());
  ScheduleNode &x = graph->EmplaceNode(nullptr, "X", graph.get());
  ScheduleNode &y = graph->EmplaceNode(nullptr, "Y", graph.get());
  ScheduleNode &t = graph->EmplaceNode(nullptr, "T", graph.get());

  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&b, &m, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&m, &x, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&m, &y, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&x, &t, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&y, &t, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildBfsDpWideTestDAG(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // Nodes listed in topo order so creation index == topo index (no
  // intra-level reordering needed; the test deltas are indexed by
  // topo index).
  graph->ReserveNodes(16);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());
  ScheduleNode &d = graph->EmplaceNode(nullptr, "D", graph.get());
  ScheduleNode &e = graph->EmplaceNode(nullptr, "E", graph.get());
  ScheduleNode &m = graph->EmplaceNode(nullptr, "M", graph.get());
  ScheduleNode &o = graph->EmplaceNode(nullptr, "O", graph.get());
  ScheduleNode &f = graph->EmplaceNode(nullptr, "F", graph.get());
  ScheduleNode &g = graph->EmplaceNode(nullptr, "G", graph.get());
  ScheduleNode &h = graph->EmplaceNode(nullptr, "H", graph.get());
  ScheduleNode &i = graph->EmplaceNode(nullptr, "I", graph.get());
  ScheduleNode &n = graph->EmplaceNode(nullptr, "N", graph.get());
  ScheduleNode &p = graph->EmplaceNode(nullptr, "P", graph.get());
  ScheduleNode &j = graph->EmplaceNode(nullptr, "J", graph.get());
  ScheduleNode &k = graph->EmplaceNode(nullptr, "K", graph.get());
  ScheduleNode &l = graph->EmplaceNode(nullptr, "L", graph.get());

  // A → 6 level-1 children.
  graph->AddEdge(&a, &b, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &c, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &d, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &e, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &m, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&a, &o, ScheduleEdge::kData, /*latency=*/1);

  // Cross-edge cluster: F:{B,C}, G:{C,D}, H:{D,E}, I:{E}.
  graph->AddEdge(&b, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&c, &f, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&c, &g, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&d, &g, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&d, &h, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&e, &h, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&e, &i, ScheduleEdge::kData, /*latency=*/1);

  // Pure-parallel chains.
  graph->AddEdge(&m, &n, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&o, &p, ScheduleEdge::kData, /*latency=*/1);

  // Intermediate joins inside the cluster.
  graph->AddEdge(&f, &j, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&g, &j, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&h, &k, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&i, &k, ScheduleEdge::kData, /*latency=*/1);

  // 4-way sink: J, K, N, P all feed L.
  graph->AddEdge(&j, &l, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&k, &l, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&n, &l, ScheduleEdge::kData, /*latency=*/1);
  graph->AddEdge(&p, &l, ScheduleEdge::kData, /*latency=*/1);

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));
  return graph;
}

std::unique_ptr<ScheduleGraph> ScheduleGraph::BuildTestDAGWithCycle(
    const MachineFunction *mf, const RegisterBufferConfig *buffers) {
  auto graph = CreateTestGraph(mf, buffers);

  // 3 nodes with a cycle: A → B → C → B
  graph->ReserveNodes(3);
  ScheduleNode &a = graph->EmplaceNode(nullptr, "A", graph.get());
  ScheduleNode &b = graph->EmplaceNode(nullptr, "B", graph.get());
  ScheduleNode &c = graph->EmplaceNode(nullptr, "C", graph.get());

  graph->AddEdge(&a, &b, ScheduleEdge::kData);
  graph->AddEdge(&b, &c, ScheduleEdge::kData);
  graph->AddEdge(&c, &b, ScheduleEdge::kData);  // cycle: C → B

  graph->SetNodeRegInfoTable(NodeRegInfoTable(graph->GetNumGraphLocalIds()));

  return graph;
}
