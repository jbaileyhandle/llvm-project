//===- MemoryGraph.h - Memory-op view of a region for MLP -------*- C++ -*-===//
//
// A graph of a region's memory operations, for measuring and searching
// memory-level parallelism (MLP). See llvm/docs/AMDGPUMemoryGraphDesign.md.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEMORYGRAPH_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEMORYGRAPH_H

#include <memory>
#include <optional>
#include <vector>

#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/STLFunctionalExtras.h"
#include "llvm/ADT/SmallVector.h"

namespace llvm {

class GCNSubtarget;
class MachineInstr;

namespace hierarchical_scheduler {

class ScheduleGraph;
class ScheduleNode;
struct ScheduleTiers;

/// The scheduler treats a memory operation as a load if it defines a register
/// that later code can wait on. An atomic that returns a value counts as a
/// load. An atomic with no register result counts as a store.
enum class MemAccess { kLoad, kStore };

/// The family a memory op belongs to. Atomics take the type of their family.
enum class MemType { kVector, kFlat, kScalar, kLds, kGds };

/// What the classifier knows about one memory op.
struct MemOpInfo {
  MemAccess access;
  MemType type;
  // Which hardware wait counters the op counts in. Stored rather than derived
  // from `type`, because FLAT ops don't all use the same counters.
  bool counts_in_vmcnt;
  bool counts_in_lgkmcnt;
};

/// Classifies `mi` as a memory op, or returns nullopt if it isn't one.
/// See design doc section 2.
std::optional<MemOpInfo> ClassifyMemOp(const MachineInstr &mi,
                                       const GCNSubtarget &st);

class MemoryNode;

/// Selects vector and FLAT loads by default.
///
/// When scoring a fixed schedule, the selection determines which loads
/// count toward memory-level parallelism and the tracked wait queue peaks.
/// The model still includes all memory operations in the elapsed time.
///
/// When constructing tiers, the selection determines which loads must
/// issue in an earlier tier than their users.
struct LoadTypes {
  bool vector = true;
  bool flat = true;
  bool scalar = false;
  bool lds = false;
  bool gds = false;

  static LoadTypes All() {
    LoadTypes types;
    types.vector = true;
    types.flat = true;
    types.scalar = true;
    types.lds = true;
    types.gds = true;
    return types;
  }

  static LoadTypes None() {
    LoadTypes types;
    types.vector = false;
    types.flat = false;
    types.scalar = false;
    types.lds = false;
    types.gds = false;
    return types;
  }

  /// Returns true only for loads of a selected type.
  bool Includes(const MemoryNode &node) const;
};

/// What a node is. Being a user (reading some load's data) is separate from
/// the kind, because one instruction can be both a load and a user: a load
/// whose address comes from another load's data.
enum class MemoryNodeKind {
  kMemOp,     // a load or store; GetMemOpInfo says which
  kBarrier,   // s_barrier, which waits for everything
  kUserOnly,  // not a memory op, only reads a load's data
  kSink,      // the end of the region; waits for every load, no instruction
};

/// An edge from one memory node to another: the other node must come after
/// this one. Design doc section 3.
struct MemoryEdge {
  MemoryNode *node;     // the connected node
  bool waits_for_data;  // the later node reads the earlier load's data, so
                        // time passes between them; otherwise ordering only
};

/// Where each memory op's latency comes from (design doc section 5.1).
enum class LatencySetting {
  kUnit,  // 1 for every load and store
  kLlvm,  // the op's LLVM latency, stored at build (design doc section 3)
};

/// One node of a MemoryGraph. Organized like ScheduleNode: read-only
/// accessors, filled in by MemoryGraph.
class MemoryNode {
public:
  /// This node's position in the graph's node list.
  int GetId() const { return id_; }
  /// This node's position in the graph's topological order.
  int GetTopoIndex() const { return topo_index_; }
  MemoryNodeKind GetKind() const { return kind_; }

  /// The original graph's node and instruction. Null for the sink. The
  /// ScheduleNode is valid only while the original graph lives; the
  /// MachineInstr survives graph rebuilds.
  const ScheduleNode *GetOriginalNode() const { return original_node_; }
  const MachineInstr *GetOriginalInstr() const { return original_instr_; }

  /// Set when the kind is kMemOp.
  const std::optional<MemOpInfo> &GetMemOpInfo() const { return mem_op_info_; }
  bool IsLoad() const {
    return mem_op_info_ && mem_op_info_->access == MemAccess::kLoad;
  }

  /// Returns the positive LLVM latency recorded for a load or store when
  /// the graph was built. All other nodes have zero memory latency.
  int GetLlvmLatency() const { return llvm_latency_; }
  /// This op's latency under `setting`. 0 unless it's a load or store.
  int GetLatency(LatencySetting setting) const {
    if (kind_ != MemoryNodeKind::kMemOp) {
      return 0;
    }
    return setting == LatencySetting::kUnit ? 1 : llvm_latency_;
  }

  /// The loads whose data this node reads. Non-empty exactly when
  /// this node is a user, whatever its kind: a load whose address comes from
  /// another load's data has kind kMemOp and a non-empty list.
  ArrayRef<MemoryNode *> GetLoadsUsed() const { return loads_used_; }

  ArrayRef<MemoryEdge> Successors() const { return successors_; }
  ArrayRef<MemoryEdge> Predecessors() const { return predecessors_; }

private:
  // Only MemoryGraph fills nodes in, while building the graph. Everything else
  // gets the read-only accessors above, so a node can't change once the graph
  // is built. ScheduleGraph does the same for ScheduleNode.
  friend class MemoryGraph;

  int id_ = -1;
  int topo_index_ = -1;
  MemoryNodeKind kind_ = MemoryNodeKind::kUserOnly;
  const ScheduleNode *original_node_ = nullptr;
  const MachineInstr *original_instr_ = nullptr;
  std::optional<MemOpInfo> mem_op_info_;
  int llvm_latency_ = 0;
  SmallVector<MemoryNode *, 4> loads_used_;
  SmallVector<MemoryEdge, 4> successors_;
  SmallVector<MemoryEdge, 4> predecessors_;
};

/// The role one node of the original graph plays in the memory graph: a
/// memory op (with its latency), a barrier, or neither. Whether it's a user
/// isn't part of this; the build works that out from the graph's edges.
struct NodeRole {
  std::optional<MemOpInfo> mem_op;  // set if a load or store
  int llvm_latency = 0;             // Must be positive when mem_op is set.
  bool is_barrier = false;
};

/// One MLP with its parts (MLP doc, sections 2.3 and 2.4).
struct MlpMeasure {
  int summed_load_flight_time = 0;  // each tracked load's flight time, added up
  int any_load_in_flight_time = 0;  // time during which any tracked load is in
                                    // flight
  float mlp = 0;                    // summed / any; 0 when any is 0
};

/// When one memory op is in flight: from start_time until stop_time.
struct MemOpFlight {
  int start_time;
  int stop_time;
};

/// The MLP of a set of flights (MLP doc, section 2.3). Time when two flights
/// overlap counts twice in the summed time and once in the "any" time.
MlpMeasure MeasureMlp(std::vector<MemOpFlight> flights);

/// The region's memory work with every op started as early as the edges allow
/// (design doc section 4). No order finishes sooner than elapsed_time. Its MLP
/// is the highest any order can get only when every load in the graph is
/// tracked.
struct IdealScore {
  MlpMeasure latency_based_mlp;  // each tracked load in flight from its start
                                 // time until its start time plus its latency
  int elapsed_time = 0;          // when the last load's data is back

  // The earliest time each node can start, indexed by MemoryNode::GetId().
  std::vector<int> earliest_start_by_node_id;
};

/// One order's memory work, walked through the wait queues (design doc
/// section 5). Its MLPs count only the tracked loads. Its timing counts every
/// op.
struct OrderScore {
  // Each tracked load in flight from its issue time until the first node
  // whose waits cover it issues. A FLAT in both queues is covered once per
  // queue, and is in flight until the later of the two.
  MlpMeasure use_based_mlp;

  // Each tracked load in flight from its issue time until its issue time plus
  // its latency. This is the one to compare with IdealScore's.
  MlpMeasure latency_based_mlp;

  // When the sink issues: once its waits for every load have ended.
  int elapsed_time = 0;

  // The most ops each queue held at once, and the most tracked loads.
  int peak_vmcnt_entries = 0;
  int peak_lgkmcnt_entries = 0;
  int peak_vmcnt_tracked_entries = 0;
  int peak_lgkmcnt_tracked_entries = 0;
};

/// What happened at one node of ScoreOrder's walk. For tests and debugging.
struct WalkStep {
  const MemoryNode *node = nullptr;

  // When the walk reached the node: the issue time of the node before it, or
  // 0 for the first node.
  int issue_wait_begin_time = 0;

  // Whether cautious mode was on when the node's waits were decided, which
  // makes every one of them a drain.
  bool cautious = false;

  // When the node issued, after its waits.
  int issue_time = 0;

  // The ops the node's waits popped from the queues. A FLAT in both queues
  // can be listed twice, once per queue.
  std::vector<const MemoryNode *> popped;
};

/// A memory tier is a group of MemoryGraph nodes that must all be scheduled
/// before any node in a later tier. Within a tier, the scheduler can choose
/// any order that respects the original dependencies.
///
/// MemoryTiers records one entry per node, including the sink. Each entry
/// is a tier number starting at zero or kUntiered if the node has no
/// additional ordering constraints from tiers.
struct MemoryTiers {
  static constexpr int kUntiered = -1;
  std::vector<int> tier_by_node_id;  // indexed by MemoryNode::GetId()

  /// The load types used to construct these tiers. With std::nullopt,
  /// every memory graph node gets a tier.
  std::optional<LoadTypes> load_types;
};

/// A graph of one region's memory ops (design doc section 3). Organized like
/// ScheduleGraph: nodes reserved up front so pointers into them stay valid,
/// edges hold node pointers, and each node stores its own id and topo index.
class MemoryGraph {
public:
  /// Builds the region's memory graph. Uses the subtarget from `original`
  /// to classify memory operations and checks for barriers. This may
  /// compute reachability in `original`, which is why it isn't const.
  static std::unique_ptr<MemoryGraph> Build(ScheduleGraph &original);

  /// The same build, using `role_classifier` to give each node its role. Build
  /// calls this; tests call it directly with their own roles, since test
  /// graphs have no real instructions for ClassifyMemOp to look at.
  static std::unique_ptr<MemoryGraph> BuildWithRoleClassifier(
      ScheduleGraph &original,
      function_ref<NodeRole(const ScheduleNode &)> role_classifier);

  /// Takes a full schedule of the original graph and returns its memory nodes
  /// in that order, ending with the sink. Used to score the real schedule.
  std::vector<const MemoryNode *>
  OrderFromSchedule(ArrayRef<const ScheduleNode *> schedule) const;

  /// The region's ideal under `setting`: the best its memory work could do,
  /// held back only by the edges (design doc section 4), and by each barrier
  /// waiting for the memory ops that must come before it to finish. Its MLP
  /// counts only the loads `load_types` picks. Its timing counts
  /// every op.
  IdealScore ScoreIdeal(LatencySetting setting,
                        const LoadTypes &load_types) const;

  /// Assigns every node its earliest tier. A node can share a tier with
  /// a predecessor unless it must wait for that predecessor to finish.
  /// A direct user waits for the load that produces its input. A barrier
  /// waits for every memory operation the graph requires to precede it.
  MemoryTiers GetIdealTiers() const;

  /// Assigns tiers to the selected loads, their direct users (including
  /// the sink), and barriers that must follow a selected load. Only waits
  /// for selected loads require a later tier. All other nodes keep their
  /// original dependencies and get MemoryTiers::kUntiered.
  MemoryTiers GetIdealTiers(const LoadTypes &load_types) const;

  /// The ideal tiers as a structure on the ScheduleGraph this graph was
  /// built from.
  ScheduleTiers GetIdealTiersInOriginalGraph() const;

  /// Returns the ideal tiers for `load_types`. Each tier lists the
  /// graph-local IDs of its instructions in the original ScheduleGraph
  /// (the format accepted by ScheduleGraph::EnforceMemoryTiers).
  ScheduleTiers GetIdealScheduleTiers(const LoadTypes &load_types) const;

  /// Returns a copy of `current` with `load` one tier later. Other
  /// instructions move only as far as their dependencies require.
  /// For example, suppose an add depends only on this load. Moving the
  /// load from tier 0 to tier 1 pushes the add from tier 1 to tier 2.
  /// If the add was already in tier 2, it stays there.
  ///
  /// `current` must come from this MemoryGraph. `load` must be a selected
  /// load in the original ScheduleGraph or a clone with the same graph-local
  /// IDs. A move that leaves an empty tier, or leaves any tier but the last
  /// without a selected load, is a fatal error.
  ScheduleTiers BumpLoadToNextTier(const ScheduleTiers &current,
                                   const ScheduleNode &load) const;

  /// Returns the tiers that `order` already has. `order` is a full schedule of
  /// the original ScheduleGraph. A new tier starts at the first instruction
  /// that has to wait for a selected load of the current tier, so `order`
  /// obeys the result.
  ///
  /// For example, suppose an order issues loads A and B, then an add that uses
  /// A's result, then load C. A and B are in tier 0, and the add and C are in
  /// tier 1. C could share tier 0 if nothing makes it wait, but this order
  /// issues it too late for that.
  ScheduleTiers GetTiersOfOrder(ArrayRef<const ScheduleNode *> order,
                                const LoadTypes &load_types) const;

  /// Returns a copy of `current` where tier `tier` + 1 has joined tier `tier`,
  /// and every later tier is one earlier. Instructions that have to wait for a
  /// load stay behind in a later tier. In the example above, merging tiers 0
  /// and 1 puts A, B and C in tier 0. The add stays in tier 1 because it waits
  /// for A.
  ///
  /// Returns std::nullopt if the result has as many tiers with selected loads
  /// as `current`, because then the merge doesn't let us wait for memory fewer
  /// times. Otherwise, it has exactly one fewer.
  ///
  /// This only assigns tiers. It doesn't check whether an order that obeys
  /// them fits the registers. `current` must come from this MemoryGraph.
  std::optional<ScheduleTiers>
  GetMergedTiers(const ScheduleTiers &current, int tier) const;

  /// Walks `order` through the wait queues and scores it (design doc section
  /// 5). `order` must hold every node of this graph once, each after its
  /// predecessors, so the sink is last; this fails hard otherwise.
  /// OrderFromSchedule gives such an order from a full schedule. The MLPs
  /// count only the loads `load_types` picks. The timing counts every
  /// op. If `steps` isn't null, it's filled with one WalkStep per node of
  /// `order`.
  OrderScore ScoreOrder(ArrayRef<const MemoryNode *> order,
                        LatencySetting setting,
                        const LoadTypes &load_types,
                        std::vector<WalkStep> *steps = nullptr) const;

  /// ScoreOrder on the memory nodes of `schedule`, a full schedule of the
  /// original graph this graph was built from (OrderFromSchedule). Used to
  /// score a region's schedule as it stands.
  OrderScore ScoreSchedule(ArrayRef<const ScheduleNode *> schedule,
                           LatencySetting setting,
                           const LoadTypes &load_types,
                           std::vector<WalkStep> *steps = nullptr) const;

  ArrayRef<MemoryNode> Nodes() const { return nodes_; }
  ArrayRef<MemoryNode *> GetTopoOrder() const { return topo_order_; }
  const MemoryNode *GetSink() const { return sink_; }

  /// Returns the memory node for this exact ScheduleNode. Returns nullptr
  /// for a node from a clone or an instruction outside the memory graph.
  const MemoryNode *GetMemoryNode(const ScheduleNode *original_node) const;

  /// Looks up an instruction by its graph-local ID in the original
  /// ScheduleGraph or any of its clones. Returns nullptr if the instruction
  /// has no memory node. Unrelated graphs can assign the same ID to
  /// different instructions.
  const MemoryNode *GetMemoryNodeByGraphLocalId(int graph_local_id) const;

  MemoryGraph(const MemoryGraph &) = delete;
  MemoryGraph &operator=(const MemoryGraph &) = delete;

private:
  MemoryGraph() = default;

  /// Computes the earliest tiers allowed by the graph's dependencies.
  /// When `load_types` is null, every node gets a tier.
  /// When `load_types` is non-null, only the selected loads and nodes
  /// that wait for them get tiers.
  MemoryTiers ComputeIdealTiers(const LoadTypes *load_types) const;

  /// Maps graph-local instruction IDs to memory node IDs. The sink has
  /// no instruction, so its tier must be derived from its predecessors.
  MemoryTiers ToMemoryTiers(const ScheduleTiers &tiers) const;

  /// Groups graph-local instruction IDs by tier and counts the tiers
  /// containing a selected load. Omits the sink and untiered nodes.
  ScheduleTiers ToScheduleTiers(const MemoryTiers &tiers) const;

  /// Moves `load` to `target_tier` and propagates the change to its
  /// descendants. The target may be a new tier. Moving a load earlier
  /// is a fatal error.
  MemoryTiers MoveLoadToTier(MemoryTiers tiers, const MemoryNode &load,
                             int target_tier) const;

  /// Visits nodes in topological order and raises each assigned tier just
  /// enough to satisfy the node's dependencies. Ideal tier construction
  /// starts each participating node at tier zero. When moving a load,
  /// start from the current tiers to preserve previous moves.
  void PropagateTierConstraints(MemoryTiers &tiers) const;

  /// Adds a node. A kMemOp requires `mem_op_info` and a strictly positive
  /// `llvm_latency`. AddNode reports a fatal error if either is missing
  /// or the latency is nonpositive. Other nodes must omit `mem_op_info`
  /// and receive zero memory latency. Only the sink lacks an original node.
  /// Reallocating nodes_ would invalidate pointers between nodes, so this
  /// also fails if the reserved space runs out.
  MemoryNode &AddNode(MemoryNodeKind kind, const ScheduleNode *original_node,
                      std::optional<MemOpInfo> mem_op_info = std::nullopt,
                      int llvm_latency = 0);
  void AddEdge(MemoryNode &from, MemoryNode &to, bool waits_for_data);

  // The build's steps, called in this order by BuildWithRoleClassifier.

  /// Computes the original graph's topological order and reachability if they
  /// haven't been yet. This graph's order and edges are taken from them.
  static void PrepareOriginalGraph(ScheduleGraph &original);
  /// Adds a node for each memory op and each barrier.
  void AddMemOpAndBarrierNodes(
      const ScheduleGraph &original,
      function_ref<NodeRole(const ScheduleNode &)> role_classifier);
  /// Adds the users: nodes that read a load's data.
  void AddUsers(const ScheduleGraph &original);
  /// Adds one edge per pair where the original graph says B must come after A.
  void AddEdges(const ScheduleGraph &original);
  /// Adds the sink, after every node and a user of every load.
  void AddSink();
  /// Sorts the nodes into topological order and sets each node's topo index.
  /// The order is the original nodes' topological order, with the sink last.
  void ComputeTopologicalOrder();

  std::vector<MemoryNode> nodes_;
  std::vector<MemoryNode *> topo_order_;
  MemoryNode *sink_ = nullptr;

  /// Indexed by ScheduleNode::GetGraphLocalId(). Entries for instructions
  /// outside the memory graph are nullptr.
  std::vector<MemoryNode *> memory_node_by_graph_local_id_;
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEMORYGRAPH_H
