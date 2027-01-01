//===- NodeRegInfo.h - Pre-extracted per-node register info ----*- C++ -*-===//
//
// jbaile
//
// Standalone container for the pre-extracted per-node register-operand
// info that drives GCNRegisterTracker. Holds one NodeRegInfo per
// scheduling-unit node, indexed by topo_index, plus a builder that
// computes the table once per graph from MachineInstrs.
//
// Lives in its own header so consumers that need only the table types
// (notably ScheduleGraph, which owns the per-region table) don't have
// to pull in the full GCNRegisterTracker header. Tracker construction
// then receives a const pointer to the graph's table instead of
// computing one itself, and NoHistoryClone in the tracker can share
// the table via pointer copy.
//
// Why a container class rather than a raw vector:
//   - Tests can construct an empty table for n nodes and populate it
//     with AddDef / AddUse / SetEntry without going through the
//     MachineInstr-driven production builder. Useful for staged DAGs
//     where the desired def/use pattern is what you want to control.
//   - Dedup logic (sub-register defs of the same vreg merge their
//     lane masks) is implemented once on the table's mutators rather
//     than duplicated in callers.
//   - Ownership is explicit: the table is a value, not a vector
//     somewhere on someone else's class.
//
// Every accessor and mutator that takes a topo_index also has a
// ScheduleNode* overload that forwards through node->GetTopoIndex().
// Callers usually have the node in hand and shouldn't have to remember
// to call GetTopoIndex().
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_NODEREGINFO_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_NODEREGINFO_H

#include "ScheduleGraph.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/MC/LaneBitmask.h"
#include <vector>

namespace llvm {

class LiveIntervals;
class MachineFunction;

namespace hierarchical_scheduler {

/// A register + lane mask pair. Used for pre-extracted defs and uses.
struct RegMask {
  unsigned reg;
  LaneBitmask mask;
};

/// One lane of one virtual register. `lane` is one bit of a
/// LaneBitmask.
struct RegisterLane {
  unsigned reg;
  LaneBitmask lane;
};

/// One write of one register lane. If the register lane is written
/// again, that's a new value.
///
/// Example: a 32-bit register has 2 lanes. If it's live-in and the
/// region rewrites it once, it has 4 values: 2 written by the entry
/// node and 2 written by the instruction.
struct RegisterValue {
  /// The register lane it's in: an index into the table's register
  /// lanes.
  int register_lane_id;

  /// The node that writes it. The entry node writes the live-in
  /// values. -1 if this is a subgraph's table and no node in the
  /// subgraph reads or writes the value (see CopyValuesFromParent).
  int writer_graph_local_id;

  /// How many nodes read it. The exit node reads the live-out values.
  /// 0 if nothing reads it.
  int reader_count;
};

/// Pre-extracted register info for one node. Defs are deduplicated
/// per register (sub-register defs of the same register have their
/// masks ORed). Dead defs (isDead()) are in `dead_defs` instead. Uses
/// and dead defs are similarly deduplicated.
struct NodeRegInfo {
  SmallVector<RegMask, 4> defs;
  SmallVector<RegMask, 4> uses;

  /// Defs that nothing reads. Only NumberValues uses this list. It's
  /// separate because the code that reads `defs` needs dead defs left
  /// out.
  SmallVector<RegMask, 1> dead_defs;

  /// The values this node writes and reads, as indexes into the
  /// table's values. NumberValues fills these in, or
  /// CopyValuesFromParent for a subgraph. Each value is listed at most
  /// once per list. Unlike `defs`, `values_written` includes dead defs.
  SmallVector<int, 8> values_written;
  SmallVector<int, 8> values_read;
};

/// Per-region table of NodeRegInfo, indexed by graph_local_id.
/// graph_local_id is chosen over topo_index because it's stable —
/// assigned at node construction from the top-level graph's
/// dense counter and never reassigned. Topo order can be
/// recomputed (e.g., after InsertSubgraphProxies adds proxy
/// nodes) without invalidating table entries.
///
/// The table has two kinds of register info, because the pressure
/// tracker and the ILP tracker need different ones:
///   - Values: each node's `values_written` and `values_read`, and the
///     table's values and register lanes. GCNRegisterTracker uses only
///     these.
///   - Lists of registers and their lanes: each node's `defs`, `uses`
///     and `dead_defs`. IlpTracker uses `defs` and `uses`.
///
/// Outside of tests, IlpTracker is the only reason to keep the lists
/// after the table is built. The code that builds tables uses them
/// too, but doesn't need them kept:
///   - NumberValues makes a graph's values from its lists. Once it's
///     done, the values don't need the lists.
///   - For a subgraph, ComputeSubgraphRegisterBoundary uses the
///     parent's lists to work out the entry node's `defs` and the exit
///     node's `uses`. The subgraph's values don't depend on those:
///     CopyValuesFromParent gets them from the parent's values.
///
/// If IlpTracker is removed or changed to use values, step 7 of
/// AMDGPURegisterValuesPlan.md can take the lists out of the table.
/// NumberValues would still need them as input, but only while the
/// table is being built.
///
/// Built by BuildForGraph in production. Tests stage entries
/// manually via the empty constructor + AddDef / AddUse / SetEntry.
/// After post-construction graph mutations that add nodes, callers
/// must EnsureSize the table to graph.Size() so the new
/// graph_local_ids have valid slots.
///
/// Every graph_local_id-keyed method has a ScheduleNode* overload
/// that forwards through node->GetGraphLocalId().
class NodeRegInfoTable {
 public:
  /// Empty table sized for `n_nodes` (all entries default-constructed
  /// — no defs, no uses). Intended for tests that populate entries
  /// directly. Production callers should use BuildForGraph instead.
  explicit NodeRegInfoTable(int n_nodes) : entries_(n_nodes) {}

  /// Production builder: extract NodeRegInfo for every scheduling-unit
  /// node in `graph` from its MachineInstr (or RegDefs/RegUses for
  /// entry/exit nodes). Subgraph proxies leave their slot default-
  /// constructed (empty defs/uses) — they have no register effect.
  /// `mf` provides the MachineRegisterInfo + TargetRegisterInfo;
  /// `lis` is needed for accurate use-mask extraction on multi-lane
  /// registers.
  static NodeRegInfoTable BuildForGraph(const ScheduleGraph &graph,
                                        const MachineFunction &mf,
                                        const LiveIntervals &lis);

  int Size() const { return static_cast<int>(entries_.size()); }

  /// Grow the table by appending default-constructed entries until
  /// Size() == n. No-op if Size() >= n. Used by ScheduleGraph after
  /// post-construction node additions (e.g., InsertSubgraphProxies)
  /// to keep the table aligned with graph.Size(). Never shrinks —
  /// graphs only grow.
  void EnsureSize(int n) {
    if (Size() < n) {
      entries_.resize(n);
    }
  }

  const NodeRegInfo &GetForGraphLocalId(int graph_local_id) const {
    return entries_[graph_local_id];
  }
  const NodeRegInfo &GetForNode(const ScheduleNode *node) const {
    return GetForGraphLocalId(node->GetGraphLocalId());
  }

  /// The table's register lanes and values. Both are empty until
  /// NumberValues or CopyValuesFromParent is called.
  int GetNumRegisterLanes() const {
    return static_cast<int>(register_lanes_.size());
  }
  int GetNumValues() const { return static_cast<int>(values_.size()); }
  const RegisterLane &GetRegisterLane(int register_lane_id) const {
    return register_lanes_[register_lane_id];
  }
  const RegisterValue &GetValue(int value_id) const {
    return values_[value_id];
  }

  /// Append a def to the entry. If the entry already has a def for the
  /// same `reg`, the lane masks are OR'd together (matches the
  /// production dedup behavior). Otherwise a new entry is appended.
  void AddDef(int graph_local_id, unsigned reg, LaneBitmask mask);
  void AddDef(const ScheduleNode *node, unsigned reg, LaneBitmask mask) {
    AddDef(node->GetGraphLocalId(), reg, mask);
  }

  /// Append a dead def to the entry. Same dedup semantics as AddDef.
  void AddDeadDef(int graph_local_id, unsigned reg, LaneBitmask mask);
  void AddDeadDef(const ScheduleNode *node, unsigned reg, LaneBitmask mask) {
    AddDeadDef(node->GetGraphLocalId(), reg, mask);
  }

  /// Append a use to the entry. Same dedup semantics as AddDef.
  void AddUse(int graph_local_id, unsigned reg, LaneBitmask mask);
  void AddUse(const ScheduleNode *node, unsigned reg, LaneBitmask mask) {
    AddUse(node->GetGraphLocalId(), reg, mask);
  }

  /// Replace the entry wholesale. Useful for tests that have a
  /// complete NodeRegInfo prepared and don't want to add entries one
  /// at a time.
  void SetEntry(int graph_local_id, NodeRegInfo info) {
    entries_[graph_local_id] = std::move(info);
  }
  void SetEntry(const ScheduleNode *node, NodeRegInfo info) {
    SetEntry(node->GetGraphLocalId(), std::move(info));
  }

  /// Work out the table's values from its defs, dead defs and uses.
  /// Call this once, after adding all of them. For a subgraph's table,
  /// call CopyValuesFromParent instead.
  ///
  /// `order` is the input order, as graph_local_ids: the entry node,
  /// the instructions, then the exit node. Every node with defs, dead
  /// defs or uses must be in it exactly once. Subgraph proxies have
  /// none, so they can be left out.
  ///
  /// Going through `order`:
  ///   - A use reads the latest value written to each of its register
  ///     lanes. A register lane nothing has written yet is skipped.
  ///   - A def or dead def writes a new value to each of its register
  ///     lanes.
  /// A node's uses come before its defs, so R = ADD 20, R reads R's
  /// old value.
  ///
  /// Stops with an error if the table already has values, a node is in
  /// `order` twice, or a node that must be in `order` is missing.
  void NumberValues(ArrayRef<int> order);

  /// Fill in this subgraph table's values from its parent's table.
  /// Register lanes and values keep the parent's ids.
  ///
  /// Each member reads and writes the same values as in the parent.
  /// For each value that a member reads or writes:
  ///   - If no member writes it, the subgraph's entry node does.
  ///   - If any node outside the subgraph reads it, the subgraph's
  ///     exit node does too, so it stays live to the end of the
  ///     subgraph.
  /// No node in the subgraph reads or writes the other values, so the
  /// subgraph's tracker doesn't count them.
  ///
  /// Possible tweak: have the exit node read a value only if one of
  /// its outside readers is reachable from a member. Now, a value
  /// stays live to the end even if all its outside readers run before
  /// the subgraph.
  ///
  /// `parent_id_to_subgraph_id` has one entry per member: its
  /// graph_local_id in the parent, mapped to its graph_local_id in the
  /// subgraph. The entry and exit ids are the subgraph's.
  ///
  /// Stops with an error if this table already has values.
  void CopyValuesFromParent(const NodeRegInfoTable &parent_table,
                            const DenseMap<int, int> &parent_id_to_subgraph_id,
                            int entry_graph_local_id,
                            int exit_graph_local_id);

  /// Like CopyValuesFromParent, but for a window: a subgraph whose
  /// members are consecutive in some order of the parent's nodes. Since
  /// the rest of that order is known too, the caller can say exactly
  /// which values are live around the window:
  ///   - `live_in`: the values live just before the first member. The
  ///     subgraph's entry node writes them.
  ///   - `live_out`: the values live just after the last member. The
  ///     subgraph's exit node reads them.
  ///
  /// A value that no member reads or writes but that stays live
  /// throughout the window is in both. So unlike in
  /// CopyValuesFromParent, the subgraph's tracker counts it.
  void CopyValuesForWindow(const NodeRegInfoTable &parent_table,
                           const DenseMap<int, int> &parent_id_to_subgraph_id,
                           int entry_graph_local_id, int exit_graph_local_id,
                           ArrayRef<int> live_in, ArrayRef<int> live_out);

 private:
  /// The part that CopyValuesFromParent and CopyValuesForWindow share.
  /// Copies the parent's register lanes and values, and makes each member
  /// read and write the same ones as in the parent. The entry and exit
  /// nodes don't write or read any yet.
  void CopyMemberValuesFromParent(
      const NodeRegInfoTable &parent_table,
      const DenseMap<int, int> &parent_id_to_subgraph_id);

  /// Insert (reg, mask) into `reg_masks`, merging with an existing
  /// entry for the same `reg` by OR-ing the lane masks. If no entry
  /// for `reg` is present, append a new one. This is the shared
  /// dedup logic behind AddDef, AddDeadDef and AddUse — see their
  /// header comments for the motivating case (sub-register defs/uses
  /// of the same vreg, which should collapse to one entry with merged
  /// lane mask rather than several entries with the same `reg`).
  static void InsertOrMergeRegMask(SmallVectorImpl<RegMask> &reg_masks,
                                   unsigned reg, LaneBitmask mask);

  std::vector<NodeRegInfo> entries_;          // indexed by graph_local_id
  std::vector<RegisterLane> register_lanes_;  // indexed by register lane id
  std::vector<RegisterValue> values_;         // indexed by value id
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_NODEREGINFO_H
