//===- NodeRegInfo.cpp - Pre-extracted per-node register info -------------===//
//
// jbaile
//
// Implementation of the NodeRegInfoTable mutators and the production
// builder. The lane-mask extraction helpers (formerly local to
// GCNRegisterTracker.cpp) live here too — they're purely about
// extracting per-MachineOperand info, which conceptually belongs with
// the table rather than the tracker that consumes it.
//
//===----------------------------------------------------------------------===//

#include "NodeRegInfo.h"

#include "GCNRegPressure.h"
#include "SIRegisterInfo.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/DenseSet.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/ADT/Twine.h"
#include "llvm/ADT/bit.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include <utility>

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

namespace {

// ============================================================================
// Lane mask helpers
// ============================================================================
// Moved from GCNRegisterTracker.cpp. Local reimplementations of the
// static helpers in GCNRegPressure.cpp (getDefRegMask, getUsedRegMask)
// — same logic, same cases. File-local statics in this TU.

LaneBitmask GetDefMask(const MachineOperand &mo,
                       const MachineRegisterInfo &mri) {
  assert(mo.isDef() && mo.isReg() && mo.getReg().isVirtual());
  // Don't rely on read-undef flag — it may not be set correctly for
  // tentative schedules. See comment in GCNRegPressure.cpp.
  if (mo.getSubReg() == 0) {
    return mri.getMaxLaneMaskForVReg(mo.getReg());
  }
  return mri.getTargetRegisterInfo()->getSubRegIndexLaneMask(mo.getSubReg());
}

LaneBitmask GetUseMask(const MachineOperand &mo,
                       const MachineRegisterInfo &mri,
                       const LiveIntervals &lis) {
  assert(mo.isUse() && mo.isReg() && mo.getReg().isVirtual());

  if (auto sub_reg = mo.getSubReg()) {
    return mri.getTargetRegisterInfo()->getSubRegIndexLaneMask(sub_reg);
  }

  auto max_mask = mri.getMaxLaneMaskForVReg(mo.getReg());
  if (SIRegisterInfo::getNumCoveredRegs(max_mask) > 1) {
    return max_mask;
  }

  // Single-lane register: query LiveIntervals for the actual live
  // mask at this instruction. Subreg defs can be reordered but all
  // must dominate uses, so the live lane mask is schedule-invariant.
  auto si = lis.getInstructionIndex(*mo.getParent()).getBaseIndex();
  return getLiveLaneMask(mo.getReg(), si, lis, mri);
}

// The lanes in `mask`, lowest first. Each is a mask with one bit set.
SmallVector<LaneBitmask, 8> SplitIntoLanes(LaneBitmask mask) {
  SmallVector<LaneBitmask, 8> lanes;
  while (mask.any()) {
    const LaneBitmask lane =
        LaneBitmask::getLane(llvm::countr_zero(mask.getAsInteger()));
    lanes.push_back(lane);
    mask &= ~lane;
  }
  return lanes;
}

// ============================================================================
// Per-node extraction
// ============================================================================

void ExtractFromMachineInstr(const ScheduleNode *node,
                             NodeRegInfoTable &table,
                             const MachineRegisterInfo &mri,
                             const LiveIntervals &lis) {
  const MachineInstr &mi = *node->GetSUnit()->getInstr();

  // Defs: skip non-virtual. Dead defs go in their own list.
  for (const MachineOperand &mo : mi.all_defs()) {
    if (!mo.getReg().isVirtual()) {
      continue;
    }
    const LaneBitmask mask = GetDefMask(mo, mri);
    if (mo.isDead()) {
      table.AddDeadDef(node, mo.getReg().id(), mask);
    } else {
      table.AddDef(node, mo.getReg().id(), mask);
    }
  }

  // Uses: skip non-virtual. Also skip operands that are syntactically
  // uses but don't actually read the register (undef flag — appears
  // as an implicit use to keep the live range alive for the register
  // allocator, but no hardware read occurs).
  for (const MachineOperand &mo : mi.operands()) {
    if (!mo.isReg() || !mo.getReg().isVirtual()) {
      continue;
    }
    if (!mo.isUse() || !mo.readsReg()) {
      continue;
    }
    table.AddUse(node, mo.getReg().id(), GetUseMask(mo, mri, lis));
  }
}

void ExtractFromNodeRegLists(const ScheduleNode *node,
                             NodeRegInfoTable &table) {
  for (const RegWithLaneMask &rm : node->RegDefs()) {
    if (!rm.reg.isVirtual()) {
      continue;
    }
    table.AddDef(node, rm.reg.id(), rm.mask);
  }
  for (const RegWithLaneMask &rm : node->RegUses()) {
    if (!rm.reg.isVirtual()) {
      continue;
    }
    table.AddUse(node, rm.reg.id(), rm.mask);
  }
}

// ============================================================================
// Numbering the values
// ============================================================================

// The graph's input order, as graph_local_ids: the entry node, the
// instructions, then the exit node.
//
// This relies on graph.Nodes() having the instructions in input order.
// ScheduleGraph::PopulateInputScheduleConstructor, which runs right after
// the table is built, stops with an error if they aren't.
std::vector<int> GetInputOrder(const ScheduleGraph &graph) {
  std::vector<int> order;
  order.push_back(graph.GetEntryNode()->GetGraphLocalId());
  for (const ScheduleNode &node : graph.Nodes()) {
    if (node.IsRealInstruction()) {
      order.push_back(node.GetGraphLocalId());
    }
  }
  order.push_back(graph.GetExitNode()->GetGraphLocalId());
  return order;
}

// Stops with an error if a node is in `order` twice, or if a node with
// defs, dead defs or uses isn't in it. `entries` is the table's, indexed
// by graph_local_id.
void CheckNumberingOrder(ArrayRef<NodeRegInfo> entries, ArrayRef<int> order) {
  // No node can be in the order twice.
  DenseSet<int> graph_local_ids_in_order;
  for (int graph_local_id : order) {
    const bool is_new = graph_local_ids_in_order.insert(graph_local_id).second;
    if (!is_new) {
      report_fatal_error("NodeRegInfoTable::NumberValues: node " +
                         Twine(graph_local_id) + " is in the order twice");
    }
  }

  // Every node that reads or writes registers has to be in the order.
  for (int graph_local_id = 0;
       graph_local_id < static_cast<int>(entries.size()); ++graph_local_id) {
    const NodeRegInfo &info = entries[graph_local_id];
    const bool has_registers =
        !info.defs.empty() || !info.dead_defs.empty() || !info.uses.empty();
    if (has_registers && !graph_local_ids_in_order.contains(graph_local_id)) {
      report_fatal_error("NodeRegInfoTable::NumberValues: node " +
                         Twine(graph_local_id) +
                         " reads or writes registers but isn't in the order");
    }
  }
}

} // anonymous namespace

// ============================================================================
// NodeRegInfoTable
// ============================================================================

void NodeRegInfoTable::InsertOrMergeRegMask(
    SmallVectorImpl<RegMask> &reg_masks, unsigned reg, LaneBitmask mask) {
  auto it = llvm::find_if(reg_masks, [reg](const RegMask &existing) {
    return existing.reg == reg;
  });
  if (it != reg_masks.end()) {
    it->mask |= mask;
  } else {
    reg_masks.push_back({reg, mask});
  }
}

void NodeRegInfoTable::AddDef(int graph_local_id, unsigned reg,
                              LaneBitmask mask) {
  InsertOrMergeRegMask(entries_[graph_local_id].defs, reg, mask);
}

void NodeRegInfoTable::AddDeadDef(int graph_local_id, unsigned reg,
                                  LaneBitmask mask) {
  InsertOrMergeRegMask(entries_[graph_local_id].dead_defs, reg, mask);
}

void NodeRegInfoTable::AddUse(int graph_local_id, unsigned reg,
                              LaneBitmask mask) {
  InsertOrMergeRegMask(entries_[graph_local_id].uses, reg, mask);
}

void NodeRegInfoTable::NumberValues(ArrayRef<int> order) {
  if (!values_.empty()) {
    report_fatal_error(
        "NodeRegInfoTable::NumberValues: the table already has values");
  }
  CheckNumberingOrder(entries_, order);

  // Each register lane's id. The key is its register and its lane. A
  // register lane nothing has written yet isn't in the map.
  DenseMap<std::pair<unsigned, LaneBitmask::Type>, int> register_lane_to_id;

  // The id of each register lane's current value: the latest one written
  // to it.
  std::vector<int> register_lane_id_to_current_value_id;

  // Returns the register lane's id, adding it to the table if it's new.
  auto get_or_add_register_lane_id = [&](unsigned reg, LaneBitmask lane) {
    auto [it, is_new] = register_lane_to_id.try_emplace(
        {reg, lane.getAsInteger()}, GetNumRegisterLanes());
    if (is_new) {
      register_lanes_.push_back({reg, lane});
      // write_values replaces the -1.
      register_lane_id_to_current_value_id.push_back(-1);
    }
    return it->second;
  };

  // Writes a new value to each register lane in `def`: one register and
  // the lanes of it that are written.
  auto write_values = [&](int writer_graph_local_id, const RegMask &def) {
    for (LaneBitmask lane : SplitIntoLanes(def.mask)) {
      const int register_lane_id = get_or_add_register_lane_id(def.reg, lane);

      // Add the value to the table. Nothing has read it yet.
      const int value_id = GetNumValues();
      values_.push_back(
          {register_lane_id, writer_graph_local_id, /*reader_count=*/0});

      // Add it to the values its node writes.
      entries_[writer_graph_local_id].values_written.push_back(value_id);

      // Later reads of this register lane read this value.
      register_lane_id_to_current_value_id[register_lane_id] = value_id;
    }
  };

  // Reads the current value of each register lane in `use`: one register
  // and the lanes of it that are read. Skips any that nothing has written
  // yet.
  auto read_values = [&](int reader_graph_local_id, const RegMask &use) {
    for (LaneBitmask lane : SplitIntoLanes(use.mask)) {
      auto it = register_lane_to_id.find({use.reg, lane.getAsInteger()});
      if (it == register_lane_to_id.end()) {
        continue;
      }
      const int register_lane_id = it->second;
      const int value_id =
          register_lane_id_to_current_value_id[register_lane_id];

      // Count the read, and add the value to the ones its node reads.
      ++values_[value_id].reader_count;
      entries_[reader_graph_local_id].values_read.push_back(value_id);
    }
  };

  for (int graph_local_id : order) {
    const NodeRegInfo &info = entries_[graph_local_id];

    // Reads come before writes, so R = ADD 20, R reads R's old value.
    for (const RegMask &use : info.uses) {
      read_values(graph_local_id, use);
    }

    for (const RegMask &def : info.defs) {
      write_values(graph_local_id, def);
    }
    // TODO: Delete this loop in step 7 of AMDGPURegisterValuesPlan.md, when
    // dead defs go in the same list as the other defs.
    for (const RegMask &dead_def : info.dead_defs) {
      write_values(graph_local_id, dead_def);
    }
  }
}

void NodeRegInfoTable::CopyMemberValuesFromParent(
    const NodeRegInfoTable &parent_table,
    const DenseMap<int, int> &parent_id_to_subgraph_id) {
  if (!values_.empty()) {
    report_fatal_error("NodeRegInfoTable::CopyMemberValuesFromParent: the "
                       "table already has values");
  }

  // Copy the parent's register lanes and values, which keeps their ids.
  // The loops below set each value's writer and reader count.
  register_lanes_ = parent_table.register_lanes_;
  values_ = parent_table.values_;
  for (RegisterValue &value : values_) {
    value.writer_graph_local_id = -1;
    value.reader_count = 0;
  }

  // Each member reads and writes the same values as in the parent.
  for (const auto &[parent_id, subgraph_id] : parent_id_to_subgraph_id) {
    const NodeRegInfo &parent_info = parent_table.GetForGraphLocalId(parent_id);
    NodeRegInfo &info = entries_[subgraph_id];

    info.values_written = parent_info.values_written;
    for (int value_id : info.values_written) {
      values_[value_id].writer_graph_local_id = subgraph_id;
    }

    info.values_read = parent_info.values_read;
    for (int value_id : info.values_read) {
      ++values_[value_id].reader_count;
    }
  }
}

void NodeRegInfoTable::CopyValuesFromParent(
    const NodeRegInfoTable &parent_table,
    const DenseMap<int, int> &parent_id_to_subgraph_id,
    int entry_graph_local_id, int exit_graph_local_id) {
  CopyMemberValuesFromParent(parent_table, parent_id_to_subgraph_id);

  // Add the values the entry node writes and the exit node reads.
  for (int value_id = 0; value_id < GetNumValues(); ++value_id) {
    RegisterValue &value = values_[value_id];

    // So far, only members have been counted. Skip the value if none of
    // them reads or writes it.
    const bool member_writes = value.writer_graph_local_id != -1;
    const int member_reader_count = value.reader_count;
    if (!member_writes && member_reader_count == 0) {
      continue;
    }

    // Each value has one writer. If it isn't a member, it's outside the
    // subgraph, so the entry node writes the value here.
    if (!member_writes) {
      value.writer_graph_local_id = entry_graph_local_id;
      entries_[entry_graph_local_id].values_written.push_back(value_id);
    }

    // Simplification: if any node outside the subgraph reads the value, we
    // assume one of them runs after the subgraph. The exit node then reads
    // the value too, which keeps it live to the end. We don't check when
    // the outside readers run. If they all run before the subgraph, this
    // keeps the value live too long. The header has a possible tweak.
    //
    // The parent's reader count includes the outside readers, so if it's
    // higher than the members' count, there's at least one.
    const int parent_reader_count =
        parent_table.GetValue(value_id).reader_count;
    if (parent_reader_count > member_reader_count) {
      ++value.reader_count;
      entries_[exit_graph_local_id].values_read.push_back(value_id);
    }
  }
}

void NodeRegInfoTable::CopyValuesForWindow(
    const NodeRegInfoTable &parent_table,
    const DenseMap<int, int> &parent_id_to_subgraph_id,
    int entry_graph_local_id, int exit_graph_local_id, ArrayRef<int> live_in,
    ArrayRef<int> live_out) {
  // First, the instructions in the window. They write and read the same values
  // as in the parent.
  CopyMemberValuesFromParent(parent_table, parent_id_to_subgraph_id);

  // Then the entry node, which stands for everything before the window.
  for (int value_id : live_in) {
    values_[value_id].writer_graph_local_id = entry_graph_local_id;
    entries_[entry_graph_local_id].values_written.push_back(value_id);
  }

  // And the exit node, which stands for everything after it.
  for (int value_id : live_out) {
    ++values_[value_id].reader_count;
    entries_[exit_graph_local_id].values_read.push_back(value_id);
  }
}

NodeRegInfoTable NodeRegInfoTable::BuildForGraph(
    const ScheduleGraph &graph, const MachineFunction &mf,
    const LiveIntervals &lis) {
  // Size by graph_local_id count, not node count: the graph itself
  // consumes graph_local_id 0, then nodes take 1..N. Indexing
  // entries_[node.GetGraphLocalId()] for a top-level graph needs
  // capacity N+1 to cover the highest node id.
  NodeRegInfoTable table(graph.GetNumGraphLocalIds());
  const MachineRegisterInfo &mri = mf.getRegInfo();

  // Record each node's defs, dead defs and uses.
  for (const ScheduleNode &node : graph.Nodes()) {
    if (!node.IsSchedulingUnit()) {
      // Subgraph proxies are synthetic and have no register effect.
      // Leave their slot default-constructed (empty NodeRegInfo).
      continue;
    }

    SUnit *su = node.GetSUnit();
    if (su && su->getInstr()) {
      ExtractFromMachineInstr(&node, table, mri, lis);
    } else {
      ExtractFromNodeRegLists(&node, table);
    }
  }

  // Work out the values from them.
  table.NumberValues(GetInputOrder(graph));

  return table;
}
