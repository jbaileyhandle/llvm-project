//===- GCNRegisterTracker.cpp - GCN register pressure tracking ------------===//
//
// Implementation of GCNRegPressure-based register pressure tracking.
//
// See GCNRegisterTracker.h for design rationale and known limitations.
//
//===----------------------------------------------------------------------===//

#include "GCNRegisterTracker.h"
#include "HierarchicalConfig.h"
#include "NodeRegInfo.h"
#include "SIMachineFunctionInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/ADT/DenseSet.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

// ============================================================================
// Construction
// ============================================================================

GCNRegisterTracker GCNRegisterTracker::NoHistoryClone() const {
  return GCNRegisterTracker(*this, NoHistoryCloneTag{});
}

// Init lists below follow the class's member-declaration order to
// keep clang's -Wreorder-ctor quiet:
//   node_reg_info_table_, remaining_uses_, live_regs_, cur_pressure_,
//   ... (max_pressure_, occ_area_, undo_stack_, pressure_history_
//   default), ..., track_pressure_history_, mf_, st_, mfi_, mri_,
//   continuous_occupancy_scorer_.
GCNRegisterTracker::GCNRegisterTracker(const GCNRegisterTracker &source,
                                       NoHistoryCloneTag)
    : node_reg_info_table_(source.node_reg_info_table_),
      remaining_uses_(source.remaining_uses_),
      live_regs_(source.live_regs_),
      cur_pressure_(source.cur_pressure_),
      // max_pressure_, undo_stack_, pressure_history_ intentionally
      // default-constructed (no copy from source) — these are
      // history, not live state. BFS-DP probes via Schedule /
      // Unschedule on cloned PartitionNodes, but uses Schedule's
      // returned edge_peak directly rather than reading max_pressure_,
      // and the undo_stack_ is per-clone (Schedule pushes, Unschedule
      // pops, balanced within each clone's lifetime).
      track_pressure_history_(false),
      // occ_area_ and vgpr_spill_area_ reset to 0 (default member
      // init) — the clone accumulates fresh; BFS-DP reads them as
      // per-edge deltas.
      // test_mode_ and test_vgpr_deltas_ ARE live state (they define
      // what Schedule(node) does), so propagate to the clone. Without
      // this, a clone'd tracker silently falls back to RegDefs/RegUses
      // -driven pressure, which is wrong (and identically zero) for
      // synthetic test graphs with no per-node register info.
      test_mode_(source.test_mode_),
      test_vgpr_deltas_(source.test_vgpr_deltas_),
      mf_(source.mf_),
      st_(source.st_),
      mfi_(source.mfi_),
      mri_(source.mri_),
      continuous_occupancy_scorer_(source.continuous_occupancy_scorer_) {}

GCNRegisterTracker::GCNRegisterTracker(const ScheduleGraph &graph,
                                       const MachineFunction &mf,
                                       bool track_pressure_history)
    : node_reg_info_table_(&graph.GetNodeRegInfoTable()),
      track_pressure_history_(track_pressure_history),
      mf_(&mf),
      st_(&mf.getSubtarget<GCNSubtarget>()),
      mfi_(mf.getInfo<SIMachineFunctionInfo>()),
      mri_(&mf.getRegInfo()),
      continuous_occupancy_scorer_(&ContinuousOccupancyScorer::Get(*st_)) {
  CheckForFunctionCalls(mf);
  InitRemainingUses();
}

void GCNRegisterTracker::CheckForFunctionCalls(
    const MachineFunction &mf) {
  static DenseSet<const MachineFunction *> warned_functions;
  if (warned_functions.count(&mf)) {
    return;
  }
  if (mf.getFrameInfo().hasCalls()) {
    warned_functions.insert(&mf);
    llvm::outs() << "GCNRegisterTracker WARNING: function "
                 << mf.getName().str()
                 << " contains function calls. The callee's register "
                 << "usage is not visible to the scheduler, so "
                 << "register pressure and occupancy estimates may "
                 << "be optimistic.\n";
  }
}

void GCNRegisterTracker::InitRemainingUses() {
  // Walk every entry in the bound table once; for each use, bump
  // its register's count. Subgraph proxies and other no-register
  // nodes have empty uses vectors so they contribute nothing here.
  for (int i = 0; i < node_reg_info_table_->Size(); ++i) {
    for (const RegMask &use :
         node_reg_info_table_->GetForGraphLocalId(i).uses) {
      remaining_uses_[use.reg]++;
    }
  }
}

// ============================================================================
// Schedule / Unschedule
// ============================================================================

void GCNRegisterTracker::ProcessDefs(const NodeRegInfo &info,
                                     ScheduleStep &step) {
  for (const RegMask &def : info.defs) {
    auto &live_mask = live_regs_[def.reg];
    LaneBitmask prev_mask = live_mask;
    step.def_prev_masks.push_back({def.reg, prev_mask});
    live_mask |= def.mask;
    cur_pressure_.inc(def.reg, prev_mask, live_mask, *mri_);
  }
}

void GCNRegisterTracker::ProcessUses(const NodeRegInfo &info,
                                     ScheduleStep &step) {
  for (const RegMask &use : info.uses) {
    int &uses_left = remaining_uses_[use.reg];
    uses_left--;
    if (uses_left == 0) {
      // Last use — register dies.
      auto it = live_regs_.find(use.reg);
      if (it == live_regs_.end()) {
        report_fatal_error("GCNRegisterTracker: register %" +
                           Twine(Register::virtReg2Index(use.reg)) +
                           " killed but not in live set");
      }
      LaneBitmask prev_mask = it->second;
      step.kill_masks.push_back({use.reg, prev_mask});
      cur_pressure_.inc(use.reg, prev_mask, LaneBitmask::getNone(), *mri_);
      live_regs_.erase(it);
    }
  }
}

GCNRegPressure GCNRegisterTracker::Schedule(const ScheduleNode *node) {
  if (test_mode_) {
    TestSchedule(node);
    // Test-mode pressure has no transient bump (cur_pressure_ is
    // the delta-driven snapshot post-step).
    return cur_pressure_;
  }
  // Subgraph proxies have no register effect (synthetic node);
  // skip the pressure-update / undo-step path for them. The
  // returned edge peak is just the unchanged cur_pressure_.
  GCNRegPressure edge_peak;
  if (node->IsSchedulingUnit()) {
    ScheduleStep step;
    step.saved_max = max_pressure_;

    const NodeRegInfo &info =
        node_reg_info_table_->GetForNode(node);
    // Empty info (no defs and no uses) is valid — ProcessDefs /
    // ProcessUses loop zero times.
    if constexpr (kModel == PressureModel::kAMDGPU) {
      // Defs first, peak, then dying uses.
      ProcessDefs(info, step);
      // cur_pressure_ now holds the transient peak: old live + new
      // defs, before any uses die. This is the edge_peak we report.
      edge_peak = cur_pressure_;
      max_pressure_ = max(max_pressure_, cur_pressure_);
      ProcessUses(info, step);
    } else {
      // Dying uses first, then defs, then peak. In this model
      // the peak coincides with the post-Schedule cur_pressure_.
      ProcessUses(info, step);
      ProcessDefs(info, step);
      edge_peak = cur_pressure_;
      max_pressure_ = max(max_pressure_, cur_pressure_);
    }

    // Occupancy area under the curve: add this step's continuous
    // occupancy score (of cur_pressure_ after the step). Cheap table
    // lookup; consumers read occ_area_ only for the area-tiebreak
    // metric. Recorded on the step so Unschedule can subtract it.
    step.area_contribution = ContinuousScoreForPressure(cur_pressure_);
    occ_area_ += step.area_contribution;
    // VGPR spill area: add this step's above-spill-cap VGPR count
    // (cur_pressure_ - GetBufferedMaxVGPRs(floor), or 0 below cap). Cheap
    // subtract; consumers read vgpr_spill_area_ for spill-area-based
    // metrics. Recorded on the step so Unschedule can subtract it.
    step.vgpr_spill_area_contribution =
        static_cast<int>(GetCurVGPRCountAboveSpillCap());
    vgpr_spill_area_ += step.vgpr_spill_area_contribution;
    undo_stack_.push_back(std::move(step));
  } else {
    edge_peak = cur_pressure_;
  }

  // After any cur_pressure_ update (real path) or no-op (proxy
  // path), record the post-step pressure. "Pressure after step k"
  // semantics; lets PressureHistoryTracker derive postfix peaks
  // via suffix-max. Gated on opt-in: most callers don't read
  // GetPressureHistory and the push/pop is pure overhead for them.
  if (track_pressure_history_) {
    pressure_history_.push_back(cur_pressure_);
  }

  return edge_peak;
}

void GCNRegisterTracker::UndoDefs(const ScheduleStep &step) {
  // Reverse in LIFO order.
  for (int i = static_cast<int>(step.def_prev_masks.size()) - 1; i >= 0; --i) {
    auto [reg, prev_mask] = step.def_prev_masks[i];
    auto it = live_regs_.find(reg);
    LaneBitmask cur_mask = (it != live_regs_.end())
                               ? it->second
                               : LaneBitmask::getNone();
    // inc() is reversible: inc(reg, A, B) then inc(reg, B, A) is a no-op.
    cur_pressure_.inc(reg, cur_mask, prev_mask, *mri_);
    if (prev_mask.none()) {
      if (it != live_regs_.end()) {
        live_regs_.erase(it);
      }
    } else {
      live_regs_[reg] = prev_mask;
    }
  }
}

void GCNRegisterTracker::UndoUses(const NodeRegInfo &info,
                                  const ScheduleStep &step) {
  // Restore killed registers first, in reverse order.
  for (int i = static_cast<int>(step.kill_masks.size()) - 1; i >= 0; --i) {
    auto [reg, prev_mask] = step.kill_masks[i];
    // The register should not be in the live set — we erased it
    // during ProcessUses. If it is, something is out of sync.
    auto it = live_regs_.find(reg);
    if (it != live_regs_.end()) {
      report_fatal_error("GCNRegisterTracker: restoring killed register %" +
                         Twine(Register::virtReg2Index(reg)) +
                         " but it is already in live set");
    }
    cur_pressure_.inc(reg, LaneBitmask::getNone(), prev_mask, *mri_);
    live_regs_[reg] = prev_mask;
    remaining_uses_[reg]++;
  }

  // Re-increment remaining_uses for non-killing uses.
  for (const RegMask &use : info.uses) {
    bool was_killed = false;
    for (const auto &[killed_reg, mask] : step.kill_masks) {
      if (killed_reg == use.reg) {
        was_killed = true;
        break;
      }
    }
    if (!was_killed) {
      remaining_uses_[use.reg]++;
    }
  }
}

void GCNRegisterTracker::Unschedule(const ScheduleNode *node) {
  if (test_mode_) {
    TestUnschedule(node);
    return;
  }
  // Symmetric with Schedule: proxies were no-ops, so undo is also
  // a no-op for cur_pressure_. Pop pressure_history_ first — every
  // Schedule call (proxy or real) pushed an entry under the opt-in,
  // so every Unschedule pops one under the same opt-in.
  if (track_pressure_history_) {
    pressure_history_.pop_back();
  }
  if (!node->IsSchedulingUnit()) {
    return;
  }
  if (undo_stack_.empty()) {
    report_fatal_error("GCNRegisterTracker: Unschedule without matching "
                       "Schedule");
  }
  ScheduleStep step = std::move(undo_stack_.back());
  undo_stack_.pop_back();
  occ_area_ -= step.area_contribution;
  vgpr_spill_area_ -= step.vgpr_spill_area_contribution;

  const NodeRegInfo &info =
      node_reg_info_table_->GetForNode(node);
  // Empty info (no defs and no uses) is valid — UndoDefs / UndoUses
  // loop zero times. Their undo data structures in `step` are also
  // empty in that case, so the loops correctly do nothing.
  if constexpr (kModel == PressureModel::kAMDGPU) {
    // Schedule was: defs, peak, uses. Undo in reverse: uses, defs.
    UndoUses(info, step);
    UndoDefs(step);
  } else {
    // Schedule was: uses, defs, peak. Undo in reverse: defs, uses.
    UndoDefs(step);
    UndoUses(info, step);
  }

  max_pressure_ = step.saved_max;
}

// ============================================================================
// Test mode
// ============================================================================

void GCNRegisterTracker::EnableTestModeForTest(
    const std::vector<int> &per_node_vgpr_deltas) {
  if (!undo_stack_.empty() || !test_vgpr_deltas_.empty()) {
    report_fatal_error("GCNRegisterTracker::EnableTestModeForTest must be "
                       "called once, before any Schedule()");
  }
  test_mode_ = true;
  test_vgpr_deltas_ = per_node_vgpr_deltas;
  // cur_pressure_ / max_pressure_ already start at zero from
  // construction; pressure_history_ already empty. Nothing else
  // to reset.
}

void GCNRegisterTracker::TestSchedule(const ScheduleNode *node) {
  // Apply the per-node VGPR delta to cur_pressure_ via the scalar
  // GCNRegPressure constructor. The rest of the production state
  // tracking (max_pressure_, occ_area_, pressure_history_,
  // undo_stack_) updates the same way as the production path so
  // consumers (GetMetricScore, GetContinuousOccupancyScore,
  // GetContinuousOccupancyArea, etc.) read synthetic values
  // transparently.
  ScheduleStep step;
  step.saved_max = max_pressure_;
  int new_vgpr = static_cast<int>(cur_pressure_.getVGPRNum(false)) +
                 test_vgpr_deltas_[node->GetTopoIndex()];
  if (new_vgpr < 0) {
    report_fatal_error("GCNRegisterTracker test mode: synthetic VGPR went "
                       "negative; check delta values");
  }
  cur_pressure_ = GCNRegPressure(static_cast<unsigned>(new_vgpr));
  max_pressure_ = max(max_pressure_, cur_pressure_);
  step.area_contribution = ContinuousScoreForPressure(cur_pressure_);
  occ_area_ += step.area_contribution;
  step.vgpr_spill_area_contribution =
      static_cast<int>(GetCurVGPRCountAboveSpillCap());
  vgpr_spill_area_ += step.vgpr_spill_area_contribution;
  undo_stack_.push_back(std::move(step));
  if (track_pressure_history_) {
    pressure_history_.push_back(cur_pressure_);
  }
}

void GCNRegisterTracker::TestUnschedule(const ScheduleNode *node) {
  if (track_pressure_history_) {
    pressure_history_.pop_back();
  }
  if (undo_stack_.empty()) {
    report_fatal_error("GCNRegisterTracker test mode: TestUnschedule without "
                       "matching TestSchedule");
  }
  ScheduleStep step = std::move(undo_stack_.back());
  undo_stack_.pop_back();
  occ_area_ -= step.area_contribution;
  vgpr_spill_area_ -= step.vgpr_spill_area_contribution;
  max_pressure_ = step.saved_max;
  int new_vgpr = static_cast<int>(cur_pressure_.getVGPRNum(false)) -
                 test_vgpr_deltas_[node->GetTopoIndex()];
  if (new_vgpr < 0) {
    report_fatal_error("GCNRegisterTracker test mode: VGPR went negative on "
                       "TestUnschedule (delta sign error?)");
  }
  cur_pressure_ = GCNRegPressure(static_cast<unsigned>(new_vgpr));
}

// ============================================================================
// Occupancy
// ============================================================================

int GCNRegisterTracker::ContinuousScoreForPressure(
    const GCNRegPressure &rp) const {
  return continuous_occupancy_scorer_->Score(
      static_cast<int>(rp.getVGPRNum(st_->hasGFX90AInsts())),
      static_cast<int>(rp.getSGPRNum()));
}

int GCNRegisterTracker::GetContinuousOccupancyScore() const {
  return ContinuousScoreForPressure(max_pressure_);
}

unsigned GCNRegisterTracker::GetRegisterOnlyOccupancy() const {
  return GetBufferedOccupancy(*st_, max_pressure_);
}

unsigned GCNRegisterTracker::GetLaunchFloorClampedRegisterOnlyOccupancy() const {
  return std::max(GetRegisterOnlyOccupancy(), GetLaunchOccupancyFloor());
}

bool GCNRegisterTracker::IsVGPRInSpillRegime(const GCNSubtarget &st,
                                             unsigned launch_floor,
                                             const GCNRegPressure &pressure) {
  return pressure.getVGPRNum(st.hasGFX90AInsts()) >
         GetBufferedMaxVGPRs(st, launch_floor);
}

bool GCNRegisterTracker::IsSGPRInSpillRegime(const GCNSubtarget &st,
                                             unsigned launch_floor,
                                             const GCNRegPressure &pressure) {
  return pressure.getSGPRNum() > GetBufferedMaxSGPRs(st, launch_floor);
}

unsigned GCNRegisterTracker::GetBufferedMaxVGPRs(const GCNSubtarget &st,
                                                 unsigned occupancy) {
  // The hardware limit at this occupancy, and the VGPRs to keep free below it.
  const int hardware_limit = static_cast<int>(st.getMaxNumVGPRs(occupancy));
  const int buffer = HierarchicalConfig::Get().registers.vgpr_buffer;

  // In int, so a buffer larger than the limit gives 0 rather than wrapping.
  return static_cast<unsigned>(std::max(hardware_limit - buffer, 0));
}

unsigned GCNRegisterTracker::GetBufferedMaxSGPRs(const GCNSubtarget &st,
                                                 unsigned occupancy) {
  // The hardware limit at this occupancy, and the SGPRs to keep free below it.
  const int hardware_limit = static_cast<int>(
      st.getMaxNumSGPRs(occupancy, /*Addressable=*/true));
  const int buffer = HierarchicalConfig::Get().registers.sgpr_buffer;

  // In int, so a buffer larger than the limit gives 0 rather than wrapping.
  return static_cast<unsigned>(std::max(hardware_limit - buffer, 0));
}

unsigned GCNRegisterTracker::GetBufferedOccupancy(
    const GCNSubtarget &st, const GCNRegPressure &pressure) {
  const RegisterBufferConfig &buffers = HierarchicalConfig::Get().registers;

  // Each register file's count, with its buffer counted as in use. The
  // buffers are non-negative (HierarchicalConfig rejects negative ones).
  const unsigned vgpr_count = pressure.getVGPRNum(st.hasGFX90AInsts()) +
                              static_cast<unsigned>(buffers.vgpr_buffer);
  const unsigned sgpr_count =
      pressure.getSGPRNum() + static_cast<unsigned>(buffers.sgpr_buffer);

  // The same formula as GCNRegPressure::getOccupancy.
  return std::min(st.getOccupancyWithNumSGPRs(sgpr_count),
                  st.getOccupancyWithNumVGPRs(vgpr_count));
}

bool GCNRegisterTracker::IsCurVGPRInSpillRegime() const {
  return IsVGPRInSpillRegime(*st_, GetLaunchOccupancyFloor(), cur_pressure_);
}

bool GCNRegisterTracker::IsCurSGPRInSpillRegime() const {
  return IsSGPRInSpillRegime(*st_, GetLaunchOccupancyFloor(), cur_pressure_);
}

bool GCNRegisterTracker::IsCurInSpillRegime() const {
  return IsCurVGPRInSpillRegime() || IsCurSGPRInSpillRegime();
}

bool GCNRegisterTracker::IsPeakVGPRInSpillRegime() const {
  return IsVGPRInSpillRegime(*st_, GetLaunchOccupancyFloor(), max_pressure_);
}

bool GCNRegisterTracker::IsPeakSGPRInSpillRegime() const {
  return IsSGPRInSpillRegime(*st_, GetLaunchOccupancyFloor(), max_pressure_);
}

bool GCNRegisterTracker::IsPeakInSpillRegime() const {
  return IsPeakVGPRInSpillRegime() || IsPeakSGPRInSpillRegime();
}

unsigned GCNRegisterTracker::GetPeakVGPRNum() const {
  return max_pressure_.getVGPRNum(st_->hasGFX90AInsts());
}

unsigned GCNRegisterTracker::GetPeakSGPRNum() const {
  return max_pressure_.getSGPRNum();
}

// ---- Current-pressure helpers, relative to target's per-track limit ----
//
// SGPR helpers pass Addressable=true to getMaxNumSGPRs. That matches the
// SGPR cliff table baked into GCNSubtarget::getOccupancyWithNumSGPRs
// (the inverse direction used by GetRegisterOnlyOccupancy and the
// continuous-score table). Addressable=false would use a wider cap (112
// on GFX8+) that the occupancy computation does not honor, so an above-
// limit answer here would diverge from "this VGPR/SGPR count actually
// drops occupancy."
//
// Target occupancy comes from GetConfiguredMachineFunctionOccupancyTarget() rather than
// mfi_->getOccupancy() directly so shakedowns can override it via
// SetTargetOccupancyForTest. Production always sees the live MFI value.

bool GCNRegisterTracker::IsCurVGPRCountAtOrBelowTargetLimit() const {
  return cur_pressure_.getVGPRNum(st_->hasGFX90AInsts()) <=
         GetBufferedMaxVGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
}

bool GCNRegisterTracker::IsCurVGPRCountAboveTargetLimit() const {
  return cur_pressure_.getVGPRNum(st_->hasGFX90AInsts()) >
         GetBufferedMaxVGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
}

unsigned GCNRegisterTracker::GetCurVGPRCountBelowTargetLimit() const {
  unsigned cur = cur_pressure_.getVGPRNum(st_->hasGFX90AInsts());
  unsigned limit =
      GetBufferedMaxVGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
  return (cur <= limit) ? (limit - cur) : 0;
}

unsigned GCNRegisterTracker::GetCurVGPRCountAboveTargetLimit() const {
  unsigned cur = cur_pressure_.getVGPRNum(st_->hasGFX90AInsts());
  unsigned limit =
      GetBufferedMaxVGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
  return (cur > limit) ? (cur - limit) : 0;
}

bool GCNRegisterTracker::IsCurSGPRCountAtOrBelowTargetLimit() const {
  return cur_pressure_.getSGPRNum() <=
         GetBufferedMaxSGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
}

bool GCNRegisterTracker::IsCurSGPRCountAboveTargetLimit() const {
  return cur_pressure_.getSGPRNum() >
         GetBufferedMaxSGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
}

unsigned GCNRegisterTracker::GetCurSGPRCountBelowTargetLimit() const {
  unsigned cur = cur_pressure_.getSGPRNum();
  unsigned limit =
      GetBufferedMaxSGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
  return (cur <= limit) ? (limit - cur) : 0;
}

unsigned GCNRegisterTracker::GetCurSGPRCountAboveTargetLimit() const {
  unsigned cur = cur_pressure_.getSGPRNum();
  unsigned limit =
      GetBufferedMaxSGPRs(*st_, GetConfiguredMachineFunctionOccupancyTarget());
  return (cur > limit) ? (cur - limit) : 0;
}

// ---- Current-pressure helpers, relative to per-track spill cap ----
//
// Spill cap = per-track register limit at the occupancy floor
// (GetLaunchOccupancyFloor()), less the registers.* buffer. Counts above
// this cap are the per-step magnitude of actual spilling. Cap formulas
// match the floor-cap-based spill predicates above
// (GetBufferedMaxVGPRs(floor) / GetBufferedMaxSGPRs(floor)) so the
// bool-version / magnitude-version pair stays self-consistent.

unsigned GCNRegisterTracker::GetCurVGPRCountBelowSpillCap() const {
  unsigned cur = cur_pressure_.getVGPRNum(st_->hasGFX90AInsts());
  unsigned cap = GetBufferedMaxVGPRs(*st_, GetLaunchOccupancyFloor());
  return (cur <= cap) ? (cap - cur) : 0;
}

unsigned GCNRegisterTracker::GetCurVGPRCountAboveSpillCap() const {
  unsigned cur = cur_pressure_.getVGPRNum(st_->hasGFX90AInsts());
  unsigned cap = GetBufferedMaxVGPRs(*st_, GetLaunchOccupancyFloor());
  return (cur > cap) ? (cur - cap) : 0;
}

unsigned GCNRegisterTracker::GetPeakVGPRCountAboveSpillCap() const {
  int above = static_cast<int>(GetPeakVGPRNum()) -
              static_cast<int>(GetBufferedMaxVGPRs(*st_, GetLaunchOccupancyFloor()));
  return static_cast<unsigned>(std::max(above, 0));
}

unsigned GCNRegisterTracker::GetCurSGPRCountBelowSpillCap() const {
  unsigned cur = cur_pressure_.getSGPRNum();
  unsigned cap = GetBufferedMaxSGPRs(*st_, GetLaunchOccupancyFloor());
  return (cur <= cap) ? (cap - cur) : 0;
}

unsigned GCNRegisterTracker::GetCurSGPRCountAboveSpillCap() const {
  unsigned cur = cur_pressure_.getSGPRNum();
  unsigned cap = GetBufferedMaxSGPRs(*st_, GetLaunchOccupancyFloor());
  return (cur > cap) ? (cur - cap) : 0;
}

int GCNRegisterTracker::GetScalarScore(const ScoreRecipe &recipe) const {
  if (recipe.NumSlots() != 1) {
    report_fatal_error(
        "GCNRegisterTracker::GetScalarScore: recipe must be single-"
        "slot; this function returns the polarity-applied value of "
        "the only slot and would silently drop tiebreak slots");
  }
  const MetricSlot &slot = *recipe.slots[0];
  int64_t raw = 0;
  switch (slot.dim) {
  case ScoreDimension::kRegisterOcc:
    raw = GetRegisterOnlyOccupancy();
    break;
  case ScoreDimension::kContinuousOccScore:
    raw = GetContinuousOccupancyScore();
    break;
  case ScoreDimension::kContinuousOccArea:
    raw = GetContinuousOccupancyArea();
    break;
  case ScoreDimension::kVgprSpillArea:
    raw = GetVGPRSpillArea();
    break;
  case ScoreDimension::kVgprSpillPeak:
    raw = GetPeakVGPRCountAboveSpillCap();
    break;
  default:
    report_fatal_error(
        "GCNRegisterTracker::GetScalarScore: slot dim is not pressure-"
        "side; length / ILP scores live on their own trackers");
  }
  return static_cast<int>(ApplyPolarity(raw, slot.pol));
}

unsigned GCNRegisterTracker::GetConfiguredMachineFunctionOccupancyTarget() const {
  // Reads MFI's current occupancy target (the kernel's chosen waves/SIMD,
  // initially computed and then lowered by limitOccupancy / raised by
  // increaseOccupancy as scheduling passes update it), unless an artificial
  // target is in effect:
  //   - test_target_occupancy_override_ lets shakedowns drive consumers at a
  //     per-tracker synthetic target without mutating MFI (takes precedence).
  //   - occupancy.optimize_every_region_past_occupancy_target reports an
  //     unreachable target (kAboveHardwareMaxOccupancy) so the search is never
  //     "at target" and keeps minimizing register pressure on every region.
  if (test_target_occupancy_override_.has_value()) {
    return *test_target_occupancy_override_;
  }
  if (HierarchicalConfig::Get()
          .occupancy.optimize_every_region_past_occupancy_target) {
    return kAboveHardwareMaxOccupancy;
  }
  return mfi_->getOccupancy();
}

unsigned GCNRegisterTracker::GetLaunchOccupancyFloor() const {
  // Reads MFI's launch-time occupancy floor (the minimum waves/SIMD the
  // kernel can be launched at given its attributes). Honors
  // test_occupancy_floor_override_ so shakedowns can drive consumers at
  // synthetic floors without mutating MFI; in production the override is
  // always nullopt and the raw MFI value is returned.
  return test_occupancy_floor_override_.value_or(mfi_->getMinWavesPerEU());
}

int GCNRegisterTracker::ComputeAllFactorsOccupancy(
    const GCNSubtarget &st, const MachineFunction &mf,
    unsigned num_sgprs, unsigned num_vgprs) {
  const SIMachineFunctionInfo *mfi = mf.getInfo<SIMachineFunctionInfo>();
  unsigned occ = st.computeOccupancy(mf.getFunction(), mfi->getLDSSize(),
                                     num_sgprs, num_vgprs);
  return static_cast<int>(std::min(occ, mfi->getMaxWavesPerEU()));
}

int GCNRegisterTracker::ComputeNonRegisterOccupancy(
    const GCNSubtarget &st, const MachineFunction &mf) {
  return ComputeAllFactorsOccupancy(st, mf, /*num_sgprs=*/0,
                                    /*num_vgprs=*/0);
}

int GCNRegisterTracker::GetAllFactorsRegionOnlyOccupancy() const {
  return ComputeAllFactorsOccupancy(
      *st_, *mf_,
      max_pressure_.getSGPRNum(),
      max_pressure_.getVGPRNum(st_->hasGFX90AInsts()));
}

int GCNRegisterTracker::GetLaunchFloorClampedAllFactorsRegionOnlyOccupancy()
    const {
  return std::max(GetAllFactorsRegionOnlyOccupancy(),
                  static_cast<int>(GetLaunchOccupancyFloor()));
}

// ============================================================================
// Diagnostics
// ============================================================================

std::string
GCNRegisterTracker::DescribeRegOps(const ScheduleNode *node) const {
  const NodeRegInfo &info =
      node_reg_info_table_->GetForNode(node);
  if (info.defs.empty() && info.uses.empty()) {
    return "(no register ops)";
  }
  std::string result;

  if (!info.defs.empty()) {
    result += "defs: ";
    for (const RegMask &def : info.defs) {
      result += "%" + std::to_string(Register::virtReg2Index(def.reg));
      int covered = SIRegisterInfo::getNumCoveredRegs(def.mask);
      result += "(w" + std::to_string(covered) +
                " mask=0x" + Twine::utohexstr(def.mask.getAsInteger()).str() +
                ") ";
    }
  }

  if (!info.uses.empty()) {
    result += "uses: ";
    for (const RegMask &use : info.uses) {
      result += "%" + std::to_string(Register::virtReg2Index(use.reg));
      int covered = SIRegisterInfo::getNumCoveredRegs(use.mask);
      auto uses_it = remaining_uses_.find(use.reg);
      int remaining = (uses_it != remaining_uses_.end()) ? uses_it->second : 0;
      result += "(w" + std::to_string(covered) +
                " mask=0x" + Twine::utohexstr(use.mask.getAsInteger()).str() +
                " rem=" + std::to_string(remaining);
      if (remaining == 0) {
        result += " DEAD";
      }
      result += ") ";
    }
  }

  return result;
}

int GCNRegisterTracker::GetDefCount(const ScheduleNode *node) const {
  if (!node->IsSchedulingUnit()) {
    return 0;
  }
  const NodeRegInfo &info =
      node_reg_info_table_->GetForNode(node);
  return static_cast<int>(info.defs.size());
}

int GCNRegisterTracker::CountLastUses(const ScheduleNode *node) const {
  if (!node->IsSchedulingUnit()) {
    return 0;
  }
  const NodeRegInfo &info =
      node_reg_info_table_->GetForNode(node);
  int kills = 0;
  for (const RegMask &use : info.uses) {
    auto it = remaining_uses_.find(use.reg);
    if (it != remaining_uses_.end() && it->second == 1) {
      ++kills;
    }
  }
  return kills;
}

int GCNRegisterTracker::GetNetDefMinusLastUse(
    const ScheduleNode *node) const {
  return GetDefCount(node) - CountLastUses(node);
}

// ============================================================================
// Register composition
// ============================================================================

namespace {

// Adds one virtual register to `composition`, in its register file's group for
// its size. `live_mask` is its live lanes. AGPRs aren't counted (gfx906 has
// none).
void AddToComposition(Register reg, LaneBitmask live_mask,
                      const MachineRegisterInfo &mri,
                      RegisterComposition &composition) {
  // A register with no live lanes isn't live.
  if (live_mask.none()) {
    return;
  }

  const TargetRegisterClass *register_class = mri.getRegClass(reg);
  const auto *register_info =
      static_cast<const SIRegisterInfo *>(mri.getTargetRegisterInfo());

  // Its register file, by the rule GCNRegPressure::getRegKind uses (copied
  // here because that function is private): an SGPR class is an SGPR, an AGPR
  // class is skipped, and anything else is a VGPR.
  RegisterSizeGroups *groups = nullptr;
  if (register_info->isSGPRClass(register_class)) {
    groups = &composition.sgpr;
  } else if (register_info->isAGPRClass(register_class)) {
    return;
  } else {
    groups = &composition.vgpr;
  }

  // Its size in 32-bit registers, and the group for that size.
  const int size_in_bits =
      static_cast<int>(register_info->getRegSizeInBits(*register_class));
  const int size = size_in_bits / 32;
  RegisterSizeGroup *group = nullptr;
  for (RegisterSizeGroup &candidate : *groups) {
    if (candidate.size == size) {
      group = &candidate;
      break;
    }
  }
  if (group == nullptr) {
    report_fatal_error(
        Twine("GCNRegisterTracker: register class ") +
        register_info->getRegClassName(register_class) + " has " +
        Twine(size_in_bits) + " bits, which isn't a size in kRegisterSizes");
  }

  // Its live lanes, counted as GCNRegPressure::inc counts them: a 32-bit
  // register counts 1, and a wider one counts the 32-bit lanes its live mask
  // covers.
  const int live_lanes =
      (size_in_bits == 32)
          ? 1
          : static_cast<int>(SIRegisterInfo::getNumCoveredRegs(live_mask));

  group->virtual_register_count += 1;
  group->live_lanes += live_lanes;
}

} // namespace

RegisterComposition GCNRegisterTracker::ComputeEdgePeakComposition(
    const ScheduleNode *node) const {
  // Test mode follows made-up VGPR counts and tracks no registers.
  if (test_mode_) {
    report_fatal_error("GCNRegisterTracker::ComputeEdgePeakComposition: test "
                       "mode tracks no registers");
  }

  // The point is after the node's defs and before its dying uses, which is
  // where kAMDGPU records the peak.
  static_assert(kModel == PressureModel::kAMDGPU,
                "ComputeEdgePeakComposition assumes defs come before uses");

  // The live set at that point: everything live now, with each of the node's
  // defs adding its lanes, as ProcessDefs does. A subgraph proxy has no defs.
  LiveRegSet live_at_peak = live_regs_;
  if (node->IsSchedulingUnit()) {
    for (const RegMask &def : node_reg_info_table_->GetForNode(node).defs) {
      live_at_peak[def.reg] |= def.mask;
    }
  }

  // Add each live register to its register file's group for its size.
  RegisterComposition composition;
  for (const auto &[reg, mask] : live_at_peak) {
    AddToComposition(reg, mask, *mri_, composition);
  }
  return composition;
}

std::string GCNRegisterTracker::DescribePressure() const {
  std::string result;
  result += "cur: SGPR=" + std::to_string(cur_pressure_.getSGPRNum()) +
            " VGPR=" + std::to_string(cur_pressure_.getVGPRNum(false));
  result += "  peak: SGPR=" + std::to_string(max_pressure_.getSGPRNum()) +
            " VGPR=" + std::to_string(max_pressure_.getVGPRNum(false));
  return result;
}
