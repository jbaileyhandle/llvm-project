//===- TierPressure.h - Register pressure by memory tier -------*- C++ -*-===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_TIERPRESSURE_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_TIERPRESSURE_H

#include <limits>
#include <optional>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleConstructor;
class ScheduleNode;
struct ScheduleTiers;

/// Pressure in one register file during one tier. For example, suppose
/// the VGPR budget is 64 and successive instructions need 63, 65 and 69
/// VGPRs. The second instruction is the first violation. The third sets
/// the peak, so the tier exceeds its budget by five VGPRs.
struct TierRegisterPressure {
  int peak_register_count = 0;
  int peak_excess = 0;

  /// The first node in this tier where pressure exceeds the budget, or
  /// nullptr if the tier fits. Live-in values can put the entry node over
  /// budget before the first instruction issues.
  const ScheduleNode *first_violation = nullptr;

  bool ExceedsBudget() const { return peak_excess > 0; }
  int GetPeakExcess() const { return peak_excess; }
};

/// Vector and scalar registers can exceed their budgets at different
/// instructions. A tier must fit both budgets to meet the occupancy target.
struct TierPressure {
  TierRegisterPressure vgpr;
  TierRegisterPressure sgpr;

  /// The lowest continuous occupancy score at any instruction in this tier
  /// (RegisterOccupancyModel::GetContinuousScore). It covers both register
  /// files, and a lower score means the tier needs more registers.
  int lowest_continuous_score = std::numeric_limits<int>::max();

  bool ExceedsBudget() const {
    return vgpr.ExceedsBudget() || sgpr.ExceedsBudget();
  }
};

/// Register pressure across all memory tiers of one schedule.
struct ScheduleTierPressures {
  struct LoadAndTier {
    const ScheduleNode *load;
    int tier;
  };

  /// Indexed by tier number, like ScheduleTiers. The schedule's graph owns the
  /// nodes referenced by `first_violation`.
  std::vector<TierPressure> by_tier;

  /// The last selected load issued at or before the first instruction
  /// that exceeds either register budget. Its tier can precede the tier
  /// where pressure first exceeds the budget. Empty if the schedule fits
  /// or the violation occurs before any selected load issues.
  std::optional<LoadAndTier> last_load_at_first_violation;

  /// Return the index of the first tier that exceeds either register budget,
  /// or std::nullopt if every tier fits.
  std::optional<int> FindFirstViolatingTier() const;
};

/// Measure register pressure in each tier of a complete schedule that
/// respects `tiers`. Start in tier 0, even before its first load. Switch
/// tiers immediately before measuring the first instruction assigned to
/// the next tier. Untiered instructions count toward the current tier.
///
/// Selected loads must issue in tier order. With TierEdgePolicy::kOrderedLoads,
/// other instructions can issue after the schedule has reached a later tier.
/// They count toward that later tier, because that's when they add to the
/// pressure.
///
/// The schedule graph's occupancy model reports how far each count exceeds
/// its budget for `target_occupancy`. Each budget is the hardware limit
/// minus the corresponding register buffer, with a minimum of zero.
///
/// Measure pressure when each instruction writes its results, before
/// freeing its dying inputs.
///
/// Include tiers containing only users of earlier loads. If no instruction
/// has a tier, `by_tier` is empty.
ScheduleTierPressures ComputeTierPressures(
    const ScheduleConstructor &schedule, const ScheduleTiers &tiers,
    int target_occupancy);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_TIERPRESSURE_H
