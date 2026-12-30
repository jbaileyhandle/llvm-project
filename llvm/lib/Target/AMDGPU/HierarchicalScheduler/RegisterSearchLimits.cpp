//===- RegisterSearchLimits.cpp - Register limits of a length search ------===//
//
// Implementation. See RegisterSearchLimits.h.
//
//===----------------------------------------------------------------------===//

#include "RegisterSearchLimits.h"

#include "GCNRegisterTracker.h"
#include "RegisterOccupancyModel.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"

#include <algorithm>

namespace llvm {
namespace hierarchical_scheduler {

RegisterSearchLimits::RegisterSearchLimits(const ScheduleGraph &graph) {
  const GCNRegisterTracker &start =
      graph.GetInputScheduleConstructor().GetPressureTracker();
  const RegisterOccupancyModel &model = graph.GetRegisterOccupancyModel();

  // The register limit is the most registers each wave can use while the
  // kernel's occupancy target still fits.
  const int occupancy_target =
      static_cast<int>(start.GetConfiguredMachineFunctionOccupancyTarget());

  // A starting order that already spills may be over the limit. The search
  // then may use as many registers as it does, but no more.
  initial.max_vgprs = std::max(model.GetMaxVGPRs(occupancy_target),
                               static_cast<int>(start.GetPeakVGPRNum()));
  initial.max_sgprs = std::max(model.GetMaxSGPRs(occupancy_target),
                               static_cast<int>(start.GetPeakSGPRNum()));
}

RegisterLimits RegisterSearchLimits::GetRegisterLimits() const {
  RegisterLimits limits;
  limits.max_vgprs =
      std::min(initial.max_vgprs, from_allocation_check.max_vgprs);
  limits.max_sgprs =
      std::min(initial.max_sgprs, from_allocation_check.max_sgprs);
  return limits;
}

// Effective occupancy (max of register-only and structural floor)
// must meet target. Effective rather than raw register-only so the
// spill regime (where reg-only is inherently below the structural
// floor) doesn't over-prune -- there, this gate stays silent and the
// spill gates / score-based dominance discriminate among spilling
// candidates. Sound: peak
// register pressure is monotonically non-decreasing, so register-
// only occupancy is monotonically non-increasing — once below the
// target, no completion restores it.
bool BoundsOnOccupancyFloor(const ScheduleConstructor &schedule_constructor) {
  return !schedule_constructor
              .LaunchFloorClampedRegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
}

// Whether to give up on this partial order because it has more registers live
// at once than AllocationCheck allows
// (RegisterSearchLimits::from_allocation_check).
//
// BoundsOnOccupancyFloor already limits live registers to what the occupancy
// target allows. That isn't always enough, because LLVM's allocator can need
// more registers than are live. When AllocationCheck rejects a finished order
// for that reason, it sets a lower limit. Until it has rejected one, there is
// no extra limit and this returns false.
//
// For example, with a target of 4 waves, BoundsOnOccupancyFloor allows 64
// VGPRs. AllocationCheck rejects an order that has 62 live at its peak, and
// sets the limit to 61. The search starts over, and this returns true for any
// partial order that reaches 62. Adding more instructions can't help, because
// the peak is the most that were live at any point so far, so it never goes
// down.
bool BoundsOnLiveRegisterLimits(
    const ScheduleConstructor &schedule_constructor) {
  const RegisterLimits &limits = schedule_constructor.GetGraph()
                                     .GetRegisterSearchLimits()
                                     .from_allocation_check;
  const GCNRegisterTracker &tracker = schedule_constructor.GetPressureTracker();
  return static_cast<int>(tracker.GetPeakVGPRNum()) > limits.max_vgprs ||
         static_cast<int>(tracker.GetPeakSGPRNum()) > limits.max_sgprs;
}

// No-spill regression vs the best schedule found so far. If best is
// not spilling but this candidate has dropped into the spill regime,
// prune. Spill regime is monotone (pressure only grows, reg-only
// only drops), so this path can only get worse. Catches the boundary
// case where target == floor: the occupancy-floor gate stays silent
// (effective = floor = target), but we still want to keep the
// no-spill schedule we already have.
bool BoundsOnSpillRegimeRegression(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor) {
  return !best_schedule_constructor.GetPressureTracker()
              .IsPeakInSpillRegime() &&
         schedule_constructor.GetPressureTracker().IsPeakInSpillRegime();
}

// Spill-signal hard ceilings against the INPUT schedule's baseline.
// The input SC was built once when the graph was constructed
// (ScheduleGraph::PopulateInputScheduleConstructor) and lives on
// the graph. Each call walks SC -> graph -> input SC -> pressure
// tracker. If profiling shows this as a hot spot, lift the baseline
// to DfsSearch state at construction and plumb it through
// ShouldBoundSearch.
bool BoundsOnSpillSignalsVsInput(
    const ScheduleConstructor &schedule_constructor) {
  const auto &working_pressure = schedule_constructor.GetPressureTracker();
  const auto &input_pressure = schedule_constructor.GetGraph()
                                   .GetInputScheduleConstructor()
                                   .GetPressureTracker();
  // Peak VGPR regression in spill regime. When either schedule has VGPR
  // peak in the spill regime, require working's VGPR peak to be at or
  // below input's. Peak VGPR is a direct lower bound on RA's distinct
  // VGPR spills (max(0, peak - budget)), so this catches the failure
  // mode where the spill-area integral stays flat but peak grows.
  // Sound: peak pressure is monotonically non-decreasing as scheduling
  // progresses.
  if ((working_pressure.IsPeakVGPRInSpillRegime() ||
       input_pressure.IsPeakVGPRInSpillRegime()) &&
      working_pressure.GetPeakVGPRNum() > input_pressure.GetPeakVGPRNum()) {
    return true;
  }
  // SGPR-side parallel of the above.
  if ((working_pressure.IsPeakSGPRInSpillRegime() ||
       input_pressure.IsPeakSGPRInSpillRegime()) &&
      working_pressure.GetPeakSGPRNum() > input_pressure.GetPeakSGPRNum()) {
    return true;
  }
  // Spill-area integral gate against the input baseline. Complements
  // the peak gates above by catching schedules that stay at the same
  // peak but spend more cycles in spill regime (peak * time area).
  return working_pressure.GetVGPRSpillArea() >
         input_pressure.GetVGPRSpillArea();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
