//===- AllocationCheck.cpp - Keep waves when changing a region ------------===//
//
// Implementation. See AllocationCheck.h.
//
//===----------------------------------------------------------------------===//

#include "AllocationCheck.h"

#include "GCNRegisterTracker.h"
#include "RegisterOccupancyModel.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"

#include <algorithm>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// Returns the most registers a function can use for each wave without going
// below the occupancy target or spilling.
//
// Those are two separate limits, and this returns the lower one. An order can
// be within the first but not the second. With 6 waves or fewer on gfx906, each
// wave has room for 112 SGPRs. But LLVM can only give out s0 to s101 and a few
// special ones, usually 106 in total. So an order that needs 108 wouldn't cost
// a wave, but it would spill. For VGPRs, the first limit is normally enough.
RegisterCounts GetMostForOccupancyTarget(const ScheduleGraph &graph,
                                         const AllocationSimulator &simulator) {
  const int occupancy_target =
      static_cast<int>(graph.GetInputScheduleConstructor()
                           .GetPressureTracker()
                           .GetConfiguredMachineFunctionOccupancyTarget());
  const RegisterOccupancyModel &model = graph.GetRegisterOccupancyModel();

  // With more registers than this, fewer waves fit on a SIMD.
  RegisterCounts most_without_losing_waves;
  most_without_losing_waves.vgprs =
      model.GetMaxAllocatedVGPRs(occupancy_target);
  most_without_losing_waves.sgprs =
      model.GetMaxAllocatedSGPRs(occupancy_target);

  // With more registers than this, LLVM has to spill.
  const RegisterCounts most_without_spilling = simulator.GetMostAvailable();

  // Stay within both.
  RegisterCounts most;
  most.vgprs = std::min(most_without_losing_waves.vgprs,
                        most_without_spilling.vgprs);
  most.sgprs = std::min(most_without_losing_waves.sgprs,
                        most_without_spilling.sgprs);
  return most;
}

}  // namespace

AllocationCheck::AllocationCheck(MachineBasicBlock::iterator begin,
                                 MachineBasicBlock::iterator end,
                                 const MachineFunction &mf, LiveIntervals &lis,
                                 const RegisterClassInfo &register_class_info,
                                 ScheduleGraph &graph)
    : graph_(graph),
      simulator_(mf, lis, register_class_info),
      reorder_(begin, end, mf, lis) {
  const RegisterCounts target_limit =
      GetMostForOccupancyTarget(graph, simulator_);

  // SetOrder hasn't been called, so this is for the order before the search.
  const RegisterCounts needed_before_search =
      simulator_.Simulate(reorder_.GetLiveRanges());

  // Normally the limit is what the occupancy target allows. The target has
  // already been lowered to fit what the function needs, but it can't go below
  // the fewest waves the function can be launched with.
  //
  // For example, a group of 1024 work items needs at least 4 waves on each
  // SIMD, which leaves 64 VGPRs for each wave. If the function needs 70, the
  // target stays at 4 waves and LLVM will probably spill. With a limit of 64,
  // the check would reject even a shorter order that still needs 70, although
  // it makes nothing worse. So the limit is 70 then.
  allowed_.vgprs = std::max(target_limit.vgprs, needed_before_search.vgprs);
  allowed_.sgprs = std::max(target_limit.sgprs, needed_before_search.sgprs);
}

RegisterCounts AllocationCheck::PredictRegisters(
    const ScheduleConstructor &order) {
  reorder_.SetOrder(order.GetInstrOrder());
  return simulator_.Simulate(reorder_.GetLiveRanges());
}

bool AllocationCheck::Fits(const ScheduleConstructor &order) {
  const RegisterCounts needed = PredictRegisters(order);
  return needed.vgprs <= allowed_.vgprs && needed.sgprs <= allowed_.sgprs;
}

FinishedOrderVerdict AllocationCheck::Check(const ScheduleConstructor &order) {
  const RegisterCounts needed = PredictRegisters(order);
  ++num_checked_;

  const bool too_many_vgprs = needed.vgprs > allowed_.vgprs;
  const bool too_many_sgprs = needed.sgprs > allowed_.sgprs;
  if (!too_many_vgprs && !too_many_sgprs) {
    return FinishedOrderVerdict::kAccept;
  }
  ++num_rejected_;

  // If no limit can go lower, starting over would only find this order again.
  if (!LowerLimits(order, too_many_vgprs, too_many_sgprs)) {
    return FinishedOrderVerdict::kReject;
  }
  return FinishedOrderVerdict::kRejectAndStartOver;
}

bool AllocationCheck::LowerLimits(const ScheduleConstructor &order,
                                  bool too_many_vgprs, bool too_many_sgprs) {
  // The most registers live at once in the rejected order, and in the order the
  // region had before the search.
  const GCNRegisterTracker &rejected = order.GetPressureTracker();
  const GCNRegisterTracker &original =
      graph_.GetInputScheduleConstructor().GetPressureTracker();
  const int rejected_peak_vgprs = static_cast<int>(rejected.GetPeakVGPRNum());
  const int rejected_peak_sgprs = static_cast<int>(rejected.GetPeakSGPRNum());
  const int original_peak_vgprs = static_cast<int>(original.GetPeakVGPRNum());
  const int original_peak_sgprs = static_cast<int>(original.GetPeakSGPRNum());

  // The new limit is one less than the rejected order's peak, so the search can't
  // finish that order again. This never raises a limit. For example, if the
  // limit is already 61, the search can only finish orders with a peak of 61 or
  // less, so the new limit is at most 60.
  //
  // Leave a limit alone if the rejected order's peak is no higher than the
  // original order's. For example, both may have a peak of 58 VGPRs, but LLVM
  // needs more registers for the rejected one because of how its values
  // overlap. A limit of 57 would rule out the original order too, and maybe
  // every other order.
  RegisterLimits &limits =
      graph_.GetMutableRegisterSearchLimits().from_allocation_check;
  bool limits_lowered = false;
  if (too_many_vgprs && rejected_peak_vgprs > original_peak_vgprs) {
    limits.max_vgprs = rejected_peak_vgprs - 1;
    limits_lowered = true;
  }
  if (too_many_sgprs && rejected_peak_sgprs > original_peak_sgprs) {
    limits.max_sgprs = rejected_peak_sgprs - 1;
    limits_lowered = true;
  }
  return limits_lowered;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
