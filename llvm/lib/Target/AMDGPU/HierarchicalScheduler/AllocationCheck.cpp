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
                                 const ScheduleGraph &graph)
    : simulator_(mf, lis, register_class_info),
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

bool AllocationCheck::Accepts(const ScheduleConstructor &order) {
  reorder_.SetOrder(order.GetInstrOrder());
  const RegisterCounts needed = simulator_.Simulate(reorder_.GetLiveRanges());
  ++num_checked_;

  if (needed.vgprs > allowed_.vgprs || needed.sgprs > allowed_.sgprs) {
    ++num_rejected_;
    return false;
  }
  return true;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
