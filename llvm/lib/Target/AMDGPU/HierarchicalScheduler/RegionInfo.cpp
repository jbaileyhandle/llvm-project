//===- RegionInfo.cpp - Scheduling Region Info ----------------------------===//
//
// Implementation of the pressure-aware constructor: walks the region's
// instructions with GCNRegisterTracker and records the per-dimension
// peak pressure.
//
//===----------------------------------------------------------------------===//

#include "RegionInfo.h"

#include "GCNRegPressure.h"
#include "GCNRegisterTracker.h"
#include "GCNSubtarget.h"
#include "RegisterOccupancyModel.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/ScheduleDAG.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

RegionInfo::RegionInfo(MachineBasicBlock::iterator begin,
                       MachineBasicBlock::iterator end,
                       const LiveIntervals &lis, int index,
                       MutableArrayRef<SUnit> sunits)
    : block_(begin->getParent()),
      starts_block_(begin == begin->getParent()->begin()), end_(end),
      index_(index) {
  // Anchor the region on the boundary above it (see boundary_above_).
  if (!starts_block_) {
    boundary_above_ = std::prev(begin);
  }

  const MachineFunction &mf = *begin->getParent()->getParent();
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();
  const RegisterOccupancyModel &model =
      RegisterOccupancyModel::GetConfigured(st);
  register_occupancy_model_ = &model;

  // BuildFromSUnits schedules the instructions in their basic block order.
  // A region containing only debug values keeps its zero peak pressure.
  if (!sunits.empty()) {
    auto graph = ScheduleGraph::BuildFromSUnits(
        sunits, mf, lis, mf.getRegInfo(), *this, /*latency_divisor=*/1,
        /*count_live_out_latency=*/false);
    const auto &input = graph->GetInputScheduleConstructor();
    original_pressure_.peak = input.GetPressureTracker().GetPeakPressure();
  }

  // The scheduler visits regions with lower register occupancy first.
  // At equal occupancy it prioritizes regions that would need to spill
  // to meet the kernel's minimum waves per SIMD.
  original_pressure_.register_only_occupancy =
      model.GetRegisterOnlyOccupancy(original_pressure_.peak);

  const int launch_floor = static_cast<int>(
      mf.getInfo<SIMachineFunctionInfo>()->getMinWavesPerEU());
  original_pressure_.in_spill_regime =
      model.IsInSpillRegime(original_pressure_.peak, launch_floor);
}
