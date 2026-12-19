//===- RegionInfo.cpp - Scheduling Region Info ----------------------------===//
//
// Implementation of the pressure-aware constructor: walks the region's
// instructions with GCNDownwardRPTracker and records the per-dimension
// peak pressure.
//
//===----------------------------------------------------------------------===//

#include "RegionInfo.h"

#include "GCNRegPressure.h"
#include "GCNSubtarget.h"
#include "RegisterOccupancyModel.h"
#include "SIMachineFunctionInfo.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

RegionInfo::RegionInfo(MachineBasicBlock::iterator begin,
                       MachineBasicBlock::iterator end,
                       const LiveIntervals &lis, int index)
    : block_(begin->getParent()),
      starts_block_(begin == begin->getParent()->begin()), end_(end),
      index_(index) {
  // Anchor the region on the boundary above it (see boundary_above_).
  if (!starts_block_) {
    boundary_above_ = std::prev(begin);
  }

  // Walk [begin, end) forward, letting LLVM's downward tracker
  // compute the per-dimension peak pressure from LiveIntervals.
  GCNDownwardRPTracker tracker(lis);
  if (tracker.reset(*begin)) {
    tracker.advance(begin, end);
    original_peak_pressure_ = tracker.moveMaxPressure();
  }
  // If reset() returned false (region is empty except debug
  // values), original_peak_pressure_ stays at its default-constructed
  // zero state.

  const MachineFunction &mf = *begin->getParent()->getParent();
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();
  const RegisterOccupancyModel &model =
      RegisterOccupancyModel::GetConfigured(st);
  register_occupancy_model_ = &model;

  // The scheduler visits regions with lower register occupancy first.
  // At equal occupancy it prioritizes regions that would need to spill
  // to meet the kernel's minimum waves per SIMD.
  original_register_only_occupancy_ =
      model.GetRegisterOnlyOccupancy(original_peak_pressure_);

  const int launch_floor = static_cast<int>(
      mf.getInfo<SIMachineFunctionInfo>()->getMinWavesPerEU());
  original_in_spill_regime_ =
      model.IsInSpillRegime(original_peak_pressure_, launch_floor);
}
