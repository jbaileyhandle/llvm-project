//===- RegisterCompositionAnalysis.h - Live registers at the peak -*- C++ -*-===//
//
// Records which virtual registers are live at a function's register pressure
// peak, grouped by register file and size (RegisterSizeGroups, in
// GCNRegisterTracker.h). It's data for fitting how many registers the
// allocator ends up using from those groups: the harness joins each
// function's row with the allocator's counts in kernel_resource_usage.csv.
// Analysis only: it never changes the schedule.
//
// The pressure is GCNRegisterTracker's over each region's final order, so it's
// the pressure Hier sees. VGPRs and SGPRs each have their own peak, at their
// own point.
//
// For each region, a first walk of the final order finds the step where the
// tracker's VGPR count peaks and the step where its SGPR count peaks (the
// first, if tied). The peak is the one Schedule() records: after the step's
// defs are live and before its dying uses are freed. If a peak is higher than
// every earlier region's, a second walk replays the region up to that step and
// takes the groups there (ComputeEdgePeakComposition). This happens per region
// because a region's graph exists only while the region is analyzed.
//
// There are two checks. If one fails, it prints a warning.
//
// Check 1, for every region: the tracker's VGPR and SGPR peaks equal LLVM's
// for the same order. LLVM's come from GCNDownwardRPTracker, which
// AnalyzeRegion runs over the region's final order.
//
// Check 2, each time the groups are taken: their live lanes, summed, equal the
// tracker's register count at that step. If they don't, the row has the
// numbers to see by how much. There's one case where they can differ. LLVM's
// lane masks split each 32-bit lane into two 16-bit halves, and at each def
// the tracker adds the number of lanes the newly live halves touch. If two
// separate defs each write one half of the same lane, the tracker counts that
// lane twice, while the groups count from the final mask and count it once.
// Not expected on gfx906, where 16-bit values sit in whole 32-bit registers.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERCOMPOSITIONANALYSIS_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERCOMPOSITIONANALYSIS_H

#include "GCNRegisterTracker.h"
#include "llvm/ADT/ArrayRef.h"
#include <optional>

namespace llvm {

class LiveIntervals;
class MachineFunction;
class SUnit;

namespace hierarchical_scheduler {

class RegionInfo;

/// The register-composition analysis of one function. The pass that walks the
/// function's regions makes one, hands it each region, then calls Report once.
class RegisterCompositionAnalysis {
public:
  /// `mf` and `lis` must not be null, and must outlive this object.
  RegisterCompositionAnalysis(const MachineFunction *mf,
                              const LiveIntervals *lis);

  /// Walks one region's final order, and keeps its peaks if they're higher
  /// than every earlier region's. `sunits` must already be built by
  /// buildSchedGraph for `region`. `region_index` labels the region in the
  /// output.
  void AnalyzeRegion(MutableArrayRef<SUnit> sunits, const RegionInfo &region,
                     int region_index);

  /// Prints the function's VGPR and SGPR peaks with their groups, and appends
  /// them as one row to register_composition.csv in the compile's working
  /// directory. Call once, after the last region.
  void Report() const;

  /// One register file's highest pressure so far, where it is, and the live
  /// registers there.
  struct PressurePeak {
    // The tracker's VGPR count (or SGPR count) at the peak, in 32-bit
    // registers: the number Hier compares against the register limit. A
    // 128-bit register with all 4 lanes live counts 4.
    int tracker_register_count = 0;

    // The region the peak is in. None until a region has a live register of
    // this file.
    std::optional<int> region_index;

    // The live registers at the peak, one group per size in kRegisterSizes.
    RegisterSizeGroups groups = MakeEmptyRegisterSizeGroups();
  };

private:
  const MachineFunction *mf_;
  const LiveIntervals *lis_;

  // The function's peaks so far.
  PressurePeak vgpr_peak_;
  PressurePeak sgpr_peak_;
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERCOMPOSITIONANALYSIS_H
