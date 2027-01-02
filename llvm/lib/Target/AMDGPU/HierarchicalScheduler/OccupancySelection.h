//===- OccupancySelection.h - Score a kernel's occupancy -------*- C++ -*-===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_OCCUPANCYSELECTION_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_OCCUPANCYSELECTION_H

#include <functional>

#include "HierarchicalConfigEnums.h"
#include "ScheduleTiming.h"

namespace llvm {

struct MCSchedModel;

namespace hierarchical_scheduler {

/// Predicts how well a kernel performs at an occupancy, for comparing
/// schedules of the same kernel. Scores have no fixed unit, so only compare
/// scores that came from the same scorer.
struct OccupancyScorer {
  // Scores a schedule with this timing when `occupancy` waves share a SIMD.
  std::function<float(const KernelTiming &timing, int occupancy)> score;

  // Whether a larger score predicts better performance.
  bool higher_is_better = true;

  // Whether score `a` predicts strictly better performance than score `b`.
  bool IsBetter(float a, float b) const {
    return higher_is_better ? a > b : a < b;
  }
};

/// Whether `method` can work with the active timing model. Every method but
/// length_per_wave needs a model with measured service times.
bool CanScoreWithTimingModel(OccupancySelectionMethod method);

/// Return the scorer for `method`. Stops the compile if the method can't work
/// with the active timing model. The scorer keeps a reference to
/// `sched_model`, which must be the model that the kernel's timing came from.
OccupancyScorer MakeOccupancyScorer(OccupancySelectionMethod method,
                                    const MCSchedModel &sched_model);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_OCCUPANCYSELECTION_H
