//===- ScheduleTiming.h - Cycle counts for one schedule --------*- C++ -*-===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SCHEDULETIMING_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SCHEDULETIMING_H

#include <vector>

#include "llvm/ADT/ArrayRef.h"

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleConstructor;

/// Cycle counts for one wave executing a single region, for predicting how
/// well an occupancy target performs. Reordering the same instructions can
/// change the schedule length while leaving the service times unchanged.
struct ScheduleTiming {
  // Cycles from the start of the schedule to its end, including all idle
  // cycles.
  //
  // This leaves out the issue cycles that the length tracker charges for
  // nodes with no modeled hardware unit. These include entry, exit and
  // pseudos such as IMPLICIT_DEF and WAVE_BARRIER, which emit no machine
  // code. Any wait imposed by those nodes still counts.
  int length = 0;

  // For each hardware unit, the sum of the service times that the active
  // timing model gives the region's instructions (its ResourceCycles). An
  // instruction that uses two units counts on both.
  //
  // These sums are not converted in any way. What a number means, for example
  // whether it allows for other SIMDs sharing the unit, is up to the timing
  // model. See the model's .td file before comparing units.
  //
  // Indexed by the timing model's processor resource index, and sized to one
  // past the largest index the region uses, so regions can differ in size.
  std::vector<int> service_time_by_unit;
};

/// Collect the cycle counts of a complete schedule with length tracking
/// enabled. The result owns its counts and remains valid after the graph
/// is destroyed.
ScheduleTiming ComputeScheduleTiming(const ScheduleConstructor &schedule);

/// Estimated cycle counts for one wave running the whole kernel once. The
/// fields mean the same as in ScheduleTiming, but a region that runs several
/// times counts that many times.
struct KernelTiming {
  float length = 0;
  std::vector<float> service_time_by_unit;
};

/// Add up a kernel's regions, each multiplied by how often it runs.
///
/// region_frequencies[i] is the estimated number of times region i runs per
/// run of the kernel. It can be a fraction: 0.5 for a block that half the
/// waves skip. For example, a 100-cycle region that runs once and a 50-cycle
/// loop body that runs 10 times give a length of 100 + 500 = 600.
///
/// Both arrays must have one entry per region, in the same order. The result
/// leaves out instructions that belong to no region, such as branches.
KernelTiming ComputeKernelTiming(ArrayRef<ScheduleTiming> region_timings,
                                 ArrayRef<float> region_frequencies);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SCHEDULETIMING_H
