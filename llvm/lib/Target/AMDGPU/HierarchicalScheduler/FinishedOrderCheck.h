//===- FinishedOrderCheck.h - A search's check on its orders ----*- C++ -*-===//
//
// The function that a search asks before it keeps a finished order, and the
// answers that function can give. See DfsSearch::SetFinishedOrderCheck.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHEDORDERCHECK_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHEDORDERCHECK_H

#include <functional>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleConstructor;

/// What a search should do with an order it just finished.
enum class FinishedOrderVerdict {
  /// Keep it as the best order so far.
  kAccept,

  /// Drop it, and go on searching from there.
  kReject,

  /// Drop it, and start the search over from an empty schedule.
  ///
  /// Before a check returns this, it must tighten a limit that the search obeys,
  /// so that the dropped order is no longer allowed. The search makes the same
  /// choices every time, so with the same limits it would find the same order
  /// again, and keep starting over until it runs out of time.
  ///
  /// For example, AllocationCheck drops an order that has 62 VGPRs live at
  /// once. It first lowers the graph's limit to 61 live VGPRs
  /// (RegisterSearchLimits::from_allocation_check), so the new search gives up
  /// on any order that reaches 62.
  kRejectAndStartOver,
};

using FinishedOrderCheck =
    std::function<FinishedOrderVerdict(const ScheduleConstructor &)>;

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHEDORDERCHECK_H
