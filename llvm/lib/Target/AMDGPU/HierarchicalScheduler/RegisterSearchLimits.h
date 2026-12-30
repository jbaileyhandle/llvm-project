//===- RegisterSearchLimits.h - Register limits of a search -----*- C++ -*-===//
//
// The limits on how many registers an order may have live at once in a length
// search, and the rules that make a search give up on a partial order because
// of its registers.
//
// Each region's graph has one RegisterSearchLimits
// (ScheduleGraph::GetRegisterSearchLimits). All the searches on that graph
// share it, so a limit that one search lowers also applies to the next.
//
// These limits are elsewhere:
//   - The occupancy target is for the whole function, so it's in the
//     function's SIMachineFunctionInfo.
//   - The longest schedule a search accepts is in the working schedule's
//     ScheduleLengthTracker.
//   - The registers that LLVM may be predicted to allocate, as opposed to
//     those that are live, are in AllocationCheck.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERSEARCHLIMITS_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERSEARCHLIMITS_H

#include <limits>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleConstructor;
class ScheduleGraph;

/// The most registers an order may have live at once. Has no effect until it's
/// set, because no order has that many.
struct RegisterLimits {
  int max_vgprs = std::numeric_limits<int>::max();
  int max_sgprs = std::numeric_limits<int>::max();
};

/// The register limits for the length searches on one region.
///
/// There are two, because the search uses them differently. Merging them would
/// change which orders it gives up on.
struct RegisterSearchLimits {
  /// No limits. This is what a graph has until its region's length-minimizing
  /// searches are about to start.
  RegisterSearchLimits() = default;

  /// The limits that a length search on `graph`'s region starts with. Sets
  /// `initial`, and leaves `from_allocation_check` without a limit.
  ///
  /// For VGPRs and SGPRs separately, `initial` is the higher of:
  ///   - the most registers each wave can use while the function's occupancy
  ///     target still fits, from RegisterOccupancyModel
  ///   - the most registers live at once in the order the region had before the
  ///     search
  ///
  /// RegisterOccupancyModel can't give this by itself, because it knows nothing
  /// about the region. For example, if the target allows 64 VGPRs but the
  /// original order already has 70 live, the limit is 70. A limit of 64 would
  /// be stricter than the order the search started from.
  ///
  /// BoundsOnOccupancyFloor, BoundsOnSpillRegimeRegression and
  /// BoundsOnSpillSignalsVsInput don't use this, so if one of them changes,
  /// change this too. For example, if they allowed 48 VGPRs but this set 64,
  /// the ranking would start freeing registers too late, and the search would
  /// keep running into the limit.
  explicit RegisterSearchLimits(const ScheduleGraph &graph);

  /// The most registers an order can have live without costing the function
  /// waves. The occupancy target is how many waves should fit on a SIMD at
  /// once, and they share its registers. For example, a SIMD has 256 VGPRs, so
  /// with a target of 4 waves, each wave can use at most 64.
  ///
  /// If the order that the region had before the search already has more live
  /// than that, the limit is what that order has live.
  ///
  /// The search uses this only to choose which ready instructions to try, and
  /// in what order: when few registers are left, it prefers instructions that
  /// free some. Going over it doesn't make the search give up on an order.
  /// BoundsOnOccupancyFloor, BoundsOnSpillRegimeRegression and
  /// BoundsOnSpillSignalsVsInput decide that, with limits of their own.
  RegisterLimits initial;

  /// Lowered by AllocationCheck when it rejects a finished order that has more
  /// registers live than the starting order. Never lower than what the starting
  /// order has live. BoundsOnLiveRegisterLimits enforces it.
  RegisterLimits from_allocation_check;

  /// The lower of the two, for ranking the ready instructions.
  RegisterLimits GetRegisterLimits() const;
};

/// The rules that make a search give up on a partial order because of its
/// registers. Each returns true if the search should give up. See the
/// implementation for why each one is safe.
bool BoundsOnOccupancyFloor(const ScheduleConstructor &schedule_constructor);
bool BoundsOnLiveRegisterLimits(
    const ScheduleConstructor &schedule_constructor);
bool BoundsOnSpillRegimeRegression(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor);
bool BoundsOnSpillSignalsVsInput(
    const ScheduleConstructor &schedule_constructor);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERSEARCHLIMITS_H
