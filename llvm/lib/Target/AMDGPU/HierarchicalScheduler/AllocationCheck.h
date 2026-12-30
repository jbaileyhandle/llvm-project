//===- AllocationCheck.h - Keep waves when changing a region ----*- C++ -*-===//
//
// Rejects orders that would cost waves once LLVM allocates registers.
//
// The length search counts how many registers are live at once, and keeps that
// within the occupancy target's limit. LLVM's allocator can need more, because
// a value has to fit in specific registers. So before the search accepts a
// better order, AllocationCheck predicts what LLVM would use for the whole
// function with that order (see AllocationSimulator.h).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONCHECK_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONCHECK_H

#include "AllocationSimulator.h"
#include "FunctionLiveRanges.h"
#include "llvm/CodeGen/MachineBasicBlock.h"

namespace llvm {

class LiveIntervals;
class MachineFunction;
class RegisterClassInfo;

namespace hierarchical_scheduler {

class ScheduleConstructor;
class ScheduleGraph;

/// The check described at the top of this file, for the length searches of one
/// region.
///
/// An order may use as many registers as the occupancy target allows. For
/// example, with a target of 4 waves on gfx906, it may use 64 VGPRs. If an
/// order has 62 VGPRs live at once, but LLVM would need 66 for the function,
/// the order is rejected.
///
/// If the function already needs more than the target allows before the search,
/// an order may use as many as it does then, but no more.
class AllocationCheck {
 public:
  /// The region is [begin, end), in the order it has before the search. `graph`
  /// is that region's graph.
  ///
  /// While this object is in use, the MachineInstrs in `mf` must stay where
  /// they are, because `lis` and the simulation describe that order. A search
  /// can still try any orders it likes: its ScheduleConstructor only keeps a
  /// list and doesn't move the MachineInstrs. Apply the final order
  /// (ApplyScheduleOrder) after the last call to Accepts.
  AllocationCheck(MachineBasicBlock::iterator begin,
                  MachineBasicBlock::iterator end, const MachineFunction &mf,
                  LiveIntervals &lis,
                  const RegisterClassInfo &register_class_info,
                  const ScheduleGraph &graph);

  /// Whether the search may keep `order`, a finished order of the region.
  bool Accepts(const ScheduleConstructor &order);

  int GetNumChecked() const { return num_checked_; }
  int GetNumRejected() const { return num_rejected_; }

 private:
  const AllocationSimulator simulator_;

  // Works out when every register would be live with the order that Accepts is
  // asked about, without moving any instructions. simulator_ then predicts the
  // registers from that.
  RegionReorder reorder_;

  // The limit: an order is rejected if the function would need more registers
  // than this with it.
  RegisterCounts allowed_;

  int num_checked_ = 0;
  int num_rejected_ = 0;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONCHECK_H
