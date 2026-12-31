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
#include "FinishedOrderCheck.h"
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
///
/// Rejecting an order also lowers the search's limit on live registers to one
/// less than that order had, and the search starts over. In the example above,
/// the new limit is 61 live VGPRs. The limit never goes below what the region's
/// original order, the one before the search, has live. So there's always an
/// order that keeps it.
class AllocationCheck {
 public:
  /// The region is [begin, end), in the order it has before the search. `graph`
  /// is that region's graph.
  ///
  /// While this object is in use, the MachineInstrs in `mf` must stay where
  /// they are, because `lis` and the simulation describe that order. A search
  /// can still try any orders it likes: its ScheduleConstructor only keeps a
  /// list and doesn't move the MachineInstrs. Apply the final order
  /// (ApplyScheduleOrder) after the last call to Check or Fits.
  AllocationCheck(MachineBasicBlock::iterator begin,
                  MachineBasicBlock::iterator end, const MachineFunction &mf,
                  LiveIntervals &lis,
                  const RegisterClassInfo &register_class_info,
                  ScheduleGraph &graph);

  /// Decides what the search should do with `order`, a finished order of the
  /// region. If it returns kRejectAndStartOver, it has lowered the graph's
  /// limits on live registers.
  FinishedOrderVerdict Check(const ScheduleConstructor &order);

  /// Returns whether LLVM's allocator would stay within the limit described
  /// above with `order`. Unlike Check, this only answers the question: it
  /// doesn't lower the graph's limits or count towards the numbers below.
  ///
  /// `order` can belong to a clone of `graph`, because only its MachineInstrs
  /// matter here.
  bool Fits(const ScheduleConstructor &order);

  int GetNumChecked() const { return num_checked_; }
  int GetNumRejected() const { return num_rejected_; }

 private:
  // Predicts how many registers LLVM would use for the whole function if the
  // region had this order.
  RegisterCounts PredictRegisters(const ScheduleConstructor &order);

  // Lowers the graph's limits on live registers to one less than the rejected
  // `order` has live. Only does so for the kinds of registers the function
  // would need too many of, and only if `order` has more of them live than the
  // region's original order. Returns whether it lowered a limit.
  bool LowerLimits(const ScheduleConstructor &order, bool too_many_vgprs,
                   bool too_many_sgprs);

  ScheduleGraph &graph_;
  const AllocationSimulator simulator_;

  // Works out when every register would be live with the order that Check is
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
