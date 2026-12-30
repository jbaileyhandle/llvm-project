//===- FitOrderedReadyList.cpp - Tries what fits first --------------------===//
//
// Implementation. See FitOrderedReadyList.h.
//
//===----------------------------------------------------------------------===//

#include "FitOrderedReadyList.h"

#include "GCNRegisterTracker.h"
#include "GCNSubtarget.h"
#include "RegisterSearchLimits.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "ScheduleLengthTracker.h"

namespace llvm {
namespace hierarchical_scheduler {

namespace {

// Checks whether a ready instruction "fits". Instruction X fits if the search
// could issue X, then issue all the other remaining instructions in the
// starting order, without going over `limits`. The starting order is the order
// the length search began with and is trying to shorten.
//
// A search that only issues instructions that fit can always finish the region
// within the limits, because at least one ready instruction always fits: the
// next instruction in the starting order, meaning the earliest one that hasn't
// been issued.
//
// For example, suppose the starting order is A B C D.
//   - Before anything is issued, A fits, because A B C D is the starting order
//     itself. RegisterSearchLimits never has a limit lower than the starting
//     order needs.
//   - Suppose the search wants to issue C first. C fits if the order C A B D
//     stays within the limits. Say C does fit, and the search issues C.
//   - A is now the next instruction in the starting order. A fits if C A B D
//     stays within the limits, which the check on C already showed. B or D
//     might fit too, but A is certain to.
//
// The next instruction in the starting order is always ready. Everything that
// instruction depends on comes earlier in the starting order, so has already
// been issued.
//
// Issuing an instruction that doesn't fit isn't always a dead end. The
// remaining instructions might stay within the limits in some other order.
class StartingOrderFitCheck {
 public:
  StartingOrderFitCheck(const ScheduleConstructor &working,
                        const RegisterLimits &limits)
      : working_(working),
        starting_order_(working.GetGraph()
                            .GetInputScheduleConstructor()
                            .GetScheduleOrder()),
        limits_(limits),
        has_accumulators_(
            working.GetGraph().GetSubtarget().hasGFX90AInsts()) {}

  // The next instruction of the starting order, or null if none are left.
  const ScheduleNode *NextInStartingOrder() const {
    for (const ScheduleNode *node : starting_order_) {
      if (!IsScheduled(node)) {
        return node;
      }
    }
    return nullptr;
  }

  // Whether issuing `first`, then the rest in the starting order, stays
  // within the limit. `first` must be ready.
  bool FitsAfter(const ScheduleNode *first) const {
    GCNRegisterTracker tracker = working_.GetPressureTracker().NoHistoryClone();
    if (!StaysWithinLimit(tracker, first)) {
      return false;
    }
    for (const ScheduleNode *node : starting_order_) {
      if (node != first && !IsScheduled(node) &&
          !StaysWithinLimit(tracker, node)) {
        return false;
      }
    }
    return true;
  }

 private:
  bool IsScheduled(const ScheduleNode *node) const {
    return working_.GetLengthTracker().IsScheduled(node);
  }

  // Issues `node`. Schedule returns the pressure while the node's results and
  // the registers it reads are both live, which is what the search's own
  // limit check sees.
  bool StaysWithinLimit(GCNRegisterTracker &tracker,
                        const ScheduleNode *node) const {
    const GCNRegPressure pressure = tracker.Schedule(node);
    return static_cast<int>(pressure.getVGPRNum(has_accumulators_)) <=
               limits_.max_vgprs &&
           static_cast<int>(pressure.getSGPRNum()) <= limits_.max_sgprs;
  }

  const ScheduleConstructor &working_;
  ArrayRef<const ScheduleNode *> starting_order_;
  RegisterLimits limits_;
  bool has_accumulators_;
};

StartingOrderFitCheck MakeFitCheck(const ScheduleConstructor &working) {
  return StartingOrderFitCheck(
      working,
      working.GetGraph().GetRegisterSearchLimits().GetRegisterLimits());
}

}  // namespace

FitOrderedReadyList::FitOrderedReadyList(const ScheduleConstructor &working,
                                         ArrayRef<const ScheduleNode *> ranked,
                                         bool try_fitting_first)
    : working_(working),
      ranked_(ranked),
      try_fitting_first_(try_fitting_first) {
  if (!try_fitting_first_) {
    return;
  }

  const ScheduleLengthTracker &length_tracker = working.GetLengthTracker();
  const int current_cycle = length_tracker.GetCurrentCycle();
  entries_.reserve(ranked.size());
  for (const ScheduleNode *node : ranked) {
    const int earliest_cycle =
        length_tracker.GetMinScheduleCycleByTopoIndex(node->GetTopoIndex());
    entries_.push_back(
        {node, /*has_to_wait=*/earliest_cycle > current_cycle,
         Status::kNotChecked});
  }

  CheckNextInStartingOrder();
}

const ScheduleNode *FitOrderedReadyList::Next() {
  if (!try_fitting_first_) {
    if (num_handed_out_ == static_cast<int>(ranked_.size())) {
      return nullptr;
    }
    return ranked_[num_handed_out_++];
  }

  Entry *entry = FindFitting(/*has_to_wait=*/false);
  if (entry == nullptr) {
    entry = FindFitting(/*has_to_wait=*/true);
  }
  if (entry == nullptr) {
    entry = FindNotKnownToFit(/*has_to_wait=*/false);
  }
  if (entry == nullptr) {
    entry = FindNotKnownToFit(/*has_to_wait=*/true);
  }
  if (entry == nullptr) {
    return nullptr;
  }

  entry->status = Status::kHandedOut;
  return entry->node;
}

void FitOrderedReadyList::CheckNextInStartingOrder() {
  // Normally the next instruction in the starting order fits. The exception is
  // when, at an earlier step, the search issued an instruction for which
  // FitsAfter returned false. For example, suppose the starting order is
  // A B C D, and the order C A B D goes over the limits. FitsAfter(C) is false,
  // but suppose the search issues C anyway. A is now the next instruction in
  // the starting order, and FitsAfter(A) is false too, because issuing A, B and
  // D after C gives that same order, C A B D.
  //
  // The search can issue C anyway because instructions that don't fit are only
  // tried last, not ruled out.
  //
  // Even when the next instruction in the starting order doesn't fit, some
  // other ready instruction might, for example one that frees several
  // registers. We don't look for one, because that could be slow.
  // FitsAfter may go through every instruction that hasn't been issued yet, and
  // we might call FitsAfter for every ready instruction. With 50 ready and 400
  // not issued yet, that's up to 20,000 instructions to go through, just to
  // choose one. If no ready instruction fits, the search would repeat that work
  // at every step until the search backtracks far enough.
  const StartingOrderFitCheck check = MakeFitCheck(working_);
  const ScheduleNode *next = check.NextInStartingOrder();
  if (next == nullptr || !check.FitsAfter(next)) {
    // Some of these might fit, but mark them all so that FindFitting doesn't
    // check them. Next() then hands them out in the order given, starting with
    // those that can issue now.
    for (Entry &entry : entries_) {
      entry.status = Status::kNotKnownToFit;
    }
    return;
  }

  // Remember the answer, so that FindFitting doesn't check `next` again.
  for (Entry &entry : entries_) {
    if (entry.node == next) {
      entry.status = Status::kFits;
    }
  }
}

FitOrderedReadyList::Entry *FitOrderedReadyList::FindFitting(
    bool has_to_wait) {
  for (Entry &entry : entries_) {
    if (entry.has_to_wait != has_to_wait) {
      continue;
    }
    if (entry.status == Status::kNotChecked) {
      const bool fits = MakeFitCheck(working_).FitsAfter(entry.node);
      entry.status = fits ? Status::kFits : Status::kNotKnownToFit;
    }
    if (entry.status == Status::kFits) {
      return &entry;
    }
  }
  return nullptr;
}

FitOrderedReadyList::Entry *FitOrderedReadyList::FindNotKnownToFit(
    bool has_to_wait) {
  for (Entry &entry : entries_) {
    if (entry.has_to_wait == has_to_wait &&
        entry.status == Status::kNotKnownToFit) {
      return &entry;
    }
  }
  return nullptr;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
