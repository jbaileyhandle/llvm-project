//===- FitOrderedReadyList.cpp - Tries what fits first --------------------===//
//
// Implementation. See FitOrderedReadyList.h.
//
//===----------------------------------------------------------------------===//

#include "FitOrderedReadyList.h"

#include "FinishableSetCache.h"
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
//
// The cache makes the checks shorter. A check goes through the remaining
// instructions in the starting order, counting the registers that would be live
// after each one. It doesn't change the search's schedule. It stops as soon as
// it gets to a set of instructions that the cache knows how to finish. If the
// check succeeds, it adds every set it went through, because the rest of the
// check is a way to finish each of them.
//
// For example, after checking C above, the cache has {C}, {C, A} and
// {C, A, B}. Suppose the search then issues C and checks A. Without the cache,
// the check would go through A, B and D. With it, the check stops after A,
// because {C, A} is in the cache.
//
// With the cache, an instruction may also fit when the starting order alone
// would go over the limits, because the search may have found another way to
// finish one of the sets on the way.
class StartingOrderFitCheck {
 public:
  StartingOrderFitCheck(const ScheduleConstructor &working,
                        const RegisterLimits &limits,
                        FinishableSetCache &finishable_set_cache)
      : working_(working),
        starting_order_(working.GetGraph()
                            .GetInputScheduleConstructor()
                            .GetScheduleOrder()),
        limits_(limits),
        finishable_set_cache_(finishable_set_cache),
        has_accumulators_(
            working.GetGraph().GetSubtarget().hasGFX90AInsts()) {
    // Forgets the old sets if the limits were lowered since the last check.
    finishable_set_cache_.SetLimits(limits_);

    // Work out the number that the cache uses for the set of instructions the
    // search has issued so far: their hashes XORed together. FitsAfter then
    // XORs in each instruction it goes through, to look up the larger sets.
    for (const ScheduleNode *node : working_.GetScheduleOrder()) {
      issued_set_hash_ ^= finishable_set_cache_.GetNodeHash(node);
    }
  }

  // Whether issuing `first`, then the rest in the starting order, stays
  // within the limit. `first` must be ready. Stops early at a set that's in the
  // cache.
  bool FitsAfter(const ScheduleNode *first) const {
    GCNRegisterTracker tracker = working_.GetPressureTracker().NoHistoryClone();
    if (!StaysWithinLimit(tracker, first)) {
      return false;
    }

    // The sets this check goes through that aren't in the cache yet.
    uint64_t set_hash =
        issued_set_hash_ ^ finishable_set_cache_.GetNodeHash(first);
    SmallVector<uint64_t, 64> new_set_hashes;

    for (const ScheduleNode *node : starting_order_) {
      // Only go through what would be left after `first`.
      if (node == first || IsScheduled(node)) {
        continue;
      }

      // set_hash stands for everything issued before `node`: what the search
      // has issued, `first`, and what this loop has gone through. If the cache
      // has that set, an earlier check already found a way to issue everything
      // else within the limits. So `first` fits, and there's no need to go
      // through the rest.
      if (finishable_set_cache_.Contains(set_hash)) {
        break;
      }

      // We don't know yet whether this set can be finished. If the rest of the
      // loop succeeds, it can, and we add it to the cache below.
      new_set_hashes.push_back(set_hash);

      // Going over the limits here only rules out this one way to finish. There
      // may be others, so don't add anything to the cache.
      if (!StaysWithinLimit(tracker, node)) {
        return false;
      }

      // `node` is now part of the set.
      set_hash ^= finishable_set_cache_.GetNodeHash(node);
    }

    // Everything fit, or the cache knows how to finish from here. Either way,
    // that's a way to finish each of the sets before it.
    for (uint64_t new_set_hash : new_set_hashes) {
      finishable_set_cache_.Insert(new_set_hash);
    }
    RememberPathCanBeFinished();
    return true;
  }

 private:
  bool IsScheduled(const ScheduleNode *node) const {
    return working_.GetLengthTracker().IsScheduled(node);
  }

  // Adds what the search has issued so far to the cache, and every step on the
  // way there. Call this once we know a way to finish from here.
  //
  // This matters when the search issued something that didn't seem to fit, and
  // we find a way to finish later. For example, suppose neither X nor Y seemed
  // to fit, the search issued both anyway, and now we find that Z fits. Then
  // {X, Y} can be finished by issuing Z and what comes after it, and {X} by
  // issuing Y first. If the search issues Y before X next time, it already
  // knows that {X, Y} can be finished.
  //
  // There's no need to check that issuing Y stayed within the limits. If it
  // hadn't, the search would have given up before getting here (see
  // DfsMinimizeLengthBoundedSpillSignalsPolicy::ShouldBoundSearch). Other
  // policies might not have given up, so HierarchicalConfig doesn't allow
  // prefer_known_finishable_tail with them.
  void RememberPathCanBeFinished() const {
    uint64_t set_hash = issued_set_hash_;
    for (const ScheduleNode *node :
         llvm::reverse(working_.GetScheduleOrder())) {
      // Stop at a set that's already in the cache. The steps before it are
      // usually in there too. They may not be if we got to that set by issuing
      // the same instructions in another order, but going through the whole
      // path after every check would be slow.
      if (finishable_set_cache_.Contains(set_hash)) {
        return;
      }
      finishable_set_cache_.Insert(set_hash);

      // Go back one step.
      set_hash ^= finishable_set_cache_.GetNodeHash(node);
    }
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
  FinishableSetCache &finishable_set_cache_;
  bool has_accumulators_;

  // The hash of everything the search has issued.
  uint64_t issued_set_hash_ = 0;
};

StartingOrderFitCheck MakeFitCheck(const ScheduleConstructor &working,
                                   FinishableSetCache &finishable_set_cache) {
  return StartingOrderFitCheck(
      working,
      working.GetGraph().GetRegisterSearchLimits().GetRegisterLimits(),
      finishable_set_cache);
}

}  // namespace

FitOrderedReadyList::FitOrderedReadyList(
    const ScheduleConstructor &working, ArrayRef<const ScheduleNode *> ranked,
    FinishableSetCache *finishable_set_cache)
    : working_(working),
      ranked_(ranked),
      finishable_set_cache_(finishable_set_cache) {
  if (finishable_set_cache_ == nullptr) {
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
}

const ScheduleNode *FitOrderedReadyList::Next() {
  if (finishable_set_cache_ == nullptr) {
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

FitOrderedReadyList::Entry *FitOrderedReadyList::FindFitting(
    bool has_to_wait) {
  for (Entry &entry : entries_) {
    if (entry.has_to_wait != has_to_wait) {
      continue;
    }
    if (entry.status == Status::kNotChecked) {
      const bool fits =
          MakeFitCheck(working_, *finishable_set_cache_).FitsAfter(entry.node);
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
