//===- FitOrderedReadyList.h - Tries what fits first ------------*- C++ -*-===//
//
// Hands a search the ready instructions of one step, one at a time. Can first
// hand out the ones that leave a known way to finish the region within the
// register limits.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FITORDEREDREADYLIST_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FITORDEREDREADYLIST_H

#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/SmallVector.h"

namespace llvm {
namespace hierarchical_scheduler {

class FinishableSetCache;
class ScheduleConstructor;
class ScheduleNode;

/// The ready instructions at one step of a search, handed out one at a time.
///
/// Without a FinishableSetCache, hands them out in the order given.
///
/// With one, prefers instructions that fit. An instruction fits if the search
/// could issue it, then issue everything else that's left in some order we
/// know, without going over the register limits. We know two kinds of orders:
///   - the starting order, which is the order the search is trying to shorten
///   - the starting order up to a set in the cache, then the way to finish that
///     was found for that set
/// Hands out, in this order:
///   1. those that fit and can issue now
///   2. those that fit but have to wait before they can issue
///   3. the others that can issue now
///   4. the others, which have to wait
/// Within each group, they stay in the order given.
///
/// Why this helps: otherwise, a search can start more calculations than there
/// are registers to finish. After that, every ready instruction may need
/// another register, and freeing a register may take several instructions.
/// Ranking each instruction by how many registers that instruction alone adds
/// or frees doesn't prevent this, but checking whether the whole rest of the
/// region fits does.
///
/// Checking whether an instruction fits is slow, so this only does it when the
/// search needs the answer. Most searches run out of time before they come back
/// to most of their steps. For example, suppose P, Q and R are ready, in that
/// order, and all can issue now:
///   - The first Next() checks P, which doesn't fit, then Q, which does. It
///     returns Q without checking R.
///   - If the search comes back to try something else, Next() checks R. If R
///     fits, it returns R. P is only returned after that.
class FitOrderedReadyList {
 public:
  /// `ranked` is the ready instructions, best first. It has to stay alive as
  /// long as this does.
  ///
  /// `finishable_set_cache` is null to hand them out in the order given.
  /// Otherwise, it must be for the same graph and outlive this object, and
  /// `ranked` must have every ready instruction. The checks use it and add to
  /// it.
  FitOrderedReadyList(const ScheduleConstructor &working,
                      ArrayRef<const ScheduleNode *> ranked,
                      FinishableSetCache *finishable_set_cache);

  /// The next instruction to try, or null once all were handed out. The search
  /// must have undone everything it issued since this was created.
  const ScheduleNode *Next();

 private:
  enum class Status {
    kNotChecked,
    kFits,
    // Checked, and we didn't find a way to finish.
    kNotKnownToFit,
    kHandedOut
  };

  struct Entry {
    const ScheduleNode *node;
    bool has_to_wait;
    Status status;
  };

  // The first entry left that fits, among those that have to wait or among
  // those that don't. Null if there are none. Checks entries until it finds
  // one.
  Entry *FindFitting(bool has_to_wait);

  // The first entry left that isn't known to fit, chosen the same way. Doesn't
  // check anything, so call FindFitting first.
  Entry *FindNotKnownToFit(bool has_to_wait);

  const ScheduleConstructor &working_;
  ArrayRef<const ScheduleNode *> ranked_;
  FinishableSetCache *finishable_set_cache_;

  // How many of ranked_ were handed out. Only used without
  // finishable_set_cache_.
  int num_handed_out_ = 0;

  // One for each of ranked_, in the same order. Empty without
  // finishable_set_cache_.
  SmallVector<Entry, 16> entries_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FITORDEREDREADYLIST_H
