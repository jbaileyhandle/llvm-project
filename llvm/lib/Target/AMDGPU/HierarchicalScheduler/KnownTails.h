//===- KnownTails.h - Which partial orders can be finished ------*- C++ -*-===//
//
// Helps a length search avoid partial orders that can't be finished within the
// register limits.
//
// A "tail" is the instructions a partial order hasn't issued yet, in some
// order. The registers in use after a partial order depend only on which
// instructions it issued, not on their order. So whether a tail stays within
// the register limits depends only on that set too. Once a search has seen one
// tail that fits after a set of instructions, it knows that every partial order
// that issued the same set can be finished.
//
// A ready instruction "fits" if we know a tail that stays within the limits
// after issuing it. Otherwise it's "unknown": some tail might still fit, but we
// haven't seen one.
//
// Three classes work together:
//   - KnownTailCache remembers the sets that have a tail that fits.
//   - FitChecker decides whether a ready instruction fits.
//   - FitOrderedReadyList chooses which ready instruction to try next.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_KNOWNTAILS_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_KNOWNTAILS_H

#include "GCNRegisterTracker.h"
#include "HierarchicalConfigEnums.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/DenseSet.h"
#include "llvm/ADT/SmallVector.h"
#include <cstdint>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleGraph;
class ScheduleNode;

/// The most registers an order may have live at once.
struct RegisterLimits {
  int max_vgprs;
  int max_sgprs;
};

/// The limits a length search on `graph` has to stay within.
RegisterLimits GetLengthSearchLimits(const ScheduleGraph &graph);

/// Counts what the checks did during one search, for fit_ordering.csv.
struct FitCheckStats {
  int64_t checks = 0;           // instructions checked
  int64_t fits = 0;             // checks that found a tail that fits
  int64_t steps = 0;            // instructions issued while checking
  int64_t lookups = 0;          // sets looked up in the cache
  int64_t hits = 0;             // lookups that found the set
  int64_t unknown_issued = 0;   // times the search issued an unknown
  int64_t learned = 0;          // times it then reached a point that fits
  int64_t learned_sets = 0;     // sets recorded because of that
  int64_t check_ns = 0;         // time spent checking, if it's being measured
};

/// The sets of issued instructions that have a tail that fits.
///
/// If registers are given places, the ones in use after a set can be in different
/// places, depending on the order. So with registers.count_by=highest_assigned,
/// or with average and length.compare_free_registers=on, each set also has the
/// number of free registers of each width that some order left when a tail fit.
/// If another order of the same set leaves at least as many of every width, we
/// assume that the tail fits there too. That's probably true, but not certain.
/// For each set, only the hardest cases are kept: if a tail fit with fewer free
/// registers, it doesn't matter that one also fit with more.
///
/// Holds for one graph and one pair of register limits, whatever length the
/// search is trying to reach, so searches for different lengths can share it.
class KnownTailCache {
 public:
  KnownTailCache(const ScheduleGraph &graph, bool compare_free_registers);

  /// A hash of one instruction. The hash of a set is the XOR of its members'
  /// hashes, so it doesn't depend on their order.
  uint64_t GetNodeHash(const ScheduleNode *node) const;

  /// The sets are compared by their 64-bit hashes only. Two different sets
  /// could share a hash, but with ten million sets the chance of any such pair
  /// is about one in 400,000. The search would then only try its instructions
  /// in a worse order.
  ///
  /// `free` is ignored unless free registers are compared.
  bool Contains(uint64_t set_hash, const FreeRegisters &free) const;

  /// Forgets every set. Needed when the limits get lower.
  void Clear();

  /// Does nothing once the cache is full.
  void Insert(uint64_t set_hash, const FreeRegisters &free);

  bool ComparesFreeRegisters() const { return compare_free_registers_; }
  int64_t GetEntryCount() const {
    return compare_free_registers_ ? free_registers_count_ : sets_.size();
  }
  int64_t GetMemoryBytes() const {
    return compare_free_registers_ ? set_to_free_registers_.getMemorySize()
                                   : sets_.getMemorySize();
  }
  bool IsFull() const {
    return GetEntryCount() >= (compare_free_registers_
                                   ? kMaxEntriesWithFreeRegisters
                                   : kMaxEntries);
  }

 private:
  // Keeps the table at 256 MB or less. It has 8 bytes per slot, always leaves
  // at least a quarter of them empty, and doubles when it grows.
  static constexpr int64_t kMaxEntries = 25'000'000;

  // The same limit in memory. A slot has 32 bytes here.
  static constexpr int64_t kMaxEntriesWithFreeRegisters = 6'000'000;

  std::vector<uint64_t> topo_index_to_hash_;
  bool compare_free_registers_;
  uint64_t all_issued_hash_ = 0;

  // Only one of these is used, depending on compare_free_registers_.
  DenseSet<uint64_t> sets_;
  DenseMap<uint64_t, SmallVector<FreeRegisters, 1>> set_to_free_registers_;
  int64_t free_registers_count_ = 0;
};

/// Decides whether ready instructions fit. Follows a search: the search calls
/// Schedule and Unschedule here whenever it does so on its own schedule.
///
/// To check an instruction, this issues it and then the remaining instructions
/// in the starting order, the order the length search began with. The
/// instruction fits if they all stay within the limits.
///
/// With a cache, the check can stop as soon as it reaches a set in the cache.
/// That makes checks shorter. It can also find that an instruction fits when
/// finishing in the starting order wouldn't, because the search may have found
/// a different tail that fits. Every set on the way to a tail that fits is
/// added to the cache.
class FitChecker {
 public:
  /// `cache` may be null, to check without one. `graph` and `cache` must
  /// outlive this object. The graph must not have subgraphs.
  FitChecker(const ScheduleGraph &graph, const RegisterLimits &limits,
             KnownTailCache *cache, bool measure_time);

  void Schedule(const ScheduleNode *node);
  void Unschedule();

  /// Whether `node`, which must be ready, fits.
  bool Fits(const ScheduleNode *node);

  /// The next instruction in the starting order: the earliest one that hasn't
  /// been issued. Null if none are left.
  const ScheduleNode *NextInStartingOrder() const;

  /// Says whether everything that's left is known to fit in the starting order,
  /// at the search's current partial order. Lets Fits stop early when there's
  /// no cache (see the implementation).
  void SetStartingOrderFits(bool fits) { starting_order_fits_ = fits; }

  /// Whether the whole starting order stays within the limits. Always true
  /// unless length.limit_below_starting_order is on.
  bool StartingOrderFits() const;

  /// Records that the search's current partial order can be finished, and so
  /// can every partial order it passed through on the way here.
  void RecordCurrentOrderFits();

  /// Use lower limits from now on. Also clears the cache, because a tail that
  /// fit within the old limits may not fit within these.
  void LowerLimits(const RegisterLimits &limits);

  /// Goes up each time the limits are lowered, so that answers from before
  /// can be recognized.
  int GetLimitsVersion() const { return limits_version_; }

  FitCheckStats &GetStats() { return stats_; }
  const FitCheckStats &GetStats() const { return stats_; }
  const KnownTailCache *GetCache() const { return cache_; }

 private:
  // The registers free below the limits after the first `count` instructions
  // in issued_. All zero if the cache doesn't compare them.
  FreeRegisters CountFreeAfter(int count) const;

  // Issues `node` and returns whether that stayed within the limits.
  bool Issue(const ScheduleNode *node);

  void UndoIssue();

  bool FitsWithoutTiming(const ScheduleNode *node);

  int GetPosition(const ScheduleNode *node) const;

  RegisterLimits limits_;
  int limits_version_ = 0;
  KnownTailCache *cache_;
  bool measure_time_;
  bool has_accumulators_;

  ArrayRef<const ScheduleNode *> starting_order_;
  RegisterLimits starting_order_needs_;
  std::vector<int> topo_index_to_position_;

  // The search's partial order. While checking, also the instructions issued
  // for the check.
  GCNRegisterTracker tracker_;
  std::vector<const ScheduleNode *> issued_;
  std::vector<bool> position_to_issued_;
  uint64_t issued_hash_ = 0;

  // Every position before this one has been issued.
  int first_left_ = 0;

  bool starting_order_fits_ = false;
  FitCheckStats stats_;
};

/// The ready instructions at one point of a search, handed out one at a time.
///
/// Sorts them into four groups by whether they fit and whether they have to
/// wait before they can issue. LengthFitOrdering says which group goes first.
/// Within a group, they keep the length search's usual ranking. Every
/// instruction is handed out eventually, so nothing is ruled out.
///
/// Checks an instruction only when its answer is needed to choose the next one.
/// Most searches run out of time long before trying every instruction.
class FitOrderedReadyList {
 public:
  struct Candidate {
    const ScheduleNode *node;
    bool has_to_wait;
  };

  struct Choice {
    const ScheduleNode *node;  // null once every instruction was handed out
    bool fits;
  };

  /// `ranked` is every ready instruction, best first in the usual ranking.
  /// `current_order_fits` says whether the search got here by issuing an
  /// instruction that fits.
  FitOrderedReadyList(FitChecker *checker, ArrayRef<Candidate> ranked,
                      LengthFitOrdering ordering, bool registers_nearly_full,
                      bool current_order_fits);

  Choice Next();

 private:
  enum class Status { kNotChecked, kFits, kUnknown, kHandedOut };

  struct Entry {
    Candidate candidate;
    Status status = Status::kNotChecked;
  };

  // The first one left that fits, or that's unknown, among those that have to
  // wait or among those that don't. Null if there are none.
  Entry *FindFit(bool has_to_wait);
  Entry *FindUnknown(bool has_to_wait);

  bool Check(Entry &entry);

  // Checks the next instruction in the starting order. Its answer says whether
  // everything that's left fits in the starting order.
  void CheckNextInStartingOrder();

  FitChecker *checker_;
  SmallVector<Entry, 16> entries_;
  bool fit_matters_more_;
  bool current_order_fits_;
  bool starting_order_fits_;
  int limits_version_;  // when the entries were checked
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_KNOWNTAILS_H
