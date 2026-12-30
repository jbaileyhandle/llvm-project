//===- FinishableSetCache.h - Sets that can be finished ---------*- C++ -*-===//
//
// Remembers which sets of issued instructions a length search knows how to
// finish within the register limits.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHABLESETCACHE_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHABLESETCACHE_H

#include "RegisterSearchLimits.h"
#include "llvm/ADT/DenseSet.h"
#include <cstdint>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleGraph;
class ScheduleNode;

/// Remembers sets of issued instructions that can be finished: after issuing
/// exactly those instructions, in any order, there is a way to issue the rest
/// of the region without going over the register limits.
///
/// Why this helps: finding out whether a set can be finished may take issuing
/// every instruction that's left. A search reaches the same set many times, by
/// issuing its instructions in different orders, and the answer is always the
/// same. The registers live after a set depend only on which instructions were
/// issued, and so do the instructions that are left.
///
/// For example, suppose the region is A B C D, and we found that after A and B,
/// issuing C and then D stays within the limits. The set {A, B} can be
/// finished. If the search later issues B and then A, the same registers are
/// live, so C and then D stays within the limits there too.
///
/// Only the instructions still to come count. Issuing B and then A may itself
/// have gone over the limits, so callers must check that separately.
///
/// A set that isn't in here may still be possible to finish. It only means that
/// we haven't found a way.
///
/// The length of the schedule doesn't matter here. So a search can keep using
/// the same cache when it tries another length.
class FinishableSetCache {
 public:
  /// Starts empty, without register limits. `graph` is only used here.
  explicit FinishableSetCache(const ScheduleGraph &graph);

  /// Sets the limits that the sets have to be finished within. If they're
  /// different from before, forgets every set, because what stayed within the
  /// old limits may go over the new ones.
  void SetLimits(const RegisterLimits &limits);

  /// A random number for each instruction. The hash of a set is the XOR of its
  /// instructions' hashes, so the order they were issued in doesn't matter,
  /// and adding an instruction takes one XOR. The empty set's hash is 0.
  uint64_t GetNodeHash(const ScheduleNode *node) const;

  /// Whether the set with this hash is known to be possible to finish.
  bool Contains(uint64_t set_hash) const { return sets_.contains(set_hash); }

  /// Remembers that the set with this hash can be finished. Does nothing once
  /// the cache is full.
  void Insert(uint64_t set_hash);

 private:
  // Keeps the table at 256 MB or less. DenseSet uses 8 bytes per slot, keeps at
  // least a quarter of the slots empty, and doubles in size when it grows. So
  // 2^25 slots, which is 256 MB, can hold just over 25 million sets.
  static constexpr int64_t kMaxSets = 25'000'000;

  RegisterLimits limits_;

  std::vector<uint64_t> topo_index_to_hash_;

  // Holds hashes only, so two different sets could share one. With 25 million
  // sets, the chance that any two of them do is about 1 in 60,000. If it
  // happens, the search may try some instructions in a worse order, but it
  // still checks every order against the limits as usual.
  DenseSet<uint64_t> sets_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FINISHABLESETCACHE_H
