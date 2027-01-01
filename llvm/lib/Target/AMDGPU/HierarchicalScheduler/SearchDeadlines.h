//===- SearchDeadlines.h - Shares a region's search time -------*- C++ -*-===//
//
// With time_per_instr_occupancy_us, a region gets a total time for all of its
// occupancy searches: that setting times its number of instructions. These
// classes share the total between the searches, by giving each one a deadline.
//
// Deadlines pass on unused time by themselves. For example, say two steps share
// 2 s, so their deadlines are at 1 s and 2 s. If the first one finishes after
// 0.2 s, the second one can run from 0.2 s to 2 s.
//
// The member functions take the current time as an argument so that shakedowns
// can choose it.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHDEADLINES_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHDEADLINES_H

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>

#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {

using SearchClock = std::chrono::steady_clock;
using SearchDeadline = SearchClock::time_point;

/// The time from `now` until `deadline`, in microseconds. It's at least 1, even
/// if the deadline has passed. A search with that little time stops almost
/// immediately, but still returns an order.
inline int64_t
GetTimeLeftUs(SearchDeadline deadline,
              SearchClock::time_point now = SearchClock::now()) {
  const int64_t time_left_us =
      std::chrono::duration_cast<std::chrono::microseconds>(deadline - now)
          .count();
  return std::max<int64_t>(1, time_left_us);
}

/// Shares a region's time equally between the steps of its occupancy search,
/// such as searching the whole region and then decomposing it.
///
/// With 3 s and three steps, the steps' deadlines are 1 s, 2 s and 3 s after
/// `start`.
class RegionStepDeadlines {
 public:
  /// `total_us` is empty if the region has no total time. The steps then have
  /// no deadlines.
  RegionStepDeadlines(std::optional<int64_t> total_us, int num_steps,
                      SearchClock::time_point start = SearchClock::now())
      : total_us_(total_us), num_steps_(num_steps), start_(start) {}

  /// The next step's deadline. Call it once per step, in order.
  std::optional<SearchDeadline> Next() {
    ++current_step_;
    if (current_step_ > num_steps_) {
      report_fatal_error("RegionStepDeadlines: more steps than promised");
    }
    if (!total_us_.has_value()) {
      return std::nullopt;
    }
    return start_ + std::chrono::microseconds(*total_us_ * current_step_ /
                                              num_steps_);
  }

 private:
  const std::optional<int64_t> total_us_;
  const int num_steps_;
  const SearchClock::time_point start_;
  int current_step_ = 0;  // 1 during the first step
};

/// Shares the time of one step, decompose, between its searches. First, each
/// subgraph is searched by itself. Then, one search combines them.
///
/// The subgraphs get the first half of the time, and the combining search gets
/// the second half, plus what the subgraphs didn't use.
class DecomposeTimeShares {
 public:
  /// `num_instructions` is how many instructions the subgraphs have together.
  DecomposeTimeShares(SearchDeadline deadline, int num_instructions,
                      SearchClock::time_point start = SearchClock::now())
      : subgraphs_deadline_(start + (deadline - start) / 2),
        combine_deadline_(deadline), instructions_left_(num_instructions) {}

  /// How long the next subgraph's search can take. Call it once per subgraph,
  /// right before its search.
  ///
  /// The time left for subgraphs is shared by size. So if the subgraphs that
  /// haven't been searched yet have 100 instructions, one with 25 gets a
  /// quarter of it.
  int64_t
  GetNextSubgraphTimeUs(int subgraph_instructions,
                        SearchClock::time_point now = SearchClock::now()) {
    if (subgraph_instructions > instructions_left_) {
      report_fatal_error("DecomposeTimeShares: more instructions than "
                         "promised");
    }
    const int64_t time_us = GetTimeLeftUs(subgraphs_deadline_, now) *
                            subgraph_instructions / instructions_left_;
    instructions_left_ -= subgraph_instructions;
    return std::max<int64_t>(1, time_us);
  }

  /// How long the combining search can take.
  int64_t
  GetCombineTimeUs(SearchClock::time_point now = SearchClock::now()) const {
    return GetTimeLeftUs(combine_deadline_, now);
  }

 private:
  const SearchDeadline subgraphs_deadline_;
  const SearchDeadline combine_deadline_;
  int instructions_left_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHDEADLINES_H
