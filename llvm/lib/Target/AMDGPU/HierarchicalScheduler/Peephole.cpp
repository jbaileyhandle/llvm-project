//===- Peephole.cpp - Lower a region's register use in windows ------------===//
//
// See Peephole.h.
//
//===----------------------------------------------------------------------===//

#include "Peephole.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "DfsOccupancyDispatch.h"
#include "GCNRegisterTracker.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

namespace llvm {
namespace hierarchical_scheduler {
namespace {

/// The window sizes to try, in instructions. Each is about 1.5 times the one
/// before. Small windows come first because they can be searched completely in
/// little time.
constexpr int kWindowSizes[] = {16, 24, 36, 48};

/// Where to put the instruction that uses the most registers, in quarters of
/// the window: in the middle, then near the start, then near the end.
constexpr int kQuartersBeforePeak[] = {2, 1, 3};

class Peephole {
 public:
  Peephole(const ScheduleGraph &graph, const LiveIntervals &lis,
           int time_per_instr_us, SearchDeadline deadline)
      : graph_(graph), lis_(lis), time_per_instr_us_(time_per_instr_us),
        deadline_(deadline),
        order_(graph.GetInputScheduleConstructor().GetScheduleOrder()) {}

  SearchResult Run() {
    const SearchClock::time_point start_time = SearchClock::now();
    const SearchTerminationCause cause = ImproveUntilDone();

    ScheduleConstructor schedule(graph_);
    for (const ScheduleNode *node : order_) {
      schedule.Schedule(node);
    }
    // The caller reads more than the register use, such as the spill area.
    schedule.PopulateAllTrackers();
    PrintResult(schedule);

    SearchResult result{std::move(schedule), cause};
    result.winner = "peephole";
    result.dfs_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            SearchClock::now() - start_time)
            .count());
    result.dfs_steps = dfs_steps_;
    return result;
  }

 private:
  /// The instruction where the order uses the most registers.
  struct Peak {
    /// Its position in order_. If several use the most, this is the first.
    int position = 0;
    /// Whether the order meets the kernel's occupancy target even there.
    bool meets_target = false;
  };

  bool IsOutOfTime() const { return SearchClock::now() >= deadline_; }

  SearchTerminationCause ImproveUntilDone() {
    while (true) {
      const Peak peak = FindPeak();
      if (peak.meets_target) {
        return SearchTerminationCause::kPolicySatisfied;
      }
      const bool improved = ImproveAroundPeak(peak.position);

      // A window that ran out of time says nothing about whether others would
      // help, so check the time before giving up.
      if (IsOutOfTime()) {
        return SearchTerminationCause::kTimedOut;
      }
      if (!improved) {
        return SearchTerminationCause::kNoImprovement;
      }
    }
  }

  Peak FindPeak() const {
    Peak peak;
    ScheduleConstructor schedule(graph_);
    int lowest_score = std::numeric_limits<int>::max();
    for (int i = 0; i < static_cast<int>(order_.size()); ++i) {
      schedule.Schedule(order_[i]);

      // The score only depends on the most registers used so far. So it drops
      // for the last time at the instruction that uses the most.
      const int score =
          schedule.GetPressureTracker().GetContinuousOccupancyScore();
      if (score < lowest_score) {
        lowest_score = score;
        peak.position = i;
      }
    }
    peak.meets_target =
        schedule.RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
    return peak;
  }

  /// Tries windows that hold the instruction at `peak_position` in order_,
  /// until one helps. Returns whether one did.
  bool ImproveAroundPeak(int peak_position) {
    const int num_instructions = graph_.NumRealInstructions();

    for (int window_size : kWindowSizes) {
      // In a small region, the largest window is the whole region.
      const int size = std::min(window_size, num_instructions);

      // Near the region's start or end, different placements can give the same
      // window. Don't search it twice.
      std::vector<int> tried_begins;
      for (int quarters : kQuartersBeforePeak) {
        // The window can't hold the entry node (position 0) or the exit node.
        const int begin = std::clamp(peak_position - ((size * quarters) / 4), 1,
                                     1 + num_instructions - size);
        if (llvm::is_contained(tried_begins, begin)) {
          continue;
        }
        tried_begins.push_back(begin);

        if (ImproveWindow(begin, begin + size)) {
          return true;
        }
        if (IsOutOfTime()) {
          return false;
        }
      }
      if (size == num_instructions) {
        return false;
      }
    }
    return false;
  }

  /// Searches the instructions at positions [begin, end) of order_. If the best
  /// order found uses fewer registers, puts it in order_ and returns true.
  bool ImproveWindow(int begin, int end) {
    ++num_windows_;

    // The window's graph also counts the registers that are only live across
    // the window. So its occupancy is the one that the region has there.
    DenseMap<const ScheduleNode *, ScheduleNode *> window_node_to_region_node;
    const auto window = ScheduleGraph::BuildFromOrderWindow(
        graph_, order_, begin, end, window_node_to_region_node);

    const int64_t window_time_us =
        static_cast<int64_t>(time_per_instr_us_) * (end - begin);
    const SearchResult result = RunOccupancyDfs(
        OccupancyPolicy::kContinuousOccupancy, *window, lis_,
        std::min(window_time_us, GetTimeLeftUs(deadline_)),
        /*after_run=*/[](auto &, SearchResult &) {});
    dfs_steps_ += result.dfs_steps.value_or(0);

    auto get_score = [](const ScheduleConstructor &schedule) {
      return schedule.GetPressureTracker().GetContinuousOccupancyScore();
    };
    if (get_score(*result.schedule) <=
        get_score(window->GetInputScheduleConstructor())) {
      return false;
    }

    // Copy the better order into order_. The window holds the same instructions
    // as before, so they fill the same positions, [begin, end), and the rest of
    // order_ stays as it is. For example, if the window was A B C and the
    // search found C A B:
    //
    //   order_ before:  ... X  A B C  Y ...
    //   order_ after:   ... X  C A B  Y ...
    //
    // The search ran on the window's own graph, so its schedule holds that
    // graph's nodes. order_ holds the region's nodes, so look up the region's
    // node for each one. The window's graph also has an entry and an exit node
    // of its own. They stand for no instruction of the region and aren't in the
    // map, so the lookup returns null and they're skipped.
    int position = begin;
    for (const ScheduleNode *node : result.schedule->GetScheduleOrder()) {
      if (const ScheduleNode *region_node =
              window_node_to_region_node.lookup(node)) {
        order_[position] = region_node;
        ++position;
      }
    }
    if (position != end) {
      report_fatal_error("Peephole: a window lost instructions");
    }
    ++num_improved_windows_;
    return true;
  }

  /// Prints the region's register use before and after, and checks that it
  /// didn't get worse.
  void PrintResult(const ScheduleConstructor &schedule) const {
    const GCNRegisterTracker &before =
        graph_.GetInputScheduleConstructor().GetPressureTracker();
    const GCNRegisterTracker &after = schedule.GetPressureTracker();
    llvm::outs() << "\t\tpeephole: vgpr=" << before.GetPeakVGPRNum() << "->"
                 << after.GetPeakVGPRNum()
                 << " sgpr=" << before.GetPeakSGPRNum() << "->"
                 << after.GetPeakSGPRNum() << " windows=" << num_windows_
                 << " improved=" << num_improved_windows_ << "\n";
    if (after.GetContinuousOccupancyScore() <
        before.GetContinuousOccupancyScore()) {
      report_fatal_error("Peephole: the region's register use got worse");
    }
  }

  const ScheduleGraph &graph_;
  const LiveIntervals &lis_;
  const int time_per_instr_us_;
  const SearchDeadline deadline_;

  /// The best order so far, with all of graph_'s nodes.
  std::vector<const ScheduleNode *> order_;

  int num_windows_ = 0;
  int num_improved_windows_ = 0;
  int dfs_steps_ = 0;
};

}  // namespace

SearchResult RunPeephole(const ScheduleGraph &graph, const LiveIntervals &lis,
                         int time_per_instr_us, SearchDeadline deadline) {
  return Peephole(graph, lis, time_per_instr_us, deadline).Run();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
