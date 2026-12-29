//===- SearchProgressLog.cpp - When a search improves -------------------===//
//
// Implementation. See SearchProgressLog.h.
//
//===----------------------------------------------------------------------===//

#include "SearchProgressLog.h"

#include "HierarchicalConfig.h"
#include "KnownTails.h"
#include "RegisterAssigner.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"

#include <algorithm>
#include <fstream>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

constexpr const char *kFile = "search_progress.csv";

constexpr const char *kFitOrderingFile = "fit_ordering.csv";

// Rows not written yet.
std::string g_rows;
std::string g_fit_ordering_rows;

// "function,region,instructions" of the active scope. Empty outside a scope.
std::string g_region;

// Rejections since the last search was recorded, indexed by SearchRejection.
int64_t g_rejections[3] = {0, 0, 0};

// The first of those rejections. The count of nodes in place is -1 if there
// hasn't been one.
SearchRejection g_first_rejection = SearchRejection::kTooLong;
int g_first_rejection_scheduled = -1;

void ClearRejections() {
  for (int64_t &count : g_rejections) {
    count = 0;
  }
  g_first_rejection_scheduled = -1;
}

const char *RejectionName(SearchRejection reason) {
  switch (reason) {
  case SearchRejection::kTooLong:
    return "too_long";
  case SearchRejection::kTooManyRegisters:
    return "too_many_registers";
  case SearchRejection::kSeenBefore:
    return "seen_before";
  }
  return "unknown";
}

// The rejection columns of an "end" row.
std::string DescribeRejections() {
  std::string text;
  for (int64_t count : g_rejections) {
    text += "," + std::to_string(count);
  }
  if (g_first_rejection_scheduled < 0) {
    return text + ",,";
  }
  return text + "," + RejectionName(g_first_rejection) + "," +
         std::to_string(g_first_rejection_scheduled);
}

const char *CauseName(SearchTerminationCause cause) {
  switch (cause) {
  case SearchTerminationCause::kFullyExplored:
    return "fully_explored";
  case SearchTerminationCause::kTimedOut:
    return "timed_out";
  case SearchTerminationCause::kPolicySatisfied:
    return "policy_satisfied";
  }
  return "unknown";
}

void AddRow(StringRef search_name, StringRef event,
            const SearchProgressPoint &point, StringRef cause,
            StringRef rejections = ",,,,,") {
  g_rows += g_region + "," + search_name.str() + "," + event.str();
  g_rows += "," + std::to_string(point.elapsed_us);
  g_rows += "," + std::to_string(point.steps);
  g_rows += "," + std::to_string(point.vgprs);
  g_rows += "," + std::to_string(point.sgprs);
  g_rows += "," + std::to_string(point.occupancy);
  g_rows += "," + std::to_string(point.length);
  g_rows += "," + cause.str() + rejections.str();
  g_rows += "," + std::to_string(point.assigned_vgprs);
  g_rows += "," + std::to_string(point.assigned_sgprs) + "\n";
}

}  // namespace

bool IsSearchProgressLogEnabled() {
  return HierarchicalConfig::Get().dump_search_outcomes && !g_region.empty();
}

void CountSearchRejection(SearchRejection reason, int scheduled) {
  ++g_rejections[static_cast<int>(reason)];
  if (g_first_rejection_scheduled < 0) {
    g_first_rejection = reason;
    g_first_rejection_scheduled = scheduled;
  }
}

SearchProgressPoint MeasureSearchProgress(const ScheduleConstructor &schedule,
                                          int64_t elapsed_us, int64_t steps) {
  // An occupancy search doesn't track length, so work on a copy that does.
  ScheduleConstructor copy = schedule;
  copy.PopulateAllTrackers();

  SearchProgressPoint point;
  point.elapsed_us = elapsed_us;
  point.steps = steps;
  point.vgprs = static_cast<int>(copy.GetPressureTracker().GetPeakVGPRNum());
  point.sgprs = static_cast<int>(copy.GetPressureTracker().GetPeakSGPRNum());
  point.occupancy =
      copy.GetPressureTracker().GetAllFactorsRegionOnlyOccupancy();
  point.length = copy.GetLengthTracker().GetCurrentCycle();

  const AssignedRegisterUse assigned = MeasureAssignedRegisters(
      schedule.GetGraph(), schedule.GetScheduleOrder(), kSearchFreeInputs);
  point.assigned_vgprs = assigned.needed.vgprs;
  point.assigned_sgprs = assigned.needed.sgprs;
  return point;
}

SearchProgressRegionScope::SearchProgressRegionScope(StringRef function,
                                                     int region,
                                                     int instructions)
    : previous_(g_region) {
  g_region = function.str() + "," + std::to_string(region) + "," +
             std::to_string(instructions);
  // Drop rejections from searches that ran outside any scope.
  ClearRejections();
}

SearchProgressRegionScope::~SearchProgressRegionScope() {
  g_region = previous_;
}

void RecordSearchProgress(StringRef search_name,
                          const ScheduleConstructor &start,
                          ArrayRef<SearchProgressPoint> better,
                          int64_t end_us, int64_t end_steps,
                          SearchTerminationCause cause) {
  if (!IsSearchProgressLogEnabled()) {
    return;
  }

  SearchProgressPoint last =
      MeasureSearchProgress(start, /*elapsed_us=*/0, /*steps=*/0);
  AddRow(search_name, "start", last, "");

  for (const SearchProgressPoint &point : better) {
    AddRow(search_name, "better", point, "");
    last = point;
  }

  // The end row repeats the final order's numbers.
  last.elapsed_us = end_us;
  last.steps = end_steps;
  AddRow(search_name, "end", last, CauseName(cause), DescribeRejections());
  ClearRejections();
}

void RecordFitCheckStats(StringRef search_name, const FitCheckStats &stats,
                         const KnownTailCache *cache, int64_t elapsed_us,
                         int64_t steps) {
  if (!IsSearchProgressLogEnabled()) {
    return;
  }
  g_fit_ordering_rows += g_region + "," + search_name.str();
  for (int64_t value :
       {elapsed_us, steps, stats.checks, stats.fits, stats.steps,
        stats.lookups, stats.hits, stats.unknown_issued, stats.learned,
        stats.learned_sets, stats.check_ns / 1000,
        cache != nullptr ? cache->GetEntryCount() : 0,
        cache != nullptr ? cache->GetMemoryBytes() : 0}) {
    g_fit_ordering_rows += "," + std::to_string(value);
  }
  g_fit_ordering_rows += "\n";
}

void RecordAssignedRegisters(const ScheduleGraph &graph, StringRef function,
                             int region) {
  if (!HierarchicalConfig::Get().dump_search_outcomes) {
    return;
  }

  // Start a new file for the first region, as FlushSearchProgress does.
  static bool started = false;
  std::ofstream file("assigned_registers.csv",
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,region,instructions,free_inputs,live_vgprs,live_sgprs,"
            "assigned_vgprs,assigned_sgprs,free_vgpr_1,free_vgpr_2,"
            "free_vgpr_3,free_vgpr_4,free_sgpr_1,free_sgpr_2,free_sgpr_3,"
            "free_sgpr_4,counted_vgprs,counted_sgprs\n";
    started = true;
  }

  const ArrayRef<const ScheduleNode *> order =
      graph.GetInputScheduleConstructor().GetScheduleOrder();

  // The most live at once. Normally that includes the inputs and results of the
  // instruction that's issuing. Unless registers.count_by=live, the
  // tracker's peak is something else, so use the most that are live between
  // instructions, which can be a bit lower.
  GCNRegisterTracker tracker(graph);
  int live_vgprs = 0;
  int live_sgprs = 0;
  for (const ScheduleNode *node : order) {
    tracker.Schedule(node);
    const GCNRegPressure &live = tracker.GetCurrentPressure();
    live_vgprs = std::max(live_vgprs, static_cast<int>(live.getVGPRNum(false)));
    live_sgprs = std::max(live_sgprs, static_cast<int>(live.getSGPRNum()));
  }
  if (tracker.GetAssignerOrNull() == nullptr) {
    live_vgprs = static_cast<int>(tracker.GetPeakVGPRNum());
    live_sgprs = static_cast<int>(tracker.GetPeakSGPRNum());
  }

  using FreeInputs = RegisterAssigner::FreeInputs;
  for (FreeInputs free_inputs :
       {FreeInputs::kBeforeResults, FreeInputs::kAfterResults}) {
    const AssignedRegisterUse use =
        MeasureAssignedRegisters(graph, order, free_inputs);
    file << function.str() << "," << region << "," << order.size() << ","
         << (free_inputs == FreeInputs::kBeforeResults ? "before_results"
                                                       : "after_results")
         << "," << live_vgprs << "," << live_sgprs << "," << use.needed.vgprs
         << "," << use.needed.sgprs;
    for (int width = 1; width <= 4; ++width) {
      file << "," << use.free_at_peak.GetVgprs(width);
    }
    for (int width = 1; width <= 4; ++width) {
      file << "," << use.free_at_peak.GetSgprs(width);
    }
    // What the searches compared with their limits, whichever way they count.
    file << "," << tracker.GetPeakVGPRNum() << "," << tracker.GetPeakSGPRNum();
    file << "\n";
  }
}

static void FlushFitOrdering() {
  if (g_fit_ordering_rows.empty()) {
    return;
  }

  // Start a new file on the first flush, as FlushSearchProgress does.
  static bool started = false;
  std::ofstream file(kFitOrderingFile,
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,region,instructions,search,elapsed_us,steps,checks,"
            "checks_that_fit,check_steps,cache_lookups,cache_hits,"
            "unknown_issued,learned,learned_sets,check_us,cache_entries,"
            "cache_bytes\n";
    started = true;
  }
  file << g_fit_ordering_rows;
  g_fit_ordering_rows.clear();
}

void RecordAllocationCheck(const ScheduleConstructor &order, int needed,
                           int allowed, int limit_after, int64_t elapsed_us) {
  if (!IsSearchProgressLogEnabled() || g_region.empty()) {
    return;
  }
  static bool started = false;
  std::ofstream file("allocation_checks.csv",
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,region,instructions,length,counted_vgprs,"
            "simulated_vgprs,allowed_vgprs,limit_after,elapsed_us\n";
    started = true;
  }
  file << g_region << "," << order.GetScheduleLength() << ","
       << order.GetPressureTracker().GetPeakVGPRNum() << "," << needed << ","
       << allowed << "," << limit_after << "," << elapsed_us << "\n";
}

void RecordBackUp(int target, int landed) {
  if (!IsSearchProgressLogEnabled() || g_region.empty()) {
    return;
  }
  static bool started = false;
  std::ofstream file("back_ups.csv",
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,region,instructions,target,landed\n";
    started = true;
  }
  file << g_region << "," << target << "," << landed << "\n";
}

void RecordSimulatedVgprs(StringRef function, int vgprs) {
  static bool started = false;
  std::ofstream file("simulated_vgprs.csv",
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,simulated_vgprs\n";
    started = true;
  }
  file << function.str() << "," << vgprs << "\n";
}

void FlushSearchProgress() {
  FlushFitOrdering();
  if (g_rows.empty()) {
    return;
  }

  // Start a new file on the first flush, then append for later functions.
  // Like search_outcomes.csv, this isn't safe if several compiles share a
  // directory.
  static bool started = false;
  std::ofstream file(kFile, started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,region,instructions,search,event,elapsed_us,steps,"
            "vgprs,sgprs,occupancy,length,stop,rejected_too_long,"
            "rejected_too_many_registers,rejected_seen_before,"
            "first_rejection,first_rejection_scheduled,assigned_vgprs,"
            "assigned_sgprs\n";
    started = true;
  }
  file << g_rows;
  g_rows.clear();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
