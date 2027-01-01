//===- SearchProgressLog.cpp - When a search improves -------------------===//
//
// Implementation. See SearchProgressLog.h.
//
//===----------------------------------------------------------------------===//

#include "SearchProgressLog.h"

#include "HierarchicalConfig.h"
#include "ScheduleConstructor.h"

#include <fstream>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

constexpr const char *kFile = "search_progress.csv";

// Rows not written yet.
std::string g_rows;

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
  case SearchTerminationCause::kNoImprovement:
    return "no_improvement";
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
  g_rows += "," + cause.str() + rejections.str() + "\n";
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

void FlushSearchProgress() {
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
            "first_rejection,first_rejection_scheduled\n";
    started = true;
  }
  file << g_rows;
  g_rows.clear();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
