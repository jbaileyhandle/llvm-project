//===- SearchProgressLog.h - When a search improves -----------*- C++ -*-===//
//
// Writes search_progress.csv, which shows how a region's best order improves
// as a depth-first search runs. It is meant for choosing search time limits:
// one long run shows what every shorter limit would have found.
//
// Each search writes one "start" row for the order it began from, one "better"
// row each time it finds a better order, and one "end" row saying why it
// stopped. Every row has the region's instruction count, so a limit can be
// compared against region size.
//
// A length search abandons a partial order as soon as it can't lead to an
// acceptable schedule. The "end" row counts these rejections by cause, and
// says what caused the first one and how many instructions were in place by
// then. Up to that point the search has only followed its ranking, so the
// first rejection shows what the ranking runs into.
//
// Only searches of a whole region in the occupancy and length passes are
// logged. Searches of subgraphs and load_tiers searches are not. Written only
// with the misched.txt option dump_search_outcomes.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPROGRESSLOG_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPROGRESSLOG_H

#include "SearchTerminationCause.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/StringRef.h"
#include <cstdint>
#include <optional>
#include <string>

namespace llvm {
namespace hierarchical_scheduler {

class KnownTailCache;
class ScheduleConstructor;
class ScheduleGraph;
struct FitCheckStats;

/// The best order a search had at one moment.
struct SearchProgressPoint {
  int64_t elapsed_us;  // since the search was created, like its time limit
  int64_t steps;       // instructions scheduled so far, counting retries
  int vgprs;           // peak register counts
  int sgprs;
  int occupancy;
  int length;          // cycles

  // The registers needed if each one is given a place (see RegisterAssigner.h).
  int assigned_vgprs;
  int assigned_sgprs;
};

/// Why a length search abandoned a partial order. The checks run in this
/// order and stop at the first that applies, so an order that is both too long
/// and over the register limit counts as kTooLong.
enum class SearchRejection {
  kTooLong,           // can't finish within the target length
  kTooManyRegisters,  // over the occupancy target's registers, or more spills
  kSeenBefore,        // no better than an earlier order of the same nodes
};

/// Counts one rejection, made after `scheduled` nodes were in place. Always
/// counts, whether or not the log is on, because checking would cost more
/// than counting. RecordSearchProgress writes the counts and clears them.
void CountSearchRejection(SearchRejection reason, int scheduled);

/// Whether to collect points at all, so a search does no extra work when the
/// log is off.
bool IsSearchProgressLogEnabled();

/// Measures `schedule`, which must be complete. Computes the length even if
/// the search itself doesn't track it.
SearchProgressPoint MeasureSearchProgress(const ScheduleConstructor &schedule,
                                          int64_t elapsed_us, int64_t steps);

/// Names the region being searched for as long as this object exists. The
/// code that runs a search doesn't know which region it belongs to. Searches
/// that run outside any such scope aren't logged.
class SearchProgressRegionScope {
 public:
  SearchProgressRegionScope(StringRef function, int region, int instructions);
  ~SearchProgressRegionScope();
  SearchProgressRegionScope(const SearchProgressRegionScope &) = delete;
  SearchProgressRegionScope &operator=(const SearchProgressRegionScope &) =
      delete;

 private:
  std::string previous_;
};

/// Adds one finished search. `search_name` says which search it was, e.g.
/// "occupancy". `start` is the order it began from, `better` the improvements
/// in the order they were found, and `end` when it stopped.
void RecordSearchProgress(StringRef search_name,
                          const ScheduleConstructor &start,
                          ArrayRef<SearchProgressPoint> better,
                          int64_t end_us, int64_t end_steps,
                          SearchTerminationCause cause);

/// Adds one finished search that used length.order_by_fit to fit_ordering.csv.
/// `cache` may be null. The cache's size covers every search that shared it so
/// far, and the other columns cover this search only.
void RecordFitCheckStats(StringRef search_name, const FitCheckStats &stats,
                         const KnownTailCache *cache, int64_t elapsed_us,
                         int64_t steps);

/// Adds one region's final order to assigned_registers.csv, to compare
/// predictions with the registers that LLVM's allocator uses. Has the most live
/// registers at once, and what RegisterAssigner needs with each FreeInputs.
void RecordAssignedRegisters(const ScheduleGraph &graph, StringRef function,
                             int region);

/// Adds one finished order that length.simulate_allocation checked to
/// allocation_checks.csv. `needed` is the VGPRs that LLVM's allocator would
/// probably use for the function, and `allowed` is the most it may use.
/// `limit_after` is the search's own limit after the check. `elapsed_us` is how
/// long the check took.
void RecordAllocationCheck(const ScheduleConstructor &order, int needed,
                           int allowed, int limit_after, int64_t elapsed_us);

/// Adds one use of length.back_up_before_peak to back_ups.csv. The search meant
/// to go back until `target` instructions were left issued, and found an
/// instruction to go on with when `landed` were.
void RecordBackUp(int target, int landed);

/// Adds a function's final order to simulated_vgprs.csv.
void RecordSimulatedVgprs(StringRef function, int vgprs);

/// Writes the collected rows to ./search_progress.csv and
/// ./fit_ordering.csv, and clears them.
void FlushSearchProgress();

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPROGRESSLOG_H
