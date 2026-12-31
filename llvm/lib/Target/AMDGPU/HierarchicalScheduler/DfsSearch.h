//===- DfsSearch.h - Depth-first search over schedules -------*- C++ -*-===//
//
// Generic DFS over complete schedules for a single region. The Policy
// class specifies the objective metric, ready-list ordering, and
// bounding; see SearchPolicies.h for concrete policies.
//
// Header-only template. A .cpp is not needed unless explicit
// instantiations are required.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_DFSSEARCH_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_DFSSEARCH_H

#include <chrono>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "FinishableSetCache.h"
#include "FinishedOrderCheck.h"
#include "FitOrderedReadyList.h"
#include "GCNSubtarget.h"
#include "HierarchicalConfig.h"
#include "ParetoHistoryTracker.h"
#include "PressureHistoryTracker.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "SearchProgressLog.h"
#include "SearchResult.h"
#include "SubgraphFormation.h"
#include "llvm/ADT/SmallVector.h"

namespace llvm {
class LiveIntervals;

namespace hierarchical_scheduler {

// Policy contract (the static methods below — Policy classes don't
// inherit, they just have these by name):
//   static constexpr ScoreRecipe kScoreRecipe;
//   static void FilterAndSortReadyList(
//       const ScheduleConstructor &working,
//       SmallVectorImpl<const ScheduleNode *> &out);
//   static bool ShouldBoundSearch(
//       const ScheduleConstructor &schedule_constructor,
//       const ScheduleConstructor &best_schedule_constructor,
//       std::optional<ParetoHistoryTracker> &length_history,
//       std::optional<PressureHistoryTracker> &pressure_history);
//   static bool ShouldEndSearch(
//       const ScheduleConstructor &schedule_constructor,
//       const ScheduleConstructor &best_schedule_constructor);
//
// DfsSearch constructs the history tracker each policy declares
// via its kHistory constant (see HistoryKind in
// ScheduleConstructor.h): kParetoHistoryTracker populates
// length_history, kPressureHistoryTracker populates
// pressure_history, kNone populates neither. A policy receives a
// populated optional for the tracker it declared and nullopt for
// the other, which it must not dereference.
//
// FilterAndSortReadyList is provided with a default by SearchPolicyBase
// (see SearchPolicies.h); concrete policies override as needed.
//
// FilterAndSortReadyList produces a per-Recurse snapshot in the
// policy's iteration order. DfsSearch iterates that snapshot via
// ScheduleConstructor::Schedule(node) — the underlying ready list is
// maintained in topo_index ascending order by ScheduleConstructor for
// O(log K) insert/lookup, but the iteration order is whatever the
// policy says.
//
// ShouldBoundSearch is a LOCAL prune: returning true abandons the
// current subtree but lets the search continue elsewhere. Called on
// partial schedules. ShouldEndSearch is a GLOBAL terminate:
// returning true stops the entire search and Run() returns whatever
// best is currently held. Called on completed schedules, after the
// IsBetterThan/update step.
template <typename Policy>
class DfsSearch {
 public:
  // timeout_us is the per-region wall-clock budget in microseconds; nullopt
  // disables the timeout entirely (used by shakedown oracles that need
  // exhaustive search). Default 10000000 (10s). Microseconds so sub-millisecond
  // per-instruction budgets are enforced without truncation. Pass explicitly
  // when a different budget is wanted.
  //
  // Subgraph formation is not the search's concern: the pass forms (per
  // its configured strategy) before constructing the search, which then
  // runs over the already-formed graph.
  DfsSearch(ScheduleGraph &graph, const LiveIntervals &lis,
            std::optional<int64_t> timeout_us = std::optional<int64_t>(10000000))
      // best_schedule_constructor_ reads graph.GetInputScheduleConstructor()
      // — the input snapshot captured in BuildFromSUnits Phase 4 and never
      // re-derived, so it stays a valid (unconstrained) baseline to beat.
      : lis_(&lis),
        timeout_us_(timeout_us),
        // Working is shaped by the policy's recipe plus its declared
        // extra needs: it carries exactly the trackers the policy
        // compares, bounds, or sorts on — the search's hot path pays
        // for nothing else. Consumers that want more are served by
        // Run(), which calls PopulateAllTrackers on the outgoing
        // result so every search returns a fully queryable schedule
        // regardless of policy.
        working_schedule_constructor_(graph, Policy::kScoreRecipe,
                                      Policy::kExtraTrackers),
        best_schedule_constructor_(graph.GetInputScheduleConstructor()),
        // length_history_ / pressure_history_ are conditional on the
        // policy's explicit kHistory declaration (see HistoryKind):
        // kParetoHistoryTracker populates length_history_ with a
        // null pressure_history, kPressureHistoryTracker the
        // reverse, kNone neither. The conditional avoids
        // constructing a memo the policy would never query. Each
        // tracker's dominance dims follow the policy's recipe from
        // there (see the tracker headers).
        length_history_(
            Policy::kHistory == HistoryKind::kParetoHistoryTracker
                ? std::optional<ParetoHistoryTracker>(
                      std::in_place,
                      &working_schedule_constructor_.GetScheduledSetTracker(),
                      &working_schedule_constructor_.GetLengthTracker(),
                      &working_schedule_constructor_.GetPressureTracker(),
                      // Nullable by ParetoHistoryTracker's contract;
                      // null for policies that don't build an ILP
                      // tracker (the max-length and pipe-mix
                      // policies).
                      working_schedule_constructor_.GetIlpTrackerOrNull(),
                      // Nullable likewise; non-null only for the
                      // pipe-mix policy (kIntermixCredit recipes).
                      working_schedule_constructor_
                          .GetPipeStalenessTrackerOrNull(),
                      Policy::kScoreRecipe)
                : std::nullopt),
        pressure_history_(
            Policy::kHistory == HistoryKind::kPressureHistoryTracker
                ? std::optional<PressureHistoryTracker>(
                      std::in_place,
                      &working_schedule_constructor_.GetScheduledSetTracker(),
                      &working_schedule_constructor_,
                      Policy::kScoreRecipe)
                : std::nullopt),
        finishable_set_cache_(Policy::TriesFittingFirst()
                                  ? std::optional<FinishableSetCache>(
                                        std::in_place, graph)
                                  : std::nullopt) {
    // Stamp the stopwatch's lifetime_start at construction. (This
    // first Start() also seeds current_run_start, which Run()
    // overwrites on every entry.) timing_.lifetime_start is
    // unaffected by ResetForReuse, so it spans every Run() of
    // any outer loop driving this DfsSearch — and so does the
    // timeout check, which derives elapsed against it.
    timing_.Start();
    // Populate working's max-schedule-cycle table from the
    // current effective bound (best holds the input schedule
    // here, so the seed reflects the input-derived bound).
    RecomputeWorkingMaxScheduleCycles();
    // best_schedule_constructor_ is copy-constructed from the
    // graph's input schedule (built by BuildFromSUnits as Phase 4).
    // That gives us a complete valid schedule matching the region's
    // current MF order before any DFS step runs, so DFS guarantees
    // non-regression against the input MF order — no separate
    // outer-level comparison needed.
    //
    // The input schedule was built on the PRE-formation graph, but
    // it's still a valid baseline post-formation: the metrics
    // compared by IsBetterThan (current_cycle for length, peak
    // GCNRegPressure for occupancy) are functions of the real-
    // instruction schedule order plus per-node register info,
    // neither of which formation touches. Formation only constrains
    // which orders DFS will explore; the input baseline is the
    // unconstrained reference, and the post-formation search keeps
    // it iff no constrained schedule beats it.
    //
    // Note: best's ready list uses the default (topo_index) comparator
    // since input_schedule_constructor_ was built with the default.
    // That's fine — best is read-only after construction from the
    // DFS's perspective; we never iterate its ready list for order.
  }

  // Runs DFS and returns a SearchResult. Calls timing_.Start() at
  // entry, which resets current_run_start so per-Run telemetry
  // (GetCurrentRunElapsedMs) measures from this point.
  // timing_.lifetime_start was set at construction and is not
  // touched here.
  //
  // SearchResult::schedule is always populated for DFS — best is
  // seeded with the input order, so worst case it carries a copy
  // of the input (see SearchResult.h). It is therefore never
  // nullopt here; the optional shape exists for searches that can
  // genuinely produce nothing (BFS-DP).
  SearchResult Run() {
    timing_.Start();
    int64_t steps_before =
        working_schedule_constructor_.ScheduleCallCount().lifetime;
    Recurse();
    while (start_over_) {
      StartOver();
      Recurse();
    }
    SearchResult result{best_schedule_constructor_, GetTerminationCause()};
    // Every search returns a fully queryable schedule: backfill any
    // tracker the policy's recipe didn't build. Applied to the
    // outgoing copy, not best_ — internal state stays lean for
    // further Run() calls.
    result.schedule->PopulateAllTrackers();
    // Throughput telemetry: wall-clock and Schedule calls for this
    // Run(). Lifetime delta (not current_run) so it is correct even
    // if Run() is called more than once on this search.
    result.dfs_ms = static_cast<int>(timing_.CurrentRunElapsedMs());
    result.dfs_steps = static_cast<int>(
        working_schedule_constructor_.ScheduleCallCount().lifetime -
        steps_before);
    return result;
  }

  // From now on, asks `check` about every finished order that beats the best
  // one so far, and drops the order if the check rejects it. For checks that
  // need a finished order, or are too slow to run at every step.
  //
  // After kRejectAndStartOver, the search starts over from an empty schedule.
  // After kReject, it goes on from the end of the dropped order, undoing the
  // last choices first. That can take very long to get anywhere if the choices
  // that used too many registers came much earlier.
  //
  // Starting over keeps the best order so far, and doesn't reset the time
  // limit.
  //
  // An empty `check` accepts everything.
  void SetFinishedOrderCheck(FinishedOrderCheck check) {
    finished_order_check_ = std::move(check);
  }

  // Wall-clock elapsed (milliseconds) for the most recent Run().
  // Read right after Run() returns; calling later includes idle
  // time after the run ended (this stopwatch has no captured
  // end — see DualRunAndLifetimeStopwatch).
  int64_t GetCurrentRunElapsedMs() const {
    return timing_.CurrentRunElapsedMs();
  }

  // Wall-clock elapsed (milliseconds) since this DfsSearch was
  // constructed. Live; reflects "now" each time it's called.
  int64_t GetRegionElapsedMs() const {
    return timing_.LifetimeElapsedMs();
  }

  // Reset state so this DfsSearch can be Run() again — drives
  // working back to empty via UnscheduleAll, clears the history
  // trackers, re-seeds best from the graph's input baseline,
  // clears should_end_search_, and stores target_length for the
  // next Run()'s bound.
  //
  // Region-scope fields (region_start_time_, region_deadline_,
  // region_timed_out_) are intentionally NOT touched; they persist
  // across this DfsSearch's full lifetime so the same time budget
  // covers all Run() calls. If the region deadline has already
  // passed, the next Recurse will observe that immediately and
  // exit.
  //
  // Designed for outer loops that walk a target value over
  // multiple Run() calls (see ScheduleRegionForLengthPass).
  void ResetForReuse(int requested_target_length) {
    working_schedule_constructor_.Reset();
    if (length_history_) {
      length_history_->Reset();
    }
    if (pressure_history_) {
      pressure_history_->Reset();
    }
    best_schedule_constructor_ =
        working_schedule_constructor_.GetGraph().GetInputScheduleConstructor();
    should_end_search_ = false;
    requested_target_length_ = requested_target_length;
    stop_at_first_better_order_ = false;
    run_end_us_ = std::nullopt;
    run_timed_out_ = false;
    RecomputeWorkingMaxScheduleCycles();
  }

  // Like ResetForReuse, but the next Run() only answers whether some order is
  // at most `target_length` long. It returns as soon as it finds one, instead
  // of looking for even shorter ones.
  //
  // It also gives up after `run_limit_us`, on top of the region's time limit.
  // nullopt means no extra limit. RunTimedOut() then says whether it gave up.
  void ResetForExactTarget(int target_length,
                           std::optional<int64_t> run_limit_us) {
    ResetForReuse(target_length);
    stop_at_first_better_order_ = true;
    if (run_limit_us.has_value()) {
      run_end_us_ = timing_.LifetimeElapsedUs() + *run_limit_us;
    }
  }

  // Whether the most recent Run() reached the limit from ResetForExactTarget.
  bool RunTimedOut() const { return run_timed_out_; }

  // Microseconds since this DfsSearch was constructed, which is what the
  // region's time limit is compared with.
  int64_t GetRegionElapsedUs() const { return timing_.LifetimeElapsedUs(); }

  // True iff the region-level deadline (set in the ctor's
  // timeout_us argument past construction time) has been reached
  // at some point during this DfsSearch's lifetime, and a Recurse
  // aborted as a result. Sticky once set. The
  // single-bool shape is correct for this concept: once the
  // region deadline fires, the search exits and we don't start
  // another Run(), so a per-run vs lifetime distinction wouldn't
  // add information. A future per-run deadline (separate concept,
  // separate field) would get a DualRunAndLifetimeFlag because
  // its per-run and lifetime values can genuinely diverge.
  bool RegionTimedOut() const { return region_timed_out_; }

  // How the most recent Run ended. The three cases:
  //   kFullyExplored:   recursion drained naturally — every reachable
  //                     schedule was visited. Returned best is
  //                     provably optimal under the policy. (Not if
  //                     finished_order_check_ dropped an order: the
  //                     history then skips partial orders that look no
  //                     better than the dropped one's, although the
  //                     check might have accepted what they lead to.
  //                     If the search started over, the lower limits
  //                     can also rule out such orders.)
  //   kPolicySatisfied: Policy::ShouldEndSearch returned true on a
  //                     complete schedule (for the occupancy policy,
  //                     the current best hit the function occupancy
  //                     target). The policy decided the current best
  //                     is good enough; could have kept going but
  //                     saw no point.
  //   kTimedOut:        the region budget (the ctor's timeout_us
  //                     argument) was exhausted before search
  //                     completed and before the
  //                     policy declared success. Returned best is
  //                     the best found so far; no optimality claim,
  //                     and the search would have kept looking for
  //                     something better.
  //
  // Per single Run() the two end-paths (timeout vs. policy) are
  // mutually exclusive: timeout returns up the stack immediately,
  // and policy fires only at a completed schedule, after which the
  // unwind doesn't re-enter Recurse and therefore doesn't re-check
  // the timeout. So we can derive the cause from the existing
  // flags without an extra "policy fired" bit. (The order of the
  // checks below codifies "if policy fired, classify as
  // policy-satisfied even if a stale region_timed_out_ from a
  // hypothetical earlier Run also happens to be set" — relevant
  // only if a future caller starts running multiple Run()s per
  // region; the occupancy pass runs Run() exactly once.)
  SearchTerminationCause GetTerminationCause() const {
    if (run_timed_out_) {
      return SearchTerminationCause::kTimedOut;
    }
    if (should_end_search_ && !region_timed_out_) {
      return SearchTerminationCause::kPolicySatisfied;
    }
    if (region_timed_out_) {
      return SearchTerminationCause::kTimedOut;
    }
    return SearchTerminationCause::kFullyExplored;
  }

  // Read-only access to the working constructor's
  // schedule-call counter. `.current_run` measures search effort
  // for the current Run() in isolation; `.lifetime` is the
  // cumulative across all Run()s. Compare to the region's node
  // count: equal means a single linear pass with no backtracking;
  // N * K means roughly K average orderings explored per node.
  const DualRunAndLifetimeCounter &ScheduleCallCount() const {
    return working_schedule_constructor_.ScheduleCallCount();
  }

  // Read-only access to the length history tracker. nullopt for
  // policies whose recipe doesn't route to LHT (see ctor for the
  // gating predicate). Callers that just need the prune counter or
  // memory-cap-hit flag should prefer the helpers below, which
  // return a default-constructed (zero / false) value when the
  // tracker wasn't built -- avoids a has_value() check at every
  // call site.
  const std::optional<ParetoHistoryTracker> &GetParetoHistoryTracker() const {
    return length_history_;
  }
  DualRunAndLifetimeCounter LengthHistoryPruneCount() const {
    return length_history_ ? length_history_->PruneCount()
                           : DualRunAndLifetimeCounter{};
  }
  DualRunAndLifetimeFlag LengthHistoryMemoryCapHit() const {
    return length_history_ ? length_history_->MemoryCapHit()
                           : DualRunAndLifetimeFlag{};
  }

  // Diagnostic counters — total count of complete schedules
  // visited (every time Recurse hit working.IsDone()) and total
  // count of best updates (every time IsBetterThan returned true).
  // Useful for understanding search behavior:
  //   complete_schedules_count == 1 → search found one path,
  //     never backtracked to a different completion.
  //   complete_schedules_count >> 1, best_updates_count == 1 →
  //     search found many completions but only the first beat
  //     the seeded baseline (alternatives didn't improve on
  //     IsBetterThan's metric).
  //   best_updates_count > 1 → tiebreak / strictly-better updates
  //     fired more than once during search.
  // Lifetime values; never reset (no per-Run distinction yet —
  // add if needed).
  int CompleteSchedulesCount() const {
    return complete_schedules_count_;
  }
  int BestUpdatesCount() const { return best_updates_count_; }

  // Adds this search to search_progress.csv under `search_name`. Call it right
  // after the last Run(), because the end time is read here. Does nothing
  // unless the log is on.
  void LogProgress(StringRef search_name) const {
    if (!IsSearchProgressLogEnabled()) {
      return;
    }
    RecordSearchProgress(
        search_name,
        working_schedule_constructor_.GetGraph().GetInputScheduleConstructor(),
        progress_points_, timing_.LifetimeElapsedUs(),
        ScheduleCallCount().lifetime, GetTerminationCause());
  }
  // Number of times a candidate beat `best` per our tracker but was
  // rejected by the per-candidate LLVM-tracker verification because
  // LLVM's count allowed fewer waves than ours. Always 0 unless
  // verify_with_llvm_tracker is on. Non-zero means the two trackers
  // disagree: ours counted too few registers, or LLVM's too many.
  int LlvmTrackerRejectionsCount() const {
    return llvm_tracker_rejections_count_;
  }

  // Read-only access to the pressure history tracker. nullopt for
  // policies whose recipe doesn't route to PHT (see ctor for the
  // gating predicate). Mirrors GetParetoHistoryTracker -- prefer
  // the helpers below for prune-count / cap-hit consumers.
  const std::optional<PressureHistoryTracker> &GetPressureHistoryTracker()
      const {
    return pressure_history_;
  }
  DualRunAndLifetimeCounter PressureHistoryPruneCount() const {
    return pressure_history_ ? pressure_history_->PruneCount()
                             : DualRunAndLifetimeCounter{};
  }
  DualRunAndLifetimeFlag PressureHistoryMemoryCapHit() const {
    return pressure_history_ ? pressure_history_->MemoryCapHit()
                             : DualRunAndLifetimeFlag{};
  }

  // Test-only: enable delta-based synthetic pressure on both the
  // working and best schedule constructors' pressure trackers,
  // and seed best's max_pressure_ to a deliberately-bad value so
  // working can beat it on the first IsBetterThan and the search
  // exercises real best-update behavior. Must be called before
  // Run(). After this, Schedule(node) applies
  // per_node_vgpr_deltas[node->GetTopoIndex()] to cur_pressure_'s
  // VGPR32 component instead of going through GCNRegPressure /
  // MRI machinery; see GCNRegisterTracker::EnableTestModeForTest
  // for the full contract.
  //
  // best_initial_vgpr_peak default is 255 — saturates past
  // gfx906's integer-occupancy cliffs so any synthetic working
  // peak under that beats it. Tests can lower it if they want a
  // tighter initial bound.
  void EnableTestModeForTest(const std::vector<int> &per_node_vgpr_deltas,
                             unsigned best_initial_vgpr_peak = 255) {
    working_schedule_constructor_.GetPressureTrackerForTest()
        .EnableTestModeForTest(per_node_vgpr_deltas);
    // best_ doesn't get Schedule()d directly by DFS; it's only
    // overwritten via copy assignment from working_ on
    // IsBetterThan, which carries working's test-mode state along
    // with everything else. So we only need to seed best_'s
    // max_pressure_ here, deliberately worse than any synthetic
    // working completion will reach.
    best_schedule_constructor_.GetPressureTrackerForTest()
        .SetMaxPressureForTest(GCNRegPressure(best_initial_vgpr_peak));
  }

 private:
  // Re-derive working's per-node max-schedule-cycle table from
  // the current iteration target and best-schedule length. The
  // effective bound is min(requested_target_length_,
  // best_length - improvement_offset): smaller of the explicit
  // iteration target the outer driver set and the
  // strict-improvement (or same-length-allowed) bound implied by
  // the best schedule found so far. Called whenever either input
  // changes — at construction, at each ResetForReuse, and after
  // every best-improvement event in Recurse.
  //
  // The improvement_offset is policy-controlled via the recipe's
  // RefinesAtSameLength() helper (true when the recipe is length-
  // primary AND has tiebreak slots). When true, bound is relaxed
  // from best.length - 1 to best.length so same-length completions
  // are produced and IsBetterThan picks among them via the
  // tiebreak slots.
  //   not refining: offset = 1 → bound = best.length - 1, only
  //     strictly shorter completions are produced.
  //   refining:     offset = 0 → bound = best.length, same-length
  //     completions allowed.
  void RecomputeWorkingMaxScheduleCycles() {
    // Only meaningful when the policy's recipe has kScheduleLength
    // (and therefore working SC's length tracker is built).
    // Occupancy-primary policies don't compare on length and
    // don't gate on max-acceptable-length; skip cleanly.
    if constexpr (!Policy::kScoreRecipe.HasDim(
                      ScoreDimension::kScheduleLength)) {
      return;
    } else if constexpr (!Policy::kScoreRecipe.IsLengthPrimary()) {
      // Length is a bounded FEASIBILITY dim, not the objective
      // (e.g. the pipe-mix policy: credit-primary, length as
      // tie-break within a slack target). The best schedule's
      // length must NOT tighten the bound — a better-scoring
      // completion may legitimately be LONGER than the current
      // best, anywhere up to the driver's target. Best-improvement
      // is enforced by the recipe's score comparison, not by the
      // length bound.
      working_schedule_constructor_.SetMaxAcceptableScheduleLength(
          requested_target_length_);
    } else {
      int best_length = best_schedule_constructor_.GetScheduleLength();
      constexpr int kImprovementOffset =
          Policy::kScoreRecipe.RefinesAtSameLength() ? 0 : 1;
      working_schedule_constructor_.SetMaxAcceptableScheduleLength(
          std::min(requested_target_length_,
                   best_length - kImprovementOffset));
    }
  }

  // If the region elapsed time has reached the policy's per-region
  // budget, set region_timed_out_ (for telemetry) and
  // should_end_search_ (for propagation through the recursion),
  // and return true so the caller can unwind. Reuses
  // should_end_search_ for propagation: each recursive frame
  // already checks it after every child returns and unwinds when
  // set, so the search exits cleanly and Run() returns the seeded
  // baseline (or anything better DFS managed to find before the
  // wall hit). steady_clock::now() on Linux is vDSO-backed (~20ns),
  // so calling on every Recurse() entry is cheap.
  //
  // Does the same for the limit from ResetForExactTarget, except that it sets
  // run_timed_out_.
  bool EndSearchIfTimedOut() {
    if (run_end_us_.has_value() &&
        timing_.LifetimeElapsedUs() >= *run_end_us_) {
      run_timed_out_ = true;
      should_end_search_ = true;
      return true;
    }

    // nullopt = timeout disabled (e.g., shakedown oracles where any
    // early exit would yield a suboptimal reference answer).
    if (!timeout_us_.has_value() ||
        timing_.LifetimeElapsedUs() < *timeout_us_) {
      return false;
    }
    region_timed_out_ = true;
    should_end_search_ = true;
    return true;
  }

  // Whether the search may keep the order it just finished, according to the
  // check from SetFinishedOrderCheck. Without a check, it always may. If the
  // check asks to start over, this also makes the search do that.
  bool PassesFinishedOrderCheck() {
    const bool has_check = static_cast<bool>(finished_order_check_);
    if (!has_check) {
      return true;
    }

    switch (finished_order_check_(working_schedule_constructor_)) {
      case FinishedOrderVerdict::kAccept:
        return true;
      case FinishedOrderVerdict::kReject:
        return false;
      case FinishedOrderVerdict::kRejectAndStartOver:
        // should_end_search_ makes every Recurse return. Run then sees
        // start_over_ and starts again.
        start_over_ = true;
        should_end_search_ = true;
        return false;
    }
    llvm_unreachable("unknown FinishedOrderVerdict");
  }

  // Gets ready to search again from an empty schedule, after Recurse returned
  // because the check asked to start over. Recurse undoes each step before it
  // returns, so the working schedule is already empty.
  void StartOver() {
    start_over_ = false;
    should_end_search_ = false;

    // The history has the partial orders that led to the rejected order. If it
    // kept them, the search would skip them now, although they may also lead to
    // an order that the check accepts.
    if (length_history_) {
      length_history_->Reset();
    }
    if (pressure_history_) {
      pressure_history_->Reset();
    }
  }

  // Cross-check the candidate's register pressure against LLVM's
  // GCNUpwardRPTracker before committing to it. If LLVM's
  // ground-truth occupancy is below what OUR tracker computed,
  // our tracker over-estimated occupancy (under-counted
  // pressure); committing would silently drop occupancy, so we
  // treat the candidate as if it didn't beat best. This is a
  // tracker-honesty check, not a target/goal gate. Log the
  // divergence and keep searching. No fatal error.
  //
  // This only runs with verify_with_llvm_tracker, which is off by
  // default because LLVM's tracker can overcount (see
  // HierarchicalConfig).
  bool PassesLlvmTrackerCheck() {
    if (!HierarchicalConfig::Get().verify_with_llvm_tracker) {
      return true;
    }

    const ScheduleConstructor::LlvmTrackerVerification verification =
        working_schedule_constructor_.VerifyPressureWithLlvmTracker(*lis_);
    if (verification.tracker_confirmed) {
      return true;
    }

    ++llvm_tracker_rejections_count_;
    const GCNSubtarget &st =
        working_schedule_constructor_.GetGraph().GetSubtarget();
    const bool unified_vgpr = st.hasGFX90AInsts();
    llvm::outs()
        << "\t\t\t\tLLVM verifier rejected candidate (our tracker "
           "over-estimated occupancy): ours_occ="
        << verification.ours_occupancy
        << " llvm_occ=" << verification.llvm_occupancy
        << " ours_vgpr="
        << verification.ours_peak.getVGPRNum(unified_vgpr)
        << " llvm_vgpr="
        << verification.llvm_peak.getVGPRNum(unified_vgpr)
        << " ours_sgpr=" << verification.ours_peak.getSGPRNum()
        << " llvm_sgpr=" << verification.llvm_peak.getSGPRNum()
        << "\n";
    return false;
  }

  // Makes the order the search just finished its new best.
  void SaveWorkingAsBest() {
    ++best_updates_count_;
    best_schedule_constructor_ = working_schedule_constructor_;
    if (IsSearchProgressLogEnabled()) {
      progress_points_.push_back(MeasureSearchProgress(
          best_schedule_constructor_, timing_.LifetimeElapsedUs(),
          ScheduleCallCount().lifetime));
    }
    // best.length may have shrunk; re-derive working's
    // max-schedule-cycle table so the new (tighter) bound
    // takes effect on subsequent steps.
    RecomputeWorkingMaxScheduleCycles();
  }

  void Recurse() {
    if (EndSearchIfTimedOut()) {
      return;
    }

    if (working_schedule_constructor_.IsDone()) {
      ++complete_schedules_count_;
      if (working_schedule_constructor_.IsBetterThan(
              best_schedule_constructor_, Policy::kScoreRecipe)) {
        if (!PassesFinishedOrderCheck() || !PassesLlvmTrackerCheck()) {
          return;
        }
        SaveWorkingAsBest();
        if (stop_at_first_better_order_) {
          should_end_search_ = true;
        }
      }
      if (Policy::ShouldEndSearch(working_schedule_constructor_,
                                  best_schedule_constructor_)) {
        should_end_search_ = true;
      }
      return;
    }

    // ShouldBoundSearch covers all prune decisions for this policy,
    // including history-based domination when the policy's recipe
    // routes to one of the trackers. It MAY MUTATE *length_history_
    // and/or *pressure_history_ (record current state, push fast-
    // forward replay hints onto DfsSearch's replay queue) as part
    // of its check -- see the policy's ShouldBoundSearch contract
    // and the trackers' class comments. The trackers are passed by
    // reference to their std::optional<> wrapper: nullopt for any
    // tracker DfsSearch declined to construct for this policy's
    // recipe (see ctor); policies dereference via `->` after
    // confirming has_value() (or just unconditionally when the
    // policy's recipe guarantees presence).
    if (Policy::ShouldBoundSearch(working_schedule_constructor_,
                                  best_schedule_constructor_,
                                  length_history_,
                                  pressure_history_)) {
      return;
    }

    // Iterate the policy's per-Recurse snapshot in priority order.
    // The snapshot is computed once at this Recurse entry — inner
    // Recurses produce their own snapshots, so they can't perturb
    // ours. Schedule(node) does an O(log K) lookup into the
    // underlying topo-sorted ready list to find the snapshot's
    // chosen node.
    SmallVector<const ScheduleNode *, 16> ordered_ready;
    Policy::FilterAndSortReadyList(working_schedule_constructor_,
                                    ordered_ready);
    // Goes through the snapshot in order, unless the policy wants
    // the instructions that fit first.
    FitOrderedReadyList ready_list(working_schedule_constructor_,
                                   ordered_ready,
                                   finishable_set_cache_
                                       ? &*finishable_set_cache_
                                       : nullptr);
    while (const ScheduleNode *node = ready_list.Next()) {
      working_schedule_constructor_.Schedule(node);
      Recurse();
      working_schedule_constructor_.Unschedule();
      if (should_end_search_) {
        return;
      }
    }
  }

  // LLVM's pressure tracker needs the live intervals for the graph's
  // machine function when checking a candidate schedule.
  const LiveIntervals *lis_;

  // Per-region wall-clock budget; nullopt disables the timeout.
  // Read by EndSearchIfTimedOut on every Recurse() entry. Set at
  // construction and never mutated thereafter — declared const so
  // that's enforced by the compiler.
  const std::optional<int64_t> timeout_us_;

  // Mutable search state; Schedule/Unschedule walk every branch.
  ScheduleConstructor working_schedule_constructor_;

  // Best complete schedule seen. Seeded from the graph's input
  // schedule; replaced whenever working_schedule_constructor_ is
  // IsDone and beats it by Policy::kMetric.
  ScheduleConstructor best_schedule_constructor_;

  // Diagnostic counters — see accessors above.
  int complete_schedules_count_ = 0;
  int best_updates_count_ = 0;
  // One entry per best update, for search_progress.csv. Empty when that log
  // is off.
  std::vector<SearchProgressPoint> progress_points_;
  // Count of times a candidate would have updated best (passed
  // IsBetterThan) but was rejected because LLVM's register count
  // allowed fewer waves than ours. Reflects
  // disagreement between our tracker and LLVM's — see
  // LlvmTrackerRejectionsCount.
  int llvm_tracker_rejections_count_ = 0;

  // See SetFinishedOrderCheck. Can be empty.
  FinishedOrderCheck finished_order_check_;

  // Set true by Recurse when Policy::ShouldEndSearch fires, OR by
  // EndSearchIfTimedOut when the region deadline has been reached,
  // OR by PassesFinishedOrderCheck to start over (see start_over_).
  // Each recursive frame propagates the flag back up by checking
  // it after each child Recurse() returns.
  bool should_end_search_ = false;

  // Whether Run should start over once Recurse has returned. Set together with
  // should_end_search_ by PassesFinishedOrderCheck.
  bool start_over_ = false;

  // Region-scope. Sticky flag set when EndSearchIfTimedOut first
  // observes that the region deadline has passed. Read by
  // RegionTimedOut() for telemetry. Region-scope here means it
  // persists across all Run() calls during this DfsSearch's
  // lifetime, matching the deadline that controls it.
  bool region_timed_out_ = false;

  // Set by ResetForExactTarget for the next Run(), and cleared by
  // ResetForReuse. run_end_us_ is on the same clock as GetRegionElapsedUs().
  bool stop_at_first_better_order_ = false;
  std::optional<int64_t> run_end_us_;
  bool run_timed_out_ = false;

  // Stopwatch with both region-scope (lifetime_start, set in ctor
  // and untouched by ResetForReuse) and run-scope
  // (current_run_start, refreshed at the top of every Run())
  // origins. Read via GetCurrentRunElapsedMs and
  // GetRegionElapsedMs. EndSearchIfTimedOut also reads its
  // lifetime elapsed for the timeout check.
  DualRunAndLifetimeStopwatch timing_;

  // The longest schedule the search will accept on this Run().
  // Passed through to Policy::ShouldBoundSearch each visit; the
  // policy combines it with best.length-1 to get a single
  // max-acceptable bound. Default INT_MAX means "no extra
  // constraint," reducing the bound to the existing best-length
  // check. Outer loops that walk a target value rewrite this
  // before each Run().
  int requested_target_length_ = std::numeric_limits<int>::max();

  // History-based-domination table for Pareto pruning. Populated
  // only when Policy::kHistory is kParetoHistoryTracker. When
  // populated, bound to working_schedule_constructor_'s
  // ScheduledSetTracker and ScheduleLengthTracker (plus the ILP /
  // pipe-staleness trackers when the recipe's dims call for them).
  // Nullopt otherwise -- the policy never queries this member and
  // the tracker's storage isn't allocated.
  std::optional<ParetoHistoryTracker> length_history_;

  // History-based-domination table for pressure pruning. Populated
  // only when Policy::kHistory is kPressureHistoryTracker. When
  // populated, bound to working's ScheduledSetTracker for
  // partition keys and to working_schedule_constructor_ for Score
  // reads via ScheduleConstructor::GetScore. Nullopt otherwise.
  std::optional<PressureHistoryTracker> pressure_history_;

  // Which sets of issued instructions can be finished within the
  // register limits, for FitOrderedReadyList. Populated only when
  // Policy::TriesFittingFirst() is true. Kept across Run() calls and
  // when the search starts over, because it doesn't depend on the
  // target length and forgets everything if the limits change.
  std::optional<FinishableSetCache> finishable_set_cache_;
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_DFSSEARCH_H
