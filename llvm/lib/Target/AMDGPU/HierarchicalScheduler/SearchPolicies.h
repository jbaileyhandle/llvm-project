//===- SearchPolicies.h - Per-pass search policies ------------*- C++ -*-===//
//
// Policies parameterize a search (DfsSearch, future AcoSearch, etc.)
// for a specific pass objective. A policy is search-strategy-coupled
// by design — bounding and ordering heuristics that are sound for DFS
// may not be sound for ACO or other strategies. Policy class names
// therefore telegraph the coupling (e.g., DfsMaximizeContinuousOccupancyPolicy).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPOLICIES_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPOLICIES_H

#include "ParetoHistoryTracker.h"
#include "PressureHistoryTracker.h"
#include "ScheduleConstructor.h"
#include "SubgraphFormation.h"
#include "llvm/ADT/SmallVector.h"
#include <optional>

namespace llvm {
namespace hierarchical_scheduler {

class ScheduleNode;

// Common defaults for all search policies (e.g. FilterAndSortReadyList).
// Static methods are inherited (not virtual): a derived policy that
// doesn't override one gets the base's version.
class SearchPolicyBase {
 public:
  /// Trackers this policy's bounds or ready-list sort need beyond
  /// its score recipe's dims (see ExtraTrackerNeeds). DfsSearch
  /// passes this alongside kScoreRecipe when building its working
  /// constructor. Default: nothing — for a policy whose recipe
  /// covers everything it reads.
  static constexpr ExtraTrackerNeeds kExtraTrackers{};

  /// Which history-dominance memo DfsSearch should run for this
  /// policy (see HistoryKind). Default: none. Concrete policies
  /// override to opt in; DfsSearch selects and wires the matching
  /// tracker from this constant alone.
  static constexpr HistoryKind kHistory = HistoryKind::kNone;
 public:
  // Per-Recurse iteration shape and order. DfsSearch calls this
  // once at each Recurse() entry and iterates the resulting vector
  // via ScheduleConstructor::Schedule(node) — so a policy can:
  //   - filter the ready list down to a subset (omitted nodes are
  //     not scheduled in this Recurse iteration);
  //   - impose any priority order, including ones that depend on
  //     dynamic per-search state (min/max schedule cycles, register
  //     pressure, etc.).
  //
  // Default: copy the ready list as-is. The underlying list is
  // maintained in topo_index ascending order by ScheduleConstructor,
  // so a no-op default reproduces the previous static-order
  // behavior. Concrete policies override for filtering or dynamic
  // priority.
  static void FilterAndSortReadyList(
      const ScheduleConstructor &working,
      SmallVectorImpl<const ScheduleNode *> &out) {
    ArrayRef<const ScheduleNode *> ready = working.GetReadyList();
    out.assign(ready.begin(), ready.end());
  }

  // Whether DfsSearch should first try the instructions that leave a
  // known way to finish the region within the register limits (see
  // FitOrderedReadyList). If so, FilterAndSortReadyList must not
  // leave out any ready instruction.
  static bool TriesFittingFirst() { return false; }

  // No per-policy configuration constants. Each derived policy
  // declares its objective via a single `kScoreRecipe` constant; the
  // recipe's IsLengthPrimary / IsLengthMaxMode / RefinesAtSameLength
  // / HasDim queries drive all the per-dim plumbing (LHT/PHT
  // activation, length-axis direction, refinement bound relaxation,
  // LHT dim-inclusion flags) in DfsSearch and the history trackers.
  // Adding a new dimension or composite recipe doesn't add per-policy
  // boilerplate.
};

// Policy for DFS when the objective is to minimize schedule length for
// a single region, SUBJECT TO not dropping the region's register-only
// occupancy below the function-wide ceiling set by an earlier
// occupancy pass.
class DfsMinimizeLengthPolicy : public SearchPolicyBase {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMinimizeScheduleLength;

  /// The ready-list sort consults ILP close-cost (see BuildSortKey)
  /// even though kIlpScore is not a comparison slot, so the ILP
  /// tracker is declared as an explicit need. Inherited by the
  /// min-length variants, which share the sort. (The max-length
  /// policy's sort does not read ILP and declares nothing.)
  static constexpr ExtraTrackerNeeds kExtraTrackers =
      ExtraTrackerNeeds{}.WithIlp();

  /// Pareto history dominance over [length, frontier LBs, gated
  /// ILP/occupancy dims]. Inherited by the min-length variants.
  static constexpr HistoryKind kHistory = HistoryKind::kParetoHistoryTracker;

  // Override SearchPolicyBase: two-level filter+sort, modelled on
  // OptSched's cycle-by-cycle window-then-priority pattern.
  //
  //   Level 1 — no-bubble candidates: ready nodes whose effective
  //   min_schedule_cycle <= current_cycle. These can be scheduled
  //   at current_cycle with zero bubble. Sort ascending by
  //   effective max_schedule_cycle (most deadline-pressured first),
  //   tiebreak by topo_index.
  //
  //   Level 2 — bubble fallback: only if level 1 is empty (no ready
  //   node can issue at current_cycle without stalling). Take all
  //   ready nodes; sort ascending by effective min_schedule_cycle
  //   (smallest forced bubble first), then by effective
  //   max_schedule_cycle ascending (most deadline-pressured among
  //   same-min), then topo_index.
  //
  // Effective min/max for a scheduling-unit node is its own value
  // from the length tracker. For a subgraph proxy, it's the min
  // (smallest) of the corresponding values across the proxy's
  // subgraph members — so the proxy is treated as a composite of
  // its members.
  //
  // Falls back to topo-only when no max acceptable schedule length
  // is set (max_schedule_cycle would be undefined). DfsSearch
  // always sets one for this policy, so the fallback only matters
  // for the corner case of a search with no target seed.
  static void FilterAndSortReadyList(
      const ScheduleConstructor &working,
      SmallVectorImpl<const ScheduleNode *> &out);

  // True if length.prefer_known_finishable_tail is on.
  static bool TriesFittingFirst();

  // Bound the current subtree if any of:
  //   (a) the working schedule's length lower bound exceeds the
  //       max acceptable schedule length stored on working's length
  //       tracker (read via GetMaxAcceptableScheduleLength) — i.e.,
  //       no completion of working can yield a schedule we'd accept.
  //       The max acceptable length is maintained by DfsSearch as
  //       min(requested_target_length, best.length - 1): we accept
  //       a completion if it's both at or below the iteration's
  //       target AND strictly better than current best; or
  //   (b) the working schedule's register-only occupancy has dropped
  //       below the function occupancy target — no completion can
  //       recover, and we must not degrade occupancy; or
  //   (c) some prior visit to this same scheduled-set partition
  //       recorded a state that dominates the current prefix on
  //       every Pareto dimension — see
  //       AMDGPUHistoryDominationDesign.md §5.
  //
  // SOUNDNESS:
  //   (a) LB is monotonically non-decreasing as nodes are scheduled
  //       (current_cycle + num_unscheduled never decreases, and the
  //       running max of scheduled_cycle + cp + 1 only grows), so
  //       once LB exceeds max acceptable length, every completion's
  //       length will too.
  //   (b) Peak register pressure is monotonically non-decreasing, so
  //       register-only occupancy is monotonically non-increasing.
  //       Once working drops below the function ceiling, no
  //       completion restores it.
  //   (c) See ParetoHistoryTracker class comment.
  //
  // SIDE EFFECT: when (c) does NOT prune, the current prefix is
  // recorded in `*length_history` for future-sibling comparison.
  // (IsDominatedElseInsert combines the check and record so we
  // don't pay two bucket lookups per visit.) This policy's recipe
  // is length-primary, so DfsSearch guarantees length_history is
  // populated; pressure_history is nullopt and unused.
  //
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &pressure_history);

  // End the search globally once best matches the graph-level length
  // floor (max(NumSchedulingUnits, cp_length + 1)) — no schedule can
  // be shorter,
  // so further exploration is pointless. The bound check in
  // ShouldBoundSearch handles incremental pruning; this is the cheap
  // "we hit the optimum" exit.
  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Length-min variant that, after finding a length-optimal schedule,
// continues exploring same-length completions to refine continuous
// register-occupancy score. Inherits everything from
// DfsMinimizeLengthPolicy except:
//   - kMetric: kMinimizeScheduleLengthThenMaximizeContinuousOccupancyScore
//     — Score has length asc primary, continuous register occupancy
//     desc as the same-length tiebreak. (The base
//     kMinimizeScheduleLength is single-slot; this variant is what
//     makes the cont_occ tiebreak part of the comparison.)
//   - kRefineOccupancyAtSameLength flipped to true (DfsSearch uses
//     this to relax the max_acceptable bound from best.length - 1
//     to best.length, allowing same-length completions to be
//     produced).
//   - ShouldEndSearch overridden to also require occupancy strictly
//     above the function target — when occupancy already exceeds
//     target, further pressure refinement won't unlock anything,
//     so we end at length floor as in the no-refine path; when
//     occupancy equals target, we keep searching to maximize
//     continuous score within the bracket.
//
// Subclassing gives us a distinct type that DfsSearch can
// instantiate alongside DfsMinimizeLengthPolicy in the same
// binary — the orchestrator picks which to use.
class DfsMinimizeLengthRefineOccupancyPolicy
    : public DfsMinimizeLengthPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMinimizeScheduleLengthThenMaximizeContinuousOccupancyScore;

  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Length-min variant that, after finding a length-optimal schedule,
// continues exploring same-length completions to refine ILP score
// (defer first-uses to grow producer windows). Inherits everything
// from DfsMinimizeLengthPolicy except:
//   - kMetric: kMinimizeScheduleLengthThenMaximizeIlpScoreThenMaximizeContinuousOccupancyScore — IsBetterThan
//     tiebreaks length asc, then ILP desc, then occupancy desc.
//   - kRefineIlpAtSameLength = true — relaxes the bound to allow
//     same-length completions through, AND gates the
//     ParetoHistoryTracker's ILP dim (per-open-producer
//     inst_counts and locked-in ILP score participate in
//     dominance, so the search isn't pruned prematurely on
//     paths that could refine ILP).
//   - ShouldEndSearch never auto-stops at the length floor (no
//     natural "no further refinement possible" condition for
//     ILP — unlike occupancy refine, where exceeding the
//     function target stops the search). Relies on the per-
//     region timeout to bound total search.
class DfsMinimizeLengthRefineIlpPolicy
    : public DfsMinimizeLengthPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMinimizeScheduleLengthThenMaximizeIlpScoreThenMaximizeContinuousOccupancyScore;

  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Length-min variant that treats VGPR spill area as a hard upper
// bound (not a score dimension). The input schedule's spill area is
// captured at pass entry and stays fixed across the entire search:
// any working prefix whose spill area exceeds it is bounded. This
// matches how the integer occupancy floor is already enforced
// (target captured up front, working prefixes that drop below it
// are bounded) rather than the refine-X pattern where the secondary
// dim lives in the score and participates in dominance.
//
// The occupancy pass (with its own spill-area refinement variant)
// is responsible for finding the minimum-spill schedule at the
// chosen occupancy; the length pass takes that as input and
// shouldn't regress spill while chasing shorter lengths. Spill
// could in principle live in the score with engineering to keep
// length from regressing, but treating it as a fixed bound is
// simpler and matches the existing "occupancy floor" pattern.
//
// Inherits everything from DfsMinimizeLengthPolicy except for
// ShouldBoundSearch, which adds the spill-area regression gate.
class DfsMinimizeLengthBoundedSpillSignalsPolicy
    : public DfsMinimizeLengthPolicy {
 public:
  // Same recipe as the base -- spill is NOT a score slot.
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMinimizeScheduleLength;

  // Inherits the base bounds (length deadline, occupancy floor,
  // peak-spill-regime regression, length-history dominance) and
  // adds: if working's accumulated VGPR spill area exceeds the
  // input baseline's spill area, bound. The input baseline is read
  // from graph.GetInputScheduleConstructor() -- captured once when
  // the graph was built, so it's a fixed ceiling for this region.
  //
  // Soundness: per-step spill contribution is
  // max(0, vgpr_count - cap) >= 0, so the raw spill_area is
  // monotonically non-decreasing across schedule extensions. Under
  // the lower-is-better polarity we use for spill, "exceeded input"
  // can never be undone -- raw can only grow further or stay the
  // same. So bounding on `working_raw > input_raw` correctly
  // forecloses any completion that would still be in violation.
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &pressure_history);
};

// Policy for the pipe-mix pass: MAXIMIZE intermix credit
// (PipeStalenessTracker's measure) for a single region, SUBJECT TO
// the same feasibility gates the spill-bounded length policy runs —
// schedule length within the driver's slack target, register-only
// occupancy at or above the function target, and spill signals at
// or below the input schedule's (shared gate helpers in the .cpp
// and in RegisterSearchLimits.cpp)
// — plus the credit upper-bound prune.
//
// Recipe: kIntermixCredit (max) primary, kScheduleLength (min)
// tie-break. Length present-but-not-primary has one machinery
// consequence: DfsSearch holds the max-acceptable length at the
// driver's slack target instead of tightening it to best.length - 1
// (see RecomputeWorkingMaxScheduleCycles).
class DfsMaximizeIntermixPolicy : public SearchPolicyBase {
 public:
  static constexpr ScoreRecipe kScoreRecipe{{
      MetricSlot{ScoreDimension::kIntermixCredit, Polarity::kMaximize},
      MetricSlot{ScoreDimension::kScheduleLength, Polarity::kMinimize},
  }};

  /// Pareto history dominance. Dims follow this policy's recipe:
  /// score [credit max, length min], plus the gated frontier-LB
  /// and per-pipe staleness vectors.
  static constexpr HistoryKind kHistory = HistoryKind::kParetoHistoryTracker;

  // Urgency cutoff for the ready-list sort, in cycles of deadline
  // slack (max_schedule_cycle - current_cycle). Deliberately TIGHTER
  // than the length pass's kIlpRelaxedSlackThreshold (8): the
  // pipe-mix length bound already carries the driver's slack, so
  // deadlines are softer, and a wide urgency band would let deadline
  // ordering override overdueness — the objective this pass exists
  // for.
  static constexpr int kPipeMixUrgentSlackThreshold = 4;

  // Two-level filter+sort (same level structure as the length
  // policy; ranking keys from the pipe-staleness tracker):
  //
  //   Level 1 — no-stall candidates (effective min_schedule_cycle
  //   <= current_cycle). Urgent candidates (deadline slack below
  //   kPipeMixUrgentSlackThreshold) first, sorted by deadline
  //   ascending; then relaxed candidates sorted by RankKeyForNode
  //   (overdueness) DESCENDING, then node id ascending.
  //
  //   Level 2 — only when every candidate needs a stall: effective
  //   min_schedule_cycle ascending (shortest stall first — idle
  //   cycles only drain the length slack, they never earn credit),
  //   then the relaxed chain above.
  //
  // Why node id is the within-pipe selector: overdueness is a
  // per-PIPE key, so same-pipe candidates always tie on it — the
  // key after it chooses WHICH instruction of the due pipe issues.
  // Node id is the node's position in the schedule this pass took
  // as input (the length pass's output), so following it preserves
  // that pass's latency/ILP/pressure arrangement wherever mixing is
  // indifferent. For the same reason, no other heuristic key ranks
  // between overdueness and node id: ILP close-cost (tracker not
  // constructed under this recipe), deadline (the urgent tier owns
  // deadline pressure), and pressure proxies (hard-bounded by the
  // prunes) would each override the length pass's arrangement on a
  // weaker signal.
  static void FilterAndSortReadyList(
      const ScheduleConstructor &working,
      SmallVectorImpl<const ScheduleNode *> &out);

  // The inherited bounds (length-target infeasibility via the LB
  // and per-node deadlines, occupancy floor, spill-regime and
  // spill-area regression vs the input baseline) PLUS the credit
  // prune (bound when working's GetFinalCreditUpperBound() cannot
  // beat best's banked credit — sound because the upper bound
  // never underestimates any completion's final credit) PLUS
  // Pareto history dominance (kHistory above; runs last so only
  // prefixes that survive the cheaper gates are recorded).
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &pressure_history);

  // End the whole search once best — a COMPLETE schedule — has
  // banked the perfect score (kFixedPointScale per visible
  // instruction): no completion can beat it.
  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Policy for DFS when the objective is to MAXIMIZE schedule length
// for a single region, SUBJECT TO not dropping the region's
// register-only occupancy below the function-wide ceiling. Useful as
// a control / worst-legal-schedule baseline for comparing against
// the length-min objective.
//
// Inverts the length axis everywhere it appears (IsBetterThan via
// kMetric, ParetoHistoryTracker dominance via kLengthMaxMode), but
// leaves pressure semantics unchanged: occupancy floor is still
// enforced, pressure-history pruning would still use "lower peak
// dominates" if enabled.
//
// Differences from DfsMinimizeLengthPolicy:
//   - kMetric = kMaximizeScheduleLength (longer wins).
//   - kLengthMaxMode = true (ParetoHistoryTracker dominance flips
//     end_cycle and frontier-LB directions).
//   - ShouldBoundSearch drops every length-deadline bound check
//     (length-min prunes via max-acceptable / per-node max-cycle
//     deadlines; length-max has no comparable upper bound in use)
//     and keeps only the occupancy floor and history-dominance
//     pruning. An upper bound on remaining achievable length
//     exists in principle — e.g. sum of all unscheduled op
//     latencies — but any tight version is more work than it's
//     worth here, and a loose version contracts too little during
//     search to prune meaningfully, so we skip bound pruning
//     entirely and rely on dominance + timeout.
//   - ShouldEndSearch returns false unconditionally: we don't
//     maintain a length upper bound (see above), so there's no
//     cheap "we hit the optimum" early-exit. Termination is wall-
//     clock budget only.
//   - FilterAndSortReadyList overridden: primary key is the
//     largest effective_min_schedule_cycle (= earliest_issue_cycle)
//     among ready candidates. Picking that one advances
//     current_cycle to max(current_cycle, picked.min) + 1,
//     forcing the biggest clock jump available at this step.
//     Tiebreak on topo_index ascending for determinism.
class DfsMaximizeLengthPolicy : public SearchPolicyBase {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMaximizeScheduleLength;

  /// Pareto history dominance, with the length axis inverted (see
  /// class comment).
  static constexpr HistoryKind kHistory = HistoryKind::kParetoHistoryTracker;

  // See class comment for the ranking semantics.
  static void FilterAndSortReadyList(
      const ScheduleConstructor &working,
      SmallVectorImpl<const ScheduleNode *> &out);


  // Bound the current subtree if any of:
  //   (a) the working schedule's register-only occupancy has dropped
  //       below the function occupancy target — same monotonicity
  //       argument as length-min: pressure only grows, occupancy
  //       only drops, so no completion can recover.
  //   (b) length-history dominance — see ParetoHistoryTracker.
  //   (c) more registers are live than
  //       RegisterSearchLimits::from_allocation_check allows.
  //
  // This policy's recipe is length-primary, so DfsSearch guarantees
  // length_history is populated; pressure_history is nullopt and
  // unused.
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &pressure_history);

  // Always returns false — see class comment for the rationale.
  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Policy for DFS when the objective is to maximize register-only
// occupancy for a single region.
class DfsMaximizeContinuousOccupancyPolicy : public SearchPolicyBase {
 public:
  // Use the continuous score, not the integer one. The integer
  // recipe ties any two schedules in the same occupancy bracket;
  // continuous distinguishes within-bracket pressure too, which
  // gives ShouldBoundSearch real prune signal even when we're not
  // crossing a cliff.
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMaximizeContinuousRegisterOccupancyScore;

  /// Peak-pressure history dominance (scalar best-peak memo per
  /// partition — see PressureHistoryTracker). Inherited by the
  /// occupancy variants.
  static constexpr HistoryKind kHistory =
      HistoryKind::kPressureHistoryTracker;

  // Override SearchPolicyBase: pressure-aware filter + sort.
  //
  //   Filter: if any "pure reader" (def_count == 0) is in the ready
  //   list, keep ONLY pure readers — they consume registers
  //   without producing new live ranges, so picking them now
  //   strictly relieves pressure (or holds steady). Defer all
  //   def-producing instructions to a later step.
  //
  //   Sort:
  //     - Primary: net_def_minus_kill ascending (most pressure-
  //       relief first; pure readers naturally have net <= 0).
  //     - NID ascending (LLVM input order — implicitly pressure-
  //       aware via LLVM's pre-RA scheduler).
  //     - topo_index ascending (deterministic final tiebreak).
  //
  // Subgraph proxies (no register effect on their own) treat their
  // members as the composite — see Effective* helpers in the .cpp.
  static void FilterAndSortReadyList(
      const ScheduleConstructor &working,
      SmallVectorImpl<const ScheduleNode *> &out);

  // Return true if no completion of the current partial schedule
  // can improve on best_schedule_constructor. Bounds:
  //   (a) Score-bound: working's score on the bound-safe leading
  //       slots of the recipe is non-increasing as nodes are
  //       scheduled (peak pressure grows monotonically). If working
  //       can't beat best on those slots, no completion can.
  //   (b) Pressure-history dominance: the pressure-history tracker
  //       reports the current state can be pruned. See
  //       PressureHistoryTracker for what the tracker checks and
  //       why pruning is safe.
  //
  // SIDE EFFECT: IsDominatedElseRecord can mutate the tracker
  // (recording state for future comparison). See
  // PressureHistoryTracker.
  //
  // This policy's recipe is peak-style pressure primary, so
  // DfsSearch guarantees pressure_history is populated;
  // length_history is nullopt and unused.
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &pressure_history);

  // Called on completed schedules after the IsBetterThan/update step.
  // Return true to end the entire search and have DfsSearch::Run
  // return whatever best is currently held. For maximize: end as
  // soon as best is at or above the function-wide occupancy ceiling
  // (no register-side improvement can raise effective occupancy
  // further).
  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Like DfsMaximizeContinuousOccupancyPolicy, but doesn't stop when it finds an
// order that meets the function's occupancy target. Decompose uses it to
// search each subgraph.
//
// A subgraph's graph doesn't count registers that are live across the subgraph
// if no instruction in it uses them. So a subgraph can meet the target by
// itself, but not once it's back in its region. For example, take a target
// that allows 32 VGPRs, and a region with 20 VGPRs that are live throughout. A
// subgraph with an order that needs 30 VGPRs by itself meets the target, but
// needs 50 in the region. So it's worth looking for an order that needs fewer.
class DfsMaximizeContinuousOccupancyPastTargetPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static bool ShouldEndSearch(
      const ScheduleConstructor & /*schedule_constructor*/,
      const ScheduleConstructor & /*best_schedule_constructor*/) {
    return false;
  }
};

// Integer-metric variant of DfsMaximizeContinuousOccupancyPolicy.
// Used wherever the DFS metric needs to match an integer occupancy
// objective (the decompose outer's DFS fallback when the outer is
// BFS-DP integer; the flat DFS path when occupancy.metric=integer).
// Everything else (FilterAndSortReadyList, ShouldBoundSearch,
// ShouldEndSearch, MakeFormationPolicy, pressure-history pruning)
// inherits unchanged — only the metric flips. PressureHistoryTracker
// is constructed with this metric, so its pruning reads
// integer-occupancy scores; monotonicity (peak pressure grows,
// occupancy drops) holds for either score, so the prune is sound
// under either.
class DfsMaximizeIntegerOccupancyPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMaximizeRegisterOccupancy;
};

// Like DfsMaximizeContinuousOccupancyPolicy, but among schedules with equal peak
// occupancy score it prefers the one with the higher occupancy area
// under the curve (kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea) — pressure
// kept low throughout, not just at the peak. Inner-search use only
// (decompose), enabled by occupancy.decompose_inner_area_tiebreak.
//
// Inherits the occupancy policy's ready-list filter/sort, and keeps
// pressure-history pruning on — that tracker is (peak, area)
// lexicographic, so it already accounts for the area tiebreak. The two
// overrides below are the rest of what the tiebreak requires.
class DfsMaximizeContinuousOccupancyThenAreaPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe =
      score_recipes::kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea;

  // Strict < on the fixed best-bound (base uses <=): working's
  // current peak score is an upper bound on any completion's peak, so
  // a completion can still tie best's peak and then win on area.
  // Pruning the equal-peak case would discard those, so only prune
  // when strictly below best. The (area-aware) history check still
  // handles same-partition domination.
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> & /*length_history*/,
      std::optional<PressureHistoryTracker> &pressure_history) {
    if (schedule_constructor.CompletionCannotImproveUpon(
            best_schedule_constructor, kScoreRecipe)) {
      return true;
    }
    return pressure_history->IsDominatedElseRecord();
  }

  // Never end early: the base stops once best hits the occupancy
  // ceiling, but we keep exploring same-peak schedules for a better
  // area. The strict-< bound and history check confine that to the
  // max-peak frontier; the inner DFS timeout caps the cost.
  static bool ShouldEndSearch(
      const ScheduleConstructor & /*schedule_constructor*/,
      const ScheduleConstructor & /*best_schedule_constructor*/) {
    return false;
  }
};

// Integer-occupancy maximizer with VGPR spill area as the same-
// occupancy tiebreak. The primary objective is the same coarse
// integer occupancy bracket DfsMaximizeIntegerOccupancyPolicy
// targets; among schedules sharing the same bracket, this variant
// prefers the one with less accumulated spill area. Intended as the
// occupancy-pass workhorse when spill matters: it finds the
// minimum-spill schedule at the chosen integer occupancy, which
// then becomes the input to the length pass's
// DfsMinimizeLengthBoundedSpillSignalsPolicy.
//
// Inherits everything from DfsMaximizeContinuousOccupancyPolicy except:
//   - kScoreRecipe: integer-occupancy primary plus spill tiebreak.
//     Both slots are bound-safe (NI canonical -- peak occ only
//     drops over completion, spill area only grows), so the score-
//     bound prune via CompletionCannotImproveUpon fires on the full
//     two-slot lex compare.
//   - ShouldEndSearch overridden: the base ends as soon as best is
//     at the function-occ ceiling, but we want to keep searching
//     ceiling-occ completions to refine spill. Only end when best
//     is at the ceiling AND best.spill_area == 0 (provably
//     optimal). spill==0 is the common case -- most kernels reduce
//     occupancy rather than spill when register pressure is high
//     -- so this early-exit fires often. When spill > 0, search
//     runs to the per-region timeout.
class DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe{{
      MetricSlot{ScoreDimension::kRegisterOcc, Polarity::kMaximize},
      MetricSlot{ScoreDimension::kVgprSpillArea, Polarity::kMinimize},
  }};

  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

// Continuous-occupancy maximizer with VGPR spill area as the same-
// score tiebreak. Pairs with the length pass's
// DfsMinimizeLengthBoundedSpillSignalsPolicy: that policy bounds the
// length-pass output against the input schedule's peak VGPR/SGPR
// (when in spill regime) and VGPR spill area. The tighter those
// signals are on the input the occupancy pass hands over, the less
// room the length pass has to regress. This policy aims for the
// smallest VGPR spill area at the chosen continuous occupancy, so the
// schedule it produces is a tighter baseline than the integer variant
// would emit.
//
// Parallels DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy but uses
// the smooth continuous-occupancy primary instead of the coarse
// integer bracket. The finer primary means schedules that the integer
// variant treats as tied are discriminated here directly by the
// primary, so the spill-area tiebreak runs only on the smaller set of
// schedules with truly identical continuous scores.
//
// Inherits everything from DfsMaximizeContinuousOccupancyPolicy except:
//   - kScoreRecipe: continuous-occ primary plus spill tiebreak. Both
//     slots are bound-safe (NI canonical -- continuous score only
//     drops over completion, spill area only grows), so the score-
//     bound prune via CompletionCannotImproveUpon fires on the full
//     two-slot lex compare.
//   - ShouldEndSearch overridden: the base ends as soon as best is at
//     the function-occ ceiling, but we want to keep searching ceiling
//     completions to drive spill_area toward zero. Only end when best
//     is at the ceiling AND best.spill_area == 0.
class DfsMaximizeContinuousOccupancyRefineSpillAreaPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static constexpr ScoreRecipe kScoreRecipe{{
      MetricSlot{ScoreDimension::kContinuousOccScore, Polarity::kMaximize},
      MetricSlot{ScoreDimension::kVgprSpillArea, Polarity::kMinimize},
  }};

  static bool ShouldEndSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor);
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_SEARCHPOLICIES_H
