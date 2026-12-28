//===- SearchPolicies.cpp - Per-pass search policies ---------------------===//

#include "SearchPolicies.h"
#include "HierarchicalConfig.h"
#include "IlpTracker.h"
#include "ScheduleGraph.h"
#include "SearchProgressLog.h"
#include "SubgraphInfo.h"
#include <algorithm>
#include <climits>

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

namespace {

// Effective min_schedule_cycle for ranking. Scheduling-unit node:
// its own min from the length tracker. Subgraph proxy: min over
// the proxy's subgraph members' effective mins — treats the proxy
// as a composite. Recursive on members so a member that is itself
// a proxy (nested subgraphs, currently unsupported but future-
// proofed) is handled the same way. Returns 0 if the proxy has no
// members (degenerate; defensive). Note: not called for end
// proxies (those short-circuit in FilterAndSortReadyList).
int EffectiveMinScheduleCycle(
    const ScheduleNode *node,
    const ScheduleLengthTracker &length_tracker) {
  if (node->IsSchedulingUnit()) {
    return length_tracker.GetMinScheduleCycleByTopoIndex(
        node->GetTopoIndex());
  }
  SubgraphInfo *info = node->GetSubgraphInfo();
  int result = INT_MAX;
  for (ScheduleNode *member : info->members) {
    result = std::min(result,
                      EffectiveMinScheduleCycle(member, length_tracker));
  }
  return (result == INT_MAX) ? 0 : result;
}

// Effective max_schedule_cycle for ranking. Scheduling-unit node:
// its own max. Subgraph proxy: min (most deadline-pressured) over
// members' effective maxes. Returns max_acceptable - 1 if the
// proxy has no members.
int EffectiveMaxScheduleCycle(
    const ScheduleNode *node,
    const ScheduleLengthTracker &length_tracker) {
  if (node->IsSchedulingUnit()) {
    return length_tracker.GetMaxScheduleCycleByTopoIndex(
        node->GetTopoIndex());
  }
  SubgraphInfo *info = node->GetSubgraphInfo();
  int result = INT_MAX;
  for (ScheduleNode *member : info->members) {
    result = std::min(result,
                      EffectiveMaxScheduleCycle(member, length_tracker));
  }
  if (result == INT_MAX) {
    return length_tracker.GetMaxAcceptableScheduleLength() - 1;
  }
  return result;
}

// Effective node-input-order for ranking — corresponds to LLVM's
// SUnit::NodeNum, which is the order LLVM's pre-RA scheduler emits
// instructions in. That order is register-pressure-aware (LLVM's
// pre-RA scheduler considers RP), so using it as a tiebreaker
// after deadline pressure inherits LLVM's RP-awareness implicitly
// — same trick OptSched uses with its NID heuristic.
//
// Scheduling-unit node: its own SUnit::NodeNum. Subgraph proxy:
// min over members' effective node-nums (matches the other
// Effective* helpers — proxy is treated as the most "input-order
// urgent" of its members). Returns 0 for proxies with no members.
int EffectiveNodeNum(const ScheduleNode *node) {
  if (node->IsSchedulingUnit()) {
    const SUnit *su = node->GetSUnit();
    return su != nullptr ? static_cast<int>(su->NodeNum) : 0;
  }
  SubgraphInfo *info = node->GetSubgraphInfo();
  int result = INT_MAX;
  for (ScheduleNode *member : info->members) {
    result = std::min(result, EffectiveNodeNum(member));
  }
  return (result == INT_MAX) ? 0 : result;
}

// Effective net (defs - kills) for ranking. Scheduling-unit node:
// pressure_tracker's GetNetDefMinusLastUse. Subgraph proxy:
// neutral (0) for now — proper subgraph aggregate (defs going out
// minus uses freed) is non-trivial and deferred. On regions
// without subgraphs (formation finds 0), this doesn't matter.
int EffectiveNetDefMinusLastUse(
    const ScheduleNode *node,
    const GCNRegisterTracker &pressure_tracker) {
  if (node->IsSchedulingUnit()) {
    return pressure_tracker.GetNetDefMinusLastUse(node);
  }
  return 0;
}

// Slack threshold (in cycles) that splits ready candidates into
// "urgent" (must be picked soon to meet the deadline) and "relaxed"
// (plenty of room — let ILP guide the choice). Picked to be a few
// times the typical short-op latency on AMDGPU; fine-tuning is
// benchmark-driven. Must be > 0 so urgency is defined.
//
// Distinct from IlpTracker::desirable_spacing — slack is in CYCLES
// (deadline-derived); desirable_spacing is in INSTRUCTIONS (issue-
// count-derived). Different units, different roles.
//
// TODO: this should be DYNAMIC, not static. A candidate with
// slack=10 is effectively urgent when the ready list also has
// 15 other slack<=10 candidates competing for the same window —
// the deadline pressure is shared across all of them, and at
// IssueWidth=1 only one fires per cycle. The right cutoff
// depends on the slack distribution and the remaining issue
// capacity in the deadline window, not a single global number.
// See Appendix R.4 in AMDGPUMachineSchedulerGuide.md.
constexpr int kIlpRelaxedSlackThreshold = 8;

// All the per-node fields used to rank ready-list candidates in
// DfsMinimizeLengthPolicy::FilterAndSortReadyList. Built once per
// candidate via BuildSortKey; the four comparators below
// (UrgentLess, RelaxedLess, NoBubbleLess, ForcedBubbleLess) are
// pure permutations of these fields via std::tie — no further work.
//
// Field summary:
//   min_cycle, max_cycle  : earliest / latest cycle the node can
//     legally be scheduled at, given the current partial schedule.
//   ilp_cost              : ILP credit this node would forfeit by
//     scheduling now — sum over its uses of max(0,
//     desirable_spacing_R - spacing_R) for each open producer R
//     it would close as first consumer. Higher = closer to a
//     just-opened / heavy producer being cut short. See
//     IlpTracker::CloseCostForNode.
//   net_def_kill          : defs - first-use-kills, pressure proxy.
//   nid                   : LLVM input order (SUnit::NodeNum).
//   topo                  : final deterministic tiebreak.
//   is_urgent             : derived; true iff slack
//     max_cycle - current_cycle < kIlpRelaxedSlackThreshold.
struct SortKey {
  int min_cycle;
  int max_cycle;
  int ilp_cost;
  int net_def_kill;
  int nid;
  int topo;
  bool is_urgent;
};

SortKey BuildSortKey(const ScheduleNode *node, int current_cycle,
                     const ScheduleLengthTracker &length_tracker,
                     const GCNRegisterTracker &pressure_tracker,
                     const IlpTracker &ilp_tracker) {
  SortKey key;
  key.min_cycle = EffectiveMinScheduleCycle(node, length_tracker);
  key.max_cycle = EffectiveMaxScheduleCycle(node, length_tracker);
  key.ilp_cost = ilp_tracker.CloseCostForNode(node);
  key.net_def_kill = EffectiveNetDefMinusLastUse(node, pressure_tracker);
  key.nid = EffectiveNodeNum(node);
  key.topo = node->GetTopoIndex();
  key.is_urgent = key.max_cycle - current_cycle < kIlpRelaxedSlackThreshold;
  return key;
}

bool UrgentLess(const SortKey &a, const SortKey &b) {
  return std::tie(a.max_cycle, a.ilp_cost, a.net_def_kill, a.nid, a.topo) <
         std::tie(b.max_cycle, b.ilp_cost, b.net_def_kill, b.nid, b.topo);
}

bool RelaxedLess(const SortKey &a, const SortKey &b) {
  return std::tie(a.ilp_cost, a.max_cycle, a.net_def_kill, a.nid, a.topo) <
         std::tie(b.ilp_cost, b.max_cycle, b.net_def_kill, b.nid, b.topo);
}

// NoBubble: candidates that can fire at current_cycle (their
// min_cycle <= current_cycle). Urgent first, then relaxed; within
// tier, tier-specific less. Used when there's at least one
// candidate that won't force a stall.
bool NoBubbleLess(const SortKey &a, const SortKey &b) {
  if (a.is_urgent != b.is_urgent) {
    return a.is_urgent;
  }
  return a.is_urgent ? UrgentLess(a, b) : RelaxedLess(a, b);
}

// ForcedBubble: every candidate's min_cycle > current_cycle, so
// some stall is unavoidable. Min ascending outermost (smallest
// forced bubble), then within same-min the NoBubble ordering
// applies. Used as the fallback when no no-bubble candidate exists.
bool ForcedBubbleLess(const SortKey &a, const SortKey &b) {
  if (a.min_cycle != b.min_cycle) {
    return a.min_cycle < b.min_cycle;
  }
  return NoBubbleLess(a, b);
}

} // namespace

void DfsMinimizeLengthPolicy::FilterAndSortReadyList(
    const ScheduleConstructor &working,
    SmallVectorImpl<const ScheduleNode *> &out) {
  out.clear();
  const ScheduleLengthTracker &length_tracker =
      working.GetLengthTracker();
  ArrayRef<const ScheduleNode *> ready = working.GetReadyList();

  // Precondition: the search must have configured the bound by the
  // time we're ranking — both the urgency tier and the per-node
  // SortKey rely on MaxScheduleCycle being readable. DfsSearch
  // wires this in its constructor (RecomputeWorkingMaxScheduleCycles)
  // before any Recurse fires, so this guard catches caller-order
  // bugs rather than expected states.
  if (!length_tracker.HasMaxAcceptableScheduleLength()) {
    report_fatal_error(
        "DfsMinimizeLengthPolicy::FilterAndSortReadyList called "
        "before SetMaxAcceptableScheduleLength — bound not "
        "configured; sort would have no urgency basis");
  }

  // End-proxy short-circuit. An end proxy enters the ready list
  // only when all members of its subgraph are scheduled — at that
  // moment it is the sole entry in the subgraph scope's ready
  // list. Skip the per-node aggregation work entirely, return only
  // the end proxy. Asserts the alone-ness invariant: a violation
  // would mean an end proxy became ready while a sibling was still
  // waiting, which would indicate a scope/release-tracking bug
  // upstream.
  for (const ScheduleNode *node : ready) {
    if (node->IsSubgraphEndProxy()) {
      if (ready.size() != 1) {
        report_fatal_error(
            "DfsMinimizeLengthPolicy::FilterAndSortReadyList: end "
            "proxy node " +
            Twine(node->GetId()) + " is in a ready list of size " +
            Twine(static_cast<int>(ready.size())) +
            "; expected to be the sole entry");
      }
      out.push_back(node);
      return;
    }
  }

  int current_cycle = length_tracker.GetCurrentCycle();
  const GCNRegisterTracker &pressure_tracker =
      working.GetPressureTracker();
  const IlpTracker &ilp_tracker = working.GetIlpTracker();

  // Build a sort key for every ready candidate once. The
  // SortKey-aware comparators below (NoBubbleLess /
  // ForcedBubbleLess) are pure permutations of these fields —
  // no per-comparison Effective*-helper calls.
  SmallVector<std::pair<const ScheduleNode *, SortKey>, 64> keyed;
  keyed.reserve(ready.size());
  for (const ScheduleNode *node : ready) {
    keyed.push_back({node, BuildSortKey(node, current_cycle, length_tracker,
                                        pressure_tracker, ilp_tracker)});
  }

  // Partition: no-bubble candidates (min_cycle <= current_cycle)
  // first, forced-bubble candidates after. If any no-bubble
  // candidate exists, only that group goes into `out` (sorted by
  // NoBubbleLess) — we never offer a forced-bubble candidate when
  // a no-bubble one is available. Otherwise the full list goes
  // in, sorted by ForcedBubbleLess (which puts min-asc outermost).
  auto first_forced = std::partition(
      keyed.begin(), keyed.end(),
      [current_cycle](const auto &entry) {
        return entry.second.min_cycle <= current_cycle;
      });

  if (first_forced != keyed.begin()) {
    std::sort(keyed.begin(), first_forced,
              [](const auto &a, const auto &b) {
                return NoBubbleLess(a.second, b.second);
              });
    for (auto it = keyed.begin(); it != first_forced; ++it) {
      out.push_back(it->first);
    }
    return;
  }

  std::sort(keyed.begin(), keyed.end(),
            [](const auto &a, const auto &b) {
              return ForcedBubbleLess(a.second, b.second);
            });
  for (const auto &entry : keyed) {
    out.push_back(entry.first);
  }
}

namespace {

// Shared feasibility gates. Each policy's ShouldBoundSearch composes
// these explicitly, so every check a policy runs is visible at its
// call site (the pipe-mix policy runs the same gates as the
// spill-bounded length policy WITHOUT the length-history prune,
// which stays exclusive to length-primary policies).

// No completion of the working schedule can honor the configured
// max acceptable schedule length.
bool BoundsOnLengthTarget(const ScheduleConstructor &schedule_constructor) {
  // Max acceptable schedule length is read straight from working's
  // length tracker, which DfsSearch keeps in sync at every event
  // that changes its inputs (see RecomputeWorkingMaxScheduleCycles
  // for the per-policy rule). The aggregate-LB check below is the
  // coarse-grained complement to the per-node deadline check
  // implied by the tracker's GetMaxScheduleCycle table.
  const auto &length_tracker = schedule_constructor.GetLengthTracker();

  int max_acceptable = length_tracker.GetMaxAcceptableScheduleLength();
  int working_lb = length_tracker.GetLengthLowerBound();
  if (working_lb > max_acceptable) {
    return true;
  }

  // Per-instruction max-schedule-cycle prune: tighter than the
  // aggregate LB above when the smallest unscheduled
  // max_schedule_cycle has been overrun, even though the LB
  // itself hasn't yet exceeded max_acceptable.
  if (length_tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle()) {
    return true;
  }

  // Min-vs-max prune: complementary to the check above. Each
  // catches cases the other can miss.
  //   Heap check (above) fires when current_cycle has crept
  //     past some unscheduled node's max — the node has been
  //     stranded by general advancement, not by a specific
  //     predecessor's contribution.
  //   This check fires when the most recent Schedule's forward
  //     propagation just pushed some node's min over its max
  //     via a long-latency path, even though current_cycle
  //     hasn't yet caught up.
  // Either way, the named node can no longer be placed in time,
  // so no completion of the working schedule can honor the
  // configured max acceptable schedule length.
  return length_tracker.IsAnyMinScheduleCycleBeyondMaxScheduleCycle();
}

// Effective occupancy (max of register-only and structural floor)
// must meet target. Effective rather than raw register-only so the
// spill regime (where reg-only is inherently below the structural
// floor) doesn't over-prune -- there, this gate stays silent and the
// spill gates / score-based dominance discriminate among spilling
// candidates. Skipped entirely under length_ignore_occupancy: the
// pass then optimizes without any occupancy prune. Sound: peak
// register pressure is monotonically non-decreasing, so register-
// only occupancy is monotonically non-increasing — once below the
// target, no completion restores it.
bool BoundsOnOccupancyFloor(const ScheduleConstructor &schedule_constructor) {
  return !HierarchicalConfig::Get().length_ignore_occupancy &&
         !schedule_constructor
              .LaunchFloorClampedRegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
}

// No-spill regression vs the best schedule found so far. If best is
// not spilling but this candidate has dropped into the spill regime,
// prune. Spill regime is monotone (pressure only grows, reg-only
// only drops), so this path can only get worse. Catches the boundary
// case where target == floor: the occupancy-floor gate stays silent
// (effective = floor = target), but we still want to keep the
// no-spill schedule we already have.
bool BoundsOnSpillRegimeRegression(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor) {
  return !best_schedule_constructor.GetPressureTracker()
              .IsPeakInSpillRegime() &&
         schedule_constructor.GetPressureTracker().IsPeakInSpillRegime();
}

// Spill-signal hard ceilings against the INPUT schedule's baseline.
// The input SC was built once when the graph was constructed
// (ScheduleGraph::PopulateInputScheduleConstructor) and lives on
// the graph. Each call walks SC -> graph -> input SC -> pressure
// tracker. If profiling shows this as a hot spot, lift the baseline
// to DfsSearch state at construction and plumb it through
// ShouldBoundSearch.
bool BoundsOnSpillSignalsVsInput(
    const ScheduleConstructor &schedule_constructor) {
  const auto &working_pressure = schedule_constructor.GetPressureTracker();
  const auto &input_pressure = schedule_constructor.GetGraph()
                                   .GetInputScheduleConstructor()
                                   .GetPressureTracker();
  // Peak VGPR regression in spill regime. When either schedule has VGPR
  // peak in the spill regime, require working's VGPR peak to be at or
  // below input's. Peak VGPR is a direct lower bound on RA's distinct
  // VGPR spills (max(0, peak - budget)), so this catches the failure
  // mode where the spill-area integral stays flat but peak grows.
  // Sound: peak pressure is monotonically non-decreasing as scheduling
  // progresses.
  if ((working_pressure.IsPeakVGPRInSpillRegime() ||
       input_pressure.IsPeakVGPRInSpillRegime()) &&
      working_pressure.GetPeakVGPRNum() > input_pressure.GetPeakVGPRNum()) {
    return true;
  }
  // SGPR-side parallel of the above.
  if ((working_pressure.IsPeakSGPRInSpillRegime() ||
       input_pressure.IsPeakSGPRInSpillRegime()) &&
      working_pressure.GetPeakSGPRNum() > input_pressure.GetPeakSGPRNum()) {
    return true;
  }
  // Spill-area integral gate against the input baseline. Complements
  // the peak gates above by catching schedules that stay at the same
  // peak but spend more cycles in spill regime (peak * time area).
  return working_pressure.GetVGPRSpillArea() >
         input_pressure.GetVGPRSpillArea();
}

}  // namespace

bool DfsMinimizeLengthPolicy::ShouldBoundSearch(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor,
    std::optional<ParetoHistoryTracker> &length_history,
    std::optional<PressureHistoryTracker> & /*pressure_history*/) {
  const int scheduled =
      static_cast<int>(schedule_constructor.GetScheduleOrder().size());
  if (BoundsOnLengthTarget(schedule_constructor)) {
    CountSearchRejection(SearchRejection::kTooLong, scheduled);
    return true;
  }
  if (BoundsOnOccupancyFloor(schedule_constructor)) {
    CountSearchRejection(SearchRejection::kTooManyRegisters, scheduled);
    return true;
  }
  if (BoundsOnSpillRegimeRegression(schedule_constructor,
                                    best_schedule_constructor)) {
    CountSearchRejection(SearchRejection::kTooManyRegisters, scheduled);
    return true;
  }
  // Mutating: records the current prefix in length_history when
  // it is NOT dominated. See ParetoHistoryTracker class comment.
  // This policy declares kHistory = kParetoHistoryTracker, so
  // DfsSearch guarantees length_history is populated.
  if (length_history->IsDominatedElseInsert()) {
    CountSearchRejection(SearchRejection::kSeenBefore, scheduled);
    return true;
  }
  return false;
}

bool DfsMinimizeLengthBoundedSpillSignalsPolicy::ShouldBoundSearch(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor,
    std::optional<ParetoHistoryTracker> &length_history,
    std::optional<PressureHistoryTracker> &pressure_history) {
  // Base bounds first -- length deadline, occupancy floor,
  // peak-spill-regime regression, length-history dominance. These
  // catch most prunable prefixes; the spill-signal gates below are
  // the last line of defense for "spill exceeded input baseline."
  if (DfsMinimizeLengthPolicy::ShouldBoundSearch(
          schedule_constructor, best_schedule_constructor, length_history,
          pressure_history)) {
    return true;
  }
  if (BoundsOnSpillSignalsVsInput(schedule_constructor)) {
    CountSearchRejection(
        SearchRejection::kTooManyRegisters,
        static_cast<int>(schedule_constructor.GetScheduleOrder().size()));
    return true;
  }
  return false;
}

namespace {

// Sort key for the pipe-mix ready-list ranking. See the policy's
// header comment for the key rationale (overdueness picks the pipe,
// node id — the input schedule's order — picks the instruction
// within the pipe).
struct PipeMixSortKey {
  int min_cycle;
  int max_cycle;
  int64_t overdueness;
  int nid;
  int topo;
  bool is_urgent;
};

PipeMixSortKey BuildPipeMixSortKey(
    const ScheduleNode *node, int current_cycle,
    const ScheduleLengthTracker &length_tracker,
    const PipeStalenessTracker &pipe_staleness_tracker) {
  PipeMixSortKey key;
  key.min_cycle = EffectiveMinScheduleCycle(node, length_tracker);
  key.max_cycle = EffectiveMaxScheduleCycle(node, length_tracker);
  key.overdueness = pipe_staleness_tracker.RankKeyForNode(node);
  key.nid = EffectiveNodeNum(node);
  key.topo = node->GetTopoIndex();
  key.is_urgent =
      key.max_cycle - current_cycle <
      DfsMaximizeIntermixPolicy::kPipeMixUrgentSlackThreshold;
  return key;
}

// Relaxed ordering: most-overdue pipe first; within a pipe (equal
// overdueness), the input schedule's order. Topo is the final
// deterministic tiebreak (EffectiveNodeNum returns 0 for null-SUnit
// sentinels and empty proxies, so nid uniqueness is practical, not
// structural — and std::sort is unstable).
bool PipeMixRelaxedLess(const PipeMixSortKey &a, const PipeMixSortKey &b) {
  if (a.overdueness != b.overdueness) {
    return a.overdueness > b.overdueness;
  }
  return std::tie(a.nid, a.topo) < std::tie(b.nid, b.topo);
}

// No-stall tier ordering: urgent candidates (deadline slack below
// the pipe-mix threshold) first, earliest deadline leading within
// the urgent tier; relaxed candidates ranked by the relaxed chain.
bool PipeMixNoStallLess(const PipeMixSortKey &a, const PipeMixSortKey &b) {
  if (a.is_urgent != b.is_urgent) {
    return a.is_urgent;
  }
  if (a.is_urgent && a.max_cycle != b.max_cycle) {
    return a.max_cycle < b.max_cycle;
  }
  return PipeMixRelaxedLess(a, b);
}

// Forced-stall ordering: shortest stall first (idle cycles only
// drain the length slack, they never earn credit), then the relaxed
// chain.
bool PipeMixForcedStallLess(const PipeMixSortKey &a,
                            const PipeMixSortKey &b) {
  if (a.min_cycle != b.min_cycle) {
    return a.min_cycle < b.min_cycle;
  }
  return PipeMixRelaxedLess(a, b);
}

}  // namespace

void DfsMaximizeIntermixPolicy::FilterAndSortReadyList(
    const ScheduleConstructor &working,
    SmallVectorImpl<const ScheduleNode *> &out) {
  out.clear();
  const ScheduleLengthTracker &length_tracker = working.GetLengthTracker();
  ArrayRef<const ScheduleNode *> ready = working.GetReadyList();

  // Precondition: the driver must have configured the slack target
  // before ranking — the urgency tier and per-node deadlines read
  // MaxScheduleCycle. DfsSearch wires this in its constructor
  // before any Recurse fires, so this guard catches caller-order
  // bugs rather than expected states.
  if (!length_tracker.HasMaxAcceptableScheduleLength()) {
    report_fatal_error(
        "DfsMaximizeIntermixPolicy::FilterAndSortReadyList called "
        "before SetMaxAcceptableScheduleLength — bound not "
        "configured; sort would have no urgency basis");
  }

  // End-proxy short-circuit — same sole-entry invariant as the
  // length policy.
  for (const ScheduleNode *node : ready) {
    if (node->IsSubgraphEndProxy()) {
      if (ready.size() != 1) {
        report_fatal_error(
            "DfsMaximizeIntermixPolicy::FilterAndSortReadyList: end "
            "proxy node " +
            Twine(node->GetId()) + " is in a ready list of size " +
            Twine(static_cast<int>(ready.size())) +
            "; expected to be the sole entry");
      }
      out.push_back(node);
      return;
    }
  }

  int current_cycle = length_tracker.GetCurrentCycle();
  const PipeStalenessTracker &pipe_staleness_tracker =
      working.GetPipeStalenessTracker();

  // Build a sort key for every ready candidate once; the
  // comparators are pure permutations of these fields.
  SmallVector<std::pair<const ScheduleNode *, PipeMixSortKey>, 64> keyed;
  keyed.reserve(ready.size());
  for (const ScheduleNode *node : ready) {
    keyed.push_back({node, BuildPipeMixSortKey(node, current_cycle,
                                               length_tracker,
                                               pipe_staleness_tracker)});
  }

  // Partition: no-stall candidates first; if any exist, only that
  // group goes into `out` — we never offer a forced-stall candidate
  // when a no-stall one is available (a stall earns no credit and
  // only drains the length slack). Otherwise the full list goes in,
  // shortest stall outermost.
  auto first_forced = std::partition(
      keyed.begin(), keyed.end(), [current_cycle](const auto &entry) {
        return entry.second.min_cycle <= current_cycle;
      });

  if (first_forced != keyed.begin()) {
    std::sort(keyed.begin(), first_forced,
              [](const auto &a, const auto &b) {
                return PipeMixNoStallLess(a.second, b.second);
              });
    for (auto it = keyed.begin(); it != first_forced; ++it) {
      out.push_back(it->first);
    }
    return;
  }

  std::sort(keyed.begin(), keyed.end(), [](const auto &a, const auto &b) {
    return PipeMixForcedStallLess(a.second, b.second);
  });
  for (const auto &entry : keyed) {
    out.push_back(entry.first);
  }
}

bool DfsMaximizeIntermixPolicy::ShouldBoundSearch(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor,
    std::optional<ParetoHistoryTracker> &length_history,
    std::optional<PressureHistoryTracker> & /*pressure_history*/) {
  // The shared feasibility gates, composed explicitly.
  if (BoundsOnLengthTarget(schedule_constructor)) {
    return true;
  }
  if (BoundsOnOccupancyFloor(schedule_constructor)) {
    return true;
  }
  if (BoundsOnSpillRegimeRegression(schedule_constructor,
                                    best_schedule_constructor)) {
    return true;
  }
  if (BoundsOnSpillSignalsVsInput(schedule_constructor)) {
    return true;
  }

  // Credit branch-and-bound: prune when no completion of working
  // can beat the best schedule's banked credit. Sound: the upper
  // bound never underestimates a completion's final credit.
  if (schedule_constructor.GetPipeStalenessTracker()
          .GetFinalCreditUpperBound() <=
      best_schedule_constructor.GetPipeStalenessTracker()
          .GetIntermixCredit()) {
    return true;
  }

  // Pareto history dominance, LAST: it both prunes and RECORDS the
  // current prefix, so cheaper gates run first — a prefix the
  // gates above rejected is never recorded, and the table only
  // holds prefixes the search actually descended into. Entry dims
  // for this policy: score [credit, length] plus the frontier-LB
  // and per-pipe-staleness vectors (see ParetoHistoryTracker).
  // This policy declares kHistory = kParetoHistoryTracker, so
  // DfsSearch guarantees length_history is populated.
  return length_history->IsDominatedElseInsert();
}

bool DfsMaximizeIntermixPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  // Best is a COMPLETE schedule; at the region's perfect score no
  // completion can beat it — stop searching.
  const PipeStalenessTracker &best_pipe_staleness_tracker =
      best_schedule_constructor.GetPipeStalenessTracker();
  return best_pipe_staleness_tracker.GetIntermixCredit() ==
         best_pipe_staleness_tracker.GetPerfectCredit();
}

bool DfsMinimizeLengthPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  int best_length =
      best_schedule_constructor.GetLengthTracker().GetCurrentCycle();
  int floor = best_schedule_constructor.GetGraph().GetGraphLengthFloor();
  return best_length <= floor;
}

bool DfsMinimizeLengthRefineOccupancyPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  int best_length =
      best_schedule_constructor.GetLengthTracker().GetCurrentCycle();
  int floor = best_schedule_constructor.GetGraph().GetGraphLengthFloor();
  if (best_length > floor) {
    return false;
  }
  // Occupancy is being ignored: at length floor there is no occupancy target to
  // refine toward, so the length goal is met -- end.
  if (HierarchicalConfig::Get().length_ignore_occupancy) {
    return true;
  }
  // At length floor. End only if integer occupancy strictly
  // exceeds the function target — within-bracket continuous-
  // score refinement can't unlock anything more once we're
  // already above the target. When occupancy equals the target,
  // continue searching same-length completions for higher
  // continuous score (more headroom within the bracket).
  return best_schedule_constructor
      .RegisterOnlyOccupancyExceedsFunctionOccupancyTarget();
}

bool DfsMinimizeLengthRefineIlpPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  // No natural "no further ILP refinement possible" condition —
  // unlike occupancy refine, where exceeding the function target
  // makes further refinement worthless. ILP can in principle
  // keep improving until every producer is fully saturated, and
  // we have no cheap test for that. Always return false; DfsSearch's
  // per-region timeout (its ctor `timeout_us` argument) is the
  // only stopping condition for refine-ILP at length floor.
  // Above floor, we'd want to keep going for length improvement
  // anyway, so the answer is uniformly false.
  (void)best_schedule_constructor;
  return false;
}

void DfsMaximizeLengthPolicy::FilterAndSortReadyList(
    const ScheduleConstructor &working,
    SmallVectorImpl<const ScheduleNode *> &out) {
  out.clear();
  const ScheduleLengthTracker &length_tracker =
      working.GetLengthTracker();
  ArrayRef<const ScheduleNode *> ready = working.GetReadyList();

  // End-proxy short-circuit. An end proxy is the sole entry in the
  // ready list when all members of its subgraph have been scheduled
  // — return it directly. Mirrors DfsMinimizeLengthPolicy's
  // handling. Subgraph formation is currently a no-op for length-
  // max (the policy's empty MakeFormationPolicy makes
  // FormSubgraphs early-return), so under the present configuration
  // end proxies never appear here; the check is kept for symmetry
  // and to remain correct if formation is ever enabled.
  for (const ScheduleNode *node : ready) {
    if (node->IsSubgraphEndProxy()) {
      if (ready.size() != 1) {
        report_fatal_error(
            "DfsMaximizeLengthPolicy::FilterAndSortReadyList: end "
            "proxy node " +
            Twine(node->GetId()) + " is in a ready list of size " +
            Twine(static_cast<int>(ready.size())) +
            "; expected to be the sole entry");
      }
      out.push_back(node);
      return;
    }
  }

  out.assign(ready.begin(), ready.end());

  // Primary key: largest effective_min_schedule_cycle (=
  // earliest_issue_cycle) first. When picked, current_cycle
  // advances to max(current_cycle, this value) + 1, so the
  // biggest such value yields the biggest forced bubble on
  // this pick. Tiebreak: topo_index ascending for a
  // deterministic total order.
  std::sort(
      out.begin(), out.end(),
      [&length_tracker](const ScheduleNode *a, const ScheduleNode *b) {
        int a_min = EffectiveMinScheduleCycle(a, length_tracker);
        int b_min = EffectiveMinScheduleCycle(b, length_tracker);
        if (a_min != b_min) {
          return a_min > b_min;
        }
        return a->GetTopoIndex() < b->GetTopoIndex();
      });
}

bool DfsMaximizeLengthPolicy::ShouldBoundSearch(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor,
    std::optional<ParetoHistoryTracker> &length_history,
    std::optional<PressureHistoryTracker> & /*pressure_history*/) {
  // Gate 1: same as DfsMinimizeLengthPolicy -- effective occupancy
  // must meet target. Effective rather than raw register-only so the
  // spill regime doesn't over-prune. Skipped under length_ignore_occupancy.
  if (!HierarchicalConfig::Get().length_ignore_occupancy &&
      !schedule_constructor
           .LaunchFloorClampedRegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget()) {
    return true;
  }

  // Gate 2: no-spill regression (see DfsMinimizeLengthPolicy for
  // rationale).
  if (!best_schedule_constructor.GetPressureTracker().IsPeakInSpillRegime() &&
      schedule_constructor.GetPressureTracker().IsPeakInSpillRegime()) {
    return true;
  }

  // Length-history dominance. LHT picks the length-axis direction
  // (end_cycle and frontier-LB compare direction) from the recipe's
  // IsLengthMaxMode() at construction time -- no per-policy gating
  // needed here.
  if (length_history->IsDominatedElseInsert()) {
    return true;
  }
  return false;
}

bool DfsMaximizeLengthPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor & /*best_schedule_constructor*/) {
  // No length upper bound is maintained for this policy (see class
  // comment in the header). Termination is wall-clock budget only —
  // DfsSearch's per-region timeout check handles that.
  return false;
}

void DfsMaximizeContinuousOccupancyPolicy::FilterAndSortReadyList(
    const ScheduleConstructor &working,
    SmallVectorImpl<const ScheduleNode *> &out) {
  out.clear();
  ArrayRef<const ScheduleNode *> ready = working.GetReadyList();
  const GCNRegisterTracker &pressure_tracker =
      working.GetPressureTracker();

  // Filter: if any "pure reader" is in the ready list, keep ONLY pure
  // readers — they consume registers without producing new live
  // ranges, so picking them now strictly relieves pressure (or holds
  // steady). Subgraph proxies don't qualify (they're scope markers,
  // not real instructions); when a pure reader exists they're
  // deferred.
  //
  // A pure reader is a real instruction that writes no values at all.
  // A node whose only writes are dead doesn't qualify: nothing reads
  // them, but they still count in the peak at that node, so picking it
  // now can raise the peak.
  auto is_pure_reader = [&pressure_tracker](const ScheduleNode *node) {
    return node->IsSchedulingUnit() &&
           pressure_tracker.GetNodeRegInfo(node).values_written.empty();
  };
  bool any_pure_reader = false;
  for (const ScheduleNode *node : ready) {
    if (is_pure_reader(node)) {
      any_pure_reader = true;
      break;
    }
  }
  if (any_pure_reader) {
    for (const ScheduleNode *node : ready) {
      if (is_pure_reader(node)) {
        out.push_back(node);
      }
    }
  } else {
    out.assign(ready.begin(), ready.end());
  }

  // Sort: net (defs - kills) ascending — most pressure-relieving
  // first; pure readers naturally have net <= 0. NID tiebreak,
  // then topo. Proxies sort with net=0 (neutral; see helper).
  std::sort(
      out.begin(), out.end(),
      [&pressure_tracker](const ScheduleNode *a, const ScheduleNode *b) {
        int a_net = EffectiveNetDefMinusLastUse(a, pressure_tracker);
        int b_net = EffectiveNetDefMinusLastUse(b, pressure_tracker);
        if (a_net != b_net) {
          return a_net < b_net;
        }
        int a_nid = EffectiveNodeNum(a);
        int b_nid = EffectiveNodeNum(b);
        if (a_nid != b_nid) {
          return a_nid < b_nid;
        }
        return a->GetTopoIndex() < b->GetTopoIndex();
      });
}

bool DfsMaximizeContinuousOccupancyPolicy::ShouldBoundSearch(
    const ScheduleConstructor &schedule_constructor,
    const ScheduleConstructor &best_schedule_constructor,
    std::optional<ParetoHistoryTracker> & /*length_history*/,
    std::optional<PressureHistoryTracker> &pressure_history) {
  // Score-bound: working's score (on the bound-safe leading slots
  // of the bound recipe) is non-increasing as more nodes are
  // scheduled. If working's score already at-most-matches best's
  // on those slots, no completion of working can beat best.
  if (schedule_constructor.CompletionCannotImproveUpon(
          best_schedule_constructor, kScoreRecipe)) {
    return true;
  }

  // Mutating: records the current state on miss. See
  // PressureHistoryTracker.
  if (pressure_history->IsDominatedElseRecord()) {
    return true;
  }

  return false;
}

bool DfsMaximizeContinuousOccupancyPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  return best_schedule_constructor.RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
}

bool DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  // End only when BOTH slots of the recipe are at their optima:
  //   - Integer occupancy at the function ceiling (peak can't drop
  //     any lower in a way that gains a wave).
  //   - Spill area at 0 (no spill anywhere on the schedule).
  // Otherwise keep searching: working may still find a ceiling-occ
  // completion with lower spill, or a higher-occ completion at any
  // spill. The per-region timeout caps total work.
  if (!best_schedule_constructor
           .RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget()) {
    return false;
  }
  if (best_schedule_constructor.GetPressureTracker().GetVGPRSpillArea() >
      0) {
    return false;
  }
  return true;
}

bool DfsMaximizeContinuousOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
    const ScheduleConstructor & /*schedule_constructor*/,
    const ScheduleConstructor &best_schedule_constructor) {
  // Same shape as the integer-occ variant: end only when both slots
  // are at their optima. "At occupancy target" uses the integer occ
  // check (the function target is itself an integer bracket); the
  // continuous primary discriminates within that bracket but ending
  // is still gated on reaching the target.
  if (!best_schedule_constructor
           .RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget()) {
    return false;
  }
  if (best_schedule_constructor.GetPressureTracker().GetVGPRSpillArea() >
      0) {
    return false;
  }
  return true;
}
