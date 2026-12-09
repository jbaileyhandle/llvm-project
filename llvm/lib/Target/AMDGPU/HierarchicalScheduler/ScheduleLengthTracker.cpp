//===- ScheduleLengthTracker.cpp - Schedule length tracking ----------------===//
//
// Implementation of schedule length tracking for IssueWidth = 1.
//
// See ScheduleLengthTracker.h for design rationale.
//
//===----------------------------------------------------------------------===//

#include "ScheduleLengthTracker.h"
#include "GCNSubtarget.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/DenseSet.h"
#include "llvm/MC/MCSchedule.h"
#include "llvm/Support/ErrorHandling.h"
#include <algorithm>
#include <queue>
#include <vector>

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

// ============================================================================
// Validation
// ============================================================================

void ScheduleLengthTracker::ValidateGraph(const ScheduleGraph &graph,
                                          const GCNSubtarget &st) {
  // Cache of graph IDs already validated. Static local — initialized
  // once, scoped to this function. Uses the graph's unique int64_t ID
  // (monotonically increasing, never reused) rather than pointers.
  static DenseSet<int64_t> validated_ids;

  if (validated_ids.count(graph.GetId())) {
    return;
  }

  // Check IssueWidth.
  unsigned issue_width = st.getSchedModel().IssueWidth;
  if (issue_width != 1) {
    report_fatal_error("ScheduleLengthTracker requires IssueWidth == 1, "
                       "but the scheduling model has IssueWidth = " +
                       Twine(issue_width));
  }

  // Check each node.
  const int num_units = static_cast<int>(graph.GetTotalBusyByUnit().size());
  for (const ScheduleNode &node : graph.Nodes()) {
    // The tracker's per-unit tables are sized from the graph's totals,
    // computed with the critical paths. A unit beyond them means the
    // node's PipeBusy was set after that.
    for (const PipeBusy &busy : node.GetPipeBusy()) {
      if (busy.unit < 0 || busy.unit >= num_units) {
        report_fatal_error("ScheduleLengthTracker: node " +
                           Twine(node.GetId()) + " uses unit " +
                           Twine(busy.unit) +
                           ", outside the graph's busy totals; set "
                           "PipeBusy before ComputeCriticalPaths");
      }
    }

    if (!node.IsSchedulingUnit()) {
      // Subgraph proxies carry no SUnit — nothing to check here.
      // Phase 1 will revisit whether any proxy-level invariants
      // belong in this validator; for now, skip.
      continue;
    }

    SUnit *su = node.GetSUnit();
    if (!su) {
      // Entry/exit/test nodes — no SUnit, nothing to check.
      continue;
    }

    if (su->hasReservedResource) {
      report_fatal_error(
          "ScheduleLengthTracker does not model resource contention, "
          "but node " +
          Twine(node.GetId()) +
          " uses a reserved (unbuffered) resource (e.g., HWXDL/MFMA)");
    }
  }

  validated_ids.insert(graph.GetId());
}

// ============================================================================
// Construction
// ============================================================================

ScheduleLengthTracker::ScheduleLengthTracker(const ScheduleGraph &graph,
                                             const GCNSubtarget &st)
    : graph_(&graph),
      scheduled_cycle_by_topo_index_(graph.Size(), /*sentinel=*/-1),
      unscheduled_max_cycle_heap_(*this) {
  ValidateGraph(graph, st);
  if (!graph.HasCriticalPathFromExit()) {
    report_fatal_error(
        "ScheduleLengthTracker requires ScheduleGraph::"
        "ComputeCriticalPathFromExit to have been called before "
        "construction (see class-level precondition).");
  }
  if (!graph.HasCriticalPathFromEntry()) {
    report_fatal_error(
        "ScheduleLengthTracker requires ScheduleGraph::"
        "ComputeCriticalPathFromEntry to have been called before "
        "construction — min_schedule_cycle_by_topo_index_ is "
        "initialized to cp_from_entry as the static floor.");
  }
  // Initialize min_schedule_cycle to the static floor: with no
  // nodes scheduled, each node's earliest cycle is its
  // cp_from_entry. Schedule/Unschedule will mutate / restore from
  // here.
  const int n = graph.Size();
  min_schedule_cycle_by_topo_index_.resize(n);
  for (int topo_idx = 0; topo_idx < n; ++topo_idx) {
    min_schedule_cycle_by_topo_index_[topo_idx] =
        graph.GetCriticalPathFromEntryByTopoIndex(topo_idx);
  }

  // Hardware units: all free at cycle 0, all of their busy cycles still
  // to schedule. The graph computed the totals with cp_from_exit.
  ArrayRef<int> total_busy_by_unit = graph.GetTotalBusyByUnit();
  ArrayRef<int> max_busy_by_unit = graph.GetMaxBusyByUnit();
  unit_free_cycle_.assign(total_busy_by_unit.size(), 0);
  remaining_busy_by_unit_.assign(total_busy_by_unit.begin(),
                                 total_busy_by_unit.end());
  for (int unit = 0; unit < static_cast<int>(max_busy_by_unit.size());
       ++unit) {
    if (max_busy_by_unit[unit] > 1) {
      multi_cycle_units_.push_back(unit);
    }
  }

  // Every node's wave hold is still ahead.
  remaining_wave_hold_cycles_ = graph.GetTotalWaveHoldCycles();
}

// ============================================================================
// Schedule / Unschedule
// ============================================================================

void ScheduleLengthTracker::Schedule(const ScheduleNode *node) {
  // Subgraph proxies are synthetic and consume no cycles. Early
  // return so ScheduleConstructor can call trackers uniformly
  // without branching on node kind. Symmetric with Unschedule.
  if (!node->IsSchedulingUnit()) {
    return;
  }

  int ready_cycle = ComputeReadyCycle(node);
  PushUndoStep(node);
  AdvanceSchedule(node, ready_cycle);
  UpdateLengthLowerBoundMax(node, ready_cycle);
  unscheduled_max_cycle_heap_.Remove(node);

  // Reset before propagation: the bool reflects only this
  // Schedule's propagation result. PushUndoStep already saved
  // the prior value into the back-of-stack ScheduleStep so
  // Unschedule can restore.
  min_exceeds_max_after_last_schedule_ = false;
  PropagateMinScheduleCycleForward(node);
}

void ScheduleLengthTracker::Unschedule(const ScheduleNode *node) {
  // Symmetric with Schedule: proxies were no-ops, so undo is also
  // a no-op.
  if (!node->IsSchedulingUnit()) {
    return;
  }

  if (undo_stack_.empty()) {
    report_fatal_error("ScheduleLengthTracker: Unschedule without matching "
                       "Schedule");
  }

  // Read the back-of-stack step in place — copying it would also
  // copy its prev_min_schedule_cycle_entries vector, which can be
  // large after a deep propagation. Pop only after restoration.
  const ScheduleStep &step = undo_stack_.back();

  // The undo stack records which node was just scheduled; the
  // caller-supplied node should match. A mismatch indicates the
  // tracker's mutators are being driven out of order — undoing
  // the wrong instruction would silently corrupt state.
  if (step.node != node) {
    report_fatal_error(
        "ScheduleLengthTracker::Unschedule called with node " +
        Twine(node->GetId()) +
        " but the most recent Schedule was for node " +
        Twine(step.node->GetId()));
  }

  scheduled_cycle_by_topo_index_[node->GetTopoIndex()] = -1;
  current_cycle_ = step.prev_cycle;
  total_bubbles_ = step.prev_bubbles;
  max_scheduled_plus_cp_ = step.prev_max_scheduled_plus_cp;
  unscheduled_max_cycle_heap_.Insert(node);

  // The node's units: free again when they were before it, and its busy
  // cycles back among the unscheduled ones.
  for (const PriorUnitFreeCycle &entry : step.prev_unit_free_cycles) {
    unit_free_cycle_[entry.unit] = entry.prior_free_cycle;
  }
  for (const PipeBusy &busy : node->GetPipeBusy()) {
    remaining_busy_by_unit_[busy.unit] += busy.busy_cycles;
  }
  remaining_wave_hold_cycles_ += node->GetWaveHoldCycles();

  // Restore min_schedule_cycle for every node propagation raised.
  // Order doesn't matter: each entry is an independent (topo_idx,
  // value) pair.
  for (const PriorMinScheduleCycle &entry :
       step.prev_min_schedule_cycle_entries) {
    min_schedule_cycle_by_topo_index_[entry.topo_idx] =
        entry.prior_min_schedule_cycle;
  }
  min_exceeds_max_after_last_schedule_ =
      step.prev_min_exceeds_max_after_last_schedule;

  undo_stack_.pop_back();
}

int ScheduleLengthTracker::ComputeReadyCycle(
    const ScheduleNode *node) const {
  // ready_cycle is the max over:
  //   (a) current_cycle_ — IssueWidth=1 global floor: no two
  //       instructions co-issue, so `node` (a scheduling unit)
  //       must come at least one cycle after the most-recently-
  //       scheduled instruction even when that instruction isn't
  //       a predecessor.
  //   (b) per scheduled predecessor P:
  //         P.cycle + max(edge.Latency(), P.IssueSlotsConsumed())
  //       The inner max combines the data-latency floor (from the
  //       edge) with the IssueWidth=1 issue-slot floor (P consumes
  //       a slot if it's a real instruction — proxies don't).
  //
  // The IsLatencyEdge filter excludes kSubgraphOrderEdge, which
  // is the only non-latency strong edge kind in the current
  // encoding. Both endpoints of the surviving edges are scheduling
  // units (verified by the proxy → proxy assert in
  // ScheduleGraph::AddEdge), so P.IssueSlotsConsumed() == 1 here;
  // the inner max simplifies to max(latency_, 1).
  int ready_cycle = current_cycle_;
  for (const ScheduleEdge &edge : node->Predecessors()) {
    if (!edge.IsLatencyEdge()) {
      continue;
    }
    int pred_cycle = GetScheduledCycle(edge.node_);
    int pred_ready = pred_cycle +
                     std::max(edge.Latency(),
                              edge.node_->IssueSlotsConsumed());
    if (pred_ready > ready_cycle) {
      ready_cycle = pred_ready;
    }
  }

  //   (c) per hardware unit `node` uses: the cycle that unit finishes
  //       the instruction before it on the same unit. Other units'
  //       instructions don't delay it.
  for (const PipeBusy &busy : node->GetPipeBusy()) {
    ready_cycle = std::max(ready_cycle, unit_free_cycle_[busy.unit]);
  }
  return ready_cycle;
}

void ScheduleLengthTracker::PushUndoStep(const ScheduleNode *node) {
  undo_stack_.emplace_back();
  ScheduleStep &step = undo_stack_.back();
  step.node = node;
  step.prev_cycle = current_cycle_;
  step.prev_bubbles = total_bubbles_;
  step.prev_max_scheduled_plus_cp = max_scheduled_plus_cp_;
  step.prev_min_exceeds_max_after_last_schedule =
      min_exceeds_max_after_last_schedule_;
}

void ScheduleLengthTracker::AdvanceSchedule(const ScheduleNode *node,
                                            int ready_cycle) {
  int bubbles = ready_cycle - current_cycle_;
  total_bubbles_ += bubbles;
  scheduled_cycle_by_topo_index_[node->GetTopoIndex()] = ready_cycle;

  // The wave can issue its next instruction once this one's hold is over:
  // 1 cycle, or a long vector instruction's busy cycles.
  current_cycle_ = ready_cycle + node->GetWaveHoldCycles();
  remaining_wave_hold_cycles_ -= node->GetWaveHoldCycles();

  // Each unit the node uses is busy until ready_cycle + its busy cycles.
  // The prior free cycle goes on the undo step PushUndoStep just pushed.
  ScheduleStep &step = undo_stack_.back();
  for (const PipeBusy &busy : node->GetPipeBusy()) {
    step.prev_unit_free_cycles.push_back(
        {busy.unit, unit_free_cycle_[busy.unit]});
    unit_free_cycle_[busy.unit] = ready_cycle + busy.busy_cycles;
    remaining_busy_by_unit_[busy.unit] -= busy.busy_cycles;
  }
}

int ScheduleLengthTracker::ComputeMinScheduleCycleForward(
    const ScheduleNode *S) const {
  int new_min = 0;
  for (const ScheduleEdge &edge : S->Predecessors()) {
    if (!edge.IsLatencyEdge()) {
      continue;
    }
    const ScheduleNode *predecessor = edge.node_;
    int effective_cycle =
        IsScheduled(predecessor)
            ? scheduled_cycle_by_topo_index_[predecessor->GetTopoIndex()]
            : min_schedule_cycle_by_topo_index_[predecessor->GetTopoIndex()];
    int weight =
        std::max(edge.Latency(), predecessor->IssueSlotsConsumed());
    new_min = std::max(new_min, effective_cycle + weight);
  }
  return new_min;
}

bool ScheduleLengthTracker::TryRaiseMinScheduleCycle(
    int topo_idx, int candidate_min, ScheduleStep &step) {
  int prior = min_schedule_cycle_by_topo_index_[topo_idx];
  if (candidate_min <= prior) {
    return false;
  }
  step.prev_min_schedule_cycle_entries.push_back({topo_idx, prior});
  min_schedule_cycle_by_topo_index_[topo_idx] = candidate_min;
  if (HasMaxAcceptableScheduleLength() &&
      candidate_min > max_schedule_cycle_by_topo_index_[topo_idx]) {
    min_exceeds_max_after_last_schedule_ = true;
  }
  return true;
}

void ScheduleLengthTracker::PropagateMinScheduleCycleForward(
    const ScheduleNode *just_scheduled) {
  // Min-heap by topo_index: pops the smallest topo_idx first.
  // Topo order means S's predecessors are all settled (scheduled
  // or already popped) when S is recomputed, so a single pop
  // yields S's final value.
  struct ByTopoGreater {
    bool operator()(const ScheduleNode *a, const ScheduleNode *b) const {
      return a->GetTopoIndex() > b->GetTopoIndex();
    }
  };
  std::priority_queue<const ScheduleNode *,
                      std::vector<const ScheduleNode *>,
                      ByTopoGreater> queue;
  // "Has been enqueued at any point during this propagation."
  // Topo-ordered processing guarantees a popped node never needs
  // re-enqueueing — no later-popped (higher-topo) node can affect
  // it — so the bitmap is set on enqueue and never reset.
  BitVector ever_enqueued(graph_->Size());

  auto enqueue_successors = [&](const ScheduleNode *node) {
    for (const ScheduleEdge &edge : node->Successors()) {
      if (!edge.IsLatencyEdge()) {
        continue;
      }
      const ScheduleNode *successor = edge.node_;
      // Redundant given IsLatencyEdge (latency edges only connect
      // scheduling units), but kept for self-documentation.
      if (!successor->IsSchedulingUnit()) {
        continue;
      }
      int successor_topo_idx = successor->GetTopoIndex();
      if (ever_enqueued[successor_topo_idx]) {
        continue;
      }
      ever_enqueued.set(successor_topo_idx);
      queue.push(successor);
    }
  };

  enqueue_successors(just_scheduled);

  ScheduleStep &step = undo_stack_.back();
  while (!queue.empty()) {
    const ScheduleNode *S = queue.top();
    queue.pop();

    int candidate_min = ComputeMinScheduleCycleForward(S);
    if (TryRaiseMinScheduleCycle(S->GetTopoIndex(), candidate_min,
                                  step)) {
      enqueue_successors(S);
    }
  }
}

void ScheduleLengthTracker::UpdateLengthLowerBoundMax(
    const ScheduleNode *node, int ready_cycle) {
  // The +1 translates "latency-sink's cycle" into "schedule length":
  // cp_from_exit[node] bounds the sink's cycle from node, and length
  // is one past the last issued cycle. See the formula in the
  // class-level comment.
  int contribution =
      ready_cycle + graph_->GetCriticalPathFromExit(node) + 1;
  if (contribution > max_scheduled_plus_cp_) {
    max_scheduled_plus_cp_ = contribution;
  }
}

int ScheduleLengthTracker::GetLengthLowerBound() const {
  // Constructor enforces cp_from_exit availability, so no per-call
  // check here. remaining_wave_hold_cycles_ covers every unscheduled
  // scheduling-unit node (including entry/exit sentinels, which hold the
  // wave one cycle each); subgraph proxies are excluded, since they are
  // synthetic and don't advance the cycle counter.
  int lower_bound = std::max(current_cycle_ + remaining_wave_hold_cycles_,
                             max_scheduled_plus_cp_);

  // Third term: units whose remaining instructions keep them busy longer
  // than the other two terms allow (see the class comment).
  ArrayRef<int> max_busy_by_unit = graph_->GetMaxBusyByUnit();
  for (int unit : multi_cycle_units_) {
    if (remaining_busy_by_unit_[unit] == 0) {
      continue;
    }
    lower_bound = std::max(lower_bound, unit_free_cycle_[unit] +
                                            remaining_busy_by_unit_[unit] -
                                            max_busy_by_unit[unit] + 1);
  }
  return lower_bound;
}

void ScheduleLengthTracker::GetMultiCycleUnitFreeCycles(
    SmallVectorImpl<int> &out) const {
  out.clear();
  for (int unit : multi_cycle_units_) {
    // A unit free before the current cycle is as good as free now: the
    // next instruction can't start before the current cycle.
    out.push_back(std::max(unit_free_cycle_[unit], current_cycle_));
  }
}

int ScheduleLengthTracker::GetScheduledCycle(
    const ScheduleNode *node) const {
  int cycle = scheduled_cycle_by_topo_index_[node->GetTopoIndex()];
  if (cycle < 0) {
    report_fatal_error("ScheduleLengthTracker: GetScheduledCycle called "
                       "for unscheduled node " + Twine(node->GetId()));
  }
  return cycle;
}

void ScheduleLengthTracker::SetMaxAcceptableScheduleLength(int max_acceptable_schedule_length) {
  // A schedule of max_acceptable_schedule_length cycles uses cycles
  // 0..max_acceptable_schedule_length-1. For node i with cp_from_exit[i],
  // the latency-weighted chain from i to the exit takes
  // cp_from_exit[i] cycles, so if i is placed at cycle c, the
  // chain ends at cycle c + cp_from_exit[i]. That last cycle
  // must fit in the schedule:
  //   c + cp_from_exit[i] <= max_acceptable_schedule_length - 1
  // Solving for c:
  //   c <= max_acceptable_schedule_length - 1 - cp_from_exit[i]
  // which is the max schedule cycle stored below.
  if (!graph_->HasCriticalPathFromExit()) {
    report_fatal_error(
        "ScheduleLengthTracker::SetMaxAcceptableScheduleLength called when graph "
        "cp_from_exit has been invalidated");
  }

  // Update overall max length
  max_acceptable_schedule_length_ = max_acceptable_schedule_length;

  // Update max_schedule_cycle per node
  const int n = graph_->Size();
  max_schedule_cycle_by_topo_index_.resize(n);
  for (int topo_idx = 0; topo_idx < n; ++topo_idx) {
    int cp_from_exit =
        graph_->GetCriticalPathFromExitByTopoIndex(topo_idx);
    max_schedule_cycle_by_topo_index_[topo_idx] =
        max_acceptable_schedule_length - 1 - cp_from_exit;
  }

  // The cycle values just changed, so any prior heap entries are
  // keyed at stale max_cycle values. Rebuild from scratch from
  // the new array.
  unscheduled_max_cycle_heap_.Rebuild();
}

// ============================================================================
// Diagnostics
// ============================================================================

std::string ScheduleLengthTracker::Describe() const {
  std::string result;
  result += "length=" + std::to_string(current_cycle_) +
            " bubbles=" + std::to_string(total_bubbles_) +
            " scheduled=" + std::to_string(GetNumScheduled());
  return result;
}
