//===- Shakedowns.cpp - HierarchicalScheduler validation harnesses --------===//
//
// Shakedown / validation routines for the hierarchical scheduler's
// building blocks (ScheduleGraph, register trackers, length tracker,
// ScheduleConstructor, ScheduleMetric). These are invoked from
// RunHierarchicalScheduler via RunAllShakedowns and exercise each
// component against a real region's DAG plus a synthetic test DAG.
//
// Split out of ScheduleDAGHierarchicalScheduler.cpp so the main file
// stays focused on the scheduling pipeline (dispatch, region plumbing,
// pass drivers).
//
//===----------------------------------------------------------------------===//

#include "ScheduleDAGHierarchicalScheduler.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include "AMDGPU.h"
#include "BfsDpSearch.h"
#include "BfsDpSettings.h"
#include "DecomposeAndSchedule.h"
#include "DfsSearch.h"
#include "DominatorTree.h"
#include "GCNRegPressure.h"
#include "GCNRegisterTracker.h"
#include "GCNSubtarget.h"
#include "HierarchicalConfig.h"
#include "HwPipeClass.h"
#include "IlpTracker.h"
#include "MemoryGraph.h"
#include "MinCutFormation.h"
#include "NodeRegInfo.h"
#include "OccupancySearchDispatch.h"
#include "OccupancyTargetUtil.h"
#include "ParetoHistoryTracker.h"
#include "PartitionDag.h"
#include "PipeStalenessTracker.h"
#include "PressureHistoryTracker.h"
#include "RegisterOccupancyModel.h"
#include "RegisterTracker.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "ScheduleLengthTracker.h"
#include "ScheduleSubgraph.h"
#include "ScheduledSetTracker.h"
#include "Score.h"
#include "Peephole.h"
#include "SearchDeadlines.h"
#include "SearchPolicies.h"
#include "SubgraphFormation.h"
#include "SubgraphInfo.h"
#include "TierPressure.h"
#include "WaitQueues.h"
#include "llvm/ADT/STLFunctionalExtras.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

namespace {

// Verifies transitive reduction on the test DAG: prints edge count
// before/after and the reduced edges themselves. Print-only.
void CheckTransitiveReduction(ScheduleGraph &graph) {
  int original_edge_count = 0;
  for (const ScheduleNode &node : graph.Nodes()) {
    original_edge_count += node.NumSuccessors();
  }

  graph.ComputeTransitiveReductionAndReachability();
  const ReducedGraph &reduced = graph.GetReducedGraph();

  int reduced_edge_count = 0;
  for (int topo_idx = 0; topo_idx < reduced.size; ++topo_idx) {
    reduced_edge_count += static_cast<int>(reduced.successors_by_topo_index[topo_idx].size());
  }

  llvm::outs() << "  Transitive reduction: " << original_edge_count
               << " edges -> " << reduced_edge_count << " edges\n";

  llvm::outs() << "  Reduced edges:";
  for (int topo_idx = 0; topo_idx < reduced.size; ++topo_idx) {
    ScheduleNode *from = graph.GetTopoOrder()[topo_idx];
    for (int succ_topo_idx : reduced.successors_by_topo_index[topo_idx]) {
      ScheduleNode *to = graph.GetTopoOrder()[succ_topo_idx];
      llvm::outs() << " " << from->ToString() << "->" << to->ToString();
    }
  }
  llvm::outs() << "\n";
}

// Reduced-graph edges as (from, to) debug-name pairs, so edge sets from
// two separately built graphs can be compared. Debug names, not
// ToString(): ToString embeds the node's globally unique id, which
// differs between builds.
std::set<std::pair<std::string, std::string>>
ReducedEdgeNames(const ScheduleGraph &graph) {
  std::set<std::pair<std::string, std::string>> edges;
  const ReducedGraph &reduced = graph.GetReducedGraph();
  for (int topo_idx = 0; topo_idx < reduced.size; ++topo_idx) {
    for (int succ_topo_idx : reduced.successors_by_topo_index[topo_idx]) {
      edges.insert({graph.GetTopoOrder()[topo_idx]->GetDebugName().str(),
                    graph.GetTopoOrder()[succ_topo_idx]->GetDebugName().str()});
    }
  }
  return edges;
}

// Verifies that weak edges contribute neither reachability nor
// reduced-graph edges. Adds kCluster edges between test-DAG nodes with
// no strong path between them -- D<->E in both directions, so one
// points backward in the topo order, plus H->C -- and checks that
// those pairs stay unreachable and the reduced graph is unchanged.
void CheckWeakEdgesIgnoredByReachability() {
  auto baseline = ScheduleGraph::BuildTestDAG();
  baseline->ValidateAndComputeTopologicalOrder();
  baseline->ComputeTransitiveReductionAndReachability();

  auto graph = ScheduleGraph::BuildTestDAG();
  // BuildTestDAG emplacement order: [A, C, D, E, F, G, H]
  ScheduleNode *c = &graph->Nodes()[1];
  ScheduleNode *d = &graph->Nodes()[2];
  ScheduleNode *e = &graph->Nodes()[3];
  ScheduleNode *h = &graph->Nodes()[6];
  graph->AddEdge(d, e, ScheduleEdge::kCluster);
  graph->AddEdge(e, d, ScheduleEdge::kCluster);
  graph->AddEdge(h, c, ScheduleEdge::kCluster);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeTransitiveReductionAndReachability();

  int mismatches = 0;
  const std::pair<ScheduleNode *, ScheduleNode *> weak_pairs[] = {
      {d, e}, {e, d}, {h, c}};
  for (const auto &[from, to] : weak_pairs) {
    if (graph->IsReachableInDag(from, to)) {
      llvm::outs() << "    " << from->ToString() << " reaches "
                   << to->ToString() << " through a weak edge\n";
      ++mismatches;
    }
  }
  if (ReducedEdgeNames(*graph) != ReducedEdgeNames(*baseline)) {
    llvm::outs() << "    reduced graph changed by weak edges\n";
    ++mismatches;
  }
  llvm::outs() << "  Weak edges ignored by reachability: "
               << (mismatches == 0 ? "PASS" : "FAIL") << "\n";
}

// Dumps the computed dominator tree on the test DAG. Print-only.
void CheckDominatorTree(ScheduleGraph &graph) {
  graph.ComputeDominatorTree();
  llvm::outs() << "  Dominator tree:\n" << graph.DominatorTreeToString();
}

// Inner helper: verifies GetLengthLowerBound on one graph against a
// hand-computed expected sequence. Exercises both the forward
// Schedule path (running max maintenance) and the reverse
// Unschedule path (restoration from undo records).
//
// `label` is used only for the PASS/FAIL print line. `expected_lb`
// must have size graph.Size()+1 (one entry per scheduling step,
// starting from the empty state). `expected_cp_length` and
// `expected_graph_length_floor` cross-check the graph-level scalars
// computed during ComputeCriticalPathFromExit (now invoked via the
// combined ComputeCriticalPaths wrapper).
//
// Requires graph.ComputeCriticalPaths() and
// graph.ComputeTopologicalOrder() to have run already.
void CheckOneLengthLowerBoundRun(ScheduleGraph &graph,
                                 ArrayRef<int> expected_lb,
                                 int expected_cp_length,
                                 int expected_graph_length_floor,
                                 StringRef label) {
  ScheduleLengthTracker tracker(graph);

  if (static_cast<int>(expected_lb.size()) != graph.Size() + 1) {
    llvm::outs() << "  LB " << label << " expected array size mismatch: "
                 << expected_lb.size() << " vs graph.Size()+1="
                 << (graph.Size() + 1) << "  FAIL\n";
    return;
  }

  // Graph-level scalars.
  int got_cp = graph.GetCriticalPathLength();
  int got_floor = graph.GetGraphLengthFloor();
  llvm::outs() << "  Graph scalars on " << label
               << ": cp_length=" << got_cp
               << " (expected " << expected_cp_length << ")"
               << "  length_floor=" << got_floor
               << " (expected " << expected_graph_length_floor << ")  ";
  bool scalars_ok = (got_cp == expected_cp_length) &&
                    (got_floor == expected_graph_length_floor);
  llvm::outs() << (scalars_ok ? "PASS\n" : "FAIL\n");

  // Forward pass.
  int mismatches = 0;
  llvm::outs() << "  LB on " << label << " (forward):";
  int lb = tracker.GetLengthLowerBound();
  llvm::outs() << " " << lb;
  if (lb != expected_lb[0]) {
    ++mismatches;
  }
  for (int i = 0; i < graph.Size(); ++i) {
    tracker.Schedule(graph.GetTopoOrder()[i]);
    lb = tracker.GetLengthLowerBound();
    llvm::outs() << " " << lb;
    if (lb != expected_lb[i + 1]) {
      ++mismatches;
    }
  }
  llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");

  // Reverse pass: after undoing the k-th forward Schedule, LB
  // should match expected_lb[steps_remaining] = expected_lb[i].
  int reverse_mismatches = 0;
  llvm::outs() << "  LB on " << label << " (reverse):";
  for (int i = graph.Size() - 1; i >= 0; --i) {
    tracker.Unschedule(graph.GetTopoOrder()[i]);
    lb = tracker.GetLengthLowerBound();
    llvm::outs() << " " << lb;
    if (lb != expected_lb[i]) {
      ++reverse_mismatches;
    }
  }
  llvm::outs() << (reverse_mismatches == 0 ? "  PASS\n" : "  FAIL\n");
}


// Verifies critical-path-from-exit against the hand-computed values
// documented in BuildTestDAG's header docstring. Assumes nodes were
// emplaced in order A, C, D, E, F, G, H. PASS/FAIL based on exact
// match at every node.
void CheckCriticalPath(ScheduleGraph &graph) {
  graph.ComputeCriticalPaths();
  struct ExpectedCp {
    const char *name;
    int expected;
  };
  const ExpectedCp expected_cps[] = {
      {"A", 9}, {"C", 7}, {"D", 4}, {"E", 3},
      {"F", 2}, {"G", 0}, {"H", 5},
  };
  int mismatches = 0;
  llvm::outs() << "  Critical path from exit:";
  for (int i = 0, n = graph.Size(); i < n; ++i) {
    const ScheduleNode &node = graph.Nodes()[i];
    int got = graph.GetCriticalPathFromExit(&node);
    int want = expected_cps[i].expected;
    llvm::outs() << " " << expected_cps[i].name << "=" << got;
    if (got != want) {
      llvm::outs() << "(expected " << want << ")";
      ++mismatches;
    }
  }
  llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");
}

// Verifies ScheduleLengthTracker::SetMaxAcceptableScheduleLength's formula on
// BuildTestDAG. cp_from_exit values from CheckCriticalPath:
//   A=9, C=7, D=4, E=3, F=2, G=0, H=5.
// For target_length L, max_schedule_cycle[i] = L - 1 - cp_from_exit[i].
// Picking L = 12 to keep all expected values non-negative.
void CheckSetMaxAcceptableScheduleLength(ScheduleGraph &graph) {
  ScheduleLengthTracker tracker(graph);
  constexpr int kTargetLength = 12;
  tracker.SetMaxAcceptableScheduleLength(kTargetLength);

  if (!tracker.HasMaxAcceptableScheduleLength()) {
    llvm::outs() << "  SetMaxAcceptableScheduleLength formula: HasMaxAcceptableScheduleLength "
                    "returned false after SetMaxAcceptableScheduleLength  FAIL\n";
    return;
  }

  struct ExpectedMax {
    const char *name;
    int expected;
  };
  // L - 1 - cp_from_exit  (L=12)
  const ExpectedMax expected_max[] = {
      {"A", 2}, {"C", 4}, {"D", 7}, {"E", 8},
      {"F", 9}, {"G", 11}, {"H", 6},
  };
  int mismatches = 0;
  llvm::outs() << "  SetMaxAcceptableScheduleLength formula (L=" << kTargetLength
               << "):";
  for (int i = 0, n = graph.Size(); i < n; ++i) {
    const ScheduleNode &node = graph.Nodes()[i];
    int got = tracker.GetMaxScheduleCycle(&node);
    int want = expected_max[i].expected;
    llvm::outs() << " " << expected_max[i].name << "=" << got;
    if (got != want) {
      llvm::outs() << "(expected " << want << ")";
      ++mismatches;
    }
  }
  llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");
}

// Verifies the MaxScheduleCycleHeap inside ScheduleLengthTracker.
//
// BuildTestDAG cp_from_exit values (per CheckCriticalPath):
//   A=9, C=7, D=4, E=3, F=2, G=0, H=5
// Topo order assigned by Kahn's (per RunTestDAGShakedown's print):
//   A=0, H=1, C=2, D=3, E=4, F=5, G=6
// max_cycle = 12 - 1 - cp_from_exit:
//   A=2, H=6, C=4, D=7, E=8, F=9, G=11
//
// Sorted ascending by (max_cycle, topo_idx):
//   A(2,0), C(4,2), H(6,1), D(7,3), E(8,4), F(9,5), G(11,6)
//
// Tests:
//   1) Pre-Set: heap empty, predicate false.
//   2) After SetMax(12): heap fully populated, top=A(2),
//      predicate false (current_cycle=0).
//   3) Forward drain: Schedule each node in topo order, peeking
//      after each step to verify the heap's top advances to the
//      next-smallest unscheduled entry.
//   4) Reverse drain: Unschedule in stack order, peeking at each
//      step to verify the heap restores entries correctly. After
//      the full reverse, heap matches step (2)'s state.
//   5) Predicate behavior: with the post-(4) state, tighten
//      SetMax(2) so A.max_cycle becomes -8 (negative). With
//      current_cycle still 0, predicate fires (0 > -8).
void CheckMaxScheduleCycleHeap(ScheduleGraph &graph) {
  ScheduleLengthTracker tracker(graph);
  const auto &heap = tracker.GetMaxScheduleCycleHeapForTest();

  // 1) Pre-Set: heap empty, predicate false.
  bool pre_ok = heap.Size() == 0 && !heap.Peek().has_value() &&
                !tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle();
  llvm::outs() << "  Heap pre-Set: size=" << heap.Size()
               << " peek="
               << (heap.Peek().has_value() ? "present" : "nullopt")
               << " predicate="
               << (tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle()
                       ? "true"
                       : "false")
               << "  " << (pre_ok ? "PASS\n" : "FAIL\n");

  // 2) SetMax(12): heap populated, top=A(2,0), predicate false.
  tracker.SetMaxAcceptableScheduleLength(12);
  auto top_after_set = heap.Peek();
  bool set_ok = heap.Size() == 7 && top_after_set.has_value() &&
                top_after_set->max_cycle == 2 &&
                top_after_set->topo_idx == 0 &&
                !tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle();
  llvm::outs() << "  Heap after SetMax(12): size=" << heap.Size()
               << " top.max_cycle="
               << (top_after_set.has_value() ? top_after_set->max_cycle : -1)
               << " top.topo_idx="
               << (top_after_set.has_value() ? top_after_set->topo_idx : -1)
               << " predicate="
               << (tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle()
                       ? "true"
                       : "false")
               << "  " << (set_ok ? "PASS\n" : "FAIL\n");

  // Resolve nodes by topo index for the drain steps.
  const ScheduleNode *nodes_by_topo[7] = {nullptr};
  for (const ScheduleNode &n : graph.Nodes()) {
    if (!n.IsSchedulingUnit()) {
      continue;
    }
    nodes_by_topo[n.GetTopoIndex()] = &n;
  }

  // 3) Forward drain.
  struct ForwardStep {
    int schedule_topo;
    std::optional<MaxScheduleCycleHeap::Entry> expected_top;
    const char *label;
  };
  const ForwardStep forward[] = {
      {0, MaxScheduleCycleHeap::Entry{4, 2}, "Schedule A -> top=C(4,2)"},
      {1, MaxScheduleCycleHeap::Entry{4, 2}, "Schedule H -> top=C(4,2)"},
      {2, MaxScheduleCycleHeap::Entry{7, 3}, "Schedule C -> top=D(7,3)"},
      {3, MaxScheduleCycleHeap::Entry{8, 4}, "Schedule D -> top=E(8,4)"},
      {4, MaxScheduleCycleHeap::Entry{9, 5}, "Schedule E -> top=F(9,5)"},
      {5, MaxScheduleCycleHeap::Entry{11, 6}, "Schedule F -> top=G(11,6)"},
      {6, std::nullopt, "Schedule G -> empty"},
  };
  int forward_fails = 0;
  llvm::outs() << "  Heap forward drain:\n";
  for (const ForwardStep &step : forward) {
    tracker.Schedule(nodes_by_topo[step.schedule_topo]);
    auto got = heap.Peek();
    bool ok = got.has_value() == step.expected_top.has_value() &&
              (!got.has_value() ||
               (got->max_cycle == step.expected_top->max_cycle &&
                got->topo_idx == step.expected_top->topo_idx));
    llvm::outs() << "    " << step.label << ": got "
                 << (got.has_value()
                         ? "(max=" + std::to_string(got->max_cycle) +
                               ",topo=" + std::to_string(got->topo_idx) + ")"
                         : "nullopt")
                 << "  " << (ok ? "PASS\n" : "FAIL\n");
    if (!ok) {
      ++forward_fails;
    }
  }

  // 4) Reverse drain.
  struct ReverseStep {
    int unschedule_topo;
    MaxScheduleCycleHeap::Entry expected_top;
    const char *label;
  };
  const ReverseStep reverse[] = {
      {6, {11, 6}, "Unschedule G -> top=G(11,6)"},
      {5, {9, 5}, "Unschedule F -> top=F(9,5)"},
      {4, {8, 4}, "Unschedule E -> top=E(8,4)"},
      {3, {7, 3}, "Unschedule D -> top=D(7,3)"},
      {2, {4, 2}, "Unschedule C -> top=C(4,2)"},
      {1, {4, 2}, "Unschedule H -> top=C(4,2)"},
      {0, {2, 0}, "Unschedule A -> top=A(2,0)"},
  };
  int reverse_fails = 0;
  llvm::outs() << "  Heap reverse drain:\n";
  for (const ReverseStep &step : reverse) {
    tracker.Unschedule(nodes_by_topo[step.unschedule_topo]);
    auto got = heap.Peek();
    bool ok = got.has_value() &&
              got->max_cycle == step.expected_top.max_cycle &&
              got->topo_idx == step.expected_top.topo_idx;
    llvm::outs() << "    " << step.label << ": got "
                 << (got.has_value()
                         ? "(max=" + std::to_string(got->max_cycle) +
                               ",topo=" + std::to_string(got->topo_idx) + ")"
                         : "nullopt")
                 << "  " << (ok ? "PASS\n" : "FAIL\n");
    if (!ok) {
      ++reverse_fails;
    }
  }

  // 5) Predicate behavior under tightened L. SetMax(2): rebuild
  // with max_cycle = 2 - 1 - cp_from_exit, all negative for any
  // cp_from_exit >= 2 (everything except G). Smallest entry's
  // max_cycle is A's = -8. current_cycle is still 0, so 0 > -8
  // and the predicate fires.
  tracker.SetMaxAcceptableScheduleLength(2);
  bool predicate_tight =
      tracker.IsCurrentCycleBeyondEarliestMaxScheduleCycle();
  llvm::outs() << "  Heap predicate after SetMax(2) (current_cycle=0, "
                  "smallest max_cycle=-8): "
               << (predicate_tight ? "true" : "false") << " (expected true)  "
               << (predicate_tight ? "PASS\n" : "FAIL\n");

  llvm::outs() << "  Heap drain summary: forward_fails=" << forward_fails
               << " reverse_fails=" << reverse_fails << "  "
               << ((forward_fails == 0 && reverse_fails == 0) ? "PASS\n"
                                                              : "FAIL\n");
}

// Verifies critical-path-from-entry against hand-computed values for
// BuildTestDAG. Node iteration order: A, C, D, E, F, G, H.
//
// Edge latencies (from BuildTestDAG header):
//   A->H=1  A->D=3  A->C=2
//   C->D=1  C->E=4
//   D->F=2  E->F=1
//   H->G=5  F->G=2
//
// Forward recurrence (base case A=0):
//   A = 0                                            (entry)
//   C = max(A->C=2 + A=0) = 2
//   D = max(A->D=3 + A=0, C->D=1 + C=2) = max(3,3) = 3
//   E = max(C->E=4 + C=2) = 6
//   F = max(D->F=2 + D=3, E->F=1 + E=6) = max(5,7) = 7
//   H = max(A->H=1 + A=0) = 1
//   G = max(H->G=5 + H=1, F->G=2 + F=7) = max(6,9) = 9
//
// Also asserts the directional sanity:
// cp_from_entry[exit] == cp_from_exit[entry] == CriticalPathLength.
// Both quantities measure the longest latency-weighted path
// through the whole DAG, so they must agree.
void CheckCriticalPathFromEntry(ScheduleGraph &graph) {
  graph.ComputeCriticalPathFromEntry();
  struct ExpectedCp {
    const char *name;
    int expected;
  };
  const ExpectedCp expected_cps[] = {
      {"A", 0}, {"C", 2}, {"D", 3}, {"E", 6},
      {"F", 7}, {"G", 9}, {"H", 1},
  };
  int mismatches = 0;
  llvm::outs() << "  Critical path from entry:";
  for (int i = 0, n = graph.Size(); i < n; ++i) {
    const ScheduleNode &node = graph.Nodes()[i];
    int got = graph.GetCriticalPathFromEntry(&node);
    int want = expected_cps[i].expected;
    llvm::outs() << " " << expected_cps[i].name << "=" << got;
    if (got != want) {
      llvm::outs() << "(expected " << want << ")";
      ++mismatches;
    }
  }
  llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");

  // Directional sanity: cp_from_entry at the exit node equals
  // cp_from_exit at the entry node equals CriticalPathLength.
  // Topo order in BuildTestDAG places A at index 0 (entry, single
  // root) and G at the last topologically-visited index (single
  // leaf — the only node with no successors). We look them up by
  // searching the node list rather than hard-coding an index, so
  // the check is robust to topo-iteration changes.
  const ScheduleNode *entry = nullptr;
  const ScheduleNode *exit = nullptr;
  for (const ScheduleNode &node : graph.Nodes()) {
    if (node.NumPredecessors() == 0) {
      entry = &node;
    }
    if (node.NumSuccessors() == 0) {
      exit = &node;
    }
  }
  int from_entry_at_exit = graph.GetCriticalPathFromEntry(exit);
  int from_exit_at_entry = graph.GetCriticalPathFromExit(entry);
  int cp_length = graph.GetCriticalPathLength();
  llvm::outs() << "  CP directional equality: cp_from_entry[exit]="
               << from_entry_at_exit
               << " cp_from_exit[entry]=" << from_exit_at_entry
               << " CriticalPathLength=" << cp_length << "  ";
  bool eq_ok = (from_entry_at_exit == from_exit_at_entry) &&
               (from_entry_at_exit == cp_length);
  llvm::outs() << (eq_ok ? "PASS\n" : "FAIL\n");
}

// Verifies min_schedule_cycle initialization, forward propagation,
// and undo on the BuildTestDAG. cp_from_entry values (per
// CheckCriticalPathFromEntry):
//   A=0, C=2, D=3, E=6, F=7, G=9, H=1
// cp_from_exit values (per CheckCriticalPath):
//   A=9, C=7, D=4, E=3, F=2, G=0, H=5
// Topo order: A=0, H=1, C=2, D=3, E=4, F=5, G=6.
//
// Tests:
//   1) Initial state: min == cp_from_entry for every node.
//   2) Bubble-inducing schedule. Order A, C, E, H — H lands at
//      cycle 7 (current_cycle has advanced past H's data-ready
//      cycle of 1 because of E's bubble). H's effective cycle
//      jumps from min[H]=1 to scheduled_cycle=7, so G's
//      contribution from H rises from 1+5=6 to 7+5=12, raising
//      min[G] from 9 to 12. The first three Schedules land at
//      their cp_from_entry values, so propagation finds no
//      raises in those steps.
//   3) Reverse drain: Unschedule in stack order, verify min[G]
//      restores at each step and the full empty state matches
//      the post-construction values.
//   4) Deadline detection: with max_acceptable=10, max[G] = 10 -
//      1 - cp_from_exit[G] = 9. Repeating the bubble schedule
//      raises min[G] to 12 > 9, so
//      IsAnyMinScheduleCycleBeyondMaxScheduleCycle fires after
//      Schedule(H). Unschedule(H) restores it to false.
void CheckMinScheduleCycle(ScheduleGraph &graph) {
  ScheduleLengthTracker tracker(graph);

  // Resolve nodes by topo index. Every node in BuildTestDAG is a
  // scheduling unit (no proxies), so the IsSchedulingUnit guard
  // is for symmetry with the heap shakedown only.
  const ScheduleNode *nodes_by_topo[7] = {nullptr};
  for (const ScheduleNode &n : graph.Nodes()) {
    if (!n.IsSchedulingUnit()) {
      continue;
    }
    nodes_by_topo[n.GetTopoIndex()] = &n;
  }

  struct LabeledMin {
    const char *name;
    int topo_idx;
    int expected_min;
  };
  // Indexed by name for legibility; topo_idx for lookup.
  const LabeledMin initial[] = {
      {"A", 0, 0}, {"H", 1, 1}, {"C", 2, 2}, {"D", 3, 3},
      {"E", 4, 6}, {"F", 5, 7}, {"G", 6, 9},
  };

  // 1) Initial state.
  int initial_fails = 0;
  llvm::outs() << "  Initial min_schedule_cycle == cp_from_entry:";
  for (const LabeledMin &e : initial) {
    int got = tracker.GetMinScheduleCycleByTopoIndex(e.topo_idx);
    llvm::outs() << " " << e.name << "=" << got;
    if (got != e.expected_min) {
      llvm::outs() << "(expected " << e.expected_min << ")";
      ++initial_fails;
    }
  }
  llvm::outs() << (initial_fails == 0 ? "  PASS\n" : "  FAIL\n");

  // 2) Bubble-inducing schedule: A, C, E, H. Hand-traced expected
  // min[G] after each Schedule.
  struct ForwardStep {
    int schedule_topo;
    int expected_min_g;
    const char *label;
  };
  const ForwardStep forward[] = {
      {0, 9, "Schedule A -> min[G]=9 (no propagation)"},
      {2, 9, "Schedule C -> min[G]=9 (no propagation)"},
      {4, 9, "Schedule E -> min[G]=9 (no propagation)"},
      {1, 12, "Schedule H -> min[G]=12 (H@7 raises G via H->G=5)"},
  };
  int bubble_fails = 0;
  llvm::outs() << "  Bubble-inducing schedule (A,C,E,H):\n";
  for (const ForwardStep &step : forward) {
    tracker.Schedule(nodes_by_topo[step.schedule_topo]);
    int got = tracker.GetMinScheduleCycleByTopoIndex(/*G=*/6);
    bool ok = (got == step.expected_min_g);
    llvm::outs() << "    " << step.label << ": min[G]=" << got
                 << "  " << (ok ? "PASS\n" : "FAIL\n");
    if (!ok) {
      ++bubble_fails;
    }
  }

  // 3) Reverse drain. Unschedule in LIFO order; verify min[G]
  // restores along the way and final state matches initial.
  struct ReverseStep {
    int unschedule_topo;
    int expected_min_g;
    const char *label;
  };
  const ReverseStep reverse[] = {
      {1, 9, "Unschedule H -> min[G]=9 (restored)"},
      {4, 9, "Unschedule E -> min[G]=9"},
      {2, 9, "Unschedule C -> min[G]=9"},
      {0, 9, "Unschedule A -> min[G]=9"},
  };
  int undo_fails = 0;
  llvm::outs() << "  Reverse drain restores min:\n";
  for (const ReverseStep &step : reverse) {
    tracker.Unschedule(nodes_by_topo[step.unschedule_topo]);
    int got = tracker.GetMinScheduleCycleByTopoIndex(/*G=*/6);
    bool ok = (got == step.expected_min_g);
    llvm::outs() << "    " << step.label << ": min[G]=" << got
                 << "  " << (ok ? "PASS\n" : "FAIL\n");
    if (!ok) {
      ++undo_fails;
    }
  }
  // Full restoration: after the full undo, every node's min
  // should match cp_from_entry again.
  int restore_fails = 0;
  for (const LabeledMin &e : initial) {
    int got = tracker.GetMinScheduleCycleByTopoIndex(e.topo_idx);
    if (got != e.expected_min) {
      ++restore_fails;
    }
  }
  llvm::outs() << "    Full undo: min == cp_from_entry  "
               << (restore_fails == 0 ? "PASS\n" : "FAIL\n");

  // 4) Deadline detection. After SetMax(10), max[G] = 9; the
  // bubble schedule raises min[G] to 12 > 9, firing the bool.
  // Unschedule(H) restores it from the saved prior.
  struct DeadlineStep {
    enum Kind { kSchedule, kUnschedule } kind;
    int topo_idx;
    bool expected_bool;
    const char *label;
  };
  const DeadlineStep deadline[] = {
      {DeadlineStep::kSchedule, 0, false,
       "Schedule A -> bool=false"},
      {DeadlineStep::kSchedule, 2, false,
       "Schedule C -> bool=false"},
      {DeadlineStep::kSchedule, 4, false,
       "Schedule E -> bool=false"},
      {DeadlineStep::kSchedule, 1, true,
       "Schedule H -> bool=true (min[G]=12 > max[G]=9)"},
      {DeadlineStep::kUnschedule, 1, false,
       "Unschedule H -> bool=false (restored)"},
  };
  int deadline_fails = 0;
  llvm::outs() << "  Deadline detection (max_acceptable=10):\n";
  tracker.SetMaxAcceptableScheduleLength(10);
  if (tracker.IsAnyMinScheduleCycleBeyondMaxScheduleCycle()) {
    llvm::outs() << "    SetMax(10) on empty: bool=true  FAIL\n";
    ++deadline_fails;
  } else {
    llvm::outs() << "    SetMax(10) on empty: bool=false  PASS\n";
  }
  for (const DeadlineStep &step : deadline) {
    if (step.kind == DeadlineStep::kSchedule) {
      tracker.Schedule(nodes_by_topo[step.topo_idx]);
    } else {
      tracker.Unschedule(nodes_by_topo[step.topo_idx]);
    }
    bool got = tracker.IsAnyMinScheduleCycleBeyondMaxScheduleCycle();
    bool ok = (got == step.expected_bool);
    llvm::outs() << "    " << step.label << ": bool="
                 << (got ? "true" : "false") << "  "
                 << (ok ? "PASS\n" : "FAIL\n");
    if (!ok) {
      ++deadline_fails;
    }
  }
  // Drain back so the tracker is in a clean state if any caller
  // reuses it (defensive — current callers don't, but the heap
  // shakedown ends with an empty stack and we mirror that).
  tracker.Unschedule(nodes_by_topo[4]);
  tracker.Unschedule(nodes_by_topo[2]);
  tracker.Unschedule(nodes_by_topo[0]);

  llvm::outs() << "  Min schedule cycle summary: initial_fails="
               << initial_fails << " bubble_fails=" << bubble_fails
               << " undo_fails=" << undo_fails
               << " restore_fails=" << restore_fails
               << " deadline_fails=" << deadline_fails << "  "
               << ((initial_fails + bubble_fails + undo_fails +
                    restore_fails + deadline_fails) == 0
                       ? "PASS\n"
                       : "FAIL\n");
}

// Checks that WireEntryAndExit decides roots and leaves by strong edges
// only. In BuildEntryExitWiringTestDAG, a weak cluster edge is A's only
// edge out and B's only edge in, so A still needs an edge to the exit
// and B one from the entry.
void CheckEntryExitWiringIgnoresWeakEdges() {
  auto graph = ScheduleGraph::BuildEntryExitWiringTestDAG();

  // BuildEntryExitWiringTestDAG emplacement order: [A, B, C, Entry, Exit]
  const ScheduleNode *a = &graph->Nodes()[0];
  const ScheduleNode *b = &graph->Nodes()[1];
  const ScheduleNode *c = &graph->Nodes()[2];
  const ScheduleNode *entry = graph->GetEntryNode();
  const ScheduleNode *exit = graph->GetExitNode();

  // What wiring connected the entry and exit to.
  std::set<const ScheduleNode *> entry_successors;
  for (const ScheduleEdge &edge : entry->Successors()) {
    entry_successors.insert(edge.node_);
  }
  std::set<const ScheduleNode *> exit_predecessors;
  for (const ScheduleEdge &edge : exit->Predecessors()) {
    exit_predecessors.insert(edge.node_);
  }

  // Exactly the expected edges: A and B are roots, A and C are leaves.
  int mismatches = 0;
  if (entry_successors != std::set<const ScheduleNode *>{a, b}) {
    llvm::outs() << "    entry's successors are not exactly A and B\n";
    ++mismatches;
  }
  if (exit_predecessors != std::set<const ScheduleNode *>{a, c}) {
    llvm::outs() << "    exit's predecessors are not exactly A and C\n";
    ++mismatches;
  }

  // Runs the single-source/single-sink check twice, ignoring weak edges
  // and then counting them. It stops with a fatal error instead of
  // returning if either fails, so getting past it is part of the pass.
  graph->ValidateAndComputeTopologicalOrder();

  llvm::outs() << "  Entry/exit wiring ignores weak edges: "
               << (mismatches == 0 ? "PASS" : "FAIL") << "\n";
}

// Exercises graph algorithms on a synthetic test DAG with known structure.
// Delegates each algorithm to a helper in this anonymous namespace.
void RunTestDAGShakedown(const MachineFunction &mf) {
  auto test_graph = ScheduleGraph::BuildTestDAG(&mf);
  test_graph->ValidateAndComputeTopologicalOrder();

  llvm::outs() << "  Test DAG topo order:";
  for (ScheduleNode *node : test_graph->GetTopoOrder()) {
    llvm::outs() << " " << node->ToString();
  }
  llvm::outs() << "\n";

  CheckTransitiveReduction(*test_graph);
  CheckWeakEdgesIgnoredByReachability();
  CheckEntryExitWiringIgnoresWeakEdges();
  CheckDominatorTree(*test_graph);
  CheckCriticalPath(*test_graph);
  CheckCriticalPathFromEntry(*test_graph);
  CheckSetMaxAcceptableScheduleLength(*test_graph);
  CheckMaxScheduleCycleHeap(*test_graph);
  CheckMinScheduleCycle(*test_graph);

  // Cycle detection verified: BuildTestDAGWithCycle() +
  // ValidateAndComputeTopologicalOrder() fires report_fatal_error
  // with graph ToString. Uncomment to re-test:
  // auto cyclic = ScheduleGraph::BuildTestDAGWithCycle();
  // cyclic->ValidateAndComputeTopologicalOrder();
}

// Phase 1 of subgraph formation: exercises IsSubgraphSplitter, the
// retained reachability matrix on ScheduleGraph, and the GetIDom
// node-pointer overload on DominatorTree. Uses BuildTestDAG, whose
// edges/latencies are known statically:
//   A→H=1  A→C=2  A→D=3
//   C→D=1  C→E=4
//   D→F=2  E→F=1
//   H→G=5  F→G=2
//
// Splitter status (max outgoing latency-edge per node):
//   A=3, C=4, D=2, E=1, F=2, G=0 (no outgoing), H=5
// Predicate fires iff max > threshold:
//   threshold=4 → only H is a splitter.
//   threshold=3 → C and H.
//   threshold=2 → A, C, H.
//
// Reachability (reflexive + transitive closure of the directed graph):
//   A reaches everyone (A,C,D,E,F,G,H).
//   C reaches C,D,E,F,G.
//   D reaches D,F,G.
//   E reaches E,F,G.
//   F reaches F,G.
//   G reaches only G.
//   H reaches H,G.
void RunSubgraphFormationPhase1Shakedown() {
  llvm::outs() << "  RunSubgraphFormationPhase1Shakedown:\n";
  auto graph = ScheduleGraph::BuildTestDAG();
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeTransitiveReductionAndReachability();
  graph->ComputeDominatorTree();

  // BuildTestDAG emplacement order: [A, C, D, E, F, G, H]
  ScheduleNode *a = &graph->Nodes()[0];
  ScheduleNode *c = &graph->Nodes()[1];
  ScheduleNode *d = &graph->Nodes()[2];
  ScheduleNode *e = &graph->Nodes()[3];
  ScheduleNode *f = &graph->Nodes()[4];
  ScheduleNode *g = &graph->Nodes()[5];
  ScheduleNode *h = &graph->Nodes()[6];

  // 1) IsSubgraphSplitter at three thresholds.
  struct SplitterCase {
    int threshold;
    // Bits in node order [A, C, D, E, F, G, H].
    bool expected[7];
  };
  const SplitterCase splitter_cases[] = {
      {4, {false, false, false, false, false, false, true}},
      {3, {false, true,  false, false, false, false, true}},
      {2, {true,  true,  false, false, false, false, true}},
  };
  ScheduleNode *nodes[] = {a, c, d, e, f, g, h};
  const char *names[] = {"A", "C", "D", "E", "F", "G", "H"};
  for (const SplitterCase &sc : splitter_cases) {
    int mismatches = 0;
    llvm::outs() << "    Splitter status (threshold=" << sc.threshold << "):";
    for (int i = 0; i < 7; ++i) {
      bool got = IsSubgraphSplitter(nodes[i], sc.threshold);
      llvm::outs() << " " << names[i] << "=" << (got ? "T" : "F");
      if (got != sc.expected[i]) {
        ++mismatches;
      }
    }
    llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");
  }

  // 2) IsReachableInDag for one row per source — every node tested as
  // target. The reachability matrix is reflexive + transitive over
  // the directed graph (computed and retained inside
  // ComputeTransitiveReductionAndReachability).
  struct ReachCase {
    ScheduleNode *from;
    const char *from_name;
    // Expected reachability to [A, C, D, E, F, G, H] in that order.
    bool expected[7];
  };
  const ReachCase reach_cases[] = {
      {a, "A", {true,  true,  true,  true,  true,  true,  true }},
      {c, "C", {false, true,  true,  true,  true,  true,  false}},
      {d, "D", {false, false, true,  false, true,  true,  false}},
      {e, "E", {false, false, false, true,  true,  true,  false}},
      {f, "F", {false, false, false, false, true,  true,  false}},
      {g, "G", {false, false, false, false, false, true,  false}},
      {h, "H", {false, false, false, false, false, true,  true }},
  };
  for (const ReachCase &rc : reach_cases) {
    int mismatches = 0;
    llvm::outs() << "    Reachable from " << rc.from_name << ":";
    for (int i = 0; i < 7; ++i) {
      bool got = graph->IsReachableInDag(rc.from, nodes[i]);
      if (got) {
        llvm::outs() << " " << names[i];
      }
      if (got != rc.expected[i]) {
        ++mismatches;
      }
    }
    llvm::outs() << (mismatches == 0 ? "  PASS\n" : "  FAIL\n");
  }

  // 3) GetIDom node-pointer overload agrees with the topo-index form
  // for every node.
  const DominatorTree &dom = graph->GetDominatorTree();
  int dom_mismatches = 0;
  for (int i = 0; i < 7; ++i) {
    int by_node = dom.GetIDom(nodes[i]);
    int by_idx = dom.GetIDomByTopoIndex(nodes[i]->GetTopoIndex());
    if (by_node != by_idx) {
      ++dom_mismatches;
    }
  }
  llvm::outs() << "    DominatorTree::GetIDom(node) matches "
               << "GetIDomByTopoIndex(): "
               << (dom_mismatches == 0 ? "PASS\n" : "FAIL\n");

  // 4) Reachability cache lifecycle: a graph mutation
  // (InsertSubgraphProxies) routes through InvalidateDerivedData,
  // which must clear the matrix. Re-running ComputeTransitiveReductionAndReachability
  // must repopulate it.
  bool initially_present = graph->HasReachability();
  llvm::outs() << "    HasReachability after build: "
               << (initially_present ? "PASS\n" : "FAIL\n");

  // Add one trivial subgraph to force invalidation (any AddEdge call
  // would also work, but InsertSubgraphProxies is the realistic
  // mutation here).
  std::vector<std::unique_ptr<SubgraphInfo>> infos;
  std::vector<ScheduleNode *> members = {c, d, e, f};
  infos.push_back(std::make_unique<SubgraphInfo>(members, "S"));
  graph->InsertSubgraphProxies(std::move(infos));
  bool cleared = !graph->HasReachability();
  llvm::outs() << "    HasReachability cleared after mutation: "
               << (cleared ? "PASS\n" : "FAIL\n");

  graph->ComputeTransitiveReductionAndReachability();
  bool repopulated = graph->HasReachability();
  llvm::outs() << "    HasReachability repopulated after recompute: "
               << (repopulated ? "PASS\n" : "FAIL\n");
}

// Phase 2 of subgraph formation: exercises SubgraphFormationTree on
// BuildTestDAG. Uses the dom tree dumped by RunTestDAGShakedown:
//   A is the root.
//     A's children: H, C, G.
//     C's children: D, E, F.
//   (idom mapping: H,C,G→A; D,E,F→C; A→ROOT.)
//
// At splitter threshold 4, only H is a splitter (max outgoing edge
// H→G=5; every other max ≤ 4). So:
//   - subtree_node_count: A=7, C=4, others=1
//   - subtree_splitter_count: A=1, H=1, others=0
//
// IsInSubtreeOf semantics tested across ancestor / sibling / self
// triples — cheaper than re-deriving expected dfs_pre/dfs_post,
// which depend on Kahn's FIFO order.
//
// RecordEmission test:
//   - Mark E. Then E.emitted, C.descendants_emitted,
//     A.descendants_emitted; D / F / H / G untouched.
//   - Re-mark E (idempotency). EmitPoints unchanged.
//   - Mark D. D.emitted, A.descendants_emitted (already true, walk
//     stops). EmitPoints == [E, D] (insertion order).
void RunSubgraphFormationPhase2Shakedown() {
  llvm::outs() << "  RunSubgraphFormationPhase2Shakedown:\n";
  auto graph = ScheduleGraph::BuildTestDAG();
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeTransitiveReductionAndReachability();
  graph->ComputeDominatorTree();

  // Build with threshold 4 → only H is a splitter.
  auto is_splitter = [](const ScheduleNode *n) {
    return IsSubgraphSplitter(n, /*latency_threshold=*/4);
  };
  SubgraphFormationTree tree =
      SubgraphFormationTree::BuildFromDominatorTree(
          *graph, graph->GetDominatorTree(), is_splitter);

  // BuildTestDAG emplaces in order [A, C, D, E, F, G, H].
  ScheduleNode *a = &graph->Nodes()[0];
  ScheduleNode *c = &graph->Nodes()[1];
  ScheduleNode *d = &graph->Nodes()[2];
  ScheduleNode *e = &graph->Nodes()[3];
  ScheduleNode *f = &graph->Nodes()[4];
  ScheduleNode *g = &graph->Nodes()[5];
  ScheduleNode *h = &graph->Nodes()[6];

  SubgraphFormationTreeNode *tA = tree.GetNode(a);
  SubgraphFormationTreeNode *tC = tree.GetNode(c);
  SubgraphFormationTreeNode *tD = tree.GetNode(d);
  SubgraphFormationTreeNode *tE = tree.GetNode(e);
  SubgraphFormationTreeNode *tF = tree.GetNode(f);
  SubgraphFormationTreeNode *tG = tree.GetNode(g);
  SubgraphFormationTreeNode *tH = tree.GetNode(h);

  // 1) Tree shape: parent and child counts.
  bool root_ok = tree.Root() == tA && tA->parent == nullptr;
  llvm::outs() << "    Root is A with no parent: "
               << (root_ok ? "PASS\n" : "FAIL\n");
  bool a_kids = static_cast<int>(tA->children.size()) == 3;
  bool c_kids = static_cast<int>(tC->children.size()) == 3;
  bool h_kids = tH->children.empty() && tD->children.empty() &&
                tE->children.empty() && tF->children.empty() &&
                tG->children.empty();
  llvm::outs() << "    Children counts (A=3 C=3 leaves=0): "
               << (a_kids && c_kids && h_kids ? "PASS\n" : "FAIL\n");

  bool parents_ok = tH->parent == tA && tC->parent == tA &&
                    tG->parent == tA && tD->parent == tC &&
                    tE->parent == tC && tF->parent == tC;
  llvm::outs() << "    Parent links match dom tree: "
               << (parents_ok ? "PASS\n" : "FAIL\n");

  // 2) Subtree counts.
  bool counts_ok =
      tA->subtree_node_count == 7 && tA->subtree_splitter_count == 1 &&
      tC->subtree_node_count == 4 && tC->subtree_splitter_count == 0 &&
      tH->subtree_node_count == 1 && tH->subtree_splitter_count == 1 &&
      tD->subtree_node_count == 1 && tD->subtree_splitter_count == 0 &&
      tE->subtree_node_count == 1 && tE->subtree_splitter_count == 0 &&
      tF->subtree_node_count == 1 && tF->subtree_splitter_count == 0 &&
      tG->subtree_node_count == 1 && tG->subtree_splitter_count == 0;
  llvm::outs() << "    Subtree counts: "
               << (counts_ok ? "PASS\n" : "FAIL\n");

  // 3) is_splitter cached on tree nodes.
  bool splitter_cached_ok = !tA->is_splitter && !tC->is_splitter &&
                            !tD->is_splitter && !tE->is_splitter &&
                            !tF->is_splitter && !tG->is_splitter &&
                            tH->is_splitter;
  llvm::outs() << "    is_splitter cached on tree nodes (only H): "
               << (splitter_cached_ok ? "PASS\n" : "FAIL\n");

  // 4) IsInSubtreeOf semantics. Self-inclusive, transitive, asymmetric.
  bool subtree_ok =
      // Self.
      SubgraphFormationTree::IsInSubtreeOf(tA, tA) &&
      SubgraphFormationTree::IsInSubtreeOf(tE, tE) &&
      // Direct child.
      SubgraphFormationTree::IsInSubtreeOf(tH, tA) &&
      SubgraphFormationTree::IsInSubtreeOf(tE, tC) &&
      // Grandchild.
      SubgraphFormationTree::IsInSubtreeOf(tD, tA) &&
      SubgraphFormationTree::IsInSubtreeOf(tF, tA) &&
      // Siblings — neither contains the other.
      !SubgraphFormationTree::IsInSubtreeOf(tH, tC) &&
      !SubgraphFormationTree::IsInSubtreeOf(tC, tH) &&
      !SubgraphFormationTree::IsInSubtreeOf(tD, tE) &&
      !SubgraphFormationTree::IsInSubtreeOf(tE, tD) &&
      // Descendant->ancestor: false (ancestor is not in descendant's
      // subtree).
      !SubgraphFormationTree::IsInSubtreeOf(tA, tE) &&
      !SubgraphFormationTree::IsInSubtreeOf(tC, tE);
  llvm::outs() << "    IsInSubtreeOf semantics: "
               << (subtree_ok ? "PASS\n" : "FAIL\n");

  // 5) RecordEmission propagation + EmitPoints idempotency.
  tree.RecordEmission(tE);
  bool after_e_ok = tE->emitted && !tE->descendants_emitted &&
                    !tC->emitted && tC->descendants_emitted &&
                    !tA->emitted && tA->descendants_emitted &&
                    !tD->emitted && !tD->descendants_emitted &&
                    !tH->emitted && !tH->descendants_emitted &&
                    !tF->emitted && !tF->descendants_emitted &&
                    !tG->emitted && !tG->descendants_emitted &&
                    tree.EmitPoints().size() == 1 &&
                    tree.EmitPoints()[0] == tE;
  llvm::outs() << "    RecordEmission(E): flags + EmitPoints: "
               << (after_e_ok ? "PASS\n" : "FAIL\n");

  // Re-emit — must be a no-op.
  tree.RecordEmission(tE);
  bool idempotent_ok = tree.EmitPoints().size() == 1;
  llvm::outs() << "    RecordEmission idempotent: "
               << (idempotent_ok ? "PASS\n" : "FAIL\n");

  // Emit a sibling (D). A.descendants_emitted is already set so the
  // parent walk should short-circuit at A.
  tree.RecordEmission(tD);
  bool after_d_ok = tD->emitted &&
                    tree.EmitPoints().size() == 2 &&
                    tree.EmitPoints()[0] == tE &&
                    tree.EmitPoints()[1] == tD;
  llvm::outs() << "    RecordEmission(D): EmitPoints == [E, D]: "
               << (after_d_ok ? "PASS\n" : "FAIL\n");
}

// Helper: build a fresh dom tree + formation tree on BuildTestDAG at
// the given splitter threshold. Returns the graph (kept alive by the
// caller) and the tree, plus pointers to the seven named nodes A, C,
// D, E, F, G, H. Each Phase 3 sub-test wants a clean tree so the
// per-pass guards see no leftover state from a previous test.
struct TestDAGFormationTree {
  std::unique_ptr<ScheduleGraph> graph;
  SubgraphFormationTree tree;
  ScheduleNode *a;
  ScheduleNode *c;
  ScheduleNode *d;
  ScheduleNode *e;
  ScheduleNode *f;
  ScheduleNode *g;
  ScheduleNode *h;
};

TestDAGFormationTree BuildTestDAGFormationTree(int latency_threshold) {
  TestDAGFormationTree out;
  out.graph = ScheduleGraph::BuildTestDAG();
  out.graph->ValidateAndComputeTopologicalOrder();
  out.graph->ComputeTransitiveReductionAndReachability();
  out.graph->ComputeDominatorTree();
  auto is_splitter = [latency_threshold](const ScheduleNode *n) {
    return IsSubgraphSplitter(n, latency_threshold);
  };
  out.tree = SubgraphFormationTree::BuildFromDominatorTree(
      *out.graph, out.graph->GetDominatorTree(), is_splitter);
  // BuildTestDAG emplaces in order [A, C, D, E, F, G, H].
  out.a = &out.graph->Nodes()[0];
  out.c = &out.graph->Nodes()[1];
  out.d = &out.graph->Nodes()[2];
  out.e = &out.graph->Nodes()[3];
  out.f = &out.graph->Nodes()[4];
  out.g = &out.graph->Nodes()[5];
  out.h = &out.graph->Nodes()[6];
  return out;
}

// Phase 3: per-decision-rule passes on BuildTestDAG.
//
// Dom tree (verified by RunTestDAGShakedown's dump):
//   A → {H, C, G};   C → {D, E, F};   leaves H, D, E, F, G.
//
// Splitter status by latency threshold (max outgoing edge per node:
// A=3, C=4, D=2, E=1, F=2, G=0, H=5):
//   - threshold=4 → only H is a splitter.
//   - threshold=1 → A, C, D, F, H are splitters; E (max=1), G (max=0)
//     are not.
//
// At threshold=4:
//   subtree_node_count:     A=7, C=4, others=1
//   subtree_splitter_count: A=1, H=1, others=0
// At threshold=1:
//   subtree_splitter_count: A=5, C=3 (C, D, F), H=1, D=1, F=1,
//                           E=0, G=0
//
// Test outcomes (each assertion gets a fresh tree):
//   1. BottomUpSingleSplitterPass @ thr=4 → emit A only.
//      H has the splitter but its subtree_node_count==1, so we
//      ascend; A is the only qualifying ancestor.
//   2. TopDownSingleSplitterPass @ thr=4 → emit A only.
//      A is the highest qualifying node (rule fires immediately).
//   3. MultiSplitterRescuePass @ thr=1 → emit C only. Picked because
//      it exercises the descendant-emit guard meaningfully: C has
//      subtree_splitter_count==3 > 1 AND
//      subtree_node_count==4 > subtree_splitter_count==3 (E is the
//      bubble-filler material), so C qualifies first in post-order;
//      A inherits descendants_emitted from C and skips. With thr=0,
//      A would emit instead and the walk would terminate before
//      exercising any deeper rescue.
//   4. LargeSplitterFreeRescuePass @ thr=4, size=3 → emit C only.
//      C is splitter-free with subtree_node_count==4 > 3. (Note: A
//      has 1 splitter so it does NOT qualify here.)
//   5. LargeSplitterFreeRescuePass @ thr=4, size=4 → no emissions.
//      C's subtree_node_count==4 not > 4.
//   6. SiblingRescuePass @ thr=4, min_size=0, after manual
//      RecordEmission(C) → cascading trigger at A; H and G qualify
//      (clean siblings, subtree_node_count==1 > 0). Final EmitPoints
//      == [C, H, G] (insertion order).
//   7. Cross-pass composition: BottomUp @ thr=4 then TopDown @ thr=4
//      → second pass emits nothing (everything either emitted or
//      descendants_emitted).
void RunSubgraphFormationPhase3Shakedown() {
  llvm::outs() << "  RunSubgraphFormationPhase3Shakedown:\n";

  // 1. BottomUpSingleSplitterPass @ threshold=4.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    BottomUpSingleSplitterPass(t.tree);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.size() == 1 && pts[0]->schedule_node == t.a;
    llvm::outs() << "    BottomUpSingleSplitterPass @ thr=4 → emit A: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 2. TopDownSingleSplitterPass @ threshold=4.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    TopDownSingleSplitterPass(t.tree);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.size() == 1 && pts[0]->schedule_node == t.a;
    llvm::outs() << "    TopDownSingleSplitterPass @ thr=4 → emit A: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 3. MultiSplitterRescuePass @ threshold=1 → emit C (not A).
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/1);
    MultiSplitterRescuePass(t.tree);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.size() == 1 && pts[0]->schedule_node == t.c;
    llvm::outs() << "    MultiSplitterRescuePass @ thr=1 → emit C: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 4. LargeSplitterFreeRescuePass @ thr=4, size=3 → emit C.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    LargeSplitterFreeRescuePass(t.tree, /*size_threshold=*/3);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.size() == 1 && pts[0]->schedule_node == t.c;
    llvm::outs() << "    LargeSplitterFreeRescuePass size=3 → emit C: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 5. LargeSplitterFreeRescuePass @ thr=4, size=4 → no emissions.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    LargeSplitterFreeRescuePass(t.tree, /*size_threshold=*/4);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.empty();
    llvm::outs() << "    LargeSplitterFreeRescuePass size=4 → no emit: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 6. SiblingRescuePass @ thr=4, min_size=0, after pre-emitting C.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    t.tree.RecordEmission(t.tree.GetNode(t.c));
    SiblingRescuePass(t.tree, /*min_size=*/0);
    auto pts = t.tree.EmitPoints();
    bool ok = pts.size() == 3 && pts[0]->schedule_node == t.c &&
              pts[1]->schedule_node == t.h && pts[2]->schedule_node == t.g;
    llvm::outs() << "    SiblingRescuePass after pre-emit C "
                    "→ EmitPoints == [C, H, G]: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // 7. Cross-pass composition: BottomUp then TopDown — second is no-op.
  {
    auto t = BuildTestDAGFormationTree(/*latency_threshold=*/4);
    BottomUpSingleSplitterPass(t.tree);
    int after_bottom_up = t.tree.EmitPoints().size();
    TopDownSingleSplitterPass(t.tree);
    int after_top_down = t.tree.EmitPoints().size();
    bool ok = after_bottom_up == 1 && after_top_down == 1;
    llvm::outs() << "    BottomUp then TopDown: TopDown is no-op: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }
}

// Helper: members of a SubgraphInfo as a sorted vector of debug
// names — makes set-equality comparisons readable in PASS / FAIL
// messages without depending on the order BuildSubgraphInfos
// discovered them.
std::vector<std::string> SortedMemberNames(const SubgraphInfo &info) {
  std::vector<std::string> out;
  out.reserve(info.members.size());
  for (ScheduleNode *m : info.members) {
    out.push_back(m->GetDebugName().str());
  }
  std::sort(out.begin(), out.end());
  return out;
}

// Phase 4: pipelines + BuildSubgraphInfos on the §8 worked-example
// DAG (BuildSubgraphFormationTestDAG). The DAG is designed so the
// single-splitter passes diverge meaningfully — BottomUp picks the
// deepest qualifying subtree (S, with 4 nodes), TopDown picks the
// highest (A, with all 10) — and so the partition policies produce
// different group counts.
//
// Expected outputs (member sets — order doesn't matter, but the
// per-emit-point order from BuildSubgraphInfos is deterministic):
//
// BottomUpDefault → 1 SubgraphInfo:
//   subgraph_0 = {D, E, F}
//   (Emit point S; split puts {D,E,F} in descendants_or_other;
//    ancestors_of_splitter is empty since S is the dom-root of
//    its own subtree.)
//
// TopDownAggressive default policy → 2 SubgraphInfos:
//   subgraph_0 = {A, P, Q}                           (ancestors)
//   subgraph_1 = {P2, Q2, D, E, F, Exit}             (descendants_or_other)
//
// TopDownAggressive alternate (kSplitDescendantsAndIndependents) → 3:
//   subgraph_0 = {A, P, Q}                           (ancestors)
//   subgraph_1 = {D, E, F, Exit}                     (descendants_of_splitter)
//   subgraph_2 = {P2, Q2}                            (independents)
//
// Singleton suppression check: synthetic emit point on a 1-node
// subtree (any leaf) routed through BuildSubgraphInfos must produce
// no SubgraphInfo (size-2 minimum filter).
void RunSubgraphFormationPhase4Shakedown() {
  llvm::outs() << "  RunSubgraphFormationPhase4Shakedown:\n";

  auto run_pipeline =
      [](const SubgraphFormationPolicy &policy)
      -> std::vector<std::unique_ptr<SubgraphInfo>> {
    auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG();
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeTransitiveReductionAndReachability();
    graph->ComputeDominatorTree();
    auto is_splitter = [&policy](const ScheduleNode *n) {
      return IsSubgraphSplitter(n, policy.latency_threshold);
    };
    SubgraphFormationTree tree =
        SubgraphFormationTree::BuildFromDominatorTree(
            *graph, graph->GetDominatorTree(), is_splitter);
    for (auto &pass : policy.pipeline.passes) {
      pass(tree);
    }
    return BuildSubgraphInfos(tree.EmitPoints(), *graph,
                              policy.splitter_partition);
  };

  auto check_subgraphs =
      [](StringRef label,
         ArrayRef<std::unique_ptr<SubgraphInfo>> got,
         ArrayRef<std::vector<std::string>> expected) {
    bool ok = got.size() == expected.size();
    if (ok) {
      for (int i = 0, n = got.size(); i < n; ++i) {
        if (SortedMemberNames(*got[i]) != expected[i]) {
          ok = false;
        }
      }
    }
    llvm::outs() << "    " << label << ": got " << got.size()
                 << " subgraph(s)";
    if (!ok) {
      llvm::outs() << " — members:";
      for (const auto &info : got) {
        llvm::outs() << " {";
        bool first = true;
        for (const std::string &n : SortedMemberNames(*info)) {
          if (!first) {
            llvm::outs() << ",";
          }
          llvm::outs() << n;
          first = false;
        }
        llvm::outs() << "}";
      }
    }
    llvm::outs() << (ok ? "  PASS\n" : "  FAIL\n");
  };

  // 1) BottomUpDefault → {D, E, F}
  {
    auto policy = SubgraphFormationPolicy::BottomUpDefault();
    auto infos = run_pipeline(policy);
    std::vector<std::vector<std::string>> expected = {{"D", "E", "F"}};
    check_subgraphs("BottomUpDefault", infos, expected);
  }

  // 2) TopDownAggressive default policy.
  {
    auto policy = SubgraphFormationPolicy::TopDownAggressive();
    auto infos = run_pipeline(policy);
    std::vector<std::vector<std::string>> expected = {
        {"A", "P", "Q"},
        {"D", "E", "Exit", "F", "P2", "Q2"},
    };
    check_subgraphs("TopDownAggressive bundle", infos, expected);
  }

  // 3) TopDownAggressive split policy.
  {
    auto policy = SubgraphFormationPolicy::TopDownAggressive();
    policy.splitter_partition =
        SplitterPartitionPolicy::kSplitDescendantsAndIndependents;
    auto infos = run_pipeline(policy);
    std::vector<std::vector<std::string>> expected = {
        {"A", "P", "Q"},
        {"D", "E", "Exit", "F"},
        {"P2", "Q2"},
    };
    check_subgraphs("TopDownAggressive split", infos, expected);
  }

  // 4) Singleton suppression: hand-craft an emit point on a leaf
  //    (subtree_node_count==1) and verify BuildSubgraphInfos drops it.
  {
    auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG();
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeTransitiveReductionAndReachability();
    graph->ComputeDominatorTree();
    auto is_splitter = [](const ScheduleNode *n) {
      return IsSubgraphSplitter(n, /*latency_threshold=*/32);
    };
    SubgraphFormationTree tree =
        SubgraphFormationTree::BuildFromDominatorTree(
            *graph, graph->GetDominatorTree(), is_splitter);
    // P2 is a leaf with subtree_node_count==1, no splitter — falls
    // into the "0 splitters" arm of BuildSubgraphInfos and gets
    // dropped by the size-2 floor.
    SubgraphFormationTreeNode *p2 = tree.GetNode(&graph->Nodes()[3]);
    tree.RecordEmission(p2);
    auto infos =
        BuildSubgraphInfos(tree.EmitPoints(), *graph,
                           SplitterPartitionPolicy::
                               kBundleDescendantsAndIndependents);
    bool ok = infos.empty();
    llvm::outs() << "    Singleton emit point suppressed: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }
}

// Phase 5 part 1: deterministic end-to-end check of FormSubgraphs
// on the §8 worked-example DAG. Verifies the full driver wiring —
// analyses run, pipeline picks the right emit point, materializer
// produces the right SubgraphInfo, InsertSubgraphProxies attaches
// proxies, and the post-mutation re-derive populates topo + cp.
//
// Expected output: BottomUpDefault → exactly one subgraph with
// members {D, E, F} (the §8 BottomUp result). Graph grows by 2
// nodes (start + end proxy).
void RunSubgraphFormationPhase5Shakedown() {
  llvm::outs() << "  RunSubgraphFormationPhase5Shakedown:\n";
  auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG();
  int num_real_nodes_before = graph->Size();
  auto policy = SubgraphFormationPolicy::BottomUpDefault();
  FormSubgraphs(*graph, policy);

  // Locate the start proxies and pull their SubgraphInfos so we
  // can assert on actual member contents — the driver wiring is
  // what's being verified here, so going through ToString /
  // GetSubgraphInfo proves the proxies hold real data.
  std::vector<SubgraphInfo *> start_infos;
  int got_ends = 0;
  for (ScheduleNode &n : graph->Nodes()) {
    if (n.IsSubgraphStartProxy()) {
      start_infos.push_back(n.GetSubgraphInfo());
    }
    if (n.IsSubgraphEndProxy()) {
      ++got_ends;
    }
  }

  // Single subgraph {D, E, F} expected.
  std::vector<std::vector<std::string>> expected_member_sets = {
      {"D", "E", "F"},
  };
  bool counts_ok =
      static_cast<int>(start_infos.size()) ==
          static_cast<int>(expected_member_sets.size()) &&
      got_ends == static_cast<int>(start_infos.size());
  bool members_ok = counts_ok;
  if (counts_ok) {
    for (size_t i = 0; i < start_infos.size(); ++i) {
      if (SortedMemberNames(*start_infos[i]) != expected_member_sets[i]) {
        members_ok = false;
      }
    }
  }
  bool size_ok = graph->Size() ==
                 num_real_nodes_before + 2 * static_cast<int>(start_infos.size());
  bool topo_ok = graph->IsTopoSorted();
  bool cp_ok = graph->HasCriticalPathFromExit();
  bool ok = counts_ok && members_ok && size_ok && topo_ok && cp_ok;
  llvm::outs() << "    §8 DAG: starts=" << start_infos.size()
               << " ends=" << got_ends
               << " members=" << (members_ok ? "match" : "MISMATCH");
  if (!members_ok) {
    llvm::outs() << " got:";
    for (SubgraphInfo *info : start_infos) {
      llvm::outs() << " {";
      bool first = true;
      for (const std::string &n : SortedMemberNames(*info)) {
        if (!first) {
          llvm::outs() << ",";
        }
        llvm::outs() << n;
        first = false;
      }
      llvm::outs() << "}";
    }
  }
  llvm::outs() << " size=" << num_real_nodes_before << "→" << graph->Size()
               << " topo=" << (topo_ok ? "y" : "n")
               << " cp=" << (cp_ok ? "y" : "n")
               << "  " << (ok ? "PASS\n" : "FAIL\n");
}

// Umbrella for all SubgraphFormation shakedowns that don't need a
// real region. Phases 1–5 are independent and can run in any order;
// grouping them keeps RunAllShakedowns's body short.
void RunAllSubgraphFormationShakedowns() {
  RunSubgraphFormationPhase1Shakedown();
  RunSubgraphFormationPhase2Shakedown();
  RunSubgraphFormationPhase3Shakedown();
  RunSubgraphFormationPhase4Shakedown();
  RunSubgraphFormationPhase5Shakedown();
}

// Phase 5 part 2: smoke test on a real region's graph. Real DAGs
// vary by codegen — we can't assert specific subgraph contents, just
// that FormSubgraphs runs to completion and leaves the graph
// internally consistent (proxy counts match: 1 start + 1 end per
// emitted subgraph; size grew by exactly 2 * subgraphs_added; topo
// and cp are populated).
void RunFormSubgraphsRealRegionSmokeTest(ScheduleGraph &graph) {
  llvm::outs() << "  RunFormSubgraphsRealRegionSmokeTest:\n";
  int num_real_nodes_before = graph.Size();
  int starts_before = 0, ends_before = 0;
  for (const ScheduleNode &n : graph.Nodes()) {
    if (n.IsSubgraphStartProxy()) {
      ++starts_before;
    }
    if (n.IsSubgraphEndProxy()) {
      ++ends_before;
    }
  }
  auto policy = SubgraphFormationPolicy::BottomUpDefault();
  FormSubgraphs(graph, policy);

  int got_starts = 0, got_ends = 0;
  for (const ScheduleNode &n : graph.Nodes()) {
    if (n.IsSubgraphStartProxy()) {
      ++got_starts;
    }
    if (n.IsSubgraphEndProxy()) {
      ++got_ends;
    }
  }
  int subgraphs_added = got_starts - starts_before;
  bool counts_match = (got_ends - ends_before) == subgraphs_added;
  bool size_match = graph.Size() ==
                    num_real_nodes_before + 2 * subgraphs_added;
  bool topo_ok = graph.IsTopoSorted();
  bool cp_ok = graph.HasCriticalPathFromExit();
  bool ok = counts_match && size_match && topo_ok && cp_ok;
  llvm::outs() << "    Real region: N=" << num_real_nodes_before
               << " formed=" << subgraphs_added
               << " new_size=" << graph.Size()
               << " topo=" << (topo_ok ? "y" : "n")
               << " cp=" << (cp_ok ? "y" : "n")
               << "  " << (ok ? "PASS\n" : "FAIL\n");
}

// Helper: check edge set against expected, with kind kSubgraphOrderEdge.
// Uses set comparison + NumX() == set.size() to catch both missing /
// extra targets and duplicate edges to the same target.
bool CheckEdgeSet(ArrayRef<ScheduleEdge> edges, int num_edges,
                  const std::set<ScheduleNode *> &expected) {
  std::set<ScheduleNode *> actual;
  bool kinds_ok = true;
  for (const ScheduleEdge &edge : edges) {
    if (edge.kind_ != ScheduleEdge::kSubgraphOrderEdge) {
      kinds_ok = false;
    }
    actual.insert(edge.node_);
  }
  return kinds_ok && actual == expected &&
         num_edges == static_cast<int>(expected.size());
}

// Exercises ScheduleGraph::InsertSubgraphProxies on BuildTestDAG.
// BuildTestDAG layout (7 nodes, indexed in emplacement order):
//   0=A, 1=C, 2=D, 3=E, 4=F, 5=G, 6=H
// Edges: A→H, A→C, A→D, C→D, C→E, D→F, E→F, H→G, F→G.
//
// Subgraph S = {C, D, E, F}. Walking members' edges:
//   - Predecessors of members not in S: A (via A→C, A→D).
//   - Successors of members not in S: G (via F→G).
// Expect: ext_predecessors = [A], ext_successors = [G].
//
// After InsertSubgraphProxies (TWO proxies per subgraph):
//   - graph.Size() == 9 (was 7 + start + end).
//   - graph.NumSchedulingUnits() == 7 (proxies excluded).
//   - Exactly one IsSubgraphStartProxy and one IsSubgraphEndProxy.
//   - Start proxy: parent_subgraph_proxy == nullptr (top-level),
//       GetSubgraphInfo()->debug_name == "S",
//       SubgraphInfo->subgraph_proxy == start,
//       predecessors set == {A}, successors set == {C,D,E,F}.
//   - End proxy: parent_subgraph_proxy == start (lives in subgraph
//       scope), GetSubgraphInfo() returns the same info object,
//       SubgraphInfo->end_proxy == end,
//       predecessors set == {C,D,E,F}, successors set == {G}.
//   - Members C, D, E, F have parent_subgraph_proxy == start.
//   - Non-members A, G, H have null parent_subgraph_proxy.
//   - The member↔proxy edge directions are guaranteed by
//     AddSuccessor's edge-symmetry contract: start's successors
//     == {C,D,E,F} implies each member has start as a predecessor,
//     and end's predecessors == {C,D,E,F} implies each member has
//     end as a successor. No separate per-member edge counts needed.
//   - Topological order is recomputed (cycle-free).
void RunInsertSubgraphProxiesShakedown() {
  auto graph = ScheduleGraph::BuildTestDAG();
  graph->ValidateAndComputeTopologicalOrder();

  // BuildTestDAG emplaces in order [A, C, D, E, F, G, H].
  ScheduleNode *a = &graph->Nodes()[0];
  ScheduleNode *c = &graph->Nodes()[1];
  ScheduleNode *d = &graph->Nodes()[2];
  ScheduleNode *e = &graph->Nodes()[3];
  ScheduleNode *f = &graph->Nodes()[4];
  ScheduleNode *g = &graph->Nodes()[5];
  ScheduleNode *h = &graph->Nodes()[6];

  // Construct the SubgraphInfo. The ctor walks members' edges to
  // populate ext_predecessors / ext_successors.
  SmallVector<ScheduleNode *, 4> members = {c, d, e, f};
  auto info = std::make_unique<SubgraphInfo>(members, "S");

  // ── Verify boundary computation BEFORE insertion ────────────────
  bool boundary_ok = info->ext_predecessors.size() == 1 &&
                     info->ext_predecessors[0] == a &&
                     info->ext_successors.size() == 1 &&
                     info->ext_successors[0] == g;
  llvm::outs() << "  SubgraphInfo boundary: ext_predecessors=["
               << info->ext_predecessors.size() << "] ext_successors=["
               << info->ext_successors.size() << "]  "
               << (boundary_ok ? "PASS" : "FAIL") << "\n";

  // ── Insert ─────────────────────────────────────────────────────
  std::vector<std::unique_ptr<SubgraphInfo>> infos;
  infos.push_back(std::move(info));
  graph->InsertSubgraphProxies(std::move(infos));

  // Locate start and end proxies. There should be exactly one of
  // each.
  ScheduleNode *start = nullptr;
  ScheduleNode *end = nullptr;
  int start_count = 0;
  int end_count = 0;
  for (ScheduleNode &n : graph->Nodes()) {
    if (n.IsSubgraphStartProxy()) {
      ++start_count;
      start = &n;
    }
    if (n.IsSubgraphEndProxy()) {
      ++end_count;
      end = &n;
    }
  }

  // ── Verify post-insertion structure ────────────────────────────
  bool size_ok =
      graph->Size() == 9 && graph->NumSchedulingUnits() == 7;
  llvm::outs() << "  Graph size: total=" << graph->Size()
               << " scheduling_units=" << graph->NumSchedulingUnits()
               << "  " << (size_ok ? "PASS" : "FAIL") << "\n";

  bool counts_ok = start_count == 1 && end_count == 1 &&
                   start != nullptr && end != nullptr;
  llvm::outs() << "  Proxy counts: start=" << start_count
               << " end=" << end_count << "  "
               << (counts_ok ? "PASS" : "FAIL") << "\n";

  bool start_basic_ok =
      counts_ok && start->IsSubgraphStartProxy() &&
      start->GetParentSubgraphProxy() == nullptr &&
      start->GetSubgraphInfo()->debug_name == "S" &&
      start->GetSubgraphInfo()->subgraph_proxy == start;
  llvm::outs() << "  Start proxy: name=\""
               << (start ? start->GetSubgraphInfo()->debug_name : "")
               << "\" parent=" << (start_basic_ok ? "null" : "WRONG")
               << "  " << (start_basic_ok ? "PASS" : "FAIL") << "\n";

  bool end_basic_ok =
      counts_ok && end->IsSubgraphEndProxy() &&
      end->GetParentSubgraphProxy() == start &&
      end->GetSubgraphInfo() == start->GetSubgraphInfo() &&
      end->GetSubgraphInfo()->end_proxy == end;
  llvm::outs() << "  End proxy: parent=start info==start_info  "
               << (end_basic_ok ? "PASS" : "FAIL") << "\n";

  bool member_parents_ok =
      c->GetParentSubgraphProxy() == start &&
      d->GetParentSubgraphProxy() == start &&
      e->GetParentSubgraphProxy() == start &&
      f->GetParentSubgraphProxy() == start;
  bool nonmember_parents_ok =
      a->GetParentSubgraphProxy() == nullptr &&
      g->GetParentSubgraphProxy() == nullptr &&
      h->GetParentSubgraphProxy() == nullptr;
  llvm::outs() << "  parent_subgraph_proxy: members="
               << (member_parents_ok ? "set" : "WRONG")
               << " non-members="
               << (nonmember_parents_ok ? "null" : "WRONG") << "  "
               << ((member_parents_ok && nonmember_parents_ok)
                       ? "PASS"
                       : "FAIL")
               << "\n";

  // Start proxy edges: predecessors == {A}, successors == {C,D,E,F}.
  bool start_preds_ok =
      counts_ok && CheckEdgeSet(start->Predecessors(),
                                start->NumPredecessors(), {a});
  llvm::outs() << "  Start proxy predecessors: count="
               << (start ? start->NumPredecessors() : -1)
               << " expected_set={A}  "
               << (start_preds_ok ? "PASS" : "FAIL") << "\n";
  bool start_succs_ok =
      counts_ok && CheckEdgeSet(start->Successors(),
                                start->NumSuccessors(), {c, d, e, f});
  llvm::outs() << "  Start proxy successors: count="
               << (start ? start->NumSuccessors() : -1)
               << " expected_set={C,D,E,F}  "
               << (start_succs_ok ? "PASS" : "FAIL") << "\n";

  // End proxy edges: predecessors == {C,D,E,F}, successors == {G}.
  bool end_preds_ok =
      counts_ok && CheckEdgeSet(end->Predecessors(),
                                end->NumPredecessors(), {c, d, e, f});
  llvm::outs() << "  End proxy predecessors: count="
               << (end ? end->NumPredecessors() : -1)
               << " expected_set={C,D,E,F}  "
               << (end_preds_ok ? "PASS" : "FAIL") << "\n";
  bool end_succs_ok =
      counts_ok && CheckEdgeSet(end->Successors(),
                                end->NumSuccessors(), {g});
  llvm::outs() << "  End proxy successors: count="
               << (end ? end->NumSuccessors() : -1)
               << " expected_set={G}  "
               << (end_succs_ok ? "PASS" : "FAIL") << "\n";

  // Topological order is recomputed by InsertSubgraphProxies.
  bool topo_ok = graph->IsTopoSorted();
  llvm::outs() << "  Topological order recomputed: "
               << (topo_ok ? "yes" : "no") << "  "
               << (topo_ok ? "PASS" : "FAIL") << "\n";
}

// Demonstrates that wrapping {A, B, C} as a subgraph forces the
// chain to be scheduled contiguously, even when the unconstrained
// scheduler would have interleaved X and Y between A and B/C to
// fill the latency bubbles.
//
// See ScheduleGraph::BuildContiguityTestDAG for the DAG shape and
// the cycle-by-cycle reasoning for the expected lengths (11 cycles
// unclustered, 13 cycles clustered — the 2-cycle delta is the
// bubble that X+Y filled in the unclustered case).
//
// Uses the default topo-asc ready comparator; greedy "pick first
// ready" scheduling. Both checks are PASS/FAIL:
//   1. clustered length > unclustered length  (proves contiguity
//      changed scheduler behavior, not just that the proxy
//      machinery ran).
//   2. A, B, C appear at consecutive positions in the clustered
//      schedule_order (filtering out the proxies — see the
//      ApplyScheduleOrder filter for the same idea in production).
void RunSubgraphContiguityShakedown(const MachineFunction &mf) {
  llvm::outs() << "  Subgraph contiguity shakedown:\n";

  // Greedy schedule helper: runs Schedule(first ready) until done,
  // returns the constructor for length / schedule_order inspection.
  auto greedy_schedule = [](ScheduleGraph &graph) {
    ScheduleConstructor sc(graph);
    int safety = graph.Size() + 1;
    while (!sc.IsDone()) {
      if (--safety < 0) {
        report_fatal_error(
            "contiguity shakedown: greedy loop did not finish in "
            "graph.Size()+1 steps");
      }
      const auto &ready = sc.GetReadyList();
      if (ready.empty()) {
        report_fatal_error(
            "contiguity shakedown: ready list empty before IsDone");
      }
      sc.Schedule(ready.front());
    }
    return sc;
  };

  // ── Unclustered run ────────────────────────────────────────────
  auto unclustered = ScheduleGraph::BuildContiguityTestDAG(&mf);
  unclustered->ValidateAndComputeTopologicalOrder();
  unclustered->ComputeCriticalPaths();
  ScheduleConstructor sc_unclustered = greedy_schedule(*unclustered);
  int unclustered_length = sc_unclustered.GetLengthTracker().GetCurrentCycle();

  // ── Clustered run ──────────────────────────────────────────────
  auto clustered = ScheduleGraph::BuildContiguityTestDAG(&mf);
  clustered->ValidateAndComputeTopologicalOrder();
  // Identify members by their emplacement positions in
  // BuildContiguityTestDAG: [A, X, Y, B, C].
  ScheduleNode *a = &clustered->Nodes()[0];
  ScheduleNode *b = &clustered->Nodes()[3];
  ScheduleNode *c = &clustered->Nodes()[4];
  SmallVector<ScheduleNode *, 4> members = {a, b, c};
  auto info = std::make_unique<SubgraphInfo>(members, "ABC_chain");
  std::vector<std::unique_ptr<SubgraphInfo>> infos;
  infos.push_back(std::move(info));
  clustered->InsertSubgraphProxies(std::move(infos));
  // InsertSubgraphProxies recomputes critical path internally.
  ScheduleConstructor sc_clustered = greedy_schedule(*clustered);
  int clustered_length = sc_clustered.GetLengthTracker().GetCurrentCycle();

  // ── Check 1: clustered length must exceed unclustered length ──
  bool length_ok = clustered_length > unclustered_length;
  llvm::outs() << "    Length: unclustered=" << unclustered_length
               << " clustered=" << clustered_length
               << " (clustered > unclustered required)  "
               << (length_ok ? "PASS" : "FAIL") << "\n";

  // ── Check 2: A, B, C must appear consecutively in the
  //    clustered schedule_order (after filtering out proxies) ────
  ArrayRef<const ScheduleNode *> order = sc_clustered.GetScheduleOrder();
  // Refer to the same A, B, C pointers from the clustered graph.
  ScheduleNode *clustered_a = a;
  ScheduleNode *clustered_b = b;
  ScheduleNode *clustered_c = c;
  int idx_a = -1;
  int idx_b = -1;
  int idx_c = -1;
  int filtered_idx = 0;
  for (const ScheduleNode *n : order) {
    if (n->IsSubgraphProxy()) {
      continue;
    }
    if (n == clustered_a) {
      idx_a = filtered_idx;
    } else if (n == clustered_b) {
      idx_b = filtered_idx;
    } else if (n == clustered_c) {
      idx_c = filtered_idx;
    }
    ++filtered_idx;
  }
  bool consecutive_ok = idx_a >= 0 && idx_b == idx_a + 1 &&
                        idx_c == idx_b + 1;
  llvm::outs() << "    Chain positions in (proxy-filtered) order: "
               << "A=" << idx_a << " B=" << idx_b << " C=" << idx_c
               << " (consecutive required)  "
               << (consecutive_ok ? "PASS" : "FAIL") << "\n";

  if (!length_ok || !consecutive_ok) {
    report_fatal_error("RunSubgraphContiguityShakedown failed");
  }
}

// Verifies ScheduledSetTracker via several scenarios on synthetic
// graphs. Each subtest constructs a fresh graph + ScheduleLengthTracker
// + ScheduledSetTracker and drives Schedule/Unschedule sequences.
//
// BuildTestDAG layout (from BuildTestDAG()'s docstring), 7 nodes:
//   A → H (latency 1), A → C (latency 2), A → D (latency 3),
//   C → D (latency 1), C → E (latency 4),
//   D → F (latency 2), E → F (latency 1),
//   H → G (latency 5), F → G (latency 2)
// Topo order produced by Kahn's: [A, H, C, D, E, F, G].
void RunScheduledSetTrackerShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunScheduledSetTrackerShakedown:\n";

  // --- Empty initial state on BuildTestDAG ---
  {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    ScheduleLengthTracker length_tracker(*graph);
    ScheduledSetTracker scheduled_set_tracker(graph.get(), &length_tracker);
    bool ok = scheduled_set_tracker.GetPrefixSignature() == 0 &&
              scheduled_set_tracker.GetScheduledSet().none() &&
              scheduled_set_tracker.GetFrontier().empty();
    llvm::outs() << "    Empty initial state: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // --- Schedule(A) then Schedule(H): hand-checked frontier+LBs ---
  // After Schedule(A) at cycle 0:
  //   frontier = {H, C, D}
  //   LB(H) = 0 + max(1, A.IssueSlotsConsumed=1) = 1
  //   LB(C) = 0 + max(2, 1)                       = 2
  //   LB(D) = 0 + max(3, 1)                       = 3
  // After Schedule(H) at cycle 1:
  //   frontier = {C, D, G}    (H removed; H→G adds G)
  //   LB(G) = 1 + max(5, 1) = 6 ; LB(C), LB(D) unchanged.
  {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    ArrayRef<ScheduleNode *> topo = graph->GetTopoOrder();
    ScheduleNode *a = topo[0];
    ScheduleNode *h = topo[1];
    ScheduleNode *c = topo[2];
    ScheduleNode *d = topo[3];
    ScheduleNode *g = topo[6];

    ScheduleLengthTracker length_tracker(*graph);
    ScheduledSetTracker scheduled_set_tracker(graph.get(), &length_tracker);

    length_tracker.Schedule(a);
    scheduled_set_tracker.Schedule(a);
    const auto &fr1 = scheduled_set_tracker.GetFrontier();
    bool a_ok = fr1.size() == 3 &&
                fr1.lookup(h->GetTopoIndex()).lower_bound == 1 &&
                fr1.lookup(c->GetTopoIndex()).lower_bound == 2 &&
                fr1.lookup(d->GetTopoIndex()).lower_bound == 3;
    llvm::outs() << "    Schedule(A): frontier {H=1,C=2,D=3}: "
                 << (a_ok ? "PASS\n" : "FAIL\n");

    length_tracker.Schedule(h);
    scheduled_set_tracker.Schedule(h);
    const auto &fr2 = scheduled_set_tracker.GetFrontier();
    bool h_ok = fr2.size() == 3 && fr2.count(h->GetTopoIndex()) == 0 &&
                fr2.lookup(c->GetTopoIndex()).lower_bound == 2 &&
                fr2.lookup(d->GetTopoIndex()).lower_bound == 3 &&
                fr2.lookup(g->GetTopoIndex()).lower_bound == 6;
    llvm::outs() << "    +Schedule(H): frontier {C=2,D=3,G=6}: "
                 << (h_ok ? "PASS\n" : "FAIL\n");
  }

  // --- Round-trip on BuildTestDAG ---
  // Schedule everything in topo order, Unschedule everything in
  // reverse — final state must match empty initial state.
  {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    ScheduleLengthTracker length_tracker(*graph);
    ScheduledSetTracker scheduled_set_tracker(graph.get(), &length_tracker);
    ArrayRef<ScheduleNode *> topo = graph->GetTopoOrder();

    for (ScheduleNode *node : topo) {
      length_tracker.Schedule(node);
      scheduled_set_tracker.Schedule(node);
    }
    for (auto it = topo.rbegin(); it != topo.rend(); ++it) {
      scheduled_set_tracker.Unschedule(*it);
      length_tracker.Unschedule(*it);
    }
    bool ok = scheduled_set_tracker.GetPrefixSignature() == 0 &&
              scheduled_set_tracker.GetScheduledSet().none() &&
              scheduled_set_tracker.GetFrontier().empty();
    llvm::outs() << "    Round-trip on BuildTestDAG: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // --- Order invariance for {A, H, C} ---
  // XOR is commutative, so scheduling {A, H, C} as A→H→C should
  // give the same prefix signature and bitset as A→C→H.
  {
    auto build = [&]() {
      auto g = ScheduleGraph::BuildTestDAG(&mf);
      g->ValidateAndComputeTopologicalOrder();
      g->ComputeCriticalPaths();
      return g;
    };
    auto graph1 = build();
    auto graph2 = build();
    ArrayRef<ScheduleNode *> topo1 = graph1->GetTopoOrder();
    ArrayRef<ScheduleNode *> topo2 = graph2->GetTopoOrder();

    ScheduleLengthTracker lt1(*graph1);
    ScheduledSetTracker sub1(graph1.get(), &lt1);
    lt1.Schedule(topo1[0]); sub1.Schedule(topo1[0]); // A
    lt1.Schedule(topo1[1]); sub1.Schedule(topo1[1]); // H
    lt1.Schedule(topo1[2]); sub1.Schedule(topo1[2]); // C

    ScheduleLengthTracker lt2(*graph2);
    ScheduledSetTracker sub2(graph2.get(), &lt2);
    lt2.Schedule(topo2[0]); sub2.Schedule(topo2[0]); // A
    lt2.Schedule(topo2[2]); sub2.Schedule(topo2[2]); // C
    lt2.Schedule(topo2[1]); sub2.Schedule(topo2[1]); // H

    bool ok =
        sub1.GetPrefixSignature() == sub2.GetPrefixSignature() &&
        sub1.GetScheduledSet() == sub2.GetScheduledSet();
    llvm::outs() << "    Order invariance for {A,H,C}: "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // --- Multi-edge A → H on BuildTestDAG (existing A→H lat=1 plus
  //     a second added A→H lat=4) ---
  // The earlier "recompute overwrites count" bug was multi-edge-
  // specific. With the current "no stored count, always recompute"
  // design that bug class is gone, but exercise the path
  // explicitly: after Schedule(A), LB(H) should be max of the two
  // contributions = max(0+max(1,1), 0+max(4,1)) = 4. After the
  // Schedule(A)/Schedule(H)/Unschedule(H)/Unschedule(A) round-trip,
  // frontier must restore cleanly.
  {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    // Indices in BuildTestDAG emplacement order: A=0, C=1, D=2,
    // E=3, F=4, G=5, H=6.
    ScheduleNode *a = &graph->Nodes()[0];
    ScheduleNode *h = &graph->Nodes()[6];
    graph->AddEdge(a, h, ScheduleEdge::kData, /*latency=*/4);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    ScheduleLengthTracker length_tracker(*graph);
    ScheduledSetTracker scheduled_set_tracker(graph.get(), &length_tracker);

    length_tracker.Schedule(a);
    scheduled_set_tracker.Schedule(a);
    bool lb_after_a =
        scheduled_set_tracker.GetFrontier().lookup(h->GetTopoIndex()).lower_bound == 4;

    length_tracker.Schedule(h);
    scheduled_set_tracker.Schedule(h);
    bool h_gone = scheduled_set_tracker.GetFrontier().count(h->GetTopoIndex()) == 0;

    scheduled_set_tracker.Unschedule(h);
    length_tracker.Unschedule(h);
    bool h_back_with_lb_4 =
        scheduled_set_tracker.GetFrontier().lookup(h->GetTopoIndex()).lower_bound == 4;

    scheduled_set_tracker.Unschedule(a);
    length_tracker.Unschedule(a);
    // After Unschedule(A), no real preds scheduled — entire frontier
    // empty (A was the only scheduled node).
    bool empty_after_a = scheduled_set_tracker.GetFrontier().empty();

    bool ok = lb_after_a && h_gone && h_back_with_lb_4 && empty_after_a;
    llvm::outs() << "    Multi-edge A→H (×2, lats 1 and 4): "
                 << (ok ? "PASS\n" : "FAIL\n");
  }

  // --- Subgraph proxies present ---
  // Run formation on a DAG that produces at least one subgraph.
  // Then drive the tracker across the whole graph and verify:
  //   - proxies appear in the bitset (proxy state is part of the
  //     search-state identity).
  //   - proxies NEVER appear in the frontier (proxy contributions
  //     to LB are 0; the tracker skips proxies from frontier
  //     mechanics by design).
  //   - round-trip restores cleanly.
  {
    auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG(&mf);
    int n_real_before = graph->Size();
    auto policy = SubgraphFormationPolicy::TopDownSingleSplitterOnly();
    FormSubgraphs(*graph, policy);
    bool subgraph_formed = graph->Size() > n_real_before;

    ScheduleLengthTracker length_tracker(*graph);
    ScheduledSetTracker scheduled_set_tracker(graph.get(), &length_tracker);
    ArrayRef<ScheduleNode *> topo = graph->GetTopoOrder();

    bool proxy_in_frontier_ever = false;
    for (ScheduleNode *node : topo) {
      length_tracker.Schedule(node);
      scheduled_set_tracker.Schedule(node);
      for (const auto &kv : scheduled_set_tracker.GetFrontier()) {
        if (topo[kv.first]->IsSubgraphProxy()) {
          proxy_in_frontier_ever = true;
        }
      }
    }
    bool proxy_in_scheduled_set = false;
    for (int i = 0; i < graph->Size(); ++i) {
      if (topo[i]->IsSubgraphProxy() &&
          scheduled_set_tracker.GetScheduledSet().test(i)) {
        proxy_in_scheduled_set = true;
      }
    }
    bool all_scheduled =
        scheduled_set_tracker.GetScheduledSet().count() == graph->Size();

    for (auto it = topo.rbegin(); it != topo.rend(); ++it) {
      scheduled_set_tracker.Unschedule(*it);
      length_tracker.Unschedule(*it);
    }
    bool round_trip_ok = scheduled_set_tracker.GetPrefixSignature() == 0 &&
                         scheduled_set_tracker.GetScheduledSet().none() &&
                         scheduled_set_tracker.GetFrontier().empty();

    bool ok = subgraph_formed && all_scheduled &&
              proxy_in_scheduled_set && !proxy_in_frontier_ever &&
              round_trip_ok;
    llvm::outs() << "    Subgraphs present (proxies in bitset, "
                    "absent from frontier, round-trip): "
                 << (ok ? "PASS\n" : "FAIL\n");
  }
}

// Fixture for ParetoHistoryTracker shakedowns. Owns the graph and
// the three trackers (length, scheduled-set, history) so each test
// gets a fresh, fully-wired stack. Heap allocation via unique_ptr
// keeps tracker pointers stable across move/return.
struct ParetoHistoryTrackerFixture {
  std::unique_ptr<ScheduleGraph> graph;
  std::unique_ptr<ScheduleLengthTracker> length_tracker;
  std::unique_ptr<ScheduledSetTracker> scheduled_set_tracker;
  std::unique_ptr<ParetoHistoryTracker> length_history_tracker;
  /// The recipe LHT was built with -- staged in the fixture so
  /// tests can hand it to BuildLhtEntryForTest below without
  /// reconstructing it from the original flag args.
  ScoreRecipe recipe;
  // Common BuildTestDAG node handles. Topo indices: A=0, H=1,
  // C=2, D=3.
  ScheduleNode *a;
  ScheduleNode *h;
  ScheduleNode *c;
  ScheduleNode *d;
};

/// Inputs for BuildLhtEntryForTest: named raw values that the
/// helper will plumb into the appropriate Score slots based on the
/// recipe's slot layout. Unset values default to 0 (which becomes
/// the Score slot's default when polarity-applied).
struct LhtEntryInputs {
  int end_cycle = 0;
  int continuous_occupancy_score = 0;
  int ilp_score = 0;
  int vgpr_spill_area = 0;
  int intermix_credit = 0;
};

/// Build an LHT Entry suitable for InsertEntryForTest /
/// IsDominatedByEntryForTest. Walks the recipe's slots; for each
/// populated slot, pulls the matching named input and applies the
/// slot's polarity via Score::Make -- producing an Entry with the
/// same Score shape BuildQueryEntry would produce on a live
/// schedule with the same values.
static ParetoHistoryTracker::Entry
BuildLhtEntryForTest(const ScoreRecipe &recipe,
                     const LhtEntryInputs &inputs,
                     SmallVector<FrontierLb, 16> frontier_lbs = {},
                     SmallVector<IlpTracker::OpenProducerInstCount, 0>
                         open_producer_inst_counts = {},
                     std::array<uint8_t, kNumHwPipes> pipe_staleness = {}) {
  std::array<std::optional<Score::SlotInput>, kMaxScoreSlots> slot_inputs{};
  for (int i = 0; i < kMaxScoreSlots; ++i) {
    if (!recipe.slots[i]) {
      continue;
    }
    int64_t raw;
    switch (recipe.slots[i]->dim) {
    case ScoreDimension::kScheduleLength:
      raw = inputs.end_cycle;
      break;
    case ScoreDimension::kContinuousOccScore:
      raw = inputs.continuous_occupancy_score;
      break;
    case ScoreDimension::kIlpScore:
      raw = inputs.ilp_score;
      break;
    case ScoreDimension::kVgprSpillArea:
      raw = inputs.vgpr_spill_area;
      break;
    case ScoreDimension::kIntermixCredit:
      raw = inputs.intermix_credit;
      break;
    case ScoreDimension::kRegisterOcc:
    case ScoreDimension::kContinuousOccArea:
    case ScoreDimension::kVgprSpillPeak:
      llvm_unreachable(
          "BuildLhtEntryForTest: dim not exposed via LhtEntryInputs; "
          "extend the struct + this switch if a shakedown needs it");
    }
    slot_inputs[i] = Score::SlotInput{raw, recipe.slots[i]->pol};
  }
  return ParetoHistoryTracker::Entry{
      Score::Make(slot_inputs), std::move(frontier_lbs), pipe_staleness,
      std::move(open_producer_inst_counts)};
}

// Build a ScoreRecipe whose populated slots drive LHT to consult the
// requested tiebreak dims via its score-based dominance check.
// `length_max_mode` flips slot 0's polarity (which the recipe drives
// LHT to read via `IsLengthMaxMode()` for the `frontier_lbs`
// direction).
static ScoreRecipe BuildLengthRecipeForFlags(bool include_pressure_dim,
                                             bool include_ilp_dim,
                                             bool length_max_mode,
                                             bool include_spill_area_dim = false) {
  ScoreRecipe r;
  Polarity length_pol =
      length_max_mode ? Polarity::kMaximize : Polarity::kMinimize;
  r.slots[0] = MetricSlot{ScoreDimension::kScheduleLength, length_pol};
  int next_slot = 1;
  if (include_ilp_dim) {
    r.slots[next_slot++] =
        MetricSlot{ScoreDimension::kIlpScore, Polarity::kMaximize};
  }
  if (include_pressure_dim) {
    r.slots[next_slot++] = MetricSlot{ScoreDimension::kContinuousOccScore,
                                      Polarity::kMaximize};
  }
  if (include_spill_area_dim) {
    r.slots[next_slot++] =
        MetricSlot{ScoreDimension::kVgprSpillArea, Polarity::kMinimize};
  }
  return r;
}

static ParetoHistoryTrackerFixture
BuildParetoHistoryTrackerFixtureForRecipe(const MachineFunction &mf,
                                          const ScoreRecipe &recipe) {
  ParetoHistoryTrackerFixture fixture;
  fixture.graph = ScheduleGraph::BuildTestDAG(&mf);
  fixture.graph->ValidateAndComputeTopologicalOrder();
  fixture.graph->ComputeCriticalPaths();
  ArrayRef<ScheduleNode *> topo = fixture.graph->GetTopoOrder();
  fixture.a = topo[0];
  fixture.h = topo[1];
  fixture.c = topo[2];
  fixture.d = topo[3];
  fixture.length_tracker =
      std::make_unique<ScheduleLengthTracker>(*fixture.graph);
  fixture.scheduled_set_tracker = std::make_unique<ScheduledSetTracker>(
      fixture.graph.get(), fixture.length_tracker.get());
  // Score-source trackers are nullptr; tests stage Entry contents
  // directly via InsertEntryForTest rather than driving the
  // production query path.
  fixture.recipe = recipe;
  fixture.length_history_tracker = std::make_unique<ParetoHistoryTracker>(
      fixture.scheduled_set_tracker.get(), fixture.length_tracker.get(),
      /*pressure_tracker=*/nullptr, /*ilp_tracker=*/nullptr,
      /*pipe_staleness_tracker=*/nullptr, fixture.recipe);
  return fixture;
}

static ParetoHistoryTrackerFixture
BuildParetoHistoryTrackerFixture(const MachineFunction &mf,
                                 bool include_pressure_dim = false,
                                 bool include_ilp_dim = false,
                                 bool length_max_mode = false,
                                 bool include_spill_area_dim = false) {
  return BuildParetoHistoryTrackerFixtureForRecipe(
      mf, BuildLengthRecipeForFlags(include_pressure_dim, include_ilp_dim,
                                    length_max_mode,
                                    include_spill_area_dim));
}

// Drive both length and scheduled-set trackers in lockstep. Matches
// the production order in ScheduleConstructor::ScheduleByIndex.
static void ScheduleNodeOnFixture(ParetoHistoryTrackerFixture &fixture,
                                  ScheduleNode *node) {
  fixture.length_tracker->Schedule(node);
  fixture.scheduled_set_tracker->Schedule(node);
}

static void UnscheduleNodeOnFixture(ParetoHistoryTrackerFixture &fixture,
                                    ScheduleNode *node) {
  fixture.scheduled_set_tracker->Unschedule(node);
  fixture.length_tracker->Unschedule(node);
}

// Test 1: Empty-table behavior.
// After construction, no entries; IsDominated returns false even
// after some scheduling activity has set up a query state.
static void RunLengthHistoryEmptyShakedown(const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  bool initially_empty =
      fixture.length_history_tracker->GetTotalEntries() == 0;
  ScheduleNodeOnFixture(fixture, fixture.a);
  bool not_dominated_when_empty =
      !fixture.length_history_tracker->IsDominated();
  bool ok = initially_empty && not_dominated_when_empty;
  llvm::outs() << "    Empty-table behavior: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 2: GetFrontierLbsSnapshot matches the bound tracker's
// frontier, sorted by node_topo_idx. After Schedule(A) on
// BuildTestDAG: frontier {H@1, C@2, D@3}. Topo indices already in
// ascending order (H=1, C=2, D=3), so sorted snapshot order is
// (H, C, D).
static void RunLengthHistorySnapshotShakedown(const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  ScheduleNodeOnFixture(fixture, fixture.a);
  SmallVector<FrontierLb, 16> snapshot =
      fixture.length_history_tracker->GetFrontierLbsSnapshot();
  bool ok = snapshot.size() == 3 &&
            snapshot[0].node_topo_idx == fixture.h->GetTopoIndex() &&
            snapshot[0].lower_bound == 1 &&
            snapshot[1].node_topo_idx == fixture.c->GetTopoIndex() &&
            snapshot[1].lower_bound == 2 &&
            snapshot[2].node_topo_idx == fixture.d->GetTopoIndex() &&
            snapshot[2].lower_bound == 3;
  llvm::outs() << "    Snapshot matches frontier {H@1, C@2, D@3}: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 3: First IsDominatedElseInsert from empty inserts; second
// call is dominated by what we just inserted (equality dominates).
static void RunLengthHistoryFirstInsertAndSelfDominanceShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  ScheduleNodeOnFixture(fixture, fixture.a);
  bool first_call_inserted =
      !fixture.length_history_tracker->IsDominatedElseInsert();
  bool count_one_after_first =
      fixture.length_history_tracker->GetTotalEntries() == 1;

  // Same bound state — second IsDominated should hit the entry we
  // just inserted (equal end_cycle, equal frontier_lbs → dominates).
  bool dominated_on_second_query =
      fixture.length_history_tracker->IsDominated();
  bool second_insert_pruned =
      fixture.length_history_tracker->IsDominatedElseInsert();
  bool count_unchanged_after_second =
      fixture.length_history_tracker->GetTotalEntries() == 1;

  bool ok = first_call_inserted && count_one_after_first &&
            dominated_on_second_query && second_insert_pruned &&
            count_unchanged_after_second;
  llvm::outs() << "    First insert + self-dominance: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 4: Strict dominator. Stage an entry strictly better than
// the query (smaller end_cycle, equal frontier LBs). IsDominated
// returns true; IsDominatedElseInsert returns true; bucket
// unchanged.
static void RunLengthHistoryStrictDominatorShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  ScheduleNodeOnFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
  // Equal frontier_lbs to query (H=1, C=2, D=3 sorted by topo
  // idx); end_cycle=0 strictly beats query's end_cycle=1.
  auto strict_dominator = BuildLhtEntryForTest(
      fixture.recipe, {.end_cycle = 0},
      {
          {fixture.h->GetTopoIndex(), 1},
          {fixture.c->GetTopoIndex(), 2},
          {fixture.d->GetTopoIndex(), 3},
      });
  fixture.length_history_tracker->InsertEntryForTest(key, strict_dominator);

  bool dominated = fixture.length_history_tracker->IsDominated();
  bool insert_pruned =
      fixture.length_history_tracker->IsDominatedElseInsert();
  bool count_unchanged =
      fixture.length_history_tracker->GetTotalEntries() == 1;
  bool bucket_unchanged =
      fixture.length_history_tracker->GetBucketForTest(key).size() == 1;

  bool ok = dominated && insert_pruned && count_unchanged &&
            bucket_unchanged;
  llvm::outs() << "    Strict dominator pruning: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 5: Pareto trim. Stage an entry strictly worse than the
// query. IsDominated returns false; IsDominatedElseInsert returns
// false, removes the dominated entry, and inserts the query.
// Bucket size stays at 1; total_entries stays at 1.
static void RunLengthHistoryParetoTrimShakedown(const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  ScheduleNodeOnFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
  // end_cycle=5 (worse than query's 1); frontier_lbs all equal.
  auto strictly_worse = BuildLhtEntryForTest(
      fixture.recipe, {.end_cycle = 5},
      {
          {fixture.h->GetTopoIndex(), 1},
          {fixture.c->GetTopoIndex(), 2},
          {fixture.d->GetTopoIndex(), 3},
      });
  fixture.length_history_tracker->InsertEntryForTest(key, strictly_worse);

  bool not_dominated = !fixture.length_history_tracker->IsDominated();
  bool insert_succeeded =
      !fixture.length_history_tracker->IsDominatedElseInsert();
  // Trim removed strictly_worse; insert added query → count == 1.
  bool count_one =
      fixture.length_history_tracker->GetTotalEntries() == 1;
  ArrayRef<ParetoHistoryTracker::Entry> bucket =
      fixture.length_history_tracker->GetBucketForTest(key);
  bool bucket_one = bucket.size() == 1;
  // The remaining entry should be the query (end_cycle=1), not the
  // strictly_worse one we trimmed (end_cycle=5).
  auto expected_query =
      BuildLhtEntryForTest(fixture.recipe, {.end_cycle = 1});
  bool query_is_what_remains =
      bucket_one && bucket[0].score == expected_query.score;

  bool ok = not_dominated && insert_succeeded && count_one &&
            bucket_one && query_is_what_remains;
  llvm::outs() << "    Pareto trim: " << (ok ? "PASS\n" : "FAIL\n");
}

// Test 6: Incomparable entries co-exist. Stage an entry with a
// better end_cycle but a worse LB on H. Neither dominates the
// other; both stay in the bucket after IsDominatedElseInsert.
static void RunLengthHistoryIncomparableShakedown(const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  ScheduleNodeOnFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
  // end_cycle=0 (better than query's 1); H_lb=5 (worse than
  // query's 1). C and D LBs equal. Neither dominates the other.
  auto incomparable = BuildLhtEntryForTest(
      fixture.recipe, {.end_cycle = 0},
      {
          {fixture.h->GetTopoIndex(), 5},
          {fixture.c->GetTopoIndex(), 2},
          {fixture.d->GetTopoIndex(), 3},
      });
  fixture.length_history_tracker->InsertEntryForTest(key, incomparable);

  bool not_dominated = !fixture.length_history_tracker->IsDominated();
  bool insert_succeeded =
      !fixture.length_history_tracker->IsDominatedElseInsert();
  bool count_two =
      fixture.length_history_tracker->GetTotalEntries() == 2;
  bool bucket_two =
      fixture.length_history_tracker->GetBucketForTest(key).size() == 2;

  bool ok = not_dominated && insert_succeeded && count_two && bucket_two;
  llvm::outs() << "    Incomparable entries co-exist: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 7: GetPartitionKey() integration with the table — distinct
// schedule states produce distinct PartitionKeys (different
// scheduled_sets) that the table holds as separate buckets.
//
// Uses {A} → {A, H} (both reachable via valid scheduling order),
// not {A} → {H}, because ScheduleLengthTracker requires scheduled
// latency-bearing predecessors when computing a node's ready
// cycle. H's only predecessor is A, so scheduling H without A
// first would violate that invariant.
static void RunLengthHistoryDistinctPartitionsShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  // Partition 1: {A} scheduled.
  ScheduleNodeOnFixture(fixture, fixture.a);
  PartitionKey key_a = fixture.scheduled_set_tracker->GetPartitionKey();
  bool a_inserted =
      !fixture.length_history_tracker->IsDominatedElseInsert();

  // Partition 2: {A, H} scheduled.
  ScheduleNodeOnFixture(fixture, fixture.h);
  PartitionKey key_ah = fixture.scheduled_set_tracker->GetPartitionKey();
  bool ah_inserted =
      !fixture.length_history_tracker->IsDominatedElseInsert();

  bool count_two =
      fixture.length_history_tracker->GetTotalEntries() == 2;
  bool bucket_a_size_one =
      fixture.length_history_tracker->GetBucketForTest(key_a).size() == 1;
  bool bucket_ah_size_one =
      fixture.length_history_tracker->GetBucketForTest(key_ah).size() == 1;

  bool ok = a_inserted && ah_inserted && count_two &&
            bucket_a_size_one && bucket_ah_size_one;
  llvm::outs() << "    GetPartitionKey() integration across "
                  "distinct partitions: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 8: Hash collision across distinct partitions. Hand-craft
// two PartitionKeys with the same signature but different bitsets.
// DenseMap probing + isEqual must keep the buckets separate.
//
// This synthesizes the collision rather than waiting for one to
// occur naturally — natural collisions on the per-node signatures
// produced by BuildTestDAG are vanishingly rare and hard to
// reproduce.
static void RunLengthHistoryHashCollisionShakedown(const MachineFunction &mf) {
  auto fixture = BuildParetoHistoryTrackerFixture(mf);
  int n = fixture.graph->Size();

  // Two keys, same signature (42), different bitsets. Bitset
  // sizes match graph.Size() (n >= 2) so neither hits the
  // sentinel sizes (0 or 1).
  PartitionKey key1{42, BitVector(n)};
  key1.scheduled_set.set(0);
  PartitionKey key2{42, BitVector(n)};
  key2.scheduled_set.set(1);

  auto entry1 = BuildLhtEntryForTest(fixture.recipe, {.end_cycle = 100});
  auto entry2 = BuildLhtEntryForTest(fixture.recipe, {.end_cycle = 200});
  fixture.length_history_tracker->InsertEntryForTest(key1, entry1);
  fixture.length_history_tracker->InsertEntryForTest(key2, entry2);

  ArrayRef<ParetoHistoryTracker::Entry> bucket1 =
      fixture.length_history_tracker->GetBucketForTest(key1);
  ArrayRef<ParetoHistoryTracker::Entry> bucket2 =
      fixture.length_history_tracker->GetBucketForTest(key2);
  bool both_buckets_present =
      bucket1.size() == 1 && bucket2.size() == 1;
  bool entries_in_correct_buckets =
      both_buckets_present && bucket1[0].score == entry1.score &&
      bucket2[0].score == entry2.score;
  bool count_two =
      fixture.length_history_tracker->GetTotalEntries() == 2;

  bool ok = both_buckets_present && entries_in_correct_buckets &&
            count_two;
  llvm::outs() << "    Hash collision across distinct partitions: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Pressure-score dimension on dominance. With
// include_pressure_dim=true, dominance also requires
// prior.continuous_occupancy_score >= query.continuous_occupancy_score
// (reversed direction — higher is better). With null
// pressure_tracker the query's score is read as 0; tests stage
// prior scores explicitly via InsertEntryForTest.
//
// Cases on a state where length dims would otherwise dominate:
//   prior.score = 5 (>= query.score = 0) → dominates → IsDominated true.
//   prior.score = -1 (< query.score = 0) → score check blocks → false.
//
// Also confirms the score dim is gated:
//   include_pressure_dim=false: prior.score = -1 still dominates
//     (length dims alone suffice).
static void RunLengthHistoryPressureDimShakedown(const MachineFunction &mf) {
  // After ScheduleNodeOnFixture(a), query (current state) has
  // end_cycle=1 and frontier {H=1, C=2, D=3}.
  // The "length-equal" prior below uses end_cycle=1 with the same
  // frontier_lbs — it ties query on every length dim.
  auto make_length_equal_prior = [](const ParetoHistoryTrackerFixture &f,
                                    int score) {
    return BuildLhtEntryForTest(
        f.recipe,
        {.end_cycle = 1, .continuous_occupancy_score = score},
        {
            {f.h->GetTopoIndex(), 1},
            {f.c->GetTopoIndex(), 2},
            {f.d->GetTopoIndex(), 3},
        });
  };

  // Case 1: include_pressure_dim=true, prior.score=5 (better than
  // query.score=0). Length dims tie; score dominates → IsDominated true.
  {
    auto fixture =
        BuildParetoHistoryTrackerFixture(mf, /*include_pressure_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*score=*/5));
    bool dominated = fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    pressure_dim=true, prior.score=5 (better): "
                    "dominated="
                 << (dominated ? "true" : "false")
                 << "  " << (dominated ? "PASS\n" : "FAIL\n");
  }

  // Case 2: include_pressure_dim=true, prior.score=-1 (worse than
  // query.score=0). Length dims tie; score check blocks dominance.
  {
    auto fixture =
        BuildParetoHistoryTrackerFixture(mf, /*include_pressure_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*score=*/-1));
    bool not_dominated = !fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    pressure_dim=true, prior.score=-1 (worse): "
                    "not_dominated="
                 << (not_dominated ? "true" : "false")
                 << "  " << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case 3: include_pressure_dim=false, prior.score=-1 (worse).
  // Score field is ignored; length dims alone determine dominance.
  // Length dims tie → prior dominates regardless of score.
  {
    auto fixture =
        BuildParetoHistoryTrackerFixture(mf, /*include_pressure_dim=*/false);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*score=*/-1));
    bool dominated = fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    pressure_dim=false, prior.score=-1 (ignored): "
                    "dominated="
                 << (dominated ? "true" : "false")
                 << "  " << (dominated ? "PASS\n" : "FAIL\n");
  }
}

// ILP dimension on dominance. With include_ilp_dim=true, dominance
// also requires (both must hold for prior to dominate query):
//   1. For every open producer R,
//      prior.inst_count[R] <= query.inst_count[R].
//   2. prior.ilp_score >= query.ilp_score.
//
// Tests stage BOTH prior (via InsertEntryForTest) and query (via
// IsDominatedByEntryForTest). This is needed because the fixture's
// ParetoHistoryTracker has a null IlpTracker, so the live-trackers
// path would produce a query with empty opens and ilp_score=0 —
// which can't exercise the per-producer walk or non-trivial ILP
// score checks. Staging the query directly lets us drive all the
// new logic.
//
// Cases:
//   A. ilp_dim=true, opens tied, prior.ilp > query.ilp → dominates.
//   B. ilp_dim=true, opens tied, prior.ilp < query.ilp → not.
//   C. ilp_dim=true, prior.inst_count[R] all < query's, ilp tied
//      → dominates.
//   D. ilp_dim=true, prior.inst_count Pareto-incomparable with
//      query (one R better in prior, another better in query)
//      → not dominated.
//   E. ilp_dim=false, all ILP fields conflicting → still dominates
//      because the gate is off and length dims alone tie.
static void RunLengthHistoryIlpDimShakedown(const MachineFunction &mf) {
  // Build an Entry with the same length-state as the query post-
  // Schedule(a), plus caller-supplied ILP fields.
  auto make_entry = [](
      const ParetoHistoryTrackerFixture &f, int ilp_score,
      SmallVector<IlpTracker::OpenProducerInstCount, 16> opens) {
    return BuildLhtEntryForTest(
        f.recipe, {.end_cycle = 1, .ilp_score = ilp_score},
        {
            {f.h->GetTopoIndex(), 1},
            {f.c->GetTopoIndex(), 2},
            {f.d->GetTopoIndex(), 3},
        },
        std::move(opens));
  };

  // Two synthetic open-producer vregs used in cases below. Reg
  // values are arbitrary but stable; same set in prior and query
  // for parallel-walk correctness.
  constexpr unsigned kRegX = 100;
  constexpr unsigned kRegY = 200;

  // Case A: opens tied, prior.ilp > query.ilp → dominates.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    auto prior = make_entry(fixture, /*ilp=*/5,
                            {{kRegX, 0}, {kRegY, 1}});
    auto query = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 0}, {kRegY, 1}});
    fixture.length_history_tracker->InsertEntryForTest(key,
                                                       std::move(prior));
    bool dominated =
        fixture.length_history_tracker->IsDominatedByEntryForTest(key,
                                                                  query);
    llvm::outs()
        << "    A: opens tied, prior.ilp>query.ilp: dominated="
        << (dominated ? "true" : "false") << "  "
        << (dominated ? "PASS\n" : "FAIL\n");
  }

  // Case B: opens tied, prior.ilp < query.ilp → not dominated.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    auto prior = make_entry(fixture, /*ilp=*/-1,
                            {{kRegX, 0}, {kRegY, 1}});
    auto query = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 0}, {kRegY, 1}});
    fixture.length_history_tracker->InsertEntryForTest(key,
                                                       std::move(prior));
    bool not_dominated =
        !fixture.length_history_tracker->IsDominatedByEntryForTest(key,
                                                                   query);
    llvm::outs()
        << "    B: opens tied, prior.ilp<query.ilp: not_dominated="
        << (not_dominated ? "true" : "false") << "  "
        << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case C: prior.inst_count strictly less on every open, ilp
  // tied → dominates (prior has more future cover everywhere).
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    auto prior = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 0}, {kRegY, 1}});
    auto query = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 2}, {kRegY, 3}});
    fixture.length_history_tracker->InsertEntryForTest(key,
                                                       std::move(prior));
    bool dominated =
        fixture.length_history_tracker->IsDominatedByEntryForTest(key,
                                                                  query);
    llvm::outs()
        << "    C: prior.opens earlier on every R: dominated="
        << (dominated ? "true" : "false") << "  "
        << (dominated ? "PASS\n" : "FAIL\n");
  }

  // Case D: inst_counts Pareto-incomparable (X earlier in prior,
  // Y earlier in query) → prior does NOT dominate.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    auto prior = make_entry(fixture, /*ilp=*/5,
                            {{kRegX, 0}, {kRegY, 5}});
    auto query = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 2}, {kRegY, 1}});
    fixture.length_history_tracker->InsertEntryForTest(key,
                                                       std::move(prior));
    bool not_dominated =
        !fixture.length_history_tracker->IsDominatedByEntryForTest(key,
                                                                   query);
    llvm::outs()
        << "    D: opens Pareto-incomparable: not_dominated="
        << (not_dominated ? "true" : "false") << "  "
        << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case E: ilp_dim=false. Even with prior strictly worse on
  // every ILP field, the gate is off and dominance reduces to
  // length-only — which tie, so prior dominates.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    auto prior = make_entry(fixture, /*ilp=*/-5,
                            {{kRegX, 9}, {kRegY, 9}});
    auto query = make_entry(fixture, /*ilp=*/0,
                            {{kRegX, 0}, {kRegY, 0}});
    fixture.length_history_tracker->InsertEntryForTest(key,
                                                       std::move(prior));
    bool dominated =
        fixture.length_history_tracker->IsDominatedByEntryForTest(key,
                                                                  query);
    llvm::outs() << "    E: ilp_dim=false (gate off): dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (dominated ? "PASS\n" : "FAIL\n");
  }
}

// Length-max-mode dominance. The min-mode shakedowns above (Strict
// dominator, Pareto trim, Incomparable, etc.) cover the default
// lower-end_cycle-and-lower-LB-dominates direction. With
// length_max_mode=true the length axes flip: higher end_cycle and
// higher frontier LBs dominate. Verify by staging the same query
// state (after Schedule(a): end_cycle=1, frontier {H=1, C=2, D=3})
// and four priors:
//   A. Max-mode, prior strictly higher (end_cycle=5, LBs all higher)
//      → dominates.
//   B. Max-mode, prior strictly lower (end_cycle=0, LBs all lower)
//      → does NOT dominate.
//   C. Cross-check: the same "prior with higher end_cycle + higher
//      LBs" entry from (A) is fed into a MIN-mode fixture. Confirms
//      direction is actually flag-controlled (not a fluke of the
//      specific values) — in min mode, this same entry should NOT
//      dominate the query.
//   D. Max-mode, prior is mixed — higher end_cycle but LOWER LB on
//      one frontier node (Pareto-incomparable). Neither side wins
//      on every axis, so it should NOT dominate. Mirrors the min-
//      mode RunLengthHistoryIncomparableShakedown.
static void RunLengthHistoryLengthMaxModeShakedown(const MachineFunction &mf) {
  auto make_prior_for_query_state = [](const ParetoHistoryTrackerFixture &f,
                                       int end_cycle, int h_lb, int c_lb,
                                       int d_lb) {
    return BuildLhtEntryForTest(
        f.recipe, {.end_cycle = end_cycle},
        {
            {f.h->GetTopoIndex(), h_lb},
            {f.c->GetTopoIndex(), c_lb},
            {f.d->GetTopoIndex(), d_lb},
        });
  };

  // Case A: max-mode, prior strictly higher on every length axis.
  // Should dominate.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_prior_for_query_state(fixture, /*end_cycle=*/5,
                                        /*h_lb=*/3, /*c_lb=*/4, /*d_lb=*/5));
    bool dominated = fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    A: max-mode, prior strictly higher: dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (dominated ? "PASS\n" : "FAIL\n");
  }

  // Case B: max-mode, prior strictly lower on every length axis.
  // Should NOT dominate.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_prior_for_query_state(fixture, /*end_cycle=*/0,
                                        /*h_lb=*/0, /*c_lb=*/1, /*d_lb=*/2));
    bool not_dominated = !fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    B: max-mode, prior strictly lower: not_dominated="
                 << (not_dominated ? "true" : "false") << "  "
                 << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case C: same prior as (A) (higher end_cycle, higher LBs) under
  // MIN-mode. Should NOT dominate — confirms the direction flip is
  // actually flag-controlled.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/false);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_prior_for_query_state(fixture, /*end_cycle=*/5,
                                        /*h_lb=*/3, /*c_lb=*/4, /*d_lb=*/5));
    bool not_dominated = !fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    C: min-mode, same prior: not_dominated="
                 << (not_dominated ? "true" : "false") << "  "
                 << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case D: max-mode, prior is Pareto-incomparable with query —
  // higher end_cycle (good in max) but lower H_lb (bad in max).
  // Should NOT dominate. Mirrors the min-mode
  // RunLengthHistoryIncomparableShakedown.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    // end_cycle=5 (better than query's 1 in max-mode); H_lb=0
    // (worse than query's 1 in max-mode). C and D LBs match.
    // Neither side wins on every axis.
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_prior_for_query_state(fixture, /*end_cycle=*/5,
                                        /*h_lb=*/0, /*c_lb=*/2, /*d_lb=*/3));
    bool not_dominated = !fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    D: max-mode, mixed (incomparable): not_dominated="
                 << (not_dominated ? "true" : "false") << "  "
                 << (not_dominated ? "PASS\n" : "FAIL\n");
  }
}

// VGPR-spill-area dim on LHT dominance. With kVgprSpillArea Min as
// a tiebreak slot in the recipe, LHT's scalar Score includes spill
// area with lower-raw-is-better polarity. Length-equal entries are
// then compared on spill area: prior.spill < query.spill dominates;
// prior.spill > query.spill fails to dominate; gate is "is
// kVgprSpillArea in the recipe."
//
// Cases on a state where length dims would otherwise dominate:
//   prior.spill = 0 vs query.spill = 5 → prior dominates → IsDominated true.
//   prior.spill = 5 vs query.spill = 0 → prior loses on spill → false.
// Gate-off control:
//   include_spill_area_dim=false: prior.spill = 5 still dominates
//     (length dims alone suffice).
static void RunLengthHistorySpillAreaDimShakedown(const MachineFunction &mf) {
  // Length-equal prior (end_cycle=1, frontier matches query post-
  // Schedule(a)) with the supplied raw spill area. The recipe slot
  // for kVgprSpillArea has Min polarity, so Score::Make stores
  // canonical -raw -- prior dominates query iff its raw spill is
  // lower.
  auto make_length_equal_prior = [](const ParetoHistoryTrackerFixture &f,
                                    int spill_area) {
    return BuildLhtEntryForTest(
        f.recipe, {.end_cycle = 1, .vgpr_spill_area = spill_area},
        {
            {f.h->GetTopoIndex(), 1},
            {f.c->GetTopoIndex(), 2},
            {f.d->GetTopoIndex(), 3},
        });
  };

  // Case 1: spill_area_dim=true, prior.spill=0 (better than
  // query.spill=0 -- they tie, so prior dominates on the Score's
  // length+spill slots all >= query).
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/false, /*include_spill_area_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*spill_area=*/0));
    bool dominated = fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    spill_dim=true, prior.spill=0 (tied): "
                    "dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (dominated ? "PASS\n" : "FAIL\n");
  }

  // Case 2: spill_area_dim=true, prior.spill=5 (worse than
  // query.spill=0 since LHT reads spill from null pressure_tracker
  // as 0). Score check on the spill slot blocks dominance.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/false, /*include_spill_area_dim=*/true);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*spill_area=*/5));
    bool not_dominated = !fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    spill_dim=true, prior.spill=5 (worse): "
                    "not_dominated="
                 << (not_dominated ? "true" : "false") << "  "
                 << (not_dominated ? "PASS\n" : "FAIL\n");
  }

  // Case 3: spill_area_dim=false, prior.spill=5. Spill slot isn't
  // in the recipe so Score has no spill slot -- length dims alone
  // dominate.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(
        mf, /*include_pressure_dim=*/false, /*include_ilp_dim=*/false,
        /*length_max_mode=*/false, /*include_spill_area_dim=*/false);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_length_equal_prior(fixture, /*spill_area=*/5));
    bool dominated = fixture.length_history_tracker->IsDominated();
    llvm::outs() << "    spill_dim=false, prior.spill=5 (gate off): "
                    "dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (dominated ? "PASS\n" : "FAIL\n");
  }
}

// Pipe-mix dominance dims: the [kIntermixCredit max, kScheduleLength
// min] recipe activates the credit score slot and the per-pipe
// staleness vector (include_staleness_dim_). Tests stage BOTH prior
// (InsertEntryForTest) and query (IsDominatedByEntryForTest) — the
// fixture's null PipeStalenessTracker would give a live query
// credit=0 / staleness all-zero, which can't exercise the staleness
// walk or credit compare.
//
// Cases:
//   A. Equal credit/length, prior staler-or-equal on every pipe
//      (strictly on one) → dominates.
//   B. Staleness trade-off across pipes → incomparable.
//   C. Same staleness/length, prior credit higher → dominates;
//      reversed → not.
//   D. Prior credit higher but fresher on one pipe → incomparable.
//   E. Same credit/staleness, prior shorter → dominates (length min
//      polarity in slot 1); prior longer → not.
//   F. Gate off (plain min-length recipe): staleness differences
//      ignored; length dims alone decide.
//   G. Pareto trim through the live IsDominatedElseInsert path:
//      query dominating two staged entries replaces both.
static void RunLengthHistoryPipeMixDimsShakedown(const MachineFunction &mf) {
  constexpr ScoreRecipe kPipeMixRecipe{{
      MetricSlot{ScoreDimension::kIntermixCredit, Polarity::kMaximize},
      MetricSlot{ScoreDimension::kScheduleLength, Polarity::kMinimize},
  }};

  // All entries share the partition reached by Schedule(a): the
  // frontier is {H=1, C=2, D=3}. Staged priors and queries use the
  // same frontier_lbs so the length-axis vector always ties; the
  // cases below vary credit / end_cycle / staleness only.
  auto make_entry = [&](const ParetoHistoryTrackerFixture &f, int credit,
                        int end_cycle,
                        std::array<uint8_t, kNumHwPipes> staleness) {
    return BuildLhtEntryForTest(
        f.recipe, {.end_cycle = end_cycle, .intermix_credit = credit},
        {
            {f.h->GetTopoIndex(), 1},
            {f.c->GetTopoIndex(), 2},
            {f.d->GetTopoIndex(), 3},
        },
        /*open_producer_inst_counts=*/{}, staleness);
  };

  auto run_case = [&](const char *desc, int prior_credit, int prior_end,
                      std::array<uint8_t, kNumHwPipes> prior_staleness,
                      int query_credit, int query_end,
                      std::array<uint8_t, kNumHwPipes> query_staleness,
                      bool expect_dominated) {
    auto fixture =
        BuildParetoHistoryTrackerFixtureForRecipe(mf, kPipeMixRecipe);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_entry(fixture, prior_credit, prior_end, prior_staleness));
    bool dominated = fixture.length_history_tracker->IsDominatedByEntryForTest(
        key, make_entry(fixture, query_credit, query_end, query_staleness));
    bool ok = dominated == expect_dominated;
    llvm::outs() << "    " << desc << ": dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (ok ? "PASS\n" : "FAIL\n");
  };

  // A. Equal credit/length; prior staleness >= query's on every
  // pipe, strictly staler on pipe 1.
  run_case("staler prior dominates", /*prior=*/100, 1, {{4, 4, 0, 0, 0}},
           /*query=*/100, 1, {{4, 2, 0, 0, 0}},
           /*expect_dominated=*/true);

  // B. Staleness trade-off: prior staler on pipe 0, fresher on
  // pipe 1.
  run_case("staleness trade-off incomparable", 100, 1, {{4, 0, 0, 0, 0}},
           100, 1, {{0, 4, 0, 0, 0}},
           /*expect_dominated=*/false);

  // C. Same staleness/length; credit decides, both directions.
  run_case("higher banked credit dominates", 200, 1, {{2, 2, 2, 2, 2}},
           100, 1, {{2, 2, 2, 2, 2}},
           /*expect_dominated=*/true);
  run_case("lower banked credit does not", 100, 1, {{2, 2, 2, 2, 2}},
           200, 1, {{2, 2, 2, 2, 2}},
           /*expect_dominated=*/false);

  // D. Prior banked more credit but is fresher on pipe 0 — the
  // query's staleness edge could out-earn the credit gap on some
  // suffix, so neither dominates.
  run_case("credit-vs-staleness trade-off incomparable", 200, 1,
           {{0, 2, 2, 2, 2}}, 100, 1, {{4, 2, 2, 2, 2}},
           /*expect_dominated=*/false);

  // E. Same credit/staleness; the length tie-break slot decides
  // (min polarity: shorter dominates).
  run_case("shorter prior dominates (length tie-break)", 100, 1,
           {{2, 2, 2, 2, 2}}, 100, 2, {{2, 2, 2, 2, 2}},
           /*expect_dominated=*/true);
  run_case("longer prior does not", 100, 2, {{2, 2, 2, 2, 2}}, 100, 1,
           {{2, 2, 2, 2, 2}},
           /*expect_dominated=*/false);

  // F. Gate off: plain min-length recipe (no kIntermixCredit dim).
  // Prior is maximally fresh, query maximally stale; staleness is
  // ignored, and the length dims (tied) decide → dominated.
  {
    auto fixture = BuildParetoHistoryTrackerFixture(mf);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    SmallVector<FrontierLb, 16> frontier_lbs = {
        {fixture.h->GetTopoIndex(), 1},
        {fixture.c->GetTopoIndex(), 2},
        {fixture.d->GetTopoIndex(), 3},
    };
    fixture.length_history_tracker->InsertEntryForTest(
        key, BuildLhtEntryForTest(fixture.recipe, {.end_cycle = 1},
                                  frontier_lbs, {}, {{0, 0, 0, 0, 0}}));
    bool dominated = fixture.length_history_tracker->IsDominatedByEntryForTest(
        key, BuildLhtEntryForTest(fixture.recipe, {.end_cycle = 1},
                                  frontier_lbs, {}, {{9, 9, 9, 9, 9}}));
    llvm::outs() << "    staleness ignored when gate off: dominated="
                 << (dominated ? "true" : "false") << "  "
                 << (dominated ? "PASS\n" : "FAIL\n");
  }

  // G. Pareto trim through the live path. The fixture's null pipe
  // tracker gives the live query credit=0 and staleness all-zero
  // after Schedule(a) (end_cycle=1, frontier {1,2,3}). Stage two
  // priors that tie the live query on length/staleness but banked
  // NEGATIVE credit — the live query dominates both, so
  // IsDominatedElseInsert trims them and inserts itself.
  {
    auto fixture =
        BuildParetoHistoryTrackerFixtureForRecipe(mf, kPipeMixRecipe);
    ScheduleNodeOnFixture(fixture, fixture.a);
    PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_entry(fixture, /*credit=*/-5, 1, {{0, 0, 0, 0, 0}}));
    fixture.length_history_tracker->InsertEntryForTest(
        key, make_entry(fixture, /*credit=*/-7, 1, {{0, 0, 0, 0, 0}}));
    bool not_dominated =
        !fixture.length_history_tracker->IsDominatedElseInsert();
    int total = fixture.length_history_tracker->GetTotalEntries();
    bool ok = not_dominated && total == 1;
    llvm::outs() << "    live query trims dominated priors: "
                 << "not_dominated=" << (not_dominated ? "true" : "false")
                 << " total_entries=" << total << "  "
                 << (ok ? "PASS\n" : "FAIL\n");
  }
}

void RunParetoHistoryTrackerShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunParetoHistoryTrackerShakedown:\n";
  RunLengthHistoryEmptyShakedown(mf);
  RunLengthHistorySnapshotShakedown(mf);
  RunLengthHistoryFirstInsertAndSelfDominanceShakedown(mf);
  RunLengthHistoryStrictDominatorShakedown(mf);
  RunLengthHistoryParetoTrimShakedown(mf);
  RunLengthHistoryIncomparableShakedown(mf);
  RunLengthHistoryDistinctPartitionsShakedown(mf);
  RunLengthHistoryHashCollisionShakedown(mf);
  RunLengthHistoryPressureDimShakedown(mf);
  RunLengthHistoryIlpDimShakedown(mf);
  RunLengthHistorySpillAreaDimShakedown(mf);
  RunLengthHistoryLengthMaxModeShakedown(mf);
  RunLengthHistoryPipeMixDimsShakedown(mf);
}

// =============================================================================
// PressureHistoryTracker shakedowns
// =============================================================================
//
// Standalone tests for PressureHistoryTracker's prefix-side logic.
// The tracker's explicit-Score overload of IsDominatedElseRecord
// is metric-agnostic -- it just compares Scores -- so these tests
// build Scores via the local helpers below and don't need a real
// ScheduleConstructor. The tracker is constructed with nullptr SC
// pointer; the no-arg overload would fatal-error in this
// configuration but isn't called here.

// Test helpers: build a 1-slot or 2-slot Score from raw ints, with
// the same Higher orientation production uses for peak / area.
static Score MakePeakOnlyTestScore(int peak) {
  return Score::Make(Score::Higher(peak));
}
static Score MakePeakAreaTestScore(int peak, int64_t area) {
  return Score::Make(Score::Higher(peak), Score::Higher(area));
}

struct PressureHistoryTrackerFixture {
  std::unique_ptr<ScheduleGraph> graph;
  std::unique_ptr<ScheduleLengthTracker> length_tracker;
  std::unique_ptr<ScheduledSetTracker> scheduled_set_tracker;
  std::unique_ptr<PressureHistoryTracker> pressure_history_tracker;
  // Common BuildTestDAG node handles. Topo indices: A=0, H=1,
  // C=2, D=3.
  ScheduleNode *a;
  ScheduleNode *h;
  ScheduleNode *c;
  ScheduleNode *d;
};

static PressureHistoryTrackerFixture
BuildPressureHistoryTrackerFixture(const MachineFunction &mf) {
  PressureHistoryTrackerFixture fixture;
  fixture.graph = ScheduleGraph::BuildTestDAG(&mf);
  fixture.graph->ValidateAndComputeTopologicalOrder();
  fixture.graph->ComputeCriticalPaths();
  ArrayRef<ScheduleNode *> topo = fixture.graph->GetTopoOrder();
  fixture.a = topo[0];
  fixture.h = topo[1];
  fixture.c = topo[2];
  fixture.d = topo[3];
  fixture.length_tracker =
      std::make_unique<ScheduleLengthTracker>(*fixture.graph);
  fixture.scheduled_set_tracker = std::make_unique<ScheduledSetTracker>(
      fixture.graph.get(), fixture.length_tracker.get());
  fixture.pressure_history_tracker = std::make_unique<PressureHistoryTracker>(
      fixture.scheduled_set_tracker.get(),
      /*working_schedule_constructor=*/nullptr,
      score_recipes::kMaximizeContinuousRegisterOccupancyScore);
  return fixture;
}

// Drive both length and scheduled-set trackers in lockstep, matching
// the production order in ScheduleConstructor::ScheduleByIndex.
static void
ScheduleNodeOnPressureFixture(PressureHistoryTrackerFixture &fixture,
                              ScheduleNode *node) {
  fixture.length_tracker->Schedule(node);
  fixture.scheduled_set_tracker->Schedule(node);
}

// Test 1: Empty-table behavior.
// After construction, total_entries == 0 and prune_count == 0.
static void RunPressureHistoryEmptyShakedown(const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  bool initially_empty =
      fixture.pressure_history_tracker->GetTotalEntries() == 0 &&
      fixture.pressure_history_tracker->PruneCount().lifetime == 0;
  llvm::outs() << "    Empty-table behavior: "
               << (initially_empty ? "PASS\n" : "FAIL\n");
}

// Test 2: First IsDominatedElseRecord from empty inserts; second
// call with the same scores is dominated by what we just inserted
// (equality dominates: prior >= current at equal scores).
static void RunPressureHistoryFirstInsertAndSelfDominanceShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);

  bool first_call_inserted =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakOnlyTestScore(100));
  bool count_one_after_first =
      fixture.pressure_history_tracker->GetTotalEntries() == 1;

  // Same partition, same Score -- prior dominates (lex equality).
  bool second_call_pruned =
      fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakOnlyTestScore(100));
  bool count_unchanged_after_second =
      fixture.pressure_history_tracker->GetTotalEntries() == 1;
  bool prune_count_one =
      fixture.pressure_history_tracker->PruneCount().lifetime == 1;

  bool ok = first_call_inserted && count_one_after_first &&
            second_call_pruned && count_unchanged_after_second &&
            prune_count_one;
  llvm::outs() << "    First insert + self-dominance: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 3: Strict prior dominator. Stage an entry with a strictly
// higher peak Score than the query. IsDominatedElseRecord returns
// true; entry unchanged; prune count incremented.
static void
RunPressureHistoryStrictPriorDominatorShakedown(const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();

  PressureHistoryTracker::Entry strict_dominator;
  strict_dominator.best_score = MakePeakOnlyTestScore(200);
  fixture.pressure_history_tracker->InsertEntryForTest(key, strict_dominator);

  // Query with strictly lower peak. Prior 200 dominates current 100
  // on the single populated slot -> prune.
  bool pruned = fixture.pressure_history_tracker->IsDominatedElseRecord(
      MakePeakOnlyTestScore(100));
  ArrayRef<PressureHistoryTracker::Entry> after =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool bucket_unchanged =
      after.size() == 1 &&
      after[0].best_score == MakePeakOnlyTestScore(200);
  bool count_one =
      fixture.pressure_history_tracker->GetTotalEntries() == 1;
  bool prune_count_one =
      fixture.pressure_history_tracker->PruneCount().lifetime == 1;

  bool ok =
      pruned && bucket_unchanged && count_one && prune_count_one;
  llvm::outs() << "    Strict prior dominator pruning: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 4: Strict update when current is better. Stage an entry
// with a strictly lower peak Score than the query.
// IsDominatedElseRecord returns false; entry's Score is updated to
// the larger value; prune count unchanged.
static void RunPressureHistoryStrictCurrentBetterShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();

  PressureHistoryTracker::Entry strictly_worse_prior;
  strictly_worse_prior.best_score = MakePeakOnlyTestScore(50);
  fixture.pressure_history_tracker->InsertEntryForTest(
      key, strictly_worse_prior);

  // Query with strictly higher current. Current 200 dominates prior
  // 50 -> not pruned; current inserted; Pareto trim removes prior;
  // bucket ends with only the new entry.
  bool not_pruned = !fixture.pressure_history_tracker->IsDominatedElseRecord(
      MakePeakOnlyTestScore(200));
  ArrayRef<PressureHistoryTracker::Entry> after =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool bucket_replaced =
      after.size() == 1 &&
      after[0].best_score == MakePeakOnlyTestScore(200);
  bool count_one =
      fixture.pressure_history_tracker->GetTotalEntries() == 1;
  bool prune_count_zero =
      fixture.pressure_history_tracker->PruneCount().lifetime == 0;

  bool ok =
      not_pruned && bucket_replaced && count_one && prune_count_zero;
  llvm::outs() << "    Strict current-better trims prior + inserts: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 5: Distinct schedule states produce distinct PartitionKeys
// and the table holds them as separate entries. Uses {A} → {A, H}
// (both reachable via valid scheduling order) since H requires A
// scheduled first for ScheduleLengthTracker invariants.
static void
RunPressureHistoryDistinctPartitionsShakedown(const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);

  // Partition 1: {A} scheduled.
  ScheduleNodeOnPressureFixture(fixture, fixture.a);
  bool a_inserted =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakOnlyTestScore(100));

  // Partition 2: {A, H} scheduled.
  ScheduleNodeOnPressureFixture(fixture, fixture.h);
  bool ah_inserted =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakOnlyTestScore(200));

  bool count_two =
      fixture.pressure_history_tracker->GetTotalEntries() == 2;
  bool prune_count_zero =
      fixture.pressure_history_tracker->PruneCount().lifetime == 0;

  bool ok = a_inserted && ah_inserted && count_two && prune_count_zero;
  llvm::outs() << "    Distinct partitions get distinct entries: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Test 6: Hash collision across distinct partitions. Hand-craft
// two PartitionKeys with the same signature but different bitsets.
// DenseMap probing + DenseMapInfo<PartitionKey>::isEqual (which
// compares the full bitset) must keep the entries separate.
static void
RunPressureHistoryHashCollisionShakedown(const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  int n = fixture.graph->Size();

  // Two keys, same signature (42), different bitsets. Bitset sizes
  // match graph.Size() (n >= 2) so neither hits the sentinel sizes.
  PartitionKey key1{42, BitVector(n)};
  key1.scheduled_set.set(0);
  PartitionKey key2{42, BitVector(n)};
  key2.scheduled_set.set(1);

  PressureHistoryTracker::Entry entry1;
  entry1.best_score = MakePeakOnlyTestScore(100);
  PressureHistoryTracker::Entry entry2;
  entry2.best_score = MakePeakOnlyTestScore(200);
  fixture.pressure_history_tracker->InsertEntryForTest(key1, entry1);
  fixture.pressure_history_tracker->InsertEntryForTest(key2, entry2);

  ArrayRef<PressureHistoryTracker::Entry> got1 =
      fixture.pressure_history_tracker->GetBucketForTest(key1);
  ArrayRef<PressureHistoryTracker::Entry> got2 =
      fixture.pressure_history_tracker->GetBucketForTest(key2);
  bool both_present = got1.size() == 1 && got2.size() == 1;
  bool entries_in_correct_buckets =
      both_present && got1[0].best_score == MakePeakOnlyTestScore(100) &&
      got2[0].best_score == MakePeakOnlyTestScore(200);
  bool count_two =
      fixture.pressure_history_tracker->GetTotalEntries() == 2;

  bool ok = both_present && entries_in_correct_buckets && count_two;
  llvm::outs() << "    Hash collision across distinct partitions: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Area test 1: the (peak, area) overload records area on first insert,
// and the same (peak, area) self-dominates (lexicographic >= prunes on
// equality).
static void RunPressureHistoryAreaFirstInsertAndSelfDominanceShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);

  bool inserted = !fixture.pressure_history_tracker->IsDominatedElseRecord(
      MakePeakAreaTestScore(100, 500));
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();
  ArrayRef<PressureHistoryTracker::Entry> bucket =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool area_recorded = bucket.size() == 1 &&
                       bucket[0].best_score ==
                           MakePeakAreaTestScore(100, 500);

  // Same (peak, area) -- prior dominates on every slot (>= on both)
  // so the query is Pareto-dominated.
  bool self_pruned = fixture.pressure_history_tracker->IsDominatedElseRecord(
      MakePeakAreaTestScore(100, 500));
  bool prune_count_one =
      fixture.pressure_history_tracker->PruneCount().lifetime == 1;

  bool ok = inserted && area_recorded && self_pruned && prune_count_one;
  llvm::outs() << "    Area first insert + self-dominance: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Area test 2: same-peak ties broken by area. Prior (100, 500). A
// lower-area query at the same peak is dominated (pruned, entry kept);
// a higher-area query at the same peak is not dominated and updates the
// recorded area (peak stays).
static void RunPressureHistoryAreaTiebreakShakedown(const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();

  PressureHistoryTracker::Entry prior;
  prior.best_score = MakePeakAreaTestScore(100, 500);
  fixture.pressure_history_tracker->InsertEntryForTest(key, prior);

  // Same peak, lower area (300): prior (100, 500) dominates (100,
  // 300) on every slot -> prune.
  bool lower_area_pruned =
      fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakAreaTestScore(100, 300));
  ArrayRef<PressureHistoryTracker::Entry> after_low =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool unchanged =
      after_low.size() == 1 &&
      after_low[0].best_score == MakePeakAreaTestScore(100, 500);

  // Same peak, higher area (700): not dominated; (100, 700)
  // dominates prior (100, 500); Pareto trim drops prior; bucket
  // ends with only the new entry.
  bool higher_area_not_pruned =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakAreaTestScore(100, 700));
  ArrayRef<PressureHistoryTracker::Entry> after_high =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool updated =
      after_high.size() == 1 &&
      after_high[0].best_score == MakePeakAreaTestScore(100, 700);

  bool ok = lower_area_pruned && unchanged && higher_area_not_pruned && updated;
  llvm::outs() << "    Area same-peak Pareto trim: "
               << (ok ? "PASS\n" : "FAIL\n");
}

// Area test 3: Pareto retention of incomparable entries. This is
// the scenario where the prior (lex-collapse) PHT was unsound -- it
// would have pruned the (lower-peak, higher-area) query even though
// neither it nor the (higher-peak, lower-area) prior dominates the
// other on every slot. Pareto keeps both.
//
// Then a third entry that strictly dominates the (200, 0) prior on
// every slot is inserted; Pareto trim removes (200, 0) but leaves
// (100, 9999) -- the third entry doesn't dominate it on area.
static void
RunPressureHistoryAreaIncomparableRetentionShakedown(
    const MachineFunction &mf) {
  auto fixture = BuildPressureHistoryTrackerFixture(mf);
  ScheduleNodeOnPressureFixture(fixture, fixture.a);
  PartitionKey key = fixture.scheduled_set_tracker->GetPartitionKey();

  PressureHistoryTracker::Entry prior;
  prior.best_score = MakePeakAreaTestScore(200, 0);
  fixture.pressure_history_tracker->InsertEntryForTest(key, prior);

  // (100, 9999) vs prior (200, 0): higher area, lower peak. Neither
  // Pareto-dominates the other (each loses on a different slot) --
  // both are kept on the frontier.
  bool incomparable_not_pruned =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakAreaTestScore(100, 9999));
  ArrayRef<PressureHistoryTracker::Entry> after_incomparable =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool both_retained = after_incomparable.size() == 2;

  // (300, 0) vs both: dominates prior (200, 0) on every slot
  // (300>=200, 0>=0). Does NOT dominate (100, 9999) (0 < 9999 on
  // area). Pareto trim removes (200, 0), keeps (100, 9999), inserts
  // (300, 0). Final bucket size 2: {(100, 9999), (300, 0)}.
  bool higher_peak_not_pruned =
      !fixture.pressure_history_tracker->IsDominatedElseRecord(
          MakePeakAreaTestScore(300, 0));
  ArrayRef<PressureHistoryTracker::Entry> after_third =
      fixture.pressure_history_tracker->GetBucketForTest(key);
  bool size_two = after_third.size() == 2;
  bool contains_100_9999 = false;
  bool contains_300_0 = false;
  bool contains_200_0 = false;
  for (const auto &entry : after_third) {
    if (entry.best_score == MakePeakAreaTestScore(100, 9999)) {
      contains_100_9999 = true;
    }
    if (entry.best_score == MakePeakAreaTestScore(300, 0)) {
      contains_300_0 = true;
    }
    if (entry.best_score == MakePeakAreaTestScore(200, 0)) {
      contains_200_0 = true;
    }
  }
  bool pareto_correct = size_two && contains_100_9999 &&
                        contains_300_0 && !contains_200_0;

  bool ok = incomparable_not_pruned && both_retained &&
            higher_peak_not_pruned && pareto_correct;
  llvm::outs() << "    Area incomparable Pareto retention: "
               << (ok ? "PASS\n" : "FAIL\n");
}

void RunPressureHistoryTrackerShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunPressureHistoryTrackerShakedown:\n";
  RunPressureHistoryEmptyShakedown(mf);
  RunPressureHistoryFirstInsertAndSelfDominanceShakedown(mf);
  RunPressureHistoryStrictPriorDominatorShakedown(mf);
  RunPressureHistoryStrictCurrentBetterShakedown(mf);
  RunPressureHistoryDistinctPartitionsShakedown(mf);
  RunPressureHistoryHashCollisionShakedown(mf);
  RunPressureHistoryAreaFirstInsertAndSelfDominanceShakedown(mf);
  RunPressureHistoryAreaTiebreakShakedown(mf);
  RunPressureHistoryAreaIncomparableRetentionShakedown(mf);
}

// Test policies for the history-vs-no-history comparison shakedown.
// Both inherit DfsMinimizeLengthPolicy and override ShouldBoundSearch
// to skip the production LB + occupancy bounds entirely. The two
// variants differ only in whether ShouldBoundSearch consults the
// length history tracker. With LB + occupancy bounds disabled, the
// schedule_call_count gap between the variants is attributable to
// history pruning alone.
//
// ShouldEndSearch is inherited from DfsMinimizeLengthPolicy
// (terminates when best matches the length floor). The DAG used by
// the comparison (BuildHistoryPruneTestDAG) has optimum > floor, so
// end-search never fires and DFS exhausts — leaving room for
// history pruning to demonstrate value.
class TestLengthPolicyNoBoundsNoHistory : public DfsMinimizeLengthPolicy {
 public:
  static bool ShouldBoundSearch(const ScheduleConstructor &,
                                const ScheduleConstructor &,
                                std::optional<ParetoHistoryTracker> &,
                                std::optional<PressureHistoryTracker> &) {
    return false;
  }
};

class TestLengthPolicyNoBoundsWithHistory : public DfsMinimizeLengthPolicy {
 public:
  static bool ShouldBoundSearch(
      const ScheduleConstructor &, const ScheduleConstructor &,
      std::optional<ParetoHistoryTracker> &length_history,
      std::optional<PressureHistoryTracker> &) {
    return length_history->IsDominatedElseInsert();
  }
};

// End-to-end comparison shakedown for length history-based
// domination. Runs DfsSearch on BuildHistoryPruneTestDAG twice —
// once with history pruning, once without — using test policies
// that disable LB and occupancy bounds so the difference between
// the runs isolates history pruning.
//
// Verifies:
//   - Both produce the same best schedule length (soundness — the
//     history prune doesn't lose optimal completions).
//   - The history tracker fired at least one prune (count > 0).
//   - When prunes fired, the history version made strictly fewer
//     Schedule calls (each prune fires at a non-leaf prefix and
//     skips at least one child Schedule call that the no-history
//     version takes).
//
// Neither run forms subgraphs, so the comparison stays stable across
// formation-policy changes.
void RunLengthHistoryDfsComparisonShakedown(const MachineFunction &mf,
                                            const LiveIntervals &lis) {
  llvm::outs() << "  RunLengthHistoryDfsComparisonShakedown:\n";

  auto graph = ScheduleGraph::BuildHistoryPruneTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  DfsSearch<TestLengthPolicyNoBoundsNoHistory> no_hist_search(
      *graph, lis);
  ScheduleConstructor no_hist_best =
      std::move(*no_hist_search.Run().schedule);
  int no_hist_length =
      no_hist_best.GetLengthTracker().GetCurrentCycle();
  int64_t no_hist_calls = no_hist_search.ScheduleCallCount().lifetime;

  DfsSearch<TestLengthPolicyNoBoundsWithHistory> hist_search(
      *graph, lis);
  ScheduleConstructor hist_best = std::move(*hist_search.Run().schedule);
  int hist_length = hist_best.GetLengthTracker().GetCurrentCycle();
  int64_t hist_calls = hist_search.ScheduleCallCount().lifetime;
  int hist_prunes = hist_search.LengthHistoryPruneCount().lifetime;

  llvm::outs() << "    no-history: length=" << no_hist_length
               << " schedule_calls=" << no_hist_calls << "\n";
  llvm::outs() << "    history:    length=" << hist_length
               << " schedule_calls=" << hist_calls
               << " prunes=" << hist_prunes << "\n";

  bool same_length = no_hist_length == hist_length;
  bool prunes_fired = hist_prunes > 0;
  // If prunes fired, calls must be strictly less.
  bool calls_strictly_less_when_pruning =
      !prunes_fired || hist_calls < no_hist_calls;

  llvm::outs() << "    Same best length (soundness): "
               << (same_length ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    History pruning fired (count > 0): "
               << (prunes_fired ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    History calls strictly less when pruning: "
               << (calls_strictly_less_when_pruning ? "PASS\n" : "FAIL\n");
}

// Checks that a search obeys its FinishedOrderCheck, and that it really starts
// over when the check asks for that.
//
// Searches the same graph three times:
//   1. Without a check. This finds the shortest length.
//   2. With a check that rejects the first better order and asks to start over.
//      The second attempt has to go through the same partial orders again. So
//      it finds the shortest length only if the search forgot that it has
//      already been through them. If it didn't, the history would stop it.
//   3. With a check that rejects everything. The search must then return the
//      order it began with.
void RunFinishedOrderCheckShakedown(const MachineFunction &mf,
                                    const LiveIntervals &lis) {
  llvm::outs() << "  RunFinishedOrderCheckShakedown:\n";

  auto graph = ScheduleGraph::BuildSlowInputOrderTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();
  const int input_length =
      graph->GetInputScheduleConstructor().GetScheduleLength();

  // Searches with a check that gives `verdict` for the first `num_to_reject`
  // orders and accepts the rest. Sets `num_checked` to how many orders the
  // search asked about.
  const auto search_length = [&](int num_to_reject,
                                 FinishedOrderVerdict verdict,
                                 int &num_checked) {
    num_checked = 0;
    DfsSearch<TestLengthPolicyNoBoundsWithHistory> search(*graph, lis);
    search.SetFinishedOrderCheck([&](const ScheduleConstructor &) {
      ++num_checked;
      return num_checked <= num_to_reject ? verdict
                                          : FinishedOrderVerdict::kAccept;
    });
    return search.Run().schedule->GetScheduleLength();
  };

  DfsSearch<TestLengthPolicyNoBoundsWithHistory> unchecked_search(*graph, lis);
  const int shortest = unchecked_search.Run().schedule->GetScheduleLength();

  int num_checked_with_restart = 0;
  const int length_after_restart =
      search_length(1, FinishedOrderVerdict::kRejectAndStartOver,
                    num_checked_with_restart);

  int num_checked_all_rejected = 0;
  const int length_if_rejected =
      search_length(std::numeric_limits<int>::max(),
                    FinishedOrderVerdict::kReject, num_checked_all_rejected);

  llvm::outs() << "    input length=" << input_length
               << " without check=" << shortest
               << " after restart=" << length_after_restart
               << " all rejected=" << length_if_rejected << "\n";

  // The graph is made so that this holds. If it didn't, the search would have
  // nothing to offer the check.
  llvm::outs() << "    The search can improve the input: "
               << (shortest < input_length ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    Starting over finds the shortest length: "
               << (length_after_restart == shortest &&
                           num_checked_with_restart >= 2
                       ? "PASS\n"
                       : "FAIL\n");
  llvm::outs() << "    Rejected orders are never returned: "
               << (length_if_rejected == input_length &&
                           num_checked_all_rejected >= 1
                       ? "PASS\n"
                       : "FAIL\n");
}

// =============================================================================
// PressureHistoryTracker DFS comparison shakedown
// =============================================================================
//
// Test policies for pressure-history-vs-no-pressure-history. Both
// inherit DfsMaximizeContinuousOccupancyPolicy and override
// ShouldBoundSearch / ShouldEndSearch to disable production
// bounds. The two variants differ only in whether ShouldBoundSearch
// consults the pressure-history tracker. With production bounds
// off, the schedule_call_count gap between the variants is
// attributable to pressure-history pruning alone.

class TestPressurePolicyNoBoundsNoHistory
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static bool ShouldBoundSearch(const ScheduleConstructor &,
                                const ScheduleConstructor &,
                                std::optional<ParetoHistoryTracker> &,
                                std::optional<PressureHistoryTracker> &) {
    return false;
  }
  static bool ShouldEndSearch(const ScheduleConstructor &,
                              const ScheduleConstructor &) {
    return false;
  }
};

class TestPressurePolicyNoBoundsWithHistory
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static bool ShouldBoundSearch(
      const ScheduleConstructor &, const ScheduleConstructor &,
      std::optional<ParetoHistoryTracker> &,
      std::optional<PressureHistoryTracker> &pressure_history) {
    return pressure_history->IsDominatedElseRecord();
  }
  static bool ShouldEndSearch(const ScheduleConstructor &,
                              const ScheduleConstructor &) {
    return false;
  }
};

// End-to-end comparison shakedown for pressure history-based
// domination. Runs DfsSearch on BuildPressureHistoryPruneTestDAG
// twice — once with history pruning, once without — using test
// policies that inherit DfsMaximizeContinuousOccupancyPolicy (so kMetric =
// score_recipes::kMaximizeContinuousRegisterOccupancyScore) and
// override ShouldBoundSearch / ShouldEndSearch to disable production
// bounds + the IsAtOrAbove end-search. The difference between the
// runs is therefore attributable to pressure-history pruning alone.
// best_'s peak is seeded to a deliberately-bad value (255 VGPRs by
// default) so any synthetic working completion beats it on the
// first IsBetterThan, letting both runs exercise real best-update
// behavior.
//
// Synthetic VGPR pressure is driven via GCNRegisterTracker's
// test mode. Per-node deltas are indexed by topo idx
// (A=0, B=1, C=2, D=3, E=4, F=5):
//
//   A=+1, B=+1, C=+1, D=-1, E=-1, F=-1
//
// VGPR cumulative trace per ordering:
//   [A,B,C,D,E,F]: 1, 2, 3, 2, 1, 0  → peak 3
//   [A,B,C,E,D,F]: 1, 2, 3, 2, 1, 0  → peak 3
//   [A,B,D,C,E,F]: 1, 2, 1, 2, 1, 0  → peak 2
//   [A,C,B,D,E,F]: 1, 2, 3, 2, 1, 0  → peak 3
//   [A,C,B,E,D,F]: 1, 2, 3, 2, 1, 0  → peak 3
//   [A,C,E,B,D,F]: 1, 2, 1, 2, 1, 0  → peak 2
//
// Min peak across orderings = 2 (the optimum under
// kMaximizeContinuousRegisterOccupancyScore: lower peak → higher
// score). Both runs should converge to best_score(peak=2).
// Multiple orderings reach the same partition with different
// running peaks, so prefix-dominance pruning fires at several
// partitions during the with-history run.
//
// Verifies:
//   - Same best score in both runs (soundness — history pruning
//     doesn't lose the peak=2 optimum).
//   - The history tracker fires at least one prune.
//   - With history, schedule_call_count is strictly less than
//     no-history.
void RunPressureHistoryDfsComparisonShakedown(const MachineFunction &mf,
                                              const LiveIntervals &lis) {
  llvm::outs() << "  RunPressureHistoryDfsComparisonShakedown:\n";

  // kMetric is inherited from DfsMaximizeContinuousOccupancyPolicy on both
  // test policies; reference it explicitly here for the post-Run
  // score read.
  constexpr ScoreRecipe kPolicyMetric =
      score_recipes::kMaximizeContinuousRegisterOccupancyScore;

  auto graph = ScheduleGraph::BuildPressureHistoryPruneTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  std::vector<int> vgpr_deltas = {+1, +1, +1, -1, -1, -1};

  DfsSearch<TestPressurePolicyNoBoundsNoHistory> no_hist_search(
      *graph, lis);
  no_hist_search.EnableTestModeForTest(vgpr_deltas);
  ScheduleConstructor no_hist_best =
      std::move(*no_hist_search.Run().schedule);
  int64_t no_hist_calls = no_hist_search.ScheduleCallCount().lifetime;
  int no_hist_score =
      no_hist_best.GetPressureTracker().GetScalarScore(kPolicyMetric);

  DfsSearch<TestPressurePolicyNoBoundsWithHistory> hist_search(
      *graph, lis);
  hist_search.EnableTestModeForTest(vgpr_deltas);
  ScheduleConstructor hist_best = std::move(*hist_search.Run().schedule);
  int64_t hist_calls = hist_search.ScheduleCallCount().lifetime;
  int hist_score =
      hist_best.GetPressureTracker().GetScalarScore(kPolicyMetric);
  int hist_prunes =
      hist_search.PressureHistoryPruneCount().lifetime;

  llvm::outs() << "    no-history: best_score=" << no_hist_score
               << " schedule_calls=" << no_hist_calls << "\n";
  llvm::outs() << "    history:    best_score=" << hist_score
               << " schedule_calls=" << hist_calls
               << " prunes=" << hist_prunes << "\n";

  bool same_score = no_hist_score == hist_score;
  bool prunes_fired = hist_prunes > 0;
  bool calls_strictly_less_when_pruning =
      !prunes_fired || hist_calls < no_hist_calls;

  llvm::outs() << "    Same best score (soundness): "
               << (same_score ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    History pruning fired (count > 0): "
               << (prunes_fired ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    History calls strictly less when pruning: "
               << (calls_strictly_less_when_pruning ? "PASS\n" : "FAIL\n");
}

// Checks that the search decompose uses inside subgraphs goes on after it finds
// an order that meets the occupancy target.
//
// It uses the same graph and VGPR changes as
// RunPressureHistoryDfsComparisonShakedown above. The first order that DFS
// tries, [A,B,C,D,E,F], needs 3 VGPRs, and the best orders need 2. Both are far
// below what any occupancy target allows. So the normal occupancy search stops
// at the first order, and the one for subgraphs has to find one that needs 2.
void RunOccupancyPastTargetShakedown(const MachineFunction &mf,
                                     const LiveIntervals &lis) {
  llvm::outs() << "  RunOccupancyPastTargetShakedown:\n";

  auto graph = ScheduleGraph::BuildPressureHistoryPruneTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();
  const std::vector<int> vgpr_deltas = {+1, +1, +1, -1, -1, -1};

  DfsSearch<DfsMaximizeContinuousOccupancyPolicy> normal_search(*graph, lis);
  normal_search.EnableTestModeForTest(vgpr_deltas);
  const SearchResult normal = normal_search.Run();

  DfsSearch<DfsMaximizeContinuousOccupancyPastTargetPolicy> past_target_search(
      *graph, lis);
  past_target_search.EnableTestModeForTest(vgpr_deltas);
  const SearchResult past_target = past_target_search.Run();

  auto peak_vgprs = [](const SearchResult &result) {
    return static_cast<int>(
        result.schedule->GetPressureTracker().GetPeakVGPRNum());
  };
  bool pass = true;
  auto check = [&](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL") << "\n";
    pass &= ok;
  };
  check("Normal search stops at the occupancy target",
        normal.termination_cause == SearchTerminationCause::kPolicySatisfied);
  check("Normal search keeps the order that needs 3 VGPRs",
        peak_vgprs(normal) == 3);
  check("Search for subgraphs explores every order",
        past_target.termination_cause ==
            SearchTerminationCause::kFullyExplored);
  check("Search for subgraphs finds an order that needs 2 VGPRs",
        peak_vgprs(past_target) == 2);
  if (!pass) {
    report_fatal_error("Occupancy past target check failed");
  }
}

// DFS oracle policy for RunBfsDpVsDfsShakedown. Inherits the
// production occupancy policy but disables two early-exit conditions
// that would prevent the search from reaching the true optimum:
//
//   1. Per-region timeout (nullopt). The synthetic test DAG is tiny
//      so DFS finishes in well under a millisecond, but disabling
//      structurally rather than relying on a numerically-large value.
//   2. ShouldEndSearch's "best meets function occupancy target"
//      short-circuit. The synthetic VGPR deltas are tiny relative to
//      any plausible target, so the first complete schedule found
//      can easily meet target before the optimum is discovered.
//      We want the search to keep going until it has truly visited
//      every reachable partition.
//
// ShouldBoundSearch is left at the production default — its
// score-bound prune is sound and accelerates the search.
class BfsDpVsDfsShakedownOraclePolicy : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static bool ShouldEndSearch(const ScheduleConstructor &,
                              const ScheduleConstructor &) {
    return false;
  }
};

// Same as BfsDpVsDfsShakedownOraclePolicy but with pressure-history
// pruning disabled. Used to isolate how much work is being saved by
// the score-bound prune alone vs. how much depends on history-
// dominance. ShouldBoundSearch is re-derived (not inherited) so it
// doesn't consult the history tracker.
class BfsDpVsDfsShakedownOracleNoHistoryPolicy
    : public DfsMaximizeContinuousOccupancyPolicy {
 public:
  static bool ShouldEndSearch(const ScheduleConstructor &,
                              const ScheduleConstructor &) {
    return false;
  }
  static bool ShouldBoundSearch(
      const ScheduleConstructor &schedule_constructor,
      const ScheduleConstructor &best_schedule_constructor,
      std::optional<ParetoHistoryTracker> & /*length_history*/,
      std::optional<PressureHistoryTracker> & /*pressure_history*/) {
    constexpr ScoreRecipe kMetric =
        score_recipes::kMaximizeContinuousRegisterOccupancyScore;
    return schedule_constructor.GetPressureTracker().GetScalarScore(kMetric) <=
           best_schedule_constructor.GetPressureTracker().GetScalarScore(
               kMetric);
  }
};

// Per-graph driver for the BFS-DP comparison shakedown. Runs:
//   - DFS oracle (continuous metric) — gold-standard optimum.
//   - DFS no-history-prune variant — isolates score-bound prune
//     contribution.
//   - BFS-DP continuous unseeded — finds the optimum from scratch;
//     soundness anchor (must match DFS).
//   - BFS-DP continuous seeded with DFS_continuous - 1 — only the
//     optimum can strictly beat this seed, so BFS-DP must recover
//     exactly the optimum.
//   - BFS-DP continuous seeded with DFS_continuous — under <=
//     semantics, no path strictly beats the optimum; Build returns
//     false. Exercises the "no improvement" path.
//   - BFS-DP integer unseeded — finds the same integer optimum
//     (different metric, but both monotone in peak pressure).
//   - BFS-DP integer seeded with DFS_integer — also no improvement.
//
// Caveat: BFS-DP integer is only guaranteed to match DFS's integer
// score, NOT DFS's continuous score or peak VGPR — multiple
// distinct peaks can fall in the same integer occupancy bracket and
// BFS-DP integer treats them as equivalent.
//
// `graph` is mutated (topo computation + critical paths +
// input-schedule populate); caller retains ownership.
void RunBfsDpVsDfsComparisonOnGraph(StringRef case_name,
                                    ScheduleGraph &graph,
                                    const std::vector<int> &vgpr_deltas,
                                    const LiveIntervals &lis) {
  const GCNSubtarget &st = graph.GetSubtarget();
  llvm::outs() << "  RunBfsDpVsDfsShakedown[" << case_name << "]:\n";

  constexpr ScoreRecipe kContinuous =
      score_recipes::kMaximizeContinuousRegisterOccupancyScore;
  constexpr ScoreRecipe kInteger =
      score_recipes::kMaximizeRegisterOccupancy;

  graph.ValidateAndComputeTopologicalOrder();
  graph.ComputeCriticalPaths();
  graph.PopulateInputScheduleConstructorByTopoOrder();

  // DFS oracle: production policy with timeout + early-exit disabled
  // (see BfsDpVsDfsShakedownOraclePolicy). Pruning stays on; it's
  // sound, so this finds the global optimum.
  DfsSearch<BfsDpVsDfsShakedownOraclePolicy> dfs_search(
      graph, lis,
      /*timeout_us=*/std::nullopt);
  dfs_search.EnableTestModeForTest(vgpr_deltas);
  ScheduleConstructor dfs_best = std::move(*dfs_search.Run().schedule);
  int dfs_continuous =
      dfs_best.GetPressureTracker().GetScalarScore(kContinuous);
  int dfs_integer =
      dfs_best.GetPressureTracker().GetScalarScore(kInteger);
  unsigned dfs_peak =
      dfs_best.GetPressureTracker().GetPeakPressure().getVGPRNum(
          st.hasGFX90AInsts());
  llvm::outs() << "    DFS oracle: peak_vgpr=" << dfs_peak
               << " continuous=" << dfs_continuous
               << " integer=" << dfs_integer
               << " schedule_calls=" << dfs_search.ScheduleCallCount().lifetime
               << " history_prunes="
               << dfs_search.PressureHistoryPruneCount().lifetime
               << "\n";

  // DFS variant with history pruning off — isolates score-bound prune.
  DfsSearch<BfsDpVsDfsShakedownOracleNoHistoryPolicy> dfs_no_history(
      graph, lis,
      /*timeout_us=*/std::nullopt);
  dfs_no_history.EnableTestModeForTest(vgpr_deltas);
  dfs_no_history.Run();
  llvm::outs() << "    DFS oracle (no history pruning): schedule_calls="
               << dfs_no_history.ScheduleCallCount().lifetime << "\n";

  // BFS-DP continuous, unseeded — soundness anchor: must match DFS.
  BfsDpSearch bfs_cont(&graph, BfsDpSettings{kContinuous});
  bfs_cont.EnableTestModeForTest(vgpr_deltas);
  if (!bfs_cont.Run().schedule) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: unseeded BFS-DP continuous found no sink");
  }
  const PartitionDag &bfs_cont_dag = bfs_cont.GetDagForTest();
  int bfs_cont_score = bfs_cont_dag.GetSink()->best_path_bottleneck.score;
  llvm::outs() << "    BFS-DP continuous (unseeded): score="
               << bfs_cont_score
               << " peak_vgpr="
               << bfs_cont_dag.GetSink()
                      ->best_path_bottleneck.register_pressure
                      .getVGPRNum(st.hasGFX90AInsts())
               << " schedule_calls=" << bfs_cont_dag.GetScheduleCallCount()
               << " partitions=" << bfs_cont_dag.GetPartitionNodeCount()
               << " levels=" << bfs_cont_dag.GetCurrentLevel() << "\n";

  // BFS-DP continuous seeded just below the optimum. The optimum is
  // the only target that can strictly beat the seed; this demonstrates
  // pruning at the boundary AND that the optimum is recovered when
  // only it can survive.
  BfsDpSearch bfs_cont_seed_below(&graph,
                                  BfsDpSettings{kContinuous});
  bfs_cont_seed_below.EnableTestModeForTest(vgpr_deltas);
  bfs_cont_seed_below.SetInitialBestScore(dfs_continuous - 1);
  bool bfs_cont_seed_below_found =
      bfs_cont_seed_below.Run().schedule.has_value();
  const PartitionDag &bfs_cont_seed_below_dag =
      bfs_cont_seed_below.GetDagForTest();
  llvm::outs() << "    BFS-DP continuous (seeded=" << (dfs_continuous - 1)
               << " [DFS optimum - 1]): found_improvement="
               << bfs_cont_seed_below_found;
  if (bfs_cont_seed_below_found) {
    llvm::outs() << " score="
                 << bfs_cont_seed_below_dag.GetSink()
                        ->best_path_bottleneck.score;
  }
  llvm::outs() << " schedule_calls="
               << bfs_cont_seed_below_dag.GetScheduleCallCount()
               << " partitions=" << bfs_cont_seed_below_dag.GetPartitionNodeCount()
               << " prunes=" << bfs_cont_seed_below_dag.GetPruneCount()
               << "\n";

  // BFS-DP continuous seeded AT the optimum. <= prunes the optimum
  // too; expect no sink.
  BfsDpSearch bfs_cont_seed_opt(&graph,
                                BfsDpSettings{kContinuous});
  bfs_cont_seed_opt.EnableTestModeForTest(vgpr_deltas);
  bfs_cont_seed_opt.SetInitialBestScore(dfs_continuous);
  bool bfs_cont_seed_opt_found =
      bfs_cont_seed_opt.Run().schedule.has_value();
  llvm::outs() << "    BFS-DP continuous (seeded=" << dfs_continuous
               << " [DFS optimum]): found_improvement="
               << bfs_cont_seed_opt_found
               << " schedule_calls="
               << bfs_cont_seed_opt.GetDagForTest().GetScheduleCallCount()
               << " prunes="
               << bfs_cont_seed_opt.GetDagForTest().GetPruneCount() << "\n";

  // BFS-DP integer, unseeded — same integer optimum, different metric.
  BfsDpSearch bfs_int(&graph, BfsDpSettings{kInteger});
  bfs_int.EnableTestModeForTest(vgpr_deltas);
  if (!bfs_int.Run().schedule) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: unseeded BFS-DP integer found no sink");
  }
  const PartitionDag &bfs_int_dag = bfs_int.GetDagForTest();
  int bfs_int_score = bfs_int_dag.GetSink()->best_path_bottleneck.score;
  unsigned bfs_int_peak =
      bfs_int_dag.GetSink()->best_path_bottleneck.register_pressure
          .getVGPRNum(st.hasGFX90AInsts());
  llvm::outs() << "    BFS-DP integer (unseeded): score=" << bfs_int_score
               << " peak_vgpr=" << bfs_int_peak
               << " schedule_calls=" << bfs_int_dag.GetScheduleCallCount()
               << " partitions=" << bfs_int_dag.GetPartitionNodeCount()
               << " levels=" << bfs_int_dag.GetCurrentLevel() << "\n";

  // BFS-DP integer seeded AT the DFS integer optimum. Expect no sink.
  BfsDpSearch bfs_int_seed_opt(&graph,
                               BfsDpSettings{kInteger});
  bfs_int_seed_opt.EnableTestModeForTest(vgpr_deltas);
  bfs_int_seed_opt.SetInitialBestScore(dfs_integer);
  bool bfs_int_seed_opt_found =
      bfs_int_seed_opt.Run().schedule.has_value();
  llvm::outs() << "    BFS-DP integer (seeded=" << dfs_integer
               << " [DFS optimum]): found_improvement="
               << bfs_int_seed_opt_found
               << " schedule_calls="
               << bfs_int_seed_opt.GetDagForTest().GetScheduleCallCount()
               << " prunes="
               << bfs_int_seed_opt.GetDagForTest().GetPruneCount() << "\n";

  // Schedules for visual inspection.
  llvm::outs() << "    DFS schedule:               ";
  for (const ScheduleNode *n : dfs_best.GetScheduleOrder()) {
    llvm::outs() << " " << n->GetDebugName();
  }
  llvm::outs() << "\n";
  llvm::outs() << "    BFS-DP continuous schedule: ";
  for (const ScheduleNode *n : bfs_cont_dag.GetSchedule()) {
    llvm::outs() << " " << n->GetDebugName();
  }
  llvm::outs() << "\n";
  llvm::outs() << "    BFS-DP integer schedule:    ";
  for (const ScheduleNode *n : bfs_int_dag.GetSchedule()) {
    llvm::outs() << " " << n->GetDebugName();
  }
  llvm::outs() << "\n";

  // Sanity check: replay BFS-DP continuous's recovered schedule and
  // confirm the score matches the DP claim end-to-end.
  ScheduleConstructor replay(graph);
  replay.GetPressureTrackerForTest().EnableTestModeForTest(vgpr_deltas);
  for (const ScheduleNode *n : bfs_cont_dag.GetSchedule()) {
    replay.Schedule(n);
  }
  int replay_score = replay.GetPressureTracker().GetScalarScore(kContinuous);
  bool replay_matches = replay_score == bfs_cont_score;
  llvm::outs() << "    BFS-DP continuous replayed: score=" << replay_score
               << " matches_claim=" << (replay_matches ? "PASS" : "FAIL")
               << "\n";

  // Soundness asserts.
  bool dfs_cont_matches = dfs_continuous == bfs_cont_score;
  bool dfs_int_matches = dfs_integer == bfs_int_score;
  bool seed_below_recovers_optimum =
      bfs_cont_seed_below_found &&
      bfs_cont_seed_below_dag.GetSink()->best_path_bottleneck.score ==
          dfs_continuous;
  llvm::outs() << "    DFS continuous == BFS-DP continuous (unseeded): "
               << (dfs_cont_matches ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    DFS integer == BFS-DP integer (unseeded): "
               << (dfs_int_matches ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    Seeded-with-(DFS optimum - 1) recovers optimum "
                  "(continuous): "
               << (seed_below_recovers_optimum ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    Seeded-with-DFS-optimum found no improvement "
                  "(continuous): "
               << (!bfs_cont_seed_opt_found ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    Seeded-with-DFS-optimum found no improvement "
                  "(integer): "
               << (!bfs_int_seed_opt_found ? "PASS\n" : "FAIL\n");

  if (!replay_matches) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP continuous claimed score does not "
                       "match replay");
  }
  if (!dfs_cont_matches) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP continuous score does not match DFS "
                       "oracle");
  }
  if (!dfs_int_matches) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP integer score does not match DFS "
                       "oracle");
  }
  if (!seed_below_recovers_optimum) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP continuous seeded with DFS optimum - 1 "
                       "failed to recover the optimum");
  }
  if (bfs_cont_seed_opt_found) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP continuous seeded with the DFS optimum "
                       "found a sink, but no strict improvement should "
                       "be possible");
  }
  if (bfs_int_seed_opt_found) {
    report_fatal_error("RunBfsDpVsDfsShakedown[" + case_name +
                       "]: BFS-DP integer seeded with the DFS integer "
                       "optimum found a sink");
  }
}

// Verifies that BFS-DP (PartitionDag) finds the same best continuous-
// occupancy score as the production DFS occupancy search on the same
// synthetic graph and synthetic VGPR deltas. Both algorithms aim at
// the same optimum: the schedule whose worst-pressure edge has the
// lowest pressure. DFS picks by max_pressure_ across the schedule;
// BFS-DP picks by min-along-path edge score. Since
// the continuous occupancy score is monotonically decreasing in
// pressure, "min score along the path" corresponds to "max pressure
// on the path's worst edge" — the same definition of peak — so the
// two algorithms must agree.
void RunBfsDpVsDfsShakedown(const MachineFunction &mf,
                            const LiveIntervals &lis) {
  auto small_graph = ScheduleGraph::BuildPressureHistoryPruneTestDAG(&mf);
  RunBfsDpVsDfsComparisonOnGraph(
      "small", *small_graph,
      /*vgpr_deltas=*/{+1, +1, +1, -1, -1, -1}, lis);

  // Wide case: 16 nodes, cross-edges + pure-parallel chains. Deltas
  // are +/-5 (not +/-1) so the peak VGPR range across orderings
  // (10 .. 35) crosses integer occupancy brackets — otherwise BFS-DP
  // integer would have no signal. Indexed by topo idx (matches
  // creation order in BuildBfsDpWideTestDAG): A=+5, B,C,D,E,M,O=+5,
  // F,G,H,I,N,P=-5, J=0, K=0, L=-5. Sum = 0.
  auto wide_graph = ScheduleGraph::BuildBfsDpWideTestDAG(&mf);
  RunBfsDpVsDfsComparisonOnGraph(
      "wide", *wide_graph,
      /*vgpr_deltas=*/{+5, +5, +5, +5, +5, +5, +5,
                       -5, -5, -5, -5, -5, -5,
                       0, 0, -5},
      lis);
}

// End-to-end check that the occupancy-area tiebreak changes the DFS
// outcome. Runs two DFS searches on BuildAreaTiebreakTestDAG
// (A→B→M→{X,Y}→T) with deltas {+1,+2,0,-1,-2,0}:
//   - a peak-only occupancy policy (oracle variant, fully explored), and
//   - the area-tiebreak policy.
// Every order has VGPR peak 3 (both A,B live at M), so the two agree on
// the primary objective. After M, X-first lingers at 2 and Y-first
// drops to 1; X is created first, so the peak-only search settles on
// the lower-area X-first order while the area policy finds the higher-
// area Y-first order. Verifies same peak (no primary regression) and a
// strictly higher area from the tiebreak.
void RunDfsAreaTiebreakShakedown(const MachineFunction &mf,
                                 const LiveIntervals &lis) {
  llvm::outs() << "  RunDfsAreaTiebreakShakedown:\n";

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  std::vector<int> vgpr_deltas = {+1, +2, 0, -1, -2, 0};

  // Peak-only baseline (BfsDpVsDfsShakedownOraclePolicy inherits the
  // occupancy policy with ShouldEndSearch disabled so it explores fully).
  DfsSearch<BfsDpVsDfsShakedownOraclePolicy> plain_search(*graph, lis);
  plain_search.EnableTestModeForTest(vgpr_deltas);
  ScheduleConstructor plain_best = std::move(*plain_search.Run().schedule);
  int plain_peak =
      plain_best.GetPressureTracker().GetContinuousOccupancyScore();
  int64_t plain_area =
      plain_best.GetPressureTracker().GetContinuousOccupancyArea();

  DfsSearch<DfsMaximizeContinuousOccupancyThenAreaPolicy> area_search(
      *graph, lis);
  area_search.EnableTestModeForTest(vgpr_deltas);
  ScheduleConstructor area_best = std::move(*area_search.Run().schedule);
  int area_peak =
      area_best.GetPressureTracker().GetContinuousOccupancyScore();
  int64_t area_area =
      area_best.GetPressureTracker().GetContinuousOccupancyArea();

  llvm::outs() << "    peak-only: peak_score=" << plain_peak
               << " area=" << plain_area << "\n";
  llvm::outs() << "    area:      peak_score=" << area_peak
               << " area=" << area_area << "\n";

  bool same_peak = plain_peak == area_peak;
  bool area_strictly_better = area_area > plain_area;
  llvm::outs() << "    Same optimal peak (no primary regression): "
               << (same_peak ? "PASS\n" : "FAIL\n");
  llvm::outs() << "    Area tiebreak strictly improves area at equal peak: "
               << (area_strictly_better ? "PASS\n" : "FAIL\n");
}

// Verifies ScheduleLengthTracker::GetLengthLowerBound against hand-
// computed expected sequences on two synthetic DAGs. Builds both
// graphs internally — this shakedown is self-contained and does not
// depend on any region-level graph.
void RunLengthLowerBoundShakedown(const MachineFunction &mf) {
  // Primary test DAG (BuildTestDAG): topo order [A, H, C, D, E, F, G],
  // latencies per BuildTestDAG's header, giving expected LB sequence
  // {7, 10, 10, 10, 10, 10, 10, 10}. Single 7->10 transition at the
  // first Schedule (A's contribution 0+9+1=10 dominates everything
  // afterward; final length is also 10).
  // Graph scalars: cp_length=9 (cp[A]), length_floor=max(7, 10)=10.
  {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    const int expected_lb[] = {7, 10, 10, 10, 10, 10, 10, 10};
    CheckOneLengthLowerBoundRun(*graph, expected_lb,
                                /*expected_cp_length=*/9,
                                /*expected_graph_length_floor=*/10,
                                "BuildTestDAG");
  }

  // Dedicated-for-LB DAG: chosen so the LB transitions multiple
  // times via both terms of the formula. Topo order [N0..N5],
  // expected sequence {6, 10, 10, 10, 11, 12, 12}. Three transitions:
  // 6->10 (2nd term kicks in via N0), 10->11 (1st term overtakes due
  // to bubble at N3), 11->12 (2nd term jumps via N4).
  // Graph scalars: cp_length=9 (cp[N0]), length_floor=max(6, 10)=10.
  // (Floor is loose vs final length 12 because graph isn't a chain.)
  {
    auto graph = ScheduleGraph::BuildLengthLowerBoundTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();
    const int expected_lb[] = {6, 10, 10, 10, 11, 12, 12};
    CheckOneLengthLowerBoundRun(*graph, expected_lb,
                                /*expected_cp_length=*/9,
                                /*expected_graph_length_floor=*/10,
                                "BuildLengthLowerBoundTestDAG");
  }
}

// Checks that the schedule length model counts the cycles each instruction
// makes its wave wait before the next issue
// (ScheduleNode::GetCyclesUntilNextIssue), and that the graph adds up each
// unit's issue cycles. Uses the small graph from BuildIssueCyclesTestDAG in
// two cases, each with one timing model's numbers:
//   1. Default timing model: every instruction 1 issue cycle and 1 cycle
//      until next issue.
//   2. Measured timing model:
//        - F1 and F2 (v_fma_f64): 4 issue cycles on the vector ALU, so 4
//          cycles until next issue (measured: the wave issues nothing else
//          meanwhile).
//        - L (ds_read_b128): 8 issue cycles on the LDS, but still 1 cycle
//          until next issue, because the model gives every non-vector
//          instruction 1. So the LDS stays busy after L while the wave goes
//          on.
// In each case it checks, against numbers worked out by hand in the
// comments below:
//   - each unit's total issue cycles (ScheduleGraph::GetTotalIssueCyclesByUnit);
//   - the graph length floor (ScheduleGraph::GetGraphLengthFloor);
//   - start cycles and two orders' lengths from ScheduleLengthTracker;
//   - that the tracker's lower bound never exceeds the final length, at
//     every step of all 12 valid orders. The search prunes a partial
//     schedule whose lower bound is too long, so a bound above the real
//     length would throw away good schedules.
void RunIssueCyclesShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunIssueCyclesShakedown:\n";

  // Schedules `names` in order on a fresh tracker; returns the length.
  auto length_of = [](const ScheduleGraph &graph,
                       ArrayRef<const char *> names) {
    ScheduleLengthTracker tracker(graph);
    for (const char *name : names) {
      tracker.Schedule(&graph.GetNodeByDebugName(name));
    }
    return tracker.GetCurrentCycle();
  };

  auto report = [](StringRef label, bool ok) {
    llvm::outs() << "    " << label << ": " << (ok ? "PASS\n" : "FAIL\n");
  };

  // The units BuildIssueCyclesTestDAG uses.
  constexpr int kVectorAluUnit = 1;
  constexpr int kLdsUnit = 2;

  // Gives the named nodes their issue cycles on one unit and their cycles
  // until next issue, as SetIssueCyclesFromSchedModel would from a timing
  // model. Call before ComputeCriticalPaths, which adds these up.
  auto set_timing = [](ScheduleGraph &graph, ArrayRef<StringRef> names,
                       UnitIssueCycles unit_issue_cycles,
                       int cycles_until_next_issue) {
    for (ScheduleNode &node : graph.Nodes()) {
      if (is_contained(names, node.GetDebugName())) {
        node.SetUnitIssueCycles(unit_issue_cycles);
        node.SetCyclesUntilNextIssue(cycles_until_next_issue);
      }
    }
  };

  // Each unit's total issue cycles in the graph; 0 for a unit nothing uses.
  auto unit_total = [](const ScheduleGraph &graph, int unit) {
    ArrayRef<int> totals = graph.GetTotalIssueCyclesByUnit();
    if (unit >= static_cast<int>(totals.size())) {
      return 0;
    }
    return totals[unit];
  };

  // Schedules every order of BuildIssueCyclesTestDAG's middle nodes that keeps
  // L before M (M depends on L). At each prefix the lower bound must not
  // exceed the order's final length, and after the last node it must equal
  // it. Returns whether that held; `orders` gets the number of orders.
  auto bound_never_above_length = [&](const ScheduleGraph &graph,
                                      int &orders) {
    std::vector<const char *> middle = {"F1", "F2", "L", "M"};
    std::sort(middle.begin(), middle.end(),
              [](const char *a, const char *b) { return StringRef(a) < b; });
    bool bound_ok = true;
    orders = 0;
    do {
      auto position = [&](StringRef name) {
        return std::find_if(middle.begin(), middle.end(),
                            [&](const char *n) { return name == n; }) -
               middle.begin();
      };
      if (position("M") < position("L")) {
        continue;
      }
      ++orders;

      std::vector<const char *> order = {"E"};
      order.insert(order.end(), middle.begin(), middle.end());
      order.push_back("X");
      const int final_length = length_of(graph, order);

      ScheduleLengthTracker tracker(graph);
      for (const char *name : order) {
        bound_ok = bound_ok && tracker.GetLengthLowerBound() <= final_length;
        tracker.Schedule(&graph.GetNodeByDebugName(name));
      }
      bound_ok = bound_ok && tracker.GetLengthLowerBound() == final_length;
    } while (std::next_permutation(
        middle.begin(), middle.end(),
        [](const char *a, const char *b) { return StringRef(a) < b; }));
    return bound_ok;
  };

  // --- Case 1: default timing model ---
  // Every instruction has 1 issue cycle on its unit and 1 cycle until next
  // issue, so the wave can issue one instruction per cycle. Start cycles of
  // two orders, by hand (E is always at 0; an instruction starts when the
  // wave can issue again and its inputs are ready):
  //   E F1 F2 L M X: F1 at 1, F2 2, L 3, M 8 (L + 5), X 9: length 10.
  //   E L F1 F2 M X: L at 1, F1 2, F2 3, M 6 (L + 5), X 7 (F2 + 4):
  //     length 8. Issuing the load first hides its latency.
  // (The length is X's start + 1, for the cycle X itself takes.)
  {
    // The graph comes with case 1's timing. ComputeCriticalPaths also
    // computes the unit totals and the floor checked below.
    auto graph = ScheduleGraph::BuildIssueCyclesTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();

    // Unit totals: F1, F2 and M use the vector ALU, 1 cycle each; L uses the
    // LDS, 1 cycle.
    report("default model: vector ALU total 3, LDS total 1",
           unit_total(*graph, kVectorAluUnit) == 3 &&
               unit_total(*graph, kLdsUnit) == 1);

    // Floor: no order can be shorter than the larger of
    //   - issuing all 6 nodes, 1 cycle each: 6;
    //   - the longest latency chain, E-L-M-X, 1 + 5 + 1 = 7 cycles, plus 1
    //     for X itself: 8.
    report("default model: floor 8", graph->GetGraphLengthFloor() == 8);

    // F2 doesn't use F1's result, and F1 lets the wave issue again 1 cycle
    // later, so F2 starts right after F1.
    ScheduleLengthTracker tracker(*graph);
    for (const char *name : {"E", "F1", "F2"}) {
      tracker.Schedule(&graph->GetNodeByDebugName(name));
    }
    report("default model: F2 right after F1, at cycle 2",
           tracker.GetScheduledCycle(&graph->GetNodeByDebugName("F2")) == 2);

    // The two orders worked out above.
    report("default model: load last: length 10",
           length_of(*graph, {"E", "F1", "F2", "L", "M", "X"}) == 10);
    report("default model: load first: length 8",
           length_of(*graph, {"E", "L", "F1", "F2", "M", "X"}) == 8);

    // The lower bound, at every step of every order (see
    // bound_never_above_length).
    int orders = 0;
    bool bound_ok = bound_never_above_length(*graph, orders);
    report("default model: lower bound <= length in all " +
               std::to_string(orders) + " orders",
           bound_ok && orders == 12);
  }

  // --- Case 2: measured timing model ---
  // F1 and F2 (v_fma_f64): 4 issue cycles on the vector ALU and 4 cycles
  // until next issue. L (ds_read_b128): 8 issue cycles on the LDS, but 1
  // cycle until next issue. Start cycles by hand (E is always at 0):
  //   E F1 L: F1 at 1, so L can't start until cycle 5 (in case 1, 2).
  //   E L F1 M F2 X: L at 1, F1 2 (L's 8 LDS cycles don't delay the wave),
  //     M 6, F2 7, X 11: length 12. With the load first, the 5 cycles
  //     waiting for its result overlap F1's 4.
  //   E F1 L M F2 X: F1 at 1, L 5, M 10, F2 11, X 15: length 16.
  {
    // Change F1, F2 and L to case 2's timing before ComputeCriticalPaths,
    // which adds it up.
    auto graph = ScheduleGraph::BuildIssueCyclesTestDAG(&mf);
    set_timing(*graph, {"F1", "F2"}, {kVectorAluUnit, 4}, 4);
    set_timing(*graph, {"L"}, {kLdsUnit, 8}, 1);
    graph->ValidateAndComputeTopologicalOrder();
    graph->ComputeCriticalPaths();

    // Unit totals: vector ALU 4 (F1) + 4 (F2) + 1 (M) = 9; LDS 8 (L).
    report("measured model: vector ALU total 9, LDS total 8",
           unit_total(*graph, kVectorAluUnit) == 9 &&
               unit_total(*graph, kLdsUnit) == 8);

    // Floor: no order can be shorter than the larger of
    //   - issuing all 6 nodes one after another, each taking its cycles
    //     until next issue: E 1 + F1 4 + F2 4 + L 1 + M 1 + X 1 = 12;
    //   - the longest latency chain plus 1: 8, as in case 1.
    report("measured model: floor 12", graph->GetGraphLengthFloor() == 12);

    // With nothing scheduled, the tracker's lower bound is the same 12: the
    // wave still has to issue every node.
    ScheduleLengthTracker tracker(*graph);
    report("measured model: lower bound 12 before scheduling",
           tracker.GetLengthLowerBound() == 12);

    // L doesn't use F1's result, but the wave can't issue anything until
    // F1's 4 cycles have passed, so L starts at 1 + 4 = 5.
    for (const char *name : {"E", "F1", "L"}) {
      tracker.Schedule(&graph->GetNodeByDebugName(name));
    }
    report("measured model: L after F1 starts at cycle 5",
           tracker.GetScheduledCycle(&graph->GetNodeByDebugName("L")) == 5);

    // The other way round, L's 8 cycles on the LDS don't delay the wave: F1
    // after L starts at 2.
    ScheduleLengthTracker load_first(*graph);
    for (const char *name : {"E", "L", "F1"}) {
      load_first.Schedule(&graph->GetNodeByDebugName(name));
    }
    report("measured model: F1 after L starts at cycle 2",
           load_first.GetScheduledCycle(&graph->GetNodeByDebugName("F1")) == 2);

    // The two full orders worked out above.
    report("measured model: load before the fma: length 12",
           length_of(*graph, {"E", "L", "F1", "M", "F2", "X"}) == 12);
    report("measured model: load after the fma: length 16",
           length_of(*graph, {"E", "F1", "L", "M", "F2", "X"}) == 16);

    // Undo: after unscheduling L and F1, the tracker must match a fresh one
    // that scheduled only E (same current cycle, same lower bound). This
    // checks that Unschedule gives back F1's 4 cycles.
    tracker.Unschedule(&graph->GetNodeByDebugName("L"));
    tracker.Unschedule(&graph->GetNodeByDebugName("F1"));
    ScheduleLengthTracker fresh(*graph);
    fresh.Schedule(&graph->GetNodeByDebugName("E"));
    report("measured model: undo restores cycle and bound",
           tracker.GetCurrentCycle() == fresh.GetCurrentCycle() &&
               tracker.GetLengthLowerBound() == fresh.GetLengthLowerBound());

    // The lower bound, at every step of every order (see
    // bound_never_above_length).
    int orders = 0;
    bool bound_ok = bound_never_above_length(*graph, orders);
    report("measured model: lower bound <= length in all " +
               std::to_string(orders) + " orders",
           bound_ok && orders == 12);
  }
}

// Tests RegisterTracker by scheduling the first region's instructions in
// topo order and printing pressure at each step.
void RunRegisterTrackerShakedown(ScheduleGraph &graph) {
  SmallVector<ScheduleNode *> nodes(graph.GetTopoOrder().begin(),
                                    graph.GetTopoOrder().end());
  const MachineFunction &mf = graph.GetMachineFunction();
  RegisterTracker tracker(nodes, mf.getRegInfo(),
                          *mf.getSubtarget().getRegisterInfo());

  llvm::outs() << "  Register pressure trace (topo order):\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    llvm::outs() << "    " << node->ToString() << "\n";
    tracker.Schedule(node);
    llvm::outs() << "      " << tracker.DescribeRegOps(node) << "\n";
    llvm::outs() << "      -> SGPR="
                 << tracker.GetCurrentRegisterPressure(RegType::kSGPR)
                 << " VGPR="
                 << tracker.GetCurrentRegisterPressure(RegType::kVGPR)
                 << "\n";
  }
  llvm::outs() << "  Peak: SGPR="
               << tracker.GetPeakRegisterPressure(RegType::kSGPR)
               << " VGPR="
               << tracker.GetPeakRegisterPressure(RegType::kVGPR) << "\n";
}

// Tests GCNRegisterTracker by scheduling the first region's instructions in
// topo order (printing pressure at each step), then unscheduling everything
// in reverse order (also printing pressure), and verifying that pressure
// returns to zero.
void RunGCNRegisterTrackerShakedown(ScheduleGraph &graph) {
  SmallVector<ScheduleNode *> nodes(graph.GetTopoOrder().begin(),
                                    graph.GetTopoOrder().end());
  // Opt into pressure history because this shakedown reads
  // GetPressureHistory() to cross-check against expected_history.
  GCNRegisterTracker tracker(graph, /*track_pressure_history=*/true);

  // --- Forward pass: schedule in topo order ---
  // Capture cur_pressure_ after each Schedule call so we can
  // cross-check against pressure_history_ entry-by-entry below.
  SmallVector<GCNRegPressure> expected_history;
  llvm::outs() << "  GCN register pressure trace (topo order):\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    tracker.Schedule(node);
    expected_history.push_back(tracker.GetCurrentPressure());
    llvm::outs() << "    " << node->ToString() << "\n";
    llvm::outs() << "      " << tracker.DescribeRegOps(node) << "\n";
    llvm::outs() << "      " << tracker.DescribePressure() << "\n";
  }

  llvm::outs() << "  Occupancy: register_only="
               << tracker.GetRegisterOnlyOccupancy()
               << " all_factors_region_only="
               << tracker.GetAllFactorsRegionOnlyOccupancy()
               << "\n";

  // --- Verify pressure_history_ matches expected, entry by entry ---
  ArrayRef<GCNRegPressure> history = tracker.GetPressureHistory();
  bool history_match =
      history.size() == expected_history.size();
  for (size_t i = 0; history_match && i < history.size(); ++i) {
    if (!(history[i] == expected_history[i])) {
      history_match = false;
    }
  }
  llvm::outs() << "  pressure_history_ matches per-step cur_pressure_ "
                  "(length " << history.size() << "): "
               << (history_match ? "PASS\n" : "FAIL\n");

  // --- Reverse pass: unschedule in reverse topo order ---
  llvm::outs() << "  GCN register pressure trace (unschedule):\n";
  for (int i = static_cast<int>(nodes.size()) - 1; i >= 0; --i) {
    tracker.Unschedule(nodes[i]);
    llvm::outs() << "    undo " << nodes[i]->ToString() << "\n";
    llvm::outs() << "      " << tracker.DescribePressure() << "\n";
  }

  // --- Verify round-trip ---
  const GCNRegPressure &final_pressure = tracker.GetCurrentPressure();
  const GCNRegPressure &final_peak = tracker.GetPeakPressure();
  bool pass = (final_pressure.getSGPRNum() == 0 &&
               final_pressure.getVGPRNum(false) == 0 &&
               final_peak.getSGPRNum() == 0 &&
               final_peak.getVGPRNum(false) == 0 &&
               tracker.GetLiveRegs().empty() &&
               tracker.GetPressureHistory().empty());
  llvm::outs() << "  Round-trip result: "
               << tracker.DescribePressure()
               << "  live_regs=" << tracker.GetLiveRegs().size()
               << "  pressure_history_size="
               << tracker.GetPressureHistory().size()
               << (pass ? "  PASS" : "  FAIL") << "\n";
  if (!pass) {
    report_fatal_error("GCNRegisterTracker round-trip test failed: "
                       "state did not return to zero after full unschedule");
  }
}

// Check the running total of occupancy scores as we schedule and undo
// instructions. Score each step's live registers with the region's model
// so the expected total uses the same register buffers as the search.
void RunOccupancyAreaTrackingShakedown(ScheduleGraph &graph) {
  llvm::outs() << "  Occupancy-area tracking shakedown:\n";
  const RegisterOccupancyModel &model = graph.GetRegisterOccupancyModel();
  GCNRegisterTracker tracker(graph);

  SmallVector<ScheduleNode *> nodes(graph.GetTopoOrder().begin(),
                                    graph.GetTopoOrder().end());

  // Forward: schedule in topo order. After each step the tracker's
  // area must equal the running sum of per-step continuous scores.
  // Proxies don't accumulate (no pressure change), so contrib is 0
  // for them — matching the tracker's real-node-only accumulation.
  SmallVector<int> contrib;
  int64_t expected_area = 0;
  bool forward_ok = true;
  for (ScheduleNode *node : nodes) {
    tracker.Schedule(node);
    int step = 0;
    if (node->IsSchedulingUnit()) {
      step = model.GetContinuousScore(tracker.GetCurrentPressure());
    }
    contrib.push_back(step);
    expected_area += step;
    if (tracker.GetContinuousOccupancyArea() != expected_area) {
      forward_ok = false;
    }
  }
  llvm::outs() << "    forward area == sum of per-step score (area="
               << tracker.GetContinuousOccupancyArea() << "): "
               << (forward_ok ? "PASS\n" : "FAIL\n");

  // Reverse: unschedule in reverse order. Each Unschedule subtracts
  // its step's contribution; area must track the prefix sum and reach
  // 0 once everything is unscheduled.
  bool reverse_ok = true;
  for (int i = static_cast<int>(nodes.size()) - 1; i >= 0; --i) {
    tracker.Unschedule(nodes[i]);
    expected_area -= contrib[i];
    if (tracker.GetContinuousOccupancyArea() != expected_area) {
      reverse_ok = false;
    }
  }
  bool back_to_zero = tracker.GetContinuousOccupancyArea() == 0;
  llvm::outs() << "    reverse area round-trips to 0: "
               << ((reverse_ok && back_to_zero) ? "PASS\n" : "FAIL\n");
  if (!(forward_ok && reverse_ok && back_to_zero)) {
    report_fatal_error("Occupancy-area tracking shakedown failed");
  }
}

// Verifies GCNRegisterTracker's VGPR-spill-area accumulation
// (GetVGPRSpillArea): vgpr_spill_area_ is the running sum, over
// scheduling steps, of GetCurVGPRCountAboveSpillCap (count of VGPRs
// over the floor's VGPR cap), and Unschedule subtracts each step
// back out exactly (round-trips to 0). Recomputes each step's
// expected contribution independently from the synthetic delta
// sequence and the floor-derived spill cap.
//
// Self-contained, parameter-independent:
//   - Builds BuildAreaTiebreakTestDAG (6 nodes, known shape).
//   - Drives pressure via GCNRegisterTracker's test mode with a
//     hand-designed delta sequence chosen to push the running VGPR
//     above the cap on step 2-3 and back below it for steps 4-6.
//   - Forces the spill cap via SetOccupancyFloorForTest so the
//     test doesn't depend on the live MF's launch attributes.
void RunVGPRSpillAreaAccumulatorShakedown(const MachineFunction &mf) {
  llvm::outs() << "  VGPR-spill-area accumulator shakedown:\n";
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();

  GCNRegisterTracker tracker(*graph);

  // Force floor=8 -> spill_cap=getMaxNumVGPRs(8)=32 on gfx9. The
  // override decouples this test from the live MF's launch
  // attributes; without it, floor=1 -> cap=256 and the deltas below
  // would never cross the cap.
  constexpr unsigned kTestFloor = 8;
  tracker.SetOccupancyFloorForTest(kTestFloor);
  const unsigned spill_cap = st.getMaxNumVGPRs(kTestFloor);
  llvm::outs() << "    floor=" << kTestFloor
               << " vgpr spill cap=" << spill_cap << "\n";

  // Deltas indexed by topo index (BuildAreaTiebreakTestDAG topo
  // matches creation order A,B,M,X,Y,T). Chosen to put the running
  // VGPR above the cap on steps B/M and back below on X/Y/T, so the
  // accumulator picks up a non-zero contribution on multiple steps
  // and then is "fixed" thereafter:
  //   A(+10):   10 -> above_cap=0,  acc=0
  //   B(+25):   35 -> above_cap=3,  acc=3
  //   M(+0):    35 -> above_cap=3,  acc=6
  //   X(-15):   20 -> above_cap=0,  acc=6
  //   Y(-10):   10 -> above_cap=0,  acc=6
  //   T(-10):    0 -> above_cap=0,  acc=6
  std::vector<int> vgpr_deltas = {+10, +25, 0, -15, -10, -10};
  tracker.EnableTestModeForTest(vgpr_deltas);

  SmallVector<ScheduleNode *> nodes(graph->GetTopoOrder().begin(),
                                    graph->GetTopoOrder().end());

  // Forward: Schedule each node in topo order. After each step,
  // tracker.GetVGPRSpillArea() must equal the running sum of
  // max(0, running_vgpr - spill_cap) over all steps so far.
  // running_vgpr is computed directly from the deltas -- independent
  // of the tracker.
  SmallVector<int> contrib;
  int64_t expected_area = 0;
  int running_vgpr = 0;
  bool forward_ok = true;
  for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
    ScheduleNode *node = nodes[i];
    tracker.Schedule(node);
    running_vgpr += vgpr_deltas[node->GetTopoIndex()];
    int step =
        (running_vgpr > static_cast<int>(spill_cap))
            ? (running_vgpr - static_cast<int>(spill_cap))
            : 0;
    contrib.push_back(step);
    expected_area += step;
    if (tracker.GetVGPRSpillArea() != expected_area) {
      forward_ok = false;
    }
  }
  llvm::outs() << "    forward area == sum of per-step above-cap "
                  "count (area="
               << tracker.GetVGPRSpillArea() << "): "
               << (forward_ok ? "PASS\n" : "FAIL\n");

  // Reverse: Unschedule in reverse order. Each Unschedule subtracts
  // its step's contribution; area must reach 0.
  bool reverse_ok = true;
  for (int i = static_cast<int>(nodes.size()) - 1; i >= 0; --i) {
    tracker.Unschedule(nodes[i]);
    expected_area -= contrib[i];
    if (tracker.GetVGPRSpillArea() != expected_area) {
      reverse_ok = false;
    }
  }
  bool back_to_zero = tracker.GetVGPRSpillArea() == 0;
  llvm::outs() << "    reverse area round-trips to 0: "
               << ((reverse_ok && back_to_zero) ? "PASS\n" : "FAIL\n");

  tracker.ClearTargetAndFloorOverridesForTest();
  if (!(forward_ok && reverse_ok && back_to_zero)) {
    report_fatal_error("VGPR-spill-area accumulator shakedown failed");
  }
}

// Tests the ScoreDimension::kVgprSpillArea dispatch on
// GCNRegisterTracker::GetScalarScore (the production single-slot
// path) and ScheduleConstructor::GetScore (which feeds the dim
// through its GetScoreDimensionValue private dispatch). Verifies:
//   - The pressure tracker's scalar score for kVgprSpillArea Min
//     equals -GetVGPRSpillArea() (Min polarity inverts).
//   - The pressure tracker's scalar score for kVgprSpillArea Max
//     equals +GetVGPRSpillArea().
//   - SC's GetScore on a kVgprSpillArea Min recipe equals a Score
//     constructed directly from -raw, exercising the SC-side
//     dispatch path end-to-end.
//
// Drives a known non-zero spill area via the same test-mode delta
// sequence and floor override the accumulator shakedown uses, so
// the expected value is computable directly from the deltas.
void RunVGPRSpillAreaScoreDispatchShakedown(const MachineFunction &mf) {
  llvm::outs() << "  VGPR-spill-area score-dispatch shakedown:\n";

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  ScheduleConstructor sc(*graph);
  auto &tracker = sc.GetPressureTrackerForTest();

  // Same setup as RunVGPRSpillAreaAccumulatorShakedown -- floor=8 gives
  // spill_cap=32 on gfx9; the delta sequence below pushes the running
  // VGPR above the cap on steps B/M and accumulates spill area = 6.
  constexpr unsigned kTestFloor = 8;
  tracker.SetOccupancyFloorForTest(kTestFloor);
  std::vector<int> vgpr_deltas = {+10, +25, 0, -15, -10, -10};
  tracker.EnableTestModeForTest(vgpr_deltas);

  SmallVector<ScheduleNode *> nodes(graph->GetTopoOrder().begin(),
                                    graph->GetTopoOrder().end());
  for (ScheduleNode *node : nodes) {
    sc.Schedule(node);
  }

  const int64_t raw_area = tracker.GetVGPRSpillArea();
  llvm::outs() << "    accumulated spill area=" << raw_area << "\n";

  constexpr ScoreRecipe kSpillAreaMin{{
      MetricSlot{ScoreDimension::kVgprSpillArea, Polarity::kMinimize},
  }};
  constexpr ScoreRecipe kSpillAreaMax{{
      MetricSlot{ScoreDimension::kVgprSpillArea, Polarity::kMaximize},
  }};

  const int scalar_min = tracker.GetScalarScore(kSpillAreaMin);
  const int scalar_max = tracker.GetScalarScore(kSpillAreaMax);
  const Score sc_score_min = sc.GetScore(kSpillAreaMin);
  const Score expected_score_min =
      Score::Make({Score::Lower(raw_area)});

  bool min_ok = scalar_min == -static_cast<int>(raw_area);
  bool max_ok = scalar_max == static_cast<int>(raw_area);
  bool sc_ok = sc_score_min == expected_score_min;

  llvm::outs() << "    GCNRegisterTracker::GetScalarScore Min == -raw: "
               << (min_ok ? "PASS" : "FAIL") << "\n";
  llvm::outs() << "    GCNRegisterTracker::GetScalarScore Max == +raw: "
               << (max_ok ? "PASS" : "FAIL") << "\n";
  llvm::outs() << "    ScheduleConstructor::GetScore Min == expected: "
               << (sc_ok ? "PASS" : "FAIL") << "\n";

  tracker.ClearTargetAndFloorOverridesForTest();
  if (!(min_ok && max_ok && sc_ok)) {
    report_fatal_error(
        "VGPR-spill-area score-dispatch shakedown failed");
  }
}

// Tests GCNRegisterTracker::GetPeakVGPRCountAboveSpillCap: unlike the
// spill-area accumulator, this is a peak-style reading with no running
// sum -- it is max(0, GetPeakVGPRNum - getMaxNumVGPRs(floor)), where
// GetPeakVGPRNum reads the high-water mark max_pressure_. Verifies:
//   - Forward: after each step, the peak-above-cap count equals
//     max(0, running_peak - spill_cap), where running_peak is the max
//     running VGPR over all steps so far -- computed directly from the
//     deltas, independent of the tracker.
//   - Reverse: Unschedule restores each step's saved max_pressure_, so
//     the peak-above-cap count round-trips back to 0.
//
// Self-contained, parameter-independent: same BuildAreaTiebreakTestDAG,
// floor override, and delta sequence as the spill-area accumulator
// shakedown. The deltas push the running VGPR to a peak of 35 on step
// B and hold the high-water mark there through the descent, so the
// peak-above-cap count rises to 35-32=3 and stays until Unschedule
// unwinds max_pressure_ below the cap.
void RunVGPRSpillPeakAccessorShakedown(const MachineFunction &mf) {
  llvm::outs() << "  VGPR-spill-peak accessor shakedown:\n";
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();

  GCNRegisterTracker tracker(*graph);

  // Force floor=8 -> spill_cap=getMaxNumVGPRs(8)=32 on gfx9, matching
  // the spill-area accumulator shakedown so the deltas cross the cap.
  constexpr unsigned kTestFloor = 8;
  tracker.SetOccupancyFloorForTest(kTestFloor);
  const unsigned spill_cap = st.getMaxNumVGPRs(kTestFloor);
  llvm::outs() << "    floor=" << kTestFloor
               << " vgpr spill cap=" << spill_cap << "\n";

  // Same delta sequence as the accumulator shakedown. Running VGPR:
  //   A(+10): 10  peak=10  above=0
  //   B(+25): 35  peak=35  above=3
  //   M(+0):  35  peak=35  above=3
  //   X(-15): 20  peak=35  above=3   (high-water mark holds)
  //   Y(-10): 10  peak=35  above=3
  //   T(-10):  0  peak=35  above=3
  std::vector<int> vgpr_deltas = {+10, +25, 0, -15, -10, -10};
  tracker.EnableTestModeForTest(vgpr_deltas);

  SmallVector<ScheduleNode *> nodes(graph->GetTopoOrder().begin(),
                                    graph->GetTopoOrder().end());

  // Forward: peak-above-cap must equal max(0, running_peak - spill_cap),
  // where running_peak is the max running VGPR so far -- computed here
  // from the deltas, independent of the tracker.
  int running_vgpr = 0;
  int running_peak = 0;
  bool forward_ok = true;
  for (ScheduleNode *node : nodes) {
    tracker.Schedule(node);
    running_vgpr += vgpr_deltas[node->GetTopoIndex()];
    running_peak = std::max(running_peak, running_vgpr);
    unsigned expected_peak =
        (running_peak > static_cast<int>(spill_cap))
            ? static_cast<unsigned>(running_peak - static_cast<int>(spill_cap))
            : 0u;
    if (tracker.GetPeakVGPRCountAboveSpillCap() != expected_peak) {
      forward_ok = false;
    }
  }
  llvm::outs() << "    forward peak-above-cap == max(0, peak - cap) (peak="
               << tracker.GetPeakVGPRCountAboveSpillCap() << "): "
               << (forward_ok ? "PASS\n" : "FAIL\n");

  // Reverse: Unschedule restores saved max_pressure_ each step, so the
  // peak-above-cap count must return to 0 once B is unwound.
  bool reverse_ok = true;
  for (int i = static_cast<int>(nodes.size()) - 1; i >= 0; --i) {
    tracker.Unschedule(nodes[i]);
  }
  reverse_ok = tracker.GetPeakVGPRCountAboveSpillCap() == 0;
  llvm::outs() << "    reverse peak-above-cap round-trips to 0: "
               << (reverse_ok ? "PASS\n" : "FAIL\n");

  tracker.ClearTargetAndFloorOverridesForTest();
  if (!(forward_ok && reverse_ok)) {
    report_fatal_error("VGPR-spill-peak accessor shakedown failed");
  }
}

// Peak-metric analogue of RunVGPRSpillAreaScoreDispatchShakedown. Tests
// the ScoreDimension::kVgprSpillPeak dispatch on
// GCNRegisterTracker::GetScalarScore (the production single-slot path)
// and ScheduleConstructor::GetScore (the SC-side GetScoreDimensionValue
// dispatch). Verifies:
//   - GetScalarScore for kVgprSpillPeak Min == -GetPeakVGPRCountAboveSpillCap.
//   - GetScalarScore for kVgprSpillPeak Max == +GetPeakVGPRCountAboveSpillCap.
//   - SC.GetScore on a kVgprSpillPeak Min recipe equals a Score built
//     directly from -raw, exercising the SC-side dispatch end-to-end.
//
// Drives a known non-zero peak (raw=3) via the same floor override and
// delta sequence, so the expected value is computable from the deltas.
void RunVGPRSpillPeakScoreDispatchShakedown(const MachineFunction &mf) {
  llvm::outs() << "  VGPR-spill-peak score-dispatch shakedown:\n";

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  ScheduleConstructor sc(*graph);
  auto &tracker = sc.GetPressureTrackerForTest();

  constexpr unsigned kTestFloor = 8;
  tracker.SetOccupancyFloorForTest(kTestFloor);
  std::vector<int> vgpr_deltas = {+10, +25, 0, -15, -10, -10};
  tracker.EnableTestModeForTest(vgpr_deltas);

  SmallVector<ScheduleNode *> nodes(graph->GetTopoOrder().begin(),
                                    graph->GetTopoOrder().end());
  for (ScheduleNode *node : nodes) {
    sc.Schedule(node);
  }

  const int64_t raw_peak = tracker.GetPeakVGPRCountAboveSpillCap();
  llvm::outs() << "    peak VGPRs above spill cap=" << raw_peak << "\n";

  constexpr ScoreRecipe kSpillPeakMin{{
      MetricSlot{ScoreDimension::kVgprSpillPeak, Polarity::kMinimize},
  }};
  constexpr ScoreRecipe kSpillPeakMax{{
      MetricSlot{ScoreDimension::kVgprSpillPeak, Polarity::kMaximize},
  }};

  const int scalar_min = tracker.GetScalarScore(kSpillPeakMin);
  const int scalar_max = tracker.GetScalarScore(kSpillPeakMax);
  const Score sc_score_min = sc.GetScore(kSpillPeakMin);
  const Score expected_score_min =
      Score::Make({Score::Lower(raw_peak)});

  bool min_ok = scalar_min == -static_cast<int>(raw_peak);
  bool max_ok = scalar_max == static_cast<int>(raw_peak);
  bool sc_ok = sc_score_min == expected_score_min;

  llvm::outs() << "    GCNRegisterTracker::GetScalarScore Min == -raw: "
               << (min_ok ? "PASS" : "FAIL") << "\n";
  llvm::outs() << "    GCNRegisterTracker::GetScalarScore Max == +raw: "
               << (max_ok ? "PASS" : "FAIL") << "\n";
  llvm::outs() << "    ScheduleConstructor::GetScore Min == expected: "
               << (sc_ok ? "PASS" : "FAIL") << "\n";

  tracker.ClearTargetAndFloorOverridesForTest();
  if (!(min_ok && max_ok && sc_ok)) {
    report_fatal_error(
        "VGPR-spill-peak score-dispatch shakedown failed");
  }
}

// Tests GCNRegisterTracker::NoHistoryClone:
//   1. Build a parent tracker with track_pressure_history=true,
//      schedule a prefix of nodes so it has non-trivial
//      cur_pressure_ / live_regs_ / max_pressure_.
//   2. Clone via NoHistoryClone.
//   3. Verify clone.GetCurrentPressure() == parent.GetCurrentPressure()
//      (cur_pressure_ copied).
//   4. Verify clone.GetLiveRegs() == parent.GetLiveRegs() (live set
//      copied — same size + same {reg, mask} entries).
//   5. Verify clone.GetPeakPressure() == default (max_pressure_
//      reset, NOT carried from parent — design choice per the
//      NoHistoryClone header comment).
//
// No assumptions about what scheduling does to pressure; the
// checks are relative ("matches parent at clone time" / "reset to
// default"). Deep-copy / non-aliasing follows from the field
// types being value types (DenseMap, std::vector, GCNRegPressure),
// not pointers — the compiler-generated init copies handle it.
void RunNoHistoryCloneShakedown(ScheduleGraph &graph) {
  llvm::outs() << "  NoHistoryClone shakedown:\n";

  // track_pressure_history=true on the parent so we can also
  // verify the clone resets the opt-in flag (via the fact that
  // pressure_history_ is empty on the clone — implicit; we don't
  // GetPressureHistory on the clone because that would fatal-error
  // on the reset flag and we can't catch fatal-errors from here).
  GCNRegisterTracker parent(graph, /*track_pressure_history=*/true);

  // Schedule the first three nodes in topo order so parent has
  // non-trivial state. Picks 3 as a small number; the exact
  // contents don't matter for the clone-correctness checks.
  ArrayRef<ScheduleNode *> topo = graph.GetTopoOrder();
  int scheduled_count = 0;
  for (ScheduleNode *node : topo) {
    parent.Schedule(node);
    ++scheduled_count;
    if (scheduled_count >= 3) {
      break;
    }
  }

  GCNRegPressure parent_cur = parent.GetCurrentPressure();
  GCNRegisterTracker::LiveRegSet parent_live = parent.GetLiveRegs();

  GCNRegisterTracker clone = parent.NoHistoryClone();

  // Check 1: cur_pressure_ copied.
  bool cur_match = clone.GetCurrentPressure() == parent_cur;
  llvm::outs() << "    cur_pressure copied: "
               << (cur_match ? "PASS" : "FAIL") << "\n";
  if (!cur_match) {
    report_fatal_error("NoHistoryClone: cur_pressure_ mismatch");
  }

  // Check 2: live_regs_ copied.
  const GCNRegisterTracker::LiveRegSet &clone_live = clone.GetLiveRegs();
  bool live_size_match = clone_live.size() == parent_live.size();
  bool live_entries_match = live_size_match;
  if (live_entries_match) {
    for (const auto &[reg, mask] : parent_live) {
      auto it = clone_live.find(reg);
      if (it == clone_live.end() || it->second != mask) {
        live_entries_match = false;
        break;
      }
    }
  }
  llvm::outs() << "    live_regs copied (size=" << parent_live.size()
               << "): "
               << (live_entries_match ? "PASS" : "FAIL") << "\n";
  if (!live_entries_match) {
    report_fatal_error("NoHistoryClone: live_regs_ mismatch");
  }

  // Check 3: max_pressure_ reset.
  bool max_reset = clone.GetPeakPressure() == GCNRegPressure();
  llvm::outs() << "    max_pressure reset to default: "
               << (max_reset ? "PASS" : "FAIL") << "\n";
  if (!max_reset) {
    report_fatal_error("NoHistoryClone: max_pressure_ not reset");
  }
}

// Cross-check our GCNRegisterTracker against LLVM's GCNUpwardRPTracker
// on the SAME instruction order. Both trackers process the same sequence
// of instructions, and we compare their SGPR and VGPR counts after each
// one. Any difference is a bug, and stops with an error.
//
// This doesn't compare the counts at an instruction, where our peak is
// recorded: the values it writes are live, and so are the ones it reads.
//
// We use GCNUpwardRPTracker because its recede() works on arbitrary
// instruction order (not just BB order). We walk the order backwards
// with recede(), matching the GCNIterativeScheduler pattern.
//
// Entry/exit nodes have no MachineInstr, so they are skipped for LLVM's
// tracker. Our tracker still processes them (they carry live-in defs
// and live-out uses). LLVM's tracker starts from the same live-outs our
// exit node uses, so the counts should still match.
void VerifyGCNRegisterTracker(ScheduleGraph &graph,
                              ArrayRef<ScheduleNode *> order,
                              const LiveIntervals &lis) {
  const MachineRegisterInfo &mri = graph.GetMachineFunction().getRegInfo();

  // --- Collect MachineInstrs from the order, skipping entry/exit ---
  SmallVector<MachineInstr *, 32> mis;
  // Map from MachineInstr* to its index in order for labeling.
  DenseMap<MachineInstr *, ScheduleNode *> mi_to_node;
  for (ScheduleNode *node : order) {
    if (!node->IsSchedulingUnit()) {
      continue;
    }
    SUnit *su = node->GetSUnit();
    if (su && su->getInstr()) {
      mis.push_back(su->getInstr());
      mi_to_node[su->getInstr()] = node;
    }
  }

  if (mis.empty()) {
    return;
  }

  // --- LLVM's tracker: walk order backward, record pressure at each step ---
  // recede(MI) moves from "after MI" to "before MI". So after receding
  // MI, getLiveRegs() gives the state BEFORE MI — which is the same as
  // the state AFTER the previous instruction in forward order.
  //
  // To align with our forward tracker (which reports state AFTER each
  // instruction), we shift by one: LLVM's pressure after receding
  // mis[i] = our state after mis[i-1]. We record the pre-recede state
  // (the live-outs) as the "after last instruction" value.
  //
  // reset() gets the live-outs because LiveIntervals describes the input
  // order, which can end on a different instruction than `order`.
  const DenseMap<unsigned, LaneBitmask> live_out_regs = graph.GetLiveOutRegs();
  GCNUpwardRPTracker llvm_tracker(lis);
  llvm_tracker.reset(*mis.back(), &live_out_regs);

  // llvm_pressures[i] = pressure after forward instruction mis[i].
  SmallVector<GCNRegPressure, 32> llvm_pressures(mis.size());

  // Initial state (after reset, before any recede) = state after the
  // last instruction.
  llvm_pressures[mis.size() - 1] =
      llvm::getRegPressure(mri, llvm_tracker.getLiveRegs());

  // Walk backward. After receding mis[i], the live set = state before
  // mis[i] = state after mis[i-1].
  for (int i = static_cast<int>(mis.size()) - 1; i >= 0; --i) {
    llvm_tracker.recede(*mis[i]);
    if (i > 0) {
      llvm_pressures[i - 1] =
          llvm::getRegPressure(mri, llvm_tracker.getLiveRegs());
    }
  }

  // --- Our tracker: walk order forward, record pressure at each step ---
  GCNRegisterTracker tracker(graph);

  llvm::outs() << "  Cross-check per-instruction (same order):\n";
  llvm::outs() << "    " << std::string(60, '-') << "\n";

  int mi_idx = 0;
  bool all_match = true;
  GCNRegPressure our_peak;
  GCNRegPressure llvm_peak;
  for (ScheduleNode *node : order) {
    tracker.Schedule(node);

    SUnit *su = node->IsSchedulingUnit() ? node->GetSUnit() : nullptr;
    bool has_mi = su && su->getInstr();

    if (has_mi && mi_idx < static_cast<int>(llvm_pressures.size())) {
      const GCNRegPressure &ours = tracker.GetCurrentPressure();
      const GCNRegPressure &theirs = llvm_pressures[mi_idx];
      our_peak = max(our_peak, ours);
      llvm_peak = max(llvm_peak, theirs);

      bool sgpr_match = (ours.getSGPRNum() == theirs.getSGPRNum());
      bool vgpr_match = (ours.getVGPRNum(false) == theirs.getVGPRNum(false));

      llvm::outs() << "    " << node->ToString() << "\n"
                   << "      ours: SGPR=" << ours.getSGPRNum()
                   << " VGPR=" << ours.getVGPRNum(false)
                   << "  LLVM: SGPR=" << theirs.getSGPRNum()
                   << " VGPR=" << theirs.getVGPRNum(false);
      if (!sgpr_match || !vgpr_match) {
        llvm::outs() << "  <-- DIFF";
        all_match = false;
      }
      llvm::outs() << "\n";
      mi_idx++;
    }
  }

  llvm::outs() << "    " << std::string(60, '-') << "\n"
               << "    peak ours: SGPR=" << our_peak.getSGPRNum()
               << " VGPR=" << our_peak.getVGPRNum(false)
               << "  peak LLVM: SGPR=" << llvm_peak.getSGPRNum()
               << " VGPR=" << llvm_peak.getVGPRNum(false) << "\n";

  // Stop only after every instruction has been compared, so the log shows
  // all the differences.
  llvm::outs() << "    counts match LLVM's after every instruction: "
               << (all_match ? "PASS" : "FAIL") << "\n";
  if (!all_match) {
    report_fatal_error("VerifyGCNRegisterTracker: our register counts differ "
                       "from LLVM's. See the DIFF lines above.");
  }
}

// Tests ScheduleLengthTracker: schedules in topo order printing length/bubbles
// at each step, then unschedules everything and verifies state returns to zero.
// Also exercises GetLengthLowerBound, both its monotonicity through Schedule
// and its correct restoration through Unschedule.
void RunScheduleLengthTrackerShakedown(ScheduleGraph &graph) {
  ScheduleLengthTracker tracker(graph);

  // lb_after[i] = GetLengthLowerBound() after i nodes have been
  // scheduled. Index 0 = empty state; index N = fully scheduled.
  std::vector<int> lb_after;
  lb_after.push_back(tracker.GetLengthLowerBound());

  // --- Forward pass: schedule in topo order ---
  llvm::outs() << "  Schedule length trace (topo order):\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    // Print the instruction.
    llvm::outs() << "    " << node->ToString() << "\n";

    // Print latency-carrying predecessors and their edge latencies.
    for (const ScheduleEdge &edge : node->Predecessors()) {
      if (!edge.IsLatencyEdge()) {
        continue;
      }
      llvm::outs() << "      pred " << edge.node_->ToString()
                   << "  latency=" << edge.latency_;
      if (tracker.IsScheduled(edge.node_)) {
        llvm::outs() << "  pred_cycle="
                     << tracker.GetScheduledCycle(edge.node_)
                     << "  ready_at="
                     << (tracker.GetScheduledCycle(edge.node_) +
                         edge.latency_);
      }
      llvm::outs() << "\n";
    }

    // Schedule and print resulting state.
    tracker.Schedule(node);
    int lb = tracker.GetLengthLowerBound();
    lb_after.push_back(lb);
    llvm::outs() << "      -> cycle=" << tracker.GetScheduledCycle(node)
                 << "  " << tracker.Describe() << "  lb=" << lb << "\n";
  }

  // --- Forward LB invariants ---
  // (a) LB at empty state == NumSchedulingUnits (current_cycle=0, no
  //     contribution from scheduled set).
  // (b) LB at fully scheduled state == final length (current_cycle_),
  //     i.e., tight bound at completion.
  // (c) LB is monotonically non-decreasing along the forward pass
  //     (first term is non-decreasing by IssueWidth=1; second term is
  //     a running max).
  int forward_violations = 0;
  if (lb_after.front() != graph.NumSchedulingUnits()) {
    llvm::outs() << "  LB-at-empty mismatch: got " << lb_after.front()
                 << ", expected " << graph.NumSchedulingUnits() << "\n";
    ++forward_violations;
  }
  if (lb_after.back() != tracker.GetCurrentCycle()) {
    llvm::outs() << "  LB-at-fully-scheduled mismatch: got "
                 << lb_after.back() << ", expected "
                 << tracker.GetCurrentCycle() << "\n";
    ++forward_violations;
  }
  for (int i = 1; i < static_cast<int>(lb_after.size()); ++i) {
    if (lb_after[i] < lb_after[i - 1]) {
      llvm::outs() << "  LB monotonicity violated at step " << i << ": "
                   << lb_after[i - 1] << " -> " << lb_after[i] << "\n";
      ++forward_violations;
    }
  }
  llvm::outs() << "  LB forward invariants:"
               << (forward_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Reverse pass: unschedule everything ---
  // After unscheduling node i (in reverse topo order), the tracker
  // state should equal the state just before that node was scheduled
  // forward, so LB should equal lb_after[steps_remaining].
  llvm::outs() << "  Schedule length trace (unschedule):\n";
  int reverse_violations = 0;
  for (int i = static_cast<int>(graph.GetTopoOrder().size()) - 1; i >= 0; --i) {
    tracker.Unschedule(graph.GetTopoOrder()[i]);
    int lb = tracker.GetLengthLowerBound();
    int expected = lb_after[i];
    llvm::outs() << "    undo  " << tracker.Describe()
                 << "  lb=" << lb << " (expected " << expected << ")\n";
    if (lb != expected) {
      ++reverse_violations;
    }
  }
  llvm::outs() << "  LB reverse (Unschedule restoration):"
               << (reverse_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Verify round-trip ---
  bool pass = (tracker.GetCurrentCycle() == 0 &&
               tracker.GetTotalBubbles() == 0 &&
               tracker.GetNumScheduled() == 0);
  llvm::outs() << "  Round-trip result: " << tracker.Describe()
               << (pass ? "  PASS" : "  FAIL") << "\n";
  if (!pass) {
    report_fatal_error("ScheduleLengthTracker round-trip test failed: "
                       "state did not return to zero after full unschedule");
  }
}

// Tests IlpTracker: drives Schedule/Unschedule across all graph
// nodes in topo order, exercising the producer-to-first-consumer
// scoring (open/close, weight propagation, count bump). Verifies:
//   - Initial empty state.
//   - Op-type desirable_spacing buckets populated for real
//     instructions (informational stat — no PASS/FAIL).
//   - Forward GetIlpScore (locked-in) is monotone non-decreasing.
//   - At full schedule, the open-producer map is empty (the exit
//     sentinel must have closed all live-out producers).
//   - At completion, GetProvisionalIlpScore == GetIlpScore.
//   - Reverse Unschedule restores both scores to each forward-step
//     snapshot exactly.
//   - Round-trip returns to initial empty state.
//
// Drives the IlpTracker directly (no ScheduleConstructor) — the
// pressure tracker's NodeRegInfo is the only IlpTracker dependency
// that needs to be live, and topo order is a valid schedule order
// that satisfies all dependencies (defs before uses, members
// before exit sentinel).
void RunIlpTrackerShakedown(ScheduleGraph &graph) {
  GCNRegisterTracker pressure_tracker(graph);
  IlpTracker tracker(graph, pressure_tracker);

  // --- Initial empty state ---
  bool initial_ok = tracker.GetIlpScore() == 0 &&
                    tracker.GetProvisionalIlpScore() == 0 &&
                    tracker.GetInstructionsIssuedCount() == 0 &&
                    tracker.GetOpenProducerVregCount() == 0;
  llvm::outs() << "  Initial empty state: "
               << (initial_ok ? "PASS\n" : "FAIL\n");

  // --- Op-type desirable_spacing buckets (informational) ---
  // Walk all nodes, count how many got each saturation-cap value.
  // Only real MachineInstr-backed nodes get a non-zero value;
  // everything else (proxies, sentinels) reads 0.
  int real_count = 0;
  int vmem_flat_count = 0;
  int smem_count = 0;
  int ds_count = 0;
  int default_count = 0;
  for (const ScheduleNode &node : graph.Nodes()) {
    int ds_val = tracker.GetDesirableSpacing(&node);
    if (ds_val == 0) {
      continue;
    }
    ++real_count;
    if (ds_val == 32) {
      ++vmem_flat_count;
    } else if (ds_val == 16) {
      ++smem_count;
    } else if (ds_val == 8) {
      ++ds_count;
    } else {
      ++default_count;
    }
  }
  llvm::outs() << "  Op-type desirable_spacing buckets: real=" << real_count
               << " vmem/flat(32)=" << vmem_flat_count
               << " smem(16)=" << smem_count
               << " ds(8)=" << ds_count
               << " default(2)=" << default_count << "\n";

  // --- Forward pass: schedule in topo order ---
  // ilp_after[i] / provisional_after[i] = GetIlpScore() /
  // GetProvisionalIlpScore() after i nodes have been scheduled.
  // Index 0 = empty state; index N = fully scheduled.
  std::vector<int> ilp_after;
  std::vector<int> provisional_after;
  ilp_after.push_back(tracker.GetIlpScore());
  provisional_after.push_back(tracker.GetProvisionalIlpScore());

  // Per-step verification of GetOpenProducerInstCountsSnapshot:
  //   - Size matches GetOpenProducerVregCount.
  //   - Sorted strictly ascending by reg.
  //   - Every inst_count is in [0, GetInstructionsIssuedCount()).
  // Accumulate violations across all steps; report once after the
  // forward pass.
  int snapshot_violations = 0;
  bool any_step_with_nonempty_opens = false;

  llvm::outs() << "  ILP trace (topo order):\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    tracker.Schedule(node);
    ilp_after.push_back(tracker.GetIlpScore());
    provisional_after.push_back(tracker.GetProvisionalIlpScore());
    llvm::outs() << "    " << node->ToString() << "  ->  "
                 << tracker.Describe() << "\n";

    auto snapshot = tracker.GetOpenProducerInstCountsSnapshot();
    if (static_cast<int>(snapshot.size()) !=
        tracker.GetOpenProducerVregCount()) {
      ++snapshot_violations;
    }
    for (int i = 1; i < static_cast<int>(snapshot.size()); ++i) {
      if (snapshot[i - 1].reg >= snapshot[i].reg) {
        ++snapshot_violations;
      }
    }
    const int issued = tracker.GetInstructionsIssuedCount();
    for (const auto &producer : snapshot) {
      if (producer.inst_count < 0 || producer.inst_count >= issued) {
        ++snapshot_violations;
      }
    }
    if (!snapshot.empty()) {
      any_step_with_nonempty_opens = true;
    }
  }
  // Coverage flag: if no step had non-empty opens (degenerate
  // small region), the snapshot logic wasn't really exercised.
  // Don't FAIL on that — just tag the output.
  llvm::outs() << "  Snapshot invariants (size, sorted, in-range):"
               << (snapshot_violations == 0 ? "  PASS" : "  FAIL")
               << "    (nonempty-opens steps: "
               << (any_step_with_nonempty_opens ? "yes" : "no")
               << ")\n";

  // --- Forward invariants ---
  // (a) GetIlpScore (locked in) is monotone non-decreasing —
  // every close (real or re-def-implicit) only ever ADDS to
  // closed_ilp_score_, so this is a strict invariant.
  // GetProvisionalIlpScore can dip at re-def events, so we don't
  // check it here.
  int monotonicity_violations = 0;
  for (int i = 1; i < static_cast<int>(ilp_after.size()); ++i) {
    if (ilp_after[i] < ilp_after[i - 1]) {
      llvm::outs() << "  GetIlpScore monotonicity violated at step "
                   << i << ": " << ilp_after[i - 1] << " -> "
                   << ilp_after[i] << "\n";
      ++monotonicity_violations;
    }
  }
  llvm::outs() << "  GetIlpScore monotonicity:"
               << (monotonicity_violations == 0 ? "  PASS\n"
                                                : "  FAIL\n");

  // (b) After full schedule, open-producer count must be 0 — the
  // exit sentinel processes its uses (live-outs) and closes them.
  // A nonzero count indicates either a live-out reg never reached
  // the exit sentinel's NodeRegInfo.uses (graph-construction bug)
  // or the close-side guard rejected sentinels (regression in
  // IlpTracker::Schedule).
  bool completion_ok = tracker.GetOpenProducerVregCount() == 0;
  llvm::outs() << "  Open producers settled at completion: "
               << (completion_ok ? "PASS\n" : "FAIL\n")
               << "    (" << tracker.GetOpenProducerVregCount()
               << " left open)\n";

  // (c) At completion, GetProvisionalIlpScore == GetIlpScore (open
  // map is empty, so the pending portion is zero).
  bool completion_scores_match =
      tracker.GetProvisionalIlpScore() == tracker.GetIlpScore();
  llvm::outs()
      << "  Completion: GetProvisionalIlpScore == GetIlpScore: "
      << (completion_scores_match ? "PASS\n" : "FAIL\n");

  // --- Reverse pass: unschedule everything ---
  // After unscheduling node i (in reverse topo order), the tracker
  // state should equal the state just before that node was
  // scheduled forward — both scores should equal their forward
  // snapshots at index i.
  llvm::outs() << "  ILP trace (unschedule):\n";
  int reverse_violations = 0;
  for (int i = static_cast<int>(graph.GetTopoOrder().size()) - 1;
       i >= 0; --i) {
    tracker.Unschedule(graph.GetTopoOrder()[i]);
    int ilp = tracker.GetIlpScore();
    int provisional = tracker.GetProvisionalIlpScore();
    int expected_ilp = ilp_after[i];
    int expected_provisional = provisional_after[i];
    llvm::outs() << "    undo  " << tracker.Describe()
                 << "  ilp=" << ilp << " (expected " << expected_ilp
                 << ")  provisional=" << provisional << " (expected "
                 << expected_provisional << ")\n";
    if (ilp != expected_ilp || provisional != expected_provisional) {
      ++reverse_violations;
    }
  }
  llvm::outs() << "  Unschedule restoration:"
               << (reverse_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Round-trip ---
  bool roundtrip_ok = tracker.GetIlpScore() == 0 &&
                      tracker.GetProvisionalIlpScore() == 0 &&
                      tracker.GetInstructionsIssuedCount() == 0 &&
                      tracker.GetOpenProducerVregCount() == 0;
  llvm::outs() << "  Round-trip result: " << tracker.Describe()
               << (roundtrip_ok ? "  PASS" : "  FAIL") << "\n";
  if (!roundtrip_ok) {
    report_fatal_error("IlpTracker round-trip test failed: state did "
                       "not return to zero after full unschedule");
  }
}

// Tests PipeStalenessTracker: drives Schedule/Unschedule across all
// graph nodes in topo order. Verifies:
//   - Initial state: credit 0, visible count 0, every tracked pipe's
//     staleness reads s_p (the saturated-entry boundary convention:
//     each pipe's first instruction earns full credit anywhere).
//   - Pipe buckets (informational) and target spacings:
//     GetDesirableSpacing must equal clamp(N/n_p, 1, ceiling)
//     recomputed from the buckets (ceiling for absent pipes).
//   - Per step, for every non-start-proxy node (start proxies are
//     optimistic by contract): the credit delta produced by
//     Schedule equals MarginalCreditForNode's prediction taken just
//     before it, and RankKeyForNode equals
//     raw_gap * (kFixedPointScale / s_p) from independent shadow
//     bookkeeping.
//   - Credit is monotone non-decreasing; every staleness snapshot
//     entry stays in [1, s_p] per pipe on the uniform tracker.
//   - GetFinalCreditUpperBound: starts at kFixedPointScale * N,
//     never drops below the eventual final credit at any prefix,
//     and equals the banked credit exactly at completion.
//   - Options variants driven in lockstep:
//       no_other:  kOther staleness pinned at 0; never out-earns
//                  the uniform tracker (fewer credited
//                  instructions, same tables);
//       ceiling-2: never earns LESS than uniform — a smaller
//                  ceiling only lowers s_p, and min(g, s)/s is
//                  non-increasing in s, so every instruction's
//                  credit fraction is >= uniform's;
//       sqrt:      never earns less than uniform (linear) — same
//                  s_p tables, sqrt(x) >= x on [0, 1];
//       no-reset:  reset_on_barrier=false; never out-earns the
//                  default — a barrier reset only raises staleness
//                  until each pipe's next issue, and credit is
//                  monotone in staleness.
//   - After scheduling an s_barrier, every pipe on the default
//     tracker reads saturated staleness (the barrier reset). The
//     barrier count is printed so a barrier-free region shows this
//     check as vacuous rather than silently passing.
//   - Final credit and visible count match the shadow replay
//     (independent last-issue bookkeeping + independently rebuilt
//     linear credit formula — catches table or undo corruption).
//   - Reverse Unschedule restores credit and the full staleness
//     snapshot to each forward-step snapshot exactly.
//   - Round-trip returns all five trackers to credit 0 / count 0
//     (fatal on failure).
//
// Drives the trackers directly (no ScheduleConstructor); topo order
// is a valid schedule order.
void RunPipeStalenessTrackerShakedown(ScheduleGraph &graph) {
  PipeStalenessTracker::Options uniform_options;
  PipeStalenessTracker tracker(graph, uniform_options);

  PipeStalenessTracker::Options no_other_options;
  no_other_options.track_other_pipe = false;
  PipeStalenessTracker no_other_tracker(graph, no_other_options);

  PipeStalenessTracker::Options small_ceiling_options;
  small_ceiling_options.spacing_ceiling = 2;
  PipeStalenessTracker small_ceiling_tracker(graph, small_ceiling_options);

  PipeStalenessTracker::Options sqrt_options;
  sqrt_options.curve = PipeStalenessTracker::CreditCurve::kSqrt;
  PipeStalenessTracker sqrt_tracker(graph, sqrt_options);

  PipeStalenessTracker::Options no_reset_options;
  no_reset_options.reset_on_barrier = false;
  PipeStalenessTracker no_reset_tracker(graph, no_reset_options);

  // --- Initial state ---
  bool initial_ok = tracker.GetIntermixCredit() == 0 &&
                    tracker.GetVisibleInstructionsIssuedCount() == 0;
  for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
    if (tracker.GetStaleness(static_cast<HwPipe>(pipe_index)) !=
        tracker.GetDesirableSpacing(static_cast<HwPipe>(pipe_index))) {
      initial_ok = false;
    }
  }
  if (no_other_tracker.GetStaleness(HwPipe::kOther) != 0) {
    initial_ok = false;
  }
  llvm::outs() << "\tPipeStalenessTracker initial state: "
               << (initial_ok ? "PASS\n" : "FAIL\n");

  // --- Pipe buckets (informational) + target-spacing check ---
  std::array<int, kNumHwPipes> pipe_counts;
  pipe_counts.fill(0);
  int invisible_count = 0;
  int total_visible = 0;
  for (const ScheduleNode &node : graph.Nodes()) {
    if (!node.IsRealInstruction()) {
      continue;
    }
    const MachineInstr *mi = node.GetSUnit()->getInstr();
    if (!IsPipeTrackingVisible(*mi)) {
      ++invisible_count;
      continue;
    }
    ++pipe_counts[static_cast<int>(ClassifyHwPipe(*mi))];
    ++total_visible;
  }

  int spacing_violations = 0;
  std::array<int, kNumHwPipes> expected_spacing;
  llvm::outs() << "\tPipe buckets:";
  for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
    int expected = uniform_options.spacing_ceiling;
    if (pipe_counts[pipe_index] > 0) {
      expected = std::clamp(total_visible / pipe_counts[pipe_index], 1,
                            uniform_options.spacing_ceiling);
    }
    expected_spacing[pipe_index] = expected;
    if (tracker.GetDesirableSpacing(static_cast<HwPipe>(pipe_index)) !=
        expected) {
      ++spacing_violations;
    }
    llvm::outs() << " " << HwPipeName(static_cast<HwPipe>(pipe_index)) << "="
                 << pipe_counts[pipe_index] << "(s=" << expected << ")";
  }
  llvm::outs() << " invisible=" << invisible_count << "\n";
  llvm::outs() << "\tTarget spacing == clamp(N/n_p, 1, ceiling):"
               << (spacing_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Forward pass ---
  // credit_after[i] / snapshot_after[i] / bound_after[i] = tracker
  // state after i nodes have been scheduled. Index 0 = empty state.
  //
  // Shadow bookkeeping (independent last-issue positions + the
  // credit formula reapplied from the spec) backs the per-step
  // rank-key check and the end-of-pass replay comparison.
  std::vector<int64_t> credit_after;
  std::vector<std::array<int, kNumHwPipes>> snapshot_after;
  std::vector<int64_t> bound_after;
  credit_after.push_back(tracker.GetIntermixCredit());
  snapshot_after.push_back(tracker.GetStalenessSnapshot());
  bound_after.push_back(tracker.GetFinalCreditUpperBound());

  std::array<int, kNumHwPipes> shadow_last_issue;
  for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
    // Mirror the saturated-entry convention: last issue s_p back.
    shadow_last_issue[pipe_index] = -expected_spacing[pipe_index];
  }
  int shadow_count = 0;
  int64_t shadow_credit = 0;

  int prediction_violations = 0;
  int rank_key_violations = 0;
  int monotonicity_violations = 0;
  int staleness_bounds_violations = 0;
  int variant_relation_violations = 0;
  int no_other_staleness_violations = 0;
  int barrier_count = 0;
  int post_barrier_reset_violations = 0;

  llvm::outs() << "\tPipe trace (topo order):\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    const bool check_node = !node->IsSubgraphStartProxy();
    const int predicted_credit =
        check_node ? tracker.MarginalCreditForNode(node) : 0;
    const int64_t rank_key = check_node ? tracker.RankKeyForNode(node) : 0;
    const int64_t credit_before = tracker.GetIntermixCredit();

    // Shadow classification of this node (mirrors the tracker's
    // participation rule).
    int shadow_pipe = -1;
    bool is_barrier = false;
    if (node->IsRealInstruction()) {
      const MachineInstr *mi = node->GetSUnit()->getInstr();
      if (IsPipeTrackingVisible(*mi)) {
        shadow_pipe = static_cast<int>(ClassifyHwPipe(*mi));
        is_barrier = IsWaveRendezvous(*mi);
      }
    }

    if (check_node && shadow_pipe >= 0) {
      const int64_t raw_gap = shadow_count - shadow_last_issue[shadow_pipe];
      const int64_t expected_rank =
          raw_gap * (PipeStalenessTracker::kFixedPointScale /
                     expected_spacing[shadow_pipe]);
      if (rank_key != expected_rank) {
        ++rank_key_violations;
      }
    }

    tracker.Schedule(node);
    no_other_tracker.Schedule(node);
    small_ceiling_tracker.Schedule(node);
    sqrt_tracker.Schedule(node);
    no_reset_tracker.Schedule(node);

    if (is_barrier) {
      ++barrier_count;
      for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
        if (tracker.GetStaleness(static_cast<HwPipe>(pipe_index)) !=
            tracker.GetDesirableSpacing(static_cast<HwPipe>(pipe_index))) {
          ++post_barrier_reset_violations;
        }
      }
    }

    if (shadow_pipe >= 0) {
      const int spacing = expected_spacing[shadow_pipe];
      const int capped_gap =
          std::min(shadow_count - shadow_last_issue[shadow_pipe], spacing);
      shadow_credit += static_cast<int64_t>(std::lround(
          static_cast<double>(PipeStalenessTracker::kFixedPointScale) *
          static_cast<double>(capped_gap) / static_cast<double>(spacing)));
      shadow_last_issue[shadow_pipe] = shadow_count;
      ++shadow_count;

      if (is_barrier) {
        // Mirror the barrier reset: every pipe saturated at the
        // post-barrier position.
        for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
          shadow_last_issue[pipe_index] =
              shadow_count - expected_spacing[pipe_index];
        }
      }
    }

    const int64_t credit_delta = tracker.GetIntermixCredit() - credit_before;
    if (check_node && credit_delta != predicted_credit) {
      ++prediction_violations;
    }
    if (credit_delta < 0) {
      ++monotonicity_violations;
    }

    const std::array<int, kNumHwPipes> snapshot =
        tracker.GetStalenessSnapshot();
    for (int pipe_index = 0; pipe_index < kNumHwPipes; ++pipe_index) {
      if (snapshot[pipe_index] < 1 ||
          snapshot[pipe_index] > expected_spacing[pipe_index]) {
        ++staleness_bounds_violations;
      }
    }

    if (no_other_tracker.GetIntermixCredit() > tracker.GetIntermixCredit() ||
        small_ceiling_tracker.GetIntermixCredit() <
            tracker.GetIntermixCredit() ||
        sqrt_tracker.GetIntermixCredit() < tracker.GetIntermixCredit() ||
        no_reset_tracker.GetIntermixCredit() > tracker.GetIntermixCredit()) {
      ++variant_relation_violations;
    }
    if (no_other_tracker.GetStaleness(HwPipe::kOther) != 0) {
      ++no_other_staleness_violations;
    }

    credit_after.push_back(tracker.GetIntermixCredit());
    snapshot_after.push_back(snapshot);
    bound_after.push_back(tracker.GetFinalCreditUpperBound());
    llvm::outs() << "\t\t" << node->ToString() << "  ->  "
                 << tracker.Describe() << "\n";
  }

  llvm::outs() << "\tMarginal-credit prediction == Schedule delta:"
               << (prediction_violations == 0 ? "  PASS\n" : "  FAIL\n");
  llvm::outs() << "\tRank key == raw_gap * (scale / s_p):"
               << (rank_key_violations == 0 ? "  PASS\n" : "  FAIL\n");
  llvm::outs() << "\tCredit monotonicity:"
               << (monotonicity_violations == 0 ? "  PASS\n" : "  FAIL\n");
  llvm::outs() << "\tStaleness within [1, s_p]:"
               << (staleness_bounds_violations == 0 ? "  PASS\n"
                                                    : "  FAIL\n");
  llvm::outs() << "\tVariant relations (no-other <=, ceiling-2 >=, sqrt >= "
                  "uniform):"
               << (variant_relation_violations == 0 ? "  PASS\n"
                                                    : "  FAIL\n");
  llvm::outs() << "\tno-other kOther staleness pinned at 0:"
               << (no_other_staleness_violations == 0 ? "  PASS\n"
                                                      : "  FAIL\n");
  llvm::outs() << "\tBarriers seen: " << barrier_count
               << "; post-barrier all pipes saturated:"
               << (post_barrier_reset_violations == 0 ? "  PASS\n"
                                                      : "  FAIL\n");

  // --- Final-credit upper bound ---
  // Sound bound: at every prefix it must be >= the eventual final
  // credit; at index 0 it is the perfect score scale * N; at
  // completion (remaining = 0) it collapses to the banked credit.
  const int64_t final_credit = tracker.GetIntermixCredit();
  int bound_violations = 0;
  for (int64_t bound : bound_after) {
    if (bound < final_credit) {
      ++bound_violations;
    }
  }
  if (bound_after.front() !=
      static_cast<int64_t>(PipeStalenessTracker::kFixedPointScale) *
          total_visible) {
    ++bound_violations;
  }
  if (bound_after.back() != final_credit) {
    ++bound_violations;
  }
  llvm::outs() << "\tFinal-credit upper bound (sound, perfect at start, "
                  "exact at completion):"
               << (bound_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Shadow replay comparison ---
  const bool replay_ok =
      shadow_credit == tracker.GetIntermixCredit() &&
      shadow_count == tracker.GetVisibleInstructionsIssuedCount();
  llvm::outs() << "\tShadow replay (credit " << shadow_credit << " vs "
               << tracker.GetIntermixCredit() << ", count " << shadow_count
               << " vs " << tracker.GetVisibleInstructionsIssuedCount()
               << "):" << (replay_ok ? "  PASS\n" : "  FAIL\n");

  // --- Reverse pass ---
  // After unscheduling node i (reverse topo order), credit and the
  // full staleness snapshot must equal the forward snapshots at
  // index i.
  llvm::outs() << "\tPipe trace (unschedule):\n";
  int reverse_violations = 0;
  for (int i = static_cast<int>(graph.GetTopoOrder().size()) - 1; i >= 0;
       --i) {
    ScheduleNode *node = graph.GetTopoOrder()[i];
    tracker.Unschedule(node);
    no_other_tracker.Unschedule(node);
    small_ceiling_tracker.Unschedule(node);
    sqrt_tracker.Unschedule(node);
    no_reset_tracker.Unschedule(node);

    const bool step_ok =
        tracker.GetIntermixCredit() == credit_after[i] &&
        tracker.GetStalenessSnapshot() == snapshot_after[i];
    if (!step_ok) {
      ++reverse_violations;
    }
    llvm::outs() << "\t\tundo  " << tracker.Describe() << "  (expected credit "
                 << credit_after[i] << ")" << (step_ok ? "" : "  MISMATCH")
                 << "\n";
  }
  llvm::outs() << "\tUnschedule restoration:"
               << (reverse_violations == 0 ? "  PASS\n" : "  FAIL\n");

  // --- Round-trip ---
  const bool roundtrip_ok =
      tracker.GetIntermixCredit() == 0 &&
      tracker.GetVisibleInstructionsIssuedCount() == 0 &&
      no_other_tracker.GetIntermixCredit() == 0 &&
      no_other_tracker.GetVisibleInstructionsIssuedCount() == 0 &&
      small_ceiling_tracker.GetIntermixCredit() == 0 &&
      small_ceiling_tracker.GetVisibleInstructionsIssuedCount() == 0 &&
      sqrt_tracker.GetIntermixCredit() == 0 &&
      sqrt_tracker.GetVisibleInstructionsIssuedCount() == 0 &&
      no_reset_tracker.GetIntermixCredit() == 0 &&
      no_reset_tracker.GetVisibleInstructionsIssuedCount() == 0;
  llvm::outs() << "\tRound-trip result: " << tracker.Describe()
               << (roundtrip_ok ? "  PASS" : "  FAIL") << "\n";
  if (!roundtrip_ok) {
    report_fatal_error(
        "PipeStalenessTracker round-trip test failed: state did not "
        "return to zero after full unschedule");
  }
}

// Tests ScheduleConstructor: constructs a full schedule by always picking
// the first node from the ready list, then unschedules everything and
// verifies round-trip.
void RunScheduleConstructorShakedown(ScheduleGraph &graph) {
  ScheduleConstructor sc(graph);

  // --- Forward pass: always pick the first ready node ---
  // Also tracks expected state of ScheduledSetTracker: after each
  // Schedule, the just-scheduled node's bit must be set and the
  // scheduled-set count must match the number of Schedule calls.
  // Catches a regression where ScheduleConstructor stops driving
  // the tracker (would not show up in pure round-trip checks).
  llvm::outs() << "  ScheduleConstructor trace:\n";
  int expected_scheduled_count = 0;
  bool tracker_state_ok = true;
  while (!sc.IsDone()) {
    const auto &ready = sc.GetReadyList();
    if (ready.empty()) {
      report_fatal_error("ScheduleConstructor: ready list empty before "
                         "all nodes scheduled");
    }
    const ScheduleNode *node = *ready.begin();
    sc.Schedule(node);
    ++expected_scheduled_count;
    const ScheduledSetTracker &scheduled_set_tracker =
        sc.GetScheduledSetTracker();
    if (!scheduled_set_tracker.GetScheduledSet().test(
            node->GetTopoIndex()) ||
        scheduled_set_tracker.GetScheduledSet().count() !=
            expected_scheduled_count) {
      tracker_state_ok = false;
    }
    llvm::outs() << "    " << node->ToString() << "\n"
                 << "      " << sc.Describe() << "\n";
  }
  llvm::outs() << "  ScheduledSetTracker driven by ScheduleConstructor: "
               << (tracker_state_ok ? "PASS\n" : "FAIL\n");
  if (!tracker_state_ok) {
    report_fatal_error("ScheduledSetTracker not properly driven by "
                       "ScheduleConstructor::Schedule");
  }

  llvm::outs() << "  ScheduleConstructor (arbitrary): "
               << sc.Describe() << "\n";

  // --- Reverse pass: unschedule everything ---
  int num_scheduled = sc.GetNumScheduled();
  for (int i = 0; i < num_scheduled; ++i) {
    sc.Unschedule();
  }

  // --- Verify round-trip ---
  const ScheduledSetTracker &final_scheduled_set_tracker =
      sc.GetScheduledSetTracker();
  bool pass =
      (sc.GetNumScheduled() == 0 &&
       sc.GetLengthTracker().GetCurrentCycle() == 0 &&
       sc.GetLengthTracker().GetTotalBubbles() == 0 &&
       final_scheduled_set_tracker.GetPrefixSignature() == 0 &&
       final_scheduled_set_tracker.GetScheduledSet().none() &&
       final_scheduled_set_tracker.GetFrontier().empty());
  llvm::outs() << "  ScheduleConstructor round-trip: "
               << sc.Describe()
               << (pass ? "  PASS" : "  FAIL") << "\n";
  if (!pass) {
    report_fatal_error("ScheduleConstructor round-trip test failed");
  }

  // --- Second pass: schedule in topo order for comparison ---
  ScheduleConstructor sc2(graph);
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    sc2.Schedule(node);
  }
  llvm::outs() << "  ScheduleConstructor (topo order): "
               << sc2.Describe() << "\n";
}

void RunScoreRecipeShakedown(ScheduleGraph &graph) {
  const GCNSubtarget &st = graph.GetSubtarget();

  // Check the continuous score at each register count where LLVM predicts
  // a drop in occupancy. For example, on gfx906 eight waves fit at 32 VGPRs
  // per wave, but only seven fit at 33. Use zero buffers so the model scores
  // 32 and 33 directly. A buffer of two would make it score 34 and 35,
  // missing the transition we want to test.
  const RegisterOccupancyModel &unbuffered =
      RegisterOccupancyModel::Get(st, {});

  // Local alias for the occupancy score multiplier. One integer
  // occupancy step is worth M points in the continuous score, so
  // each bracket occupies [occ*M, (occ+1)*M).
  constexpr int M = RegisterOccupancyModel::kOccScoreMultiplier;
  int max_waves = static_cast<int>(st.getMaxWavesPerEU());

  llvm::outs() << "  ScoreRecipe shakedown:\n";

  // --- Part 1: sweep VGPR cliffs, SGPR held at 0 so VGPR dominates ---
  //
  // At each cliff `ceil`, the score should be exactly M*occ (within
  // = 0, top of bracket). One register above (`ceil + 1`), we've
  // dropped one integer occupancy level, so the score must lie in
  // [(occ-1)*M, occ*M) — the range of the next-lower bracket. That
  // single bound catches both "integer occ dropped by 1" and "didn't
  // overshoot into the bracket below that."
  //
  // At occ = 1 the ceiling is the hardware VGPR limit, so ceil + 1 is
  // one register over the limit and must score exactly -1.
  llvm::outs() << "    VGPR cliff sweep (sgpr=0):\n";
  llvm::outs() << "      max_waves=" << max_waves << "\n";
  for (int occ = max_waves; occ >= 1; --occ) {
    unsigned ceil = st.getMaxNumVGPRs(occ);
    int score_at = unbuffered.GetContinuousScore(GCNRegPressure(ceil, 0));
    int score_above =
        unbuffered.GetContinuousScore(GCNRegPressure(ceil + 1, 0));
    int expected_at = M * occ;
    bool pass_at = (score_at == expected_at);
    bool pass_step;
    if (occ > 1) {
      // One past this occupancy's ceiling: the next lower occupancy's
      // band.
      pass_step = (score_above >= (occ - 1) * M) && (score_above < occ * M);
    } else {
      // Occupancy 1's ceiling is the hardware limit: one over scores -1.
      pass_step = (score_above == -1);
    }
    llvm::outs() << "      occ=" << occ << " ceil=" << ceil
                 << " score@ceil=" << score_at
                 << " score@ceil+1=" << score_above
                 << (pass_at && pass_step ? "  PASS" : "  FAIL")
                 << "\n";
    if (!pass_at || !pass_step) {
      report_fatal_error("VGPR cliff sweep failed");
    }
  }

  // --- Part 2: sweep SGPR cliffs, VGPR held at 1 so SGPR dominates ---
  //
  // Ceilings come from scanning getOccupancyWithNumSGPRs up to the
  // hardware limit, independent of the scorer. Skips occupancies no
  // SGPR count gives (no cliff to probe) and the lowest occupancy,
  // whose ceiling is the hardware limit (ceil + 1 would be past it).
  //
  // Unlike VGPRs, one SGPR past a cliff can drop more than one
  // occupancy level (gfx906 with the trap-aware table: 64 SGPRs is
  // occupancy 10, 65 is 8). So the expected bracket at ceil + 1 comes
  // from the classifier (occ_above), not from occ - 1.
  int sgpr_limit = static_cast<int>(st.getAddressableNumSGPRs());
  std::vector<int> sgpr_ceiling_by_occ(max_waves + 1, -1);
  for (int n = 0; n <= sgpr_limit; ++n) {
    sgpr_ceiling_by_occ[st.getOccupancyWithNumSGPRs(n)] = n;
  }
  llvm::outs() << "    SGPR cliff sweep (vgpr=1):\n";
  for (int occ = max_waves; occ >= 1; --occ) {
    int ceil = sgpr_ceiling_by_occ[occ];
    if (ceil < 0 || ceil == sgpr_limit) {
      continue;
    }
    int score_at = unbuffered.GetContinuousScore(GCNRegPressure(1, ceil));
    int score_above =
        unbuffered.GetContinuousScore(GCNRegPressure(1, ceil + 1));
    int occ_above = static_cast<int>(st.getOccupancyWithNumSGPRs(ceil + 1));
    int expected_at = M * occ;
    bool pass_at = (score_at == expected_at);
    bool pass_step = (occ_above < occ) &&
                     (score_above >= occ_above * M) &&
                     (score_above < (occ_above + 1) * M);
    llvm::outs() << "      occ=" << occ << " ceil=" << ceil
                 << " score@ceil=" << score_at
                 << " score@ceil+1=" << score_above
                 << " (occ=" << occ_above << ")"
                 << (pass_at && pass_step ? "  PASS" : "  FAIL")
                 << "\n";
    if (!pass_at || !pass_step) {
      report_fatal_error("SGPR cliff sweep failed");
    }
  }

  // --- Part 3: IsBetterThan plumbing ---
  //
  // Schedule the full graph on sc_full, leave sc_empty empty. For
  // each metric, check that IsBetterThan's verdict matches a direct
  // comparison of the underlying getter — verifies metric dispatch,
  // comparison direction, and strict-vs-tie handling with real
  // (non-fabricated) values from the region.
  ScheduleConstructor sc_empty(graph);
  ScheduleConstructor sc_full(graph);
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    sc_full.Schedule(node);
  }

  auto check_metric = [&](const ScoreRecipe &recipe, const char *name,
                          int val_empty, int val_full, bool higher_is_better) {
    bool expect_empty_better = higher_is_better ? (val_empty > val_full)
                                                : (val_empty < val_full);
    bool expect_full_better = higher_is_better ? (val_full > val_empty)
                                               : (val_full < val_empty);
    bool got_empty_better = sc_empty.IsBetterThan(sc_full, recipe);
    bool got_full_better = sc_full.IsBetterThan(sc_empty, recipe);
    bool pass = (got_empty_better == expect_empty_better) &&
                (got_full_better == expect_full_better);
    llvm::outs() << "    " << name << ": empty=" << val_empty
                 << " full=" << val_full
                 << " empty_better=" << got_empty_better
                 << " full_better=" << got_full_better
                 << (pass ? "  PASS" : "  FAIL") << "\n";
    if (!pass) {
      report_fatal_error("ScoreRecipe plumbing test failed");
    }
  };

  check_metric(
      score_recipes::kMaximizeRegisterOccupancy, "reg_occ",
      sc_empty.GetPressureTracker().GetRegisterOnlyOccupancy(),
      sc_full.GetPressureTracker().GetRegisterOnlyOccupancy(),
      /*higher_is_better=*/true);
  check_metric(
      score_recipes::kMaximizeContinuousRegisterOccupancyScore, "cont_occ",
      sc_empty.GetPressureTracker().GetContinuousOccupancyScore(),
      sc_full.GetPressureTracker().GetContinuousOccupancyScore(),
      /*higher_is_better=*/true);
  check_metric(
      score_recipes::kMinimizeScheduleLength, "length",
      sc_empty.GetLengthTracker().GetCurrentCycle(),
      sc_full.GetLengthTracker().GetCurrentCycle(),
      /*higher_is_better=*/false);
  check_metric(
      score_recipes::kMaximizeScheduleLength, "max_length",
      sc_empty.GetLengthTracker().GetCurrentCycle(),
      sc_full.GetLengthTracker().GetCurrentCycle(),
      /*higher_is_better=*/true);

  // --- Part 4: RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget observability ---
  //
  // Print the pieces so we can see them line up. No pass/fail since
  // whether the region is at the ceiling depends on actual pressure.
  llvm::outs() << "    initial ceiling check: reg_occ="
               << sc_empty.GetPressureTracker().GetRegisterOnlyOccupancy()
               << " fn_limit="
               << sc_empty.GetPressureTracker().GetConfiguredMachineFunctionOccupancyTarget()
               << " at_ceiling=" << sc_empty.RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget() << "\n";
  llvm::outs() << "    full ceiling check:    reg_occ="
               << sc_full.GetPressureTracker().GetRegisterOnlyOccupancy()
               << " fn_limit="
               << sc_full.GetPressureTracker().GetConfiguredMachineFunctionOccupancyTarget()
               << " at_ceiling=" << sc_full.RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget() << "\n";
}

// Use zero buffers so the count we pass to LLVM is also the count the
// model scores. For every VGPR and SGPR count from 1 to the hardware
// limit, checks the score lies in its own occupancy's band
// [occ*M, (occ+1)*M), with occ from LLVM's occupancy functions.
// Count 0 is excluded: it scores exactly (occ+1)*M by design.
//
// For counts 1 to kMaxAmountOver past each limit, checks the score is
// exactly -(amount over).
void RunContinuousScoreBandSweepShakedown(const GCNSubtarget &st) {
  constexpr int kMaxAmountOver = 50;
  const RegisterOccupancyModel &unbuffered =
      RegisterOccupancyModel::Get(st, {});
  constexpr int M = RegisterOccupancyModel::kOccScoreMultiplier;

  llvm::outs() << "  Continuous score band sweep:\n";

  int vgpr_limit = static_cast<int>(st.getAddressableNumVGPRs());
  int vgpr_out_of_band = 0;
  for (int v = 1; v <= vgpr_limit; ++v) {
    int score = unbuffered.GetContinuousScore(GCNRegPressure(v, 0));
    int occ = static_cast<int>(st.getOccupancyWithNumVGPRs(v));
    if (score < occ * M || score >= (occ + 1) * M) {
      llvm::outs() << "    VGPR out of band at vgpr=" << v << ": occ=" << occ
                   << " score=" << score << "\n";
      ++vgpr_out_of_band;
    }
  }

  int sgpr_limit = static_cast<int>(st.getAddressableNumSGPRs());
  int sgpr_out_of_band = 0;
  for (int s = 1; s <= sgpr_limit; ++s) {
    int score = unbuffered.GetContinuousScore(GCNRegPressure(0, s));
    int occ = static_cast<int>(st.getOccupancyWithNumSGPRs(s));
    if (score < occ * M || score >= (occ + 1) * M) {
      llvm::outs() << "    SGPR out of band at sgpr=" << s << ": occ=" << occ
                   << " score=" << score << "\n";
      ++sgpr_out_of_band;
    }
  }

  int over_limit_mismatches = 0;
  for (int amount_over = 1; amount_over <= kMaxAmountOver; ++amount_over) {
    int vgpr_score = unbuffered.GetContinuousScore(
        GCNRegPressure(vgpr_limit + amount_over, 0));
    if (vgpr_score != -amount_over) {
      llvm::outs() << "    VGPR over limit at vgpr=" << vgpr_limit + amount_over
                   << ": score=" << vgpr_score << " expected="
                   << -amount_over << "\n";
      ++over_limit_mismatches;
    }
    int sgpr_score = unbuffered.GetContinuousScore(
        GCNRegPressure(0, sgpr_limit + amount_over));
    if (sgpr_score != -amount_over) {
      llvm::outs() << "    SGPR over limit at sgpr=" << sgpr_limit + amount_over
                   << ": score=" << sgpr_score << " expected="
                   << -amount_over << "\n";
      ++over_limit_mismatches;
    }
  }

  bool pass = (vgpr_out_of_band == 0) && (sgpr_out_of_band == 0) &&
              (over_limit_mismatches == 0);
  llvm::outs() << "    swept 1.." << vgpr_limit << " VGPRs + 1.." << sgpr_limit
               << " SGPRs; " << vgpr_out_of_band << " VGPR + "
               << sgpr_out_of_band << " SGPR out of band; "
               << over_limit_mismatches << " over-limit mismatches (1.."
               << kMaxAmountOver << " over each limit)"
               << (pass ? "  PASS" : "  FAIL") << "\n";
  if (!pass) {
    report_fatal_error("ContinuousScoreBandSweep: a score lies outside its "
                       "occupancy band, or an over-limit count does not "
                       "score -(amount over)");
  }
}

// Unit tests for ClassifyMemOp. Builds one instruction per case, with explicit
// operands and memory info, and checks the classifier's whole answer. Operand
// layouts are copied from instructions the compiler accepted in the
// sandbox investigation 2026_11_01_flat_waitcnt, or from LLVM's own .mir tests.
// The instructions are never inserted into a block, so the function being
// compiled is unaffected, and each is deleted after its check.
void RunClassifyMemOpUnitTests(MachineFunction &mf) {
  llvm::outs() << "  ClassifyMemOp unit tests:\n";
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();
  const SIInstrInfo &tii = *st.getInstrInfo();

  // Memory info for one 4-byte access in the given address space.
  auto memory_info = [&](unsigned address_space,
                         MachineMemOperand::Flags flags) {
    return mf.getMachineMemOperand(MachinePointerInfo(address_space), flags,
                                   /*s=*/4, Align(4));
  };
  const MachineMemOperand::Flags kLoad = MachineMemOperand::MOLoad;
  const MachineMemOperand::Flags kStore = MachineMemOperand::MOStore;
  const MachineMemOperand::Flags kLoadStore = kLoad | kStore;

  // Builds an instruction with no memory info yet.
  auto build = [&](unsigned opcode) {
    return BuildMI(mf, DebugLoc(), tii.get(opcode));
  };

  struct Case {
    const char *name;
    MachineInstr *mi;
    std::optional<MemOpInfo> expected;  // nullopt: not a memory op
  };
  std::vector<Case> cases = {
      {"global_load",
       build(AMDGPU::GLOBAL_LOAD_DWORD)
           .addDef(AMDGPU::VGPR10).addReg(AMDGPU::VGPR0_VGPR1).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kVector, true, false}},
      {"global_store",
       build(AMDGPU::GLOBAL_STORE_DWORD)
           .addReg(AMDGPU::VGPR0_VGPR1).addReg(AMDGPU::VGPR2).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kStore)),
       MemOpInfo{MemAccess::kStore, MemType::kVector, true, false}},
      {"global_atomic_add, returns a value",
       build(AMDGPU::GLOBAL_ATOMIC_ADD_RTN)
           .addDef(AMDGPU::VGPR45).addReg(AMDGPU::VGPR0_VGPR1)
           .addReg(AMDGPU::VGPR6).addImm(0).addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kLoadStore)),
       MemOpInfo{MemAccess::kLoad, MemType::kVector, true, false}},
      {"global_atomic_add, no return",
       build(AMDGPU::GLOBAL_ATOMIC_ADD)
           .addReg(AMDGPU::VGPR0_VGPR1).addReg(AMDGPU::VGPR6).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kLoadStore)),
       MemOpInfo{MemAccess::kStore, MemType::kVector, true, false}},
      {"flat_load, flat address space info",
       build(AMDGPU::FLAT_LOAD_DWORD)
           .addDef(AMDGPU::VGPR40).addReg(AMDGPU::VGPR2_VGPR3).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::FLAT_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kFlat, true, true}},
      {"flat_load, global-only info",
       build(AMDGPU::FLAT_LOAD_DWORD)
           .addDef(AMDGPU::VGPR40).addReg(AMDGPU::VGPR2_VGPR3).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kFlat, true, false}},
      {"flat_load, LDS-only info",
       build(AMDGPU::FLAT_LOAD_DWORD)
           .addDef(AMDGPU::VGPR40).addReg(AMDGPU::VGPR2_VGPR3).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::LOCAL_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kFlat, false, true}},
      {"flat_load, no memory info",
       build(AMDGPU::FLAT_LOAD_DWORD)
           .addDef(AMDGPU::VGPR40).addReg(AMDGPU::VGPR2_VGPR3).addImm(0)
           .addImm(0),
       MemOpInfo{MemAccess::kLoad, MemType::kFlat, true, true}},
      {"flat_store, flat address space info",
       build(AMDGPU::FLAT_STORE_DWORD)
           .addReg(AMDGPU::VGPR2_VGPR3).addReg(AMDGPU::VGPR4).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::FLAT_ADDRESS, kStore)),
       MemOpInfo{MemAccess::kStore, MemType::kFlat, true, true}},
      {"buffer_load",
       build(AMDGPU::BUFFER_LOAD_DWORD_OFFSET)
           .addDef(AMDGPU::VGPR0).addReg(AMDGPU::SGPR0_SGPR1_SGPR2_SGPR3)
           .addReg(AMDGPU::SGPR5).addImm(0).addImm(0).addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::GLOBAL_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kVector, true, false}},
      {"buffer_wbinvl1, a cache invalidate",
       build(AMDGPU::BUFFER_WBINVL1), std::nullopt},
      {"ds_read",
       build(AMDGPU::DS_READ_B32_gfx9)
           .addDef(AMDGPU::VGPR41).addReg(AMDGPU::VGPR5).addImm(0).addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::LOCAL_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kLds, false, true}},
      {"ds_write",
       build(AMDGPU::DS_WRITE_B32_gfx9)
           .addReg(AMDGPU::VGPR1).addReg(AMDGPU::VGPR0).addImm(8).addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::LOCAL_ADDRESS, kStore)),
       MemOpInfo{MemAccess::kStore, MemType::kLds, false, true}},
      {"ds_add, returns a value",
       build(AMDGPU::DS_ADD_RTN_U32_gfx9)
           .addDef(AMDGPU::VGPR46).addReg(AMDGPU::VGPR5).addReg(AMDGPU::VGPR6)
           .addImm(0).addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::LOCAL_ADDRESS, kLoadStore)),
       MemOpInfo{MemAccess::kLoad, MemType::kLds, false, true}},
      {"ds_read with the gds bit set",
       build(AMDGPU::DS_READ_B32)
           .addDef(AMDGPU::VGPR43).addReg(AMDGPU::VGPR5).addImm(0).addImm(1)
           .addMemOperand(memory_info(AMDGPUAS::REGION_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kGds, false, true}},
      {"s_load",
       build(AMDGPU::S_LOAD_DWORD_IMM)
           .addDef(AMDGPU::SGPR10).addReg(AMDGPU::SGPR0_SGPR1).addImm(0)
           .addImm(0)
           .addMemOperand(memory_info(AMDGPUAS::CONSTANT_ADDRESS, kLoad)),
       MemOpInfo{MemAccess::kLoad, MemType::kScalar, false, true}},
      // A clock read, not a memory access, but scalar memory by encoding
      // (isSMRD). It writes a register that later code waits on, so it's a
      // load, as the compiler treats it.
      {"s_memtime",
       build(AMDGPU::S_MEMTIME).addDef(AMDGPU::SGPR0_SGPR1),
       MemOpInfo{MemAccess::kLoad, MemType::kScalar, false, true}},
      {"v_add, not a memory op",
       build(AMDGPU::V_ADD_U32_e32)
           .addDef(AMDGPU::VGPR50).addReg(AMDGPU::VGPR11).addReg(AMDGPU::VGPR13),
       std::nullopt},
  };

  auto describe = [](const std::optional<MemOpInfo> &info) {
    if (!info) {
      return std::string("not a memory op");
    }
    const char *const kTypeNames[] = {"vector", "flat", "scalar", "lds", "gds"};
    std::string text = kTypeNames[static_cast<int>(info->type)];
    text += info->access == MemAccess::kLoad ? " load" : " store";
    text += info->counts_in_vmcnt ? ", vmcnt" : "";
    text += info->counts_in_lgkmcnt ? ", lgkmcnt" : "";
    return text;
  };
  auto same = [](const std::optional<MemOpInfo> &a,
                 const std::optional<MemOpInfo> &b) {
    if (!a || !b) {
      return !a && !b;
    }
    return a->access == b->access && a->type == b->type &&
           a->counts_in_vmcnt == b->counts_in_vmcnt &&
           a->counts_in_lgkmcnt == b->counts_in_lgkmcnt;
  };

  int failures = 0;
  for (const Case &test_case : cases) {
    const std::optional<MemOpInfo> actual = ClassifyMemOp(*test_case.mi, st);
    const bool pass = same(actual, test_case.expected);
    llvm::outs() << "    " << test_case.name << ": " << describe(actual)
                 << (pass ? "  PASS" : "  FAIL, expected " +
                                           describe(test_case.expected))
                 << "\n";
    if (!pass) {
      ++failures;
    }
    mf.deleteMachineInstr(test_case.mi);
  }
  if (failures > 0) {
    report_fatal_error("ClassifyMemOp unit tests failed");
  }
}

// A memory node's name in test output: its original node's debug name, or
// "sink".
std::string MemoryNodeName(const MemoryNode &node) {
  if (node.GetOriginalNode() == nullptr) {
    return "sink";
  }
  return node.GetOriginalNode()->GetDebugName().str();
}

// One line per node: its name, kind (load or store for a memory op), latency
// and the loads it uses, e.g. "A user_only latency=0 uses=L1". Comparing these
// as a set checks the nodes without depending on the order the build added
// them.
std::multiset<std::string> MemoryNodeLines(const MemoryGraph &graph) {
  std::multiset<std::string> lines;
  for (const MemoryNode &node : graph.Nodes()) {
    std::string kind;
    switch (node.GetKind()) {
    case MemoryNodeKind::kMemOp:
      kind = node.IsLoad() ? "load" : "store";
      break;
    case MemoryNodeKind::kBarrier:
      kind = "barrier";
      break;
    case MemoryNodeKind::kUserOnly:
      kind = "user_only";
      break;
    case MemoryNodeKind::kSink:
      kind = "sink";
      break;
    }
    std::vector<std::string> load_names;
    for (const MemoryNode *load : node.GetLoadsUsed()) {
      load_names.push_back(MemoryNodeName(*load));
    }
    std::sort(load_names.begin(), load_names.end());
    std::string uses;
    for (const std::string &name : load_names) {
      uses += (uses.empty() ? "" : ",") + name;
    }
    lines.insert(MemoryNodeName(node) + " " + kind + " latency=" +
                 std::to_string(node.GetLlvmLatency()) + " uses=" + uses);
  }
  return lines;
}

// One line per edge, "from->to data" when the later node waits for the
// earlier load's data and "from->to order" otherwise. Read from each node's
// successor lists, or from its predecessor lists when `from_predecessors` is
// set; the two must agree. A multiset, so a duplicated edge shows up.
std::multiset<std::string> MemoryEdgeLines(const MemoryGraph &graph,
                                           bool from_predecessors) {
  auto line = [](const MemoryNode &from, const MemoryNode &to,
                 bool waits_for_data) {
    return MemoryNodeName(from) + "->" + MemoryNodeName(to) +
           (waits_for_data ? " data" : " order");
  };
  std::multiset<std::string> lines;
  for (const MemoryNode &node : graph.Nodes()) {
    if (from_predecessors) {
      for (const MemoryEdge &edge : node.Predecessors()) {
        lines.insert(line(*edge.node, node, edge.waits_for_data));
      }
    } else {
      for (const MemoryEdge &edge : node.Successors()) {
        lines.insert(line(node, *edge.node, edge.waits_for_data));
      }
    }
  }
  return lines;
}

// Compares `actual` with `expected`, printing PASS or FAIL and, on a failure,
// each line missing from `actual` and each line it has that wasn't expected.
bool CheckSameLines(StringRef label, const std::multiset<std::string> &actual,
                    const std::multiset<std::string> &expected) {
  std::vector<std::string> missing;
  std::vector<std::string> unexpected;
  std::set_difference(expected.begin(), expected.end(), actual.begin(),
                      actual.end(), std::back_inserter(missing));
  std::set_difference(actual.begin(), actual.end(), expected.begin(),
                      expected.end(), std::back_inserter(unexpected));
  const bool pass = missing.empty() && unexpected.empty();
  llvm::outs() << "\t\t\t" << label << ": " << (pass ? "PASS" : "FAIL")
               << "\n";
  for (const std::string &line : missing) {
    llvm::outs() << "\t\t\t\tmissing: " << line << "\n";
  }
  for (const std::string &line : unexpected) {
    llvm::outs() << "\t\t\t\tunexpected: " << line << "\n";
  }
  return pass;
}

// Checks the graph's order: ids and topo indices match positions in Nodes()
// and GetTopoOrder(), every edge goes from a lower topo index to a higher one,
// and the sink comes last.
bool CheckMemoryGraphOrder(const MemoryGraph &graph) {
  ArrayRef<MemoryNode> nodes = graph.Nodes();
  ArrayRef<MemoryNode *> topo_order = graph.GetTopoOrder();
  bool pass = topo_order.size() == nodes.size() &&
              topo_order.back() == graph.GetSink();
  for (int index = 0; index < static_cast<int>(nodes.size()); ++index) {
    pass &= nodes[index].GetId() == index;
  }
  for (int index = 0; index < static_cast<int>(topo_order.size()); ++index) {
    pass &= topo_order[index]->GetTopoIndex() == index;
  }
  for (const MemoryNode &node : nodes) {
    for (const MemoryEdge &edge : node.Successors()) {
      pass &= node.GetTopoIndex() < edge.node->GetTopoIndex();
    }
  }
  llvm::outs() << "\t\t\ttopological order: " << (pass ? "PASS" : "FAIL")
               << "\n";
  return pass;
}

// Checks OrderFromSchedule on a hand-picked schedule of the test graph: it
// keeps the schedule's order, drops nodes that aren't in the memory graph, and
// ends with the sink.
bool CheckOrderFromSchedule(const ScheduleGraph &original,
                            const MemoryGraph &graph) {
  std::vector<const ScheduleNode *> schedule;
  for (StringRef name :
       {"N", "L1", "X", "A", "L2", "S", "L3", "U", "B", "L4", "E"}) {
    schedule.push_back(&original.GetNodeByDebugName(name));
  }
  std::string actual;
  for (const MemoryNode *node : graph.OrderFromSchedule(schedule)) {
    actual += (actual.empty() ? "" : " ") + MemoryNodeName(*node);
  }
  const std::string expected = "L1 A L2 S L3 U B L4 sink";
  const bool pass = actual == expected;
  llvm::outs() << "\t\t\torder from schedule: " << actual
               << (pass ? "  PASS" : "  FAIL, expected " + expected) << "\n";
  return pass;
}

// The role of a BuildMemoryGraphTestDAG node, decided by name the way
// MemoryGraph::Build decides it from an instruction. L1 to L4 are loads with
// the LLVM latencies in `load_latencies` and the types in `load_types`, in
// that order. Each type must be vector, LDS or FLAT. A FLAT load counts in
// both queues, as one that may touch global memory or LDS does. S is a vector
// store with LLVM latency 100. B is a barrier.
NodeRole TestDagRole(const ScheduleNode &node, ArrayRef<int> load_latencies,
                     ArrayRef<MemType> load_types) {
  const StringRef name = node.GetDebugName();

  std::optional<MemOpInfo> info;
  int llvm_latency = 0;
  if (name.starts_with("L")) {
    // L1 to L4: the digit picks the latency and the type.
    const int index = name[1] - '1';
    llvm_latency = load_latencies[index];

    // A vector load counts in vmcnt, an LDS load in lgkmcnt, and a FLAT load
    // in both.
    const MemType type = load_types[index];
    if (type == MemType::kVector) {
      info = MemOpInfo{MemAccess::kLoad, MemType::kVector, true, false};
    } else if (type == MemType::kLds) {
      info = MemOpInfo{MemAccess::kLoad, MemType::kLds, false, true};
    } else if (type == MemType::kFlat) {
      info = MemOpInfo{MemAccess::kLoad, MemType::kFlat, true, true};
    } else {
      report_fatal_error("TestDagRole: a load must be vector, LDS or FLAT");
    }
  } else if (name == "S") {
    info = MemOpInfo{MemAccess::kStore, MemType::kVector, true, false};
    llvm_latency = 100;
  }

  NodeRole role;
  if (info) {
    role.mem_op = info;
    role.llvm_latency = llvm_latency;
  } else if (name == "B") {
    role.is_barrier = true;
  }
  return role;
}

// BuildLoadTierTestDAG has three vector loads (L1, L2, L3), one FLAT
// load (L4) and a scalar load (X) independent of the other four.
NodeRole LoadTierTestDagRole(const ScheduleNode &node) {
  if (node.GetDebugName() == "X") {
    return NodeRole{MemOpInfo{MemAccess::kLoad, MemType::kScalar, false, true},
                    100};
  }
  return TestDagRole(
      node, {100, 100, 100, 100},
      {MemType::kVector, MemType::kVector, MemType::kVector, MemType::kFlat});
}

// Prints "label: yes" or "label: no", then PASS when that's `expected`.
bool CheckYesNo(StringRef label, bool actual, bool expected) {
  const bool pass = actual == expected;
  llvm::outs() << "\t\t\t" << label << ": " << (actual ? "yes" : "no")
               << (pass ? "  PASS" : "  FAIL") << "\n";
  return pass;
}

// Two independently built graphs can give L1 the same graph-local ID.
// Only the original L1 should match a lookup by pointer.
bool CheckMemoryNodeLookup() {
  auto original = ScheduleGraph::BuildLoadTierTestDAG();
  auto other = ScheduleGraph::BuildLoadTierTestDAG();
  auto memory =
      MemoryGraph::BuildWithRoleClassifier(*original, LoadTierTestDagRole);
  const ScheduleNode &load = original->GetNodeByDebugName("L1");
  const ScheduleNode &other_load = other->GetNodeByDebugName("L1");
  const int id = load.GetGraphLocalId();
  const MemoryNode *node = memory->GetMemoryNodeByGraphLocalId(id);
  bool pass = CheckYesNo("L1 by graph-local ID",
                         node && node->GetOriginalNode() == &load, true);
  pass &=
      CheckYesNo("L1 by pointer", memory->GetMemoryNode(&load) == node, true);
  pass &= CheckYesNo("same ID in another graph",
                     other_load.GetGraphLocalId() == id, true);
  pass &= CheckYesNo("reject another graph's L1 by pointer",
                     memory->GetMemoryNode(&other_load) == nullptr, true);
  const int entry_id = original->GetEntryNode()->GetGraphLocalId();
  pass &= CheckYesNo("entry has no memory node",
                     !memory->GetMemoryNodeByGraphLocalId(entry_id), true);
  const int past_end = original->GetNumGraphLocalIds();
  pass &= CheckYesNo("out-of-range IDs have no memory node",
                     !memory->GetMemoryNodeByGraphLocalId(-1) &&
                         !memory->GetMemoryNodeByGraphLocalId(past_end),
                     true);
  return pass;
}

// Builds the memory graph of BuildMemoryGraphTestDAG and checks it against
// answers worked out by hand from that factory's drawing. Returns whether
// every check passed.
bool CheckMemoryGraphBuild() {
  auto original = ScheduleGraph::BuildMemoryGraphTestDAG();

  // Every load is a vector load with LLVM latency 100.
  auto graph = MemoryGraph::BuildWithRoleClassifier(
      *original, [&](const ScheduleNode &node) {
        return TestDagRole(node, {100, 100, 100, 100},
                           {MemType::kVector, MemType::kVector,
                            MemType::kVector, MemType::kVector});
      });

  // N, X and E play no role and read no load's data, so they aren't in the
  // graph. A and U are users. The sink uses every load.
  std::multiset<std::string> expected_nodes = {
      "L1 load latency=100 uses=",
      "A user_only latency=0 uses=L1",
      "L2 load latency=100 uses=",
      "S store latency=100 uses=",
      "U user_only latency=0 uses=L2",
      "L3 load latency=100 uses=",
      "B barrier latency=0 uses=",
      "L4 load latency=100 uses=",
      "sink sink latency=0 uses=L1,L2,L3,L4",
  };
  // One edge per pair the original graph orders, "data" exactly where the
  // later node reads the earlier load's data.
  std::multiset<std::string> expected_edges = {
      // L2 reads A's data, but A isn't a load, so A -> L2 is ordering only.
      "L1->A data", "L1->L2 order", "L1->S order", "L1->U order",
      "L1->L3 order", "L1->B order", "L1->L4 order", "L1->sink data",
      "A->L2 order", "A->S order", "A->U order", "A->L3 order", "A->B order",
      "A->L4 order", "A->sink order",
      // No edge between U and L3 either way: the only path would use the
      // weak U ~~> S edge.
      "L2->S order", "L2->U data", "L2->L3 order", "L2->B order",
      "L2->L4 order", "L2->sink data",
      // S reads nothing: its edge from L2 is a may-alias ordering, not data.
      "S->L3 order", "S->B order", "S->L4 order", "S->sink order",
      "U->B order", "U->L4 order", "U->sink order",
      // L3's data edge to the exit node becomes its data edge to the sink.
      "L3->B order", "L3->L4 order", "L3->sink data",
      "B->L4 order", "B->sink order",
      "L4->sink data",
  };

  bool pass = CheckSameLines("nodes", MemoryNodeLines(*graph), expected_nodes);
  pass &= CheckSameLines("edges", MemoryEdgeLines(*graph, false),
                         expected_edges);
  pass &= CheckSameLines("edges from predecessor lists",
                         MemoryEdgeLines(*graph, /*from_predecessors=*/true),
                         expected_edges);
  pass &= CheckMemoryGraphOrder(*graph);
  pass &= CheckOrderFromSchedule(*original, *graph);
  return pass;
}

void RunMemoryGraphBuildUnitTests() {
  llvm::outs() << "\tMemoryGraph build unit tests:\n";
  llvm::outs() << "\t\tBuildMemoryGraphTestDAG:\n";
  bool pass = CheckMemoryGraphBuild();
  llvm::outs() << "\t\tmemory node lookup:\n";
  pass &= CheckMemoryNodeLookup();
  if (!pass) {
    report_fatal_error("MemoryGraph build unit tests failed");
  }
}

// One Ideal test on BuildMemoryGraphTestDAG, with its answer worked out by
// hand from the factory's drawing.
struct IdealTestCase {
  const char *description;
  int load_latencies[4];  // the LLVM latencies of L1, L2, L3 and L4
  MemType load_types[4];  // the types of L1, L2, L3 and L4: vector or LDS

  // Whether Ideal's MLP counts vector loads. The other load types keep their
  // defaults, which leave LDS loads untracked.
  bool vector_loads_tracked;

  LatencySetting setting;
  int expected_elapsed_time;
  int expected_summed_load_flight_time;
  int expected_any_load_in_flight_time;
};

// Runs one Ideal test case and prints its result. Returns whether it passed.
bool CheckIdealCase(const IdealTestCase &test_case) {
  auto original = ScheduleGraph::BuildMemoryGraphTestDAG();
  auto graph = MemoryGraph::BuildWithRoleClassifier(
      *original, [&](const ScheduleNode &node) {
        return TestDagRole(node, test_case.load_latencies,
                           test_case.load_types);
      });

  // The other load types keep their defaults, which leave LDS loads
  // untracked.
  LoadTypes tracked_load_types;
  tracked_load_types.vector = test_case.vector_loads_tracked;

  const IdealScore score =
      graph->ScoreIdeal(test_case.setting, tracked_load_types);
  const MlpMeasure &latency_based_mlp = score.latency_based_mlp;

  // The same division MeasureMlp does, so only rounding can differ. Stays 0
  // when no tracked load is ever in flight, as MeasureMlp's does.
  float expected_mlp = 0;
  if (test_case.expected_any_load_in_flight_time > 0) {
    expected_mlp =
        static_cast<float>(test_case.expected_summed_load_flight_time) /
        test_case.expected_any_load_in_flight_time;
  }

  const bool pass =
      score.elapsed_time == test_case.expected_elapsed_time &&
      latency_based_mlp.summed_load_flight_time ==
          test_case.expected_summed_load_flight_time &&
      latency_based_mlp.any_load_in_flight_time ==
          test_case.expected_any_load_in_flight_time &&
      std::fabs(latency_based_mlp.mlp - expected_mlp) < 1e-6f;

  llvm::outs() << "\t\t" << test_case.description << ": elapsed_time "
               << score.elapsed_time << ", summed_load_flight_time "
               << latency_based_mlp.summed_load_flight_time
               << ", any_load_in_flight_time "
               << latency_based_mlp.any_load_in_flight_time << ", mlp "
               << std::to_string(latency_based_mlp.mlp);
  if (pass) {
    llvm::outs() << "  PASS\n";
  } else {
    llvm::outs() << "  FAIL, expected elapsed_time "
                 << test_case.expected_elapsed_time
                 << ", summed_load_flight_time "
                 << test_case.expected_summed_load_flight_time
                 << ", any_load_in_flight_time "
                 << test_case.expected_any_load_in_flight_time << ", mlp "
                 << std::to_string(expected_mlp) << "\n";
  }
  return pass;
}

// Ideal on BuildMemoryGraphTestDAG. With every load at 100, the longest chain
// of waits is L1 -> A -> L2 -> U -> B -> L4: A waits for L1's data (100), U
// for L2's (200), and L4's own data is back at 300. L3 starts with L2, at 100,
// and its data is back at 200, inside that chain.
//
// In the first four cases, every load is tracked. The loads' flights then
// cover the whole time until elapsed_time with no gaps, so
// any_load_in_flight_time equals elapsed_time. The last two cases leave some
// or all loads untracked.
void RunMemoryGraphIdealUnitTests() {
  llvm::outs() << "\tMemoryGraph Ideal unit tests:\n";

  const IdealTestCase cases[] = {
      // S adds no time, since nothing waits for its data, and it isn't a load.
      {"all loads 100, kLlvm", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       /*vector_loads_tracked=*/true, LatencySetting::kLlvm, 300, 400, 300},
      // Equal latencies, so the same mlp as with kLlvm.
      {"all loads 100, kUnit", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       /*vector_loads_tracked=*/true, LatencySetting::kUnit, 3, 4, 3},
      // A waits for L1's data until 1, and U for L2's until 2. L3 starts at 1
      // and its data is back at 101. B waits for L3, and for the store S, also
      // back at 101, so L4 runs from 101 to 102.
      {"L3 100, other loads 1, kLlvm", {1, 1, 100, 1},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       /*vector_loads_tracked=*/true, LatencySetting::kLlvm, 102, 103, 102},
      // Counting loads ignores that L3 is slower: 4/3 instead of 103/102.
      {"L3 100, other loads 1, kUnit", {1, 1, 100, 1},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       /*vector_loads_tracked=*/true, LatencySetting::kUnit, 3, 4, 3},
      // The loads still take their time, so elapsed_time is unchanged. But no
      // load counts in the MLP, so its parts and the mlp are all 0.
      {"all loads 100, vector loads untracked, kLlvm", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       /*vector_loads_tracked=*/false, LatencySetting::kLlvm, 300, 0, 0},
      // L1 and L4 are vector loads, which are tracked. L2 and L3 are LDS
      // loads, which aren't. When each is in flight:
      //   L1:      0 to 100
      //   L2, L3:  100 to 105  (they come after A, which waits for L1's data)
      //   L4:      200 to 300  (it comes after B, which waits for the store S,
      //                         issued at 100, until 200)
      // From 100 to 200, only the untracked loads and the store are in
      // flight. So the tracked loads are in flight for 200 of the 300:
      // any_load_in_flight_time is 200.
      {"L2 and L3 LDS at 5, L1 and L4 vector at 100, kLlvm", {100, 5, 5, 100},
       {MemType::kVector, MemType::kLds, MemType::kLds, MemType::kVector},
       /*vector_loads_tracked=*/true, LatencySetting::kLlvm, 300, 200, 200},
  };

  bool pass = true;
  for (const IdealTestCase &test_case : cases) {
    pass &= CheckIdealCase(test_case);
  }
  if (!pass) {
    report_fatal_error("MemoryGraph Ideal unit tests failed");
  }
}

// Treat all four loads in BuildMemoryGraphTestDAG as vector loads with
// an LLVM latency of 100 cycles each.
NodeRole TierTestDagRole(const ScheduleNode &node) {
  return TestDagRole(node, {100, 100, 100, 100},
                     {MemType::kVector, MemType::kVector, MemType::kVector,
                      MemType::kVector});
}

// BuildMemoryGraphTestDAG set up the way a region's graph arrives from
// BuildFromSUnits: topologically sorted, with critical paths and an input
// schedule. The input schedule here is the topological order.
std::unique_ptr<ScheduleGraph> BuildTierTestGraph(const MachineFunction &mf) {
  auto graph = ScheduleGraph::BuildMemoryGraphTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();
  return graph;
}

// The debug name of `graph`'s node with graph-local id `graph_local_id`.
std::string NameOfGraphLocalId(const ScheduleGraph &graph,
                               int graph_local_id) {
  for (const ScheduleNode &node : graph.Nodes()) {
    if (node.GetGraphLocalId() == graph_local_id) {
      return node.GetDebugName().str();
    }
  }
  return "?";
}

// A tier structure on `graph` from tiers of node names.
ScheduleTiers
TiersFromNames(const ScheduleGraph &graph,
               const std::vector<std::vector<std::string>> &names_by_tier) {
  ScheduleTiers tiers;
  for (const std::vector<std::string> &names : names_by_tier) {
    std::vector<int> graph_local_ids;
    for (const std::string &name : names) {
      const ScheduleNode &node = graph.GetNodeByDebugName(name);
      graph_local_ids.push_back(node.GetGraphLocalId());
    }
    tiers.graph_local_ids_by_tier.push_back(graph_local_ids);
  }
  return tiers;
}

// One line per tier, "tier k: names", with the names sorted so the line
// doesn't depend on the order the translation listed them in.
std::multiset<std::string> ScheduleTierLines(const ScheduleGraph &graph,
                                             const ScheduleTiers &tiers) {
  std::multiset<std::string> lines;
  for (int tier = 0; tier < tiers.GetNumTiers(); ++tier) {
    std::vector<std::string> names;
    for (int graph_local_id : tiers.graph_local_ids_by_tier[tier]) {
      names.push_back(NameOfGraphLocalId(graph, graph_local_id));
    }
    std::sort(names.begin(), names.end());

    std::string line = "tier " + std::to_string(tier) + ":";
    for (const std::string &name : names) {
      line += " " + name;
    }
    lines.insert(line);
  }
  return lines;
}

// One line per kMemoryTier edge of `graph`, "from->to". A multiset, so a
// duplicated edge shows up.
std::multiset<std::string> MemoryTierEdgeLines(const ScheduleGraph &graph) {
  std::multiset<std::string> lines;
  for (const ScheduleNode &node : graph.Nodes()) {
    for (const ScheduleEdge &edge : node.Successors()) {
      if (edge.kind_ == ScheduleEdge::kMemoryTier) {
        lines.insert(node.GetDebugName().str() + "->" +
                     edge.node_->GetDebugName().str());
      }
    }
  }
  return lines;
}

// Whether every strong edge between nodes of `order` goes forward in it:
// each edge's source comes before its target. Read from the nodes' own
// successor lists, so a tier edge counts like any other.
bool OrderObeysEdges(ArrayRef<const ScheduleNode *> order) {
  DenseMap<const ScheduleNode *, int> position_of;
  for (int position = 0; position < static_cast<int>(order.size());
       ++position) {
    position_of[order[position]] = position;
  }

  for (const ScheduleNode *node : order) {
    const int node_position = position_of.lookup(node);
    for (const ScheduleEdge &edge : node->Successors()) {
      auto successor_it = position_of.find(edge.node_);
      if (edge.IsStrongEdge() && successor_it != position_of.end() &&
          successor_it->second < node_position) {
        return false;
      }
    }
  }
  return true;
}

// Whether the node named `first` comes before the node named `second` in
// `order`.
bool ComesBefore(ArrayRef<const ScheduleNode *> order, StringRef first,
                 StringRef second) {
  for (const ScheduleNode *node : order) {
    if (node->GetDebugName() == first) {
      return true;
    }
    if (node->GetDebugName() == second) {
      return false;
    }
  }
  return false;
}

bool CheckTierCounts(const ScheduleTiers &tiers, int expected_total,
                     int expected_load_tiers) {
  const int total = tiers.GetNumTiers();
  const int load_tiers = tiers.GetNumLoadTiers();
  llvm::outs() << "\t\t\ttiers=" << total << ", load tiers=" << load_tiers;
  if (total != expected_total || load_tiers != expected_load_tiers) {
    llvm::outs() << "  FAIL, expected " << expected_total << " tiers, "
                 << expected_load_tiers << " load tiers\n";
    return false;
  }
  llvm::outs() << "  PASS\n";
  return true;
}

// With no load filter, BuildMemoryGraphTestDAG has four ideal tiers.
//
//   Tier 0. L1 can issue immediately.
//   Tier 1. A uses L1's result. L2, S and L3 must follow A in that order,
//           but none of them uses another load's result.
//   Tier 2. U uses L2's result. Barrier B waits for L2, S and L3 to finish.
//           L4 must follow B and can share its tier.
//   Tier 3. The sink waits for L4's result. It has no instruction, so
//           only the first three tiers appear in ScheduleTiers.
bool CheckIdealTiers() {
  auto original = ScheduleGraph::BuildMemoryGraphTestDAG();
  auto graph =
      MemoryGraph::BuildWithRoleClassifier(*original, TierTestDagRole);

  // Every memory node's tier, the sink included.
  const MemoryTiers tiers = graph->GetIdealTiers();
  std::multiset<std::string> tier_lines;
  for (const MemoryNode &node : graph->Nodes()) {
    tier_lines.insert(MemoryNodeName(node) + " " +
                      std::to_string(tiers.tier_by_node_id[node.GetId()]));
  }
  bool pass = CheckSameLines(
      "ideal tiers", tier_lines,
      {"L1 0", "A 1", "L2 1", "S 1", "L3 1", "U 2", "B 2", "L4 2", "sink 3"});

  // The same tiers on the original graph. The sink has no original node, and
  // N, X and E aren't in the memory graph.
  const ScheduleTiers schedule_tiers = graph->GetIdealTiersInOriginalGraph();
  pass &= CheckSameLines("ideal tiers in the original graph",
                         ScheduleTierLines(*original, schedule_tiers),
                         {"tier 0: L1", "tier 1: A L2 L3 S", "tier 2: B L4 U"});
  pass &= CheckTierCounts(schedule_tiers, 3, 3);
  pass &= CheckYesNo("unfiltered assignment has no load selection",
                     !schedule_tiers.load_types.has_value(), true);

  // S must follow L2 because they may access the same address. S uses no
  // load result, so selecting every load still leaves this store untiered.
  const ScheduleTiers all_loads =
      graph->GetIdealScheduleTiers(LoadTypes::All());
  pass &= CheckSameLines("all load types selected",
                         ScheduleTierLines(*original, all_loads),
                         {"tier 0: L1", "tier 1: A L2 L3", "tier 2: B L4 U"});
  pass &= CheckTierCounts(all_loads, 3, 3);
  return pass;
}

// L3 needs L1's result. Barrier B waits for L2 and L3, and L4 can issue
// after B in the same tier. Store S needs L4's result. The scalar load X
// and its user U have no tier unless we select scalar loads.
bool CheckLoadTypeSelection(const ScheduleGraph &original,
                            const MemoryGraph &memory,
                            const ScheduleTiers &ideal) {
  bool pass = CheckSameLines(
      "vector and FLAT tiers", ScheduleTierLines(original, ideal),
      {"tier 0: L1 L2", "tier 1: L3", "tier 2: B L4", "tier 3: S"});
  pass &= CheckTierCounts(ideal, 4, 3);

  LoadTypes types;
  types.flat = false;
  const ScheduleTiers vector_only = memory.GetIdealScheduleTiers(types);
  pass &= CheckSameLines("without FLAT, L4 and S stay out",
                         ScheduleTierLines(original, vector_only),
                         {"tier 0: L1 L2", "tier 1: L3", "tier 2: B"});

  types.vector = false;
  const ScheduleTiers none = memory.GetIdealScheduleTiers(types);
  pass &= CheckSameLines("no selected loads", ScheduleTierLines(original, none),
                         {});
  pass &= CheckTierCounts(none, 0, 0);

  types.scalar = true;
  const ScheduleTiers scalar_only = memory.GetIdealScheduleTiers(types);
  pass &= CheckSameLines("scalar load and its user only",
                         ScheduleTierLines(original, scalar_only),
                         {"tier 0: X", "tier 1: U"});
  pass &= CheckTierCounts(scalar_only, 2, 1);
  return pass;
}

// L1 and L2 start in tier zero. The barrier waits for L2 and for L3,
// which uses L1's result. Compare moving each of the two initial loads.
bool CheckLoadMoves(const ScheduleGraph &original, const MemoryGraph &memory,
                    const ScheduleTiers &ideal) {
  const ScheduleNode &l1 = original.GetNodeByDebugName("L1");
  const ScheduleNode &l2 = original.GetNodeByDebugName("L2");
  const ScheduleNode &l3 = original.GetNodeByDebugName("L3");

  // L2 can join L3 in tier 1 because the barrier already follows L3 in
  // tier 2. Neither the barrier nor the instructions after it need to move.
  const ScheduleTiers moved_l2 = memory.BumpLoadToNextTier(ideal, l2);
  bool pass = CheckSameLines(
      "moving L2 keeps the barrier in tier 2",
      ScheduleTierLines(original, moved_l2),
      {"tier 0: L1", "tier 1: L2 L3", "tier 2: B L4", "tier 3: S"});
  pass &= CheckTierCounts(moved_l2, 4, 3);

  // Moving L1 delays L3. The barrier and the load after it (L4) must
  // follow L3, and store S needs L4's result.
  const ScheduleTiers moved_l1 = memory.BumpLoadToNextTier(ideal, l1);
  pass &= CheckSameLines(
      "moving L1 delays L3, the barrier, L4 and S",
      ScheduleTierLines(original, moved_l1),
      {"tier 0: L2", "tier 1: L1", "tier 2: L3", "tier 3: B L4", "tier 4: S"});
  pass &= CheckTierCounts(moved_l1, 5, 4);

  // Keep L2 in tier 1 and move L3 from tier 1 to tier 2. The barrier and L4
  // must follow L3, and S needs L4's result, so each moves one tier later. If
  // we forgot the earlier move, L2 would be back in tier 0.
  const ScheduleTiers moved_both = memory.BumpLoadToNextTier(moved_l2, l3);
  pass &= CheckSameLines(
      "moving L3 preserves the earlier move of L2",
      ScheduleTierLines(original, moved_both),
      {"tier 0: L1", "tier 1: L2", "tier 2: L3", "tier 3: B L4", "tier 4: S"});
  pass &= CheckTierCounts(moved_both, 5, 4);
  pass &= CheckSameLines(
      "the ideal assignment is unchanged", ScheduleTierLines(original, ideal),
      {"tier 0: L1 L2", "tier 1: L3", "tier 2: B L4", "tier 3: S"});
  return pass;
}

// Moving L1 delays the barrier. With FLAT loads excluded, neither L4 nor
// its user S should acquire a tier when we propagate that change.
bool CheckLoadMovePreservesSelection(const ScheduleGraph &original,
                                     const MemoryGraph &memory) {
  LoadTypes types;
  types.flat = false;
  const ScheduleTiers vector_only = memory.GetIdealScheduleTiers(types);
  const ScheduleTiers moved =
      memory.BumpLoadToNextTier(vector_only, original.GetNodeByDebugName("L1"));
  bool pass = CheckSameLines(
      "moving L1 keeps L4 and S untiered", ScheduleTierLines(original, moved),
      {"tier 0: L2", "tier 1: L1", "tier 2: L3", "tier 3: B"});
  pass &= CheckTierCounts(moved, 4, 3);
  return pass;
}

// Enforcing the default tiers must order L2 before L3 without adding
// any edges to or from the independent scalar load X or its user U.
bool CheckSelectiveTierEdges(ScheduleGraph &original,
                             const ScheduleTiers &ideal) {
  original.EnforceMemoryTiers(ideal, TierEdgePolicy::kFull);
  bool pass = CheckSameLines(
      "vector and FLAT tier edges", MemoryTierEdgeLines(original),
      {"L1->L3", "L2->L3", "L3->B", "L3->L4", "B->S", "L4->S"});
  const auto order = original.GetInputScheduleConstructor().GetScheduleOrder();
  pass &= CheckYesNo("order obeys original and tier edges",
                     OrderObeysEdges(order), /*expected=*/true);
  return pass;
}

bool CheckSelectiveLoadTiers(const MachineFunction &mf) {
  auto original = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  original->PopulateInputScheduleConstructorByTopoOrder();
  auto memory =
      MemoryGraph::BuildWithRoleClassifier(*original, LoadTierTestDagRole);
  const ScheduleTiers ideal = memory->GetIdealScheduleTiers(LoadTypes{});

  bool pass = CheckLoadTypeSelection(*original, *memory, ideal);
  pass &= CheckLoadMoves(*original, *memory, ideal);
  pass &= CheckLoadMovePreservesSelection(*original, *memory);
  // Enforce the tiers last because doing so changes the graph's edges.
  pass &= CheckSelectiveTierEdges(*original, ideal);
  return pass;
}

// Can we issue both vector loads before using the first load's result?
// In this test we can't. The graph requires the following order.
//
//   L1   Issue the first vector load.
//   A    Use L1's result to compute the address for L2.
//   L2   Load from local data share (LDS) at that address.
//   S    Store through a generic (FLAT) pointer.
//   L3   Issue the second vector load from global memory.
//
// The compiler cannot tell which address S will write. If it writes the
// LDS location read by L2, L2 must go first. If it writes the global
// location read by L3, L3 must go last. The order L2, S, L3 covers both
// possibilities even though L2 and L3 access separate memory spaces.
//
// L1 goes in tier 0 and its first use, A, goes in tier 1. Putting L3 in
// tier 0 would force it to issue before A. But even though L2 and S get
// no tier, their dependencies still require L3 to issue after A. The
// earliest legal tier for L3 is therefore tier 1, where A can go first.
bool CheckTiersThroughUntieredNodes() {
  auto original = ScheduleGraph::BuildMemoryGraphTestDAG();
  auto graph = MemoryGraph::BuildWithRoleClassifier(
      *original, [](const ScheduleNode &node) {
        if (node.GetDebugName() == "S") {
          return NodeRole{
              MemOpInfo{MemAccess::kStore, MemType::kFlat, true, true}, 100};
        }
        return TestDagRole(node, {100, 100, 100, 100},
                           {MemType::kVector, MemType::kLds,
                            MemType::kVector, MemType::kVector});
      });
  const ScheduleTiers tiers = graph->GetIdealScheduleTiers(LoadTypes{});
  return CheckSameLines("order through untiered LDS load and FLAT store",
                        ScheduleTierLines(*original, tiers),
                        {"tier 0: L1", "tier 1: A L3", "tier 2: B L4"});
}

// EnforceMemoryTiers with the ideal tiers: the edges it adds, and the input
// schedule it replaces.
bool CheckEnforceIdealTiers(const MachineFunction &mf) {
  auto original = BuildTierTestGraph(mf);
  auto memory_graph =
      MemoryGraph::BuildWithRoleClassifier(*original, TierTestDagRole);
  const ScheduleTiers tiers = memory_graph->GetIdealTiersInOriginalGraph();

  // The topological order puts U (tier 2) before S (tier 1), so the input
  // breaks the tiers before the edges go in. Checked, so that the
  // replacement below is really exercised.
  bool pass = CheckYesNo(
      "U before S in the input before",
      ComesBefore(original->GetInputScheduleConstructor().GetScheduleOrder(),
                  "U", "S"),
      /*expected=*/true);

  original->EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);

  // Each node of a tier gets an edge to each node of the next: L1 to the
  // four nodes of tier 1, and each of those to the three of tier 2.
  pass &= CheckSameLines("tier edges", MemoryTierEdgeLines(*original),
                         {"L1->A", "L1->L2", "L1->S", "L1->L3",
                          "A->U", "A->B", "A->L4",
                          "L2->U", "L2->B", "L2->L4",
                          "S->U", "S->B", "S->L4",
                          "L3->U", "L3->B", "L3->L4"});

  // With the tier edges in place, an input that obeys every edge keeps the
  // tiers.
  pass &= CheckYesNo(
      "input obeys every edge after",
      OrderObeysEdges(original->GetInputScheduleConstructor().GetScheduleOrder()),
      /*expected=*/true);
  return pass;
}

// EnforceMemoryTiers with L1, then L4. The topological order already has L1
// before L4, so the input schedule is kept.
bool CheckEnforceTiersKeepsInput(const MachineFunction &mf) {
  auto original = BuildTierTestGraph(mf);
  const ScheduleTiers tiers = TiersFromNames(*original, {{"L1"}, {"L4"}});
  const ScheduleConstructor *input_before =
      &original->GetInputScheduleConstructor();

  original->EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);

  bool pass = CheckSameLines("tier edges", MemoryTierEdgeLines(*original),
                             {"L1->L4"});
  pass &= CheckYesNo("input kept",
                     &original->GetInputScheduleConstructor() == input_before,
                     /*expected=*/true);
  return pass;
}

// The two tier counts differ only if a tier is empty. MemoryGraph never builds
// an empty tier, so assign the tiers by hand.
bool CheckEmptyTierCounts(const MachineFunction &mf) {
  auto original = BuildTierTestGraph(mf);
  const ScheduleTiers tiers = TiersFromNames(*original, {{"L1"}, {}, {"L4"}});
  bool pass =
      CheckYesNo("only nonempty tiers count", tiers.GetNumTiers() == 2, true);
  pass &= CheckYesNo("three tiers including the empty middle tier",
                     tiers.GetNumTiersIncludingEmpty() == 3, true);
  return pass;
}

// EnforceMemoryTiers with the ideal tiers, on an input order that isn't the
// topological one: X comes late, which the graph allows (X only follows N
// and comes before E). U is in tier 2 and S, L3 in tier 1, so the input
// breaks the tiers and is repaired: S and L3 move up to just before U, and
// everything else keeps its place. A breadth-first order would instead move
// X up to third, since it's ready that early.
//
// The nodes and dependencies come from the synthetic graph. The machine
// function supplies the subtarget and register information for scheduling.
bool CheckEnforceTiersRepairsInputOrder(const MachineFunction &mf) {
  auto original = BuildTierTestGraph(mf);
  auto memory_graph =
      MemoryGraph::BuildWithRoleClassifier(*original, TierTestDagRole);
  const ScheduleTiers tiers = memory_graph->GetIdealTiersInOriginalGraph();

  // The input order, with X late.
  std::vector<const ScheduleNode *> input_order;
  for (StringRef name :
       {"N", "L1", "A", "L2", "U", "S", "L3", "B", "L4", "X", "E"}) {
    input_order.push_back(&original->GetNodeByDebugName(name));
  }
  original->SetInputScheduleForTest(input_order);

  original->EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);

  // The input order afterwards, as a line of names.
  std::string actual;
  for (const ScheduleNode *node :
       original->GetInputScheduleConstructor().GetScheduleOrder()) {
    actual += (actual.empty() ? "" : " ") + node->GetDebugName().str();
  }
  const std::string expected = "N L1 A L2 S L3 U B L4 X E";
  const bool pass = actual == expected;
  llvm::outs() << "\t\t\trepaired input order: " << actual
               << (pass ? "  PASS" : "  FAIL, expected " + expected) << "\n";
  return pass;
}

// Check that Clone preserved the edges and redirected every endpoint to
// the copy. An edge pointing back into the original would have exactly
// the right name, kind and latency but the wrong address.
bool EdgesPointIntoClone(const ScheduleGraph &clone,
                         ArrayRef<ScheduleEdge> original_edges,
                         ArrayRef<ScheduleEdge> copied_edges) {
  if (original_edges.size() != copied_edges.size()) {
    return false;
  }
  for (int i = 0; i < static_cast<int>(original_edges.size()); ++i) {
    const ScheduleEdge &edge = original_edges[i];
    const ScheduleEdge &copy = copied_edges[i];
    if (copy.node_ != &clone.GetNodeByDebugName(edge.node_->GetDebugName()) ||
        copy.kind_ != edge.kind_ || copy.latency_ != edge.latency_) {
      return false;
    }
  }
  return true;
}

// A clone owns its nodes and edges. Match nodes by name so we can check
// both kinds of ID independently of the order in which nodes were copied.
bool CheckClonedNodesAndEdges(const ScheduleGraph &original,
                              const ScheduleGraph &clone) {
  std::set<int64_t> global_ids = {original.GetId(), clone.GetId()};
  bool local_ids_match =
      original.GetNumGraphLocalIds() == clone.GetNumGraphLocalIds();
  bool edges_match = true;
  for (const ScheduleNode &node : original.Nodes()) {
    const ScheduleNode &copy = clone.GetNodeByDebugName(node.GetDebugName());
    global_ids.insert(node.GetId());
    global_ids.insert(copy.GetId());
    local_ids_match &= node.GetGraphLocalId() == copy.GetGraphLocalId();
    edges_match &= EdgesPointIntoClone(clone, node.Predecessors(),
                                       copy.Predecessors());
    edges_match &= EdgesPointIntoClone(clone, node.Successors(),
                                       copy.Successors());
  }
  // Count one global ID for each graph and one for each node.
  const int expected_ids = 2 * (original.Size() + 1);
  bool pass = CheckYesNo(
      "distinct global IDs for both graphs and every node",
      clone.Size() == original.Size() &&
          static_cast<int>(global_ids.size()) == expected_ids,
      true);
  pass &= CheckYesNo("preserved graph-local IDs", local_ids_match, true);
  pass &= CheckYesNo("both edge lists point into the clone", edges_match, true);
  return pass;
}

// Check the cached results before making any changes. Recomputing them
// first would hide a missing or incorrectly copied analysis.
bool ClonedAnalysesMatch(const ScheduleGraph &original,
                         const ScheduleGraph &clone) {
  if (!clone.HasCriticalPaths() || !clone.HasReachability() ||
      !clone.HasReducedGraph() || !clone.HasDominatorTree() ||
      clone.GetTopoOrder().size() != original.GetTopoOrder().size()) {
    return false;
  }
  for (const ScheduleNode &node : original.Nodes()) {
    const ScheduleNode &copy = clone.GetNodeByDebugName(node.GetDebugName());
    const int index = node.GetTopoIndex();
    if (copy.GetTopoIndex() != index || clone.GetTopoOrder()[index] != &copy ||
        clone.GetCriticalPathFromEntry(&copy) !=
            original.GetCriticalPathFromEntry(&node) ||
        clone.GetCriticalPathFromExit(&copy) !=
            original.GetCriticalPathFromExit(&node) ||
        clone.GetDominatorTree().GetIDom(&copy) !=
            original.GetDominatorTree().GetIDom(&node)) {
      return false;
    }
    for (int other = 0; other < original.Size(); ++other) {
      if (clone.IsReachableInDag(index, other) !=
          original.IsReachableInDag(index, other)) {
        return false;
      }
    }
  }
  const auto &before = original.GetReducedGraph();
  const auto &after = clone.GetReducedGraph();
  return before.successors_by_topo_index == after.successors_by_topo_index &&
         before.predecessors_by_topo_index == after.predecessors_by_topo_index;
}

void SetNamedInputOrder(ScheduleGraph &graph, ArrayRef<StringRef> names) {
  std::vector<const ScheduleNode *> order;
  for (StringRef name : names) {
    order.push_back(&graph.GetNodeByDebugName(name));
  }
  graph.SetInputScheduleForTest(order);
}

// Check that the input schedule contains this graph's own nodes in the
// expected order. A pointer into a different graph would print the same name.
bool HasInputOrder(const ScheduleGraph &graph, ArrayRef<StringRef> names) {
  const auto order = graph.GetInputScheduleConstructor().GetScheduleOrder();
  if (order.size() != names.size()) {
    return false;
  }
  for (int i = 0; i < static_cast<int>(names.size()); ++i) {
    if (order[i] != &graph.GetNodeByDebugName(names[i])) {
      return false;
    }
  }
  return true;
}

// Check that adding a dependency to the clone leaves the original graph
// intact. Of the three synthetic instructions A, B and C, only B has to
// precede C in the original. In the clone we also require A to precede C.
bool CheckCloneIndependence(const ScheduleGraph &original,
                            ScheduleGraph &clone) {
  const auto &input = original.GetInputScheduleConstructor();
  const int length = input.GetLengthTracker().GetCurrentCycle();
  const ScheduleNode &original_a = original.GetNodeByDebugName("A");
  const ScheduleNode &original_c = original.GetNodeByDebugName("C");
  const int successors = original_a.NumSuccessors();
  const int predecessors = original_c.NumPredecessors();

  // A seven-cycle dependency also makes a stale length tracker detectable.
  ScheduleNode *a = clone.GetTopoOrder()[original_a.GetTopoIndex()];
  ScheduleNode *c = clone.GetTopoOrder()[original_c.GetTopoIndex()];
  clone.AddEdge(a, c, ScheduleEdge::kData, /*latency=*/7);
  bool pass = CheckYesNo(
      "adding an edge invalidates only the clone's analyses",
      !clone.IsTopoSorted() && !clone.HasReachability() &&
          !clone.HasCriticalPaths() && !clone.HasDominatorTree() &&
          original.IsTopoSorted() && original.HasReachability() &&
          original.HasCriticalPaths() && original.HasDominatorTree(),
      true);

  clone.ValidateAndComputeTopologicalOrder();
  clone.ComputeCriticalPaths();
  clone.RepairInputScheduleToObeyEdges();
  const auto &repaired = clone.GetInputScheduleConstructor();
  pass &= CheckYesNo(
      "the clone now issues B A C and takes longer",
      HasInputOrder(clone, {"Entry", "B", "A", "C", "Exit"}) &&
          repaired.GetLengthTracker().GetCurrentCycle() > length,
      true);
  const auto &unchanged = original.GetInputScheduleConstructor();
  pass &= CheckYesNo(
      "original keeps its edges, B C A and schedule length",
      original_a.NumSuccessors() == successors &&
          original_c.NumPredecessors() == predecessors &&
          HasInputOrder(original, {"Entry", "B", "C", "A", "Exit"}) &&
          unchanged.GetLengthTracker().GetCurrentCycle() == length,
      true);
  return pass;
}

// Check that ScheduleGraph::Clone preserves both the graph's topological
// order and its input schedule, then verify that the copy can be changed
// independently.
//
// BuildEntryExitWiringTestDAG creates three synthetic instructions named
// A, B and C. C uses B's result, so B must precede C.
// The weak edge from A to B only suggests an order, so A can go last.
//
// The topological sort produces A B C. We deliberately set the input
// schedule to B C A so the test catches a clone that uses the topological
// order in place of the input schedule.
void RunScheduleGraphCloneShakedown(const MachineFunction &mf) {
  llvm::outs() << "  ScheduleGraph::Clone:\n";
  auto original = ScheduleGraph::BuildEntryExitWiringTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  original->ComputeTransitiveReductionAndReachability();
  original->ComputeDominatorTree();
  const StringRef input[] = {"Entry", "B", "C", "A", "Exit"};
  SetNamedInputOrder(*original, input);

  auto clone = original->Clone();
  bool pass = CheckClonedNodesAndEdges(*original, *clone);
  pass &= CheckYesNo(
      "entry and exit belong to the clone",
      clone->GetEntryNode() == &clone->GetNodeByDebugName("Entry") &&
          clone->GetExitNode() == &clone->GetNodeByDebugName("Exit"),
      true);
  pass &= CheckYesNo(
      "same machine function, separate register tables",
      &clone->GetMachineFunction() == &mf &&
          &clone->GetNodeRegInfoTable() != &original->GetNodeRegInfoTable(),
      true);
  pass &= CheckYesNo("cached graph analyses match before any changes",
                     ClonedAnalysesMatch(*original, *clone), true);
  const ScheduleConstructor &original_input_schedule =
      original->GetInputScheduleConstructor();
  const ScheduleConstructor &clone_input_schedule =
      clone->GetInputScheduleConstructor();
  pass &= CheckYesNo(
      "clone replays B C A on its own nodes",
      &clone_input_schedule.GetGraph() == clone.get() &&
          HasInputOrder(*clone, input) &&
          clone_input_schedule.GetLengthTracker().GetCurrentCycle() ==
              original_input_schedule.GetLengthTracker().GetCurrentCycle(),
      true);
  if (!pass || !CheckCloneIndependence(*original, *clone)) {
    report_fatal_error("ScheduleGraph::Clone shakedown failed");
  }
}

// Test that two tier assignments from one MemoryGraph can be enforced
// independently. Changing either copy must leave the other copy and the
// original graph free of that change.
//
// The input issues loads in the order L1, L3, L2. L3 needs L1's result,
// while L2 is independent. The ideal tiers move L2 ahead of L3. Delaying
// L1 by one tier moves L2 ahead of both loads instead.
bool CheckIndependentTierAssignments(const MachineFunction &mf) {
  auto original = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  const StringRef input[] = {"N", "L1", "L3", "L2", "X",
                             "U", "B", "L4", "S", "E"};
  SetNamedInputOrder(*original, input);
  auto memory =
      MemoryGraph::BuildWithRoleClassifier(*original, LoadTierTestDagRole);
  original->ComputeDominatorTree();
  const ScheduleTiers ideal = memory->GetIdealScheduleTiers(LoadTypes{});
  auto first = original->Clone();
  auto second = original->Clone();
  bool pass = CheckYesNo(
      "both clones start in the input order",
      HasInputOrder(*first, input) && HasInputOrder(*second, input), true);

  first->EnforceMemoryTiers(ideal, TierEdgePolicy::kFull);
  pass &= CheckYesNo("second clone still has its original edges and order",
                     MemoryTierEdgeLines(*second).empty() &&
                         HasInputOrder(*second, input) &&
                         second->HasReachability(),
                     true);
  const ScheduleTiers moved =
      memory->BumpLoadToNextTier(ideal, second->GetNodeByDebugName("L1"));
  second->EnforceMemoryTiers(moved, TierEdgePolicy::kFull);

  pass &= CheckSameLines(
      "ideal tier edges on first clone", MemoryTierEdgeLines(*first),
      {"L1->L3", "L2->L3", "L3->B", "L3->L4", "B->S", "L4->S"});
  pass &= CheckSameLines(
      "tier edges after delaying L1 on second clone",
      MemoryTierEdgeLines(*second),
      {"L2->L1", "L1->L3", "L3->B", "L3->L4", "B->S", "L4->S"});
  pass &= CheckYesNo("first clone issues L1, L2, L3",
                     HasInputOrder(*first, {"N", "L1", "L2", "L3", "X",
                                            "U", "B", "L4", "S", "E"}), true);
  pass &= CheckYesNo("second clone issues L2, L1, L3",
                     HasInputOrder(*second, {"N", "L2", "L1", "L3", "X",
                                             "U", "B", "L4", "S", "E"}), true);
  pass &= CheckYesNo("original keeps its edges, order and analyses",
                     MemoryTierEdgeLines(*original).empty() &&
                         HasInputOrder(*original, input) &&
                         original->HasReachability() &&
                         original->HasDominatorTree(),
                     true);
  return pass;
}

// Assign tiers by hand on BuildLoadTierTestDAG. Loads L1, L2 and L4 are in
// tiers 0, 1 and 2. U shares tier 1 with L2 and stands for a user of L1. The
// graph itself doesn't order U against any of these loads, so the tier edges
// alone decide where it can go.
ScheduleTiers BuildTiersWithMovableUser(const ScheduleGraph &graph) {
  ScheduleTiers tiers = TiersFromNames(graph, {{"L1"}, {"L2", "U"}, {"L4"}});
  tiers.roles_by_graph_local_id.resize(graph.GetNumGraphLocalIds());
  for (StringRef name : {"L1", "L2", "L4"}) {
    const int id = graph.GetNodeByDebugName(name).GetGraphLocalId();
    tiers.roles_by_graph_local_id[id].is_selected_load = true;
  }
  return tiers;
}

// Check that TierEdgePolicy::kOrderedLoads lets a user issue after a load in
// a later tier, while the loads themselves stay in tier order.
//
// The first input issues U (tier 1) after L4 (tier 2). kFull must move U and
// its predecessor X ahead of L4. kOrderedLoads must keep the input as it is.
// The other two inputs break the tiers, so kOrderedLoads must repair them. One
// issues U before L1 (tier 0), with the loads themselves in order. The other
// issues L2 before L1.
bool CheckOrderedLoadsTierEdges(const MachineFunction &mf) {
  auto original = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  const ScheduleTiers tiers = BuildTiersWithMovableUser(*original);

  const StringRef user_after_l4[] = {"N", "L1", "L2", "L3", "B",
                                     "L4", "X", "U", "S", "E"};
  SetNamedInputOrder(*original, user_after_l4);
  auto full = original->Clone();
  auto ordered_loads = original->Clone();

  full->EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);
  bool pass = CheckSameLines("full tier edges", MemoryTierEdgeLines(*full),
                             {"L1->L2", "L1->U", "L2->L4", "U->L4"});
  pass &= CheckYesNo("full moves X and U ahead of L4",
                     HasInputOrder(*full, {"N", "L1", "L2", "L3", "B", "X",
                                           "U", "L4", "S", "E"}),
                     true);

  ordered_loads->EnforceMemoryTiers(tiers, TierEdgePolicy::kOrderedLoads);
  pass &= CheckSameLines("ordered_loads tier edges",
                         MemoryTierEdgeLines(*ordered_loads),
                         {"L1->L2", "L1->U", "L2->L4"});
  pass &= CheckYesNo("ordered_loads keeps U after L4",
                     HasInputOrder(*ordered_loads, user_after_l4), true);

  const StringRef user_first[] = {"N", "X", "U", "L1", "L2",
                                  "L3", "B", "L4", "S", "E"};
  SetNamedInputOrder(*original, user_first);
  auto early_user = original->Clone();
  early_user->EnforceMemoryTiers(tiers, TierEdgePolicy::kOrderedLoads);
  pass &= CheckYesNo("ordered_loads moves L1 ahead of U",
                     HasInputOrder(*early_user, {"N", "X", "L1", "U", "L2",
                                                 "L3", "B", "L4", "S", "E"}),
                     true);

  const StringRef l2_first[] = {"N", "L2", "L1", "L3", "B",
                                "L4", "X", "U", "S", "E"};
  SetNamedInputOrder(*original, l2_first);
  original->EnforceMemoryTiers(tiers, TierEdgePolicy::kOrderedLoads);
  pass &= CheckYesNo("ordered_loads moves L1 ahead of L2",
                     HasInputOrder(*original, user_after_l4), true);
  return pass;
}

// Give the tests a schedule whose register pressure we can predict by hand.
// The tests use four tiers from BuildLoadTierTestDAG. Loads L1 and L2 share
// tier 0. Load L3 uses L1's result in tier 1. Barrier B and load L4 share
// tier 2. Store S uses L4's result in tier 3. N and E mark entry and exit.
//
// We choose the register counts independently of the buffers. L1 uses
// the full hardware VGPR limit until L3 reads its result. L3 needs one VGPR
// for its own result. Two untiered instructions, X and U, let us move a
// pressure peak simply by changing where we schedule them. X needs one
// temporary VGPR. U needs three temporary VGPRs and one more SGPR than
// the hardware allows at the target. All other nodes use no registers.
std::unique_ptr<ScheduleGraph> BuildTierPressureTestGraph(
    MachineFunction &mf, int target,
    const RegisterBufferConfig *buffers = nullptr) {
  auto graph = ScheduleGraph::BuildLoadTierTestDAG(&mf, buffers);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  const auto &unbuffered =
      RegisterOccupancyModel::Get(graph->GetSubtarget(), {});
  const int vgpr_limit = unbuffered.GetMaxVGPRs(target);
  const int sgpr_limit = unbuffered.GetMaxSGPRs(target);

  NodeRegInfoTable table(graph->GetNumGraphLocalIds());
  const LaneBitmask lane = LaneBitmask::getLane(0);
  auto &registers = mf.getRegInfo();
  const ScheduleNode &load = graph->GetNodeByDebugName("L1");
  const ScheduleNode &user = graph->GetNodeByDebugName("L3");
  for (int i = 0; i < vgpr_limit; ++i) {
    Register reg = registers.createVirtualRegister(&AMDGPU::VGPR_32RegClass);
    table.AddDef(&load, reg.id(), lane);
    table.AddUse(&user, reg.id(), lane);
  }

  auto add_temporaries = [&](StringRef name, const TargetRegisterClass &rc,
                             int count) {
    const ScheduleNode &node = graph->GetNodeByDebugName(name);
    for (int i = 0; i < count; ++i) {
      Register reg = registers.createVirtualRegister(&rc);
      table.AddDeadDef(&node, reg.id(), lane);
    }
  };
  add_temporaries("X", AMDGPU::VGPR_32RegClass, 1);
  add_temporaries("U", AMDGPU::VGPR_32RegClass, 3);
  add_temporaries("U", AMDGPU::SReg_32RegClass, sgpr_limit + 1);
  add_temporaries("L3", AMDGPU::VGPR_32RegClass, 1);

  std::vector<int> order;
  for (const ScheduleNode *node : graph->GetTopoOrder()) {
    order.push_back(node->GetGraphLocalId());
  }
  // NumberValues gives each write to a register lane its own value ID
  // and links each read to the most recent write in this order. Each
  // value L1 writes has one reader, L3. The temporary results have none,
  // so the tracker counts them at the instruction that writes them and
  // then frees them. Every order we test keeps L1 before L3, so we can
  // establish these links once and reuse them for each schedule.
  table.NumberValues(order);
  graph->SetNodeRegInfoTable(std::move(table));
  return graph;
}

// Replay the named nodes in the exact order under test so each pressure
// measurement has a known position relative to the tier boundaries.
ScheduleTierPressures MeasureTierPressureInOrder(
    ScheduleGraph &graph, int target, std::initializer_list<StringRef> names,
    function_ref<NodeRole(const ScheduleNode &)> role = LoadTierTestDagRole) {
  auto memory_graph = MemoryGraph::BuildWithRoleClassifier(graph, role);
  const ScheduleTiers tiers = memory_graph->GetIdealScheduleTiers(LoadTypes{});

  ScheduleConstructor schedule(graph);
  for (StringRef name : names) {
    schedule.Schedule(&graph.GetNodeByDebugName(name));
  }
  return ComputeTierPressures(schedule, tiers, target);
}

// Check that we find both the first violation and the peak, even when
// both happen between loads. For example, with budgets of 24 VGPRs and
// 64 SGPRs, we expect these counts as each instruction issues.
//
//   Instruction   Tier   VGPRs   SGPRs
//   L1              0      24       0
//   X               0      25       0    First VGPR violation
//   U               0      27      65    VGPR peak and first SGPR violation
//   L2              0      24       0
//   L3              1      25       0    L1's result is still live
//
// Checking only the loads would miss both violations in tier 0. Stopping
// at X would underestimate the VGPR excess by two and miss the SGPR excess.
bool CheckPressureBetweenLoads(MachineFunction &mf) {
  const auto &st = mf.getSubtarget<GCNSubtarget>();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  auto graph = BuildTierPressureTestGraph(mf, target);
  const auto &model = graph->GetRegisterOccupancyModel();
  const int vgpr_budget = model.GetMaxVGPRs(target);
  const int sgpr_budget = model.GetMaxSGPRs(target);

  const auto pressures = MeasureTierPressureInOrder(
      *graph, target,
      {"N", "L1", "X", "U", "L2", "L3", "B", "L4", "S", "E"});
  if (!CheckYesNo("one result per tier", pressures.by_tier.size() == 4, true)) {
    return false;
  }
  const TierPressure &tier_zero = pressures.by_tier[0];
  bool pass = CheckYesNo(
      "between loads, X first exceeds the VGPR budget and U peaks three over",
      pressures.FindFirstViolatingTier() == 0 &&
          tier_zero.vgpr.first_violation == &graph->GetNodeByDebugName("X") &&
          tier_zero.vgpr.peak_register_count == vgpr_budget + 3 &&
          tier_zero.vgpr.GetPeakExcess() == 3,
      true);
  pass &= CheckYesNo(
      "U is the first SGPR violation, one over budget",
      tier_zero.sgpr.first_violation == &graph->GetNodeByDebugName("U") &&
          tier_zero.sgpr.peak_register_count == sgpr_budget + 1 &&
          tier_zero.sgpr.GetPeakExcess() == 1,
      true);

  const auto &last_load = pressures.last_load_at_first_violation;
  pass &= CheckYesNo(
      "X is a scalar load, so L1 in tier 0 is still the last selected load",
      last_load && last_load->load == &graph->GetNodeByDebugName("L1") &&
          last_load->tier == 0,
      true);

  // L3 starts tier 1. Its result and its dying inputs count together.
  // Once L3 finishes, nothing remains live in the last two tiers.
  const TierPressure &tier_one = pressures.by_tier[1];
  pass &= CheckYesNo(
      "tier 1 includes L3's result and the inputs carried from tier 0",
      tier_one.vgpr.first_violation == &graph->GetNodeByDebugName("L3") &&
          tier_one.vgpr.GetPeakExcess() == 1 &&
          !tier_one.sgpr.ExceedsBudget() &&
          !pressures.by_tier[2].ExceedsBudget() &&
          !pressures.by_tier[3].ExceedsBudget(),
      true);

  return pass;
}

// Check which tier gets the pressure from instructions outside the first
// and last assigned nodes. With X and U after the final store, tier 0 fits
// exactly. L3 causes the first violation in tier 1, and U exceeds the SGPR
// budget in tier 3. Move X and U before the first load and U's SGPR
// violation must now appear in tier 0.
bool CheckTierPressureBoundaries(MachineFunction &mf) {
  const auto &st = mf.getSubtarget<GCNSubtarget>();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  auto graph = BuildTierPressureTestGraph(mf, target);
  const auto &model = graph->GetRegisterOccupancyModel();

  const auto after_store = MeasureTierPressureInOrder(
      *graph, target,
      {"N", "L1", "L2", "L3", "B", "L4", "S", "X", "U", "E"});
  if (after_store.by_tier.size() != 4) {
    return false;
  }
  const auto &vgpr = after_store.by_tier[0].vgpr;
  bool pass = CheckYesNo(
      "tier 0 fits exactly and tier 1 is the first violation",
      vgpr.peak_register_count == model.GetMaxVGPRs(target) &&
          !vgpr.first_violation && vgpr.GetPeakExcess() == 0 &&
          after_store.FindFirstViolatingTier() == 1,
      true);
  const auto &last_load = after_store.last_load_at_first_violation;
  pass &= CheckYesNo(
      "L3 in tier 1 is both the first violation and the last selected load",
      last_load && last_load->load == &graph->GetNodeByDebugName("L3") &&
          last_load->tier == 1,
      true);

  const ScheduleNode *user = &graph->GetNodeByDebugName("U");
  pass &= CheckYesNo(
      "untiered instructions after the store count toward the final tier",
      after_store.by_tier[3].sgpr.first_violation == user, true);
  const auto before_loads = MeasureTierPressureInOrder(
      *graph, target,
      {"N", "X", "U", "L1", "L2", "L3", "B", "L4", "S", "E"});
  pass &= CheckYesNo(
      "untiered instructions before the first load count toward tier 0",
      before_loads.by_tier.size() == 4 &&
          before_loads.by_tier[0].sgpr.first_violation == user,
      true);
  pass &= CheckYesNo(
      "U exceeds the SGPR budget before any selected load issues",
      !before_loads.last_load_at_first_violation, true);
  return pass;
}

// Check that the replay remembers the load's own tier when a later tier
// exceeds the budget. Issue two vector loads (L1 and L2) in tier 0, then
// an LDS load (L3) that uses L1's result in tier 1. L3 exceeds the VGPR
// budget, but only vector and FLAT loads are selected. The replay should
// therefore report L2 in tier 0 as the last selected load.
bool CheckLastLoadInEarlierTier(MachineFunction &mf) {
  const auto &st = mf.getSubtarget<GCNSubtarget>();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  auto graph = BuildTierPressureTestGraph(mf, target);

  const auto pressures = MeasureTierPressureInOrder(
      *graph, target,
      {"N", "L1", "L2", "L3", "B", "L4", "S", "X", "U", "E"},
      [](const ScheduleNode &node) {
        if (node.GetDebugName() == "L3") {
          return NodeRole{
              MemOpInfo{MemAccess::kLoad, MemType::kLds, false, true}, 100};
        }
        return LoadTierTestDagRole(node);
      });

  const auto &last_load = pressures.last_load_at_first_violation;
  return CheckYesNo(
      "L3 exceeds the budget in tier 1 after the last selected load in tier 0",
      pressures.FindFirstViolatingTier() == 1 &&
          pressures.by_tier[1].vgpr.first_violation ==
              &graph->GetNodeByDebugName("L3") &&
          last_load && last_load->load == &graph->GetNodeByDebugName("L2") &&
          last_load->tier == 0,
      true);
}

// Check which tier gets the pressure from an instruction that issues after a
// load in a later tier, as TierEdgePolicy::kOrderedLoads allows. U is assigned
// to tier 1 but issues after L4 in tier 2, so its SGPR violation must appear in
// tier 2.
//
// L3 has no tier here. It exceeds the VGPR budget after L2 issues, so L2 is
// the last selected load at the first violation.
bool CheckUserAfterLaterLoad(MachineFunction &mf) {
  const auto &st = mf.getSubtarget<GCNSubtarget>();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  auto graph = BuildTierPressureTestGraph(mf, target);
  const ScheduleTiers tiers = BuildTiersWithMovableUser(*graph);

  ScheduleConstructor schedule(*graph);
  for (StringRef name :
       {"N", "L1", "L2", "L3", "B", "L4", "X", "U", "S", "E"}) {
    schedule.Schedule(&graph->GetNodeByDebugName(name));
  }
  const auto pressures = ComputeTierPressures(schedule, tiers, target);
  if (!CheckYesNo("one result per tier", pressures.by_tier.size() == 3, true)) {
    return false;
  }

  bool pass = CheckYesNo(
      "U from tier 1 counts toward tier 2 when it issues after L4",
      !pressures.by_tier[1].sgpr.ExceedsBudget() &&
          pressures.by_tier[2].sgpr.first_violation ==
              &graph->GetNodeByDebugName("U"),
      true);
  const auto &last_load = pressures.last_load_at_first_violation;
  pass &= CheckYesNo(
      "L2 in tier 1 is the last selected load at the first violation",
      last_load && last_load->load == &graph->GetNodeByDebugName("L2") &&
          last_load->tier == 1,
      true);
  return pass;
}

// Check that ComputeTierPressures reports no violation when every tier fits,
// and gives no results for an empty list of tiers. Both calls use the same
// schedule.
//
//   Loads assigned to each tier   Expected result
//   Tier 0: L1, tier 1: L4        Two pressure records
//   No tiers assigned             No pressure records
//
// No instruction in this test uses registers, so neither case should
// produce a budget violation.
bool CheckTierPressureWithinBudget(const MachineFunction &mf) {
  auto graph = BuildTierTestGraph(mf);
  const auto &schedule = graph->GetInputScheduleConstructor();
  const auto tiers = TiersFromNames(*graph, {{"L1"}, {"L4"}});
  const auto fits = ComputeTierPressures(schedule, tiers, 1);
  bool pass = CheckYesNo(
      "all tiers fit",
      fits.by_tier.size() == 2 && !fits.FindFirstViolatingTier() &&
          !fits.last_load_at_first_violation,
      true);
  const auto none = ComputeTierPressures(schedule, ScheduleTiers{}, 1);
  pass &= CheckYesNo(
      "no tiers give no pressure results or violation",
      none.by_tier.empty() && !none.FindFirstViolatingTier(), true);
  return pass;
}

// Check that reserving two VGPRs moves the first budget violation from
// tier 1 to tier 0. Replay the same instruction order and register operands
// as the unbuffered test in CheckTierPressureBoundaries, with X and U
// after the store.
//
// On gfx906 at ten waves, L1 defines 24 VGPRs in tier 0. In tier 1, L3
// writes one more VGPR before releasing those 24 inputs. With a budget
// of 24, L3 is the first instruction over budget. Reserving two VGPRs
// lowers the budget to 22, so L1 already exceeds it by two.
//
// In tier 3, U needs 65 SGPRs in both tests. Reserving four lowers the
// SGPR budget from 64 to 60, so U exceeds it by five instead of one.
bool CheckBufferedTierPressure(MachineFunction &mf) {
  const auto &st = mf.getSubtarget<GCNSubtarget>();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  const RegisterBufferConfig buffers{/*vgpr_buffer=*/2, /*sgpr_buffer=*/4};
  auto graph = BuildTierPressureTestGraph(mf, target, &buffers);
  const auto &unbuffered = RegisterOccupancyModel::Get(st, {});

  const auto pressures = MeasureTierPressureInOrder(
      *graph, target,
      {"N", "L1", "L2", "L3", "B", "L4", "S", "X", "U", "E"});
  if (pressures.by_tier.size() != 4) {
    return false;
  }

  const auto &vgpr = pressures.by_tier[0].vgpr;
  bool pass = CheckYesNo(
      "reserving two VGPRs moves the first violation to L1 in tier 0",
      pressures.FindFirstViolatingTier() == 0 &&
          vgpr.first_violation == &graph->GetNodeByDebugName("L1") &&
          vgpr.peak_register_count == unbuffered.GetMaxVGPRs(target) &&
          vgpr.GetPeakExcess() == 2,
      true);

  const auto &sgpr = pressures.by_tier[3].sgpr;
  pass &= CheckYesNo(
      "reserving four SGPRs raises U's excess from one to five",
      sgpr.first_violation == &graph->GetNodeByDebugName("U") &&
          sgpr.peak_register_count == unbuffered.GetMaxSGPRs(target) + 1 &&
          sgpr.GetPeakExcess() == 5,
      true);
  return pass;
}

// Use the unbuffered model to set the same register demand in the
// buffered and unbuffered tests.
// Changing the graph's buffers should change only the available budgets.
void RunTierPressureShakedown(MachineFunction &kernel) {
  llvm::outs() << "\tRegister pressure by memory tier:\n";
  // Give the test its own virtual registers so it cannot change the kernel
  // being compiled.
  MachineFunction test_mf(kernel.getFunction(), kernel.getTarget(),
                          kernel.getSubtarget(), kernel.getFunctionNumber(),
                          kernel.getMMI());
  test_mf.initTargetMachineFunctionInfo(kernel.getSubtarget());

  bool pass = CheckPressureBetweenLoads(test_mf);
  pass &= CheckTierPressureBoundaries(test_mf);
  pass &= CheckLastLoadInEarlierTier(test_mf);
  pass &= CheckUserAfterLaterLoad(test_mf);
  pass &= CheckBufferedTierPressure(test_mf);
  pass &= CheckTierPressureWithinBudget(test_mf);
  if (!pass) {
    report_fatal_error("Tier pressure checks failed");
  }
}

// Check that dividing a real schedule into tiers preserves its peak
// register pressure. For example, if the schedule's tracker recorded
// 70 VGPRs and 85 SGPRs, the largest counts across tiers must also be
// 70 and 85, even if they occur in different tiers.
//
// The tracker tells us whether any tier exceeded its budget. The synthetic
// tests above check which tier should report the violation.
bool CheckTierPressureOnRegion(ScheduleGraph &graph) {
  auto memory = MemoryGraph::Build(graph);
  const auto tiers = memory->GetIdealScheduleTiers(LoadTypes{});
  auto trial = graph.Clone();
  trial->EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);
  const auto &schedule = trial->GetInputScheduleConstructor();
  const auto &st = trial->GetSubtarget();
  const int target = static_cast<int>(st.getMaxWavesPerEU());
  const auto pressures = ComputeTierPressures(schedule, tiers, target);
  if (tiers.GetNumTiers() == 0) {
    return CheckYesNo("region without selected loads has no tier pressures",
                      pressures.by_tier.empty(), true);
  }

  int peak_vgpr = 0;
  int peak_sgpr = 0;
  for (const TierPressure &tier : pressures.by_tier) {
    peak_vgpr = std::max(peak_vgpr, tier.vgpr.peak_register_count);
    peak_sgpr = std::max(peak_sgpr, tier.sgpr.peak_register_count);
  }
  const auto &tracker = schedule.GetPressureTracker();
  const auto &model = graph.GetRegisterOccupancyModel();
  const bool exceeds_budget =
      static_cast<int>(tracker.GetPeakVGPRNum()) > model.GetMaxVGPRs(target) ||
      static_cast<int>(tracker.GetPeakSGPRNum()) > model.GetMaxSGPRs(target);
  return CheckYesNo(
      "tier peaks and budget check agree with the region's register tracker",
      static_cast<int>(pressures.by_tier.size()) == tiers.GetNumTiers() &&
          peak_vgpr == static_cast<int>(tracker.GetPeakVGPRNum()) &&
          peak_sgpr == static_cast<int>(tracker.GetPeakSGPRNum()) &&
          pressures.FindFirstViolatingTier().has_value() == exceeds_budget,
      true);
}

// Check the two steps load_tiers.method=merge is built on: reading the tiers
// that an order already has, and merging two of them.
//
// Select vector, FLAT and scalar loads. The input order issues scalar load X
// and its user U before any other load:
//
//   N X U L1 L2 L3 B L4 S E
//
// U waits for X, so U starts tier 1. L1 and L2 issue after U, so they are in
// tier 1 too, although nothing makes them wait for X. L3 uses L1's result, the
// barrier waits for L2 and L3, and store S uses L4's result. Each of those
// starts another tier.
//
// Merging tiers 0 and 1 must bring L1 and L2 into tier 0 but leave U behind,
// because it still waits for X. The later tiers each move one tier earlier.
// Merging tiers 1 and 2 must fail, because L3 can't overlap L1, so the loads
// would still be in four tiers.
bool CheckTierMerges(const MachineFunction &mf) {
  auto original = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  SetNamedInputOrder(*original, {"N", "X", "U", "L1", "L2", "L3", "B", "L4",
                                 "S", "E"});
  auto memory =
      MemoryGraph::BuildWithRoleClassifier(*original, LoadTierTestDagRole);
  LoadTypes types;
  types.scalar = true;

  const ScheduleTiers order_tiers = memory->GetTiersOfOrder(
      original->GetInputScheduleConstructor().GetScheduleOrder(), types);
  const std::multiset<std::string> order_tier_lines = {
      "tier 0: X", "tier 1: L1 L2 U", "tier 2: L3", "tier 3: B L4",
      "tier 4: S"};
  bool pass = CheckSameLines("tiers of the input order",
                             ScheduleTierLines(*original, order_tiers),
                             order_tier_lines);
  pass &= CheckTierCounts(order_tiers, 5, 4);

  const auto merged = memory->GetMergedTiers(order_tiers, /*tier=*/0);
  pass &= CheckYesNo("tiers 0 and 1 can merge", merged.has_value(), true);
  if (merged) {
    pass &= CheckSameLines(
        "merging tiers 0 and 1 leaves only U behind",
        ScheduleTierLines(*original, *merged),
        {"tier 0: L1 L2 X", "tier 1: L3 U", "tier 2: B L4", "tier 3: S"});
    pass &= CheckTierCounts(*merged, 4, 3);
  }

  pass &= CheckYesNo(
      "tiers 1 and 2 can merge",
      memory->GetMergedTiers(order_tiers, /*tier=*/1).has_value(), false);
  pass &= CheckSameLines("merging leaves the tiers it was given unchanged",
                         ScheduleTierLines(*original, order_tiers),
                         order_tier_lines);
  return pass;
}

// Check that two tiers can merge even if one of their loads has to stay behind,
// as long as the loads end up in fewer tiers.
//
// Treat U as a load that uses X's result, and leave out FLAT load L4. The input
// order is:
//
//   N L1 L3 X L2 U B L4 S E
//
// L3 uses L1's result, so it starts tier 1, and X and L2 join it there. U waits
// for X and the barrier waits for L2 and L3, so both are in tier 2.
//
// Merging tiers 0 and 1 brings X and L2 into tier 0, but L3 must stay in tier
// 1 because it waits for L1. U no longer has to wait for anything in tier 1,
// so it joins L3 there. The loads were in three tiers and are now in two. A
// merge that required every load of tier 1 to move would fail here.
bool CheckTierMergeLeavesLoadBehind(const MachineFunction &mf) {
  auto original = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  original->ValidateAndComputeTopologicalOrder();
  original->ComputeCriticalPaths();
  SetNamedInputOrder(*original, {"N", "L1", "L3", "X", "L2", "U", "B", "L4",
                                 "S", "E"});
  const ScheduleNode &scalar_load = original->GetNodeByDebugName("X");
  auto memory = MemoryGraph::BuildWithRoleClassifier(
      *original, [&](const ScheduleNode &node) {
        const bool is_u = node.GetDebugName() == "U";
        return LoadTierTestDagRole(is_u ? scalar_load : node);
      });
  LoadTypes types;
  types.scalar = true;
  types.flat = false;

  const ScheduleTiers order_tiers = memory->GetTiersOfOrder(
      original->GetInputScheduleConstructor().GetScheduleOrder(), types);
  bool pass = CheckSameLines(
      "tiers of the input order", ScheduleTierLines(*original, order_tiers),
      {"tier 0: L1", "tier 1: L2 L3 X", "tier 2: B U"});
  pass &= CheckTierCounts(order_tiers, 3, 3);

  const auto merged = memory->GetMergedTiers(order_tiers, /*tier=*/0);
  pass &= CheckYesNo("tiers 0 and 1 can merge without L3", merged.has_value(),
                     true);
  if (merged) {
    pass &= CheckSameLines("L3 stays in tier 1 and U joins it",
                           ScheduleTierLines(*original, *merged),
                           {"tier 0: L1 L2 X", "tier 1: L3 U", "tier 2: B"});
    pass &= CheckTierCounts(*merged, 3, 2);
  }
  return pass;
}

void RunMemoryTierUnitTests(const MachineFunction &mf) {
  llvm::outs() << "\tMemory tier unit tests:\n";

  llvm::outs() << "\t\tideal tiers:\n";
  bool pass = CheckIdealTiers();
  llvm::outs() << "\t\tselective load tiers:\n";
  pass &= CheckSelectiveLoadTiers(mf);
  pass &= CheckTiersThroughUntieredNodes();
  llvm::outs() << "\t\tEnforceMemoryTiers with the ideal tiers:\n";
  pass &= CheckEnforceIdealTiers(mf);
  llvm::outs() << "\t\tEnforceMemoryTiers keeping an input order:\n";
  pass &= CheckEnforceTiersKeepsInput(mf);
  llvm::outs() << "\t\ttier counts with an empty middle tier:\n";
  pass &= CheckEmptyTierCounts(mf);
  llvm::outs() << "\t\tEnforceMemoryTiers repairing an input order:\n";
  pass &= CheckEnforceTiersRepairsInputOrder(mf);
  llvm::outs() << "\t\tIndependent tier assignments on cloned graphs:\n";
  pass &= CheckIndependentTierAssignments(mf);
  llvm::outs() << "\t\tTiers of an order, and merging them:\n";
  pass &= CheckTierMerges(mf);
  pass &= CheckTierMergeLeavesLoadBehind(mf);
  llvm::outs() << "\t\tEnforceMemoryTiers ordering only the loads:\n";
  pass &= CheckOrderedLoadsTierEdges(mf);

  if (!pass) {
    report_fatal_error("Memory tier unit tests failed");
  }
}

// Check that enforcing tiers on one copy of a real region leaves the
// other graphs' instruction orders and peak register pressures unchanged.
// The two copies can legitimately have different peaks. Check each peak
// by replaying that same order on the original graph, whose register
// information is independent of both copies.
bool CheckClonedRegionPressure(ScheduleGraph &original) {
  auto memory = MemoryGraph::Build(original);
  auto all_nodes = original.Clone();
  auto selected_loads = original.Clone();

  const auto &input = original.GetInputScheduleConstructor();
  const auto original_order = input.GetInstrOrder();
  const GCNRegPressure original_peak =
      input.GetPressureTracker().GetPeakPressure();
  auto matches_original = [&](const ScheduleGraph &graph) {
    const auto &schedule = graph.GetInputScheduleConstructor();
    return schedule.GetInstrOrder() == original_order &&
           schedule.GetPressureTracker().GetPeakPressure() == original_peak;
  };
  auto matches_replay = [&](const ScheduleGraph &graph) {
    const auto &schedule = graph.GetInputScheduleConstructor();
    const auto replay =
        original.MakeConstructorForInstrOrder(schedule.GetInstrOrder());
    return schedule.GetPressureTracker().GetPeakPressure() ==
           replay.GetPressureTracker().GetPeakPressure();
  };

  bool pass = matches_original(*all_nodes) && matches_original(*selected_loads);
  all_nodes->EnforceMemoryTiers(memory->GetIdealTiersInOriginalGraph(),
                                TierEdgePolicy::kFull);
  pass &= matches_original(*selected_loads);

  // Save the order and peak pressure of all_nodes by value. Enforcing
  // tiers on selected_loads must leave both measurements unchanged.
  const ScheduleConstructor &all_nodes_input_before =
      all_nodes->GetInputScheduleConstructor();
  const auto all_nodes_order_before = all_nodes_input_before.GetInstrOrder();
  const GCNRegPressure all_nodes_peak_before =
      all_nodes_input_before.GetPressureTracker().GetPeakPressure();

  selected_loads->EnforceMemoryTiers(
      memory->GetIdealScheduleTiers(LoadTypes{}), TierEdgePolicy::kFull);

  const ScheduleConstructor &all_nodes_input_after =
      all_nodes->GetInputScheduleConstructor();
  pass &= all_nodes_input_after.GetInstrOrder() == all_nodes_order_before &&
          all_nodes_input_after.GetPressureTracker().GetPeakPressure() ==
              all_nodes_peak_before;
  pass &= matches_original(original);
  pass &= matches_replay(*all_nodes) && matches_replay(*selected_loads);
  llvm::outs() << "\t\tcloned region order and register pressure: "
               << (pass ? "PASS" : "FAIL") << "\n";
  return pass;
}

// Enforce ideal tiers on a real region's graph. A cycle would fail hard
// inside it. Afterwards, the input schedule must obey every edge, the tier
// edges included. Prints one line for the region, saying whether its input
// was replaced, and returns whether it passed.
bool CheckEnforceIdealMemoryTiersOnRegion(ScheduleGraph &graph,
                                          const LoadTypes *load_types) {
  const ScheduleConstructor *input_before = &graph.GetInputScheduleConstructor();

  if (load_types) {
    auto memory = MemoryGraph::Build(graph);
    const ScheduleTiers tiers = memory->GetIdealScheduleTiers(*load_types);
    graph.EnforceMemoryTiers(tiers, TierEdgePolicy::kFull);
  } else {
    graph.EnforceIdealMemoryTiers();
  }

  const bool replaced = &graph.GetInputScheduleConstructor() != input_before;
  const bool pass =
      OrderObeysEdges(graph.GetInputScheduleConstructor().GetScheduleOrder());

  llvm::outs() << "\t\tregion: " << MemoryTierEdgeLines(graph).size()
               << " tier edges, input " << (replaced ? "replaced" : "kept")
               << "  " << (pass ? "PASS" : "FAIL") << "\n";
  return pass;
}

// What each kind of op looks like to the wait queues, for the queue tests.
const MemOpInfo kVectorLoadInfo{MemAccess::kLoad, MemType::kVector, true,
                                false};
const MemOpInfo kLdsLoadInfo{MemAccess::kLoad, MemType::kLds, false, true};
const MemOpInfo kGdsLoadInfo{MemAccess::kLoad, MemType::kGds, false, true};
const MemOpInfo kScalarLoadInfo{MemAccess::kLoad, MemType::kScalar, false,
                                true};
// A FLAT whose memory info doesn't rule out either kind of memory, so it goes
// in both queues.
const MemOpInfo kFlatInBothQueuesInfo{MemAccess::kLoad, MemType::kFlat, true,
                                      true};

// Memory nodes for the queue tests: BuildMemoryGraphTestDAG's memory graph,
// with L1 to L4 given the MemOpInfos in `load_infos`, in that order. A test
// pushes them into wait queues in whatever order it likes; the queues don't
// look at the graph's edges.
class QueueTestNodes {
public:
  explicit QueueTestNodes(ArrayRef<MemOpInfo> load_infos)
      : original_(ScheduleGraph::BuildMemoryGraphTestDAG()) {
    graph_ = MemoryGraph::BuildWithRoleClassifier(
        *original_, [&](const ScheduleNode &node) {
          NodeRole role;
          const StringRef name = node.GetDebugName();
          if (name.starts_with("L")) {
            // L1 to L4: the digit picks the MemOpInfo.
            const int index = name[1] - '1';
            if (index < static_cast<int>(load_infos.size())) {
              role.mem_op = load_infos[index];
              // MemoryGraph requires a positive latency. The queue tests
              // supply completion times directly to Push and Issue.
              role.llvm_latency = 1;
            }
          }
          return role;
        });
  }

  // The memory node for an original node's name, such as "L1".
  const MemoryNode &Get(StringRef name) const {
    for (const MemoryNode &node : graph_->Nodes()) {
      if (node.GetOriginalNode() != nullptr &&
          node.GetOriginalNode()->GetDebugName() == name) {
        return node;
      }
    }
    report_fatal_error("QueueTestNodes::Get: no memory node named " + name);
  }

private:
  std::unique_ptr<ScheduleGraph> original_;
  std::unique_ptr<MemoryGraph> graph_;
};

// Queue entries as "name:earliest_possible_pop_time", oldest first, such as
// "L1:100 L2:100", or "(empty)".
std::string DescribeEntries(ArrayRef<QueueEntry> entries) {
  if (entries.empty()) {
    return "(empty)";
  }
  std::string text;
  for (const QueueEntry &entry : entries) {
    text += (text.empty() ? "" : " ") + MemoryNodeName(*entry.node) + ":" +
            std::to_string(entry.earliest_possible_pop_time);
  }
  return text;
}

// A node's waits as "issue <time>, popped <names>", such as
// "issue 110, popped L1 L2".
std::string DescribeNodeWait(const NodeWait &wait) {
  std::string text = "issue " + std::to_string(wait.issue_time) + ", popped";
  for (const MemoryNode *node : wait.popped) {
    text += " " + MemoryNodeName(*node);
  }
  return text;
}

std::string CautiousText(const WaitQueues &queues) {
  return queues.CautiousMode() ? "cautious" : "not cautious";
}

// Prints one queue check: what it got, and on a failure what it expected.
// Returns whether they match.
bool ReportQueueCheck(StringRef description, const std::string &actual,
                      const std::string &expected) {
  const bool pass = actual == expected;
  llvm::outs() << "\t\t" << description << ": " << actual;
  if (pass) {
    llvm::outs() << "  PASS\n";
  } else {
    llvm::outs() << "  FAIL, expected " << expected << "\n";
  }
  return pass;
}

// A queue pops in issue order, so an op that completes early still can't be
// popped before the entry ahead of it.
bool CheckPopTimesChain() {
  QueueTestNodes nodes({kVectorLoadInfo, kVectorLoadInfo});
  WaitQueue queue(WaitQueueType::kVmcnt);
  queue.Push(nodes.Get("L1"), 100);
  queue.Push(nodes.Get("L2"), 50);
  return ReportQueueCheck("push L1 complete at 100, then L2 complete at 50",
                          DescribeEntries(queue.Entries()), "L1:100 L2:100");
}

// Once a queue is empty, nothing holds a new op back.
bool CheckNoChainAfterDrain() {
  QueueTestNodes nodes({kVectorLoadInfo, kVectorLoadInfo});
  WaitQueue queue(WaitQueueType::kVmcnt);
  queue.Push(nodes.Get("L1"), 100);
  queue.Drain();
  queue.Push(nodes.Get("L2"), 50);
  return ReportQueueCheck("push L1 at 100, drain, push L2 at 50",
                          DescribeEntries(queue.Entries()), "L2:50");
}

// Wait pops the op and every entry before it, and nothing after it.
bool CheckWaitPopsThrough() {
  QueueTestNodes nodes({kVectorLoadInfo, kVectorLoadInfo, kVectorLoadInfo});
  WaitQueue queue(WaitQueueType::kVmcnt);
  queue.Push(nodes.Get("L1"), 100);
  queue.Push(nodes.Get("L2"), 110);
  queue.Push(nodes.Get("L3"), 120);

  const std::vector<QueueEntry> popped = queue.Wait(nodes.Get("L2"));

  bool pass = ReportQueueCheck("L1 L2 L3, Wait(L2) pops",
                               DescribeEntries(popped), "L1:100 L2:110");
  pass &= ReportQueueCheck("L1 L2 L3, Wait(L2) leaves",
                           DescribeEntries(queue.Entries()), "L3:120");
  return pass;
}

// Drain pops every entry, oldest first.
bool CheckDrainPopsAll() {
  QueueTestNodes nodes({kVectorLoadInfo, kVectorLoadInfo, kVectorLoadInfo});
  WaitQueue queue(WaitQueueType::kVmcnt);
  queue.Push(nodes.Get("L1"), 100);
  queue.Push(nodes.Get("L2"), 110);
  queue.Push(nodes.Get("L3"), 120);

  const std::vector<QueueEntry> popped = queue.Drain();

  bool pass = ReportQueueCheck("L1 L2 L3, Drain pops", DescribeEntries(popped),
                               "L1:100 L2:110 L3:120");
  pass &= ReportQueueCheck("L1 L2 L3, Drain leaves",
                           DescribeEntries(queue.Entries()), "(empty)");
  return pass;
}

// Which contents of the lgkmcnt queue make every wait on it a drain: more
// than one kind, or any scalar op. A FLAT's lgkmcnt side is the LDS kind, so
// a FLAT and an LDS load together aren't mixed.
bool CheckOutOfOrderKinds() {
  struct KindsCase {
    const char *description;
    std::vector<MemOpInfo> load_infos;
    bool out_of_order;
  };
  const KindsCase cases[] = {
      {"lgkmcnt holds LDS, LDS", {kLdsLoadInfo, kLdsLoadInfo}, false},
      {"lgkmcnt holds LDS, GDS", {kLdsLoadInfo, kGdsLoadInfo}, true},
      {"lgkmcnt holds one scalar op", {kScalarLoadInfo}, true},
      {"lgkmcnt holds FLAT, LDS", {kFlatInBothQueuesInfo, kLdsLoadInfo},
       false},
  };

  bool pass = true;
  for (const KindsCase &test_case : cases) {
    QueueTestNodes nodes(test_case.load_infos);
    WaitQueues queues;
    for (int index = 0; index < static_cast<int>(test_case.load_infos.size());
         ++index) {
      queues.Issue(nodes.Get("L" + std::to_string(index + 1)), 100);
    }

    const bool out_of_order =
        queues.GetLgkmcntQueue().HoldsOutOfOrderKinds();
    pass &= ReportQueueCheck(test_case.description,
                             out_of_order ? "out of order" : "in order",
                             test_case.out_of_order ? "out of order"
                                                    : "in order");
  }
  return pass;
}

// With LDS and GDS both in lgkmcnt, a wait for the LDS load is a drain, so it
// pops the GDS load issued after it too.
bool CheckMixedKindsWaitDrains() {
  QueueTestNodes nodes({kLdsLoadInfo, kGdsLoadInfo});
  WaitQueues queues;
  queues.Issue(nodes.Get("L1"), 100);
  queues.Issue(nodes.Get("L2"), 110);

  const NodeWait wait = queues.WaitFor({&nodes.Get("L1")}, 0);

  return ReportQueueCheck("LDS L1 at 100, GDS L2 at 110, wait for L1",
                          DescribeNodeWait(wait), "issue 110, popped L1 L2");
}

// Cautious mode is on while a FLAT that goes in both queues is in either
// queue. A vmcnt drain pops the FLAT from vmcnt only, so cautious mode stays
// on until lgkmcnt drains too (case c08 in the waitcnt investigation).
bool CheckCautiousModeLifecycle() {
  QueueTestNodes nodes(
      {kFlatInBothQueuesInfo, kVectorLoadInfo, kVectorLoadInfo});
  const MemoryNode &flat = nodes.Get("L1");
  WaitQueues queues;
  queues.Issue(flat, 100);
  queues.Issue(nodes.Get("L2"), 110);
  queues.Issue(nodes.Get("L3"), 120);

  bool pass = ReportQueueCheck(
      "issue FLAT L1 at 100, vector L2 at 110, vector L3 at 120",
      CautiousText(queues), "cautious");

  // Cautious, so the wait for L2 is a drain: it also pops L3, which was
  // issued after L2. A normal wait would pop only L1 and L2, at 110.
  const NodeWait wait_for_l2 = queues.WaitFor({&nodes.Get("L2")}, 0);
  pass &= ReportQueueCheck("wait for L2", DescribeNodeWait(wait_for_l2),
                           "issue 120, popped L1 L2 L3");
  pass &= ReportQueueCheck("after the vmcnt drain", CautiousText(queues),
                           "cautious");

  // L1 is still in lgkmcnt. Waiting for its data drains that queue.
  const NodeWait wait_for_flat = queues.WaitFor({&flat}, 120);
  pass &= ReportQueueCheck("wait for L1", DescribeNodeWait(wait_for_flat),
                           "issue 120, popped L1");
  pass &= ReportQueueCheck("after the lgkmcnt drain", CautiousText(queues),
                           "not cautious");
  return pass;
}

// A wait for an op that could already be popped by its issue_wait_begin_time
// doesn't stall: the node issues then.
bool CheckNoStallWhenAlreadyDone() {
  QueueTestNodes nodes({kVectorLoadInfo});
  WaitQueues queues;
  queues.Issue(nodes.Get("L1"), 100);

  const NodeWait wait = queues.WaitFor({&nodes.Get("L1")}, 150);

  return ReportQueueCheck(
      "L1 at 100, wait for it with issue_wait_begin_time 150",
      DescribeNodeWait(wait), "issue 150, popped L1");
}

// Each queue's pop times depend only on its own entries. LDS load L1 is ahead
// of FLAT L2 only in lgkmcnt, so the vmcnt drain that the wait for vector
// load L3 does ends at 110, not at L1's 120.
bool CheckPopTimesArePerQueue() {
  QueueTestNodes nodes(
      {kLdsLoadInfo, kFlatInBothQueuesInfo, kVectorLoadInfo});
  WaitQueues queues;
  queues.Issue(nodes.Get("L1"), 120);
  queues.Issue(nodes.Get("L2"), 100);
  queues.Issue(nodes.Get("L3"), 110);

  bool pass = ReportQueueCheck(
      "LDS L1 at 120, FLAT L2 at 100, vector L3 at 110: vmcnt",
      DescribeEntries(queues.GetVmcntQueue().Entries()), "L2:100 L3:110");
  pass &= ReportQueueCheck(
      "LDS L1 at 120, FLAT L2 at 100, vector L3 at 110: lgkmcnt",
      DescribeEntries(queues.GetLgkmcntQueue().Entries()), "L1:120 L2:120");

  const NodeWait wait_for_l3 = queues.WaitFor({&nodes.Get("L3")}, 0);
  pass &= ReportQueueCheck("wait for L3", DescribeNodeWait(wait_for_l3),
                           "issue 110, popped L2 L3");
  pass &= ReportQueueCheck(
      "after the wait for L3: lgkmcnt",
      DescribeEntries(queues.GetLgkmcntQueue().Entries()), "L1:120 L2:120");

  // L2 is still in lgkmcnt, so cautious mode is still on, and the wait for
  // L1 drains lgkmcnt. That ends at 120, when L1 is done.
  const NodeWait wait_for_l1 = queues.WaitFor({&nodes.Get("L1")}, 110);
  pass &= ReportQueueCheck("wait for L1", DescribeNodeWait(wait_for_l1),
                           "issue 120, popped L1 L2");
  pass &= ReportQueueCheck(
      "after the wait for L1: both queues",
      DescribeEntries(queues.GetVmcntQueue().Entries()) + ", " +
          DescribeEntries(queues.GetLgkmcntQueue().Entries()),
      "(empty), (empty)");
  pass &= ReportQueueCheck("after the wait for L1", CautiousText(queues),
                           "not cautious");
  return pass;
}

// A vector store, for the tracked-peak test: it goes in vmcnt, but it isn't a
// load, so it's never tracked.
const MemOpInfo kVectorStoreInfo{MemAccess::kStore, MemType::kVector, true,
                                 false};

// A queue's two peaks as "peak <all entries>, tracked peak <tracked entries>",
// such as "peak 3, tracked peak 2".
std::string DescribePeaks(const WaitQueue &queue) {
  return "peak " + std::to_string(queue.GetPeakSize()) + ", tracked peak " +
         std::to_string(queue.GetPeakTrackedSize());
}

// The tracked peak counts only tracked loads, and every pop, by a wait or a
// drain, lowers the count. With the default tracking, vector loads are
// tracked and the vector store isn't.
bool CheckTrackedPeak() {
  // QueueTestNodes gives L1 to L4 these MemOpInfos in order.
  QueueTestNodes nodes(
      {kVectorLoadInfo, kVectorStoreInfo, kVectorLoadInfo, kVectorLoadInfo});
  const MemoryNode &load_l1 = nodes.Get("L1");
  const MemoryNode &store_l2 = nodes.Get("L2");
  const MemoryNode &load_l3 = nodes.Get("L3");
  const MemoryNode &load_l4 = nodes.Get("L4");
  WaitQueue queue(WaitQueueType::kVmcnt);

  // Three entries, two of them tracked loads.
  queue.Push(load_l1, 100);
  queue.Push(store_l2, 110);
  queue.Push(load_l3, 120);
  bool pass = ReportQueueCheck("push load L1, store L2, load L3",
                               DescribePeaks(queue), "peak 3, tracked peak 2");

  // The wait pops L1, leaving one tracked load, so L4 brings the count back
  // to 2. Without the pop lowering it, the tracked peak would reach 3.
  queue.Wait(load_l1);
  queue.Push(load_l4, 130);
  pass &= ReportQueueCheck("then wait for L1, push load L4",
                           DescribePeaks(queue), "peak 3, tracked peak 2");

  // The drain pops L2, L3 and L4, leaving no tracked loads, so pushing L1
  // again brings the count to 1. Without the drain lowering it, it would
  // reach 3.
  queue.Drain();
  queue.Push(load_l1, 140);
  pass &= ReportQueueCheck("then drain, push load L1 again",
                           DescribePeaks(queue), "peak 3, tracked peak 2");
  return pass;
}

void RunWaitQueueUnitTests() {
  llvm::outs() << "\tWaitQueue unit tests:\n";

  bool pass = true;
  pass &= CheckPopTimesChain();
  pass &= CheckNoChainAfterDrain();
  pass &= CheckWaitPopsThrough();
  pass &= CheckDrainPopsAll();
  pass &= CheckOutOfOrderKinds();
  pass &= CheckMixedKindsWaitDrains();
  pass &= CheckCautiousModeLifecycle();
  pass &= CheckNoStallWhenAlreadyDone();
  pass &= CheckPopTimesArePerQueue();
  pass &= CheckTrackedPeak();

  if (!pass) {
    report_fatal_error("WaitQueue unit tests failed");
  }
}

// The memory nodes with the names in `names`, in that order. A node's name is
// what MemoryNodeName gives. Fails hard on a name that isn't in `graph`.
std::vector<const MemoryNode *> MemoryNodesByName(const MemoryGraph &graph,
                                                  ArrayRef<StringRef> names) {
  std::vector<const MemoryNode *> nodes;
  for (StringRef name : names) {
    auto found =
        llvm::find_if(graph.GetTopoOrder(), [&](const MemoryNode *node) {
          return MemoryNodeName(*node) == name;
        });
    if (found == graph.GetTopoOrder().end()) {
      report_fatal_error("MemoryNodesByName: no node named " + name);
    }
    nodes.push_back(*found);
  }
  return nodes;
}

// One entry per node of the walk, in order: "name issue_time", with
// " cautious" added when cautious mode was on at the node's waits. E.g.
// "U 150 cautious".
std::vector<std::string> WalkEntries(ArrayRef<WalkStep> steps) {
  std::vector<std::string> entries;
  for (const WalkStep &step : steps) {
    std::string entry =
        MemoryNodeName(*step.node) + " " + std::to_string(step.issue_time);
    if (step.cautious) {
      entry += " cautious";
    }
    entries.push_back(entry);
  }
  return entries;
}

// The parts of an OrderScore the walk tests check, on one line. E.g.
// "elapsed 300, use-based 400/300, latency-based 400/300,
// peak vmcnt 3 (2 tracked), peak lgkmcnt 0 (0 tracked)".
// Each MLP prints as summed_load_flight_time/any_load_in_flight_time. Its mlp
// is the quotient of the two, from MeasureMlp, which the Ideal tests check.
std::string OrderScoreLine(const OrderScore &score) {
  // An MLP as "summed/any".
  auto mlp_parts = [](const MlpMeasure &measure) {
    return std::to_string(measure.summed_load_flight_time) + "/" +
           std::to_string(measure.any_load_in_flight_time);
  };

  // A queue's peak as "all_entries (tracked_entries tracked)".
  auto peak = [](int entries, int tracked_entries) {
    return std::to_string(entries) + " (" + std::to_string(tracked_entries) +
           " tracked)";
  };

  return "elapsed " + std::to_string(score.elapsed_time) +
         ", use-based " + mlp_parts(score.use_based_mlp) +
         ", latency-based " + mlp_parts(score.latency_based_mlp) +
         ", peak vmcnt " +
         peak(score.peak_vmcnt_entries, score.peak_vmcnt_tracked_entries) +
         ", peak lgkmcnt " +
         peak(score.peak_lgkmcnt_entries, score.peak_lgkmcnt_tracked_entries);
}

// One ScoreOrder test on BuildMemoryGraphTestDAG, with its answer worked out
// by hand from the factory's drawing. The MLPs count the default tracked load
// types, vector and FLAT, so LDS loads are untracked.
struct WalkTestCase {
  const char *description;
  int load_latencies[4];  // the LLVM latencies of L1, L2, L3 and L4
  MemType load_types[4];  // the types of L1, L2, L3 and L4
  std::vector<StringRef> order;  // the memory nodes' names, ending with "sink"
  LatencySetting setting;
  std::string expected_score;               // as OrderScoreLine gives it
  std::vector<std::string> expected_walk;   // as WalkEntries gives it
};

// Runs one walk test case and prints its result. Returns whether it passed.
bool CheckWalkCase(const WalkTestCase &test_case) {
  auto original = ScheduleGraph::BuildMemoryGraphTestDAG();
  auto graph = MemoryGraph::BuildWithRoleClassifier(
      *original, [&](const ScheduleNode &node) {
        return TestDagRole(node, test_case.load_latencies,
                           test_case.load_types);
      });

  // Walk the case's order, keeping one step per node.
  const std::vector<const MemoryNode *> order =
      MemoryNodesByName(*graph, test_case.order);
  std::vector<WalkStep> steps;
  const OrderScore score = graph->ScoreOrder(order, test_case.setting,
                                             LoadTypes(), &steps);

  // Compare the score and the walk with the hand-worked answers.
  const std::string score_line = OrderScoreLine(score);
  const std::vector<std::string> walk = WalkEntries(steps);
  const bool score_pass = score_line == test_case.expected_score;
  const bool walk_pass = walk == test_case.expected_walk;

  // A walk's entries on one line, for printing.
  auto walk_line = [](ArrayRef<std::string> entries) {
    std::string line;
    for (const std::string &entry : entries) {
      line += (line.empty() ? "" : ", ") + entry;
    }
    return line;
  };

  llvm::outs() << "\t\t" << test_case.description << ":\n";
  llvm::outs() << "\t\t\tscore: " << score_line
               << (score_pass ? "  PASS"
                              : "  FAIL, expected " + test_case.expected_score)
               << "\n";
  llvm::outs() << "\t\t\twalk: " << walk_line(walk)
               << (walk_pass ? "  PASS"
                             : "  FAIL, expected " +
                                   walk_line(test_case.expected_walk))
               << "\n";
  return score_pass && walk_pass;
}

// ScoreOrder on BuildMemoryGraphTestDAG. Unless a case says otherwise, the
// order is the one CheckOrderFromSchedule gets: L1 A L2 S L3 U B L4 sink. In
// it, A waits for L1's data, U for L2's, and the sink for L4's. B is a
// barrier, so it waits for every op in flight in both queues: loads and
// stores, tracked or not. That's the s_waitcnt 0 the compiler puts before
// every s_barrier on gfx906 (SIInsertWaitcnts::generateWaitcntInstBefore).
void RunMemoryGraphWalkUnitTests() {
  llvm::outs() << "\tMemoryGraph walk unit tests:\n";

  const std::vector<StringRef> default_order = {"L1", "A", "L2", "S",   "L3",
                                                "U",  "B", "L4", "sink"};

  const WalkTestCase cases[] = {
      // The same elapsed_time and MLP as Ideal: L2 and L3 are in flight
      // together from 100 to 200. U's wait pops only L2, the oldest entry.
      // vmcnt's peak is L2, S and L3; S is a store, so 2 are tracked.
      {"all loads vector 100, kLlvm", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       default_order, LatencySetting::kLlvm,
       "elapsed 300, use-based 400/300, latency-based 400/300, "
       "peak vmcnt 3 (2 tracked), peak lgkmcnt 0 (0 tracked)",
       {"L1 0", "A 100", "L2 100", "S 100", "L3 100", "U 200", "B 200",
        "L4 200", "sink 300"}},

      // Every op takes 1, the store too.
      {"all loads vector 100, kUnit", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       default_order, LatencySetting::kUnit,
       "elapsed 3, use-based 4/3, latency-based 4/3, "
       "peak vmcnt 3 (2 tracked), peak lgkmcnt 0 (0 tracked)",
       {"L1 0", "A 1", "L2 1", "S 1", "L3 1", "U 2", "B 2", "L4 2",
        "sink 3"}},

      // L3's data is back at 101, but the first node whose waits cover it is
      // B, at 200. Its use-based flight is 100 to 200, and its latency-based
      // flight 100 to 101: 100 + 100 + 1 + 100 = 301.
      {"L3 vector 1, other loads vector 100, kLlvm", {100, 100, 1, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       default_order, LatencySetting::kLlvm,
       "elapsed 300, use-based 400/300, latency-based 301/300, "
       "peak vmcnt 3 (2 tracked), peak lgkmcnt 0 (0 tracked)",
       {"L1 0", "A 100", "L2 100", "S 100", "L3 100", "U 200", "B 200",
        "L4 200", "sink 300"}},

      // A worse order: U waits for L2's data before S and L3 issue, so L3
      // starts at 200 instead of 100, no two loads are in flight together,
      // and elapsed_time is 100 more.
      {"all loads vector 100, U before S, kLlvm", {100, 100, 100, 100},
       {MemType::kVector, MemType::kVector, MemType::kVector,
        MemType::kVector},
       {"L1", "A", "L2", "U", "S", "L3", "B", "L4", "sink"},
       LatencySetting::kLlvm,
       "elapsed 400, use-based 400/400, latency-based 400/400, "
       "peak vmcnt 2 (1 tracked), peak lgkmcnt 0 (0 tracked)",
       {"L1 0", "A 100", "L2 100", "U 200", "S 200", "L3 200", "B 300",
        "L4 300", "sink 400"}},

      // L2 and L3 are LDS loads, which aren't tracked. U waits for L2 until
      // 105. B waits for every op in flight: L3, back at 105, and the store
      // S, back at 200. So B issues at 200, while no tracked load is in
      // flight, and elapsed_time is 100 more than the 200 of tracked flight.
      // ScoreIdeal gives 300 too, since its barrier also waits for S.
      {"L2 and L3 LDS 5, L1 and L4 vector 100, kLlvm", {100, 5, 5, 100},
       {MemType::kVector, MemType::kLds, MemType::kLds, MemType::kVector},
       default_order, LatencySetting::kLlvm,
       "elapsed 300, use-based 200/200, latency-based 200/200, "
       "peak vmcnt 1 (1 tracked), peak lgkmcnt 2 (0 tracked)",
       {"L1 0", "A 100", "L2 100", "S 100", "L3 100", "U 105", "B 200",
        "L4 200", "sink 300"}},

      // L3 is a FLAT in both queues, so cautious mode is on from its issue
      // until both queues have drained. U's wait for L2 is then a drain of
      // lgkmcnt, which covers L3 there too, at 150. B, a barrier, drains both
      // queues either way: vmcnt still holds S, back at 200, and L3, back at
      // 150, so B issues at 200. L3 was still in vmcnt when B's waits were
      // decided, so B's step shows cautious. L3's use-based flight ends when
      // the later of the two nodes that cover it issues: B, at 200. Ending it
      // at U, 150, would give 250/250.
      {"L2 LDS 5, L3 FLAT 50, L1 and L4 vector 100, kLlvm", {100, 5, 50, 100},
       {MemType::kVector, MemType::kLds, MemType::kFlat, MemType::kVector},
       default_order, LatencySetting::kLlvm,
       "elapsed 300, use-based 300/300, latency-based 250/250, "
       "peak vmcnt 2 (1 tracked), peak lgkmcnt 2 (1 tracked)",
       {"L1 0", "A 100", "L2 100", "S 100", "L3 100", "U 150 cautious",
        "B 200 cautious", "L4 200", "sink 300"}},
  };

  bool pass = true;
  for (const WalkTestCase &test_case : cases) {
    pass &= CheckWalkCase(test_case);
  }
  if (!pass) {
    report_fatal_error("MemoryGraph walk unit tests failed");
  }
}

// Appends a problem for each way `graph`'s edges differ from what the original
// graph says: an edge A -> B exactly when B must come after A
// (IsReachableInDag), waiting for data exactly when A is a load with a data
// edge to B, and an edge from every node to the sink, waiting for data exactly
// when the node is a load.
void AppendEdgeProblems(const ScheduleGraph &original, const MemoryGraph &graph,
                        std::vector<std::string> &problems) {
  auto name = [](const MemoryNode &node) {
    return node.GetOriginalNode() == nullptr
               ? std::string("sink")
               : node.GetOriginalNode()->ToString();
  };
  for (const MemoryNode &from : graph.Nodes()) {
    if (&from == graph.GetSink()) {
      continue;
    }
    DenseMap<const MemoryNode *, bool> waits_for_data_by_successor;
    for (const MemoryEdge &edge : from.Successors()) {
      waits_for_data_by_successor[edge.node] = edge.waits_for_data;
    }
    for (const MemoryNode &to : graph.Nodes()) {
      bool expect_edge = true;
      bool expect_waits_for_data = from.IsLoad();
      if (&to != graph.GetSink()) {
        const ScheduleNode *from_original = from.GetOriginalNode();
        const ScheduleNode *to_original = to.GetOriginalNode();
        expect_edge = &from != &to &&
                      original.IsReachableInDag(from_original, to_original);
        expect_waits_for_data =
            from.IsLoad() &&
            any_of(from_original->Successors(), [&](const ScheduleEdge &edge) {
              return edge.IsDataEdge() && edge.node_ == to_original;
            });
      }
      auto it = waits_for_data_by_successor.find(&to);
      const bool has_edge = it != waits_for_data_by_successor.end();
      std::string problem;
      if (expect_edge != has_edge) {
        problem = expect_edge ? "missing" : "unexpected";
      } else if (has_edge && it->second != expect_waits_for_data) {
        problem = expect_waits_for_data ? "should wait for data"
                                        : "should be ordering only";
      }
      if (!problem.empty()) {
        problems.push_back("edge " + name(from) + "->" + name(to) + " " +
                           problem);
      }
    }
  }
}

// Appends a problem for each instruction in the region that the classifier
// puts in a counter its LLVM definition doesn't use (SIInstrInfo::usesVM_CNT,
// usesLGKM_CNT). This catches basic mistakes, like an LDS op in vmcnt. It can't
// check the FLAT rules, since every flat_* is defined to use both counters.
void AppendCounterProblems(const ScheduleGraph &original,
                           std::vector<std::string> &problems) {
  const GCNSubtarget &st = original.GetSubtarget();
  for (const ScheduleNode &node : original.Nodes()) {
    if (!node.IsRealInstruction() || node.GetSUnit()->getInstr() == nullptr) {
      continue;
    }
    const MachineInstr &mi = *node.GetSUnit()->getInstr();
    const std::optional<MemOpInfo> info = ClassifyMemOp(mi, st);
    if (info && ((info->counts_in_vmcnt && !SIInstrInfo::usesVM_CNT(mi)) ||
                 (info->counts_in_lgkmcnt && !SIInstrInfo::usesLGKM_CNT(mi)))) {
      problems.push_back("counter its LLVM definition doesn't use: " +
                         node.ToString());
    }
  }
}

// Whether every memory op and barrier in `graph` is ordered with every
// barrier: one of the two has an edge to the other. LLVM doesn't order
// invariant loads, such as kernel-argument loads, with barriers
// (ScheduleDAGInstrs::buildSchedGraph).
bool EveryOpOrderedWithEveryBarrier(const MemoryGraph &graph) {
  for (const MemoryNode &barrier : graph.Nodes()) {
    if (barrier.GetKind() != MemoryNodeKind::kBarrier) {
      continue;
    }

    // Which nodes are ordered with this barrier, indexed by topo index: those
    // with an edge to or from it.
    std::vector<bool> ordered_by_topo_index(graph.GetTopoOrder().size(), false);
    for (const MemoryEdge &edge : barrier.Predecessors()) {
      ordered_by_topo_index[edge.node->GetTopoIndex()] = true;
    }
    for (const MemoryEdge &edge : barrier.Successors()) {
      ordered_by_topo_index[edge.node->GetTopoIndex()] = true;
    }

    // Every other memory op and barrier must be one of them.
    for (const MemoryNode &node : graph.Nodes()) {
      const bool is_op_or_barrier =
          node.GetKind() == MemoryNodeKind::kMemOp ||
          node.GetKind() == MemoryNodeKind::kBarrier;
      if (is_op_or_barrier && &node != &barrier &&
          !ordered_by_topo_index[node.GetTopoIndex()]) {
        return false;
      }
    }
  }
  return true;
}

// Appends a problem for each way the region's input schedule beats Ideal,
// which no order can do. Each bound is checked under each latency setting,
// with every load type tracked.
//
// ScoreIdeal holds each node back only by its edges and by each barrier
// waiting for the ops that must come before it. A real order is held back by
// those too, and by its other waits. That gives these bounds:
//   - elapsed_time: the schedule's is at least Ideal's.
//   - Latency-based summed_load_flight_time: the same in both, since each
//     flight lasts its load's latency in both.
//   - Latency-based any_load_in_flight_time: the schedule's is at least
//     Ideal's, if `every_op_ordered_with_every_barrier`. The barriers then
//     split Ideal and the schedule into the same segments, which don't
//     overlap in time: a segment's ops start after the barrier before them,
//     and finish before the barrier after them. In Ideal, a segment's flights
//     all fit in the time its longest chain of loads takes, starting from the
//     barrier before it (or from 0, in the first segment). In a chain, the
//     path from each load to the next starts with a data edge out of the
//     load, and its other edges add no time. The schedule runs that chain's
//     loads one after another, each for its latency, so in that segment it
//     has a load in flight for at least as long.
// The last two mean the schedule's latency-based mlp is at most Ideal's.
// The any_load_in_flight_time bound needs every load type tracked, so the
// chains' flights all count. It needs the ordering because an op with no
// ordering to a barrier can go on either side of it. Ideal may start it
// before the barrier, where it adds time with a load in flight, while the
// schedule puts it after the barrier, overlapping loads already in flight.
void AppendIdealBoundProblems(const ScheduleGraph &original,
                              const MemoryGraph &graph,
                              bool every_op_ordered_with_every_barrier,
                              std::vector<std::string> &problems) {
  const LoadTypes load_types = LoadTypes::All();

  // The region's schedule as it stands.
  const ArrayRef<const ScheduleNode *> input_schedule =
      original.GetInputScheduleConstructor().GetScheduleOrder();

  for (LatencySetting setting :
       {LatencySetting::kUnit, LatencySetting::kLlvm}) {
    const std::string setting_name =
        setting == LatencySetting::kUnit ? "kUnit" : "kLlvm";

    const IdealScore ideal_score =
        graph.ScoreIdeal(setting, load_types);
    const OrderScore schedule_score =
        graph.ScoreSchedule(input_schedule, setting, load_types);

    // The elapsed_time bound.
    if (schedule_score.elapsed_time < ideal_score.elapsed_time) {
      problems.push_back(setting_name + ": elapsed_time " +
                         std::to_string(schedule_score.elapsed_time) +
                         " is below Ideal's " +
                         std::to_string(ideal_score.elapsed_time));
    }

    // The two MLP parts.
    const MlpMeasure &schedule_mlp = schedule_score.latency_based_mlp;
    const MlpMeasure &ideal_mlp = ideal_score.latency_based_mlp;
    if (schedule_mlp.summed_load_flight_time !=
        ideal_mlp.summed_load_flight_time) {
      problems.push_back(setting_name + ": summed_load_flight_time " +
                         std::to_string(schedule_mlp.summed_load_flight_time) +
                         " differs from Ideal's " +
                         std::to_string(ideal_mlp.summed_load_flight_time));
    }
    // The any_load_in_flight_time bound holds only when every op is ordered
    // with every barrier.
    if (every_op_ordered_with_every_barrier &&
        schedule_mlp.any_load_in_flight_time <
            ideal_mlp.any_load_in_flight_time) {
      problems.push_back(setting_name + ": any_load_in_flight_time " +
                         std::to_string(schedule_mlp.any_load_in_flight_time) +
                         " is below Ideal's " +
                         std::to_string(ideal_mlp.any_load_in_flight_time));
    }
  }
}

// Builds a real region's memory graph and checks its edges, the classifier's
// counters, and that the region's input schedule doesn't beat Ideal. Prints
// one line for the region, then each problem. Returns whether there were none.
bool CheckMemoryGraphOnRegion(ScheduleGraph &original) {
  auto graph = MemoryGraph::Build(original);
  const bool every_op_ordered_with_every_barrier =
      EveryOpOrderedWithEveryBarrier(*graph);

  std::vector<std::string> problems;
  AppendEdgeProblems(original, *graph, problems);
  AppendCounterProblems(original, problems);
  AppendIdealBoundProblems(original, *graph,
                           every_op_ordered_with_every_barrier, problems);

  // The node count leaves out the sink. The line says when the
  // any_load_in_flight_time bound wasn't checked.
  llvm::outs() << "\t\tregion: " << graph->Nodes().size() - 1
               << " memory nodes";
  if (!every_op_ordered_with_every_barrier) {
    llvm::outs() << ", any_load_in_flight_time bound not checked: an op "
                    "isn't ordered with a barrier";
  }
  llvm::outs() << "  " << (problems.empty() ? "PASS" : "FAIL") << "\n";
  for (const std::string &problem : problems) {
    llvm::outs() << "\t\t\t" << problem << "\n";
  }
  return problems.empty();
}

// Forward declaration: the body lives at the end of the anonymous
// namespace alongside the other recent-addition shakedowns
// (RunScoreShakedown, RunOccupancyTargetUtilShakedown), but
// RunRegionShakedowns below calls it.
void RunEffectiveAndTargetLimitHelpersShakedown(const MachineFunction &mf);

// Run all per-region shakedowns on one region's graph. Exercises
// register trackers, schedule-length tracker, ScheduleConstructor,
// ScheduleMetric, and prints the region's EntrySU/ExitSU edge info
// from the LLVM DAG.
void RunRegionShakedowns(ScheduleGraph &graph,
                         const LiveIntervals &lis,
                         const SUnit &entry_su,
                         const SUnit &exit_su) {
  llvm::outs() << "  Topo order:\n";
  for (ScheduleNode *node : graph.GetTopoOrder()) {
    llvm::outs() << "    " << node->ToString() << "\n";
  }

  RunRegisterTrackerShakedown(graph);
  RunGCNRegisterTrackerShakedown(graph);
  RunNoHistoryCloneShakedown(graph);
  RunOccupancyAreaTrackingShakedown(graph);

  SmallVector<ScheduleNode *> topo_nodes(graph.GetTopoOrder().begin(),
                                         graph.GetTopoOrder().end());
  VerifyGCNRegisterTracker(graph, topo_nodes, lis);

  RunScheduleLengthTrackerShakedown(graph);
  RunIlpTrackerShakedown(graph);
  RunPipeStalenessTrackerShakedown(graph);
  RunScheduleConstructorShakedown(graph);
  RunEffectiveAndTargetLimitHelpersShakedown(graph.GetMachineFunction());
  RunScoreRecipeShakedown(graph);

  // Dump EntrySU/ExitSU edges from the LLVM DAG.
  llvm::outs() << "  EntrySU succs (" << entry_su.Succs.size() << "):";
  for (const SDep &dep : entry_su.Succs) {
    llvm::outs() << " SU(" << dep.getSUnit()->NodeNum << ")";
  }
  llvm::outs() << "\n";
  llvm::outs() << "  EntrySU preds (" << entry_su.Preds.size() << "):";
  for (const SDep &dep : entry_su.Preds) {
    llvm::outs() << " SU(" << dep.getSUnit()->NodeNum << ")";
  }
  llvm::outs() << "\n";
  llvm::outs() << "  ExitSU succs (" << exit_su.Succs.size() << "):";
  for (const SDep &dep : exit_su.Succs) {
    llvm::outs() << " SU(" << dep.getSUnit()->NodeNum << ")";
  }
  llvm::outs() << "\n";
  llvm::outs() << "  ExitSU preds (" << exit_su.Preds.size() << "):";
  for (const SDep &dep : exit_su.Preds) {
    llvm::outs() << " SU(" << dep.getSUnit()->NodeNum << ")";
  }
  llvm::outs() << "\n";
}

// Round-trip shakedown for ScheduleGraph::BuildFromNodeSubset. Takes
// BuildTestDAG (nodes A,C,D,E,F,G,H; edges A->H, A->C, A->D, C->D,
// C->E, D->F, E->F, H->G, F->G), stages a register pattern on it, and
// extracts members {C,D,E,F} as a standalone subgraph.
//
// Staged register pattern:
//   A def r0;  C use r0 def r1;  D use r1 def r2;  E use r1 def r3;
//   F use r2,r3 def r4;  G use r4;  H none.
// With members {C,D,E,F}: r0 is used by C but defined by no member,
// so it is live-in; r4 is defined by F and used by non-member G, so
// it is live-out. r1/r2/r3 are defined and used entirely within the
// subgraph — neither boundary.
void RunBuildFromNodeSubsetShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunBuildFromNodeSubsetShakedown:\n";

  auto parent_graph = ScheduleGraph::BuildTestDAG(&mf);
  // BuildTestDAG emplacement order: [A, C, D, E, F, G, H].
  ScheduleNode *pA = &parent_graph->Nodes()[0];
  ScheduleNode *pC = &parent_graph->Nodes()[1];
  ScheduleNode *pD = &parent_graph->Nodes()[2];
  ScheduleNode *pE = &parent_graph->Nodes()[3];
  ScheduleNode *pF = &parent_graph->Nodes()[4];
  ScheduleNode *pG = &parent_graph->Nodes()[5];

  // Stage the parent's register table to the pattern above.
  auto vreg = [](unsigned i) { return Register::index2VirtReg(i); };
  LaneBitmask all = LaneBitmask::getAll();
  NodeRegInfoTable parent_table(parent_graph->GetNumGraphLocalIds());
  parent_table.AddDef(pA, vreg(0).id(), all);
  parent_table.AddUse(pC, vreg(0).id(), all);
  parent_table.AddDef(pC, vreg(1).id(), all);
  parent_table.AddUse(pD, vreg(1).id(), all);
  parent_table.AddDef(pD, vreg(2).id(), all);
  parent_table.AddUse(pE, vreg(1).id(), all);
  parent_table.AddDef(pE, vreg(3).id(), all);
  parent_table.AddUse(pF, vreg(2).id(), all);
  parent_table.AddUse(pF, vreg(3).id(), all);
  parent_table.AddDef(pF, vreg(4).id(), all);
  parent_table.AddUse(pG, vreg(4).id(), all);
  // H has no defs or uses, so it can be left out of the order.
  parent_table.NumberValues({pA->GetGraphLocalId(), pC->GetGraphLocalId(),
                             pD->GetGraphLocalId(), pE->GetGraphLocalId(),
                             pF->GetGraphLocalId(), pG->GetGraphLocalId()});
  parent_graph->SetNodeRegInfoTable(std::move(parent_table));

  // Finalize the parent so it carries the topo order, critical
  // paths, and input schedule BuildFromNodeSubset reads.
  parent_graph->ValidateAndComputeTopologicalOrder();
  parent_graph->ComputeCriticalPaths();
  parent_graph->PopulateInputScheduleConstructorByTopoOrder();

  std::vector<ScheduleNode *> members = {pC, pD, pE, pF};
  DenseMap<const ScheduleNode *, ScheduleNode *> subgraph_to_parent;
  auto subgraph_graph = ScheduleGraph::BuildFromNodeSubset(
      members, *parent_graph, subgraph_to_parent);

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL")
                 << "\n";
  };

  // Locate the subgraph nodes by debug name (members inherit their
  // member's name; the synthetic pair is SubgraphEntry/SubgraphExit).
  ScheduleNode *sC = nullptr, *sD = nullptr, *sE = nullptr,
               *sF = nullptr, *sEntry = nullptr, *sExit = nullptr;
  for (ScheduleNode &n : subgraph_graph->Nodes()) {
    StringRef name = n.GetDebugName();
    if (name == "C") {
      sC = &n;
    } else if (name == "D") {
      sD = &n;
    } else if (name == "E") {
      sE = &n;
    } else if (name == "F") {
      sF = &n;
    } else if (name == "SubgraphEntry") {
      sEntry = &n;
    } else if (name == "SubgraphExit") {
      sExit = &n;
    }
  }
  check("node count is 6 (4 members + entry + exit)",
        subgraph_graph->Size() == 6);
  if (!sC || !sD || !sE || !sF || !sEntry || !sExit) {
    check("all six expected nodes present", false);
    return;
  }

  // Members emplaced first in parent input order (topo: C,D,E,F),
  // then the synthetic entry/exit.
  check("layout: members in input order, then entry/exit",
        &subgraph_graph->Nodes()[0] == sC &&
            &subgraph_graph->Nodes()[1] == sD &&
            &subgraph_graph->Nodes()[2] == sE &&
            &subgraph_graph->Nodes()[3] == sF &&
            &subgraph_graph->Nodes()[4] == sEntry &&
            &subgraph_graph->Nodes()[5] == sExit);

  // Translation map: one entry per member, entry/exit absent.
  check("translation map maps members, omits entry/exit",
        subgraph_to_parent.size() == 4 &&
            subgraph_to_parent.lookup(sC) == pC &&
            subgraph_to_parent.lookup(sD) == pD &&
            subgraph_to_parent.lookup(sE) == pE &&
            subgraph_to_parent.lookup(sF) == pF &&
            !subgraph_to_parent.count(sEntry) &&
            !subgraph_to_parent.count(sExit));

  // Debug-name sets of a node's successors / predecessors, and a
  // check of a node's complete set of incident edges.
  auto succ_names = [](const ScheduleNode &n) {
    std::set<std::string> s;
    for (const ScheduleEdge &e : n.Successors()) {
      s.insert(e.node_->GetDebugName().str());
    }
    return s;
  };
  auto pred_names = [](const ScheduleNode &n) {
    std::set<std::string> s;
    for (const ScheduleEdge &e : n.Predecessors()) {
      s.insert(e.node_->GetDebugName().str());
    }
    return s;
  };
  using NameSet = std::set<std::string>;
  auto edges_ok = [&](const ScheduleNode &n, NameSet preds,
                      NameSet succs) {
    return pred_names(n) == preds && succ_names(n) == succs;
  };

  // Every node's complete incident edges. Intra-subgraph edges
  // (C->D, C->E, D->F, E->F) are copied; boundary edges (A->C, F->G)
  // are dropped; SubgraphEntry feeds the root C, SubgraphExit is fed
  // by the leaf F.
  check("C edges: pred {SubgraphEntry}, succ {D,E}",
        edges_ok(*sC, {"SubgraphEntry"}, {"D", "E"}));
  check("D edges: pred {C}, succ {F}", edges_ok(*sD, {"C"}, {"F"}));
  check("E edges: pred {C}, succ {F}", edges_ok(*sE, {"C"}, {"F"}));
  check("F edges: pred {D,E}, succ {SubgraphExit}",
        edges_ok(*sF, {"D", "E"}, {"SubgraphExit"}));
  check("SubgraphEntry edges: no pred, succ {C}",
        edges_ok(*sEntry, {}, {"C"}));
  check("SubgraphExit edges: pred {F}, no succ",
        edges_ok(*sExit, {"F"}, {}));

  // Register boundary: entry defines live-in {r0}, exit uses
  // live-out {r4}.
  check("entry defines live-in {r0}",
        sEntry->RegDefs().size() == 1 &&
            sEntry->RegDefs()[0].reg == vreg(0));
  check("exit uses live-out {r4}",
        sExit->RegUses().size() == 1 &&
            sExit->RegUses()[0].reg == vreg(4));

  // Each member's register-table entry is copied from the parent.
  auto reg_ids = [](ArrayRef<RegMask> masks) {
    std::set<unsigned> ids;
    for (const RegMask &m : masks) {
      ids.insert(m.reg);
    }
    return ids;
  };
  auto member_table_ok = [&](const ScheduleNode *member,
                             std::set<unsigned> uses,
                             std::set<unsigned> defs) {
    const NodeRegInfo &info =
        subgraph_graph->GetNodeRegInfoTable().GetForNode(member);
    return reg_ids(info.uses) == uses && reg_ids(info.defs) == defs;
  };
  check("member C reg table: use {r0}, def {r1}",
        member_table_ok(sC, {vreg(0).id()}, {vreg(1).id()}));
  check("member D reg table: use {r1}, def {r2}",
        member_table_ok(sD, {vreg(1).id()}, {vreg(2).id()}));
  check("member E reg table: use {r1}, def {r3}",
        member_table_ok(sE, {vreg(1).id()}, {vreg(3).id()}));
  check("member F reg table: use {r2,r3}, def {r4}",
        member_table_ok(sF, {vreg(2).id(), vreg(3).id()},
                        {vreg(4).id()}));

  // Input schedule: SubgraphEntry, the members in input order, then
  // SubgraphExit.
  std::vector<std::string> input_order;
  for (const ScheduleNode *n :
       subgraph_graph->GetInputScheduleConstructor().GetScheduleOrder()) {
    input_order.push_back(n->GetDebugName().str());
  }
  check("input schedule order: Entry, C, D, E, F, Exit",
        input_order == std::vector<std::string>{"SubgraphEntry", "C",
                                                "D", "E", "F",
                                                "SubgraphExit"});

  check("subgraph graph is topologically sorted",
        subgraph_graph->IsTopoSorted());
}

// Shakedown for ScheduleSubgraph. Extracts members {C,D,E,F} from
// BuildTestDAG (staged as in RunBuildFromNodeSubsetShakedown) and
// checks that ScheduleSubgraph records the search's schedule —
// translated to parent nodes — on the SubgraphInfo, falling back to
// the input order when the search produces none.
void RunScheduleSubgraphShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunScheduleSubgraphShakedown:\n";

  auto parent_graph = ScheduleGraph::BuildTestDAG(&mf);
  // BuildTestDAG emplacement order: [A, C, D, E, F, G, H].
  ScheduleNode *pA = &parent_graph->Nodes()[0];
  ScheduleNode *pC = &parent_graph->Nodes()[1];
  ScheduleNode *pD = &parent_graph->Nodes()[2];
  ScheduleNode *pE = &parent_graph->Nodes()[3];
  ScheduleNode *pF = &parent_graph->Nodes()[4];
  ScheduleNode *pG = &parent_graph->Nodes()[5];

  // Stage a register pattern (same as RunBuildFromNodeSubsetShakedown):
  //   A def r0;  C use r0 def r1;  D use r1 def r2;  E use r1 def r3;
  //   F use r2,r3 def r4;  G use r4.
  auto vreg = [](unsigned i) { return Register::index2VirtReg(i); };
  LaneBitmask all = LaneBitmask::getAll();
  NodeRegInfoTable parent_table(parent_graph->GetNumGraphLocalIds());
  parent_table.AddDef(pA, vreg(0).id(), all);
  parent_table.AddUse(pC, vreg(0).id(), all);
  parent_table.AddDef(pC, vreg(1).id(), all);
  parent_table.AddUse(pD, vreg(1).id(), all);
  parent_table.AddDef(pD, vreg(2).id(), all);
  parent_table.AddUse(pE, vreg(1).id(), all);
  parent_table.AddDef(pE, vreg(3).id(), all);
  parent_table.AddUse(pF, vreg(2).id(), all);
  parent_table.AddUse(pF, vreg(3).id(), all);
  parent_table.AddDef(pF, vreg(4).id(), all);
  parent_table.AddUse(pG, vreg(4).id(), all);
  // H has no defs or uses, so it can be left out of the order.
  parent_table.NumberValues({pA->GetGraphLocalId(), pC->GetGraphLocalId(),
                             pD->GetGraphLocalId(), pE->GetGraphLocalId(),
                             pF->GetGraphLocalId(), pG->GetGraphLocalId()});
  parent_graph->SetNodeRegInfoTable(std::move(parent_table));
  parent_graph->ValidateAndComputeTopologicalOrder();
  parent_graph->ComputeCriticalPaths();
  parent_graph->PopulateInputScheduleConstructorByTopoOrder();

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL")
                 << "\n";
  };
  // Debug-name list of a recorded schedule's order.
  auto order_names = [](const SubgraphScheduleResult &result) {
    std::vector<std::string> names;
    for (const ScheduleNode *node : result.order) {
      names.push_back(node->GetDebugName().str());
    }
    return names;
  };
  using NameList = std::vector<std::string>;

  // Case 1: the search produces no schedule — ScheduleSubgraph
  // records the subgraph's input order (C,D,E,F) and preserves the
  // search's termination cause.
  {
    SubgraphInfo info({pC, pD, pE, pF}, "S");
    const SubgraphScheduleResult &result = ScheduleSubgraph(
        info, *parent_graph, [](const ScheduleGraph &) {
          return SearchResult{std::nullopt,
                              SearchTerminationCause::kTimedOut};
        });
    check("empty search: schedule_result is populated",
          info.schedule_result.has_value());
    check("empty search: input order recorded (C,D,E,F)",
          order_names(result) == NameList{"C", "D", "E", "F"});
    check("empty search: termination_cause is kTimedOut",
          result.termination_cause ==
              SearchTerminationCause::kTimedOut);
  }

  // Case 2: the search produces a schedule — ScheduleSubgraph records
  // *that* order, not the input order. The functor reorders the
  // members to C,E,D,F (D and E each depend only on C and each feed
  // F, so swapping them is valid), distinguishing it from the input
  // order C,D,E,F.
  {
    SubgraphInfo info({pC, pD, pE, pF}, "S");
    const SubgraphScheduleResult &result = ScheduleSubgraph(
        info, *parent_graph, [](const ScheduleGraph &graph) {
          const ScheduleNode *c = nullptr, *d = nullptr, *e = nullptr,
                             *f = nullptr, *entry = nullptr,
                             *exit = nullptr;
          for (const ScheduleNode &node : graph.Nodes()) {
            StringRef name = node.GetDebugName();
            if (name == "C") {
              c = &node;
            } else if (name == "D") {
              d = &node;
            } else if (name == "E") {
              e = &node;
            } else if (name == "F") {
              f = &node;
            } else if (name == "SubgraphEntry") {
              entry = &node;
            } else if (name == "SubgraphExit") {
              exit = &node;
            }
          }
          ScheduleConstructor sc(graph);
          sc.Schedule(entry);
          sc.Schedule(c);
          sc.Schedule(e);
          sc.Schedule(d);
          sc.Schedule(f);
          sc.Schedule(exit);
          return SearchResult{std::move(sc),
                              SearchTerminationCause::kFullyExplored};
        });
    check("search schedule: that order recorded (C,E,D,F)",
          order_names(result) == NameList{"C", "E", "D", "F"});
    check("search schedule: termination_cause is kFullyExplored",
          result.termination_cause ==
              SearchTerminationCause::kFullyExplored);
  }

  // Case 3: drive ScheduleSubgraph with a real search strategy —
  // BfsDpSearch — on the extracted graph. On this 6-node subgraph
  // BFS-DP runs to completion, so the recorded order must be one of
  // the two valid member linearizations (C,D,E,F or C,E,D,F: D and E
  // are interchangeable).
  {
    SubgraphInfo info({pC, pD, pE, pF}, "S");
    const SubgraphScheduleResult &result = ScheduleSubgraph(
        info, *parent_graph, [](const ScheduleGraph &graph) {
          BfsDpSearch search(&graph, BfsDpSettings{});
          return search.Run();
        });
    NameList order = order_names(result);
    check("BFS-DP: recorded order is a valid member linearization",
          order == NameList{"C", "D", "E", "F"} ||
              order == NameList{"C", "E", "D", "F"});
    check("BFS-DP: termination_cause is kFullyExplored",
          result.termination_cause ==
              SearchTerminationCause::kFullyExplored);
  }
}

// Exercises ScheduleGraph::AddSubgraphOrderEdges. On BuildTestDAG,
// wraps {C, D, E, F} as subgraph S and records a non-trivial interior
// order — C, E, D, F. D and E each depend only on C and each feed F,
// so swapping them is still a valid topo order, distinct from the
// input order C, D, E, F. Checks that:
//   - with no schedule_result, AddSubgraphOrderEdges adds no edges;
//   - with the order recorded, the order-edge chain forces an
//     adversarially-driven ScheduleConstructor over the proxied graph
//     to replay exactly C, E, D, F, never offering more than one
//     member of S as ready at a time.
void RunAddSubgraphOrderEdgesShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunAddSubgraphOrderEdgesShakedown:\n";

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL")
                 << "\n";
  };

  // Build BuildTestDAG and wrap {C, D, E, F} as subgraph S.
  // BuildTestDAG emplaces in order [A, C, D, E, F, G, H].
  auto build_proxied_graph = [&mf] {
    auto graph = ScheduleGraph::BuildTestDAG(&mf);
    graph->ValidateAndComputeTopologicalOrder();
    SmallVector<ScheduleNode *, 4> members = {
        &graph->Nodes()[1], &graph->Nodes()[2], &graph->Nodes()[3],
        &graph->Nodes()[4]};
    std::vector<std::unique_ptr<SubgraphInfo>> infos;
    infos.push_back(std::make_unique<SubgraphInfo>(members, "S"));
    graph->InsertSubgraphProxies(std::move(infos));
    return graph;
  };

  // Case 1: with no schedule_result, AddSubgraphOrderEdges adds
  // nothing — the subgraph is left free.
  {
    auto graph = build_proxied_graph();
    auto count_edges = [&] {
      int edges = 0;
      for (const ScheduleNode &n : graph->Nodes()) {
        edges += n.NumSuccessors();
      }
      return edges;
    };
    int edges_before = count_edges();
    graph->AddSubgraphOrderEdges();
    check("no schedule_result: no order edges added",
          count_edges() == edges_before);
  }

  // Case 2: with a recorded order, the order-edge chain enforces it.
  {
    auto graph = build_proxied_graph();
    ScheduleNode *c = &graph->Nodes()[1];
    ScheduleNode *d = &graph->Nodes()[2];
    ScheduleNode *e = &graph->Nodes()[3];
    ScheduleNode *f = &graph->Nodes()[4];

    // Record the non-trivial interior order C, E, D, F on subgraph S
    // (the lone subgraph, so GetSubgraphInfos()[0]).
    SubgraphInfo *info = graph->GetSubgraphInfos()[0].get();
    info->schedule_result = SubgraphScheduleResult{
        /*order=*/{c, e, d, f},
        /*peak_pressure=*/GCNRegPressure{},
        /*termination_cause=*/SearchTerminationCause::kFullyExplored};
    graph->AddSubgraphOrderEdges();

    // Drive a ScheduleConstructor over the proxied + chained graph,
    // adversarially picking the last loady node each step. A correct
    // chain leaves the search no choice inside S.
    auto is_member = [&](const ScheduleNode *n) {
      return n == c || n == d || n == e || n == f;
    };
    ScheduleConstructor sc(*graph);
    bool at_most_one_member_ready = true;
    bool ready_always_nonempty = true;
    while (!sc.IsDone()) {
      ArrayRef<const ScheduleNode *> ready = sc.GetReadyList();
      if (ready.empty()) {
        ready_always_nonempty = false;
        break;
      }
      int members_ready = 0;
      for (const ScheduleNode *n : ready) {
        if (is_member(n)) {
          ++members_ready;
        }
      }
      if (members_ready > 1) {
        at_most_one_member_ready = false;
      }
      sc.Schedule(ready.back());
    }

    std::vector<const ScheduleNode *> member_order;
    for (const ScheduleNode *n : sc.GetScheduleOrder()) {
      if (is_member(n)) {
        member_order.push_back(n);
      }
    }
    check("members emerge in the recorded order C, E, D, F",
          member_order ==
              std::vector<const ScheduleNode *>{c, e, d, f});
    check("at most one member of S ready at any step",
          at_most_one_member_ready);
    check("ready list never empty before the schedule completes",
          ready_always_nonempty);
  }
}

// Exercises the interleaving install path (ScheduleGraph::InstallSubgraphsFlat
// + AddSubgraphOrderEdges) — the SubgraphScheduleMode::kInterleaved
// counterpart to RunAddSubgraphOrderEdgesShakedown. Same subgraph
// S = {C, D, E, F} on BuildTestDAG with recorded interior order C, E, D, F,
// but installed WITHOUT proxies. H (A→H→G) runs parallel to S.
//
// Drives the ScheduleConstructor *adversarially* (always the last loady
// node), so the order-edge chain — not the picker — is what shapes the
// result. Checks that:
//   - members still emerge as C, E, D, F and never more than one member is
//     ready at a time: the chain enforces the interior order even without
//     proxies (drop the chain and the adversarial picker could reorder the
//     independent D/E);
//   - the free non-member H is ready *while the subgraph is mid-flight* (a
//     member scheduled, not all drained): the interleaving signature, which
//     the serialized proxy scope would forbid. H is deferred by the picker
//     so it stays available to observe — its readiness is the constructor's
//     doing, not ours.
void RunInterleavedSubgraphShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunInterleavedSubgraphShakedown:\n";

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL") << "\n";
  };

  // BuildTestDAG emplaces [A, C, D, E, F, G, H].
  auto graph = ScheduleGraph::BuildTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  ScheduleNode *c = &graph->Nodes()[1];
  ScheduleNode *d = &graph->Nodes()[2];
  ScheduleNode *e = &graph->Nodes()[3];
  ScheduleNode *f = &graph->Nodes()[4];
  ScheduleNode *h = &graph->Nodes()[6];

  // Install S = {C, D, E, F} WITHOUT proxies (interleaving mode), then lock
  // the interior order C, E, D, F.
  {
    SmallVector<ScheduleNode *, 4> members = {c, d, e, f};
    std::vector<std::unique_ptr<SubgraphInfo>> infos;
    infos.push_back(std::make_unique<SubgraphInfo>(members, "S"));
    graph->InstallSubgraphsFlat(std::move(infos));
  }
  SubgraphInfo *info = graph->GetSubgraphInfos()[0].get();
  info->schedule_result = SubgraphScheduleResult{
      /*order=*/{c, e, d, f},
      /*peak_pressure=*/GCNRegPressure{},
      /*termination_cause=*/SearchTerminationCause::kFullyExplored};
  graph->AddSubgraphOrderEdges();

  auto is_member = [&](const ScheduleNode *n) {
    return n == c || n == d || n == e || n == f;
  };

  ScheduleConstructor sc(*graph);
  bool at_most_one_member_ready = true;
  bool ready_always_nonempty = true;
  bool nonmember_ready_mid_subgraph = false;
  int members_scheduled = 0;
  while (!sc.IsDone()) {
    ArrayRef<const ScheduleNode *> ready = sc.GetReadyList();
    if (ready.empty()) {
      ready_always_nonempty = false;
      break;
    }
    int members_ready = 0;
    bool h_ready = false;
    for (const ScheduleNode *n : ready) {
      if (is_member(n)) {
        ++members_ready;
      } else if (n == h) {
        h_ready = true;
      }
    }
    if (members_ready > 1) {
      at_most_one_member_ready = false;
    }
    // Mid-subgraph: a member scheduled, subgraph not yet drained. H offered
    // here is the interleaving the serialized scope would forbid.
    if (members_scheduled >= 1 && members_scheduled < 4 && h_ready) {
      nonmember_ready_mid_subgraph = true;
    }
    // Adversarial pick: last loady node, but defer H so it stays available
    // to observe mid-subgraph.
    const ScheduleNode *pick = nullptr;
    for (int i = static_cast<int>(ready.size()) - 1; i >= 0; --i) {
      if (ready[i] != h) {
        pick = ready[i];
        break;
      }
    }
    if (!pick) {
      pick = h; // only H left (e.g. G still waits on H→G)
    }
    if (is_member(pick)) {
      ++members_scheduled;
    }
    sc.Schedule(pick);
  }

  std::vector<const ScheduleNode *> member_order;
  for (const ScheduleNode *n : sc.GetScheduleOrder()) {
    if (is_member(n)) {
      member_order.push_back(n);
    }
  }

  check("order-edge chain forces members out as C, E, D, F (adversarial drive)",
        member_order == std::vector<const ScheduleNode *>{c, e, d, f});
  check("at most one member of S ready at any step",
        at_most_one_member_ready);
  check("free non-member H is ready mid-subgraph (interleaving permitted)",
        nonmember_ready_mid_subgraph);
  check("ready list never empty before the schedule completes",
        ready_always_nonempty);
}

// Exercises the end-to-end DecomposeAndSchedule pipeline on the
// subgraph-formation test DAG: drives FormSubgraphs through
// AddSubgraphOrderEdges and the outer search in one call.
//   - subgraph_functor: BfsDpSearch on each extracted subgraph.
//   - outer_search: a ScheduleConstructor driven greedy-adversarially
//     over the proxied + chained graph (the chain leaves no choice
//     inside subgraphs; topo-last picking is fine outside).
// Verifies the returned schedule is complete and that each formed
// subgraph's members appear in step 3's schedule in exactly the order
// BFS-DP chose for it.
void RunDecomposeAndScheduleShakedown(const MachineFunction &mf) {
  llvm::outs() << "  RunDecomposeAndScheduleShakedown:\n";

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL")
                 << "\n";
  };

  // Use the formation-test DAG: purpose-built so BottomUpDefault
  // emits a subgraph.
  auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  auto inner_search =
      [](ScheduleGraph &sub) -> SearchResult {
    BfsDpSearch search(&sub, BfsDpSettings{});
    return search.Run();
  };

  auto outer_search = [](ScheduleGraph &g) -> SearchResult {
    ScheduleConstructor sc(g);
    while (!sc.IsDone()) {
      ArrayRef<const ScheduleNode *> ready = sc.GetReadyList();
      if (ready.empty()) {
        report_fatal_error(
            "outer_search: ready list empty while not done");
      }
      sc.Schedule(ready.back());
    }
    return SearchResult{std::move(sc),
                        SearchTerminationCause::kFullyExplored};
  };

  DecomposeAndScheduleOptions opts{
      /*formation=*/SubgraphFormationPolicy::BottomUpDefault(),
      /*mode=*/SubgraphScheduleMode::kSerialized,
      /*inner_search=*/inner_search,
      /*outer_search=*/outer_search};

  SearchResult result = DecomposeAndSchedule(*graph, opts);

  check("DecomposeAndSchedule returned a schedule",
        result.schedule.has_value());
  if (!result.schedule.has_value()) {
    return;
  }
  const ScheduleConstructor &sc = *result.schedule;
  check("schedule is complete (IsDone)", sc.IsDone());

  // At least one subgraph was formed — sanity that the pipeline
  // actually exercised the form-and-lock path.
  check("at least one subgraph was formed",
        !graph->GetSubgraphInfos().empty());

  // For each formed subgraph: members appear in step 3's schedule in
  // exactly schedule_result.order — proving the chain locked them.
  ArrayRef<const ScheduleNode *> scheduled_order = sc.GetScheduleOrder();
  for (const std::unique_ptr<SubgraphInfo> &info_ptr : graph->GetSubgraphInfos()) {
    SubgraphInfo *info = info_ptr.get();
    if (!info->schedule_result.has_value()) {
      continue;
    }
    ArrayRef<ScheduleNode *> locked = info->schedule_result->order;
    std::set<const ScheduleNode *> member_set;
    for (ScheduleNode *m : locked) {
      member_set.insert(m);
    }
    std::vector<const ScheduleNode *> members_in_schedule;
    for (const ScheduleNode *n : scheduled_order) {
      if (member_set.count(n)) {
        members_in_schedule.push_back(n);
      }
    }
    bool order_matches =
        members_in_schedule.size() == locked.size();
    if (order_matches) {
      int n = static_cast<int>(members_in_schedule.size());
      for (int i = 0; i < n; ++i) {
        if (members_in_schedule[i] != locked[i]) {
          order_matches = false;
          break;
        }
      }
    }
    std::string desc = "subgraph \"" + info->debug_name +
                       "\": members in schedule match locked order";
    check(desc, order_matches);
  }
}

// This graph has no register operands, so every order ties the input.
// If BFS-DP compares continuous scores against the input's wave count,
// it will mistake a tie for an improvement and return a schedule.
// Without an input score, BFS-DP should return a complete schedule.
void RunBfsDpInputScoreShakedown(const MachineFunction &mf,
                                const LiveIntervals &lis) {
  auto graph = ScheduleGraph::BuildTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  auto search = [&](bool seed_from_input) {
    return RunOccupancySearch(
        Search::kBfsDp, OccupancyPolicy::kContinuousOccupancy, *graph, lis,
        /*primary_timeout_us=*/std::nullopt,
        /*fallback_timeout_us=*/std::nullopt, seed_from_input,
        /*bfs_after_run=*/[](BfsDpSearch &, SearchResult &) {},
        /*dfs_after_run=*/[](auto &, SearchResult &) {});
  };

  const SearchResult seeded = search(/*seed_from_input=*/true);
  const SearchResult unseeded = search(/*seed_from_input=*/false);
  bool pass = CheckYesNo("BFS-DP keeps the input on a continuous score tie",
                         !seeded.schedule && seeded.winner == "input", true);
  pass &= CheckYesNo("Unseeded BFS-DP returns a complete schedule",
                     unseeded.schedule && unseeded.schedule->IsDone(), true);
  if (!pass) {
    report_fatal_error("BFS-DP input score check failed");
  }
}

// Exercises the DecomposeAndScheduleOptions::Make factory end-to-end:
// builds the formation-test DAG, asks the factory for a fully-wired
// options bundle (formation + BFS-DP-with-DFS-fallback inner_search +
// BFS-DP-with-DFS-fallback outer_search), and runs DecomposeAndSchedule
// with it. Verifies the pipeline returns a complete schedule and that
// each formed subgraph's locked-order property holds. The factory
// drives the production wiring path (vs. the hand-wired one in
// RunDecomposeAndScheduleShakedown above, which tests the pipeline
// mechanics in isolation).
//
// This graph has no register operands, so no order can beat the input.
// Give just the input a VGPR peak that allows only one wave. Outer BFS-DP
// can then return a schedule whose subgraph order we can check.
void RunDecomposeAndScheduleFactoryShakedown(const MachineFunction &mf,
                                             const LiveIntervals &lis) {
  llvm::outs() << "  RunDecomposeAndScheduleFactoryShakedown:\n";

  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL")
                 << "\n";
  };

  auto graph = ScheduleGraph::BuildSubgraphFormationTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  const int one_wave_vgprs =
      graph->GetRegisterOccupancyModel().GetMaxVGPRs(/*occupancy=*/1);
  graph->GetInputScheduleConstructorForTest()
      .GetPressureTrackerForTest()
      .SetMaxPressureForTest(GCNRegPressure(one_wave_vgprs));

  DecomposeAndScheduleOptions opts = DecomposeAndScheduleOptions::Make(
      lis,
      FormationConfig{SubgraphFormationStrategy::kDomTree,
                      SubgraphScheduleMode::kSerialized},
      /*outer_policy=*/OccupancyPolicy::kIntegerOccupancy,
      /*outer_search=*/Search::kBfsDpDfs,
      /*outer_timeout_us=*/5000000, /*outer_fallback_us=*/5000000,
      /*inner_search=*/Search::kBfsDpDfs,
      /*inner_timeout_us=*/5000000, /*inner_fallback_us=*/5000000);

  SearchResult result = DecomposeAndSchedule(*graph, opts);

  check("DecomposeAndSchedule returned a schedule",
        result.schedule.has_value());
  if (!result.schedule.has_value()) {
    return;
  }
  const ScheduleConstructor &sc = *result.schedule;
  check("schedule is complete (IsDone)", sc.IsDone());

  // The test DAG is purpose-built for subgraph formation, and the
  // kDomTree strategy passed above (realized as
  // TopDownSingleSplitterOnly) emits at least one subgraph on it —
  // verified by the earlier formation shakedown. If this check ever
  // fails, either the DAG or the dom-tree formation has drifted.
  check("at least one subgraph was formed",
        !graph->GetSubgraphInfos().empty());

  // ScheduleSubgraph's contract is to always populate
  // schedule_result (BFS-DP success, DFS fallback, or input-order
  // fallback). The chain installed by AddSubgraphOrderEdges then
  // forces those members into the outer schedule in exactly the
  // recorded order.
  ArrayRef<const ScheduleNode *> scheduled_order = sc.GetScheduleOrder();
  for (const std::unique_ptr<SubgraphInfo> &info_ptr : graph->GetSubgraphInfos()) {
    SubgraphInfo *info = info_ptr.get();
    if (!info->schedule_result.has_value()) {
      report_fatal_error("RunDecomposeAndScheduleFactoryShakedown: "
                         "ScheduleSubgraph failed to populate "
                         "schedule_result — contract violation");
    }
    ArrayRef<ScheduleNode *> locked = info->schedule_result->order;
    std::set<const ScheduleNode *> member_set;
    for (ScheduleNode *m : locked) {
      member_set.insert(m);
    }
    std::vector<const ScheduleNode *> members_in_schedule;
    for (const ScheduleNode *n : scheduled_order) {
      if (member_set.count(n)) {
        members_in_schedule.push_back(n);
      }
    }
    bool order_matches =
        members_in_schedule.size() == locked.size();
    if (order_matches) {
      int n = static_cast<int>(members_in_schedule.size());
      for (int i = 0; i < n; ++i) {
        if (members_in_schedule[i] != locked[i]) {
          order_matches = false;
          break;
        }
      }
    }
    std::string desc = "subgraph \"" + info->debug_name +
                       "\": members in schedule match locked order";
    check(desc, order_matches);
  }
}

// ---- Score type: Higher/Lower wrappers, Make, comparison operators ----

void RunScoreShakedown() {
  llvm::outs() << "  Score shakedown:\n";


  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("Score shakedown: failure");
    }
  };

  // Single-slot Higher: larger raw value scores higher.
  {
    Score a = Score::Make(Score::Higher(10));
    Score b = Score::Make(Score::Higher(5));
    check("single Higher{10} > Higher{5}", a > b);
    check("single Higher{5} < Higher{10}", b < a);
    check("single Higher{10} != Higher{5}", a != b);
    check("single Higher{5} <= Higher{10}", b <= a);
  }

  // Single-slot Lower: smaller raw value scores higher (Lower inverts).
  {
    Score a = Score::Make(Score::Lower(5));   // canonical: -5
    Score b = Score::Make(Score::Lower(10));  // canonical: -10
    check("single Lower{5} > Lower{10} (lower raw is better)", a > b);
    check("single Lower{10} < Lower{5}", b < a);
  }

  // Two-slot lex: primary dominates when it differs.
  {
    Score occ4 = Score::Make(Score::Higher(4), Score::Lower(80));
    Score occ3 = Score::Make(Score::Higher(3), Score::Lower(80));
    check("primary slot wins: (occ=4,len=80) > (occ=3,len=80)",
          occ4 > occ3);
  }

  // Two-slot lex: tiebreak by secondary when primary ties.
  {
    Score occ4_long = Score::Make(Score::Higher(4), Score::Lower(120));
    Score occ4_short = Score::Make(Score::Higher(4), Score::Lower(80));
    check("tiebreak by secondary: same occ, shorter len wins",
          occ4_short > occ4_long);
  }

  // Equality on identical slots.
  {
    Score a = Score::Make(Score::Higher(4), Score::Lower(80));
    Score b = Score::Make(Score::Higher(4), Score::Lower(80));
    check("identical Scores: ==", a == b);
    check("identical Scores: !(a < b)", !(a < b));
    check("identical Scores: !(a > b)", !(a > b));
    check("identical Scores: a <= b", a <= b);
    check("identical Scores: a >= b", a >= b);
  }

  // Trailing slots default to 0: Make(Score::Higher(4)) == Make(Score::Higher(4), Score::Lower(0)).
  {
    Score one_slot = Score::Make(Score::Higher(4));
    Score with_trailing_zero = Score::Make(Score::Higher(4), Score::Lower(0));
    check("Make(Score::Higher(4)) == Make(Score::Higher(4), Score::Lower(0)) (trailing zero canonical)",
          one_slot == with_trailing_zero);
  }

  // Three-slot lex: tertiary tiebreak.
  {
    Score a = Score::Make(Score::Lower(100), Score::Higher(50), Score::Higher(1000));
    Score b = Score::Make(Score::Lower(100), Score::Higher(50), Score::Higher(500));
    check("same primary + secondary: tertiary tiebreaks", a > b);
  }
}

// ---- MetricSlot::OnlyWorsensOverCompletion ----

void RunOnlyWorsensOverCompletionShakedown() {
  llvm::outs() << "  OnlyWorsensOverCompletion shakedown:\n";
  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("OnlyWorsensOverCompletion shakedown: failure");
    }
  };

  // Peak-style dims (raw monotone non-increasing over extension):
  //   Maximize -> canonical NI (only worsens). True.
  //   Minimize -> canonical ND. False.
  check("RegisterOcc + Maximize: NI",
        MetricSlot{ScoreDimension::kRegisterOcc, Polarity::kMaximize}
            .OnlyWorsensOverCompletion());
  check("RegisterOcc + Minimize: ND (!NI)",
        !MetricSlot{ScoreDimension::kRegisterOcc, Polarity::kMinimize}
             .OnlyWorsensOverCompletion());
  check("ContinuousOccScore + Maximize: NI",
        MetricSlot{ScoreDimension::kContinuousOccScore, Polarity::kMaximize}
            .OnlyWorsensOverCompletion());
  check("ContinuousOccScore + Minimize: ND (!NI)",
        !MetricSlot{ScoreDimension::kContinuousOccScore, Polarity::kMinimize}
             .OnlyWorsensOverCompletion());

  // Sum-style dims (raw monotone non-decreasing over extension):
  //   Minimize -> canonical NI (only worsens). True.
  //   Maximize -> canonical ND. False.
  check("ContinuousOccArea + Minimize: NI",
        MetricSlot{ScoreDimension::kContinuousOccArea, Polarity::kMinimize}
            .OnlyWorsensOverCompletion());
  check("ContinuousOccArea + Maximize: ND (!NI)",
        !MetricSlot{ScoreDimension::kContinuousOccArea, Polarity::kMaximize}
             .OnlyWorsensOverCompletion());
  check("ScheduleLength + Minimize: NI",
        MetricSlot{ScoreDimension::kScheduleLength, Polarity::kMinimize}
            .OnlyWorsensOverCompletion());
  check("ScheduleLength + Maximize: ND (!NI)",
        !MetricSlot{ScoreDimension::kScheduleLength, Polarity::kMaximize}
             .OnlyWorsensOverCompletion());
  check("IlpScore + Minimize: NI",
        MetricSlot{ScoreDimension::kIlpScore, Polarity::kMinimize}
            .OnlyWorsensOverCompletion());
  check("IlpScore + Maximize: ND (!NI)",
        !MetricSlot{ScoreDimension::kIlpScore, Polarity::kMaximize}
             .OnlyWorsensOverCompletion());
}

// ---- ScoreRecipe::NumSlots and NumLeadingOnlyWorseningSlots ----

void RunRecipeBoundSafePrefixShakedown() {
  llvm::outs() << "  Recipe bound-safe prefix shakedown:\n";
  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("Recipe bound-safe prefix shakedown: failure");
    }
  };

  // Single-slot NI: NumSlots=1, NumLeadingOnlyWorseningSlots=1.
  check("MinimizeScheduleLength: NumSlots=1",
        score_recipes::kMinimizeScheduleLength.NumSlots() == 1);
  check("MinimizeScheduleLength: NumLeadingOnlyWorseningSlots=1",
        score_recipes::kMinimizeScheduleLength.NumLeadingOnlyWorseningSlots() ==
            1);

  // Single-slot ND: NumSlots=1, NumLeadingOnlyWorseningSlots=0 (slot 0 is ND).
  check("MaximizeScheduleLength: NumSlots=1",
        score_recipes::kMaximizeScheduleLength.NumSlots() == 1);
  check("MaximizeScheduleLength: NumLeadingOnlyWorseningSlots=0",
        score_recipes::kMaximizeScheduleLength.NumLeadingOnlyWorseningSlots() ==
            0);

  // Two-slot all-NI (length-Min + cont_occ-Max): both slots NI, count = 2.
  check("MinScheduleLengthThenMaxContOccScore: NumSlots=2",
        score_recipes::kMinimizeScheduleLengthThenMaximizeContinuousOccupancyScore
                .NumSlots() == 2);
  check("MinScheduleLengthThenMaxContOccScore: NumLeadingOnlyWorseningSlots=2",
        score_recipes::kMinimizeScheduleLengthThenMaximizeContinuousOccupancyScore
                .NumLeadingOnlyWorseningSlots() == 2);

  // Two-slot NI+ND (peak-Max + area-Max): only slot 0 is bound-safe.
  check("MaxContOccScoreThenMaxContOccArea: NumSlots=2",
        score_recipes::
                kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea
                    .NumSlots() == 2);
  check("MaxContOccScoreThenMaxContOccArea: NumLeadingOnlyWorseningSlots=1",
        score_recipes::
                kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea
                    .NumLeadingOnlyWorseningSlots() == 1);

  // Three-slot mixed (length-Min NI, ilp-Max ND, cont_occ-Max NI): leading
  // prefix stops at the first non-NI slot, so count = 1.
  check(
      "MinSchedLenThenMaxIlpScoreThenMaxContOccScore: NumLeadingOnlyWorseningSlots=1",
      score_recipes::
              kMinimizeScheduleLengthThenMaximizeIlpScoreThenMaximizeContinuousOccupancyScore
                  .NumLeadingOnlyWorseningSlots() == 1);
}

// ---- ScoreRecipe::IsPressurePrimary +
//      PHT::{DimHasPartitionDeterminedSuffix, IsApplicableToRecipe,
//             IsParetoSoundForRecipe} ----
//
// Covers the routing-vs-soundness split:
//   - IsPressurePrimary: primary-slot ownership check; parallel to
//     IsLengthPrimary. PHT::IsApplicableToRecipe forwards to it.
//   - DimHasPartitionDeterminedSuffix: per-dim soundness primitive.
//   - IsParetoSoundForRecipe: walks every slot via the primitive.
//
// Tests are constexpr-only -- no DAG/SC needed.
void RunPressureHistoryRoutingAndSoundnessShakedown() {
  llvm::outs()
      << "  PHT routing-and-soundness shakedown:\n";
  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL")
                 << "\n";
    if (!ok) {
      report_fatal_error(
          "PHT routing-and-soundness shakedown: failure");
    }
  };

  // ---- ScoreRecipe::IsPressurePrimary ----
  check("MaximizeRegisterOccupancy: IsPressurePrimary=true",
        score_recipes::kMaximizeRegisterOccupancy.IsPressurePrimary());
  check("MaximizeContinuousRegisterOccupancyScore: IsPressurePrimary=true",
        score_recipes::kMaximizeContinuousRegisterOccupancyScore
            .IsPressurePrimary());
  check("Peak+area composite: IsPressurePrimary=true",
        score_recipes::
            kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea
                .IsPressurePrimary());
  check("MinimizeScheduleLength: IsPressurePrimary=false",
        !score_recipes::kMinimizeScheduleLength.IsPressurePrimary());
  check("Length+ilp+occ composite: IsPressurePrimary=false",
        !score_recipes::
             kMinimizeScheduleLengthThenMaximizeIlpScoreThenMaximizeContinuousOccupancyScore
                 .IsPressurePrimary());

  // Pressure-primary should be mutually exclusive with length-primary.
  check("Pressure-primary and length-primary mutually exclusive (peak)",
        score_recipes::kMaximizeContinuousRegisterOccupancyScore
                .IsPressurePrimary() !=
            score_recipes::kMaximizeContinuousRegisterOccupancyScore
                .IsLengthPrimary());
  check("Pressure-primary and length-primary mutually exclusive (length)",
        score_recipes::kMinimizeScheduleLength.IsPressurePrimary() !=
            score_recipes::kMinimizeScheduleLength.IsLengthPrimary());

  // ---- PHT::DimHasPartitionDeterminedSuffix ----
  check("DimHasPartitionDeterminedSuffix(kRegisterOcc)=true",
        PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kRegisterOcc));
  check("DimHasPartitionDeterminedSuffix(kContinuousOccScore)=true",
        PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kContinuousOccScore));
  check("DimHasPartitionDeterminedSuffix(kContinuousOccArea)=true",
        PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kContinuousOccArea));
  check("DimHasPartitionDeterminedSuffix(kVgprSpillArea)=true",
        PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kVgprSpillArea));
  check("DimHasPartitionDeterminedSuffix(kVgprSpillPeak)=true",
        PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kVgprSpillPeak));
  check("DimHasPartitionDeterminedSuffix(kScheduleLength)=false",
        !PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kScheduleLength));
  check("DimHasPartitionDeterminedSuffix(kIlpScore)=false",
        !PressureHistoryTracker::DimHasPartitionDeterminedSuffix(
            ScoreDimension::kIlpScore));

  // ---- PHT::IsApplicableToRecipe (routing) ----
  check("PHT::IsApplicableToRecipe(MaximizeContOccScore)=true",
        PressureHistoryTracker::IsApplicableToRecipe(
            score_recipes::kMaximizeContinuousRegisterOccupancyScore));
  check("PHT::IsApplicableToRecipe(MinimizeScheduleLength)=false",
        !PressureHistoryTracker::IsApplicableToRecipe(
            score_recipes::kMinimizeScheduleLength));

  // ---- PHT::IsParetoSoundForRecipe ----
  check("IsParetoSoundForRecipe(MaximizeContOccScore)=true",
        PressureHistoryTracker::IsParetoSoundForRecipe(
            score_recipes::kMaximizeContinuousRegisterOccupancyScore));
  check("IsParetoSoundForRecipe(peak+area)=true",
        PressureHistoryTracker::IsParetoSoundForRecipe(
            score_recipes::
                kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea));
  check(
      "IsParetoSoundForRecipe(MinimizeScheduleLength)=false (length unsafe)",
      !PressureHistoryTracker::IsParetoSoundForRecipe(
          score_recipes::kMinimizeScheduleLength));
  check(
      "IsParetoSoundForRecipe(length+ilp+occ)=false (length AND ilp unsafe)",
      !PressureHistoryTracker::IsParetoSoundForRecipe(
          score_recipes::
              kMinimizeScheduleLengthThenMaximizeIlpScoreThenMaximizeContinuousOccupancyScore));

  // Mixed recipe: pressure-primary + length tiebreak. Routes to PHT
  // (primary is pressure-derived) but is NOT Pareto-sound (length
  // tiebreak's suffix depends on prefix). Exercises the routing-vs-
  // soundness split: the ctor would fatal on this, even though the
  // routing predicate accepts it. Constructed inline since no named
  // legacy recipe has this shape.
  constexpr ScoreRecipe kPressurePrimaryWithLengthTiebreak{{
      MetricSlot{ScoreDimension::kContinuousOccScore, Polarity::kMaximize},
      MetricSlot{ScoreDimension::kScheduleLength, Polarity::kMinimize},
  }};
  check("Pressure+lengthTiebreak: IsApplicableToRecipe=true (routes to PHT)",
        PressureHistoryTracker::IsApplicableToRecipe(
            kPressurePrimaryWithLengthTiebreak));
  check("Pressure+lengthTiebreak: IsParetoSoundForRecipe=false (length unsafe)",
        !PressureHistoryTracker::IsParetoSoundForRecipe(
            kPressurePrimaryWithLengthTiebreak));
}

// ---- Score::IsWorseOnLeadingSlots / IsAtMostAsGoodOnLeadingSlots ----

void RunScoreLeadingSlotsCompareShakedown() {
  llvm::outs() << "  Score leading-slots compare shakedown:\n";
  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("Score leading-slots compare shakedown: failure");
    }
  };

  // working strictly worse on slot 0: both strict and non-strict fire.
  {
    Score working = Score::Make(Score::Higher(5));
    Score best = Score::Make(Score::Higher(10));
    check("strictly worse: IsWorseOnLeadingSlots(1) true",
          working.IsWorseOnLeadingSlots(best, 1));
    check("strictly worse: IsAtMostAsGoodOnLeadingSlots(1) true",
          working.IsAtMostAsGoodOnLeadingSlots(best, 1));
  }

  // working strictly better on slot 0: neither fires.
  {
    Score working = Score::Make(Score::Higher(15));
    Score best = Score::Make(Score::Higher(10));
    check("strictly better: IsWorseOnLeadingSlots(1) false",
          !working.IsWorseOnLeadingSlots(best, 1));
    check("strictly better: IsAtMostAsGoodOnLeadingSlots(1) false",
          !working.IsAtMostAsGoodOnLeadingSlots(best, 1));
  }

  // working ties on slot 0: strict false, non-strict true (the key
  // distinction between the two methods).
  {
    Score working = Score::Make(Score::Higher(10));
    Score best = Score::Make(Score::Higher(10));
    check("tied: IsWorseOnLeadingSlots(1) false",
          !working.IsWorseOnLeadingSlots(best, 1));
    check("tied: IsAtMostAsGoodOnLeadingSlots(1) true",
          working.IsAtMostAsGoodOnLeadingSlots(best, 1));
  }

  // Compares only the first N slots. Slot 0 ties, slot 1 differs --
  // with N=1 both methods see only the tie; with N=2 the slot 1
  // difference fires.
  {
    Score working = Score::Make(Score::Higher(10), Score::Higher(3));
    Score best = Score::Make(Score::Higher(10), Score::Higher(7));
    check("N=1: only slot 0 (tied): strict false",
          !working.IsWorseOnLeadingSlots(best, 1));
    check("N=1: only slot 0 (tied): non-strict true",
          working.IsAtMostAsGoodOnLeadingSlots(best, 1));
    check("N=2: slot 1 difference fires: strict true",
          working.IsWorseOnLeadingSlots(best, 2));
    check("N=2: slot 1 difference fires: non-strict true",
          working.IsAtMostAsGoodOnLeadingSlots(best, 2));
  }

  // N=0: empty prefix. Strict false (no slots to lose on); non-strict
  // true (everything trivially "at most as good" over an empty prefix).
  {
    Score working = Score::Make(Score::Higher(5));
    Score best = Score::Make(Score::Higher(10));
    check("N=0: IsWorseOnLeadingSlots false (empty prefix)",
          !working.IsWorseOnLeadingSlots(best, 0));
    check("N=0: IsAtMostAsGoodOnLeadingSlots true (empty prefix)",
          working.IsAtMostAsGoodOnLeadingSlots(best, 0));
  }
}

// ---- ScheduleConstructor::CompletionCannotImproveUpon ----
//
// Exercises the strict-vs-non-strict derivation: single-slot
// bound-safe recipe -> non-strict (ties prune), multi-slot
// bound-safe-prefix + ND tiebreak -> strict (ties don't prune
// because the tiebreak could still rescue at completion).
//
// Self-contained: builds a synthetic test DAG internally and uses
// SetMaxPressureForTest to drive each SC's GetScore output to known
// values. Independent of any region's actual pressure.

void RunCompletionCannotImproveUponShakedown(const MachineFunction &mf) {
  llvm::outs() << "  CompletionCannotImproveUpon shakedown:\n";

  auto graph = ScheduleGraph::BuildTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  ScheduleConstructor working(*graph);
  ScheduleConstructor best(*graph);

  auto &working_tr = working.GetPressureTrackerForTest();
  auto &best_tr = best.GetPressureTrackerForTest();

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("CompletionCannotImproveUpon shakedown: failure");
    }
  };

  // ScoreDimension::kContinuousOccScore reads from peak (max_pressure_).
  // Higher VGPR pressure -> lower occupancy score -> "worse" canonical
  // value when polarity is Maximize. We control the relationship by
  // setting max_pressure_ directly on each SC.

  // --- Case 1: single-slot bound-safe recipe (non-strict path) ---
  const ScoreRecipe &single =
      score_recipes::kMaximizeContinuousRegisterOccupancyScore;

  // 1a: working strictly worse (higher peak VGPR -> lower score).
  working_tr.SetMaxPressureForTest(GCNRegPressure(40, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(20, /*sgpr32=*/0));
  check("single-slot, working strictly worse: returns true",
        working.CompletionCannotImproveUpon(best, single));

  // 1b: working strictly better.
  working_tr.SetMaxPressureForTest(GCNRegPressure(20, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(40, /*sgpr32=*/0));
  check("single-slot, working strictly better: returns false",
        !working.CompletionCannotImproveUpon(best, single));

  // 1c: working tied with best -- non-strict fires the prune.
  working_tr.SetMaxPressureForTest(GCNRegPressure(30, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(30, /*sgpr32=*/0));
  check("single-slot, working tied: returns true (non-strict)",
        working.CompletionCannotImproveUpon(best, single));

  // --- Case 2: multi-slot NI+ND recipe (strict path) ---
  // NumLeadingOnlyWorseningSlots = 1, NumSlots = 2, so strict mode.
  const ScoreRecipe &multi = score_recipes::
      kMaximizeContinuousOccupancyScoreThenMaximizeContinuousOccupancyArea;

  // 2a: working strictly worse on slot 0 -- strict fires.
  working_tr.SetMaxPressureForTest(GCNRegPressure(40, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(20, /*sgpr32=*/0));
  check("multi-slot, working strictly worse on slot 0: returns true",
        working.CompletionCannotImproveUpon(best, multi));

  // 2b: working strictly better on slot 0.
  working_tr.SetMaxPressureForTest(GCNRegPressure(20, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(40, /*sgpr32=*/0));
  check("multi-slot, working strictly better on slot 0: returns false",
        !working.CompletionCannotImproveUpon(best, multi));

  // 2c: working tied on slot 0 -- strict mode means ties don't prune.
  // The ND slot-1 (area) could still let working catch up at completion,
  // so we don't prune here even though both Scores are equal on the
  // bound-safe prefix.
  working_tr.SetMaxPressureForTest(GCNRegPressure(30, /*sgpr32=*/0));
  best_tr.SetMaxPressureForTest(GCNRegPressure(30, /*sgpr32=*/0));
  check("multi-slot, working tied on slot 0: returns false (strict)",
        !working.CompletionCannotImproveUpon(best, multi));
}

// ---- DfsMinimizeLengthBoundedSpillSignalsPolicy: ShouldBoundSearch ----
//
// Exercises the new spill-area regression gate. Stage:
//   - Build a test DAG and populate its input ScheduleConstructor.
//   - Set the input baseline's vgpr_spill_area via the *ForTest
//     setters on the graph's input SC.
//   - Build a working SC; stage its vgpr_spill_area below / at /
//     above the input baseline.
//   - Call the policy's ShouldBoundSearch. Verify the spill gate
//     fires iff working > input. The base bounds should not fire
//     here: SCs are empty (no Schedule calls), peak pressure 0, no
//     spill regime; we set max_acceptable_schedule_length to a
//     huge value so the length deadline check passes.
//
// Best SC is left in default empty state -- the policy's spill gate
// reads only the working SC's pressure tracker and the graph's
// input SC's pressure tracker, not best's. The other base bounds
// that consult best (peak-spill-regime regression) don't fire when
// neither SC is in the spill regime, which is true with default
// (zero pressure) state.
void RunDfsMinimizeLengthBoundedSpillSignalsPolicyShakedown(
    const MachineFunction &mf) {
  llvm::outs()
      << "  DfsMinimizeLengthBoundedSpillSignalsPolicy shakedown:\n";

  auto graph = ScheduleGraph::BuildTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  // Stage the input baseline's spill area. The policy reads this
  // via working.GetGraph().GetInputScheduleConstructor().GetPressureTracker().
  constexpr int64_t kInputSpillBaseline = 100;
  graph->GetInputScheduleConstructorForTest()
      .GetPressureTrackerForTest()
      .SetVGPRSpillAreaForTest(kInputSpillBaseline);

  ScheduleConstructor working(*graph);
  ScheduleConstructor best(*graph);

  // Defang the length-deadline base gate by setting a max
  // acceptable far above any LB working could derive.
  working.SetMaxAcceptableScheduleLength(/*huge=*/1'000'000);

  // Construct a real LHT bound to working's trackers. The base
  // policy's ShouldBoundSearch dereferences length_history
  // unconditionally, so a populated optional is required even
  // though we expect history dominance not to fire on a fresh,
  // empty LHT.
  std::optional<ParetoHistoryTracker> length_history{std::in_place,
      &working.GetScheduledSetTracker(),
      &working.GetLengthTracker(),
      &working.GetPressureTracker(),
      &working.GetIlpTracker(),
      /*pipe_staleness_tracker=*/nullptr,
      DfsMinimizeLengthBoundedSpillSignalsPolicy::kScoreRecipe};
  std::optional<PressureHistoryTracker> pressure_history;

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error(
          "DfsMinimizeLengthBoundedSpillSignalsPolicy shakedown: failure");
    }
  };

  // Each case calls ShouldBoundSearch, which (via the inherited
  // base) inserts a length_history entry for the current partition
  // -- if we re-query the SAME partition in the next case, the LHT
  // would dominate-and-prune for an unrelated reason (length-history
  // dominance, not the spill gate we want to exercise). Reset
  // between cases so each starts with an empty LHT.
  auto reset_history = [&]() { length_history->Reset(); };

  // Case 1: working.spill < input.spill -- gate doesn't fire.
  working.GetPressureTrackerForTest().SetVGPRSpillAreaForTest(50);
  check("working.spill=50 < input.spill=100: not bounded",
        !DfsMinimizeLengthBoundedSpillSignalsPolicy::ShouldBoundSearch(
            working, best, length_history, pressure_history));
  reset_history();

  // Case 2: working.spill == input.spill -- gate doesn't fire
  // (strict >, not >=).
  working.GetPressureTrackerForTest().SetVGPRSpillAreaForTest(
      kInputSpillBaseline);
  check("working.spill=100 == input.spill=100: not bounded",
        !DfsMinimizeLengthBoundedSpillSignalsPolicy::ShouldBoundSearch(
            working, best, length_history, pressure_history));
  reset_history();

  // Case 3: working.spill > input.spill -- gate fires.
  working.GetPressureTrackerForTest().SetVGPRSpillAreaForTest(150);
  check("working.spill=150 > input.spill=100: bounded",
        DfsMinimizeLengthBoundedSpillSignalsPolicy::ShouldBoundSearch(
            working, best, length_history, pressure_history));
}

// ---- DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy: ShouldEndSearch ----
//
// Exercises the "end iff ceiling AND spill==0" override. Stages
// best's peak pressure (controls integer occupancy) and spill area
// directly via the *ForTest setters; doesn't run a search.
//
// Self-contained: uses SetTargetOccupancyForTest on best's tracker
// to drive the function-occ-target the predicate consults
// (RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget routes
// through GetConfiguredMachineFunctionOccupancyTarget, which honors
// the override). With target=2:
//   - best.peak = 0 -> integer occupancy = arch max (>= 2) -> AT
//     CEILING.
//   - best.peak = (200 VGPRs) -> integer occupancy = 1 < 2 -> BELOW
//     CEILING (gfx906 spec: peak >128 VGPRs lands in the occupancy=1
//     bracket).
//
// Cases:
//   1. at ceiling, spill > 0 -> not ended (keep refining spill)
//   2. at ceiling, spill == 0 -> ENDED (provably optimal, common
//      case)
//   3. below ceiling, spill == 0 -> not ended (still seeking higher
//      occ)
//   4. below ceiling, spill > 0 -> not ended
void RunDfsMaximizeIntegerOccupancyRefineSpillAreaPolicyShakedown(
    const MachineFunction &mf) {
  llvm::outs()
      << "  DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy shakedown:\n";

  auto graph = ScheduleGraph::BuildTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  ScheduleConstructor working(*graph);
  ScheduleConstructor best(*graph);
  auto &best_tr = best.GetPressureTrackerForTest();

  // Drive the function-occ target via the tracker override so the
  // shakedown is independent of the test MF's actual occupancy
  // attribute. Target=2 is low enough that peak=0 trivially clears
  // it and peak=200 VGPRs (occupancy bracket 1) falls below it.
  constexpr unsigned kTestTargetOccupancy = 2;
  best_tr.SetTargetOccupancyForTest(kTestTargetOccupancy);

  auto restore = [&]() {
    best_tr.SetTargetOccupancyForTest(std::nullopt);
  };

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      restore();
      report_fatal_error(
          "DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy shakedown: "
          "failure");
    }
  };

  // --- At ceiling: peak=0 -> max integer occupancy >= target ---
  best_tr.SetMaxPressureForTest(GCNRegPressure(/*vgpr=*/0, /*sgpr=*/0));

  // Case 1: at ceiling, spill > 0 -> keep refining spill.
  best_tr.SetVGPRSpillAreaForTest(5);
  check(
      "best at ceiling, spill=5: not ended (still refining)",
      !DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
          working, best));

  // Case 2: at ceiling, spill == 0 -> end (provably optimal).
  best_tr.SetVGPRSpillAreaForTest(0);
  check(
      "best at ceiling, spill=0: ENDED (provably optimal)",
      DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
          working, best));

  // --- Below ceiling: peak=200 VGPRs -> integer occupancy 1 < 2 ---
  best_tr.SetMaxPressureForTest(GCNRegPressure(/*vgpr=*/200, /*sgpr=*/0));

  // Case 3: below ceiling, spill == 0 -> keep pushing occ.
  best_tr.SetVGPRSpillAreaForTest(0);
  check(
      "best below ceiling, spill=0: not ended (still seeking occ)",
      !DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
          working, best));

  // Case 4: below ceiling, spill > 0 -> keep searching.
  best_tr.SetVGPRSpillAreaForTest(5);
  check(
      "best below ceiling, spill=5: not ended",
      !DfsMaximizeIntegerOccupancyRefineSpillAreaPolicy::ShouldEndSearch(
          working, best));

  restore();
}

// ---- OccupancyTargetUtil: LimitOccupancyAboveFloor +
// SetOccupancyTarget wrappers ----

void RunOccupancyTargetUtilShakedown(const MachineFunction &mf) {
  llvm::outs() << "  OccupancyTargetUtil shakedown:\n";

  SIMachineFunctionInfo *mfi =
      const_cast<MachineFunction &>(mf).getInfo<SIMachineFunctionInfo>();
  const unsigned saved_occ = mfi->getOccupancy();
  const unsigned floor = mfi->getMinWavesPerEU();

  auto restore = [&]() { mfi->increaseOccupancy(mf, saved_occ); };

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      restore();
      report_fatal_error("OccupancyTargetUtil shakedown: failure");
    }
  };

  llvm::outs() << "    saved_occ=" << saved_occ << " floor=" << floor << "\n";

  // Case 1: limit > current -> no-op.
  hierarchical_scheduler::LimitOccupancyAboveFloor(
      *mfi, static_cast<int>(saved_occ) + 100);
  check("limit > current: target unchanged",
        mfi->getOccupancy() == saved_occ);

  // Case 2: floor < limit < current -> set to limit. Skip if no room.
  if (saved_occ > floor + 1) {
    const unsigned mid = floor + 1;
    hierarchical_scheduler::LimitOccupancyAboveFloor(
        *mfi, static_cast<int>(mid));
    check("floor < limit < current: target == limit",
          mfi->getOccupancy() == mid);
  } else {
    llvm::outs() << "    skipping mid-range case "
                    "(saved_occ <= floor + 1)\n";
  }

  // Case 3: limit < floor -> clamped to floor.
  hierarchical_scheduler::LimitOccupancyAboveFloor(*mfi, 0);
  check("limit < floor: target clamped to floor",
        mfi->getOccupancy() == floor);

  // ---- SetOccupancyTarget: position-independent reset + lower ----

  // Case 4: raise from the floor back up — the movement direction
  // limitOccupancy alone cannot do, and the reason the helper exists
  // (the tier sweep revisits occupancy values in arbitrary order).
  hierarchical_scheduler::SetOccupancyTarget(*mfi, mf,
                                             static_cast<int>(saved_occ));
  check("SetOccupancyTarget up from floor: target == requested",
        mfi->getOccupancy() == saved_occ);

  // Case 5: lower to the floor. Trivially passes when the function's
  // ceiling already sits at the floor.
  hierarchical_scheduler::SetOccupancyTarget(*mfi, mf,
                                             static_cast<int>(floor));
  check("SetOccupancyTarget down to floor: target == floor",
        mfi->getOccupancy() == floor);

  // Case 6: request above the structural ceiling -> clamped to the
  // ceiling. Nothing has lowered occupancy at shakedown time (we run
  // right after InitFunction's reset), so the ceiling is saved_occ.
  hierarchical_scheduler::SetOccupancyTarget(
      *mfi, mf, static_cast<int>(saved_occ) + 100);
  check("SetOccupancyTarget above ceiling: clamped to ceiling",
        mfi->getOccupancy() == saved_occ);

  // Restore.
  restore();
  check("MFI->Occupancy restored to saved value",
        mfi->getOccupancy() == saved_occ);
}

// ---- ScheduleGraph: sentinel accessors + instr-order replay ----

// Verifies the building blocks of the min-adjusted-length pass's
// buffer/re-measure cycle on a real region graph:
//   - GetEntryNode/GetExitNode bracket the input schedule's order;
//   - GetInstrOrder returns exactly the graph's real instructions;
//   - MakeConstructorForInstrOrder over the input's own instr order
//     reproduces the input constructor's length and peak pressure
//     exactly (same graph, same order -> same tracker results).
// Returns the input/replayed length so the caller can compare lenses
// across graphs of the same region built with different divisors.
int RunInstrOrderReplayShakedown(ScheduleGraph &graph,
                                 const char *label) {
  llvm::outs() << "  InstrOrderReplay shakedown (" << label << "):\n";
  const GCNSubtarget &st = graph.GetSubtarget();

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "    " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      report_fatal_error("InstrOrderReplay shakedown: failure");
    }
  };

  const ScheduleConstructor &input_sc = graph.GetInputScheduleConstructor();
  ArrayRef<const ScheduleNode *> input_order = input_sc.GetScheduleOrder();
  check("input order non-empty", !input_order.empty());
  check("entry sentinel is first in input order",
        input_order.front() == graph.GetEntryNode());
  check("exit sentinel is last in input order",
        input_order.back() == graph.GetExitNode());

  std::vector<MachineInstr *> instr_order = input_sc.GetInstrOrder();
  int real_instruction_count = 0;
  for (const ScheduleNode &node : graph.Nodes()) {
    if (node.IsRealInstruction()) {
      ++real_instruction_count;
    }
  }
  check("GetInstrOrder size == real instruction count",
        static_cast<int>(instr_order.size()) == real_instruction_count);

  ScheduleConstructor replay =
      graph.MakeConstructorForInstrOrder(instr_order);
  const int input_length = input_sc.GetLengthTracker().GetCurrentCycle();
  check("replay length == input length",
        replay.GetLengthTracker().GetCurrentCycle() == input_length);

  const GCNRegPressure &input_peak =
      input_sc.GetPressureTracker().GetPeakPressure();
  const GCNRegPressure &replay_peak =
      replay.GetPressureTracker().GetPeakPressure();
  const bool unified_vgpr = st.hasGFX90AInsts();
  check("replay peak VGPR == input peak VGPR",
        replay_peak.getVGPRNum(unified_vgpr) ==
            input_peak.getVGPRNum(unified_vgpr));
  check("replay peak SGPR == input peak SGPR",
        replay_peak.getSGPRNum() == input_peak.getSGPRNum());

  return input_length;
}

// Companion check for RunInstrOrderReplayShakedown when it has been run
// on the same region at two divisors: the same order over shrunken (or
// equal) edge weights can never get longer, so adjusted must be <= raw.
void CheckAdjustedLengthNotAboveRaw(int adjusted_length, int raw_length) {
  const bool ok = adjusted_length <= raw_length;
  llvm::outs() << "  InstrOrderReplay lens check: adjusted="
               << adjusted_length << " raw=" << raw_length
               << (ok ? "  PASS" : "  FAIL") << "\n";
  if (!ok) {
    report_fatal_error("InstrOrderReplay lens check: adjusted length "
                       "exceeds raw length");
  }
}

// A search can clone the graph to try a different order or extract a
// subgraph to schedule separately. Either operation must preserve the
// register reservations, even when they differ from misched.txt.
bool CheckInheritedRegisterModel(const ScheduleGraph &graph) {
  const auto &model = graph.GetRegisterOccupancyModel();
  auto clone = graph.Clone();
  DenseMap<const ScheduleNode *, ScheduleNode *> subgraph_to_parent;
  auto subset = ScheduleGraph::BuildFromNodeSubset(
      graph.GetTopoOrder().take_front(2), graph, subgraph_to_parent);
  bool pass = CheckYesNo("clone shares the original register model",
                         &clone->GetRegisterOccupancyModel() == &model, true);
  pass &= CheckYesNo("subgraph shares the parent register model",
                     &subset->GetRegisterOccupancyModel() == &model, true);
  return pass;
}

// A schedule that uses the full hardware allowance for each register
// file should exceed the graph's budgets by exactly the two buffers.
// Set the target and launch minimum equal so we can check both sets of
// helpers against the same counts.
bool CheckBufferedRegisterLimits(const ScheduleGraph &graph) {
  const GCNSubtarget &st = graph.GetSubtarget();
  const int waves = static_cast<int>(st.getMaxWavesPerEU());
  const auto &unbuffered = RegisterOccupancyModel::Get(st, {});
  const GCNRegPressure pressure(unbuffered.GetMaxVGPRs(waves),
                                unbuffered.GetMaxSGPRs(waves));
  GCNRegisterTracker tracker(graph);
  tracker.SetTargetOccupancyForTest(waves);
  tracker.SetOccupancyFloorForTest(waves);
  tracker.SetCurPressureForTest(pressure);
  tracker.SetMaxPressureForTest(pressure);

  bool pass = CheckYesNo(
      "target budgets reserve two VGPRs and four SGPRs",
      tracker.GetCurVGPRCountAboveTargetLimit() == 2 &&
          tracker.GetCurSGPRCountAboveTargetLimit() == 4,
      true);
  pass &= CheckYesNo(
      "spill checks use the same reservations at the same occupancy",
      tracker.IsCurInSpillRegime() && tracker.IsPeakVGPRInSpillRegime() &&
          tracker.IsPeakSGPRInSpillRegime() &&
          tracker.GetCurVGPRCountAboveSpillCap() == 2 &&
          tracker.GetCurSGPRCountAboveSpillCap() == 4 &&
          tracker.GetPeakVGPRCountAboveSpillCap() == 2,
      true);
  return pass;
}

// Every legal order in this six-node graph starts with the same instruction
// and ends with the same instruction. Give the first instruction a result
// that fills the VGPR allowance and release it at the last instruction.
// On gfx906 the measured peak is 24 VGPRs. The search and its reconstructed
// schedule must both score 26 VGPRs and 4 SGPRs, counting each buffer once.
bool CheckBufferedSearchScores(const ScheduleGraph &graph) {
  const GCNSubtarget &st = graph.GetSubtarget();
  const auto &unbuffered = RegisterOccupancyModel::Get(st, {});
  const int peak = unbuffered.GetMaxVGPRs(st.getMaxWavesPerEU());
  const GCNRegPressure total(peak + 2, 4);
  const int expected_occupancy = static_cast<int>(total.getOccupancy(st));
  const int expected_score = unbuffered.GetContinuousScore(total);

  auto check_search = [&](const ScoreRecipe &recipe, int expected) {
    PartitionDag dag(&graph, BfsDpSettings{recipe});
    dag.EnableTestModeForTest({peak, 0, 0, 0, 0, -peak});
    if (!dag.Build()) {
      return false;
    }
    const auto &tracker = dag.GetScheduleConstructor().GetPressureTracker();
    return dag.GetSink()->best_path_bottleneck.score == expected &&
           tracker.GetScalarScore(recipe) == expected &&
           static_cast<int>(tracker.GetPeakVGPRNum()) == peak &&
           tracker.GetPeakSGPRNum() == 0;
  };

  bool pass = CheckYesNo(
      "integer occupancy includes the buffers exactly once",
      check_search(score_recipes::kMaximizeRegisterOccupancy,
                   expected_occupancy),
      true);
  pass &= CheckYesNo(
      "continuous score includes the buffers exactly once",
      check_search(score_recipes::kMaximizeContinuousRegisterOccupancyScore,
                   expected_score),
      true);
  return pass;
}

void RunRegisterBufferShakedown(const MachineFunction &mf) {
  llvm::outs() << "  Explicit register buffers (2 VGPRs, 4 SGPRs):\n";
  const RegisterBufferConfig buffers{/*vgpr_buffer=*/2, /*sgpr_buffer=*/4};
  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf, &buffers);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();
  graph->PopulateInputScheduleConstructorByTopoOrder();

  bool pass = CheckInheritedRegisterModel(*graph);
  pass &= CheckBufferedRegisterLimits(*graph);
  pass &= CheckBufferedSearchScores(*graph);
  if (!pass) {
    report_fatal_error("Explicit register buffer checks failed");
  }
}

// ---- GCNRegisterTracker: effective occupancy + per-track helpers ----

// Set register counts just below, at and above the hardware limits. Use
// a synthetic graph with zero buffers so these boundaries stay fixed even
// when the scheduler reserves registers for the kernel being compiled.
void RunEffectiveAndTargetLimitHelpersShakedown(const MachineFunction &mf) {
  llvm::outs() << "  EffectiveAndTargetLimitHelpers shakedown:\n";

  auto graph = ScheduleGraph::BuildAreaTiebreakTestDAG(&mf);
  GCNRegisterTracker tr(*graph);
  const GCNSubtarget &st = graph->GetSubtarget();
  const unsigned sgpr_addressable =
      AMDGPU::IsaInfo::getAddressableNumSGPRs(&st);

  auto check = [&](const char *desc, bool ok) {
    llvm::outs() << "      " << desc << (ok ? "  PASS" : "  FAIL") << "\n";
    if (!ok) {
      tr.ClearTargetAndFloorOverridesForTest();
      report_fatal_error(
          "EffectiveAndTargetLimitHelpers shakedown: failure");
    }
  };

  // Run all the boundary checks for a given (target, floor) pair,
  // driven by the tracker's test overrides so we don't depend on the
  // test MF's actual occupancy or launch-attribute state.
  auto run_scenario = [&](unsigned target, unsigned floor) {
    tr.SetTargetOccupancyForTest(target);
    tr.SetOccupancyFloorForTest(floor);

    const unsigned vgpr_limit_at_target = st.getMaxNumVGPRs(target);
    const unsigned sgpr_limit_at_target =
        st.getMaxNumSGPRs(target, /*Addressable=*/true);
    const unsigned vgpr_limit_at_floor = st.getMaxNumVGPRs(floor);
    const unsigned sgpr_limit_at_floor =
        st.getMaxNumSGPRs(floor, /*Addressable=*/true);
    const bool sgpr_cliff_at_target =
        sgpr_limit_at_target < sgpr_addressable;
    const bool sgpr_cliff_at_floor =
        sgpr_limit_at_floor < sgpr_addressable;

    llvm::outs() << "    scenario target=" << target << " floor=" << floor
                 << " vgpr@target=" << vgpr_limit_at_target
                 << " sgpr@target=" << sgpr_limit_at_target
                 << " vgpr@floor=" << vgpr_limit_at_floor
                 << " sgpr_cliff_at_{target,floor}={"
                 << (sgpr_cliff_at_target ? "y" : "n") << ","
                 << (sgpr_cliff_at_floor ? "y" : "n") << "}\n";

    // -- VGPR cur-pressure target-limit boundary --

    // Well-below limit.
    {
      const unsigned vgpr = 4;
      tr.SetCurPressureForTest(GCNRegPressure(vgpr, /*sgpr32=*/0));
      check("VGPR well-below: IsAtOrBelow=true",
            tr.IsCurVGPRCountAtOrBelowTargetLimit());
      check("VGPR well-below: IsAbove=false",
            !tr.IsCurVGPRCountAboveTargetLimit());
      check("VGPR well-below: count_below = limit - cur",
            tr.GetCurVGPRCountBelowTargetLimit() ==
                (vgpr_limit_at_target - vgpr));
      check("VGPR well-below: count_above = 0",
            tr.GetCurVGPRCountAboveTargetLimit() == 0);
    }
    // At limit.
    {
      tr.SetCurPressureForTest(
          GCNRegPressure(vgpr_limit_at_target, /*sgpr32=*/0));
      check("VGPR at-limit: IsAtOrBelow=true",
            tr.IsCurVGPRCountAtOrBelowTargetLimit());
      check("VGPR at-limit: IsAbove=false",
            !tr.IsCurVGPRCountAboveTargetLimit());
      check("VGPR at-limit: count_below=0",
            tr.GetCurVGPRCountBelowTargetLimit() == 0);
      check("VGPR at-limit: count_above=0",
            tr.GetCurVGPRCountAboveTargetLimit() == 0);
    }
    // Above limit by 7.
    {
      const unsigned vgpr = vgpr_limit_at_target + 7;
      tr.SetCurPressureForTest(GCNRegPressure(vgpr, /*sgpr32=*/0));
      check("VGPR above-by-7: IsAtOrBelow=false",
            !tr.IsCurVGPRCountAtOrBelowTargetLimit());
      check("VGPR above-by-7: IsAbove=true",
            tr.IsCurVGPRCountAboveTargetLimit());
      check("VGPR above-by-7: count_below=0",
            tr.GetCurVGPRCountBelowTargetLimit() == 0);
      check("VGPR above-by-7: count_above=7",
            tr.GetCurVGPRCountAboveTargetLimit() == 7);
    }

    // -- SGPR cur-pressure target-limit boundary (only when a real
    //    SGPR cliff exists at this target) --

    if (sgpr_cliff_at_target) {
      // Well-below.
      {
        const unsigned sgpr = 4;
        tr.SetCurPressureForTest(
            GCNRegPressure(/*vgpr32=*/0, /*sgpr32=*/sgpr));
        check("SGPR well-below: IsAtOrBelow=true",
              tr.IsCurSGPRCountAtOrBelowTargetLimit());
        check("SGPR well-below: IsAbove=false",
              !tr.IsCurSGPRCountAboveTargetLimit());
        check("SGPR well-below: count_below = limit - cur",
              tr.GetCurSGPRCountBelowTargetLimit() ==
                  (sgpr_limit_at_target - sgpr));
        check("SGPR well-below: count_above = 0",
              tr.GetCurSGPRCountAboveTargetLimit() == 0);
      }
      // At limit.
      {
        tr.SetCurPressureForTest(GCNRegPressure(
            /*vgpr32=*/0, /*sgpr32=*/sgpr_limit_at_target));
        check("SGPR at-limit: IsAtOrBelow=true",
              tr.IsCurSGPRCountAtOrBelowTargetLimit());
        check("SGPR at-limit: IsAbove=false",
              !tr.IsCurSGPRCountAboveTargetLimit());
        check("SGPR at-limit: count_below=0",
              tr.GetCurSGPRCountBelowTargetLimit() == 0);
        check("SGPR at-limit: count_above=0",
              tr.GetCurSGPRCountAboveTargetLimit() == 0);
      }
      // Above limit by 5.
      {
        const unsigned sgpr = sgpr_limit_at_target + 5;
        tr.SetCurPressureForTest(
            GCNRegPressure(/*vgpr32=*/0, /*sgpr32=*/sgpr));
        check("SGPR above-by-5: IsAtOrBelow=false",
              !tr.IsCurSGPRCountAtOrBelowTargetLimit());
        check("SGPR above-by-5: IsAbove=true",
              tr.IsCurSGPRCountAboveTargetLimit());
        check("SGPR above-by-5: count_below=0",
              tr.GetCurSGPRCountBelowTargetLimit() == 0);
        check("SGPR above-by-5: count_above=5",
              tr.GetCurSGPRCountAboveTargetLimit() == 5);
      }
    } else {
      llvm::outs() << "      skipping SGPR target-limit tests "
                      "(no cliff at this target)\n";
    }

    // -- Cur-pressure spill predicates --

    // VGPR cur spill: cur_pressure_'s VGPR one above the floor's
    // VGPR cap. Test at any floor (floor=1 -> vgpr@floor=256, test
    // value is 257).
    {
      tr.SetCurPressureForTest(
          GCNRegPressure(vgpr_limit_at_floor + 1, /*sgpr32=*/0));
      check("VGPR cur spill: IsCurVGPRInSpillRegime=true",
            tr.IsCurVGPRInSpillRegime());
      check("VGPR cur spill: !IsCurSGPRInSpillRegime",
            !tr.IsCurSGPRInSpillRegime());
      check("VGPR cur spill: IsCurInSpillRegime=true",
            tr.IsCurInSpillRegime());
    }
    // SGPR cur spill: cur_pressure_'s SGPR one above the floor's
    // SGPR cap. Skip when there's no SGPR cliff at this floor.
    if (sgpr_cliff_at_floor) {
      tr.SetCurPressureForTest(
          GCNRegPressure(/*vgpr32=*/0, sgpr_limit_at_floor + 1));
      check("SGPR cur spill: IsCurSGPRInSpillRegime=true",
            tr.IsCurSGPRInSpillRegime());
      check("SGPR cur spill: !IsCurVGPRInSpillRegime",
            !tr.IsCurVGPRInSpillRegime());
      check("SGPR cur spill: IsCurInSpillRegime=true",
            tr.IsCurInSpillRegime());
    } else {
      llvm::outs() << "      skipping SGPR cur spill (no cliff at floor)\n";
    }

    // -- VGPR cur-pressure spill-cap count boundary --

    // Well-below the spill cap.
    {
      const unsigned vgpr = 4;
      tr.SetCurPressureForTest(GCNRegPressure(vgpr, /*sgpr32=*/0));
      check("VGPR well-below-cap: count_below = cap - cur",
            tr.GetCurVGPRCountBelowSpillCap() ==
                (vgpr_limit_at_floor - vgpr));
      check("VGPR well-below-cap: count_above = 0",
            tr.GetCurVGPRCountAboveSpillCap() == 0);
    }
    // At the spill cap.
    {
      tr.SetCurPressureForTest(
          GCNRegPressure(vgpr_limit_at_floor, /*sgpr32=*/0));
      check("VGPR at-cap: count_below = 0",
            tr.GetCurVGPRCountBelowSpillCap() == 0);
      check("VGPR at-cap: count_above = 0",
            tr.GetCurVGPRCountAboveSpillCap() == 0);
    }
    // Above the spill cap by 9.
    {
      const unsigned vgpr = vgpr_limit_at_floor + 9;
      tr.SetCurPressureForTest(GCNRegPressure(vgpr, /*sgpr32=*/0));
      check("VGPR above-cap-by-9: count_below = 0",
            tr.GetCurVGPRCountBelowSpillCap() == 0);
      check("VGPR above-cap-by-9: count_above = 9",
            tr.GetCurVGPRCountAboveSpillCap() == 9);
    }

    // -- SGPR cur-pressure spill-cap count boundary (only when a
    //    real SGPR cliff exists at this floor) --

    if (sgpr_cliff_at_floor) {
      // Well-below.
      {
        const unsigned sgpr = 4;
        tr.SetCurPressureForTest(
            GCNRegPressure(/*vgpr32=*/0, /*sgpr32=*/sgpr));
        check("SGPR well-below-cap: count_below = cap - cur",
              tr.GetCurSGPRCountBelowSpillCap() ==
                  (sgpr_limit_at_floor - sgpr));
        check("SGPR well-below-cap: count_above = 0",
              tr.GetCurSGPRCountAboveSpillCap() == 0);
      }
      // At cap.
      {
        tr.SetCurPressureForTest(GCNRegPressure(
            /*vgpr32=*/0, /*sgpr32=*/sgpr_limit_at_floor));
        check("SGPR at-cap: count_below = 0",
              tr.GetCurSGPRCountBelowSpillCap() == 0);
        check("SGPR at-cap: count_above = 0",
              tr.GetCurSGPRCountAboveSpillCap() == 0);
      }
      // Above cap by 6.
      {
        const unsigned sgpr = sgpr_limit_at_floor + 6;
        tr.SetCurPressureForTest(
            GCNRegPressure(/*vgpr32=*/0, /*sgpr32=*/sgpr));
        check("SGPR above-cap-by-6: count_below = 0",
              tr.GetCurSGPRCountBelowSpillCap() == 0);
        check("SGPR above-cap-by-6: count_above = 6",
              tr.GetCurSGPRCountAboveSpillCap() == 6);
      }
    } else {
      llvm::outs() << "      skipping SGPR spill-cap count boundary "
                      "(no cliff at floor)\n";
    }

    // -- Peak-pressure: GetLaunchFloorClampedRegisterOnlyOccupancy + spill predicates --

    // Healthy peak: max_pressure_ at target's VGPR limit
    // -> reg-only = target, effective = reg-only, no spill.
    {
      tr.SetMaxPressureForTest(
          GCNRegPressure(vgpr_limit_at_target, /*sgpr32=*/0));
      const unsigned reg_only = tr.GetRegisterOnlyOccupancy();
      const unsigned effective = tr.GetLaunchFloorClampedRegisterOnlyOccupancy();
      check("healthy peak: !IsPeakVGPRInSpillRegime",
            !tr.IsPeakVGPRInSpillRegime());
      check("healthy peak: !IsPeakSGPRInSpillRegime",
            !tr.IsPeakSGPRInSpillRegime());
      check("healthy peak: !IsPeakInSpillRegime",
            !tr.IsPeakInSpillRegime());
      check("healthy peak: reg_only >= floor && effective == reg_only",
            reg_only >= floor && effective == reg_only);
    }

    // VGPR peak spill: max_pressure_'s VGPR one above floor's cap.
    {
      tr.SetMaxPressureForTest(
          GCNRegPressure(vgpr_limit_at_floor + 1, /*sgpr32=*/0));
      check("VGPR peak spill: IsPeakVGPRInSpillRegime=true",
            tr.IsPeakVGPRInSpillRegime());
      check("VGPR peak spill: !IsPeakSGPRInSpillRegime",
            !tr.IsPeakSGPRInSpillRegime());
      check("VGPR peak spill: IsPeakInSpillRegime=true",
            tr.IsPeakInSpillRegime());
      check("VGPR peak spill: effective == floor",
            tr.GetLaunchFloorClampedRegisterOnlyOccupancy() == floor);
    }

    // SGPR peak spill: max_pressure_'s SGPR one above floor's cap.
    // Skip if no SGPR cliff at floor.
    if (sgpr_cliff_at_floor) {
      tr.SetMaxPressureForTest(
          GCNRegPressure(/*vgpr32=*/0, sgpr_limit_at_floor + 1));
      check("SGPR peak spill: IsPeakSGPRInSpillRegime=true",
            tr.IsPeakSGPRInSpillRegime());
      check("SGPR peak spill: !IsPeakVGPRInSpillRegime",
            !tr.IsPeakVGPRInSpillRegime());
      check("SGPR peak spill: IsPeakInSpillRegime=true",
            tr.IsPeakInSpillRegime());
    } else {
      llvm::outs() << "      skipping SGPR peak spill (no cliff at floor)\n";
    }
  };

  // Sweep three (target, floor) scenarios:
  //   target=10, floor=1 -> VGPR cliff at 24, SGPR cliff at 80,
  //                          VGPR spill at 257.
  //   target=8,  floor=4 -> VGPR cliff at 32, SGPR cliff at 100,
  //                          VGPR spill at 65.
  //   target=4,  floor=1 -> VGPR cliff at 64, no SGPR cliff at target,
  //                          VGPR spill at 257.
  run_scenario(10, 1);
  run_scenario(8, 4);
  run_scenario(4, 1);

  tr.ClearTargetAndFloorOverridesForTest();
}

// Checks how a region's time is shared between its occupancy searches
// (SearchDeadlines.h). The test picks the current time itself, so nothing here
// depends on how fast it runs.
void RunSearchDeadlinesShakedown() {
  llvm::outs() << "  RunSearchDeadlinesShakedown:\n";
  bool pass = true;
  auto check = [&](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL") << "\n";
    pass &= ok;
  };
  const SearchClock::time_point start;
  auto after_us = [&](int64_t us) {
    return start + std::chrono::microseconds(us);
  };

  // 300 instructions at 10 us each.
  OccupancyConfig config;
  check("no time per instruction -> no total time",
        config.GetRegionTimeUs(300) == std::nullopt);
  config.time_per_instr_us = 10;
  check("total time = time per instruction * instructions",
        config.GetRegionTimeUs(300) == std::optional<int64_t>(3000));

  {
    RegionStepDeadlines deadlines(3000, /*num_steps=*/3, start);
    const bool even = deadlines.Next() == after_us(1000) &&
                      deadlines.Next() == after_us(2000) &&
                      deadlines.Next() == after_us(3000);
    check("three steps' deadlines are evenly spaced", even);

    RegionStepDeadlines no_deadlines(std::nullopt, /*num_steps=*/1, start);
    check("no total time -> no deadline", no_deadlines.Next() == std::nullopt);
  }

  check("time left counts from now",
        GetTimeLeftUs(after_us(1000), after_us(200)) == 800);
  check("time left is never 0 or negative",
        GetTimeLeftUs(after_us(1000), after_us(1500)) == 1);

  // Subgraphs with 50, 25 and 25 instructions share the first 1000 us of 2000.
  {
    DecomposeTimeShares shares(after_us(2000), /*num_instructions=*/100, start);
    check("a subgraph with half of the instructions gets half of the time",
          shares.GetNextSubgraphTimeUs(50, start) == 500);

    // The first one only took 200 us. So the other two share 800 us, not 500.
    check("unused time goes to the next subgraphs",
          shares.GetNextSubgraphTimeUs(25, after_us(200)) == 400);

    // The second one took all of its time, which leaves 400 us.
    check("the last subgraph gets all of the subgraphs' time that's left",
          shares.GetNextSubgraphTimeUs(25, after_us(600)) == 400);

    // The last one took 100 us, so it was done after 700 us.
    check("the combining search gets everything that's left",
          shares.GetCombineTimeUs(after_us(700)) == 1300);
  }

  if (!pass) {
    report_fatal_error("SearchDeadlines check failed");
  }
}

// Unit-checks the per-instruction budget arithmetic in
// LengthConfig::EffectiveTimeout: full rate, the flat fallback
// when no per-instruction budget is set, and nullopt (unlimited) on a zero
// product rather than a 0 timeout. Pure config math, so no scheduling needed.
void RunEffectiveTimeoutShakedown() {
  llvm::outs() << "  RunEffectiveTimeoutShakedown:\n";
  auto check = [](StringRef desc, bool ok) {
    llvm::outs() << "    " << desc << ": " << (ok ? "PASS" : "FAIL") << "\n";
  };
  const std::optional<int64_t> flat = std::optional<int64_t>(9999);

  // Length: full rate always (not hierarchical, no halving); flat when unset.
  {
    LengthConfig len;
    check("len unset -> flat", len.EffectiveTimeout(100, flat) == flat);
    len.time_per_instr_us = 5;
    check("len 5*100 = 500",
          len.EffectiveTimeout(100, flat) == std::optional<int64_t>(500));
    check("len size 0 -> nullopt",
          len.EffectiveTimeout(0, flat) == std::nullopt);
  }
}

// One value a NumberValues test case expects.
struct ExpectedValue {
  unsigned reg;
  LaneBitmask lane;
  int writer_graph_local_id;
  int reader_count;
};

// The ids of the values one node should write and read.
struct ExpectedNodeValues {
  std::vector<int> values_written;
  std::vector<int> values_read;
};

// What a table should hold after NumberValues.
struct ExpectedNumbering {
  int register_lane_count = 0;
  std::vector<ExpectedValue> values;      // indexed by value id
  std::vector<ExpectedNodeValues> nodes;  // indexed by graph_local_id
};

// True if the table's value with this id is `expected`.
bool ValueMatches(const NodeRegInfoTable &table, int value_id,
                  const ExpectedValue &expected) {
  const RegisterValue &value = table.GetValue(value_id);
  const RegisterLane &register_lane =
      table.GetRegisterLane(value.register_lane_id);
  return register_lane.reg == expected.reg &&
         register_lane.lane == expected.lane &&
         value.writer_graph_local_id == expected.writer_graph_local_id &&
         value.reader_count == expected.reader_count;
}

// True if the table holds exactly what's in `expected`.
bool NumberingMatches(const NodeRegInfoTable &table,
                      const ExpectedNumbering &expected) {
  // The sizes.
  if (table.GetNumRegisterLanes() != expected.register_lane_count ||
      table.GetNumValues() != static_cast<int>(expected.values.size()) ||
      table.Size() != static_cast<int>(expected.nodes.size())) {
    return false;
  }

  // Each value.
  for (int value_id = 0; value_id < table.GetNumValues(); ++value_id) {
    if (!ValueMatches(table, value_id, expected.values[value_id])) {
      return false;
    }
  }

  // The values each node writes and reads.
  for (int graph_local_id = 0; graph_local_id < table.Size();
       ++graph_local_id) {
    const NodeRegInfo &info = table.GetForGraphLocalId(graph_local_id);
    const ExpectedNodeValues &expected_node = expected.nodes[graph_local_id];
    if (ArrayRef<int>(info.values_written) !=
            ArrayRef<int>(expected_node.values_written) ||
        ArrayRef<int>(info.values_read) !=
            ArrayRef<int>(expected_node.values_read)) {
      return false;
    }
  }
  return true;
}

// Numbers the table's values, with its nodes in graph_local_id order, and
// prints whether the result is `expected`. Returns true if it is.
bool CheckNumberValues(StringRef description, NodeRegInfoTable table,
                       const ExpectedNumbering &expected) {
  std::vector<int> order;
  for (int graph_local_id = 0; graph_local_id < table.Size();
       ++graph_local_id) {
    order.push_back(graph_local_id);
  }
  table.NumberValues(order);

  const bool pass = NumberingMatches(table, expected);
  llvm::outs() << "\t\t" << description << ": " << (pass ? "PASS" : "FAIL")
               << "\n";
  return pass;
}

// Tests NodeRegInfoTable::NumberValues on hand-filled tables. In each
// one, node 0 is the entry node, the last node is the exit node, and the
// rest are instructions. A node's new values are numbered from its lowest
// lane up.
void RunNumberValuesShakedown() {
  llvm::outs() << "\tRunNumberValuesShakedown:\n";

  // A 32-bit register has lanes 0 and 1. A 64-bit register also has lanes
  // 2 and 3.
  const unsigned reg = Register::index2VirtReg(0).id();
  const LaneBitmask lane0 = LaneBitmask::getLane(0);
  const LaneBitmask lane1 = LaneBitmask::getLane(1);
  const LaneBitmask lane2 = LaneBitmask::getLane(2);
  const LaneBitmask lane3 = LaneBitmask::getLane(3);
  const LaneBitmask low_32_bits = lane0 | lane1;
  const LaneBitmask high_32_bits = lane2 | lane3;

  bool pass = true;

  // The register is live-in, read by node 1, rewritten by node 2, and
  // live-out. Node 1 reads the entry node's values, and the exit node
  // reads node 2's.
  {
    NodeRegInfoTable table(4);
    table.AddDef(0, reg, low_32_bits);
    table.AddUse(1, reg, low_32_bits);
    table.AddDef(2, reg, low_32_bits);
    table.AddUse(3, reg, low_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 2;
    expected.values = {{reg, lane0, /*writer_graph_local_id=*/0,
                        /*reader_count=*/1},
                       {reg, lane1, 0, 1},
                       {reg, lane0, 2, 1},
                       {reg, lane1, 2, 1}};
    expected.nodes = {{/*values_written=*/{0, 1}, /*values_read=*/{}},
                      {{}, {0, 1}},
                      {{2, 3}, {}},
                      {{}, {2, 3}}};
    pass &= CheckNumberValues("loop register", table, expected);
  }

  // Node 1 is R = ADD 20, R. It reads the entry node's values, not its
  // own.
  {
    NodeRegInfoTable table(3);
    table.AddDef(0, reg, low_32_bits);
    table.AddUse(1, reg, low_32_bits);
    table.AddDef(1, reg, low_32_bits);
    table.AddUse(2, reg, low_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 2;
    expected.values = {{reg, lane0, /*writer_graph_local_id=*/0,
                        /*reader_count=*/1},
                       {reg, lane1, 0, 1},
                       {reg, lane0, 1, 1},
                       {reg, lane1, 1, 1}};
    expected.nodes = {{/*values_written=*/{0, 1}, /*values_read=*/{}},
                      {{2, 3}, {0, 1}},
                      {{}, {2, 3}}};
    pass &= CheckNumberValues("in-place update", table, expected);
  }

  // Nodes 1 and 2 each write half of a 64-bit register, and node 3 reads
  // all of it. Node 2 doesn't replace node 1's values.
  {
    NodeRegInfoTable table(5);
    table.AddDef(1, reg, low_32_bits);
    table.AddDef(2, reg, high_32_bits);
    table.AddUse(3, reg, low_32_bits | high_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 4;
    expected.values = {{reg, lane0, /*writer_graph_local_id=*/1,
                        /*reader_count=*/1},
                       {reg, lane1, 1, 1},
                       {reg, lane2, 2, 1},
                       {reg, lane3, 2, 1}};
    expected.nodes = {{/*values_written=*/{}, /*values_read=*/{}},
                      {{0, 1}, {}},
                      {{2, 3}, {}},
                      {{}, {0, 1, 2, 3}},
                      {{}, {}}};
    pass &= CheckNumberValues("64-bit register written in halves", table,
                              expected);
  }

  // Node 1's def is dead. It still writes values, but nothing reads them.
  {
    NodeRegInfoTable table(3);
    table.AddDeadDef(1, reg, low_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 2;
    expected.values = {{reg, lane0, /*writer_graph_local_id=*/1,
                        /*reader_count=*/0},
                       {reg, lane1, 1, 0}};
    expected.nodes = {{/*values_written=*/{}, /*values_read=*/{}},
                      {{0, 1}, {}},
                      {{}, {}}};
    pass &= CheckNumberValues("write nothing reads", table, expected);
  }

  // The register is live-in and live-out, and node 1 doesn't use it.
  {
    NodeRegInfoTable table(3);
    table.AddDef(0, reg, low_32_bits);
    table.AddUse(2, reg, low_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 2;
    expected.values = {{reg, lane0, /*writer_graph_local_id=*/0,
                        /*reader_count=*/1},
                       {reg, lane1, 0, 1}};
    expected.nodes = {{/*values_written=*/{0, 1}, /*values_read=*/{}},
                      {{}, {}},
                      {{}, {0, 1}}};
    pass &= CheckNumberValues("register that only passes through", table,
                              expected);
  }

  // Node 1 reads a register nothing has written. The read is skipped.
  {
    NodeRegInfoTable table(3);
    table.AddUse(1, reg, low_32_bits);

    ExpectedNumbering expected;
    expected.register_lane_count = 0;
    expected.values = {};
    expected.nodes = {{/*values_written=*/{}, /*values_read=*/{}},
                      {{}, {}},
                      {{}, {}}};
    pass &= CheckNumberValues("read of a register nothing has written", table,
                              expected);
  }

  if (!pass) {
    report_fatal_error("NumberValues checks failed");
  }
}

// Tests NodeRegInfoTable::CopyValuesFromParent on a hand-filled parent
// table. The parent's nodes are A, B, C and D, in that order, and the
// subgraph is {B, C}.
void RunCopyValuesFromParentShakedown() {
  llvm::outs() << "\tRunCopyValuesFromParentShakedown:\n";

  // Each node's graph_local_id in the parent.
  const int parent_a = 0;
  const int parent_b = 1;
  const int parent_c = 2;
  const int parent_d = 3;

  // Each node's graph_local_id in the subgraph. B's and C's are different
  // from their ids in the parent.
  const int subgraph_b = 0;
  const int subgraph_c = 1;
  const int subgraph_entry = 2;
  const int subgraph_exit = 3;

  // Each register is named for how it's used, and has one lane.
  auto vreg = [](unsigned i) { return Register::index2VirtReg(i).id(); };
  const unsigned live_in = vreg(0);                // A writes, B reads
  const unsigned pass_through = vreg(1);           // A writes, D reads
  const unsigned live_in_and_out = vreg(2);        // A writes, B and D read
  const unsigned written_twice = vreg(3);          // A writes, B reads, then
                                                   // C writes, D reads
  const unsigned internal = vreg(4);               // B writes, C reads
  const unsigned internal_and_live_out = vreg(5);  // B writes, C and D read
  const unsigned live_out = vreg(6);               // C writes, D reads
  const unsigned unread = vreg(7);                 // C writes, nothing reads
  const LaneBitmask lane = LaneBitmask::getLane(0);

  // The parent's table. NumberValues gives each def the value id shown.
  NodeRegInfoTable parent_table(4);
  parent_table.AddDef(parent_a, live_in, lane);          // value 0
  parent_table.AddDef(parent_a, pass_through, lane);     // value 1
  parent_table.AddDef(parent_a, live_in_and_out, lane);  // value 2
  parent_table.AddDef(parent_a, written_twice, lane);    // value 3

  parent_table.AddUse(parent_b, live_in, lane);
  parent_table.AddUse(parent_b, live_in_and_out, lane);
  parent_table.AddUse(parent_b, written_twice, lane);
  parent_table.AddDef(parent_b, internal, lane);               // value 4
  parent_table.AddDef(parent_b, internal_and_live_out, lane);  // value 5

  parent_table.AddUse(parent_c, internal, lane);
  parent_table.AddUse(parent_c, internal_and_live_out, lane);
  parent_table.AddDef(parent_c, live_out, lane);       // value 6
  parent_table.AddDef(parent_c, written_twice, lane);  // value 7
  parent_table.AddDeadDef(parent_c, unread, lane);     // value 8

  parent_table.AddUse(parent_d, pass_through, lane);
  parent_table.AddUse(parent_d, live_in_and_out, lane);
  parent_table.AddUse(parent_d, internal_and_live_out, lane);
  parent_table.AddUse(parent_d, live_out, lane);
  parent_table.AddUse(parent_d, written_twice, lane);
  parent_table.NumberValues({parent_a, parent_b, parent_c, parent_d});

  // The subgraph's table.
  DenseMap<int, int> parent_id_to_subgraph_id;
  parent_id_to_subgraph_id[parent_b] = subgraph_b;
  parent_id_to_subgraph_id[parent_c] = subgraph_c;
  NodeRegInfoTable subgraph_table(4);
  subgraph_table.CopyValuesFromParent(parent_table, parent_id_to_subgraph_id,
                                      subgraph_entry, subgraph_exit);

  // Each value's register, lane, writer and reader count. The entry node
  // writes B's live-in values. The exit node is a reader of the values D
  // reads, except the one that only passes through. That one has no writer
  // or readers here.
  ExpectedNumbering expected;
  expected.register_lane_count = 8;
  expected.values = {{live_in, lane, subgraph_entry, 1},
                     {pass_through, lane, -1, 0},
                     {live_in_and_out, lane, subgraph_entry, 2},
                     {written_twice, lane, subgraph_entry, 1},
                     {internal, lane, subgraph_b, 1},
                     {internal_and_live_out, lane, subgraph_b, 2},
                     {live_out, lane, subgraph_c, 1},
                     {written_twice, lane, subgraph_c, 1},
                     {unread, lane, subgraph_c, 0}};

  // The values each node writes, then the ones it reads: B, C, the entry
  // node, then the exit node.
  expected.nodes = {{{4, 5}, {0, 2, 3}},
                    {{6, 7, 8}, {4, 5}},
                    {{0, 2, 3}, {}},
                    {{}, {2, 5, 6, 7}}};

  const bool pass = NumberingMatches(subgraph_table, expected);
  llvm::outs() << "\t\tvalues of subgraph {B, C}: " << (pass ? "PASS" : "FAIL")
               << "\n";
  if (!pass) {
    report_fatal_error("CopyValuesFromParent check failed");
  }
}

// Runs the NodeRegInfoTable tests. They all use hand-filled tables.
void RunNodeRegInfoTableShakedowns() {
  RunNumberValuesShakedown();
  RunCopyValuesFromParentShakedown();
}

// Checks the graph that occupancy.formation.cut_cost=registers cuts. Each value
// should count once, by its size, however many instructions read it.
//
// The region is BuildLoadTierTestDAG, with these values:
//   - live_in, a live-in VGPR that L1 and L2 read. They should share one extra
//     node, which stands for whichever reads it last.
//   - pair, a 64-bit VGPR value from L1 to L3. One edge, twice as heavy as for
//     a 32-bit value.
//   - scalar, an SGPR from X to U. Much lighter than a VGPR.
//   - live_out, a VGPR that L4 writes. S reads it and it's live-out, so its
//     last reader is the exit, not S.
//   - through, a VGPR that's both live-in and live-out. It's live across every
//     cut, so it should get no edge.
//
// Comparing every edge also catches a missing dependency, which could let dagP
// cut the region into parts that depend on each other.
void RunRegisterCutGraphShakedown(MachineFunction &mf) {
  llvm::outs() << "\tRunRegisterCutGraphShakedown:\n";
  auto graph = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();

  auto id = [&](StringRef name) {
    return graph->GetNodeByDebugName(name).GetGraphLocalId();
  };
  MachineRegisterInfo &registers = mf.getRegInfo();
  auto make_register = [&](const TargetRegisterClass &reg_class) {
    return registers.createVirtualRegister(&reg_class).id();
  };
  const unsigned live_in = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned pair = make_register(AMDGPU::VReg_64RegClass);
  const unsigned scalar = make_register(AMDGPU::SReg_32RegClass);
  const unsigned live_out = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned through = make_register(AMDGPU::VGPR_32RegClass);

  // A 32-bit register has two lanes, and a 64-bit one has four.
  const LaneBitmask lanes_32(0x3);
  const LaneBitmask lanes_64(0xF);

  NodeRegInfoTable table(graph->GetNumGraphLocalIds());
  table.AddDef(id("N"), live_in, lanes_32);
  table.AddUse(id("L1"), live_in, lanes_32);
  table.AddUse(id("L2"), live_in, lanes_32);
  table.AddDef(id("L1"), pair, lanes_64);
  table.AddUse(id("L3"), pair, lanes_64);
  table.AddDef(id("X"), scalar, lanes_32);
  table.AddUse(id("U"), scalar, lanes_32);
  table.AddDef(id("L4"), live_out, lanes_32);
  table.AddUse(id("S"), live_out, lanes_32);
  table.AddUse(id("E"), live_out, lanes_32);
  table.AddDef(id("N"), through, lanes_32);
  table.AddUse(id("E"), through, lanes_32);

  std::vector<int> order;
  for (const ScheduleNode *node : graph->GetTopoOrder()) {
    order.push_back(node->GetGraphLocalId());
  }
  table.NumberValues(order);
  graph->SetNodeRegInfoTable(std::move(table));

  // The first id that no node of the region has.
  const int last_use = graph->GetNumGraphLocalIds();
  const std::map<std::pair<int, int>, int> expected = {
      // live_in: 1000 for a VGPR.
      {{id("N"), last_use}, 1000},
      {{id("L1"), last_use}, 1},
      {{id("L2"), last_use}, 1},
      // pair: 2 * 1000, plus 1 for the dependency itself.
      {{id("L1"), id("L3")}, 2001},
      // scalar: 320 for an SGPR, plus 1 for the dependency itself.
      {{id("X"), id("U")}, 321},
      // live_out.
      {{id("L4"), id("E")}, 1000},
      {{id("L4"), id("S")}, 1},
      // Dependencies without a value.
      {{id("L2"), id("B")}, 1},
      {{id("L3"), id("B")}, 1},
      {{id("B"), id("L4")}, 1},
      // The first instructions come after the entry, and the last ones before
      // the exit.
      {{id("N"), id("L1")}, 1},
      {{id("N"), id("L2")}, 1},
      {{id("N"), id("X")}, 1},
      {{id("S"), id("E")}, 1},
      {{id("U"), id("E")}, 1},
  };

  const CutGraph cut_graph = BuildRegisterCutGraph(*graph);
  const bool pass = cut_graph.edge_to_weight == expected;
  llvm::outs() << "\t\teach value counts once, by its size: "
               << (pass ? "PASS" : "FAIL") << "\n";
  if (!pass) {
    for (const auto &[edge, weight] : cut_graph.edge_to_weight) {
      llvm::outs() << "\t\t\t" << edge.first << " -> " << edge.second << ": "
                   << weight << "\n";
    }
    report_fatal_error("BuildRegisterCutGraph check failed");
  }
}

// Checks that the peephole repairs an order that uses too many registers, and
// that the result respects every dependency.
//
// In the test graph, A comes first and F last. B has to come before D, and C
// before E. B writes a register that only D reads, and C one that only E reads.
// Each register takes 32 VGPRs:
//
//   A B C D E F (the input order): both are live between C and D: 64 VGPRs.
//   A B D C E F: only one at a time is live: 32 VGPRs.
//
// 64 VGPRs allow 4 waves and 32 allow 8. The test sets the occupancy target to
// 5, so the peephole should find an order like the second one, and stop because
// it meets the target.
void RunPeepholeShakedown(MachineFunction &mf, const LiveIntervals &lis) {
  llvm::outs() << "\tRunPeepholeShakedown:\n";

  // The peephole counts the region's real instructions, so B, C, D and E need
  // one each. Any will do, because the test sets the registers itself below.
  // The instructions aren't put in a block, so the program doesn't change.
  const TargetInstrInfo &tii = *mf.getSubtarget().getInstrInfo();
  std::vector<SUnit> instructions;
  for (int i = 0; i < 4; ++i) {
    MachineInstr *nop =
        BuildMI(mf, DebugLoc(), tii.get(AMDGPU::S_NOP)).addImm(0);
    instructions.emplace_back(nop, i);
  }
  auto graph = ScheduleGraph::BuildPressureHistoryPruneTestDAG(
      &mf, /*buffers=*/nullptr, instructions);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  auto id = [&](StringRef name) {
    return graph->GetNodeByDebugName(name).GetGraphLocalId();
  };
  auto make_register = [&] {
    return mf.getRegInfo()
        .createVirtualRegister(&AMDGPU::VReg_1024RegClass)
        .id();
  };
  const unsigned from_b_to_d = make_register();
  const unsigned from_c_to_e = make_register();
  const LaneBitmask all_lanes = LaneBitmask::getAll();  // Two for each VGPR.

  NodeRegInfoTable table(graph->GetNumGraphLocalIds());
  table.AddDef(id("B"), from_b_to_d, all_lanes);
  table.AddUse(id("D"), from_b_to_d, all_lanes);
  table.AddDef(id("C"), from_c_to_e, all_lanes);
  table.AddUse(id("E"), from_c_to_e, all_lanes);
  table.NumberValues({id("A"), id("B"), id("C"), id("D"), id("E"), id("F")});
  graph->SetNodeRegInfoTable(std::move(table));
  graph->PopulateInputScheduleConstructorByTopoOrder();

  // Set the target, so that it doesn't depend on the compiled function.
  SIMachineFunctionInfo &function_info = *mf.getInfo<SIMachineFunctionInfo>();
  const int old_target = static_cast<int>(function_info.getOccupancy());
  SetOccupancyTarget(function_info, mf, 5);

  // The time limits are far more than it needs.
  const SearchResult result =
      RunPeephole(*graph, lis, /*time_per_instr_us=*/1000000,
                  SearchClock::now() + std::chrono::seconds(10));
  SetOccupancyTarget(function_info, mf, old_target);
  const ArrayRef<const ScheduleNode *> order =
      result.schedule->GetScheduleOrder();

  bool legal = static_cast<int>(order.size()) == graph->Size();
  for (const ScheduleNode *node : order) {
    for (const ScheduleEdge &edge : node->Predecessors()) {
      legal &= llvm::find(order, edge.node_) < llvm::find(order, node);
    }
  }
  bool pass = CheckYesNo(
      "The input order uses 64 VGPRs",
      graph->GetInputScheduleConstructor().GetPressureTracker()
              .GetPeakVGPRNum() == 64,
      true);
  pass &= CheckYesNo(
      "The peephole's order uses 32 VGPRs",
      result.schedule->GetPressureTracker().GetPeakVGPRNum() == 32, true);
  pass &= CheckYesNo("The peephole's order respects every dependency", legal,
                     true);
  pass &= CheckYesNo("The peephole stops at the occupancy target",
                     result.termination_cause ==
                         SearchTerminationCause::kPolicySatisfied,
                     true);
  if (!pass) {
    report_fatal_error("Peephole check failed");
  }

  for (const SUnit &instruction : instructions) {
    mf.deleteMachineInstr(instruction.getInstr());
  }
}

// Checks that ScheduleGraph::BuildFromOrderWindow counts every register that's
// live in the window. If it missed some, the window would seem to need fewer
// registers than it does, and the search could stop too early.
//
// The test takes one order of BuildLoadTierTestDAG, builds the graph of every
// possible window, and goes through the window's nodes in order. At each node,
// the register use should be the same as in the whole region. The register
// lists of the window's entry and exit nodes, which the ILP tracker uses,
// should hold the same registers as their values.
//
// The values cover the ways a value can be live around a window:
//   - through: live-in and live-out, and no instruction uses it. Every window
//     has to count it.
//   - early: live-in, and only the first instruction reads it. Later windows
//     shouldn't count it.
//   - shared: two instructions read it, so a window can hold one or both.
//   - rewritten: live-in, then written again by L3. The two values share a
//     register, and a window can hold either one.
//   - pair and scalar: a 64-bit VGPR and an SGPR that start and end inside the
//     region.
//   - live_out: written inside the region, and live until its end.
void RunOrderWindowShakedown(MachineFunction &mf) {
  llvm::outs() << "\tRunOrderWindowShakedown:\n";
  auto graph = ScheduleGraph::BuildLoadTierTestDAG(&mf);
  graph->ValidateAndComputeTopologicalOrder();
  graph->ComputeCriticalPaths();

  auto id = [&](StringRef name) {
    return graph->GetNodeByDebugName(name).GetGraphLocalId();
  };
  MachineRegisterInfo &registers = mf.getRegInfo();
  auto make_register = [&](const TargetRegisterClass &reg_class) {
    return registers.createVirtualRegister(&reg_class).id();
  };
  const unsigned through = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned early = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned shared = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned rewritten = make_register(AMDGPU::VGPR_32RegClass);
  const unsigned pair = make_register(AMDGPU::VReg_64RegClass);
  const unsigned scalar = make_register(AMDGPU::SReg_32RegClass);
  const unsigned live_out = make_register(AMDGPU::VGPR_32RegClass);

  // A 32-bit register has two lanes, and a 64-bit one has four.
  const LaneBitmask lanes_32(0x3);
  const LaneBitmask lanes_64(0xF);

  NodeRegInfoTable table(graph->GetNumGraphLocalIds());
  table.AddDef(id("N"), through, lanes_32);
  table.AddUse(id("E"), through, lanes_32);
  table.AddDef(id("N"), early, lanes_32);
  table.AddUse(id("L1"), early, lanes_32);
  table.AddDef(id("N"), shared, lanes_32);
  table.AddUse(id("L2"), shared, lanes_32);
  table.AddUse(id("L4"), shared, lanes_32);
  table.AddDef(id("N"), rewritten, lanes_32);
  table.AddUse(id("L1"), rewritten, lanes_32);
  table.AddDef(id("L3"), rewritten, lanes_32);
  table.AddUse(id("S"), rewritten, lanes_32);
  table.AddDef(id("L1"), pair, lanes_64);
  table.AddUse(id("L3"), pair, lanes_64);
  table.AddDef(id("X"), scalar, lanes_32);
  table.AddUse(id("U"), scalar, lanes_32);
  table.AddDef(id("L4"), live_out, lanes_32);
  table.AddUse(id("E"), live_out, lanes_32);

  // Values are numbered in the region's order, and that order is the one the
  // windows are cut from.
  std::vector<const ScheduleNode *> order;
  std::vector<int> order_ids;
  for (StringRef name :
       {"N", "L1", "X", "L2", "L3", "B", "U", "L4", "S", "E"}) {
    const ScheduleNode &node = graph->GetNodeByDebugName(name);
    order.push_back(&node);
    order_ids.push_back(node.GetGraphLocalId());
  }
  table.NumberValues(order_ids);
  graph->SetNodeRegInfoTable(std::move(table));

  // The register use at each position of the region's order.
  std::vector<GCNRegPressure> region_pressure;
  GCNRegisterTracker region_tracker(*graph);
  for (const ScheduleNode *node : order) {
    region_pressure.push_back(region_tracker.Schedule(node));
  }

  // Each register in a node's list, or that holds one of the given values, with
  // its lanes.
  using RegisterToLanes = std::map<unsigned, LaneBitmask::Type>;
  auto registers_in_list = [](ArrayRef<RegMask> list) {
    RegisterToLanes result;
    for (const RegMask &entry : list) {
      result[entry.reg] |= entry.mask.getAsInteger();
    }
    return result;
  };
  auto registers_of_values = [](const NodeRegInfoTable &window_table,
                                ArrayRef<int> value_ids) {
    RegisterToLanes result;
    for (int value_id : value_ids) {
      const RegisterLane &lane = window_table.GetRegisterLane(
          window_table.GetValue(value_id).register_lane_id);
      result[lane.reg] |= lane.lane.getAsInteger();
    }
    return result;
  };

  bool same_nodes = true;
  bool same_pressure = true;
  bool same_registers = true;
  const int exit_position = static_cast<int>(order.size()) - 1;
  for (int begin = 1; begin < exit_position; ++begin) {
    for (int end = begin + 1; end <= exit_position; ++end) {
      DenseMap<const ScheduleNode *, ScheduleNode *> window_node_to_region_node;
      const auto window = ScheduleGraph::BuildFromOrderWindow(
          *graph, order, begin, end, window_node_to_region_node);

      // The window's own entry and exit nodes come first and last.
      const ArrayRef<const ScheduleNode *> window_order =
          window->GetInputScheduleConstructor().GetScheduleOrder();
      same_nodes &= static_cast<int>(window_order.size()) == end - begin + 2;

      const NodeRegInfoTable &window_table = window->GetNodeRegInfoTable();
      const NodeRegInfo &entry_info =
          window_table.GetForNode(window->GetEntryNode());
      const NodeRegInfo &exit_info =
          window_table.GetForNode(window->GetExitNode());
      same_registers &=
          registers_in_list(entry_info.defs) ==
              registers_of_values(window_table, entry_info.values_written) &&
          registers_in_list(exit_info.uses) ==
              registers_of_values(window_table, exit_info.values_read);

      GCNRegisterTracker window_tracker(*window);
      window_tracker.Schedule(window_order.front());
      int position = begin;
      for (const ScheduleNode *node : window_order.drop_front().drop_back()) {
        const GCNRegPressure pressure = window_tracker.Schedule(node);
        same_nodes &=
            window_node_to_region_node.lookup(node) == order[position];
        same_pressure &= pressure == region_pressure[position];
        ++position;
      }
    }
  }

  llvm::outs() << "\t\twindows have the region's nodes, in order: "
               << (same_nodes ? "PASS" : "FAIL") << "\n"
               << "\t\tregister use in windows matches the region's: "
               << (same_pressure ? "PASS" : "FAIL") << "\n"
               << "\t\tentry and exit lists match their values: "
               << (same_registers ? "PASS" : "FAIL") << "\n";
  if (!same_nodes || !same_pressure || !same_registers) {
    report_fatal_error("BuildFromOrderWindow check failed");
  }
}

} // namespace

// The only class-member shakedown entry point. All the per-shakedown
// helpers live in the anonymous namespace above. Orchestrates the
// standalone shakedowns and the per-region batch.
// See header. Divisor 4 stands in for "some adjusted lens" — any
// value > 1 exercises the scaled-edge path.
void ScheduleDAGHierarchicalScheduler::RunInstrOrderReplayShakedowns() {
  if (regions_.empty()) {
    return;
  }

  int raw_length = 0;
  int adjusted_length = 0;
  WithRegionGraph(regions_.front(), /*latency_divisor=*/1,
                  [&](ScheduleGraph &graph) {
    raw_length = RunInstrOrderReplayShakedown(graph, "divisor=1");
  });
  WithRegionGraph(regions_.front(), /*latency_divisor=*/4,
                  [&](ScheduleGraph &graph) {
    adjusted_length = RunInstrOrderReplayShakedown(graph, "divisor=4");
  });
  CheckAdjustedLengthNotAboveRaw(adjusted_length, raw_length);
}

void ScheduleDAGHierarchicalScheduler::RunMemoryGraphShakedowns() {
  RunClassifyMemOpUnitTests(MF);
  RunMemoryGraphBuildUnitTests();
  RunMemoryGraphIdealUnitTests();
  RunMemoryTierUnitTests(MF);
  RunRegisterCutGraphShakedown(MF);
  RunOrderWindowShakedown(MF);
  RunPeepholeShakedown(MF, *LIS);
  RunTierPressureShakedown(MF);
  RunWaitQueueUnitTests();
  RunMemoryGraphWalkUnitTests();

  llvm::outs() << "\tMemoryGraph on real regions:\n";
  bool pass = true;
  for (auto &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      pass &= CheckMemoryGraphOnRegion(graph);
      pass &= CheckClonedRegionPressure(graph);
      pass &= CheckTierPressureOnRegion(graph);
    });
  }
  if (!pass) {
    report_fatal_error("MemoryGraph checks on real regions failed");
  }

  // Each region gets a fresh graph, so the tier edges added here stay in it
  // and nothing is applied to the function.
  llvm::outs() << "\tEnforceIdealMemoryTiers on real regions:\n";
  bool tiers_pass = true;
  for (auto &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      tiers_pass &= CheckEnforceIdealMemoryTiersOnRegion(
          graph, /*load_types=*/nullptr);
    });
  }
  llvm::outs() << "\tVector and FLAT tiers on real regions:\n";
  const LoadTypes load_types;
  for (auto &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      tiers_pass &= CheckEnforceIdealMemoryTiersOnRegion(graph, &load_types);
    });
  }
  if (!tiers_pass) {
    report_fatal_error("EnforceIdealMemoryTiers checks on real regions failed");
  }
}

void ScheduleDAGHierarchicalScheduler::RunAllShakedowns() {
  llvm::outs() << "RunAllShakedowns:\n";
  RunSearchDeadlinesShakedown();
  RunEffectiveTimeoutShakedown();
  RunNodeRegInfoTableShakedowns();

  const GCNSubtarget &st =
      static_cast<const GCNSubtarget &>(MF.getSubtarget());
  RunContinuousScoreBandSweepShakedown(st);
  RunRegisterBufferShakedown(MF);
  RunMemoryGraphShakedowns();
  RunTestDAGShakedown(MF);
  RunScheduleGraphCloneShakedown(MF);
  RunInsertSubgraphProxiesShakedown();
  RunSubgraphContiguityShakedown(MF);
  RunBuildFromNodeSubsetShakedown(MF);
  RunScheduleSubgraphShakedown(MF);
  RunAddSubgraphOrderEdgesShakedown(MF);
  RunInterleavedSubgraphShakedown(MF);
  RunDecomposeAndScheduleShakedown(MF);
  RunBfsDpInputScoreShakedown(MF, *LIS);
  RunDecomposeAndScheduleFactoryShakedown(MF, *LIS);
  RunLengthLowerBoundShakedown(MF);
  RunIssueCyclesShakedown(MF);
  RunScheduledSetTrackerShakedown(MF);
  RunParetoHistoryTrackerShakedown(MF);
  RunPressureHistoryTrackerShakedown(MF);
  RunLengthHistoryDfsComparisonShakedown(MF, *LIS);
  RunFinishedOrderCheckShakedown(MF, *LIS);
  RunPressureHistoryDfsComparisonShakedown(MF, *LIS);
  RunOccupancyPastTargetShakedown(MF, *LIS);
  RunBfsDpVsDfsShakedown(MF, *LIS);
  RunDfsAreaTiebreakShakedown(MF, *LIS);
  RunAllSubgraphFormationShakedowns();
  RunScoreShakedown();
  RunOnlyWorsensOverCompletionShakedown();
  RunRecipeBoundSafePrefixShakedown();
  RunPressureHistoryRoutingAndSoundnessShakedown();
  RunScoreLeadingSlotsCompareShakedown();
  RunCompletionCannotImproveUponShakedown(MF);
  RunDfsMinimizeLengthBoundedSpillSignalsPolicyShakedown(MF);
  RunDfsMaximizeIntegerOccupancyRefineSpillAreaPolicyShakedown(MF);
  RunOccupancyTargetUtilShakedown(MF);
  RunVGPRSpillAreaAccumulatorShakedown(MF);
  RunVGPRSpillAreaScoreDispatchShakedown(MF);
  RunVGPRSpillPeakAccessorShakedown(MF);
  RunVGPRSpillPeakScoreDispatchShakedown(MF);

  for (auto &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      llvm::outs() << "  Region: " << region.GetNumInstrs()
                   << " instrs, graph: " << graph.Size()
                   << " nodes (" << graph.NumSchedulingUnits()
                   << " scheduling units)"
                   << ", topo order size: " << graph.GetTopoOrder().size()
                   << "\n";

      // Run detailed shakedowns on the first region only.
      if (&region == &regions_.front()) {
        RunRegionShakedowns(graph, *LIS, EntrySU, ExitSU);
      }
    });
  }

  // FormSubgraphs smoke test on the first region's graph. Runs in
  // its own WithRegionGraph block so it gets a clean (no-proxy)
  // ScheduleGraph — RunRegionShakedowns above operates on the
  // unmutated graph it was originally written against, and we
  // don't want FormSubgraphs to mutate that out from under it.
  if (!regions_.empty()) {
    WithRegionGraph(regions_.front(), [&](ScheduleGraph &graph) {
      RunFormSubgraphsRealRegionSmokeTest(graph);
    });
  }

  RunInstrOrderReplayShakedowns();
}
