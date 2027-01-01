//===- WholeKernelScheduleSearch.cpp - Whole-kernel scheduling -----------===//

#include "ScheduleDAGHierarchicalScheduler.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "AllocationCheck.h"
#include "FinishedOrderCheck.h"
#include "GCNRegisterTracker.h"
#include "HierarchicalConfig.h"
#include "MemoryGraph.h"
#include "OccupancyTargetUtil.h"
#include "RegionInfo.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "ScheduleTiming.h"
#include "SearchResult.h"
#include "SubgraphDagDump.h"
#include "TierPressure.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineBlockFrequencyInfo.h"
#include "llvm/CodeGen/MachineBranchProbabilityInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "llvm/MC/MCSchedule.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/Format.h"
#include "llvm/Support/raw_ostream.h"

namespace llvm {
namespace hierarchical_scheduler {

// Returns true if `trial_order` meets the kernel's occupancy target and
// none of its three spill estimates exceeds the corresponding value for
// `baseline_order`, the order we already had.
static bool MeetsOccupancyAndSpillLimits(
    const ScheduleConstructor &trial_order,
    const ScheduleConstructor &baseline_order) {
  // The occupancy check uses the larger of the number of waves that fit
  // in registers and the minimum required by the launch bounds. It can
  // therefore pass even when reaching that minimum requires spilling.
  const bool meets_occupancy_target =
      trial_order
          .LaunchFloorClampedRegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
  if (!meets_occupancy_target) {
    return false;
  }

  const auto &trial_pressure = trial_order.GetPressureTracker();
  const auto &baseline_pressure = baseline_order.GetPressureTracker();

  // A higher VGPR peak is fine as long as it fits the budget for the
  // launch minimum. Above that budget, reject any increase over baseline.
  if (trial_pressure.IsPeakVGPRInSpillRegime() &&
      trial_pressure.GetPeakVGPRNum() > baseline_pressure.GetPeakVGPRNum()) {
    return false;
  }

  // Apply the same rule to SGPRs using their own register budget.
  if (trial_pressure.IsPeakSGPRInSpillRegime() &&
      trial_pressure.GetPeakSGPRNum() > baseline_pressure.GetPeakSGPRNum()) {
    return false;
  }

  // Even at the same peak, more instructions can leave VGPRs over budget.
  // VGPR spill area sums the excess VGPR count after each scheduling step.
  if (trial_pressure.GetVGPRSpillArea() >
      baseline_pressure.GetVGPRSpillArea()) {
    return false;
  }
  return true;
}

namespace {

// Keep the graph's input order so we can use it to break ties.
SmallVector<const ScheduleNode *, 16> GetSelectedLoadsInTier(
    const ScheduleGraph &graph, const ScheduleTiers &tiers, int tier) {
  const auto &members = tiers.graph_local_ids_by_tier[tier];
  SmallVector<const ScheduleNode *, 16> loads;
  const auto &input = graph.GetInputScheduleConstructor();

  for (const ScheduleNode *node : input.GetScheduleOrder()) {
    const int id = node->GetGraphLocalId();
    if (tiers.roles_by_graph_local_id[id].is_selected_load &&
        llvm::is_contained(members, id)) {
      loads.push_back(node);
    }
  }

  return loads;
}

struct LoadToBump {
  const ScheduleNode *load;
  int input_position;
};

// Given the selected loads in one tier, return the candidates for moving
// to the next tier. Preserve each load's position in the input list so
// the ranking step can break ties.
SmallVector<LoadToBump, 16> FilterLoadsToBump(
    const ScheduleGraph &graph, ArrayRef<const ScheduleNode *> loads) {
  SmallVector<LoadToBump, 16> eligible;

  for (auto [position, load] : llvm::enumerate(loads)) {
    // A split must leave at least one selected load in the original tier.
    //
    // Suppose A and B are the only two loads in the tier. An ordering
    // dependency requires A to issue before B, but B doesn't use A's result,
    // so they can share a tier. Moving A would force B to move with it.
    // Moving B leaves A behind, so only B passes this check.
    const bool leaves_load_behind =
        llvm::any_of(loads, [&](const ScheduleNode *other) {
          return other != load && !graph.IsReachableInDag(load, other);
        });
    if (leaves_load_behind) {
      eligible.push_back({load, static_cast<int>(position)});
    }
  }

  return eligible;
}

struct TierRelaxationCandidate {
  LoadToBump move;
  ScheduleTiers tiers;
  int critical_path_to_exit;
};

// Try each move from the same assignment. Keep the resulting tiers
// so the search can apply a split without repeating the move.
TierRelaxationCandidate BuildTierRelaxationCandidate(
    const ScheduleGraph &graph, const MemoryGraph &memory_graph,
    const ScheduleTiers &tiers, const LoadToBump &move) {
  TierRelaxationCandidate candidate;
  candidate.move = move;
  candidate.tiers = memory_graph.BumpLoadToNextTier(tiers, *move.load);
  candidate.critical_path_to_exit = graph.GetCriticalPathFromExit(move.load);
  return candidate;
}

// Prefer fewer tiers containing selected loads. If the counts tie, delay
// the load with the shorter critical path to the exit. Break remaining
// ties by delaying the load that came later in the graph's input order.
bool IsBetterTierRelaxationCandidate(const TierRelaxationCandidate &a,
                                     const TierRelaxationCandidate &b) {
  if (a.tiers.GetNumLoadTiers() != b.tiers.GetNumLoadTiers()) {
    return a.tiers.GetNumLoadTiers() < b.tiers.GetNumLoadTiers();
  }
  if (a.critical_path_to_exit != b.critical_path_to_exit) {
    return a.critical_path_to_exit < b.critical_path_to_exit;
  }
  return a.move.input_position > b.move.input_position;
}

// Split a group of loads to trade some memory overlap for lower register
// pressure. Each candidate moves one load and any dependents that must
// follow it. Return the best split, or std::nullopt if no load can move
// while leaving another selected load in the original tier.
std::optional<TierRelaxationCandidate> TryRelaxLoadTier(
    const ScheduleGraph &graph, const MemoryGraph &memory_graph,
    const ScheduleTiers &tiers, int tier_to_relax) {
  const auto loads = GetSelectedLoadsInTier(graph, tiers, tier_to_relax);
  const auto eligible = FilterLoadsToBump(graph, loads);

  std::optional<TierRelaxationCandidate> best_candidate;
  for (const LoadToBump &move : eligible) {
    TierRelaxationCandidate candidate =
        BuildTierRelaxationCandidate(graph, memory_graph, tiers, move);
    if (!best_candidate ||
        IsBetterTierRelaxationCandidate(candidate, *best_candidate)) {
      best_candidate = std::move(candidate);
    }
  }

  return best_candidate;
}

// Choose the next load to delay when `order` obeys `tiers` but needs too many
// registers. Find where `order` first exceeds the register budget for
// `occupancy_target`, then split the tier of the last selected load issued by
// that point. Before any selected load issues, we are still in tier 0, so split
// that one. Return std::nullopt if no load can move.
//
// `order` can belong to a clone of `graph`. Both use the same graph-local IDs.
std::optional<TierRelaxationCandidate> FindNextTierRelaxation(
    const ScheduleGraph &graph, const MemoryGraph &memory_graph,
    const ScheduleTiers &tiers, const ScheduleConstructor &order,
    int occupancy_target) {
  const ScheduleTierPressures pressures =
      ComputeTierPressures(order, tiers, occupancy_target);
  if (!pressures.FindFirstViolatingTier()) {
    // The order fits the register budgets, so no tier needs splitting. It
    // can still fail the caller's spill limits or its AllocationCheck.
    return std::nullopt;
  }

  // The last selected load identifies the tier to split. For example,
  // if the first add in tier 1 exceeds the budget and all the loads
  // are in tier 0, consider moving any of the loads in tier 0.
  //
  // Pressure can also exceed the budget before the first selected load
  // issues, for example if an order computes many load addresses first.
  // Tier 0 always contains a selected load, and delaying one lets the
  // instructions that compute its address move later too.
  const auto &last_load = pressures.last_load_at_first_violation;
  const int tier_to_split = last_load ? last_load->tier : 0;
  return TryRelaxLoadTier(graph, memory_graph, tiers, tier_to_split);
}

// Counts what one load_tiers pass did in one region, to print when it ends.
class LoadTierPassLog {
 public:
  LoadTierPassLog(const ScheduleTiers &ideal_tiers, int occupancy_target)
      : start_time_(std::chrono::steady_clock::now()),
        ideal_load_tiers_(ideal_tiers.GetNumLoadTiers()),
        occupancy_target_(occupancy_target) {}

  void CountMove() { ++moves_; }

  // Counts one occupancy search and prints the peak register counts of the
  // order it started from and of the best order it found.
  void RecordSearch(const ScheduleTiers &tiers, const ScheduleConstructor &start,
                    const ScheduleConstructor &best) {
    ++searches_;
    const auto &start_pressure = start.GetPressureTracker();
    const auto &best_pressure = best.GetPressureTracker();
    llvm::outs() << "\t\tload_tiers search " << searches_
                 << ": occupancy_target=" << occupancy_target_
                 << " moves=" << moves_
                 << " load_tiers=" << tiers.GetNumLoadTiers()
                 << " vgpr=" << start_pressure.GetPeakVGPRNum() << "->"
                 << best_pressure.GetPeakVGPRNum()
                 << " sgpr=" << start_pressure.GetPeakSGPRNum() << "->"
                 << best_pressure.GetPeakSGPRNum() << "\n";
  }

  // Prints one line for an order that obeys `tiers` and has few enough
  // registers live at once, but that LLVM's allocator is predicted to need too
  // many registers for.
  void PrintAllocationReject(const ScheduleTiers &tiers,
                             const ScheduleConstructor &order) const {
    const auto &pressure = order.GetPressureTracker();
    llvm::outs() << "\t\tload_tiers allocation reject: occupancy_target="
                 << occupancy_target_ << " moves=" << moves_
                 << " load_tiers=" << tiers.GetNumLoadTiers()
                 << " live_vgpr=" << pressure.GetPeakVGPRNum()
                 << " live_sgpr=" << pressure.GetPeakSGPRNum() << "\n";
  }

  // Prints one line. `tiers` are the last ones tried. `fits` says whether an
  // order that obeys them met the occupancy target. If not, the region gives
  // up on this pass's tiers. `moves` counts the loads moved one tier later,
  // starting from the ideal tiers, so fewer moves means closer to ideal.
  void Print(const ScheduleTiers &tiers, bool fits) const {
    const auto elapsed = std::chrono::steady_clock::now() - start_time_;
    llvm::outs()
        << "\t\tload_tiers result: fits=" << (fits ? "yes" : "no")
        << " occupancy_target=" << occupancy_target_ << " moves=" << moves_
        << " load_tiers=" << tiers.GetNumLoadTiers()
        << " ideal_load_tiers=" << ideal_load_tiers_
        << " occupancy_searches=" << searches_ << " elapsed_ms="
        << std::chrono::duration_cast<std::chrono::milliseconds>(elapsed)
               .count()
        << "\n";
  }

 private:
  std::chrono::steady_clock::time_point start_time_;
  int ideal_load_tiers_;
  int occupancy_target_;
  int moves_ = 0;
  int searches_ = 0;
};

}  // namespace

void ScheduleDAGHierarchicalScheduler::FindFeasibleLoadTierSchedule(
    ScheduleGraph &graph, const LoadTypes &load_types, int occupancy_target,
    AllocationCheck *allocation_check) {
  const TierEdgePolicy edge_policy =
      HierarchicalConfig::Get().load_tier_edge_policy;

  // Start each selected load in the earliest tier its dependencies allow.
  // This gives independent loads a chance to overlap. Tier edges from earlier
  // passes count as dependencies.
  const auto memory_graph = MemoryGraph::Build(graph);
  ScheduleTiers tiers = memory_graph->GetIdealScheduleTiers(load_types);

  if (tiers.GetNumTiers() < 2) {
    // No tier edges to add. Keep the current order.
    return;
  }

  // Compare every trial against the same order. The first load_tiers pass
  // gets it from the occupancy pass, and later ones from the pass before.
  const ScheduleConstructor &baseline_order =
      graph.GetInputScheduleConstructor();

  LoadTierPassLog log(tiers, occupancy_target);

  // Whether to accept an order that obeys the current tiers. Counting live
  // registers is fast, so do that first. LLVM's allocator can need more than
  // that count, so then ask for the prediction too.
  const auto fits = [&](const ScheduleConstructor &order) {
    if (!MeetsOccupancyAndSpillLimits(order, baseline_order)) {
      return false;
    }
    if (allocation_check && !allocation_check->Fits(order)) {
      log.PrintAllocationReject(tiers, order);
      return false;
    }
    return true;
  };

  while (true) {
    // Moving a load to a later tier can remove ordering constraints.
    // Start from a fresh copy so no edges from a previous trial survive.
    auto trial = graph.Clone();
    trial->EnforceMemoryTiers(tiers, edge_policy);

    // EnforceMemoryTiers adjusts the trial graph's input order to obey
    // the new edges. If that order already fits, skip the occupancy search.
    const ScheduleConstructor &input = trial->GetInputScheduleConstructor();
    if (fits(input)) {
      graph.EnforceMemoryTiers(tiers, edge_policy, input.GetInstrOrder());
      log.Print(tiers, /*fits=*/true);
      return;
    }

    // Occupancy search is slow, so don't run it before every move. Run it only
    // if the move would increase the region's number of tiers containing
    // selected loads, or if no load can move. The search might find an order
    // that fits with the current tiers, so we can avoid the extra tier or
    // avoid giving up on tiers.
    //
    // Moving a load also pushes back the instructions that depend on it, so
    // the extra tier can appear far from the load. For example, moving a load
    // from tier 1 to tier 2 can push a dependent load from tier 6 into a new
    // tier 7. `relaxation->tiers` already includes those changes.
    auto relaxation = FindNextTierRelaxation(graph, *memory_graph, tiers,
                                             input, occupancy_target);
    const bool should_search =
        !relaxation ||
        relaxation->tiers.GetNumLoadTiers() > tiers.GetNumLoadTiers();

    if (should_search) {
      // Try reordering instructions under the same tier constraints.
      const SearchResult result = SearchRegionForMaximumOccupancy(*trial);

      // load_tiers requires DFS, which always returns its best complete
      // order. Even on timeout, that order may meet the occupancy target.
      if (!result.schedule) {
        report_fatal_error(
            "load_tiers: DFS occupancy search returned no schedule");
      }
      const ScheduleConstructor &best = *result.schedule;
      log.RecordSearch(tiers, input, best);

      if (fits(best)) {
        // Keep the order and tier edges, leaving any subgraphs formed by
        // occupancy search on the trial graph.
        graph.EnforceMemoryTiers(tiers, edge_policy, best.GetInstrOrder());
        log.Print(tiers, /*fits=*/true);
        return;
      }

      // The search failed, so make the move we chose from the input order.
      // Don't use the search's order to choose a different one. The search
      // lowers the highest pressure anywhere in the region, and can raise the
      // pressure in a tier that already fit in the input order.
      //
      // Suppose the budget is 64 VGPRs. The input order peaks at 57 in tier 0
      // and 156 in tier 1, so tier 1 needs splitting. The search might return
      // an order that peaks at 102 in tier 0 and 132 in tier 1. That order
      // first exceeds the budget in tier 0, so we would split the wrong tier.
    }

    if (!relaxation) {
      // The failed trials changed only their clones. The next pass or
      // length search can still start from the order this pass was given,
      // without this pass's tier edges.
      log.Print(tiers, /*fits=*/false);
      return;
    }

    // The kernel's occupancy target stays fixed. Only the tiers change.
    tiers = std::move(relaxation->tiers);
    log.CountMove();
  }
}

ScheduleDAGHierarchicalScheduler::RegionCandidate
ScheduleDAGHierarchicalScheduler::SearchRegionAtTargetOccupancy(
    const RegionInfo &region, int occupancy_target,
    const RegionCandidate *lower_target_candidate) {
  RegionCandidate candidate;

  // A divisor of one keeps the full instruction latencies. The utilization
  // model needs the length of one wave before accounting for other waves.
  WithRegionGraph(region, /*latency_divisor=*/1, [&](ScheduleGraph &graph) {
    const HierarchicalConfig &config = HierarchicalConfig::Get();

    // Predicts whether an order would cost waves after LLVM's register
    // allocation. Both the choice of tiers and the length search use it. It
    // reads the occupancy target set by the caller.
    //
    // No order is applied until every region has been searched. So the
    // prediction for this region assumes that the other regions keep the
    // orders from the occupancy pass, and not their new ones.
    std::optional<AllocationCheck> allocation_check;
    FinishedOrderCheck finished_order_check;
    if (config.length.simulate_register_allocation) {
      allocation_check.emplace(region.Begin(), region.End(), MF, *LIS,
                               *RegClassInfo, graph);
      finished_order_check = [&](const ScheduleConstructor &order) {
        return allocation_check->Check(order);
      };
    }

    // The order found at a lower target may need no more registers than this
    // target allows. Then keep it: this target only takes registers away, so
    // another search is unlikely to find a shorter order.
    if (lower_target_candidate) {
      const ScheduleConstructor order =
          graph.MakeConstructorForInstrOrder(lower_target_candidate->order);
      const bool still_fits =
          MeetsOccupancyAndSpillLimits(order,
                                       graph.GetInputScheduleConstructor()) &&
          (!allocation_check || allocation_check->Fits(order));
      if (still_fits) {
        llvm::outs() << "\t\tkept the order from the previous target\n";
        candidate = *lower_target_candidate;
        return;
      }
    }

    // The graph starts with the occupancy pass's order. With load tiers
    // enabled, a successful tier search installs the accepted tier edges and
    // an order that satisfies them. Each pass starts from the previous one's
    // edges and order.
    if (config.load_tiers) {
      for (const LoadTypes &load_types : config.load_tier_passes) {
        FindFeasibleLoadTierSchedule(
            graph, load_types, occupancy_target,
            allocation_check ? &*allocation_check : nullptr);
      }
    }

    // Run length search once, after the tier decisions are final.
    const ScheduleConstructor best =
        SearchRegionForMinimumLengthWithSpillBounds(region, graph,
                                                    finished_order_check);

    if (allocation_check) {
      llvm::outs() << "\t\tallocation_check: checked="
                   << allocation_check->GetNumChecked()
                   << " rejected=" << allocation_check->GetNumRejected()
                   << "\n";
    }

    // WithRegionGraph destroys the graph when this callback returns.
    // Save the order as MachineInstr pointers owned by the machine function.
    candidate.order = best.GetInstrOrder();

    candidate.timing = ComputeScheduleTiming(best);

    // The order may fit more waves than we requested. Estimate how many
    // fit after reserving the configured register buffers.
    candidate.buffered_occupancy =
        best.GetPressureTracker().GetBufferedAllFactorsRegionOnlyOccupancy();
  });

  return candidate;
}

namespace {

// Returns the estimated number of times each region runs per run of the
// kernel, in the order of `regions`. This is the frequency of the region's
// block, which the register allocator also uses to weight spills. LLVM
// normally assumes a loop runs about 32 iterations each time it is entered,
// even when the real count is a known constant.
std::vector<float> ComputeRegionFrequencies(const MachineFunction &mf,
                                            const MachineLoopInfo &loop_info,
                                            ArrayRef<RegionInfo> regions) {
  // Requesting the frequencies through the scheduler's pass would run the same
  // calculation, but on every compile, even without a whole-kernel search.
  // MachineBranchProbabilityInfo needs no setup: it only looks up the
  // probabilities stored in the blocks.
  MachineBranchProbabilityInfo branch_probabilities;
  MachineBlockFrequencyInfo block_frequencies;
  block_frequencies.calculate(mf, branch_probabilities, loop_info);

  std::vector<float> region_frequencies;
  region_frequencies.reserve(regions.size());
  for (const RegionInfo &region : regions) {
    region_frequencies.push_back(
        block_frequencies.getBlockFreqRelativeToEntryBlock(region.GetBlock()));
  }
  return region_frequencies;
}

// Prints " length=<n>" and then " <unit>=<service time>" for each unit with
// work. Timing is a ScheduleTiming or a KernelTiming.
template <typename Timing>
void PrintTiming(const MCSchedModel &sched_model, const Timing &timing) {
  llvm::outs() << " length="
               << format("%.1f", static_cast<double>(timing.length));
  const int num_units = static_cast<int>(timing.service_time_by_unit.size());
  for (int unit = 0; unit < num_units; ++unit) {
    if (timing.service_time_by_unit[unit] != 0) {
      llvm::outs() << " " << sched_model.getProcResource(unit)->Name << "="
                   << format("%.1f", static_cast<double>(
                                         timing.service_time_by_unit[unit]));
    }
  }
  llvm::outs() << "\n";
}

}  // namespace

ScheduleDAGHierarchicalScheduler::KernelCandidate
ScheduleDAGHierarchicalScheduler::SearchKernelAtTargetOccupancy(
    int occupancy_target, ArrayRef<float> region_frequencies,
    const KernelCandidate *lower_target_candidate) {
  // The search policies read the occupancy target from the machine
  // function. Keep it fixed while scheduling all regions of this kernel.
  SetOccupancyTarget(*mfi_, MF, occupancy_target);

  KernelCandidate candidate;
  candidate.occupancy_target = occupancy_target;
  candidate.region_schedules.reserve(regions_.size());

  // Save each order without applying it so every search can start from the
  // same order produced by the initial occupancy pass.
  for (int i = 0; i < static_cast<int>(regions_.size()); ++i) {
    SubgraphDagDumpRegionScope region_scope(i);
    llvm::outs() << "\n\tregion[" << i << "]: instrs="
                 << regions_[i].GetNumInstrs() << "\n";

    candidate.region_schedules.push_back(SearchRegionAtTargetOccupancy(
        regions_[i], occupancy_target,
        lower_target_candidate ? &lower_target_candidate->region_schedules[i]
                               : nullptr));
  }

  // Every wave runs the whole kernel, so the region that fits the fewest
  // waves limits it.
  candidate.achieved_occupancy = candidate.region_schedules.empty()
                                    ? occupancy_target
                                    : std::numeric_limits<int>::max();
  std::vector<ScheduleTiming> region_timings;
  region_timings.reserve(candidate.region_schedules.size());
  for (const RegionCandidate &region_schedule : candidate.region_schedules) {
    candidate.achieved_occupancy = std::min(candidate.achieved_occupancy,
                                           region_schedule.buffered_occupancy);
    region_timings.push_back(region_schedule.timing);
  }

  // The launch attributes guarantee a minimum occupancy, which the register
  // allocator meets by spilling if it has to.
  const int min_waves = static_cast<int>(mfi_->getMinWavesPerEU());
  candidate.expects_spills = candidate.achieved_occupancy < min_waves;
  candidate.achieved_occupancy =
      std::max(candidate.achieved_occupancy, min_waves);

  candidate.timing = ComputeKernelTiming(region_timings, region_frequencies);

  // The service times are the timing model's own numbers.
  const MCSchedModel &sched_model = MF.getSubtarget().getSchedModel();
  llvm::outs() << "\n\tTiming at occupancy_target=" << occupancy_target << "\n";
  for (size_t i = 0; i < region_timings.size(); ++i) {
    llvm::outs() << "\t\tregion[" << i << "]: frequency="
                 << format("%.3f", static_cast<double>(region_frequencies[i]))
                 << " occupancy="
                 << candidate.region_schedules[i].buffered_occupancy;
    PrintTiming(sched_model, region_timings[i]);
  }
  llvm::outs() << "\t\tkernel: achieved_occupancy="
               << candidate.achieved_occupancy
               << " expects_spills="
               << (candidate.expects_spills ? "yes" : "no");
  PrintTiming(sched_model, candidate.timing);

  return candidate;
}

std::vector<ScheduleDAGHierarchicalScheduler::KernelCandidate>
ScheduleDAGHierarchicalScheduler::SweepOccupancyTargets(
    int highest_target, ArrayRef<float> region_frequencies) {
  // Always try highest_target, so there is at least one candidate.
  const int lowest_target = std::min(
      highest_target, std::max(1, static_cast<int>(mfi_->getMinWavesPerEU())));

  std::vector<KernelCandidate> candidates;
  for (int target = lowest_target; target <= highest_target; ++target) {
    llvm::outs() << "\n\t=== occupancy target " << target << " ===\n";
    const KernelCandidate *lower_target_candidate =
        candidates.empty() ? nullptr : &candidates.back();
    candidates.push_back(SearchKernelAtTargetOccupancy(
        target, region_frequencies, lower_target_candidate));
  }

  // SelectBestCandidate keeps the earlier of two equal candidates, and that
  // should be the one with the higher target.
  std::reverse(candidates.begin(), candidates.end());
  return candidates;
}

int ScheduleDAGHierarchicalScheduler::SelectBestCandidate(
    ArrayRef<KernelCandidate> candidates, const OccupancyScorer &scorer) const {
  const MCSchedModel &sched_model = MF.getSubtarget().getSchedModel();
  llvm::outs() << "\n\tOccupancy sweep\n";

  const OccupancyTieBreak tie_break =
      HierarchicalConfig::Get().occupancy_selection.tie_break;

  // Whether to replace the best candidate so far with a later one.
  const auto is_better = [&](const KernelCandidate &candidate, float score,
                             const KernelCandidate &best, float best_score) {
    // Spill instructions are missing from the timing, so a schedule that
    // expects spills looks faster than it is. Its score can't be compared
    // fairly with that of a schedule without spills, so ignore both scores
    // and prefer the one without.
    if (candidate.expects_spills != best.expects_spills) {
      return best.expects_spills;
    }

    if (score != best_score) {
      return scorer.IsBetter(score, best_score);
    }

    // Lowering the target doesn't always lower the achieved occupancy. If
    // that is equal too, neither comparison holds and the earlier candidate,
    // which has the higher target, stays.
    if (tie_break == OccupancyTieBreak::kLowestOccupancy) {
      return candidate.achieved_occupancy < best.achieved_occupancy;
    }
    return candidate.achieved_occupancy > best.achieved_occupancy;
  };

  int best_index = 0;
  float best_score = 0;
  for (int i = 0; i < static_cast<int>(candidates.size()); ++i) {
    const KernelCandidate &candidate = candidates[i];
    const float score =
        scorer.score(candidate.timing, candidate.achieved_occupancy);

    llvm::outs() << "\t\ttarget=" << candidate.occupancy_target
                 << " achieved_occupancy=" << candidate.achieved_occupancy
                 << " expects_spills="
                 << (candidate.expects_spills ? "yes" : "no")
                 << " score=" << format("%.4g", static_cast<double>(score));
    PrintTiming(sched_model, candidate.timing);

    if (i == 0 ||
        is_better(candidate, score, candidates[best_index], best_score)) {
      best_index = i;
      best_score = score;
    }
  }

  llvm::outs() << "\t\tselected target="
               << candidates[best_index].occupancy_target << "\n";
  return best_index;
}

void ScheduleDAGHierarchicalScheduler::ApplyKernelSchedule(
    const KernelCandidate &candidate) {
  // Register allocation must use the selected candidate's occupancy
  // target, even if we tried another target last.
  SetOccupancyTarget(*mfi_, MF, candidate.occupancy_target);

  // The search saved the orders in the same sequence as regions_.
  // Now move each region's instructions into its selected order.
  for (size_t i = 0; i < regions_.size(); ++i) {
    ProcessRegion(regions_[i], [&]() {
      ApplyScheduleOrder(regions_[i], candidate.region_schedules[i].order);
    });
  }
}

void ScheduleDAGHierarchicalScheduler::RunWholeKernelScheduleSearch() {
  const HierarchicalConfig &config = HierarchicalConfig::Get();

  SubgraphDagDumpPassScope dump_scope("whole_kernel");

  // The occupancy target reached by the initial pass is the highest one to try.
  // With load_tiers alone, try just this one. Regions that cannot meet it with
  // tiers keep the original occupancy order as the starting point for length
  // search.
  const int occupancy_target = static_cast<int>(mfi_->getOccupancy());
  llvm::outs() << "\n=== Pass: WholeKernelScheduleSearch === (occupancy_target="
               << occupancy_target << ")\n";

  if (!MLI) {
    report_fatal_error("RunWholeKernelScheduleSearch: no MachineLoopInfo "
                       "(scheduler constructed without a "
                       "MachineSchedContext?)");
  }
  // Reordering instructions doesn't change the blocks, so these hold for
  // every occupancy target.
  const std::vector<float> region_frequencies =
      ComputeRegionFrequencies(MF, *MLI, regions_);

  if (!config.occupancy_selection.enabled) {
    ApplyKernelSchedule(
        SearchKernelAtTargetOccupancy(occupancy_target, region_frequencies,
                                      /*lower_target_candidate=*/nullptr));
    return;
  }

  // Make the scorer first, so an unusable method fails before the slow sweep.
  const OccupancyScorer scorer =
      MakeOccupancyScorer(config.occupancy_selection.method,
                          MF.getSubtarget().getSchedModel());

  const std::vector<KernelCandidate> candidates =
      SweepOccupancyTargets(occupancy_target, region_frequencies);

  ApplyKernelSchedule(candidates[SelectBestCandidate(candidates, scorer)]);
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
