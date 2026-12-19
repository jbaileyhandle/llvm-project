//===- WholeKernelScheduleSearch.cpp - Whole-kernel scheduling -----------===//

#include "ScheduleDAGHierarchicalScheduler.h"

#include <cstddef>
#include <optional>
#include <string>

#include "GCNRegisterTracker.h"
#include "HierarchicalConfig.h"
#include "MemoryGraph.h"
#include "OccupancyTargetUtil.h"
#include "RegionInfo.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "ScheduleLengthTracker.h"
#include "SearchResult.h"
#include "SubgraphDagDump.h"
#include "TierPressure.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/ADT/Twine.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

namespace llvm {
namespace hierarchical_scheduler {

// Returns true if `trial_order` meets the kernel's occupancy target and
// none of its three spill estimates exceeds the corresponding value for
// `baseline_order`, the order from the initial occupancy pass.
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

// To reduce register pressure, move some loads to a later tier so their
// results spend less time in registers before their first use.
//
// TODO: Choose the loads and return the revised tiers. For now, stop
// compilation at the first tier that exceeds the register budget for the
// target occupancy. Report which instruction first exceeds the budget
// and how many registers over budget the tier needs at its peak.
static ScheduleTiers RelaxLoadTiers(const ScheduleConstructor &order,
                                    const ScheduleTiers &tiers,
                                    int occupancy_target) {
  const ScheduleTierPressures pressures =
      ComputeTierPressures(order, tiers, occupancy_target);
  const std::optional<int> tier = pressures.FindFirstViolatingTier();
  if (!tier) {
    report_fatal_error("load_tiers: schedule failed the occupancy or spill "
                       "check but no tier exceeded its register budget");
  }

  const TierPressure &pressure = pressures.by_tier[*tier];
  std::string message;
  raw_string_ostream out(message);
  out << "load_tiers: tier relaxation is not implemented yet. Kernel "
      << order.GetGraph().GetMachineFunction().getName() << ", occupancy target "
      << occupancy_target << " waves per SIMD, tier " << *tier;
  const auto report_excess = [&](StringRef name,
                                  const TierRegisterPressure &registers) {
    if (registers.ExceedsBudget()) {
      out << "\n" << name << " peak " << registers.peak_register_count
          << " exceeds budget " << registers.budget << " by "
          << registers.GetPeakExcess() << ". First violation at "
          << registers.first_violation->ToString();
    }
  };
  report_excess("VGPR", pressure.vgpr);
  report_excess("SGPR", pressure.sgpr);
  report_fatal_error(Twine(message));
}

void ScheduleDAGHierarchicalScheduler::FindFeasibleLoadTierSchedule(
    ScheduleGraph &graph, int occupancy_target) {
  // Start each vector and FLAT load in the earliest tier its dependencies
  // allow. This gives independent loads a chance to overlap.
  const auto memory_graph = MemoryGraph::Build(graph);
  ScheduleTiers tiers = memory_graph->GetIdealScheduleTiers(LoadTypes{});

  if (tiers.GetNumTiers() < 2) {
    // No tier edges to add. Keep the occupancy pass's order.
    return;
  }

  // Compare every trial against the same order from the occupancy pass.
  const ScheduleConstructor &baseline_order =
      graph.GetInputScheduleConstructor();

  while (true) {
    // Moving a load to a later tier can remove ordering constraints.
    // Start from a fresh copy so no edges from a previous trial survive.
    auto trial = graph.Clone();
    trial->EnforceMemoryTiers(tiers);

    // EnforceMemoryTiers adjusts the trial graph's input order to obey
    // the new edges. If that order already fits, skip the occupancy search.
    const ScheduleConstructor &input = trial->GetInputScheduleConstructor();
    if (MeetsOccupancyAndSpillLimits(input, baseline_order)) {
      graph.EnforceMemoryTiers(tiers, input.GetInstrOrder());
      return;
    }

    // Try reordering instructions under the same tier constraints.
    const SearchResult result = SearchRegionForMaximumOccupancy(*trial);

    // load_tiers requires DFS, which always returns its best complete
    // order. Even on timeout, that order may meet the occupancy target.
    if (!result.schedule) {
      report_fatal_error("load_tiers: DFS occupancy search returned no schedule");
    }
    const ScheduleConstructor &best = *result.schedule;

    if (MeetsOccupancyAndSpillLimits(best, baseline_order)) {
      // Keep the order and tier edges, leaving any subgraphs formed by
      // occupancy search on the trial graph.
      graph.EnforceMemoryTiers(tiers, best.GetInstrOrder());
      return;
    }

    // Only change the tiers after occupancy search fails to find an
    // acceptable order. The kernel's occupancy target stays fixed.
    tiers = RelaxLoadTiers(best, tiers, occupancy_target);
  }
}

ScheduleDAGHierarchicalScheduler::RegionCandidate
ScheduleDAGHierarchicalScheduler::SearchRegionAtTargetOccupancy(
    const RegionInfo &region, int occupancy_target) {
  RegionCandidate candidate;

  // A divisor of one keeps the full instruction latencies. The utilization
  // model needs the length of one wave before accounting for other waves.
  WithRegionGraph(region, /*latency_divisor=*/1, [&](ScheduleGraph &graph) {
    const HierarchicalConfig &config = HierarchicalConfig::Get();

    // The graph starts with the occupancy pass's order. With load tiers
    // enabled, the tier search installs both the accepted tier edges and
    // an order that satisfies them.
    if (config.load_tiers) {
      FindFeasibleLoadTierSchedule(graph, occupancy_target);
    }

    // Run length search once, after the tier decisions are final.
    const ScheduleConstructor best =
        SearchRegionForMinimumLengthWithSpillBounds(region, graph);

    // WithRegionGraph destroys the graph when this callback returns.
    // Save the order as MachineInstr pointers owned by the machine function.
    candidate.order = best.GetInstrOrder();

    candidate.raw_length = best.GetLengthTracker().GetCurrentCycle();

    // The order may fit more waves than we requested. Estimate how many
    // fit after reserving the configured register buffers.
    candidate.buffered_occupancy =
        best.GetPressureTracker().GetBufferedAllFactorsRegionOnlyOccupancy();
  });

  return candidate;
}

ScheduleDAGHierarchicalScheduler::KernelCandidate
ScheduleDAGHierarchicalScheduler::SearchKernelAtTargetOccupancy(
    int occupancy_target) {
  // The search policies read the occupancy target from the machine
  // function. Keep it fixed while scheduling all regions of this kernel.
  SetOccupancyTarget(*mfi_, MF, occupancy_target);

  KernelCandidate candidate;
  candidate.occupancy_target = occupancy_target;
  candidate.region_schedules.reserve(regions_.size());

  // Save each order without applying it so every occupancy target can
  // start from the same order produced by the initial occupancy pass.
  for (int i = 0; i < static_cast<int>(regions_.size()); ++i) {
    SubgraphDagDumpRegionScope region_scope(i);
    llvm::outs() << "\n\tregion[" << i << "]: instrs="
                 << regions_[i].GetNumInstrs() << "\n";

    candidate.region_schedules.push_back(
        SearchRegionAtTargetOccupancy(regions_[i], occupancy_target));
  }

  return candidate;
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

  if (config.max_utilization) {
    report_fatal_error("max_utilization: occupancy selection by predicted "
                       "utilization is not implemented yet");
  }

  // This option makes the register tracker report an unreachable target
  // so occupancy search keeps looking for improvements in every region.
  // With it enabled, every tier assignment would fail the occupancy check.
  if (config.occupancy.optimize_every_region_past_occupancy_target) {
    report_fatal_error(
        "Whole-kernel search requires an occupancy target. Disable "
        "occupancy.optimize_every_region_past_occupancy_target");
  }

  SubgraphDagDumpPassScope dump_scope("whole_kernel");

  // With load_tiers alone, try just the occupancy target reached by the
  // initial pass. Every region must meet it with the tier edges in place.
  const int occupancy_target = static_cast<int>(mfi_->getOccupancy());
  llvm::outs() << "\n=== Pass: WholeKernelScheduleSearch === (occupancy_target="
               << occupancy_target << ")\n";

  ApplyKernelSchedule(SearchKernelAtTargetOccupancy(occupancy_target));
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
