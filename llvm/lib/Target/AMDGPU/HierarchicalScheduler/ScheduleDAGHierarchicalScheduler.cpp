//===- ScheduleDAGHierarchicalScheduler.cpp - Hierarchical Scheduler ------===//
//
// Implementation of the hierarchical instruction scheduler for AMDGPU.
//
// Currently a no-op: schedule() records regions and finalizeSchedule()
// does nothing. The actual scheduling logic will be added later.
//
//===----------------------------------------------------------------------===//

#include "ScheduleDAGHierarchicalScheduler.h"

#include "AllocationCheck.h"
#include "AllocationSimulator.h"
#include "BfsDpSearch.h"
#include "BfsDpSettings.h"
#include "BranchAndBoundSearch.h"
#include "DecomposeAndSchedule.h"
#include "DfsOccupancyDispatch.h"
#include "DfsSearch.h"
#include "FunctionLiveRanges.h"
#include "GCNRegisterTracker.h"
#include "GCNSubtarget.h"
#include "HierarchicalConfig.h"
#include "MaliciousScheduler.h"
#include "OccupancySearchDispatch.h"
#include "OccupancyTargetUtil.h"
#include "OrderReplay.h"
#include "Peephole.h"
#include "RegisterOccupancyModel.h"
#include "SIMachineFunctionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "SearchOutcomeLog.h"
#include "SearchProgressLog.h"
#include "SearchPolicies.h"
#include "SearchResult.h"
#include "SubgraphDagDump.h"
#include "SubgraphFormation.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/Support/Debug.h"
#include "llvm/Support/Format.h"
#include "llvm/Support/MathExtras.h"
#include "llvm/Support/raw_ostream.h"

#include <fstream>
#include <optional>

#define DEBUG_TYPE "machine-scheduler"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

// Local copy of the static NextIfDebug helper from MachineScheduler.cpp.
// Advances an iterator past any debug/pseudo instructions. Not publicly
// accessible from MachineScheduler.cpp, so we reproduce it here (as
// OptSched also does).
static MachineBasicBlock::iterator
NextIfDebug(MachineBasicBlock::iterator I,
            MachineBasicBlock::const_iterator End) {
  for (; I != End; ++I) {
    if (!I->isDebugOrPseudoInstr()) {
      break;
    }
  }
  return I;
}

ScheduleDAGHierarchicalScheduler::ScheduleDAGHierarchicalScheduler(
    MachineSchedContext *C, std::unique_ptr<MachineSchedStrategy> S)
    : ScheduleDAGMILive(C, std::move(S)) {}

// Reads the generic config, not HierarchicalConfig::Get(): this runs at pass
// setup for every gfx906 compile, and Get() would build and validate the whole
// hierarchical config even when only MaxOccupancy is configured.
bool ScheduleDAGHierarchicalScheduler::IsPassWanted() {
  const MachineInstrSchedulerConfig &config =
      MachineInstrSchedulerConfig::GetConfig();
  return config.IsHierarchicalScheduler() ||
         config.GetFlags().malicious ||
         !config.GetOrderFiles().empty();
}

// Called per-region by the outer driver (scheduleRegions). We record the region
// boundaries for later use in finalizeSchedule(), rather than scheduling now.
// This is the same deferred-scheduling pattern used by ScheduleDAGOptSched
// when two-pass scheduling is enabled.
void ScheduleDAGHierarchicalScheduler::schedule() {
  // Populate SUnits for this region now, even though scheduling is deferred.
  // RegionInfo uses them to build the ScheduleGraph that Hier's register
  // tracker needs to measure pressure in the incoming instruction order.
  buildSchedGraph(AA);

  // Use the pressure-aware constructor so each region records the
  // occupancy of its incoming instruction order (what the prior
  // scheduler gave us). Kernel-level occupancy is the min over
  // all regions, so the region with the lowest original occupancy
  // is the binding constraint on kernel occupancy. finalizeSchedule
  // sorts regions by this value ascending and processes the
  // binding region first; if we can't raise its occupancy, no
  // amount of work on the other regions can raise the kernel
  // ceiling, and the occupancy pass can exit immediately.
  //
  // The index numbers the region in visit order, which finalizeSchedule's
  // sort of regions_ loses (see RegionInfo::GetIndex).
  RegionInfo region(RegionBegin, RegionEnd, *LIS,
                    static_cast<int>(regions_.size()), SUnits);
  regions_.push_back(region);

  // TODO: Remove this temporary print once we've confirmed the pass runs.
  const GCNSubtarget &st =
      static_cast<const GCNSubtarget &>(MF.getSubtarget());
  const GCNRegPressure &rp = region.GetOriginalPeakPressure();
  llvm::outs() << "HierarchicalScheduler: recorded region["
               << (regions_.size() - 1) << "]: instrs="
               << region.GetNumInstrs()
               << " orig_reg_occ="
               << region.GetOriginalRegisterOnlyOccupancy()
               << " vgpr=" << rp.getVGPRNum(st.hasGFX90AInsts())
               << " sgpr=" << rp.getSGPRNum() << "\n";
}

// Sort `regions_` ascending by the integer occupancy implied by each region's
// original peak pressure, breaking ties so spill-regime regions come before
// non-spill regions at the same occupancy. The occupancy pass processes
// hardest-first and breaks at the first region that is at/above the kernel
// ceiling AND not in the spill regime; ordering spill-regime regions first at a
// given occupancy ensures the pass never breaks while a spill-regime region is
// still ahead of it in the list. See the header for the stable-sort rationale.
void ScheduleDAGHierarchicalScheduler::SortRegionsByOriginalRegisterOnlyOccupancyAscending() {
  std::stable_sort(regions_.begin(), regions_.end(),
                   [](const RegionInfo &a, const RegionInfo &b) {
                     if (a.GetOriginalRegisterOnlyOccupancy() !=
                         b.GetOriginalRegisterOnlyOccupancy()) {
                       return a.GetOriginalRegisterOnlyOccupancy() <
                              b.GetOriginalRegisterOnlyOccupancy();
                     }
                     // Tie on occupancy: spill-regime regions first.
                     return a.IsOriginalInSpillRegime() &&
                            !b.IsOriginalInSpillRegime();
                   });
}

// Called once after all regions in all blocks have been visited.
// Sorts recorded regions, then dispatches to the configured
// scheduling algorithm.
bool ScheduleDAGHierarchicalScheduler::ShouldScheduleFunction() const {
  if (!MachineInstrSchedulerConfig::GetConfig().ConfiguredSchedulerAppliesTo(
          MF.getFunction())) {
    llvm::outs() << "HierarchicalScheduler: skipped by kernel_scheduler "
                 << "filter (" << MF.getName() << ")\n";
    return false;
  }
  return true;
}

void ScheduleDAGHierarchicalScheduler::finalizeSchedule() {
  if (!ShouldScheduleFunction()) {
    // The base-class finalize still runs for its bookkeeping; the
    // function keeps the stock pass's schedule (see the header
    // comment on ShouldScheduleFunction).
    ScheduleDAGMILive::finalizeSchedule();
    return;
  }

  llvm::outs() << "HierarchicalScheduler: finalizeSchedule ("
               << regions_.size() << " regions)\n";

  SortRegionsByOriginalRegisterOnlyOccupancyAscending();

  // TODO: Remove this temporary print once we've confirmed the sort.
  llvm::outs() << "HierarchicalScheduler: region order after sort:\n";
  for (size_t i = 0; i < regions_.size(); ++i) {
    const RegionInfo &r = regions_[i];
    llvm::outs() << "\tregion[" << i << "]: instrs=" << r.GetNumInstrs()
                 << " orig_reg_occ="
                 << r.GetOriginalRegisterOnlyOccupancy() << "\n";
  }

  // The scheduler, if this pass has one to run: the malicious scheduler, or
  // the hierarchical scheduler when it is the configured scheduler. Neither
  // runs when the pass is here only to replay order files (see IsPassWanted).
  const bool hierarchical_configured =
      MachineInstrSchedulerConfig::GetConfig().IsHierarchicalScheduler();
  if (HierarchicalConfig::Get().malicious) {
    RunMaliciousScheduler();
  } else if (hierarchical_configured) {
    RunHierarchicalScheduler();
  }

  // Then, if an order file names this function, replay its order.
  const OrderFile *order_file = FindOrderFile(MF.getName());
  if (order_file != nullptr) {
    RunOrderReplay(*order_file);
  }

  FlushSearchOutcomes();
  FlushSearchProgress();
  if (hierarchical_configured &&
      HierarchicalConfig::Get().dump_search_outcomes) {
    LogSimulatedAllocation();
  }

  ScheduleDAGMILive::finalizeSchedule();
}

RegisterCounts ScheduleDAGHierarchicalScheduler::SimulateAllocation() const {
  const FunctionLiveRanges live_ranges(MF, *LIS);
  return AllocationSimulator(MF, *LIS, *RegClassInfo).Simulate(live_ranges);
}

void ScheduleDAGHierarchicalScheduler::LogSimulatedAllocation() {
  const RegisterCounts counts = SimulateAllocation();

  // Start a new file for the first function, then append. Like
  // search_outcomes.csv, this isn't safe if several compiles share a directory.
  static bool started = false;
  std::ofstream file("simulated_registers.csv",
                     started ? std::ios::app : std::ios::trunc);
  if (!started) {
    file << "function,simulated_vgprs,simulated_sgprs\n";
    started = true;
  }
  file << MF.getName().str() << "," << counts.vgprs << "," << counts.sgprs
       << "\n";
}

// Run the malicious scheduler over all recorded regions. For each region,
// uses ProcessRegion to handle BeginRegion/EndRegion, builds the DAG
// (using alias analysis for memory dependency precision), computes the
// malicious schedule order, and applies it.
void ScheduleDAGHierarchicalScheduler::RunMaliciousScheduler() {
  // TODO: Remove this temporary print.
  llvm::outs() << "RunMaliciousScheduler: scheduling " << regions_.size()
               << " regions\n";

  for (auto &region : regions_) {
    ProcessRegion(region, [&]() {
      buildSchedGraph(AA);
      auto order = ComputeMaliciousSchedule(SUnits);
      // TODO: Remove this temporary print.
      llvm::outs() << "  Malicious scheduled region with " << order.size()
                   << " instructions\n";
      ApplyScheduleOrder(region, order);
    });
  }
}

// Put this function's regions in the order `order_file` gives. Like
// RunTopoPass, each region's order is scheduled on the region's graph, then
// applied.
void ScheduleDAGHierarchicalScheduler::RunOrderReplay(
    const OrderFile &order_file) {
  // The file must have exactly this function's regions. ComputeReplayOrder
  // finds each of ours in it, so equal counts mean it has no others.
  if (order_file.regions.size() != regions_.size()) {
    report_fatal_error(Twine("order file '") + order_file.path + "' has " +
                       Twine(order_file.regions.size()) + " regions, but " +
                       MF.getName() + " has " + Twine(regions_.size()));
  }

  // Kept so the log shows which compiles replayed a file. Without it, a
  // replay that leaves the order unchanged looks like a normal compile.
  llvm::outs() << "OrderReplay: " << MF.getName() << " from "
               << order_file.path << "\n";

  for (RegionInfo &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      // The file's order for this region, paired with the region's
      // instructions.
      std::vector<SUnit *> order =
          ComputeReplayOrder(order_file, region.GetIndex(),
                             region.GetBlock()->getNumber(), SUnits);

      std::vector<MachineInstr *> instr_order;
      instr_order.reserve(order.size());
      for (SUnit *su : order) {
        instr_order.push_back(su->getInstr());
      }

      // Schedule the graph in that order. ComputeReplayOrder has checked that
      // it keeps every dependence.
      const ScheduleConstructor schedule_constructor =
          graph.MakeConstructorForInstrOrder(instr_order);

      // Write the order into the function.
      ApplyScheduleOrder(region, schedule_constructor);
    });
  }
}

// Per-region graph-construction helper. See header for rationale.
void ScheduleDAGHierarchicalScheduler::WithRegionGraph(
    const RegionInfo &region,
    function_ref<void(ScheduleGraph &)> callback) {
  WithRegionGraph(region, GetLatencyDivisorForScheduling(), callback);
}

void ScheduleDAGHierarchicalScheduler::WithRegionGraph(
    const RegionInfo &region, int latency_divisor,
    function_ref<void(ScheduleGraph &)> callback) {
  ProcessRegion(region, [&]() {
    buildSchedGraph(AA);

    // The live_out_latency misched token decides whether the exit waits for
    // values that leave the region, for every graph built here: the ones
    // the passes schedule and the ones that measure a finished order.
    auto graph = ScheduleGraph::BuildFromSUnits(
        SUnits, MF, *LIS, MF.getRegInfo(), region, latency_divisor,
        HierarchicalConfig::Get().live_out_latency);

    // The enforce_ideal_memory_tiers misched token adds ideal memory tier
    // edges to every graph built here, before the callback sees it.
    if (HierarchicalConfig::Get().enforce_ideal_memory_tiers) {
      graph->EnforceIdealMemoryTiers();
    }

    callback(*graph);
  });
}

// The scheduling-view latency divisor for graph construction. Under the
// ScaleEdgeLatencies misched option, each edge's data latency is divided
// by the kernel's occupancy, modeling other waves on the same SIMD
// covering most of the memory latency at runtime; unset (the default) it
// stays 1 and edges pass through raw. MFI->getOccupancy() reflects the
// kernel-wide ceiling — initially the function default, lowered by the
// occupancy pass's per-region limitOccupancy() calls. This is the
// scheduler's own lens; the schedule-length analyzer computes its divisors
// independently, so the two views never interfere.
//
// The occupancy pass accepts/rejects on a pressure-only metric, so its
// outcome is latency-independent; a divisor that varies across regions
// while limitOccupancy tightens the ceiling is therefore irrelevant there.
// The length pass is where latency matters, and by then getOccupancy() has
// stabilized at the final kernel-wide ceiling.
int ScheduleDAGHierarchicalScheduler::GetLatencyDivisorForScheduling() const {
  if (!HierarchicalConfig::Get().scale_edge_latencies) {
    return 1;
  }
  return static_cast<int>(
      MF.getInfo<SIMachineFunctionInfo>()->getOccupancy());
}

// Initialize per-function state. Stores mfi_ and resets occupancy
// to the pre-GCN-scheduler value so we can aim for the best possible
// occupancy with our own schedule (same approach as OptSched,
// GCNOptSched.cpp:58).
//
// Known bug, fix deferred: resetInitialOccupancy only raises the
// occupancy (waves per SIMD the schedulers aim for); it never lowers it.
// That breaks one build. When a kernel has a misched
// `kernel .../<min>,<max>` occupancy target and the misched setting
// disable_max_occ_effective_max_waves_cap is on (the Hier-tgt-nocap
// build), MaxOccupancy's UnclusteredHighRP stage, which runs before Hier,
// may raise the occupancy past the target's <max> (see
// GetEffectiveMaxWavesPerEU in GCNSchedStrategy.cpp). The raise sticks
// when the kernel's registers allow it. The reset below then leaves it
// there, and CheckConfiguredOccupancyLimit stops the compile with a fatal
// error. Example: minimod's target_pml_3d_kernel, target 6, raised to 7.
// Proposed fix: add a SIMachineFunctionInfo method that sets the occupancy
// to exactly initialOccupancy (its value before MaxOccupancy ran),
// lowering as well as raising, and call it here instead.
void ScheduleDAGHierarchicalScheduler::InitFunction() {
  mfi_ = const_cast<SIMachineFunctionInfo *>(
      MF.getInfo<SIMachineFunctionInfo>());
  mfi_->resetInitialOccupancy(MF);
}

// Apply a schedule from a completed ScheduleConstructor: extract the
// real-instruction order (GetInstrOrder skips synthetic entry/exit
// and proxies) and delegate to the MachineInstr* overload. The
// intermediate vector is negligible — a schedule is applied at most
// once per region per pass.
void ScheduleDAGHierarchicalScheduler::ApplyScheduleOrder(
    const RegionInfo &region,
    const ScheduleConstructor &sc) {
  ApplyScheduleOrder(region, sc.GetInstrOrder());
}

// Stub pass: schedule every region in topo order and apply. Exercises
// the full pipeline without any real search logic.
void ScheduleDAGHierarchicalScheduler::RunTopoPass() {
  for (auto &region : regions_) {
    WithRegionGraph(region, [&](ScheduleGraph &graph) {
      ScheduleConstructor sc(graph);

      for (ScheduleNode *node : graph.GetTopoOrder()) {
        sc.Schedule(node);
      }

      ApplyScheduleOrder(region, sc);
    });
  }
}

// The per-kernel occupancy target -- the `max` of a misched
// `kernel <sig>/<min>,<max>` line -- for this function, if set. This is the
// Hierarchical scheduler's internal occupancy ceiling. Unlike an
// amdgpu-waves-per-eu attribute max, it is deliberately NOT written to the
// function, so it only lowers MFI's Occupancy (the scheduling target), never
// MFI's WavesPerEU.second (getMaxWavesPerEU) -- and it is the latter that
// AMDGPUAsmPrinter uses to pad reserved registers. So it steers scheduling
// without padding registers or cutting the waves the runtime launches; the
// final occupancy stays register-derived.
static std::optional<int>
GetPerKernelOccupancyTarget(const MachineFunction &mf) {
  const MachineInstrSchedulerConfig &cfg =
      MachineInstrSchedulerConfig::GetConfig();
  if (!cfg.HasConfig()) {
    return std::nullopt;
  }
  // Per-kernel `kernel .../<min>,<max>` max if present, else the global
  // all_kernels_occupancy max (mutually exclusive; at most one is ever set).
  return cfg.GetEffectiveMaxWavesPerEUForFunction(mf.getFunction());
}

// Compute the occupancy pass's starting ceiling and publish it to MFI. The
// starting point is MFI's current occupancy: the structural maximum
// (arch ∩ LDS ∩ launch bounds, ignoring registers) UNLESS a misched per-kernel
// `<min>,<max>` target lowered it at MFI construction. That per-kernel target is
// therefore already reflected in `ceiling` here and needs no separate handling.
// This additionally applies the occupancy.max_occ_above_input=X cap:
// min(current, input_occ + X), where input_occ is the min original register-only
// occupancy over all regions (the function's input occupancy). The final ceiling
// is clamped up to the launch floor (getMinWavesPerEU, which a misched `min` may
// have lowered) and written to MFI, so the occupancy pass and the length pass both
// see it. The DFS occupancy policy and decompose's outer DFS honor the lowered
// target (BFS-DP maximizes regardless). See OccupancyConfig.
static int ApplyOccupancyTargetCap(SIMachineFunctionInfo &mfi,
                                   const MachineFunction &mf,
                                   ArrayRef<RegionInfo> regions) {
  int ceiling = static_cast<int>(mfi.getOccupancy());
  const OccupancyConfig &occ_cfg = HierarchicalConfig::Get().occupancy;

  // Cap: occupancy.max_occ_above_input lowers the ceiling to input_occ + X.
  if (occ_cfg.max_occ_above_input.has_value() && !regions.empty()) {
    int input_occ = ceiling;
    for (const RegionInfo &r : regions) {
      input_occ = std::min(input_occ, r.GetOriginalRegisterOnlyOccupancy());
    }
    ceiling = std::min(ceiling, input_occ + *occ_cfg.max_occ_above_input);
    llvm::outs() << "\t(occupancy cap: input_occ=" << input_occ << " + "
                 << *occ_cfg.max_occ_above_input << " -> target " << ceiling
                 << ")\n";
  }

  // Cap: a misched per-kernel `max` lowers the ceiling to that absolute target.
  // With the MaxOccupancy pre-pass now honoring the same cap, MFI already sits at
  // this target by the time we get here, so this is a self-contained re-assertion
  // rather than the sole enforcement point.
  if (std::optional<int> per_kernel_target = GetPerKernelOccupancyTarget(mf)) {
    ceiling = std::min(ceiling, *per_kernel_target);
    llvm::outs() << "\t(per-kernel occupancy target: " << *per_kernel_target
                 << ")\n";
  }

  // Clamp up to the launch floor and publish to MFI. A no-op when no cap lowered
  // the ceiling below the current occupancy (limitOccupancy only ever lowers).
  // input_occ + X is always at or above the floor, so nothing here goes below it.
  LimitOccupancyAboveFloor(mfi, ceiling);
  return ceiling;
}

// The occupancy pass's starting limit: MFI's current occupancy, after
// checking that it is what it should be. Normally that is the structural max
// (the occupancy allowed by everything except registers: arch max, LDS,
// launch bounds). A per-kernel `<min>,<max>` target is honored by the
// MaxOccupancy pre-pass that runs first and lowers MFI to it, so the expected
// value is that target when one is set. Anything else means MFI was lowered
// without a matching reset, which is a fatal error.
static int CheckConfiguredOccupancyLimit(const SIMachineFunctionInfo &mfi,
                                         const MachineFunction &mf) {
  const GCNSubtarget &st =
      static_cast<const GCNSubtarget &>(mf.getSubtarget());

  // MFI's current occupancy, reset to the function's starting value before
  // scheduling.
  const int configured_limit = static_cast<int>(mfi.getOccupancy());

  // What it should be: the structural max, lowered to the per-kernel target
  // if one is set.
  const int non_register =
      GCNRegisterTracker::ComputeNonRegisterOccupancy(st, mf);
  const std::optional<int> per_kernel_target =
      GetPerKernelOccupancyTarget(mf);
  const int expected_limit = per_kernel_target.has_value()
                                 ? std::min(non_register, *per_kernel_target)
                                 : non_register;

  if (configured_limit != expected_limit) {
    report_fatal_error(
        "RunMaximizeOccupancyPass: MFI->getOccupancy() disagrees with "
        "ComputeNonRegisterOccupancy — something lowered the MFI value "
        "without a matching reset");
  }

  return configured_limit;
}

// Maximize-occupancy outer loop. See header for detail.
void ScheduleDAGHierarchicalScheduler::RunMaximizeOccupancyPass() {
  // Tag any DumpSubgraphDag output from this pass into the
  // "occupancy" subdir (no-op unless the option is set).
  SubgraphDagDumpPassScope dump_scope("occupancy");

  // MFI's occupancy before the pass, checked against what it should be.
  const int configured_limit = CheckConfiguredOccupancyLimit(*mfi_, MF);

  // TODO: Remove this temporary print once the pass is wired up.
  llvm::outs() << "\n=== Pass: MaximizeOccupancy === (configured_limit="
               << configured_limit << ")\n";

  // Effective starting ceiling: structural max, or capped to input_occ + X
  // when occupancy.max_occ_above_input is set. In
  // optimize_every_region_past_occupancy_target mode the ceiling is the
  // unreachable kAboveHardwareMaxOccupancy, so no region's starting order
  // ever meets it and the per-region skip never fires.
  int kernel_occupancy_so_far =
      HierarchicalConfig::Get()
              .occupancy.optimize_every_region_past_occupancy_target
          ? static_cast<int>(kAboveHardwareMaxOccupancy)
          : ApplyOccupancyTargetCap(*mfi_, MF, regions_);

  // How the searches ended, for the PASS RESULT lines. Skipped regions
  // aren't counted.
  OccupancyPassCounts counts;

  const OccupancyConfig &config = HierarchicalConfig::Get().occupancy;
  for (int sorted_index = 0;
       sorted_index < static_cast<int>(regions_.size()); ++sorted_index) {
    if (CanSkipRegion(sorted_index, kernel_occupancy_so_far)) {
      continue;
    }

    // Region heading printed before the per-region work so input:/output:
    // blocks below nest under it visually.
    const RegionInfo &region = regions_[sorted_index];
    llvm::outs() << "\n\tregion[" << sorted_index << "]: instrs="
                 << region.GetNumInstrs() << " orig_reg_occ="
                 << region.GetOriginalRegisterOnlyOccupancy() << "\n";

    // With time_per_instr_occupancy_us, the searches below share the region's
    // time. Otherwise, they don't get deadlines.
    const bool search_flat = !config.decompose || config.flat_search_first;
    const int num_steps = (search_flat ? 1 : 0) + (config.decompose ? 1 : 0) +
                          (config.peephole ? 1 : 0);
    RegionStepDeadlines step_deadlines(
        config.GetRegionTimeUs(region.GetNumInstrs()), num_steps);

    // At least one of the first two searches below runs, so this is always set
    // after them.
    std::optional<OccupancyPassRegionResult> search_result;

    // Search the whole region at once.
    if (search_flat) {
      search_result = ScheduleRegionForMaximumOccupancy(
          sorted_index, /*decompose=*/false, step_deadlines.Next());
      RecordOccupancySearchOutcomes(sorted_index, *search_result);
    }

    // Decompose the region and search it. If the search above ran and didn't
    // time out, it met the occupancy target or found the best order possible,
    // so decomposing can't help.
    const bool flat_search_finished =
        search_result.has_value() &&
        search_result->termination_cause != SearchTerminationCause::kTimedOut;
    if (config.decompose && !flat_search_finished) {
      search_result = ScheduleRegionForMaximumOccupancy(
          sorted_index, /*decompose=*/true, step_deadlines.Next());
      RecordOccupancySearchOutcomes(sorted_index, *search_result);
    }

    // Improve the order that the searches above found. There's nothing left to
    // improve if it meets the occupancy target or is the best order possible.
    const bool met_target = search_result->termination_cause ==
                            SearchTerminationCause::kPolicySatisfied;
    if (config.peephole && !flat_search_finished && !met_target) {
      // The peephole requires time_per_instr_occupancy_us, so there's always a
      // deadline.
      search_result = RunPeepholeOnRegion(sorted_index, *step_deadlines.Next());
      RecordOccupancySearchOutcomes(sorted_index, *search_result);
    }

    // Count how the region's last search ended.
    counts.Count(search_result->termination_cause);

    // Lower the kernel's occupancy target to the region's result, if
    // that is lower.
    kernel_occupancy_so_far =
        LowerKernelOccupancyTarget(kernel_occupancy_so_far, *search_result);
  }

  PrintOccupancyPassResult(counts, kernel_occupancy_so_far);
}

// Builds the region's graph and decides from the order it starts from
// whether the region needs searching. See the header.
bool ScheduleDAGHierarchicalScheduler::CanSkipRegion(
    int sorted_index, int kernel_occupancy_so_far) {
  const RegionInfo &region = regions_[sorted_index];
  const int original_register_only_occupancy =
      region.GetOriginalRegisterOnlyOccupancy();

  bool can_skip = false;
  WithRegionGraph(region, [&](ScheduleGraph &graph) {
    // The order the search would start from is the one the length pass
    // will also start from: the region's original order, or, with
    // enforce_ideal_memory_tiers, a different order that follows the tiers.
    // Its occupancy comes from Hier's register count, the one the search
    // uses and the length pass checks its target against.
    const GCNRegisterTracker &start_tracker =
        graph.GetInputScheduleConstructor().GetPressureTracker();
    const int start_register_only_occupancy =
        static_cast<int>(start_tracker.GetRegisterOnlyOccupancy());

    // Skip the region when its starting order already meets the running
    // kernel ceiling and isn't in the spill regime: searching it can't
    // raise the kernel's occupancy, and it has no spill to relieve.
    //
    // A spill-regime region at/above the ceiling is deliberately NOT
    // skipped: the occupancy search may still cut its register pressure /
    // spill area even though its occupancy is pinned.
    //
    // Skipping one region doesn't end the pass. The ceiling only goes down,
    // so a skipped region still meets the final ceiling, but later regions
    // still need checking: regions are sorted by the occupancy of their
    // original order, and with tiers a later region's starting order can
    // be worse than its original one.
    if (start_register_only_occupancy >= kernel_occupancy_so_far &&
        !start_tracker.IsPeakInSpillRegime()) {
      // Prints both occupancies (starting order and original order),
      // so places they disagree show up.
      llvm::outs() << "\tregion[" << sorted_index
                   << "]: SKIPPED (start_reg_only="
                   << start_register_only_occupancy
                   << " orig_reg_only=" << original_register_only_occupancy
                   << " >= kernel_so_far=" << kernel_occupancy_so_far
                   << ", not in spill regime)\n";
      can_skip = true;
    }
  });
  return can_skip;
}

// Builds the region's graph, searches it and applies the best order found.
// See the header.
ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult
ScheduleDAGHierarchicalScheduler::ScheduleRegionForMaximumOccupancy(
    int sorted_index, bool decompose, std::optional<SearchDeadline> deadline) {
  RegionInfo &region = regions_[sorted_index];

  // Tag any DumpSubgraphDag output from this region with its sorted
  // region[i] index, so dump files join back to the region's heading.
  SubgraphDagDumpRegionScope region_scope(sorted_index);
  SearchProgressRegionScope progress_scope(MF.getName(), sorted_index,
                                           region.GetNumInstrs());

  // Determine highest occupancy achievable for the region.
  std::optional<OccupancyPassRegionResult> search_result;
  WithRegionGraph(region, [&](ScheduleGraph &graph) {
    search_result =
        ScheduleRegionForMaximumOccupancy(region, graph, decompose, deadline);
  });
  return *search_result;
}

// Writes a searched region's search_outcomes.csv rows. See the header.
void ScheduleDAGHierarchicalScheduler::RecordOccupancySearchOutcomes(
    int sorted_index, const OccupancyPassRegionResult &result) {
  SearchOutcome occ_row;
  occ_row.function = MF.getName().str();
  occ_row.pass = "occ";
  occ_row.region = sorted_index;
  // A decompose region emits an "outer" summary row plus one "sub{n}"
  // row per subgraph; a plain region emits a single "region" row.
  occ_row.slot = result.subgraph_rows.empty() ? "region" : "outer";
  if (result.winner == "peephole") {
    occ_row.slot = "peephole";
  }
  occ_row.nodes = regions_[sorted_index].GetNumInstrs();
  occ_row.term_cause = result.termination_cause;
  occ_row.winner = result.winner;
  occ_row.bfs_pct = result.bfs_pct;
  occ_row.bfs_ms = result.bfs_ms;
  occ_row.dfs_ms = result.dfs_ms;
  occ_row.bfs_steps = result.bfs_steps;
  occ_row.dfs_steps = result.dfs_steps;
  // The CSV's orig_* columns hold the order the search started from.
  occ_row.orig_vgpr = result.start_vgpr;
  occ_row.orig_sgpr = result.start_sgpr;
  occ_row.fin_vgpr = result.fin_vgpr;
  occ_row.fin_sgpr = result.fin_sgpr;
  occ_row.orig_spill_area = result.start_spill_area;
  occ_row.fin_spill_area = result.fin_spill_area;
  // Compared with the order the search started from, like the columns
  // above.
  occ_row.improved = result.raw_all_factors_occupancy >
                     result.start_register_only_occupancy;
  RecordSearchOutcome(occ_row);

  // Per-subgraph rows (decompose only; empty otherwise). Per-search
  // outcome only — region-level pressure/improved totals stay on the
  // "outer" row above.
  for (size_t s = 0; s < result.subgraph_rows.size(); ++s) {
    const OccupancyPassRegionResult::SubgraphOutcome &subgraph_row =
        result.subgraph_rows[s];
    SearchOutcome sub_row;
    sub_row.function = occ_row.function;
    sub_row.pass = "occ";
    sub_row.region = sorted_index;
    sub_row.slot = "sub" + std::to_string(s);
    sub_row.nodes = subgraph_row.nodes;
    sub_row.term_cause = subgraph_row.termination_cause;
    sub_row.winner = subgraph_row.winner;
    sub_row.bfs_pct = subgraph_row.bfs_pct;
    sub_row.bfs_ms = subgraph_row.bfs_ms;
    sub_row.dfs_ms = subgraph_row.dfs_ms;
    sub_row.bfs_steps = subgraph_row.bfs_steps;
    sub_row.dfs_steps = subgraph_row.dfs_steps;
    RecordSearchOutcome(sub_row);
  }
}

// Lowers the kernel's occupancy target after a region's search. See the
// header.
int ScheduleDAGHierarchicalScheduler::LowerKernelOccupancyTarget(
    int kernel_occupancy_so_far, const OccupancyPassRegionResult &result) {
  // In optimize_every_region_past_occupancy_target mode the running ceiling
  // must stay at the unreachable kAboveHardwareMaxOccupancy, so skip both the
  // running-min update and the MFI tighten — every region runs the full
  // search and none is skipped or short-circuited.
  if (HierarchicalConfig::Get()
          .occupancy.optimize_every_region_past_occupancy_target) {
    return kernel_occupancy_so_far;
  }

  // Lowers the target to the region's all-factors occupancy, counted with
  // the register buffers (registers.vgpr_buffer / sgpr_buffer) as in use
  // and NOT clamped up to the launch floor.
  //
  // Not clamped, so the cross-region running min is on the same
  // register-driven scale as the skip check against each starting order's
  // register-only occupancy. Using the floor-clamped value here would make
  // the skip's threshold artificially high (a spill-regime region would
  // appear to be at the floor rather than below it), so the skip would
  // fail to fire and the pass would do wasted work on later regions that
  // can't raise the kernel's bottleneck. LimitOccupancyAboveFloor below
  // does its own clamp at the floor when updating MFI's target occupancy
  // -- so the compiler-side target value is never set below the launch
  // floor, even when this running min is.
  //
  // With the buffers, so the target counts registers the same way as
  // everything compared against it: the skip check (CanSkipRegion),
  // the occupancy search's score, and the length pass's occupancy check
  // (BoundsOnOccupancyFloor). Counted without them, the target could be
  // one the length pass's own starting order misses whenever a buffer is
  // set.
  //
  // OPEN QUESTION -- we may want to revisit this, or add a misched option
  // to switch between the two choices. The buffers are a safety margin,
  // not a better prediction: on average the register allocator uses about
  // Hier's bare count, occasionally 6-7 VGPRs more (the register allocation
  // study in sandbox/investigations/2026_11_30_register_allocation_regression).
  // The other choice is to count WITHOUT the buffers here AND in
  // BoundsOnOccupancyFloor. The two must change together, or the length
  // pass can start below its target. That choice gives a higher target
  // when a buffer is set, but lets the length pass use the buffer's
  // registers, so the buffer would protect only the occupancy search.
  //
  // Counting with the buffers trusts the buffer: the length pass uses the
  // room it allows, so a buffer too small for the kernel costs occupancy.
  // Example, minimod's target_pml with enforce_ideal_memory_tiers
  // (2026-12-07): with no buffer, the target was 7 and the length pass
  // ended at 36 VGPRs, which the allocator made 38 (occupancy 6). With
  // vgpr_buffer=2, the target was 6 and the length pass ended at 38 VGPRs,
  // which the allocator made 41 (occupancy 5). The allocator added 3 there,
  // so a buffer of 3 would likely have kept occupancy 6.
  const int kernel_occupancy_after_region = std::min(
      kernel_occupancy_so_far, result.buffered_all_factors_occupancy);
  llvm::outs() << "\t\tkernel_occupancy: " << kernel_occupancy_so_far
               << " -> " << kernel_occupancy_after_region << "\n";

  // Tighten MFI's occupancy limit immediately so the next region's
  // search sees the real running kernel ceiling (via
  // ScheduleConstructor::RegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget and
  // any other code that consults MFI->getOccupancy()).
  // limitOccupancy only lowers; the running target never rises, so this is
  // always a no-op or tightening.
  LimitOccupancyAboveFloor(*mfi_, kernel_occupancy_after_region);

  return kernel_occupancy_after_region;
}

// Counts one searched region under `cause`.
void ScheduleDAGHierarchicalScheduler::OccupancyPassCounts::Count(
    SearchTerminationCause cause) {
  ++attempted;
  switch (cause) {
    case SearchTerminationCause::kFullyExplored:
      ++fully_explored;
      break;
    case SearchTerminationCause::kTimedOut:
      ++timed_out;
      break;
    case SearchTerminationCause::kPolicySatisfied:
      ++policy_satisfied;
      break;
    case SearchTerminationCause::kNoImprovement:
      ++no_improvement;
      break;
  }
}

// Prints the occupancy pass's PASS RESULT lines.
void ScheduleDAGHierarchicalScheduler::PrintOccupancyPassResult(
    const OccupancyPassCounts &counts, int kernel_occupancy) const {
  const int total_regions = static_cast<int>(regions_.size());
  const int skipped_count = total_regions - counts.attempted;
  llvm::outs() << "\n\tPASS RESULT: kernel_occupancy=" << kernel_occupancy
               << " (MFI->Occupancy now " << mfi_->getOccupancy() << ")\n"
               << "\t\tregions: total=" << total_regions
               << " attempted=" << counts.attempted
               << " skipped=" << skipped_count << "\n";

  if (counts.attempted > 0) {
    // Percent-of-attempted for each termination bucket. timed_out
    // last because the user reads it as the "bad outcome" anchor.
    auto pct = [&](int count) {
      return (count * 100) / counts.attempted;
    };
    llvm::outs() << "\t\tattempted breakdown: fully_explored="
                 << counts.fully_explored << " ("
                 << pct(counts.fully_explored) << "%)"
                 << " policy_satisfied=" << counts.policy_satisfied
                 << " (" << pct(counts.policy_satisfied) << "%)"
                 << " no_improvement=" << counts.no_improvement
                 << " (" << pct(counts.no_improvement) << "%)"
                 << " timed_out=" << counts.timed_out
                 << " (" << pct(counts.timed_out) << "%)\n";
  }
}

// Pre-search per-region telemetry: shape of the region the DFS is
// about to schedule. Emits an `input:` block with grouped sub-keys
// (pressure / length / ilp / graph / subgraphs). `header_indent` is
// the column of the `input:` header line; sub-keys are nested one
// tab deeper, and subgraph items one tab deeper again.
static void PrintPreScheduleInfo(const ScheduleGraph &graph,
                                 const ScheduleConstructor &input,
                                 StringRef header_indent) {
  const GCNRegPressure &input_peak =
      input.GetPressureTracker().GetPeakPressure();
  const std::string key_indent = (header_indent + "\t").str();
  llvm::outs()
      << header_indent << "input:\n"
      << key_indent << "pressure: vgpr="
      << input_peak.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts())
      << " sgpr=" << input_peak.getSGPRNum()
      << " reg_only_occ="
      << input.GetPressureTracker().GetRegisterOnlyOccupancy()
      << " all_factors_occ="
      << input.GetPressureTracker().GetAllFactorsRegionOnlyOccupancy()
      << " spill_area="
      << input.GetPressureTracker().GetVGPRSpillArea()
      << "\n"
      << key_indent << "length:   cycles="
      << input.GetLengthTracker().GetCurrentCycle()
      << " floor=" << graph.GetGraphLengthFloor() << "\n"
      << key_indent << "ilp:      score="
      << input.GetIlpTracker().GetIlpScore() << "\n"
      << key_indent << "graph:    nodes=" << graph.NumSchedulingUnits()
      << " critical_path=" << graph.GetCriticalPathLength() << "\n";
  graph.PrintSubgraphInfos(llvm::outs(), key_indent);
}

// Post-search per-region telemetry: shape of the schedule DFS
// produced. Emits an `output:` block with grouped sub-keys
// (pressure / length / ilp / search / rates). `header_indent` is
// the column of the `output:` header line; sub-keys are nested one
// tab deeper.
template <typename PolicyT>
static void PrintDfsPostScheduleInfo(const ScheduleGraph &graph,
                                  const ScheduleConstructor &dfs_best,
                                  const DfsSearch<PolicyT> &search,
                                  bool order_changed,
                                  StringRef header_indent) {
  const GCNRegPressure &dfs_peak =
      dfs_best.GetPressureTracker().GetPeakPressure();
  const std::string key_indent = (header_indent + "\t").str();
  llvm::outs()
      << header_indent << "output:\n"
      << key_indent << "pressure: vgpr="
      << dfs_peak.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts())
      << " sgpr=" << dfs_peak.getSGPRNum()
      << " reg_only_occ="
      << dfs_best.GetPressureTracker().GetRegisterOnlyOccupancy()
      << " all_factors_occ="
      << dfs_best.GetPressureTracker().GetAllFactorsRegionOnlyOccupancy()
      << " spill_area="
      << dfs_best.GetPressureTracker().GetVGPRSpillArea()
      << "\n"
      << key_indent << "length:   cycles="
      << dfs_best.GetLengthTracker().GetCurrentCycle()
      << " floor=" << graph.GetGraphLengthFloor() << "\n"
      << key_indent << "ilp:      score="
      << dfs_best.GetIlpTracker().GetIlpScore() << "\n"
      // `search:` carries 8 metrics — too wide for one line. Split into
      // counters (line 1) and boolean flags (line 2). The continuation
      // uses 10 spaces of within-line padding so values stack visually
      // under `calls=` — these spaces are alignment, not indentation
      // (the indent tabs come from key_indent).
      << key_indent << "search:   calls=" << search.ScheduleCallCount().lifetime
      << " length_prunes="
      << search.LengthHistoryPruneCount().lifetime
      << " pressure_prunes="
      << search.PressureHistoryPruneCount().lifetime
      << " complete_schedules=" << search.CompleteSchedulesCount()
      << " best_updates=" << search.BestUpdatesCount()
      << " llvm_verif_rejects=" << search.LlvmTrackerRejectionsCount()
      << "\n"
      << key_indent << "          timed_out="
      << (search.RegionTimedOut() ? "yes" : "no")
      << " length_cap_hit="
      << (search.LengthHistoryMemoryCapHit().lifetime ? "yes" : "no")
      << " pressure_cap_hit="
      << (search.PressureHistoryMemoryCapHit().lifetime ? "yes" : "no")
      << "\n";

  // rates: per-region throughput so cross-scheduler comparisons
  // aren't sensitive to total budget. When elapsed rounds to zero
  // (trivially-small regions that complete in <1ms), the rate is
  // undefined — emit a "-" placeholder so the elapsed measurement
  // is still visible.
  int64_t region_elapsed_ms = search.GetRegionElapsedMs();
  int64_t schedule_calls = search.ScheduleCallCount().lifetime;
  llvm::outs() << key_indent << "rates:    ";
  if (region_elapsed_ms > 0) {
    double calls_per_sec = schedule_calls / (region_elapsed_ms / 1000.0);
    llvm::outs() << "calls/s=" << calls_per_sec;
  } else {
    llvm::outs() << "calls/s=-";
  }
  llvm::outs() << " elapsed_ms=" << region_elapsed_ms
               << " order_changed=" << (order_changed ? "yes" : "no")
               << "\n";
}

// Prints the flat-path BFS-DP log rows (output / rates / timeout-fraction) for
// one occupancy search. Passed as RunOccupancySearch's bfs_after_run on the flat
// path; decompose passes a no-op. winner/bfs_pct are stamped by the dispatcher.
static void PrintBfsDpPostScheduleInfo(const ScheduleGraph &graph,
                                       BfsDpSearch &search,
                                       const SearchResult &result) {
  llvm::outs() << "\t\toutput: (BFS-DP) found_improvement="
               << result.schedule.has_value() << "\n";

  // Symmetric with the DFS "rates:" line (PrintDfsPostScheduleInfo): surface
  // BFS-DP's own step count (VisitSuccessor probes) and wall-clock so the two
  // searches are directly comparable. bfs_steps/bfs_ms are stamped in Run().
  if (result.bfs_steps.has_value() && result.bfs_ms.has_value()) {
    int steps = *result.bfs_steps;
    int ms = *result.bfs_ms;
    llvm::outs() << "\t\t\trates:    ";
    if (ms > 0) {
      llvm::outs() << "steps/s=" << (steps / (ms / 1000.0));
    } else {
      llvm::outs() << "steps/s=-";
    }
    llvm::outs() << " elapsed_ms=" << ms << " steps=" << steps << "\n";
  }

  if (result.termination_cause == SearchTerminationCause::kTimedOut) {
    // The BFS expands one partition-dag layer per graph node, so the
    // all-scheduled sink sits at depth graph.Size(). Layers completed
    // before the budget fired, over that depth, is the approximate
    // fraction of the search that was explored. Floating-point on
    // purpose: a timeout typically fires only a few layers into a
    // large graph, where integer division would round to 0.
    int levels_explored = search.GetLevelsExplored();
    int total_levels = graph.Size();
    double percent_explored =
        total_levels > 0
            ? (100.0 * levels_explored) / total_levels
            : 0.0;
    // Fixed-point: raw_ostream's operator<<(double) prints %e
    // (scientific), unreadable for a percentage.
    llvm::outs() << "\t\t\ttimed out: explored ~"
                 << llvm::format("%.2f", percent_explored)
                 << "% of levels (" << levels_explored << "/"
                 << total_levels << ")\n";
  }
}

// Decompose the region using the formation strategy and mode selected in
// misched.txt. Schedule each subgraph independently, then add edges that
// preserve its instruction order during the search over the whole region.
//
// DecomposeAndScheduleOptions::Make configures the two searches. Within
// each subgraph, use continuous occupancy and the inner search and timeout
// settings. For the region, use the configured occupancy policy, search and
// timeouts. In recursive mode, only the top level uses the region settings.
//
// The region's BFS-DP search can return no schedule if no order beats its
// initial score. The DFS fallback runs only on a timeout.
//
// If there's a deadline, the searches share the time until then, instead of
// using the configured timeouts (see DecomposeTimeShares). Recursive mode
// doesn't support that.
static SearchResult
RunOccupancyRegionWithDecompose(ScheduleGraph &graph, const LiveIntervals &lis,
                                std::optional<SearchDeadline> deadline) {
  const OccupancyConfig &occ = HierarchicalConfig::Get().occupancy;
  if (occ.decompose_recursive) {
    // Recursive: cap each level at decompose_max_parts subgraphs and recurse
    // to leaves. The install mode comes from the configured formation.
    FormationConfig formation = occ.formation;
    formation.min_cut.max_parts = occ.decompose_max_parts; // subgraphs/level cap
    SearchResult result = RecursiveDecomposeAndSchedule(
        graph, lis, formation, occ.policy, occ.search,
        occ.SearchTimeoutOrUnlimited(), occ.FallbackTimeoutOrUnlimited(),
        occ.inner_search, occ.InnerSearchTimeoutOrUnlimited(),
        occ.InnerFallbackTimeoutOrUnlimited());
    llvm::outs() << "\t\toutput: (Decompose-recursive) found_improvement="
                 << result.schedule.has_value() << "\n";
    return result;
  }

  // Forming the subgraphs counts toward their time too.
  std::optional<DecomposeTimeShares> time_shares;
  if (deadline.has_value()) {
    time_shares.emplace(*deadline, graph.NumRealInstructions());
  }
  DecomposeAndScheduleOptions opts = DecomposeAndScheduleOptions::Make(
      lis, occ.formation, occ.policy, occ.search,
      occ.SearchTimeoutOrUnlimited(), occ.FallbackTimeoutOrUnlimited(),
      occ.inner_search, occ.InnerSearchTimeoutOrUnlimited(),
      occ.InnerFallbackTimeoutOrUnlimited(), time_shares);
  SearchResult result = DecomposeAndSchedule(graph, opts);
  llvm::outs() << "\t\toutput: (Decompose) found_improvement="
               << result.schedule.has_value() << "\n";
  return result;
}

// Run the occupancy search selected in misched.txt without applying an
// instruction order. With decomposition, each subgraph gets its own search
// before the region search. Otherwise, search the whole region directly
// using DFS, BFS-DP or BFS-DP with a DFS fallback.
SearchResult ScheduleDAGHierarchicalScheduler::SearchRegionForMaximumOccupancy(
    ScheduleGraph &graph, bool decompose,
    std::optional<SearchDeadline> deadline) {
  const ScheduleConstructor &input_schedule_constructor =
      graph.GetInputScheduleConstructor();
  PrintPreScheduleInfo(graph, input_schedule_constructor, "\t\t");

  const OccupancyConfig &occupancy_config =
      HierarchicalConfig::Get().occupancy;
  if (decompose) {
    return RunOccupancyRegionWithDecompose(graph, *LIS, deadline);
  }

  // Form subgraphs once so the primary search and any DFS fallback see
  // the same graph. FormSubgraphs does nothing for the kNone strategy.
  //
  // BFS-DP relies on being able to optimize register pressure independently
  // in each partition. Critical paths can span partitions, so the length
  // pass uses DFS exclusively.
  //
  // With flat_search_first, occupancy.formation is only for decompose. This is
  // the flat search, so it gets no subgraphs.
  const FormationConfig &subgraph_formation = occupancy_config.formation;
  const SubgraphFormationStrategy strategy =
      occupancy_config.flat_search_first ? SubgraphFormationStrategy::kNone
                                         : subgraph_formation.strategy;
  FormSubgraphs(graph,
                SubgraphFormationPolicy::FromStrategy(
                    strategy, subgraph_formation.min_cut),
                subgraph_formation.mode);

  // For DFS alone, a per-instruction budget overrides the fixed timeout
  // with the time until the deadline. The DFS fallback
  // after a BFS-DP timeout always uses its own fixed budget.
  std::optional<int64_t> timeout_us =
      occupancy_config.SearchTimeoutOrUnlimited();
  if (deadline.has_value()) {
    timeout_us = GetTimeLeftUs(*deadline);
  }
  return RunOccupancySearch(
      /*kind=*/occupancy_config.search,
      /*policy=*/occupancy_config.policy, graph, *LIS,
      /*primary_timeout_us=*/timeout_us,
      /*fallback_timeout_us=*/occupancy_config.FallbackTimeoutOrUnlimited(),
      /*seed_from_input=*/true,
      /*bfs_after_run=*/
      [&](BfsDpSearch &search, SearchResult &r) {
        PrintBfsDpPostScheduleInfo(graph, search, r);
      },
      /*dfs_after_run=*/
      [&](auto &search, SearchResult &r) {
        search.LogProgress("occupancy");
        // DFS always populates schedule (best is seeded with input).
        const bool changed = input_schedule_constructor.GetScheduleOrder() !=
                             r.schedule->GetScheduleOrder();
        PrintDfsPostScheduleInfo(graph, *r.schedule, search, changed, "\t\t");
      });
}

// Collect the sub0, sub1, ... rows for search_outcomes.csv in formation
// order. Only decomposition runs ScheduleSubgraph and sets schedule_result.
// A region searched directly can have subgraphs but has no subgraph rows.
static void CaptureSubgraphOutcomes(
    const ScheduleGraph &graph,
    ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult &result) {
  for (const std::unique_ptr<SubgraphInfo> &info :
       graph.GetSubgraphInfos()) {
    if (!info->schedule_result.has_value()) {
      continue;
    }
    const SubgraphScheduleResult &subgraph_result = *info->schedule_result;
    result.subgraph_rows.push_back(
        {/*nodes=*/static_cast<int>(info->members.size()),
         subgraph_result.termination_cause, subgraph_result.winner,
         subgraph_result.bfs_pct, subgraph_result.bfs_ms,
         subgraph_result.dfs_ms, subgraph_result.bfs_steps,
         subgraph_result.dfs_steps});
  }
}

// Collect the applied order's occupancy for the kernel target calculation.
// Record register pressure before and after the search and keep the search
// statistics even when BFS-DP returned no schedule.
static ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult
CaptureOccupancyPassRegionResult(const ScheduleGraph &graph,
                                 const SearchResult &search_result,
                                 const ScheduleConstructor &applied) {
  ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult result{};
  const GCNRegisterTracker &input_tracker =
      graph.GetInputScheduleConstructor().GetPressureTracker();
  const GCNRegisterTracker &applied_tracker = applied.GetPressureTracker();
  const bool unified_vgpr_file = graph.GetSubtarget().hasGFX90AInsts();

  result.start_register_only_occupancy =
      static_cast<int>(input_tracker.GetRegisterOnlyOccupancy());
  result.start_vgpr =
      input_tracker.GetPeakPressure().getVGPRNum(unified_vgpr_file);
  result.start_sgpr = input_tracker.GetPeakPressure().getSGPRNum();
  result.start_spill_area = input_tracker.GetVGPRSpillArea();

  result.raw_all_factors_occupancy =
      applied_tracker.GetAllFactorsRegionOnlyOccupancy();
  result.buffered_all_factors_occupancy =
      applied_tracker.GetBufferedAllFactorsRegionOnlyOccupancy();
  result.launch_floor_clamped_all_factors_occupancy =
      applied_tracker.GetLaunchFloorClampedAllFactorsRegionOnlyOccupancy();
  result.in_spill_regime = applied_tracker.IsPeakInSpillRegime();
  result.fin_vgpr =
      applied_tracker.GetPeakPressure().getVGPRNum(unified_vgpr_file);
  result.fin_sgpr = applied_tracker.GetPeakPressure().getSGPRNum();
  result.fin_spill_area = applied_tracker.GetVGPRSpillArea();

  result.termination_cause = search_result.termination_cause;
  result.winner = search_result.winner;
  result.bfs_pct = search_result.bfs_pct;
  result.bfs_ms = search_result.bfs_ms;
  result.dfs_ms = search_result.dfs_ms;
  result.bfs_steps = search_result.bfs_steps;
  result.dfs_steps = search_result.dfs_steps;
  CaptureSubgraphOutcomes(graph, result);
  return result;
}

// Search the graph built by RunMaximizeOccupancyPass for this region, apply
// the chosen instruction order and report the occupancy it achieved.
ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult
ScheduleDAGHierarchicalScheduler::ScheduleRegionForMaximumOccupancy(
    RegionInfo &region, ScheduleGraph &graph, bool decompose,
    std::optional<SearchDeadline> deadline) {
  const SearchResult search_result =
      SearchRegionForMaximumOccupancy(graph, decompose, deadline);

  // If BFS-DP returns no schedule, apply the graph's input order. Usually
  // the instructions are already in that order, but enforce_ideal_memory_tiers
  // can change the graph's input order before the search starts.
  const ScheduleConstructor &applied =
      search_result.schedule ? *search_result.schedule
                             : graph.GetInputScheduleConstructor();
  ApplyScheduleOrder(region, applied);
  return CaptureOccupancyPassRegionResult(graph, search_result, applied);
}

// Runs the peephole on a region and applies the result. See the header.
ScheduleDAGHierarchicalScheduler::OccupancyPassRegionResult
ScheduleDAGHierarchicalScheduler::RunPeepholeOnRegion(int sorted_index,
                                                      SearchDeadline deadline) {
  RegionInfo &region = regions_[sorted_index];
  const int time_per_instr_us =
      *HierarchicalConfig::Get().occupancy.time_per_instr_us;

  std::optional<OccupancyPassRegionResult> result;
  WithRegionGraph(region, [&](ScheduleGraph &graph) {
    const SearchResult search_result =
        RunPeephole(graph, *LIS, time_per_instr_us, deadline);
    ApplyScheduleOrder(region, *search_result.schedule);
    result = CaptureOccupancyPassRegionResult(graph, search_result,
                                              *search_result.schedule);
  });
  return *result;
}

void ScheduleDAGHierarchicalScheduler::
    LowerOccupancyTargetToSimulatedAllocation() {
  const RegisterCounts counts = SimulateAllocation();
  const RegisterOccupancyModel &model =
      RegisterOccupancyModel::GetConfigured(MF.getSubtarget<GCNSubtarget>());
  const int waves = model.GetAllocatedOccupancy(counts.vgprs, counts.sgprs);

  const int old_target = static_cast<int>(mfi_->getOccupancy());
  LimitOccupancyAboveFloor(*mfi_, waves);
  llvm::outs() << "\tsimulated_allocation: vgprs=" << counts.vgprs
               << " sgprs=" << counts.sgprs
               << " occupancy_target: " << old_target << " -> "
               << mfi_->getOccupancy() << "\n";
}

// Outer loop of the length pass. See header.
void ScheduleDAGHierarchicalScheduler::RunLengthPass() {
  // Tag any DumpSubgraphDag output from this pass into the "length"
  // subdir (no-op unless the option is set).
  SubgraphDagDumpPassScope dump_scope("length");

  // Resolve direction once at the top. The per-region dispatch reads
  // the same config policy again for its own switch — a redundant cheap
  // read; both see the same value (the config is static for the run).
  const bool is_max =
      HierarchicalConfig::Get().length.policy == LengthPolicy::kMax;
  StringRef pass_name = is_max ? "MaximizeLength" : "MinimizeLength";

  llvm::outs() << "\n=== Pass: " << pass_name << " === (" << regions_.size()
               << " regions)\n";

  int regions_improved = 0;
  int regions_at_floor = 0;
  int regions_timed_out = 0;
  int regions_unchanged = 0;

  for (size_t i = 0; i < regions_.size(); ++i) {
    // Region heading printed before the per-region work so input:/
    // phase blocks below nest under it visually.
    llvm::outs() << "\n\tregion[" << i
                 << "]: instrs=" << regions_[i].GetNumInstrs() << "\n";
    SubgraphDagDumpRegionScope region_scope(static_cast<int>(i));
    SearchProgressRegionScope progress_scope(MF.getName(), static_cast<int>(i),
                                             regions_[i].GetNumInstrs());
    LengthRegionStats stats = ScheduleRegionForLengthPass(regions_[i]);

    // Direction-aware "improved": min wants shorter, max wants longer.
    bool improved = is_max
                        ? (stats.output_length > stats.input_length)
                        : (stats.output_length < stats.input_length);
    SearchOutcome len_row;
    len_row.function = MF.getName().str();
    len_row.pass = "len";
    len_row.region = static_cast<int>(i);
    len_row.slot = "region";
    len_row.nodes = stats.nodes;
    len_row.term_cause = stats.timed_out ? SearchTerminationCause::kTimedOut
                                         : SearchTerminationCause::kFullyExplored;
    len_row.winner = "dfs";
    len_row.dfs_ms = stats.dfs_ms;
    len_row.dfs_steps = stats.dfs_steps;
    len_row.orig_vgpr = stats.orig_vgpr;
    len_row.orig_sgpr = stats.orig_sgpr;
    len_row.fin_vgpr = stats.fin_vgpr;
    len_row.fin_sgpr = stats.fin_sgpr;
    len_row.orig_spill_area = stats.orig_spill_area;
    len_row.fin_spill_area = stats.fin_spill_area;
    len_row.orig_len = stats.input_length;
    len_row.fin_len = stats.output_length;
    len_row.improved = improved;
    RecordSearchOutcome(len_row);
    if (improved) {
      ++regions_improved;
    } else {
      ++regions_unchanged;
    }
    // at_floor is a length-MIN concept (the graph length floor is a
    // lower bound; hitting it means the schedule is provably optimal).
    // Length-MAX has no comparable bound in use here, so skip the
    // counter in max mode.
    if (!is_max && stats.output_length == stats.floor) {
      ++regions_at_floor;
    }
    if (stats.timed_out) {
      ++regions_timed_out;
    }
  }

  llvm::outs() << "\n\tPASS RESULT: regions=" << regions_.size()
               << " improved=" << regions_improved
               << " unchanged=" << regions_unchanged;
  if (!is_max) {
    llvm::outs() << " at_floor=" << regions_at_floor;
  }
  llvm::outs() << " timed_out=" << regions_timed_out << "\n";
}

// Per-iteration log entry, buffered during the outer loop so we
// can choose to emit per-iteration lines only when the loop ran
// more than one iteration.
struct LengthPassIterationLog {
  int target;
  int result_length;
  int64_t elapsed_ms;
  int64_t schedule_calls;
  int64_t length_history_prunes;
  int64_t pressure_history_prunes;
  bool length_history_cap_hit;
  bool pressure_history_cap_hit;
  bool timed_out;
};

// Snapshot the search's current-run stats plus per-iteration
// context into a log entry. Reads .current_run on every dual
// counter / flag so the captured values reflect just the
// iteration that just finished.
template <typename PolicyT>
static LengthPassIterationLog CaptureIterationLog(
    int target, int result_length, const DfsSearch<PolicyT> &search) {
  LengthPassIterationLog log;
  log.target = target;
  log.result_length = result_length;
  log.elapsed_ms = search.GetCurrentRunElapsedMs();
  log.schedule_calls = search.ScheduleCallCount().current_run;
  log.length_history_prunes =
      search.LengthHistoryPruneCount().current_run;
  log.pressure_history_prunes =
      search.PressureHistoryPruneCount().current_run;
  log.length_history_cap_hit =
      search.LengthHistoryMemoryCapHit().current_run;
  log.pressure_history_cap_hit =
      search.PressureHistoryMemoryCapHit().current_run;
  log.timed_out = search.RunTimedOut() || search.RegionTimedOut();
  return log;
}

// Print buffered per-iteration log entries when there were more
// than one. Single-iteration runs are skipped — the per-iteration
// values would duplicate what the subsequent `output:` block shows.
// `indent` is the column for the `iter[N]:` lines themselves.
static void MaybePrintIterationLogs(
    ArrayRef<LengthPassIterationLog> logs, StringRef indent) {
  if (logs.size() <= 1) {
    return;
  }
  for (size_t i = 0; i < logs.size(); ++i) {
    const auto &e = logs[i];
    double calls_per_sec =
        (e.elapsed_ms > 0)
            ? (e.schedule_calls / (e.elapsed_ms / 1000.0))
            : 0.0;
    llvm::outs()
        << indent << "iter[" << i << "]: target=" << e.target
        << " result=" << e.result_length
        << " calls=" << e.schedule_calls
        << " calls/s=" << calls_per_sec
        << " elapsed_ms=" << e.elapsed_ms
        << " length_prunes=" << e.length_history_prunes
        << " pressure_prunes=" << e.pressure_history_prunes
        << " length_cap_hit=" << (e.length_history_cap_hit ? "yes" : "no")
        << " pressure_cap_hit="
        << (e.pressure_history_cap_hit ? "yes" : "no")
        << " timed_out="
        << (e.timed_out ? "yes" : "no")
        << "\n";
  }
}

// Print the `summary:` line for the iterative phase, summarizing how
// the outer loop terminated. `indent` is the column for the line.
static void PrintIterativePhaseSummary(StringRef indent, int iterations_run,
                                       StringRef terminated_via,
                                       int final_target) {
  llvm::outs() << indent << "summary:  iterations=" << iterations_run
               << " terminated_via=" << terminated_via;
  if (terminated_via == "feasible") {
    llvm::outs() << " final_target=" << final_target;
  }
  llvm::outs() << "\n";
}

// Phase 1 helper: target-feasibility iteration. Only runs with
// length.exact_target_search.
//
// Looks for the shortest schedule by asking a series of yes/no questions: is
// there an order that is at most `target` cycles long? The target is chosen by
// binary search between the static graph floor and input_length-1. If the
// answer is yes, the order goes into `best_schedule_constructor` and the next
// target is shorter. If it's no, the next target is longer.
//
// Asking for a much shorter order than the best one so far lets the search give
// up on a partial order early, as soon as it can't finish by the target. The
// plain search can only ask for one cycle less than its best.
//
// All tries share one per-region time limit. Each gets the time left divided by
// the most tries that can still be needed. For example, 60 possible lengths
// need at most 6 tries, because each one rules out about half of them, so with
// 10 s the first try gets 10 / 6 = 1.7 s. Time a try doesn't use goes to the
// later ones.
//
// A try that runs out of time counts as a no, although the target may be
// possible. So the result isn't always the shortest schedule. The plain search
// that follows can still find a shorter one.
//
// No-op when the range is empty (input_length <= floor).
template <typename Policy>
static void RunIterativeLengthMinPhase(
    ScheduleGraph &graph, const LiveIntervals &lis,
    const ScheduleConstructor &input_schedule_constructor,
    ScheduleConstructor &best_schedule_constructor,
    const FinishedOrderCheck &finished_order_check, bool &any_timed_out,
    int64_t &dfs_ms, int64_t &dfs_steps) {
  const int floor = graph.GetGraphLengthFloor();
  const int input_length =
      input_schedule_constructor.GetLengthTracker().GetCurrentCycle();

  // Runs over the already-formed graph: formation happened once for the
  // whole region (in ScheduleRegionForLengthPass) before either phase
  // started; the searches never form. Budget: per-instruction (region_size *
  // rate) when set, else the flat length.search.timeout.
  const LengthConfig &length_config = HierarchicalConfig::Get().length;
  const std::optional<int64_t> time_limit_us = length_config.EffectiveTimeout(
      graph.Size(), length_config.SearchTimeoutOrUnlimited());
  DfsSearch<Policy> iter_search(graph, lis, time_limit_us);

  iter_search.SetFinishedOrderCheck(finished_order_check);

  // Default outcome before any iteration runs:
  //   - "input_optimal" when the loop range is empty (input_length
  //     already at the floor, search would have no room to improve).
  //   - "infeasible" otherwise — overridden when a target is
  //     feasible or a try times out, and stays as "infeasible" iff
  //     every target tried was ruled out.
  StringRef terminated_via =
      (input_length <= floor) ? "input_optimal" : "infeasible";
  int final_target = -1;
  int iterations_run = 0;
  SmallVector<LengthPassIterationLog, 8> iter_logs;

  // Phase header at level 2 (\t\t). Iter / output: / summary: lines
  // below are level 3 (one tab deeper).
  llvm::outs() << "\t\ttarget_iteration:\n";

  // The lengths that are still possible answers.
  int shortest = floor;
  int longest = input_length - 1;

  while (shortest <= longest) {
    const int target = shortest + (longest - shortest) / 2;

    // Halving n lengths until none are left takes floor(log2(n)) + 1 tries.
    const int most_tries_left = Log2_32(longest - shortest + 1) + 1;
    std::optional<int64_t> try_limit_us;
    if (time_limit_us.has_value()) {
      const int64_t time_left_us = std::max<int64_t>(
          *time_limit_us - iter_search.GetRegionElapsedUs(), 0);
      try_limit_us = time_left_us / most_tries_left;
    }

    iter_search.ResetForExactTarget(target, try_limit_us);
    // DfsSearch::Run always populates SearchResult::schedule, so the
    // deref is unconditional here.
    ScheduleConstructor result = std::move(*iter_search.Run().schedule);
    ++iterations_run;

    const int result_length =
        result.GetLengthTracker().GetCurrentCycle();
    iter_logs.push_back(
        CaptureIterationLog(target, result_length, iter_search));

    if (result_length <= target) {
      best_schedule_constructor = result;
      terminated_via = "feasible";
      final_target = target;
      longest = result_length - 1;
      continue;
    }

    if (iter_logs.back().timed_out) {
      any_timed_out = true;
      // Keep "feasible" if a longer target already worked.
      if (final_target < 0) {
        terminated_via = "timeout";
      }
    }
    shortest = target + 1;
  }

  // Accumulate this phase's DFS throughput (lifetime totals over all
  // iterations). Guard on iterations_run: with an empty target range
  // iter_search never ran, so its stopwatch was never started.
  if (iterations_run > 0) {
    iter_search.LogProgress("length_exact_target");
    dfs_ms += iter_search.GetRegionElapsedMs();
    dfs_steps += iter_search.ScheduleCallCount().lifetime;
  }

  bool iter_changed =
      input_schedule_constructor.GetScheduleOrder() !=
      best_schedule_constructor.GetScheduleOrder();

  MaybePrintIterationLogs(iter_logs, "\t\t\t");
  PrintDfsPostScheduleInfo(graph, best_schedule_constructor, iter_search,
                        iter_changed, "\t\t\t");
  PrintIterativePhaseSummary("\t\t\t", iterations_run, terminated_via,
                             final_target);
}

// Phase 2 helper: plain min-search on a fresh DfsSearch with its
// own per-region budget. The target ceiling is the tighter of
// input_length and any improvement iteration just produced —
// i.e., the current outer best's length. Plain's policy bound
// then comes out at min(ceiling, plain_seed_best.length - 1),
// giving aggressive pruning right out of the gate when iteration
// improved.
//
// When iteration timed out (or walked the full range without
// finding feasibility), this gives plain an untouched per-region
// budget — the no-regression-vs-plain fallback. When iteration
// is off, this is the only search that runs. Updates outer best
// only on strict improvement so iteration's optimum isn't
// overwritten by an equivalent plain result.
template <typename Policy>
static void RunPlainLengthMinPhase(
    ScheduleGraph &graph, const LiveIntervals &lis,
    const ScheduleConstructor &input_schedule_constructor,
    ScheduleConstructor &best_schedule_constructor,
    const FinishedOrderCheck &finished_order_check, bool &any_timed_out,
    int64_t &dfs_ms, int64_t &dfs_steps) {
  // Runs over the already-formed graph (formation done once per region
  // by ScheduleRegionForLengthPass). Budget: per-instruction when set, else
  // the flat length.search.timeout.
  const LengthConfig &length_config = HierarchicalConfig::Get().length;
  DfsSearch<Policy> plain_search(
      graph, lis,
      length_config.EffectiveTimeout(graph.Size(),
                                     length_config.SearchTimeoutOrUnlimited()));
  plain_search.SetFinishedOrderCheck(finished_order_check);
  int plain_target =
      best_schedule_constructor.GetLengthTracker().GetCurrentCycle();
  plain_search.ResetForReuse(plain_target);
  // DfsSearch::Run always populates SearchResult::schedule.
  ScheduleConstructor plain_result = std::move(*plain_search.Run().schedule);
  plain_search.LogProgress("length_plain");
  if (plain_result.IsBetterThan(best_schedule_constructor,
                                 Policy::kScoreRecipe)) {
    best_schedule_constructor = plain_result;
  }
  dfs_ms += plain_search.GetRegionElapsedMs();
  dfs_steps += plain_search.ScheduleCallCount().lifetime;

  bool changed =
      input_schedule_constructor.GetScheduleOrder() !=
      best_schedule_constructor.GetScheduleOrder();

  // Phase header at level 2 (\t\t). The output: block below is level 3.
  llvm::outs() << "\t\tplain_search:\n";
  PrintDfsPostScheduleInfo(graph, best_schedule_constructor, plain_search,
                        changed, "\t\t\t");

  if (plain_search.RegionTimedOut()) {
    any_timed_out = true;
  }
}

// Per-region per-policy worker. Templated on the length-min policy
// so we can instantiate one copy per length-min LengthPolicy
// variant and dispatch at runtime from ScheduleRegionForLengthPass.
// Runs DFS in two phases — target-feasibility iteration if
// length.exact_target_search is on, then always-on plain min-search —
// and writes the chosen schedule into
// `best_schedule_constructor`. `any_timed_out` aggregates the
// per-region timeout from either phase. The length-max path uses a
// dedicated worker (RunMaximizeLengthForRegion) — not this one.
// Both phases ask `finished_order_check` about better orders, unless it's
// empty.
template <typename Policy>
static void RunMinimizeLengthForRegionWithPolicy(
    ScheduleGraph &graph, const LiveIntervals &lis,
    const ScheduleConstructor &input_schedule_constructor,
    ScheduleConstructor &best_schedule_constructor,
    const FinishedOrderCheck &finished_order_check, bool &any_timed_out,
    int64_t &dfs_ms, int64_t &dfs_steps) {
  // Subgraph formation already happened once for this region in
  // ScheduleRegionForLengthPass (per the configured strategy); both
  // phases below run over that formed graph.

  // input: block shared by both phases — printed once per region
  // at indent level 2 (\t\t), directly under the region heading.
  PrintPreScheduleInfo(graph, input_schedule_constructor, "\t\t");

  // Both phases rank the ready instructions with these register limits.
  graph.InitializeRegisterSearchLimits();

  if (HierarchicalConfig::Get().length.exact_target_search) {
    RunIterativeLengthMinPhase<Policy>(
        graph, lis, input_schedule_constructor,
        best_schedule_constructor, finished_order_check, any_timed_out,
        dfs_ms, dfs_steps);
  }

  RunPlainLengthMinPhase<Policy>(
      graph, lis, input_schedule_constructor,
      best_schedule_constructor, finished_order_check, any_timed_out, dfs_ms,
      dfs_steps);
}

// Per-region worker for the length-MAX policy. Single-phase: no
// target-feasibility iteration (the iteration concept is length-min-
// specific — trying target lengths between the floor and the
// input). Length-max just runs a plain DFS that tries to find a
// LONGER schedule than the input. Termination is wall-clock budget
// only (ShouldEndSearch is unconditionally false for length-max).
//
// Subgraph formation already happened once for this region in
// ScheduleRegionForLengthPass; this worker runs over the formed graph,
// like the length-min worker.
static void RunMaximizeLengthForRegion(
    ScheduleGraph &graph, const LiveIntervals &lis,
    const ScheduleConstructor &input_schedule_constructor,
    ScheduleConstructor &best_schedule_constructor,
    const FinishedOrderCheck &finished_order_check, bool &any_timed_out,
    int64_t &dfs_ms, int64_t &dfs_steps) {
  PrintPreScheduleInfo(graph, input_schedule_constructor, "\t\t");

  // Runs over the already-formed graph (formation done once per region
  // above). Budget: per-instruction when set, else the flat length.search.timeout.
  const LengthConfig &length_config = HierarchicalConfig::Get().length;
  DfsSearch<DfsMaximizeLengthPolicy> plain_search(
      graph, lis,
      length_config.EffectiveTimeout(graph.Size(),
                                     length_config.SearchTimeoutOrUnlimited()));
  plain_search.SetFinishedOrderCheck(finished_order_check);
  // Don't call ResetForReuse — the default requested_target_length_
  // (INT_MAX) is the right value for length-max (no upper bound on
  // achievable length, beyond what dominance + timeout enforce).
  // RecomputeWorkingMaxScheduleCycles will still set a max-acceptable
  // value on the working length tracker each Recurse, but length-
  // max's policy hooks don't consult it.
  // DfsSearch::Run always populates SearchResult::schedule.
  ScheduleConstructor plain_result = std::move(*plain_search.Run().schedule);
  if (plain_result.IsBetterThan(best_schedule_constructor,
                                DfsMaximizeLengthPolicy::kScoreRecipe)) {
    best_schedule_constructor = plain_result;
  }
  dfs_ms += plain_search.GetRegionElapsedMs();
  dfs_steps += plain_search.ScheduleCallCount().lifetime;

  bool changed = input_schedule_constructor.GetScheduleOrder() !=
                 best_schedule_constructor.GetScheduleOrder();

  // Reuse the plain_search label so downstream tools can rely on a
  // stable section name across policies; the per-region heading
  // already disambiguates which policy ran.
  llvm::outs() << "\t\tplain_search:\n";
  PrintDfsPostScheduleInfo(graph, best_schedule_constructor, plain_search,
                        changed, "\t\t\t");

  if (plain_search.RegionTimedOut()) {
    any_timed_out = true;
  }
}

// Fails hard if the length pass would start `region` from an order below
// the kernel's occupancy target, by the same test as BoundsOnOccupancyFloor.
// The occupancy pass leaves every region at or above the target: it lowers
// the target to each searched region's result, and skips only regions whose
// starting order already meets it. So this should never happen. If it did,
// the length pass would be held to a target its own starting order misses,
// and would hunt for an occupancy gain instead of a shorter order.
//
// Not checked when nothing promises the target: without the occupancy pass
// (skip_occupancy_pass), or when the
// pass searches every region without lowering the target
// (optimize_every_region_past_occupancy_target).
static void CheckLengthPassStartMeetsOccupancyTarget(
    const RegionInfo &region, const ScheduleConstructor &start) {
  const HierarchicalConfig &config = HierarchicalConfig::Get();
  const bool occupancy_target_is_promised =
      !config.skip_occupancy_pass &&
      !config.occupancy.optimize_every_region_past_occupancy_target;
  if (!occupancy_target_is_promised) {
    return;
  }

  const bool start_meets_target =
      start.LaunchFloorClampedRegisterOnlyOccupancyIsAtOrAboveFunctionOccupancyTarget();
  if (start_meets_target) {
    return;
  }

  // Report the two numbers the test compared. The region index is the one
  // the memory viewer uses (RegionInfo::GetIndex).
  const GCNRegisterTracker &tracker = start.GetPressureTracker();
  report_fatal_error(
      Twine("HierarchicalScheduler: the length pass would start region ") +
      Twine(region.GetIndex()) +
      " below the occupancy target (starting order's occupancy " +
      Twine(tracker.GetLaunchFloorClampedRegisterOnlyOccupancy()) +
      ", target " +
      Twine(tracker.GetConfiguredMachineFunctionOccupancyTarget()) +
      "); the occupancy pass should have left every region at or above it");
}

ScheduleConstructor
ScheduleDAGHierarchicalScheduler::SearchRegionForMinimumLengthWithSpillBounds(
    const RegionInfo &region, ScheduleGraph &graph,
    const FinishedOrderCheck &finished_order_check) {
  const ScheduleConstructor &input = graph.GetInputScheduleConstructor();
  CheckLengthPassStartMeetsOccupancyTarget(region, input);

  const FormationConfig &formation = HierarchicalConfig::Get().length.formation;
  FormSubgraphs(graph,
                SubgraphFormationPolicy::FromStrategy(formation.strategy,
                                                      formation.min_cut),
                formation.mode);

  ScheduleConstructor best = input;
  bool timed_out = false;
  int64_t dfs_ms = 0;
  int64_t dfs_steps = 0;
  RunMinimizeLengthForRegionWithPolicy<
      DfsMinimizeLengthBoundedSpillSignalsPolicy>(
      graph, *LIS, input, best, finished_order_check, timed_out, dfs_ms,
      dfs_steps);
  return best;
}

// Per-region worker. Resolves the length-pass policy from misched.txt
// at the top of each region and dispatches accordingly — to one of
// the templated length-min instantiations, or to the dedicated
// length-MAX worker. Output is no worse than the region's current MF
// order (each path's DfsSearch seeds best with the input). Returns
// per-region stats for the driver to aggregate into the PASS RESULT
// line.
ScheduleDAGHierarchicalScheduler::LengthRegionStats
ScheduleDAGHierarchicalScheduler::ScheduleRegionForLengthPass(
    RegionInfo &region) {
  LengthRegionStats stats;

  WithRegionGraph(region, [&](ScheduleGraph &graph) {
    const ScheduleConstructor &input_schedule_constructor =
        graph.GetInputScheduleConstructor();

    // Fails hard if the starting order misses the occupancy target.
    CheckLengthPassStartMeetsOccupancyTarget(region,
                                             input_schedule_constructor);

    ScheduleConstructor best_schedule_constructor =
        input_schedule_constructor;
    bool any_timed_out = false;
    // Cumulative DFS throughput across this region's length search(es)
    // (iterative + plain phases, or the single length-max search).
    int64_t total_dfs_ms = 0;
    int64_t total_dfs_steps = 0;

    // Form per the length pass's configured strategy (a no-op for kNone),
    // once per region before the policy search. The DfsSearches in the
    // workers below run over this formed graph. Length is DFS-only
    // (BFS-DP is occupancy-only).
    const FormationConfig &subgraph_formation =
        HierarchicalConfig::Get().length.formation;
    FormSubgraphs(
        graph,
        SubgraphFormationPolicy::FromStrategy(subgraph_formation.strategy,
                                              subgraph_formation.min_cut),
        subgraph_formation.mode);

    // Drops orders that would cost waves after LLVM's register allocation.
    std::optional<AllocationCheck> allocation_check;
    FinishedOrderCheck finished_order_check;
    if (HierarchicalConfig::Get().length.simulate_register_allocation) {
      allocation_check.emplace(region.Begin(), region.End(), MF, *LIS,
                               *RegClassInfo, graph);
      finished_order_check = [&](const ScheduleConstructor &order) {
        return allocation_check->Check(order);
      };
    }

    switch (HierarchicalConfig::Get().length.policy) {
    case LengthPolicy::kMin:
      RunMinimizeLengthForRegionWithPolicy<DfsMinimizeLengthPolicy>(
          graph, *LIS, input_schedule_constructor,
          best_schedule_constructor, finished_order_check, any_timed_out,
          total_dfs_ms, total_dfs_steps);
      break;
    case LengthPolicy::kMinRefineIlp:
      RunMinimizeLengthForRegionWithPolicy<
          DfsMinimizeLengthRefineIlpPolicy>(
          graph, *LIS, input_schedule_constructor,
          best_schedule_constructor, finished_order_check, any_timed_out,
          total_dfs_ms, total_dfs_steps);
      break;
    case LengthPolicy::kMinRefineOccupancy:
      RunMinimizeLengthForRegionWithPolicy<
          DfsMinimizeLengthRefineOccupancyPolicy>(
          graph, *LIS, input_schedule_constructor,
          best_schedule_constructor, finished_order_check, any_timed_out,
          total_dfs_ms, total_dfs_steps);
      break;
    case LengthPolicy::kMinBoundedSpillSignals:
      RunMinimizeLengthForRegionWithPolicy<
          DfsMinimizeLengthBoundedSpillSignalsPolicy>(
          graph, *LIS, input_schedule_constructor,
          best_schedule_constructor, finished_order_check, any_timed_out,
          total_dfs_ms, total_dfs_steps);
      break;
    case LengthPolicy::kMax:
      RunMaximizeLengthForRegion(graph, *LIS,
                                 input_schedule_constructor,
                                 best_schedule_constructor,
                                 finished_order_check, any_timed_out,
                                 total_dfs_ms, total_dfs_steps);
      break;
    }

    if (allocation_check) {
      llvm::outs() << "\t\tallocation_check: checked="
                   << allocation_check->GetNumChecked()
                   << " rejected=" << allocation_check->GetNumRejected()
                   << "\n";
    }

    ApplyScheduleOrder(region, best_schedule_constructor);

    stats.input_length =
        input_schedule_constructor.GetLengthTracker().GetCurrentCycle();
    stats.output_length =
        best_schedule_constructor.GetLengthTracker().GetCurrentCycle();
    stats.floor = graph.GetGraphLengthFloor();
    stats.timed_out = any_timed_out;
    stats.nodes = graph.Size();
    const GCNRegPressure &in = input_schedule_constructor.GetPressureTracker()
                                   .GetPeakPressure();
    const GCNRegPressure &out = best_schedule_constructor.GetPressureTracker()
                                    .GetPeakPressure();
    stats.orig_vgpr = in.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts());
    stats.orig_sgpr = in.getSGPRNum();
    stats.fin_vgpr = out.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts());
    stats.fin_sgpr = out.getSGPRNum();
    stats.orig_spill_area =
        input_schedule_constructor.GetPressureTracker().GetVGPRSpillArea();
    stats.fin_spill_area =
        best_schedule_constructor.GetPressureTracker().GetVGPRSpillArea();
    stats.dfs_ms = static_cast<int>(total_dfs_ms);
    stats.dfs_steps = static_cast<int>(total_dfs_steps);
  });

  return stats;
}

// Collect the per-region pipe-mix stats from the finished search:
// lengths and credits off the input/result constructors, pressure
// peaks and spill areas for the search_outcomes row, and the
// search's timing/termination.
static ScheduleDAGHierarchicalScheduler::PipeMixRegionStats
BuildPipeMixRegionStats(const ScheduleGraph &graph,
                        const ScheduleConstructor &input_schedule_constructor,
                        const ScheduleConstructor &result,
                        const DfsSearch<DfsMaximizeIntermixPolicy> &search) {
  ScheduleDAGHierarchicalScheduler::PipeMixRegionStats stats;

  stats.nodes = graph.Size();
  stats.input_length =
      input_schedule_constructor.GetLengthTracker().GetCurrentCycle();
  stats.output_length = result.GetLengthTracker().GetCurrentCycle();

  stats.input_credit =
      input_schedule_constructor.GetPipeStalenessTracker().GetIntermixCredit();
  stats.output_credit = result.GetPipeStalenessTracker().GetIntermixCredit();
  stats.perfect_credit = result.GetPipeStalenessTracker().GetPerfectCredit();

  const GCNRegPressure &in =
      input_schedule_constructor.GetPressureTracker().GetPeakPressure();
  const GCNRegPressure &out = result.GetPressureTracker().GetPeakPressure();
  stats.orig_vgpr = in.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts());
  stats.orig_sgpr = in.getSGPRNum();
  stats.fin_vgpr = out.getVGPRNum(graph.GetSubtarget().hasGFX90AInsts());
  stats.fin_sgpr = out.getSGPRNum();
  stats.orig_spill_area =
      input_schedule_constructor.GetPressureTracker().GetVGPRSpillArea();
  stats.fin_spill_area = result.GetPressureTracker().GetVGPRSpillArea();

  stats.timed_out = search.RegionTimedOut();
  stats.dfs_ms = static_cast<int>(search.GetRegionElapsedMs());
  stats.dfs_steps = static_cast<int>(search.ScheduleCallCount().lifetime);

  return stats;
}

// Per-region worker for the pipe-mix pass. See header. Runs flat
// (no subgraph formation) over the second pass's applied schedule:
// the graph's input snapshot IS that schedule, and it seeds the
// search's best, so the applied result is never worse on the
// policy's score.
ScheduleDAGHierarchicalScheduler::PipeMixRegionStats
ScheduleDAGHierarchicalScheduler::ScheduleRegionForPipeMixPass(
    RegionInfo &region) {
  const PipeMixConfig &config = HierarchicalConfig::Get().pipe_mix_config;

  PipeMixRegionStats stats;

  WithRegionGraph(region, [&](ScheduleGraph &graph) {
    const ScheduleConstructor &input_schedule_constructor =
        graph.GetInputScheduleConstructor();

    PrintPreScheduleInfo(graph, input_schedule_constructor, "\t\t");

    // Budget: per-instruction when set, else the flat
    // pipe_mix.search.timeout.
    DfsSearch<DfsMaximizeIntermixPolicy> search(
        graph, *LIS,
        config.EffectiveTimeout(graph.Size(),
                                config.SearchTimeoutOrUnlimited()));

    // Slack target: completions are accepted up to (100 + slack)%
    // of the input length (integer floor). The policy's recipe is
    // not length-primary, so DfsSearch holds the bound at this
    // target rather than tightening it to best.length - 1 (see
    // RecomputeWorkingMaxScheduleCycles).
    const int input_length =
        input_schedule_constructor.GetLengthTracker().GetCurrentCycle();
    const int target_length =
        input_length * (100 + config.length_slack_percent) / 100;
    search.ResetForReuse(target_length);

    // DfsSearch::Run always populates SearchResult::schedule.
    ScheduleConstructor result = std::move(*search.Run().schedule);

    ApplyScheduleOrder(region, result);

    stats = BuildPipeMixRegionStats(graph, input_schedule_constructor,
                                    result, search);

    const bool changed = input_schedule_constructor.GetScheduleOrder() !=
                         result.GetScheduleOrder();
    llvm::outs() << "\t\tpipe_mix_search:\n";
    PrintDfsPostScheduleInfo(graph, result, search, changed, "\t\t\t");
  });

  return stats;
}

void ScheduleDAGHierarchicalScheduler::RunPipeMixPass() {
  // Tag any DumpSubgraphDag output from this pass into the
  // "pipe_mix" subdir (no-op unless the option is set).
  SubgraphDagDumpPassScope dump_scope("pipe_mix");

  llvm::outs() << "\n=== Pass: PipeMix === (" << regions_.size()
               << " regions)\n";

  int regions_improved = 0;
  int regions_unchanged = 0;
  int regions_at_perfect = 0;
  int regions_timed_out = 0;

  for (size_t i = 0; i < regions_.size(); ++i) {
    llvm::outs() << "\n\tregion[" << i
                 << "]: instrs=" << regions_[i].GetNumInstrs() << "\n";
    SubgraphDagDumpRegionScope region_scope(static_cast<int>(i));
    PipeMixRegionStats stats = ScheduleRegionForPipeMixPass(regions_[i]);

    const bool improved = stats.output_credit > stats.input_credit;

    SearchOutcome row;
    row.function = MF.getName().str();
    row.pass = "mix";
    row.region = static_cast<int>(i);
    row.slot = "region";
    row.nodes = stats.nodes;
    row.term_cause = stats.timed_out
                         ? SearchTerminationCause::kTimedOut
                         : SearchTerminationCause::kFullyExplored;
    row.winner = "dfs";
    row.dfs_ms = stats.dfs_ms;
    row.dfs_steps = stats.dfs_steps;
    row.orig_vgpr = stats.orig_vgpr;
    row.orig_sgpr = stats.orig_sgpr;
    row.fin_vgpr = stats.fin_vgpr;
    row.fin_sgpr = stats.fin_sgpr;
    row.orig_spill_area = stats.orig_spill_area;
    row.fin_spill_area = stats.fin_spill_area;
    row.orig_len = stats.input_length;
    row.fin_len = stats.output_length;
    row.improved = improved;
    RecordSearchOutcome(row);

    llvm::outs() << "\t\tcredit: input=" << stats.input_credit
                 << " output=" << stats.output_credit
                 << " perfect=" << stats.perfect_credit << "\n";

    if (improved) {
      ++regions_improved;
    } else {
      ++regions_unchanged;
    }
    if (stats.output_credit == stats.perfect_credit) {
      ++regions_at_perfect;
    }
    if (stats.timed_out) {
      ++regions_timed_out;
    }
  }

  llvm::outs() << "\n\tPASS RESULT: regions=" << regions_.size()
               << " improved=" << regions_improved
               << " unchanged=" << regions_unchanged
               << " at_perfect=" << regions_at_perfect
               << " timed_out=" << regions_timed_out << "\n";
}

// Measure a buffered order under `latency_divisor`. See header. The
// returned length is in the divisor's lens because the length tracker
// counts cycles in the units of the graph's edge weights, and the graph
// is built here with exactly that divisor.
int ScheduleDAGHierarchicalScheduler::MeasureBufferedOrderLength(
    const RegionInfo &region, const std::vector<MachineInstr *> &order,
    int latency_divisor) {
  int length = 0;
  WithRegionGraph(region, latency_divisor, [&](ScheduleGraph &graph) {
    length = graph.MakeConstructorForInstrOrder(order)
                 .GetLengthTracker()
                 .GetCurrentCycle();
  });
  return length;
}

// Per-region worker for the tier sweep. See header. The length-min
// worker's input:/phase blocks print at \t\t, nesting under the region
// heading the caller prints.
ScheduleDAGHierarchicalScheduler::MinAdjustedLengthRegionSchedule
ScheduleDAGHierarchicalScheduler::SearchRegionAtOccupancyTier(
    RegionInfo &region) {
  MinAdjustedLengthRegionSchedule result;
  WithRegionGraph(region, /*latency_divisor=*/1,
                  [&](ScheduleGraph &graph) {
    const ScheduleConstructor &input_sc =
        graph.GetInputScheduleConstructor();
    ScheduleConstructor best_sc = input_sc;
    bool timed_out = false;
    int64_t dfs_ms = 0;
    int64_t dfs_steps = 0;
    // Spill-BOUNDED length min, not plain min: spill instructions are
    // inserted by the register allocator after scheduling, so they are
    // not in the DAG and the length tracker cannot price them — an
    // unbounded min-length search "shortens" spill-regime schedules by
    // stretching live ranges into spill cost the score cannot see
    // (measured: 2-3.4x GRBM regressions with spill counts tripling,
    // 2026-08-24 sweep). Bounding VGPR spill area to the input
    // baseline's, exactly as the length pass's default policy does,
    // removes that blind spot; the bound never binds for non-spilling
    // regions.
    RunMinimizeLengthForRegionWithPolicy<
        DfsMinimizeLengthBoundedSpillSignalsPolicy>(
        graph, *LIS, input_sc, best_sc, /*finished_order_check=*/{},
        timed_out, dfs_ms, dfs_steps);
    result.order = best_sc.GetInstrOrder();
    result.raw_length = best_sc.GetLengthTracker().GetCurrentCycle();
    // The busiest unit's total issue cycles (see
    // MinAdjustedLengthRegionSchedule::issue_slots).
    result.issue_slots = 0;
    for (int total_issue_cycles : graph.GetTotalIssueCyclesByUnit()) {
      result.issue_slots = std::max(result.issue_slots, total_issue_cycles);
    }
    result.achieved_occupancy =
        best_sc.GetPressureTracker()
            .GetLaunchFloorClampedAllFactorsRegionOnlyOccupancy();
    result.timed_out = timed_out;
  });
  return result;
}

// See header. MLI is the ScheduleDAGInstrs member inherited through
// ScheduleDAGMILive/ScheduleDAGMI, filled from the MachineSchedContext
// by the MachineScheduler pass (which addRequired's MachineLoopInfo) —
// never null when this scheduler is driven by the pass, so a null here
// means a construction path that skipped the context, not a kernel
// without loops.
std::vector<int64_t>
ScheduleDAGHierarchicalScheduler::ComputeMinAdjustedLengthRegionWeights()
    const {
  std::vector<int64_t> region_weights(regions_.size(), 1);
  const MinAdjustedLengthConfig &config =
      HierarchicalConfig::Get().min_adjusted_length_config;
  if (config.region_weighting != RegionWeighting::kLoopDepth) {
    return region_weights;
  }
  if (!MLI) {
    report_fatal_error("ComputeMinAdjustedLengthRegionWeights: no "
                       "MachineLoopInfo (scheduler constructed without a "
                       "MachineSchedContext?)");
  }

  // Cap far below int64 overflow of the score sums; depths that deep
  // carry no additional ranking information anyway.
  constexpr int64_t kMaxRegionWeight = 1000000000000; // 10^12
  llvm::outs() << "\tregion_weights (loop_depth, base="
               << config.loop_weight_base << "):";
  for (size_t i = 0; i < regions_.size(); ++i) {
    const int depth =
        static_cast<int>(MLI->getLoopDepth(regions_[i].GetBlock()));
    int64_t weight = 1;
    for (int d = 0; d < depth && weight < kMaxRegionWeight; ++d) {
      weight *= config.loop_weight_base;
    }
    region_weights[i] = weight;
    llvm::outs() << " [" << i << "] depth=" << depth << " w=" << weight;
  }
  llvm::outs() << "\n";
  return region_weights;
}

// Per-tier worker. See header.
ScheduleDAGHierarchicalScheduler::MinAdjustedLengthCandidate
ScheduleDAGHierarchicalScheduler::ScheduleKernelForOccupancyTier(
    int tier, ArrayRef<int64_t> region_weights) {
  // budget(tier): the length-min DFS policies read their register
  // budget from MFI's occupancy target live, so setting the target to
  // `tier` is what makes every region search prune schedules that
  // would not fit at this tier. SetOccupancyTarget lands on `tier`
  // regardless of where the previous tier left the target, so the
  // sweep order doesn't matter.
  SetOccupancyTarget(*mfi_, MF, tier);

  MinAdjustedLengthCandidate candidate;
  candidate.searched_occupancy_tier = tier;
  candidate.actual_occupancy = tier;

  for (size_t i = 0; i < regions_.size(); ++i) {
    llvm::outs() << "\n\tregion[" << i
                 << "]: instrs=" << regions_[i].GetNumInstrs() << "\n";
    SubgraphDagDumpRegionScope region_scope(static_cast<int>(i));

    candidate.region_schedules.push_back(
        SearchRegionAtOccupancyTier(regions_[i]));
    const MinAdjustedLengthRegionSchedule &region_schedule =
        candidate.region_schedules.back();

    candidate.timed_out |= region_schedule.timed_out;

    // First region initializes the kernel-wide min (achieved occupancy
    // is never below `tier`, so starting at `tier` would overshoot in
    // the all-regions-above-tier case).
    candidate.actual_occupancy =
        (i == 0) ? region_schedule.achieved_occupancy
                 : std::min(candidate.actual_occupancy,
                            region_schedule.achieved_occupancy);
  }

  // Score at the ACTUAL occupancy — arithmetic on the recorded
  // numbers; raw length is occupancy-independent so nothing is
  // re-measured. Sum across regions FIRST, then take one max: a wave
  // flows through every region, and its stalls in one region are
  // covered by other waves issuing from whatever region they are in —
  // interleaved waves execute different regions at the same time, so
  // per-region max would deny that cross-region coverage (see the
  // scoring-granularity section of
  // docs/AMDGPUMinAdjustedLengthScheduler.md). Each region enters
  // both sums times its weight — the estimated executions per wave
  // (see ComputeMinAdjustedLengthRegionWeights). The two kernel-wide
  // floors on wave-completion spacing:
  //   issue_floor     — total instructions per wave: they all pass
  //                     through the shared port; concurrency cannot
  //                     reduce it;
  //   residency_floor — ceil(total raw length / o): a wave holds a
  //                     residency slot for its whole lifetime (summed
  //                     region raw lengths, stalls included), so o
  //                     slots finish at most one wave per lifetime/o
  //                     cycles. Rounded UP via the ceiling-division
  //                     idiom ceil(a/b) = (a+b-1)/b for positive ints
  //                     (integer division truncates; adding b-1 first
  //                     pushes any nonzero remainder over).
  // The larger floor is the score; occupancy only pays while the
  // residency floor binds, so the regime print below is the model
  // saying whether occupancy matters for this kernel at all.
  int64_t issue_floor = 0;
  int64_t wave_lifetime = 0;
  for (size_t i = 0; i < candidate.region_schedules.size(); ++i) {
    const MinAdjustedLengthRegionSchedule &region_schedule =
        candidate.region_schedules[i];
    issue_floor += region_weights[i] * region_schedule.issue_slots;
    wave_lifetime += region_weights[i] * region_schedule.raw_length;
  }
  const int64_t residency_floor =
      (wave_lifetime + candidate.actual_occupancy - 1) /
      candidate.actual_occupancy;
  candidate.score_sum = std::max(issue_floor, residency_floor);
  llvm::outs() << "\n\ttier " << tier << " scoring: issue_floor="
               << issue_floor << " residency_floor=" << residency_floor
               << " -> "
               << (issue_floor >= residency_floor ? "issue-bound"
                                                  : "latency-bound")
               << "\n";

  return candidate;
}

// The min-adjusted-length pass driver. See header.
void ScheduleDAGHierarchicalScheduler::RunMinimizeAdjustedLengthPass() {
  // Tag any DumpSubgraphDag output from this pass (no-op unless the
  // option is set).
  SubgraphDagDumpPassScope dump_scope("min_adjusted_length");

  const int top_tier = static_cast<int>(mfi_->getOccupancy());
  const int floor_tier = static_cast<int>(mfi_->getMinWavesPerEU());

  llvm::outs() << "\n=== Pass: MinimizeAdjustedLength === ("
               << regions_.size() << " regions, tiers " << top_tier
               << " down to " << floor_tier << ")\n";

  if (regions_.empty()) {
    llvm::outs() << "\tPASS RESULT: no regions, nothing to do\n";
    return;
  }

  const std::vector<int64_t> region_weights =
      ComputeMinAdjustedLengthRegionWeights();

  std::optional<MinAdjustedLengthCandidate> best;
  for (int tier = top_tier; tier >= floor_tier; --tier) {
    llvm::outs() << "\n\t=== occupancy tier " << tier << " ===\n";

    MinAdjustedLengthCandidate candidate =
        ScheduleKernelForOccupancyTier(tier, region_weights);
    llvm::outs() << "\n\ttier " << tier
                 << " result: actual_occupancy=" << candidate.actual_occupancy
                 << " score_sum=" << candidate.score_sum
                 << (candidate.timed_out ? " timed_out" : "") << "\n";

    // Smallest score wins. Score ties go to an ACTUAL-occupancy
    // extreme chosen by min_adjusted_length.tie_break — ties are
    // common because issue-bound regions score issue_slots at every
    // tier, so this choice carries real weight. Higher occupancy is
    // insurance against latency misestimates (more waves dampen a
    // modeling error); lower occupancy grants the register allocator
    // a bigger per-wave budget for costs this score cannot see
    // (global live ranges spill without any region exceeding its
    // per-region budget). Actual occupancy is not monotone in sweep
    // order (a looser-budget search can land lower pressure by
    // accident), so the tie-break compares explicitly; remaining
    // exact ties keep the earlier candidate (higher searched tier)
    // for determinism.
    const bool prefer_lowest =
        HierarchicalConfig::Get().min_adjusted_length_config.tie_break ==
        OccupancyTieBreak::kLowestOccupancy;
    if (!best.has_value() || candidate.score_sum < best->score_sum ||
        (candidate.score_sum == best->score_sum &&
         (prefer_lowest
              ? candidate.actual_occupancy < best->actual_occupancy
              : candidate.actual_occupancy > best->actual_occupancy))) {
      best = std::move(candidate);
    }
  }

  // Commit. Set MFI's occupancy target to the winner's actual
  // occupancy, independent of wherever the sweep left it. Downstream
  // consumers — the register allocator's pressure limits — read this
  // target, which is what pins the kernel at the chosen occupancy.
  SetOccupancyTarget(*mfi_, MF, best->actual_occupancy);
  for (size_t i = 0; i < regions_.size(); ++i) {
    ProcessRegion(regions_[i], [&]() {
      ApplyScheduleOrder(regions_[i], best->region_schedules[i].order);
    });
  }

  llvm::outs() << "\n\tPASS RESULT: winner searched_occupancy_tier="
               << best->searched_occupancy_tier
               << " actual_occupancy=" << best->actual_occupancy
               << " score_sum=" << best->score_sum
               << " (MFI->Occupancy now " << mfi_->getOccupancy() << ")\n";
}

// Main hierarchical scheduling path.
void ScheduleDAGHierarchicalScheduler::RunHierarchicalScheduler() {
  InitFunction();

  llvm::outs() << "\n=== HierarchicalScheduler === (regions="
               << regions_.size() << " target_occupancy="
               << mfi_->getOccupancy() << ")\n";

  // The HierarchicalScheduler's typed config (built once, cached). Call
  // sites below read HierarchicalConfig::Get(); print it for visibility.
  HierarchicalConfig::Get().DebugPrint();

  // Shakedowns are validation harnesses: noisy and slow. Off by default;
  // opt in via the `run_shakedowns` flag in misched.txt.
  if (HierarchicalConfig::Get().run_shakedowns) {
    RunAllShakedowns();
  }

  if (!HierarchicalConfig::Get().skip_occupancy_pass) {
    RunMaximizeOccupancyPass();
  }

  // The passes below read the occupancy target to decide how many registers
  // they may use, so lower it before any of them starts.
  //
  // If the occupancy pass is the only one, leave the target alone. No later
  // pass here would gain from a lower one, but LLVM's register allocator reads
  // it too. If the prediction were too low, say 8 waves for a kernel that can
  // get 9, the allocator could settle for 8 and lose a wave for nothing.
  const HierarchicalConfig &config = HierarchicalConfig::Get();
  const bool another_pass_uses_target =
      config.min_adjusted_length_config.enabled ||
      config.UsesWholeKernelScheduleSearch() || !config.skip_length_pass;
  if (another_pass_uses_target && config.length.simulate_register_allocation) {
    LowerOccupancyTargetToSimulatedAllocation();
  }

  // The min-adjusted-length pass replaces the length pass: both
  // optimize the post-occupancy schedule, but min-adjusted-length also
  // owns the occupancy choice, so running the plain length pass too
  // would be redundant work under a stale lens.
  if (HierarchicalConfig::Get().min_adjusted_length_config.enabled) {
    RunMinimizeAdjustedLengthPass();
  } else if (HierarchicalConfig::Get().UsesWholeKernelScheduleSearch()) {
    RunWholeKernelScheduleSearch();
  } else if (!HierarchicalConfig::Get().skip_length_pass) {
    RunLengthPass();
  }
  // The pipe-mix pass runs over whichever second pass's schedule was
  // applied (config validation guarantees one of them ran).
  if (HierarchicalConfig::Get().pipe_mix_config.enabled) {
    RunPipeMixPass();
  }
}

// Set up ScheduleDAGMILive state for the given region. Calls startBlock and
// enterRegion to ensure BB, RegionBegin, RegionEnd, etc. are properly
// initialized. Also sets CurrentTop/CurrentBottom, which are normally set by
// initQueues() inside schedule() but must be set manually here since we are
// replaying regions outside of the normal schedule() flow.
//
// We always call startBlock even if the block hasn't changed, since it just
// sets BB and notifies the (unused) strategy — no harm in calling it
// redundantly.
void ScheduleDAGHierarchicalScheduler::BeginRegion(const RegionInfo &region) {
  startBlock(region.GetBlock());
  enterRegion(region.GetBlock(), region.Begin(), region.End(),
              region.GetNumInstrs());

  // Skip past leading debug instructions to get to the first real
  // instruction. Debug instructions don't have SUnits and are repositioned
  // separately by placeDebugValues().
  CurrentTop = NextIfDebug(RegionBegin, RegionEnd);
  CurrentBottom = RegionEnd;
}

// Clean up after scheduling a region.
void ScheduleDAGHierarchicalScheduler::EndRegion(const RegionInfo &region) {
  exitRegion();
  finishBlock();
}

// Apply a computed schedule order to the current region. Walks the list of
// SUnits in the desired order and physically moves each MachineInstr into
// position using moveInstruction().
//
// Must be called within a BeginRegion/EndRegion pair (which sets up
// CurrentTop/CurrentBottom).
//
// TODO: Consider moving the CurrentTop/CurrentBottom initialization from
// BeginRegion into this function, since they are only needed here.
//
// TODO: Consider wrapping this in a higher-level function that uses
// ProcessRegion, so callers don't have to manage BeginRegion/EndRegion
// themselves when applying a schedule.
void ScheduleDAGHierarchicalScheduler::ApplyScheduleOrder(
    const RegionInfo &region,
    const std::vector<SUnit *> &scheduled_units) {
  std::vector<MachineInstr *> instr_order;
  instr_order.reserve(scheduled_units.size());
  for (SUnit *su : scheduled_units) {
    instr_order.push_back(su->getInstr());
  }
  ApplyScheduleOrder(region, instr_order);
}

void ScheduleDAGHierarchicalScheduler::ApplyScheduleOrder(
    const RegionInfo &region,
    const std::vector<MachineInstr *> &scheduled_instrs) {
  for (MachineInstr *mi : scheduled_instrs) {
    if (&*CurrentTop == mi) {
      // Already in the right position — just advance the cursor past it
      // (and past any debug instructions that follow).
      CurrentTop = NextIfDebug(++CurrentTop, CurrentBottom);
    } else {
      moveInstruction(mi, CurrentTop);
    }
  }

  // Reposition debug instructions next to the real instructions they are
  // associated with.
  placeDebugValues();
}
