//===- ScheduleDAGHierarchicalScheduler.h - Hierarchical Scheduler -*- C++ -*-===//
//
// Hierarchical instruction scheduler for AMDGPU.
//
// This scheduler runs as a second pre-RA scheduling pass after the normal
// AMDGPU scheduler (GCNMaxOccupancySchedStrategy). It inherits from
// ScheduleDAGMILive (the same base class used by ScheduleDAGOptSched).
//
// Like OptSched, this scheduler uses schedule() to record regions during
// the normal per-region driver loop, and finalizeSchedule() to perform
// the actual scheduling after all regions have been collected.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_H

#include "DfsSearch.h"
#include "FinishedOrderCheck.h"
#include "OccupancySelection.h"
#include "RegionInfo.h"
#include "ScheduleTiming.h"
#include "SearchDeadlines.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/STLFunctionalExtras.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineScheduler.h"
#include <optional>
#include <type_traits>
#include <vector>

namespace llvm {

class SIMachineFunctionInfo;

namespace hierarchical_scheduler {

struct OrderFile;
class AllocationCheck;
class ScheduleConstructor;
class ScheduleGraph;
class ScheduleNode;
struct LoadTypes;
struct RegisterCounts;
struct SearchResult;

class ScheduleDAGHierarchicalScheduler : public ScheduleDAGMILive {
  // Regions recorded during schedule() for later processing in
  // finalizeSchedule().
  SmallVector<RegionInfo, 32> regions_;

  // Per-function state, set by InitFunction().
  SIMachineFunctionInfo *mfi_ = nullptr;

public:
  ScheduleDAGHierarchicalScheduler(MachineSchedContext *C,
                                   std::unique_ptr<MachineSchedStrategy> S);

  // True if misched.txt wants this scheduler's pass for any of its three
  // jobs: the hierarchical scheduler is the configured scheduler, the
  // `malicious` flag is set, or an `order_file` line names a function to
  // replay. GCNPassConfig inserts the pass only then.
  static bool IsPassWanted();

  // Called per-region by the outer driver. Records the region for later
  // processing in finalizeSchedule().
  void schedule() override;

  // Called once after all regions have been visited. Dispatches to the
  // configured scheduling algorithm (e.g., MaliciousScheduler).
  void finalizeSchedule() override;

  // True iff the hierarchical scheduler should reschedule this
  // function; when false, also prints the reason it declined. Any
  // future per-function gate belongs here, next to the current one:
  // the per-function scheduler filter (kernel_scheduler_only / _skip
  // lines in misched.txt). A declined function keeps the schedule the
  // stock MachineScheduler pass already produced — this pass runs
  // immediately after it (the "packaged pair" in AMDGPUTargetMachine),
  // so declining IS selecting the default scheduler for this function,
  // and the resulting code matches a plain default build.
  bool ShouldScheduleFunction() const;

  // Sort `regions_` ascending by the integer occupancy implied by
  // each region's original peak pressure. After the sort, `regions_[0]`
  // is the region whose original order produces the lowest occupancy
  // — the binding constraint on kernel-level occupancy.
  //
  // Uses a stable sort so that regions with the same original
  // occupancy keep their original recording order. This gives us
  // deterministic output across runs and library implementations,
  // and makes any secondary behavior (diagnostic printing,
  // downstream iteration) consistent with the order regions
  // appeared in the MachineFunction.
  void SortRegionsByOriginalRegisterOnlyOccupancyAscending();

  // Run the malicious scheduler over all recorded regions. For each region,
  // builds the DAG, computes the malicious schedule, and applies it.
  void RunMaliciousScheduler();

  // Put this function's regions in the order given by `order_file`, the order
  // file FindOrderFile returned for it (see OrderReplay.h). Runs after the
  // configured scheduler. Fatal if the file doesn't have exactly this
  // function's regions with exactly their instructions, or puts an
  // instruction above one it depends on.
  void RunOrderReplay(const OrderFile &order_file);

  // Main hierarchical scheduling path. Builds the LLVM DAG and our
  // ScheduleGraph for each region. Currently a no-op for scheduling — this
  // is where the hierarchical algorithm will be implemented.
  void RunHierarchicalScheduler();

  // Per-region graph-construction helper used by pass drivers.
  // Wraps ProcessRegion, calls buildSchedGraph, constructs a
  // ScheduleGraph from the fresh SUnits, computes its topo order,
  // and hands the graph to the callback. The graph is destroyed
  // when the callback returns; anything the callback wants to
  // persist across calls must be saved in a form stable across
  // buildSchedGraph rebuilds (e.g., MachineInstr* rather than
  // ScheduleNode* or SUnit*). The graph's edge latency divisor is
  // GetLatencyDivisorForScheduling()'s normal rule; delegates to the
  // explicit-divisor overload below.
  void WithRegionGraph(
      const RegionInfo &region,
      function_ref<void(ScheduleGraph &)> callback);

  // Predicts how many registers LLVM will use for the function in its current
  // order (see AllocationSimulator.h).
  RegisterCounts SimulateAllocation() const;

  // Lowers the occupancy target to the waves that SimulateAllocation's
  // prediction allows, if that's fewer. See
  // LengthConfig::simulate_register_allocation.
  void LowerOccupancyTargetToSimulatedAllocation();

  // Writes simulated_registers.csv: how many registers AllocationSimulator
  // expects LLVM to use for each function, given its current order. Comparing
  // that with the compiler's own counts shows how good the simulator is.
  void LogSimulatedAllocation();

  // Overload with an explicit edge latency divisor in place of the
  // normal rule. The min-adjusted-length pass passes its tier here so
  // each tier's graphs carry that tier's adjusted lens regardless of
  // the scale_edge_latencies flag.
  void WithRegionGraph(
      const RegionInfo &region, int latency_divisor,
      function_ref<void(ScheduleGraph &)> callback);

  // The scheduling-view latency divisor passed to BuildFromSUnits: the
  // kernel's occupancy under the ScaleEdgeLatencies option, else 1. Kept
  // separate from the schedule-length analyzer's own divisors so the
  // scheduling view and the analysis view never affect one another.
  int GetLatencyDivisorForScheduling() const;

  // Stub pass: schedule every region in topo order and apply.
  // Exercises the full pipeline (WithRegionGraph → ScheduleConstructor
  // → ApplyScheduleOrder) without any real search logic. Useful for
  // verifying the plumbing.
  void RunTopoPass();

  // Outer loop of the occupancy-maximization pass. Iterates regions
  // ascending by original register-only occupancy, tracking a running
  // kernel ceiling. For each region it builds the region's graph and
  // measures the order the graph starts from, which is also the order the
  // length pass will start from (tiers included). If that order already
  // meets the ceiling and isn't spilling, the region is skipped and the
  // loop moves on; otherwise ScheduleRegionForMaximumOccupancy searches it.
  // With occupancy.flat_search_first, it's searched whole first, then
  // decomposed and searched again only if that timed out.
  // With occupancy.peephole, RunPeepholeOnRegion comes last, unless the
  // searches before it already met the occupancy target.
  // Cross-checks MFI->getOccupancy() against
  // ComputeNonRegisterOccupancy before starting.
  void RunMaximizeOccupancyPass();

  // Per-region worker for RunMaximizeOccupancyPass. Searches `graph`, the
  // region's graph built by the caller, applies the result, and returns:
  //   - all_factors_occupancy: the maximum achieved all-factors
  //     occupancy for this region (arch max ∩ LDS ∩ launch bounds
  //     ∩ best register-pressure dimension). Per-region contribution
  //     to the kernel-wide occupancy min.
  //   - termination_cause: how the per-region search ended (see
  //     SearchTerminationCause). The pass aggregates these into
  //     counts of regions that timed out vs. ran to completion vs.
  //     ended because the policy was satisfied.
  struct OccupancyPassRegionResult {
    // The honest GCNSubtarget::computeOccupancy result for the
    // region's final schedule -- highest waves/SIMD the schedule's
    // SGPR/VGPR/LDS usage can fit at. Can be BELOW
    // GetLaunchOccupancyFloor for a region that ended up in the
    // spill regime (register pressure too high to fit at the
    // launch-attribute minimum).
    int raw_all_factors_occupancy;
    // raw_all_factors_occupancy clamped up to the launch floor --
    // the occupancy the kernel actually launches at for this
    // region. Equal to raw_all_factors_occupancy when no spilling
    // is required; equal to the floor when raw is below it.
    int launch_floor_clamped_all_factors_occupancy;
    // True iff raw_all_factors_occupancy < GetLaunchOccupancyFloor
    // -- the region's schedule exceeded the launch floor's
    // register budget and is spilling.
    bool in_spill_regime;
    SearchTerminationCause termination_cause;
    std::string winner;
    std::optional<float> bfs_pct;
    // Per-backend throughput of the region's search (ms + Schedule
    // steps); both present on a DFS-fallback. See SearchResult.
    std::optional<int> bfs_ms, dfs_ms;
    std::optional<int> bfs_steps, dfs_steps;
    // Peak VGPRs / SGPRs of the order the search started from ("start")
    // and of the final order ("fin").
    int start_vgpr = 0, start_sgpr = 0, fin_vgpr = 0, fin_sgpr = 0;
    // Register-only occupancy (Hier's register count) of the order the
    // search started from. With enforce_ideal_memory_tiers, that order can
    // differ from the region's original (incoming) order, whose occupancy
    // is RegionInfo::GetOriginalRegisterOnlyOccupancy.
    int start_register_only_occupancy = 0;
    // raw_all_factors_occupancy with registers.vgpr_buffer and
    // registers.sgpr_buffer counted as in use
    // (GCNRegisterTracker::GetBufferedAllFactorsRegionOnlyOccupancy). The
    // kernel's occupancy target is lowered to this; see
    // LowerKernelOccupancyTarget.
    int buffered_all_factors_occupancy = 0;
    // Accumulated VGPR spill area
    // (GCNRegisterTracker::GetVGPRSpillArea) for the region's
    // starting and final schedules respectively. Parallel to
    // start/fin_vgpr/sgpr above: a per-region snapshot of the
    // spill-area metric for telemetry.
    int64_t start_spill_area = 0;
    int64_t fin_spill_area = 0;

    // Per-subgraph search outcome for the search_outcomes.csv "sub{n}"
    // rows. Only the per-search fields are recorded; region-level
    // pressure/improved totals live on the region/outer row, not here.
    struct SubgraphOutcome {
      int nodes;
      SearchTerminationCause termination_cause;
      std::string winner;
      std::optional<float> bfs_pct;
      std::optional<int> bfs_ms, dfs_ms;
      std::optional<int> bfs_steps, dfs_steps;
    };
    // Non-empty only for decompose regions: one entry per scheduled
    // subgraph, in formation order (sub0, sub1, ...).
    std::vector<SubgraphOutcome> subgraph_rows;
  };
  // `decompose` says whether to cut the region into subgraphs and search
  // those first. If there's a `deadline`, the search stops by then, instead of
  // after the timeout in misched.txt.
  OccupancyPassRegionResult ScheduleRegionForMaximumOccupancy(
      RegionInfo &region, ScheduleGraph &graph, bool decompose,
      std::optional<SearchDeadline> deadline);

  // Builds the graph of regions_[sorted_index], then calls the version above.
  // The graph starts from the region's current order, unless
  // enforce_ideal_memory_tiers has to change it. So if this already ran on the
  // region, the new search starts from the order the last one found.
  OccupancyPassRegionResult
  ScheduleRegionForMaximumOccupancy(int sorted_index, bool decompose,
                                    std::optional<SearchDeadline> deadline);

  // Runs the peephole on the order that the searches above left
  // regions_[sorted_index] in, and applies the result (see Peephole.h).
  OccupancyPassRegionResult RunPeepholeOnRegion(int sorted_index,
                                                SearchDeadline deadline);

  // Builds the graph of regions_[sorted_index] and checks the order the
  // search would start from (see RunMaximizeOccupancyPass). Returns true if
  // that order meets kernel_occupancy_so_far and isn't spilling, so the
  // region doesn't need searching.
  bool CanSkipRegion(int sorted_index, int kernel_occupancy_so_far);

  // Writes a searched region's search_outcomes.csv rows: one for the
  // region, plus one per subgraph when decompose ran.
  void RecordOccupancySearchOutcomes(int sorted_index,
                                     const OccupancyPassRegionResult &result);

  // The kernel's occupancy target after a region's search: the lower of
  // kernel_occupancy_so_far and the region's result. Also lowers MFI's
  // occupancy to match. In optimize_every_region_past_occupancy_target
  // mode, returns kernel_occupancy_so_far unchanged.
  int LowerKernelOccupancyTarget(int kernel_occupancy_so_far,
                                 const OccupancyPassRegionResult &result);

  // How the occupancy pass's searches ended, for its PASS RESULT lines.
  struct OccupancyPassCounts {
    int attempted = 0;
    int fully_explored = 0;
    int timed_out = 0;
    int policy_satisfied = 0;
    int no_improvement = 0;

    // Counts one searched region under `cause`.
    void Count(SearchTerminationCause cause);
  };

  // Prints the occupancy pass's PASS RESULT lines.
  void PrintOccupancyPassResult(const OccupancyPassCounts &counts,
                                int kernel_occupancy) const;

  // Outer loop of the length pass. Iterates every region and calls
  // ScheduleRegionForLengthPass. Runs after RunMaximizeOccupancyPass
  // so MFI->getOccupancy() already reflects the kernel-wide ceiling
  // — the per-region DFS's occupancy-drop bound prevents the length
  // search from degrading occupancy. Direction (minimize vs maximize
  // length) is resolved from the typed config: default is minimize;
  // length.policy = max (LengthPolicy::kMax) flips to maximize.
  void RunLengthPass();

  // Aggregate stats returned by ScheduleRegionForLengthPass. Used by
  // the driver to print a PASS RESULT line at the end of the length
  // pass. Direction-neutral on its own — the driver interprets
  // "improved" against the active direction.
  struct LengthRegionStats {
    int input_length = 0;
    int output_length = 0;
    int floor = 0;
    bool timed_out = false;
    int nodes = 0;
    int orig_vgpr = 0, orig_sgpr = 0, fin_vgpr = 0, fin_sgpr = 0;
    // Accumulated VGPR spill area (GCNRegisterTracker::GetVGPRSpillArea)
    // for the region's input and final schedules respectively. Parallel
    // to the matching fields on OccupancyPassRegionResult.
    int64_t orig_spill_area = 0;
    int64_t fin_spill_area = 0;
    // Length pass is DFS-only; bfs_* stay blank on len rows.
    std::optional<int> dfs_ms, dfs_steps;
  };

  // Per-region worker for RunLengthPass. Resolves the length-pass
  // policy from misched.txt and dispatches accordingly — to one of
  // the length-MIN templated workers or to the dedicated length-MAX
  // worker. DfsSearch seeds best with the input schedule in every
  // case, so the output is guaranteed no worse than the current MF
  // order under the active direction. Returns per-region stats for
  // the outer loop to aggregate.
  LengthRegionStats ScheduleRegionForLengthPass(RegionInfo &region);

  // Aggregate stats returned by ScheduleRegionForPipeMixPass, used
  // by RunPipeMixPass for its PASS RESULT line and search_outcomes
  // rows.
  struct PipeMixRegionStats {
    int nodes = 0;
    int input_length = 0;
    int output_length = 0;
    int64_t input_credit = 0;
    int64_t output_credit = 0;
    int64_t perfect_credit = 0;
    bool timed_out = false;
    int orig_vgpr = 0;
    int orig_sgpr = 0;
    int fin_vgpr = 0;
    int fin_sgpr = 0;
    int orig_spill_area = 0;
    int fin_spill_area = 0;
    int dfs_ms = 0;
    int dfs_steps = 0;
  };

  // The pipe-mix pass (misched.txt flag `enable_pipe_mix_pass`;
  // knobs in the pipe_mix.* scope). Runs after the second pass,
  // taking its applied schedule as input; per region, maximizes
  // intermix credit (PipeStalenessTracker's measure) within the
  // configured length slack and the occupancy / spill bounds, and
  // applies the search result (never worse than the input — the
  // search seeds best with it). See DfsMaximizeIntermixPolicy.
  void RunPipeMixPass();

  // Per-region worker for RunPipeMixPass. Flat (no subgraph
  // formation); slack target = input_length * (100 + slack) / 100.
  PipeMixRegionStats ScheduleRegionForPipeMixPass(RegionInfo &region);

  // The min-adjusted-length pass (misched.txt flag `min_adjusted_length`;
  // replaces the length pass). Chooses the kernel's schedule and
  // occupancy jointly: for every reachable occupancy tier o — the
  // post-occupancy-pass ceiling down to the launch floor — schedule
  // every region for minimum RAW length under tier o's register budget
  // (divisor-1 graphs; the tier does not enter the search objective),
  // buffer without applying, and score each candidate at its ACTUAL
  // occupancy with the steady-state time-per-wave model, summed
  // across regions before the max (interleaved waves execute
  // different regions at the same time, so coverage crosses regions):
  //
  //   score = max(Σ_r issue_slots_r, ceil(Σ_r raw_length_r / o_act))
  //
  // Smallest score wins, ties to the higher actual occupancy; the
  // winner's schedules are committed and the occupancy target pinned
  // at its actual occupancy. The derivation of the score (assembly-
  // line/Little's-law model, why raw length replaced the per-edge
  // divided lens, worked examples, assumptions) is recorded in
  // llvm/docs/AMDGPUMinAdjustedLengthScheduler.md — read that before
  // changing the objective. Must run after RunMaximizeOccupancyPass:
  // its ceiling is the top tier and its committed schedules are a
  // search seed feasible at every tier at or below it (enforced at
  // config build time).
  void RunMinimizeAdjustedLengthPass();

  // One region's buffered schedule within a tier candidate. Produced
  // by SearchRegionAtOccupancyTier.
  struct MinAdjustedLengthRegionSchedule {
    // The best order the tier's search found, held as MachineInstr*
    // (stable across the graph rebuilds between search and commit).
    std::vector<MachineInstr *> order;
    // The order's raw schedule length (divisor-1 lens): the wave's
    // uncontended lifetime for this region, issue cycles plus exposed
    // latency stalls. Occupancy-independent, so it is measured once at
    // search time and the tier score is pure arithmetic on it.
    int raw_length = 0;
    // The first term of the min_adjusted_length score (see
    // MinAdjustedLengthCandidate::score_sum): a lower limit on the cycles
    // between waves finishing this region when many waves run at once.
    //
    // Each hardware unit works on one instruction at a time, for its issue
    // cycles, and every wave's instructions for it wait their turn. So waves
    // can't finish more often than once per the busiest unit's work per wave:
    // the largest of the per-unit totals
    // (ScheduleGraph::GetTotalIssueCyclesByUnit). The largest, not the sum,
    // because different units work at the same time. Example: under the
    // measured timing model, 100 v_fma_f64 at 4 issue cycles each keep the
    // vector ALU busy 400 cycles per wave.
    //
    // Why not the instruction count (one cycle per instruction, whatever its
    // unit): waves using different units issue in the same cycle. In
    // wave_overlap (gfx906_op_timing repo), a v_cmp wave and an s_add wave on
    // one SIMD each ran at their alone speed, about 1.7 instructions per cycle.
    //
    // Each unit's total must be one SIMD's share of that unit. It is for the
    // vector ALU (each SIMD's own) and for the LDS (the measured model's LDS
    // numbers were taken with all 4 SIMDs using it). For the scalar ALU and
    // the memory units it is unknown; see the table in
    // docs/AMDGPUIssueCyclesDesign.md.
    //
    // Doesn't depend on the order; recorded here so scoring needs no graph
    // access.
    int issue_slots = 0;
    // The order's launch-floor-clamped all-factors occupancy — this
    // region's contribution to the candidate's kernel-wide min.
    int achieved_occupancy = 0;
    // The region's search hit its wall-clock budget.
    bool timed_out = false;
  };

  // One occupancy tier's candidate kernel schedule, produced by
  // ScheduleKernelForOccupancyTier and scored/committed by
  // RunMinimizeAdjustedLengthPass. region_schedules is parallel to
  // regions_.
  struct MinAdjustedLengthCandidate {
    // The tier the searches ran under (sets the register budget).
    int searched_occupancy_tier = 0;
    // The kernel-wide occupancy the buffered schedules actually
    // achieve: min over regions of each schedule's launch-floor-clamped
    // all-factors occupancy. Never below searched_occupancy_tier (the
    // policy gate forbids dropping under the budget tier) but can be
    // ABOVE it — the budget only bounds pressure from above, so a
    // min-length schedule may land in a higher bracket than it was
    // searched under.
    int actual_occupancy = 0;
    // The candidate's score — the steady-state time per wave, with
    // the sums taken across regions BEFORE the max (interleaved waves
    // execute different regions at the same time, so one region's
    // stalls are covered by other regions' issue work):
    //   max(Σ issue_slots, ceil(Σ raw_length / actual_occupancy))
    // The first arm is the busiest unit's work per wave (occupancy
    // cannot reduce it); the second is the wave's total uncontended
    // lifetime divided by the resident-wave count (Little's law on
    // the residency slots). Occupancy only pays while the second arm
    // binds.
    int64_t score_sum = 0;
    bool timed_out = false;
    std::vector<MinAdjustedLengthRegionSchedule> region_schedules;
  };

  // Per-region weights for the min-adjusted-length score's sums — the
  // pass's estimate of how many times a wave executes each region,
  // applied to BOTH the issue floor and the lifetime. Returned vector
  // is parallel to regions_. kLoopDepth (the default): weight =
  // loop_weight_base ^ loop_depth(region's block), capped well below
  // int64 overflow; kNone: every weight 1. Tier-invariant. Prints the
  // weights so any tier vote can be audited by hand.
  std::vector<int64_t> ComputeMinAdjustedLengthRegionWeights() const;

  // Per-tier worker for RunMinimizeAdjustedLengthPass. Sets MFI's
  // occupancy target to `tier` (SetOccupancyTarget, position-
  // independent; the DFS policies read their register budget from the
  // target live), then runs SearchRegionAtOccupancyTier on every
  // region, buffering each best order. Computes the candidate's
  // actual occupancy and its score — pure arithmetic over the
  // recorded raw lengths, issue-slot counts, and `region_weights`
  // (parallel to regions_; see ComputeMinAdjustedLengthRegionWeights).
  // Raw length is occupancy-independent, so nothing is re-measured
  // (see score_sum).
  MinAdjustedLengthCandidate ScheduleKernelForOccupancyTier(
      int tier, ArrayRef<int64_t> region_weights);

  // Per-region worker for ScheduleKernelForOccupancyTier: min-RAW-
  // length search the region (divisor-1 graph — the tier does not
  // enter the search objective; the score's lifetime sum decomposes
  // over regions, so minimizing each region's raw length is optimal
  // at every tier), via the same two-phase length-min worker the
  // length pass uses, with the SPILL-BOUNDED min policy (spills are
  // inserted by RA after scheduling, so the score cannot price them —
  // see the comment at the call site), seeded with the current MF
  // order. The best schedule is returned in buffered form, NOT
  // applied — every tier must search from the same input. The tier
  // reaches the search only through the register budget: the caller
  // must already have set MFI's occupancy target to it.
  MinAdjustedLengthRegionSchedule SearchRegionAtOccupancyTier(
      RegionInfo &region);

  // Measure a buffered region order's schedule length under
  // `latency_divisor`: rebuild the region graph with that divisor and
  // replay the order through ScheduleGraph::MakeConstructorForInstrOrder.
  // The MF order is untouched during the sweep, so the rebuilt graph
  // has the same nodes and edges the tier's search saw — only the edge
  // weights differ.
  int MeasureBufferedOrderLength(const RegionInfo &region,
                                 const std::vector<MachineInstr *> &order,
                                 int latency_divisor);

  // Initialize per-function state. Called at the start of
  // RunHierarchicalScheduler / RunMaliciousScheduler. Stores mfi_
  // and resets occupancy to the pre-GCN-scheduler value.
  void InitFunction();

private:
  // After the occupancy pass, search at the target it reached. With
  // select_optimal_occupancy, also try lower targets. Every search starts
  // from the same instruction orders, so only the winning candidate is
  // applied.
  void RunWholeKernelScheduleSearch();

  // One region's instruction order and the measurements for that order.
  struct RegionCandidate {
    // MachineInstr pointers remain valid after WithRegionGraph destroys
    // the graph used to find this order.
    std::vector<MachineInstr *> order;
    // Cycles for one wave with unscaled instruction latencies.
    ScheduleTiming timing;
    // Waves per SIMD this region can accommodate with the configured
    // register buffers, before accounting for other regions.
    int buffered_occupancy = 0;
  };

  // All regions in a candidate share one occupancy target. Entry i holds
  // the schedule for regions_[i].
  struct KernelCandidate {
    int occupancy_target = 0;
    // Waves per SIMD the whole kernel can run with: the lowest
    // buffered_occupancy of its regions, but at least the launch minimum.
    // Can be higher than the target, which only limits register use.
    int achieved_occupancy = 0;
    // Some region needs more registers than a wave gets at the launch
    // minimum, so the register allocator is expected to spill. The register
    // counts include the configured buffers, so a kernel just over the limit
    // may not spill after all. `timing` leaves out the spill instructions.
    bool expects_spills = false;
    // The regions' cycle counts, weighted by how often each one runs.
    KernelTiming timing;
    std::vector<RegionCandidate> region_schedules;
  };

  // Set the kernel's occupancy target (waves per SIMD) and schedule every
  // region at that target. Return the orders without moving instructions
  // in the machine function.
  //
  // region_frequencies[i] is the estimated number of times regions_[i] runs
  // per run of the kernel.
  //
  // lower_target_candidate is the kernel's schedule at a lower target, or
  // null. Regions whose order there still fits keep it.
  KernelCandidate SearchKernelAtTargetOccupancy(
      int occupancy_target, ArrayRef<float> region_frequencies,
      const KernelCandidate *lower_target_candidate);

  // Write each candidate's order to an order file (see OrderReplay.h), in a
  // folder for its occupancy target:
  //   occupancy_orders/target_4/<start of the function's name>_<hash>.json
  void SaveCandidateOrders(ArrayRef<KernelCandidate> candidates) const;

  // Schedule the kernel at every occupancy target from the launch minimum up
  // to highest_target. Lower targets let each wave use more registers, which
  // may allow shorter schedules.
  //
  // Going up saves searches. Each target allows the same number of registers
  // as the one before it, or fewer. A region whose order still fits keeps it,
  // and only the others are searched again. For example, a wave gets 64 VGPRs
  // at a target of 4 and 48 at 5. An order found at 4 that needs 40 VGPRs is
  // kept at 5, but one that needs 60 isn't.
  //
  // Return one candidate per target, highest target first.
  std::vector<KernelCandidate> SweepOccupancyTargets(
      int highest_target, ArrayRef<float> region_frequencies);

  // Return the index of the candidate that `scorer` predicts to perform best.
  // Candidates that expect spills lose to those that don't, because their
  // timing leaves out the spills. occupancy_selection.tie_break decides between
  // equal scores.
  int FindBestCandidate(ArrayRef<KernelCandidate> candidates,
                        const OccupancyScorer &scorer) const;

  // Print the occupancy target that each occupancy_selection.method would
  // select, whichever one is in use. Once every candidate has been timed on the
  // GPU, this shows which method chooses best. Methods that can't work with the
  // active timing model are left out.
  void PrintChoiceOfEachMethod(ArrayRef<KernelCandidate> candidates) const;

  // Score every candidate with occupancy_selection.method, print the scores
  // and return the index of the best candidate (see FindBestCandidate).
  int SelectBestCandidate(ArrayRef<KernelCandidate> candidates,
                          const OccupancyScorer &scorer) const;

  // Find an instruction order for this region that meets the kernel's
  // occupancy target. Return the order and its measurements without
  // applying it.
  //
  // Normally the occupancy pass supplies the starting order. With
  // load_tiers, enforcing the tier edges can extend live ranges enough
  // to miss the target. First find an order that respects the tiers and
  // meets the target, then minimize length with those tier edges in place.
  //
  // lower_target_candidate is the region's result at a lower target, or null.
  // If its order meets this target too, return it without searching.
  RegionCandidate SearchRegionAtTargetOccupancy(
      const RegionInfo &region, int occupancy_target,
      const RegionCandidate *lower_target_candidate);

  // Try each load tier assignment on a fresh copy of the region graph.
  // Once an order meets the target, install its tier edges and make it
  // the input order on `graph` so length search preserves the tiers.
  //
  // `load_types` selects the loads to group. Call this once per load_tiers
  // pass. `graph` keeps the tier edges from earlier calls, so later calls
  // preserve those tiers. If no assignment meets the target, `graph` is
  // unchanged and only this pass's tiers are lost.
  //
  // If `allocation_check` isn't null, it must also predict that an order fits
  // after LLVM's register allocation before that order is accepted.
  //
  // Used with load_tiers.method=split. WholeKernelScheduleSearch.cpp's
  // LoadTierMerger does the same job for load_tiers.method=merge.
  void FindFeasibleLoadTierSchedule(ScheduleGraph &graph,
                                    const LoadTypes &load_types,
                                    int occupancy_target,
                                    AllocationCheck *allocation_check);

  void ApplyKernelSchedule(const KernelCandidate &candidate);

  // Searches for a schedule that maximizes the region's occupancy. The
  // search may form subgraphs in `graph`. It leaves machine instructions
  // and the kernel's occupancy target unchanged. Any returned schedule
  // refers to nodes owned by `graph`.
  //
  // BFS-DP computes its initial score by applying the configured occupancy
  // policy to the graph's input order. It prunes orders that can
  // only tie or fall short of that score. `SearchResult::schedule` can be
  // empty if no order beats the initial score or if BFS-DP times out
  // before finding a complete schedule.
  //
  // `decompose` says whether to cut the region into subgraphs and search
  // those first. It can only be true if occupancy.decompose is on.
  //
  // If there's a `deadline`, the search stops by then, instead of after the
  // timeout in misched.txt.
  SearchResult
  SearchRegionForMaximumOccupancy(ScheduleGraph &graph, bool decompose,
                                  std::optional<SearchDeadline> deadline);

  // Search for a shorter order that meets the kernel's occupancy target.
  // The graph's input order must already meet that target and sets the
  // spill limits for DfsMinimizeLengthBoundedSpillSignalsPolicy.
  //
  // The search may form subgraphs in `graph`. It returns the best order
  // found, or the input order if none was shorter, without applying it.
  //
  // The search asks `finished_order_check` before it accepts a shorter order,
  // unless it's empty.
  ScheduleConstructor SearchRegionForMinimumLengthWithSpillBounds(
      const RegionInfo &region, ScheduleGraph &graph,
      const FinishedOrderCheck &finished_order_check);

  // Run every shakedown / validation test. Called by
  // RunHierarchicalScheduler during development. All the individual
  // shakedown helpers (per-graph register trackers, schedule-
  // constructor round-trip, critical-path checks, etc.) live in
  // the anonymous namespace of Shakedowns.cpp and take whatever
  // state they need as explicit parameters; this method
  // orchestrates them with class state (MF, *LIS, EntrySU,
  // ExitSU, regions_).
  void RunAllShakedowns();

  // Shakedown for the min-adjusted-length pass's building blocks
  // (sentinel accessors, GetInstrOrder, MakeConstructorForInstrOrder):
  // replays the first region's input order over graphs built at
  // divisor 1 and at an adjusted divisor, checking each replay against
  // its graph's input constructor and the adjusted length against the
  // raw one. A member (defined in Shakedowns.cpp, like
  // RunAllShakedowns) because it builds region graphs via
  // WithRegionGraph.
  void RunInstrOrderReplayShakedowns();

  // Shakedowns for MemoryGraph and the classifier it's built with: unit tests
  // on test graphs, then checks of the real build on every region. A member
  // for the same reason as RunInstrOrderReplayShakedowns.
  void RunMemoryGraphShakedowns();

protected:
  // Apply a computed schedule order to the given region. Physically moves
  // MachineInstrs to match the order given by |scheduled_units|.
  // Every SUnit* must be non-null with a valid MachineInstr —
  // guaranteed when drawing from the SUnits vector that buildSchedGraph
  // populates (which only contains real instruction SUnits, not
  // the boundary EntrySU/ExitSU).
  // Must be called within a BeginRegion/EndRegion pair.
  void ApplyScheduleOrder(
      const RegionInfo &region,
      const std::vector<SUnit *> &scheduled_units);

  // Overload: extract the real-instruction order from a completed
  // ScheduleConstructor (GetInstrOrder) and delegate to the
  // MachineInstr* overload below.
  void ApplyScheduleOrder(
      const RegionInfo &region,
      const ScheduleConstructor &sc);

  // Overload: apply an order held as MachineInstr pointers — the form
  // the min-adjusted-length pass buffers per tier. A ScheduleConstructor
  // cannot be buffered across regions/tiers: it is a view over a
  // ScheduleGraph that WithRegionGraph destroys, and the graph's SUnit
  // backpointers go stale on the next buildSchedGraph anyway.
  // MachineInstr* is owned by the MachineFunction and survives every
  // rebuild (see WithRegionGraph's persistence contract). This is the
  // primitive that does the actual instruction moves; the SUnit*
  // overload reduces to it.
  void ApplyScheduleOrder(
      const RegionInfo &region,
      const std::vector<MachineInstr *> &scheduled_instrs);

  // Set up ScheduleDAGMILive state for the given region so that
  // moveInstruction() and other inherited methods work correctly.
  // Calls startBlock and enterRegion.
  void BeginRegion(const RegionInfo &region);

  // Clean up after scheduling a region.
  // Calls exitRegion and finishBlock.
  void EndRegion(const RegionInfo &region);

  // Process a region by calling BeginRegion, the provided action, then
  // EndRegion. Returns whatever the action returns.
  template <typename F>
  auto ProcessRegion(const RegionInfo &region, F action) {
    BeginRegion(region);
    if constexpr (std::is_void_v<decltype(action())>) {
      action();
      EndRegion(region);
    } else {
      auto result = action();
      EndRegion(region);
      return result;
    }
  }
};

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_H
