//===- HierarchicalConfigEnums.h - HS config axis enums ---------*- C++ -*-===//
//
// The plain enum classes for the HierarchicalScheduler's config axes: the
// search algorithm, the occupancy metric, and the length objective. Split out
// from HierarchicalConfig.h so low-level headers (e.g. BfsDpSettings.h) can name
// an OccupancyPolicy without pulling in HierarchicalConfig.h's heavy transitive
// includes (SubgraphFormation.h -> ScheduleGraph.h, DominatorTree.h, ...), which
// are needed only by the config *structs*, not these enums. HierarchicalConfig.h
// includes this and adds the structs.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIGENUMS_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIGENUMS_H

namespace llvm {
namespace hierarchical_scheduler {

/// `search` axis (occupancy pass only): the base scheduling algorithm.
///   kDfs      - depth-first occupancy search.
///   kBfsDp    - BFS / dynamic-programming partition search; may bail
///               (timeout / score-bound) and return no schedule.
///   kBfsDpDfs - BFS-DP with a DFS fallback, so a schedule is always
///               produced.
enum class Search { kDfs, kBfsDp, kBfsDpDfs };

/// Occupancy-pass primary metric. Applies to both flat and decompose-outer
/// search; inner per-subgraph searches in decompose are always continuous.
///   kContinuousOccupancy                 - continuous register-occupancy score.
///   kIntegerOccupancy                    - integer register-occupancy level.
///   kIntegerOccupancyRefineSpillArea     - integer occupancy with VGPR spill
///                                          area as a same-occupancy tiebreak.
///   kContinuousOccupancyRefineSpillArea  - continuous occupancy score with
///                                          VGPR spill area as a same-score
///                                          tiebreak. Finer primary than the
///                                          integer variant.
///   kContinuousOccupancyPastTarget       - like kContinuousOccupancy, but the
///                                          search doesn't stop when it reaches
///                                          the occupancy target. Only for the
///                                          searches inside subgraphs, so
///                                          misched.txt can't select it.
/// Validated at Build():
///   kIntegerOccupancyRefineSpillArea and kContinuousOccupancyRefineSpillArea
///   both require search=dfs (BFS-DP is not equipped for area today).
///   max_occ_above_input requires search=dfs (BFS-DP ignores the cap).
enum class OccupancyPolicy {
  kContinuousOccupancy,
  kIntegerOccupancy,
  kIntegerOccupancyRefineSpillArea,
  kContinuousOccupancyRefineSpillArea,
  kContinuousOccupancyPastTarget,
};

/// `policy` axis (length pass only): the length pass's objective.
///   kMin                - minimize schedule length (base).
///   kMinRefineIlp       - minimize, then refine ILP among same-length
///                         completions.
///   kMinRefineOccupancy - minimize, then refine occupancy likewise.
///   kMax                - maximize length (control / worst-legal
///                         baseline).
enum class LengthPolicy {
  kMin,
  kMinRefineIlp,
  kMinRefineOccupancy,
  // length-min with a hard upper bound on VGPR spill area equal to
  // the input baseline's accumulated spill area. Use after the
  // occupancy pass has nailed spill: this prevents length-min from
  // making spill worse while chasing shorter schedules.
  kMinBoundedSpillSignals,
  kMax,
};

/// `min_adjusted_length.region_weighting` axis: how the min-adjusted-
/// length pass weights each region inside BOTH sums of its score
/// (issue floor and wave lifetime) — i.e., its estimate of how many
/// times a wave executes the region.
///   kNone      - every region weight 1 (trip-count-blind).
///   kLoopDepth - weight = loop_weight_base ^ loop_depth(region): a
///                tunable, auditable stand-in for unknown trip counts,
///                so hot inner-loop regions outvote cold straight-line
///                code in the tier decision. (A future `mbfi` value —
///                MachineBlockFrequencyInfo static frequencies — is
///                the upgrade path if PGO arrives or branchy kernels
///                are shown to mispick tiers; deliberately not
///                implemented while its ~31^depth guess would be both
///                untunable and harder to audit than this one.)
enum class RegionWeighting { kNone, kLoopDepth };

/// `min_adjusted_length.tie_break` axis: which occupancy tier wins when
/// two tiers tie on the min-adjusted-length score. Ties are common —
/// issue-bound regions score issue_slots at every tier — so this choice
/// carries real weight.
///   kHighestOccupancy - more waves dampen a latency misestimate
///                       (insurance against model error).
///   kLowestOccupancy  - fewer waves means a bigger per-wave register
///                       budget, which lowers downstream register-
///                       allocator pressure the score cannot see
///                       (global live ranges spill without any region
///                       exceeding its per-region budget).
///
/// Also the `occupancy_selection.tie_break` axis, which decides between two
/// schedules with exactly equal scores by the occupancy each one achieves.
enum class OccupancyTieBreak { kHighestOccupancy, kLowestOccupancy };

/// `occupancy_selection.method` axis: how select_optimal_occupancy compares
/// the kernel's schedules at different occupancies.
///   kMva                    - mean value analysis, a queueing model. The
///                             waves on all four SIMDs of a compute unit
///                             queue for its hardware units, and the model
///                             predicts how long they wait.
///   kBusiestUnitUtilization - estimate how often the kernel's busiest
///                             hardware unit is busy, assuming the waves
///                             reach it at independent times. Ignores
///                             waiting for the other units.
///   kLengthPerWave          - the length of one wave's schedule divided by
///                             the occupancy. Ignores waiting for units
///                             altogether.
enum class OccupancySelectionMethod {
  kMva,
  kBusiestUnitUtilization,
  kLengthPerWave
};

/// `load_tiers.edges` axis: which instructions in a memory tier must issue
/// before every instruction in later tiers. The original dependencies apply
/// either way.
///   kFull         - all of them.
///   kOrderedLoads - only the tier's selected loads. The loads still issue in
///                   tier order, but an instruction that uses a load's result
///                   can wait until after loads in later tiers.
///
/// For example, suppose tier 0 holds load A, tier 1 holds load B and an add
/// that uses A's result, and tier 2 holds load C. Both policies order A before
/// B and B before C. Only kFull also requires the add to issue before C.
enum class TierEdgePolicy { kFull, kOrderedLoads };

/// `load_tiers.method` axis: how to find memory tiers whose order fits the
/// registers. Both first try the ideal tiers, where every load is in the
/// earliest tier its dependencies allow. They differ in what they do when
/// that needs too many registers.
///   kMerge - start from the tiers that the region's current order already
///            has. That order fits, but it may have many small tiers. Merge
///            neighboring tiers for as long as the order still fits.
///   kSplit - start from the ideal tiers and move loads to later tiers until
///            an order fits. Runs occupancy searches along the way, so it can
///            take much longer.
enum class LoadTierMethod { kMerge, kSplit };

/// `pipe_mix.curve` axis: shape of the pipe-mix credit ramp below a
/// pipe's target spacing (see PipeStalenessTracker::CreditCurve, which
/// this maps onto 1:1).
///   kLinear - credit proportional to capped staleness (default).
///   kSqrt   - concave; strictly prefers even sub-saturation splits.
enum class PipeMixCurve { kLinear, kSqrt };

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIGENUMS_H
