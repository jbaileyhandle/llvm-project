//===- HierarchicalConfig.h - Typed HS config from misched.txt --*- C++ -*-===//
//
// HierarchicalConfig is the HierarchicalScheduler's typed view of the
// scoped "<scope>.<key> = <value>" settings that
// MachineInstrSchedulerConfig parses from misched.txt and stores
// uninterpreted (the generic layer). HierarchicalConfig::Build(cfg) runs
// only for the HierarchicalScheduler: it expands presets, maps the
// scoped strings to typed enums + params, validates the axis
// constraints, and fatals on any unknown scope, key, or value.
//
// The occupancy and length passes get *different* config structs,
// because they vary along different dimensions: the occupancy pass has
// a fixed objective (maximize occupancy) but a choosable search
// algorithm; the length pass has a fixed algorithm (DFS) but a
// choosable objective (its `policy`). The two share only the formation
// axis + params (both carve subgraphs the same way). Global toggles that
// belong to neither pass (malicious variant, shakedowns, DAG dump,
// edge-latency scaling) are top-level fields, set in misched.txt as
// "name = true|false".
//
// See llvm/docs/AMDGPUSchedulerConfigDesign.md (§4 axis model, §8 layer).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIG_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIG_H

#include "HierarchicalConfigEnums.h" // Search, OccupancyPolicy, LengthPolicy
#include "MemoryGraph.h" // LoadTypes
#include "SubgraphFormation.h" // SubgraphScheduleMode, SubgraphFormationStrategy
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace llvm {

class MachineInstrSchedulerConfig;

namespace hierarchical_scheduler {

/// Occupancy target reported when occupancy.optimize_every_region_past_occupancy_target
/// is set: one past any achievable waves/SIMD (gfx906's hardware max is 10),
/// so the occupancy search is never "already at the target" and keeps
/// maximizing occupancy (= minimizing register pressure) on every region.
/// Consulted by GCNRegisterTracker::GetConfiguredMachineFunctionOccupancyTarget
/// and the occupancy pass's per-region skip.
inline constexpr unsigned kAboveHardwareMaxOccupancy = 11;

/// The default time for searching a region, in us for each of its instructions.
/// The occupancy and the length pass get this much each. It's also what BnB
/// gets (see optsched-cfg/sched.ini).
inline constexpr int kDefaultTimePerInstrUs = 5000;

/// Occupancy-pass configuration. Fixed objective (maximize occupancy),
/// so no `policy`; varies on the search algorithm and (when a formation
/// is chosen) the decompose/mode install. Default (no scoped keys) is a
/// flat DFS search, decompose off -- deliberately flat; note the
/// historical default instead formed dom-tree subgraphs.
struct OccupancyConfig {
  // strategy + mode + min-cut settings. Only decompose uses them.
  FormationConfig formation{SubgraphFormationStrategy::kMinCut};
  // For a flat (non-decompose) run this is the whole search; for decompose it
  // is the OUTER (among-subgraphs) search.
  Search search = Search::kDfs;
  // The INNER (within-subgraph "make") search used by decompose. Default kDfs
  // (DFS-only make, comparable to Hier-Plain). occupancy.inner_search=bfsdp+dfs
  // selects the historical behavior (BFS-DP first, DFS on timeout). Ignored
  // when decompose is off.
  Search inner_search = Search::kDfs;
  // Spill-aware by default: continuous occupancy with VGPR spill area as a
  // same-score tiebreak. Requires search=dfs (the default above); a config
  // that switches to BFS-DP must also set a non-refine policy.
  OccupancyPolicy policy = OccupancyPolicy::kContinuousOccupancyRefineSpillArea;
  bool decompose = false;
  // Recursive decompose: when on (with decompose + mincut formation), split
  // each level into at most 4 subgraphs and recurse down to
  // ~target_subgraph_size-node leaves, instead of one flat decomposition.
  // Composes with the serialized/interleaved subgraph install mode
  // (formation.mode) and with the (policy, search) pair; deeper levels'
  // outer searches are always continuous.
  bool decompose_recursive = false;
  // Max subgraphs per level when decompose_recursive is on (the mincut part
  // cap). Default 4 ("at most 4"); e.g. 2 gives a binary recursion. Ignored
  // unless decompose_recursive is on.
  int decompose_max_parts = 4;
  // Whether to search the whole region without decomposing it first
  // (occupancy.flat_search_first). Decompose then runs only if that search
  // timed out. It starts from the order the first search found, and keeps that
  // order unless it finds a better one. The first search and decompose's OUTER
  // search can each take up to search.timeout. Requires decompose. Not
  // supported with load_tiers.method=split.
  bool flat_search_first = false;

  // Whether to run the peephole after the other occupancy searches
  // (occupancy.peephole). It lowers the register use of the order they found,
  // one window of instructions at a time; see Peephole.h. Requires
  // time_per_instr_us below, which says how long it can take.
  bool peephole = false;

  // Occupancy-target cap. When set to X, lower the function occupancy target
  // to min(structural_max, input_occ + X) before the pass, so the search aims
  // for at most X notches above the input schedule's occupancy instead of
  // squeezing maximally (which can over-constrain registers at the cost of
  // ILP/length). Also switches decompose's OUTER search to DFS — the only
  // outer search that honors the lowered target (BFS-DP maximizes
  // regardless). Unset = no cap, BFS-DP outer (default).
  std::optional<int> max_occ_above_input;

  // When set, the occupancy pass optimizes EVERY region to its minimum register
  // pressure instead of stopping once the function occupancy target is met: it
  // neither skips a region whose input occupancy already meets the target nor
  // lets a region's search early-exit at the target. Implemented by reporting
  // kAboveHardwareMaxOccupancy as the target (so it is never reached) and not
  // lowering the MFI target between regions. For measuring the true achievable
  // pressure floor; mutually exclusive with max_occ_above_input (the opposite
  // direction).
  bool optimize_every_region_past_occupancy_target = false;

  // Per-region wall-clock budget, us (occupancy.search.timeout), for the
  // PRIMARY search whichever it is: flat BFS-DP, flat DFS, and the BFS-DP of
  // bfsdp+dfs. 0 means "no timeout" — run the search to completion. 10s default.
  // The config key is given in milliseconds and scaled to microseconds on parse;
  // the search carries the budget in microseconds so sub-millisecond
  // per-instruction budgets are enforced without truncation.
  // Only used when time_per_instr_us below is empty.
  int timeout_us = 10000000;
  /// Budget for the DFS BACKUP in bfsdp+dfs (occupancy.search.fallback_timeout),
  /// us. nullopt means "same as timeout_us"; 0 means "no timeout".
  std::optional<int> fallback_timeout_us;

  /// Effective fallback budget in us (explicit value, else the primary); 0 is
  /// "no timeout". Used for display.
  int GetFallbackTimeoutUs() const {
    return fallback_timeout_us.value_or(timeout_us);
  }

  /// Primary / fallback budgets as the search classes' optional<int64_t>, where
  /// a config value of 0 maps to nullopt ("run to completion").
  std::optional<int64_t> SearchTimeoutOrUnlimited() const {
    return timeout_us == 0 ? std::nullopt : std::optional<int64_t>(timeout_us);
  }
  std::optional<int64_t> FallbackTimeoutOrUnlimited() const {
    int us = GetFallbackTimeoutUs();
    return us == 0 ? std::nullopt : std::optional<int64_t>(us);
  }

  // Decompose-only: budgets for the INNER (within-subgraph "make") search,
  // separate from the outer/flat search above. occupancy.inner_search.timeout
  // is the primary; occupancy.inner_search.fallback_timeout is the DFS backup
  // when inner_search is bfsdp+dfs (nullopt = same as inner_timeout_us). 0 =
  // "no timeout". Default 5s matches the historical per-subgraph make budget.
  int inner_timeout_us = 5000000;
  std::optional<int> inner_fallback_timeout_us;

  int GetInnerFallbackTimeoutUs() const {
    return inner_fallback_timeout_us.value_or(inner_timeout_us);
  }
  std::optional<int64_t> InnerSearchTimeoutOrUnlimited() const {
    return inner_timeout_us == 0 ? std::nullopt
                                 : std::optional<int64_t>(inner_timeout_us);
  }
  std::optional<int64_t> InnerFallbackTimeoutOrUnlimited() const {
    int us = GetInnerFallbackTimeoutUs();
    return us == 0 ? std::nullopt : std::optional<int64_t>(us);
  }

  // Per-instruction occupancy-search budget (us/instruction), mirrored from the
  // misched global time_per_instr_occupancy_us. When set, overrides the flat
  // search.timeout config; disallowed alongside an explicit flat timeout, a
  // non-dfs search, or recursive decompose (all enforced in Build).
  //
  // If misched.txt doesn't set it, Build uses kDefaultTimePerInstrUs. It stays
  // empty with the settings that it's disallowed with, and the flat timeouts
  // apply instead.
  std::optional<int> time_per_instr_us;
  // Whether the flat search.timeout / inner_search.timeout were set as explicit
  // user keys (not via a preset). Only the explicit form conflicts with a
  // per-instruction budget.
  bool timeout_explicitly_set = false;
  bool inner_timeout_explicitly_set = false;

  /// The total time (us) for all of a region's occupancy searches, if
  /// time_per_instr_us is set. SearchDeadlines.h shares it between them.
  /// Otherwise it's empty, and each search has its own flat timeout.
  /// No floor: a sub-millisecond total budget stays sub-millisecond.
  std::optional<int64_t> GetRegionTimeUs(int num_instructions) const {
    if (!time_per_instr_us.has_value()) {
      return std::nullopt;
    }
    return static_cast<int64_t>(*time_per_instr_us) * num_instructions;
  }
};

/// Length-pass configuration. Fixed algorithm (DFS), so no `search` /
/// `decompose`; varies on the objective `policy`. Shares the formation
/// axis + params with the occupancy pass. Default (no scoped keys) is
/// flat length-min, formation off -- deliberately flat; note the
/// historical default instead formed dom-tree subgraphs.
struct LengthConfig {
  FormationConfig formation; // strategy + mode + min-cut settings
  // Spill-aware by default: minimize length but never let the length pass
  // push VGPR spill area above the input schedule's. (No search constraint —
  // the length pass is DFS-only regardless.)
  LengthPolicy policy = LengthPolicy::kMinBoundedSpillSignals;

  // Whether the length search stops adding registers when they're nearly full
  // (length.free_registers_when_nearly_full). It then ranks instructions that
  // don't add registers first, and may wait for one even if another
  // instruction could issue right away. See NearlyFullLess in
  // SearchPolicies.cpp.
  bool free_registers_when_nearly_full = false;

  // Whether the length search prefers instructions that are known to leave a
  // finishable tail (length.prefer_known_finishable_tail). The tail is
  // everything the search hasn't issued yet. It's finishable if some order of
  // it stays within the register limits. The search looks for one
  // by issuing the tail in the order the search started from, and by
  // remembering the ones it found earlier (FinishableSetCache). See
  // FitOrderedReadyList. Requires length.formation=none and the default
  // length.policy.
  bool prefer_known_finishable_tail = false;

  // Whether a search for specific schedule lengths runs before the normal
  // length search (length.exact_target_search). The normal search accepts
  // anything shorter than the best order so far. This one picks a target length
  // and only accepts orders that are at most that long. It picks the targets by
  // binary search. See RunIterativeLengthMinPhase.
  //
  // It has its own length.search.timeout, so it can double the time the length
  // pass takes. It also runs in the other passes that use the length search:
  // load_tiers, select_optimal_occupancy and min_adjusted_length.
  bool exact_target_search = false;

  // Whether Hier predicts how many registers LLVM's allocator will use, instead
  // of relying only on the number of live registers
  // (length.simulate_register_allocation). The allocator often needs more
  // registers than are live, so a schedule can get fewer waves than its live
  // registers suggest. AllocationSimulator makes the prediction.
  //
  // Hier uses the prediction to:
  //   - Lower the occupancy target after the occupancy pass, if the kernel
  //     can't reach it. For example, 28 live VGPRs allow 9 waves on gfx906, but
  //     if the allocator will use 31, only 8 fit. With a target of 8, later
  //     passes can use up to 32 VGPRs. With a target of 9, they would have to
  //     stay within 28 for a wave the kernel won't get.
  //   - Reject orders in the length pass that would cost waves. See
  //     AllocationCheck. The pass that load_tiers and select_optimal_occupancy
  //     run instead of the length pass does this too, also when it picks the
  //     tiers. The one that min_adjusted_length runs doesn't. Neither does the
  //     pipe-mix pass, which can reorder regions after the length pass
  //     (enable_pipe_mix_pass).
  //
  // Requires length.formation=none.
  bool simulate_register_allocation = true;

  // Per-region wall-clock budget, us (length.search.timeout), for each length
  // DFS phase. 0 means "no timeout". DFS-only, so there is no fallback budget.
  // 10s default matches the historical DfsSearch default the length pass used.
  // The config key is given in milliseconds and scaled to microseconds on parse.
  // Only used when time_per_instr_us below is empty.
  int timeout_us = 10000000;
  // Whether length.search.timeout was set as an explicit user key (conflicts
  // with a per-instruction budget). No preset sets it, so any set is explicit;
  // tracked the same way as the occupancy timeouts for consistency.
  bool timeout_explicitly_set = false;

  std::optional<int64_t> SearchTimeoutOrUnlimited() const {
    return timeout_us == 0 ? std::nullopt : std::optional<int64_t>(timeout_us);
  }

  // Per-instruction length-search budget (us/instruction), mirrored from the
  // misched global time_per_instr_length_us. The length pass is not
  // hierarchical, so the full rate applies (no halving).
  // If misched.txt sets neither it nor length.search.timeout, Build uses
  // kDefaultTimePerInstrUs.
  std::optional<int> time_per_instr_us;

  /// Effective length-search timeout (us) over `graph_size` nodes: the
  /// per-instruction budget (full rate) when set, else `flat`. No floor.
  std::optional<int64_t> EffectiveTimeout(int graph_size,
                                          std::optional<int64_t> flat) const {
    if (!time_per_instr_us.has_value()) {
      return flat;
    }
    int64_t us = static_cast<int64_t>(*time_per_instr_us) *
                 static_cast<int64_t>(graph_size);
    return us <= 0 ? std::nullopt : std::optional<int64_t>(us);
  }
};

/// Config for the min-adjusted-length pass. `enabled` mirrors the bare
/// `min_adjusted_length` flag; the other fields come from the
/// `min_adjusted_length.*` scope.
struct MinAdjustedLengthConfig {
  // Run the pass (replaces the length pass; requires the occupancy
  // pass — see RunMinimizeAdjustedLengthPass).
  bool enabled = false;
  // How regions are weighted inside both sums of the score
  // (min_adjusted_length.region_weighting = none | loop_depth).
  // Loop-depth weighting is the default: an unweighted sum lets long
  // cold prologues outvote hot inner loops; `none` is the opt-out for
  // experiments.
  RegionWeighting region_weighting = RegionWeighting::kLoopDepth;
  // The base K of the kLoopDepth weight K^depth
  // (min_adjusted_length.loop_weight_base). Tunable stand-in for
  // unknown trip counts; requires region_weighting=loop_depth.
  int loop_weight_base = 10;
  // Which occupancy tier wins a score tie
  // (min_adjusted_length.tie_break = highest_occupancy |
  // lowest_occupancy). See OccupancyTieBreak for the trade.
  OccupancyTieBreak tie_break = OccupancyTieBreak::kHighestOccupancy;
};

/// Config for choosing the kernel's occupancy (misched.txt flag
/// `select_optimal_occupancy`; settings in the `occupancy_selection.*`
/// scope).
struct OccupancySelectionConfig {
  // Schedule the kernel at several occupancy targets and keep the schedule
  // that `method` predicts to perform best. Set only from the bare
  // `select_optimal_occupancy` flag in Build().
  bool enabled = false;
  // How the schedules are compared (occupancy_selection.method = mva |
  // busiest_unit_utilization | length_per_wave).
  OccupancySelectionMethod method = OccupancySelectionMethod::kMva;
  // Which schedule to keep when scores are equal
  // (occupancy_selection.tie_break = highest_occupancy | lowest_occupancy).
  OccupancyTieBreak tie_break = OccupancyTieBreak::kHighestOccupancy;
  // Write every schedule we choose from to an order file
  // (occupancy_selection.save_orders = on | off), so that each one can be
  // compiled and timed on the GPU. That shows whether we chose the fastest.
  // The files go in occupancy_orders/; see SaveCandidateOrders.
  bool save_orders = false;
};

/// Config for the pipe-mix pass (misched.txt flag
/// `enable_pipe_mix_pass`; knobs in the `pipe_mix.*` scope). A third
/// per-region search after the length pass: maximize intermix credit
/// (PipeStalenessTracker's measure — every HW issue pipe's
/// instructions spread evenly for co-issue) subject to a length
/// slack over the input schedule, the occupancy target, and the
/// input schedule's spill signals.
struct PipeMixConfig {
  // Run the pass. Set only from the bare `enable_pipe_mix_pass` flag
  // in Build() — not independently configurable. Requires the length
  // pass or min_adjusted_length to have produced the input schedule.
  bool enabled = false;

  // Allowed length regression over the input schedule, percent
  // (pipe_mix.length_slack_percent): a region's search accepts
  // schedules up to input_length * (100 + slack) / 100 cycles.
  int length_slack_percent = 5;

  // Cap on per-pipe target spacing (pipe_mix.spacing_ceiling), in
  // visible-instruction positions; forwarded to
  // PipeStalenessTracker::Options::spacing_ceiling. Legal range
  // [1, PipeStalenessTracker::kMaxSpacingCeiling].
  int spacing_ceiling = 16;

  // Credit ramp shape (pipe_mix.curve = linear | sqrt); forwarded to
  // PipeStalenessTracker::Options::curve.
  PipeMixCurve curve = PipeMixCurve::kLinear;

  // Whether kOther instructions earn credit (pipe_mix.track_other);
  // forwarded to PipeStalenessTracker::Options::track_other_pipe.
  bool track_other = true;

  // Reset all pipes to saturated after scheduling an s_barrier
  // (pipe_mix.reset_on_barrier); forwarded to
  // PipeStalenessTracker::Options::reset_on_barrier.
  bool reset_on_barrier = true;

  // Per-region wall-clock budget, us (pipe_mix.search.timeout, given
  // in microseconds like length.search.timeout). 0 = no timeout.
  int timeout_us = 10000000;
  // Whether pipe_mix.search.timeout was set explicitly (conflicts
  // with the per-instruction budget).
  bool timeout_explicitly_set = false;

  std::optional<int64_t> SearchTimeoutOrUnlimited() const {
    return timeout_us == 0 ? std::nullopt : std::optional<int64_t>(timeout_us);
  }

  // Per-instruction search budget (us/instruction), mirrored from
  // the misched global time_per_instr_pipe_mix_us.
  std::optional<int> time_per_instr_us;

  /// Effective search timeout (us) over `graph_size` nodes: the
  /// per-instruction budget when set, else `flat`. No floor.
  std::optional<int64_t> EffectiveTimeout(int graph_size,
                                          std::optional<int64_t> flat) const {
    if (!time_per_instr_us.has_value()) {
      return flat;
    }
    return static_cast<int64_t>(*time_per_instr_us) * graph_size;
  }
};

/// Registers to keep free below every register limit (the `registers.*`
/// scope). Wherever Hier compares register pressure with a limit or turns
/// pressure into an occupancy, it counts pressure plus the buffer, which
/// lowers both the occupancy-target limit and the spill cap. A count that
/// fits a limit doesn't always fit the registers: 64- and 128-bit values
/// need adjacent ones (see llvm/docs/AMDGPURegisterBufferPlan.md).
/// 0 = no buffer, Hier's behavior without the scope.
struct RegisterBufferConfig {
  // VGPRs to keep free (registers.vgpr_buffer).
  int vgpr_buffer = 0;
  // SGPRs to keep free (registers.sgpr_buffer).
  int sgpr_buffer = 0;
};

/// The HierarchicalScheduler's whole typed configuration, built once at
/// scheduler init by Build(). Call sites read typed fields (e.g.
/// `hs.occupancy.search == Search::kBfsDp`) instead of querying the generic
/// MachineInstrSchedulerConfig.
struct HierarchicalConfig {
  OccupancyConfig occupancy;
  LengthConfig length;

  // Global toggles that belong to neither pass. Set in misched.txt as bare
  // flags (e.g. `run_shakedowns`); the generic config owns the spelling and
  // validation, and Build() mirrors them here. Defaults below apply when the
  // flag is absent.
  bool malicious = false;            // run the malicious variant instead
  bool run_shakedowns = false;       // run validation harnesses
  bool dump_subgraph_dag = false;    // dump region DAGs for the viewer
  bool dump_search_outcomes = false; // per-search outcome and progress CSVs
  bool scale_edge_latencies = false; // scale edge latency by target occupancy
  bool live_out_latency = false;     // exit waits for values leaving the region
  // Every region graph gets ideal memory tier edges right after it's built
  // (ScheduleGraph::EnforceIdealMemoryTiers).
  bool enforce_ideal_memory_tiers = false;
  bool skip_occupancy_pass = false;  // bypass RunMaximizeOccupancyPass entirely
  bool skip_length_pass = false;     // bypass RunLengthPass entirely
  // Reject an order that a search would accept if LLVM's register tracker
  // says it allows fewer waves than ours does. LLVM's tracker can overcount:
  // it counts register parts that are read but never written, which don't
  // need a register. RegisterCompositionAnalysis compares the two trackers'
  // counts for the final order whether this is on or off.
  bool verify_with_llvm_tracker = false;
  // Group loads into tiers when scheduling each region.
  bool load_tiers = false;
  // The types of loads each load_tiers pass groups, in the order the passes
  // run (load_tiers.passes). Each pass keeps the tiers of the passes before
  // it. Build() fills this in. By default, one pass groups vector and FLAT
  // loads.
  //
  // In misched.txt, commas separate passes and `+` puts several types in one
  // pass. For example, `vector,lds+scalar` groups vector and FLAT loads, then
  // groups LDS and scalar loads together.
  std::vector<LoadTypes> load_tier_passes;
  // Which instructions in a tier must issue before later tiers, in every
  // load_tiers pass (load_tiers.edges).
  TierEdgePolicy load_tier_edge_policy = TierEdgePolicy::kFull;
  // How every load_tiers pass finds tiers that fit (load_tiers.method).
  LoadTierMethod load_tier_method = LoadTierMethod::kMerge;
  // Compare kernel schedules at multiple occupancy targets and choose
  // the best one (see OccupancySelectionConfig).
  OccupancySelectionConfig occupancy_selection;
  // The min-adjusted-length pass (see MinAdjustedLengthConfig and
  // RunMinimizeAdjustedLengthPass). enabled requires the occupancy
  // pass, so it is incompatible with skip_occupancy_pass (enforced in
  // Build).
  MinAdjustedLengthConfig min_adjusted_length_config;
  PipeMixConfig pipe_mix_config;
  // Registers kept free below every register limit, in every pass (see
  // RegisterBufferConfig).
  RegisterBufferConfig register_buffers;
  // Paths from misched.txt's `order_file` lines. Each file gives one
  // function's instruction order, replayed after the configured scheduler
  // has run.
  std::vector<std::string> order_files;

  bool UsesWholeKernelScheduleSearch() const {
    return load_tiers || occupancy_selection.enabled;
  }

  /// Build the typed config from the generic config's scoped settings.
  /// Per pass: built-in defaults -> named preset (if any) -> explicit
  /// scoped keys; strings map to enums; the axis constraints are
  /// enforced; an unknown scope, key, or value is a fatal error. Only
  /// call for the HierarchicalScheduler.
  static HierarchicalConfig Build(const MachineInstrSchedulerConfig &cfg);

  /// Cached singleton: Build(MachineInstrSchedulerConfig::GetConfig())
  /// once, then return that instance on every call. The config is static
  /// for the run, so HS call sites read this rather than rebuilding or
  /// threading a reference. Only meaningful for the HierarchicalScheduler.
  static const HierarchicalConfig &Get();

  std::string ToString() const;
  void DebugPrint() const;
};

/// Return the name that misched.txt uses for `method`.
StringRef OccupancySelectionMethodName(OccupancySelectionMethod method);

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIG_H
