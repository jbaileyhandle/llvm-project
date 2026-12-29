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

/// Occupancy-pass configuration. Fixed objective (maximize occupancy),
/// so no `policy`; varies on the search algorithm and (when a formation
/// is chosen) the decompose/mode install. Default (no scoped keys) is a
/// flat DFS search, formation off -- deliberately flat; note the
/// historical default instead formed dom-tree subgraphs.
struct OccupancyConfig {
  FormationConfig formation; // strategy + mode + min-cut settings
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

  // When the search has reached the same set of issued instructions before,
  // whether to keep the new order if it leaves more free registers of some
  // width (occupancy.compare_free_registers). Otherwise only the registers
  // needed so far are compared. Requires registers.count_by=highest_assigned.
  bool compare_free_registers = false;

  // Per-region wall-clock budget, us (occupancy.search.timeout), for the
  // PRIMARY search whichever it is: flat BFS-DP, flat DFS, and the BFS-DP of
  // bfsdp+dfs. 0 means "no timeout" — run the search to completion. 10s default.
  // The config key is given in milliseconds and scaled to microseconds on parse;
  // the search carries the budget in microseconds so sub-millisecond
  // per-instruction budgets are enforced without truncation.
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
  std::optional<int> time_per_instr_us;
  // Whether the flat search.timeout / inner_search.timeout were set as explicit
  // user keys (not via a preset). Only the explicit form conflicts with a
  // per-instruction budget.
  bool timeout_explicitly_set = false;
  bool inner_timeout_explicitly_set = false;

  /// Effective search timeout (us) over `graph_size` nodes: the per-instruction
  /// budget when set (halved under decompose, since each instruction is
  /// scheduled twice -- inner make + outer), else `flat`. nullopt = unlimited.
  /// No floor: a sub-millisecond total budget stays sub-millisecond.
  std::optional<int64_t> EffectiveTimeout(int graph_size,
                                          std::optional<int64_t> flat) const {
    if (!time_per_instr_us.has_value()) {
      return flat;
    }
    int rate_us = decompose ? (*time_per_instr_us + 1) / 2 : *time_per_instr_us;
    int64_t us = static_cast<int64_t>(rate_us) * static_cast<int64_t>(graph_size);
    return us <= 0 ? std::nullopt : std::optional<int64_t>(us);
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

  // Which ready instructions the length search tries first, by whether they
  // leave a way to finish within the register limits (length.order_by_fit).
  // For kOne, see FindBestThatFits in SearchPolicies.cpp. For the others, see
  // KnownTails.h. They can't be combined with free_registers_when_nearly_full,
  // which also chooses what to try first. Requires length.formation=none.
  LengthFitOrdering order_by_fit = LengthFitOrdering::kOff;

  // Whether order_by_fit remembers every way it finds to finish the region
  // (length.known_tail_cache). Without it, the only way checked is the order
  // the search started from.
  bool known_tail_cache = false;

  // With registers.count_by=average, whether the known tail cache and the
  // search's table of earlier partial orders also compare how many registers of
  // each width are free (length.compare_free_registers). They always do with
  // highest_assigned.
  bool compare_free_registers = false;

  // How many VGPRs the search keeps free below its limit
  // (length.vgprs_held_back). LLVM's allocator often needs more VGPRs than Hier
  // counts. Unless limit_below_starting_order is on, the limit is never lower
  // than what the starting order needs, so the starting order always fits.
  // Unlike registers.vgpr_buffer, this doesn't affect the occupancy target.
  int vgprs_held_back = 0;

  // Whether the search simulates LLVM's register allocation for every better
  // order it finishes (length.simulate_allocation). If the function would then
  // need too many VGPRs, the search rejects the order and lowers its own limit
  // (see lower_limit_by). See FinishedOrderCheck. Requires
  // length.formation=none.
  bool simulate_allocation = false;

  // How far simulate_allocation lowers the limit (length.lower_limit_by).
  LowerLimitBy lower_limit_by = LowerLimitBy::kAllMissing;

  // Whether to simulate LLVM's register allocation once before the length pass
  // starts, and lower the occupancy target if the function would need too many
  // VGPRs for it (length.recheck_occupancy_target). Otherwise the length pass
  // limits its registers for the sake of waves that are already lost.
  bool recheck_occupancy_target = false;

  // Whether the search starts over from an empty schedule when
  // simulate_allocation rejects an order (length.restart_after_rejection).
  // Otherwise it goes on from the end of the rejected order, undoing the last
  // choices first, although the choices that used too many registers may be
  // much earlier. The time limit covers all the attempts together. Requires
  // simulate_allocation.
  bool restart_after_rejection = false;

  // The next two settings are for when simulate_allocation rejects an order and
  // the search doesn't start over, because the limit can't get any lower.
  // Usually the search then goes on from the end of the rejected order, one
  // step back at a time.

  // Whether the search forgets which partial orders it has already been
  // through (length.clear_history_after_rejection). It normally gives up on a
  // partial order if it issued the same instructions before, at least as
  // quickly, because it then can't finish any sooner. But after a rejection it
  // needs other orders that are just as long, because LLVM may need fewer
  // registers for them. Requires simulate_allocation.
  bool clear_history_after_rejection = false;

  // Whether the search goes back to where the registers fill up
  // (length.back_up_before_peak). See DfsSearch::BackUpBeforePeak. If
  // order_by_fit ranks every instruction, it goes on from there with one that
  // is known to fit, and otherwise with the next one in the usual ranking.
  // Requires clear_history_after_rejection.
  bool back_up_before_peak = false;

  // Another way to choose how far to go back (length.back_up_doubling): undo 1
  // instruction after the first rejection, 2 after the next, then 4, and so on.
  // See DfsSearch::BackUpDoubling. Can't be combined with back_up_before_peak,
  // and also requires clear_history_after_rejection.
  bool back_up_doubling = false;

  // Whether vgprs_held_back and simulate_allocation may set the search's VGPR
  // limit lower than what the starting order needs
  // (length.limit_below_starting_order). The search then can find orders that
  // need fewer registers than the starting order. But the starting order no
  // longer fits, so at first order_by_fit knows no way to finish the region.
  bool limit_below_starting_order = false;

  // Whether order_by_fit measures how long its checks take, for
  // fit_ordering.csv (length.time_fit_checks). Slows the search down.
  bool time_fit_checks = false;

  // Per-region wall-clock budget, us (length.search.timeout), for each length
  // DFS phase. 0 means "no timeout". DFS-only, so there is no fallback budget.
  // 10s default matches the historical DfsSearch default the length pass used.
  // The config key is given in milliseconds and scaled to microseconds on parse.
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
  // The sweep lowers the occupancy target one wave at a time. Stop after this
  // many targets in a row that don't lower the occupancy the schedules
  // achieve (occupancy_selection.max_unchanged_steps). 0 never stops early, so
  // the sweep tries every target down to the launch minimum.
  //
  // A limit saves compile time but can miss the best target. Hier may find
  // schedules with the same occupancy for many targets in a row before a lower
  // one finally allows enough registers for a much shorter schedule.
  int max_unchanged_steps = 0;
  // Which schedule to keep when scores are equal
  // (occupancy_selection.tie_break = highest_occupancy | lowest_occupancy).
  OccupancyTieBreak tie_break = OccupancyTieBreak::kHighestOccupancy;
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
  // Length pass ignores the occupancy target: the length DFS skips its
  // occupancy prune ("Gate 1") so it optimizes length unconstrained by
  // occupancy. Implies skip_occupancy_pass (set in Build).
  bool length_ignore_occupancy = false;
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
  // Compare kernel schedules at multiple occupancy targets and choose
  // the best one (see OccupancySelectionConfig).
  OccupancySelectionConfig occupancy_selection;
  // The min-adjusted-length pass (see MinAdjustedLengthConfig and
  // RunMinimizeAdjustedLengthPass). enabled requires the occupancy
  // pass, so it is incompatible with skip_occupancy_pass and
  // length_ignore_occupancy (enforced in Build).
  MinAdjustedLengthConfig min_adjusted_length_config;
  PipeMixConfig pipe_mix_config;
  // Registers kept free below every register limit, in every pass (see
  // RegisterBufferConfig).
  RegisterBufferConfig register_buffers;
  // How Hier counts the registers an order needs (registers.count_by).
  RegisterCountMethod register_count_method = RegisterCountMethod::kLive;

  // Whether length searches compare how many registers of each width are free.
  bool LengthSearchComparesFreeRegisters() const {
    return register_count_method == RegisterCountMethod::kHighestAssigned ||
           length.compare_free_registers;
  }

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

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_HIERARCHICALCONFIG_H
