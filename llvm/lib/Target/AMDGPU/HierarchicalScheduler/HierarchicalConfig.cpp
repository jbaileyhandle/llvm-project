//===- HierarchicalConfig.cpp - Build typed HS config -----------*- C++ -*-===//
//
// See HierarchicalConfig.h. Build() resolves, per pass, built-in
// defaults -> named preset -> explicit scoped keys, maps strings to the
// typed enums, validates the axis constraints, and fatals on any
// unknown scope, key, or value.
//
//===----------------------------------------------------------------------===//

#include "HierarchicalConfig.h"

#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/StringExtras.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/ADT/Twine.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

#include <cmath>
#include <cstdlib>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

namespace {

// Format a setting's fully-qualified "<scope>.<key>" name (as written in
// misched.txt) into a string for error messages. The generic layer guarantees
// a non-empty scope and key reach here, so there is no empty-scope case.
std::string FormatQualifiedKey(StringRef scope, StringRef key) {
  return scope.str() + "." + key.str();
}

[[noreturn]] void BadValue(StringRef scope, StringRef key, StringRef val,
                           StringRef expected) {
  report_fatal_error(Twine("misched.txt: invalid value '") + val + "' for '" +
                     FormatQualifiedKey(scope, key) + "' (expected " + expected +
                     ")");
}

[[noreturn]] void UnknownKey(StringRef scope, StringRef key) {
  report_fatal_error(Twine("misched.txt: unknown setting '") +
                     FormatQualifiedKey(scope, key) + "'");
}

// --- config-axis enums ---
//
// One {spelling, value} table per axis enum is the single source of truth for
// that axis's vocabulary. ParseEnum (string -> value) and EnumName (value ->
// string, for ToString) both read it, and ParseEnum builds BadValue's
// "expected" list from it -- so the accepted spellings live in exactly one
// place instead of three hand-synced copies (parse chain, name chain, error
// string).

template <typename E> struct EnumSpec {
  StringRef name;
  E value;
};

// Map a spelling to its enum value, or fatal (with an "expected a|b|c" list
// built from the table) if it is not a known spelling.
template <typename E, size_t N>
E ParseEnum(const EnumSpec<E> (&table)[N], StringRef scope, StringRef key,
            StringRef v) {
  for (const EnumSpec<E> &spec : table) {
    if (v == spec.name) {
      return spec.value;
    }
  }
  std::string expected;
  for (const EnumSpec<E> &spec : table) {
    if (!expected.empty()) {
      expected += "|";
    }
    expected += spec.name;
  }
  BadValue(scope, key, v, expected);
}

// Map an enum value back to its spelling. The value always comes from a parsed
// config, so it is always present in the table.
template <typename E, size_t N>
StringRef EnumName(const EnumSpec<E> (&table)[N], E value) {
  for (const EnumSpec<E> &spec : table) {
    if (spec.value == value) {
      return spec.name;
    }
  }
  llvm_unreachable("config enum value missing from its name table");
}

const EnumSpec<SubgraphFormationStrategy> kFormationStrategies[] = {
    {"none", SubgraphFormationStrategy::kNone},
    {"domtree", SubgraphFormationStrategy::kDomTree},
    {"mincut", SubgraphFormationStrategy::kMinCut},
};

const EnumSpec<Search> kSearches[] = {
    {"dfs", Search::kDfs},
    {"bfsdp", Search::kBfsDp},
    {"bfsdp+dfs", Search::kBfsDpDfs},
};

const EnumSpec<OccupancyPolicy> kOccupancyPolicies[] = {
    {"continuous", OccupancyPolicy::kContinuousOccupancy},
    {"integer", OccupancyPolicy::kIntegerOccupancy},
    {"integer+refine-spill-area",
     OccupancyPolicy::kIntegerOccupancyRefineSpillArea},
    {"continuous+refine-spill-area",
     OccupancyPolicy::kContinuousOccupancyRefineSpillArea},
};

const EnumSpec<SubgraphScheduleMode> kScheduleModes[] = {
    {"serialized", SubgraphScheduleMode::kSerialized},
    {"interleaved", SubgraphScheduleMode::kInterleaved},
};

const EnumSpec<LengthPolicy> kLengthPolicies[] = {
    {"min", LengthPolicy::kMin},
    {"min+refine-ilp", LengthPolicy::kMinRefineIlp},
    {"min+refine-occupancy", LengthPolicy::kMinRefineOccupancy},
    {"min+bounded-spill-signals", LengthPolicy::kMinBoundedSpillSignals},
    {"max", LengthPolicy::kMax},
};

const EnumSpec<LengthFitOrdering> kLengthFitOrderings[] = {
    {"off", LengthFitOrdering::kOff},
    {"one", LengthFitOrdering::kOne},
    {"all", LengthFitOrdering::kAll},
    {"no_wait_first", LengthFitOrdering::kNoWaitFirst},
    {"no_wait_until_nearly_full", LengthFitOrdering::kNoWaitUntilNearlyFull},
};

const EnumSpec<LowerLimitBy> kLowerLimitBys[] = {
    {"all_missing", LowerLimitBy::kAllMissing},
    {"half_missing", LowerLimitBy::kHalfMissing},
    {"one", LowerLimitBy::kOne},
};

const EnumSpec<RegisterCountMethod> kRegisterCountMethods[] = {
    {"live", RegisterCountMethod::kLive},
    {"highest_assigned", RegisterCountMethod::kHighestAssigned},
    {"average", RegisterCountMethod::kAverage},
};

const EnumSpec<TierEdgePolicy> kTierEdgePolicies[] = {
    {"full", TierEdgePolicy::kFull},
    {"ordered_loads", TierEdgePolicy::kOrderedLoads},
};

const EnumSpec<RegionWeighting> kRegionWeightings[] = {
    {"none", RegionWeighting::kNone},
    {"loop_depth", RegionWeighting::kLoopDepth},
};

const EnumSpec<OccupancyTieBreak> kOccupancyTieBreaks[] = {
    {"highest_occupancy", OccupancyTieBreak::kHighestOccupancy},
    {"lowest_occupancy", OccupancyTieBreak::kLowestOccupancy},
};

const EnumSpec<OccupancySelectionMethod> kOccupancySelectionMethods[] = {
    {"mva", OccupancySelectionMethod::kMva},
    {"busiest_unit_utilization",
     OccupancySelectionMethod::kBusiestUnitUtilization},
    {"length_per_wave", OccupancySelectionMethod::kLengthPerWave},
};

const EnumSpec<PipeMixCurve> kPipeMixCurves[] = {
    {"linear", PipeMixCurve::kLinear},
    {"sqrt", PipeMixCurve::kSqrt},
};

bool ParseBool(StringRef scope, StringRef key, StringRef v) {
  if (v == "true" || v == "on") {
    return true;
  }
  if (v == "false" || v == "off") {
    return false;
  }
  BadValue(scope, key, v, "true|false");
}

int ParseInt(StringRef scope, StringRef key, StringRef v) {
  int out = 0;
  // getAsInteger returns true on failure (rejects trailing junk).
  if (v.getAsInteger(10, out)) {
    BadValue(scope, key, v, "an integer");
  }
  return out;
}

float ParseFloat(StringRef scope, StringRef key, StringRef v) {
  double out = 0.0;
  // getAsDouble is locale-independent and rejects empty / trailing junk (unlike
  // strtof); also reject non-finite (nan/inf) so a bad value can't flow into
  // formation.
  if (v.getAsDouble(out) || !std::isfinite(out)) {
    BadValue(scope, key, v, "a finite number");
  }
  return static_cast<float>(out);
}

// --- per-key application ---

// Apply a key shared by both passes (formation + its params + mode) onto
// the referenced fields. Returns true if `key` was one of those keys
// (handled), false otherwise (so the caller can try its pass-specific
// keys, then fatal on a genuine unknown).
bool ApplyFormationKey(StringRef scope, StringRef key, StringRef val,
                       FormationConfig &fc) {
  if (key == "formation") {
    fc.strategy = ParseEnum(kFormationStrategies, scope, key, val);
    return true;
  }
  if (key == "mode") {
    fc.mode = ParseEnum(kScheduleModes, scope, key, val);
    return true;
  }
  if (key == "formation.ratio") {
    fc.min_cut.imbalance_ratio = ParseFloat(scope, key, val);
    return true;
  }
  if (key == "formation.target_size") {
    fc.min_cut.target_subgraph_size = ParseInt(scope, key, val);
    return true;
  }
  return false;
}

void ApplyOccupancyKey(StringRef key, StringRef val, OccupancyConfig &c) {
  StringRef scope = "occupancy";
  if (ApplyFormationKey(scope, key, val, c.formation)) {
    return;
  }
  if (key == "search") {
    c.search = ParseEnum(kSearches, scope, key, val);
    return;
  }
  if (key == "inner_search") {
    c.inner_search = ParseEnum(kSearches, scope, key, val);
    return;
  }
  if (key == "decompose") {
    c.decompose = ParseBool(scope, key, val);
    return;
  }
  if (key == "policy") {
    c.policy = ParseEnum(kOccupancyPolicies, scope, key, val);
    return;
  }
  if (key == "decompose_recursive") {
    c.decompose_recursive = ParseBool(scope, key, val);
    return;
  }
  if (key == "decompose_max_parts") {
    c.decompose_max_parts = ParseInt(scope, key, val);
    return;
  }
  if (key == "max_occ_above_input") {
    c.max_occ_above_input = ParseInt(scope, key, val);
    return;
  }
  if (key == "optimize_every_region_past_occupancy_target") {
    c.optimize_every_region_past_occupancy_target = ParseBool(scope, key, val);
    return;
  }
  if (key == "compare_free_registers") {
    c.compare_free_registers = ParseBool(scope, key, val);
    return;
  }
  // These *.timeout keys are given in microseconds (the search's internal unit),
  // consistent with the misched time_per_instr_*_us settings.
  if (key == "search.timeout") {
    c.timeout_us = ParseInt(scope, key, val);
    return;
  }
  if (key == "search.fallback_timeout") {
    c.fallback_timeout_us = ParseInt(scope, key, val);
    return;
  }
  if (key == "inner_search.timeout") {
    c.inner_timeout_us = ParseInt(scope, key, val);
    return;
  }
  if (key == "inner_search.fallback_timeout") {
    c.inner_fallback_timeout_us = ParseInt(scope, key, val);
    return;
  }
  UnknownKey(scope, key);
}

void ApplyLengthKey(StringRef key, StringRef val, LengthConfig &c) {
  StringRef scope = "length";
  if (ApplyFormationKey(scope, key, val, c.formation)) {
    return;
  }
  if (key == "policy") {
    c.policy = ParseEnum(kLengthPolicies, scope, key, val);
    return;
  }
  if (key == "free_registers_when_nearly_full") {
    c.free_registers_when_nearly_full = ParseBool(scope, key, val);
    return;
  }
  if (key == "order_by_fit") {
    c.order_by_fit = ParseEnum(kLengthFitOrderings, scope, key, val);
    return;
  }
  if (key == "known_tail_cache") {
    c.known_tail_cache = ParseBool(scope, key, val);
    return;
  }
  if (key == "compare_free_registers") {
    c.compare_free_registers = ParseBool(scope, key, val);
    return;
  }
  if (key == "vgprs_held_back") {
    c.vgprs_held_back = ParseInt(scope, key, val);
    if (c.vgprs_held_back < 0) {
      report_fatal_error("misched.txt: length.vgprs_held_back must be >= 0");
    }
    return;
  }
  if (key == "simulate_allocation") {
    c.simulate_allocation = ParseBool(scope, key, val);
    return;
  }
  if (key == "lower_limit_by") {
    c.lower_limit_by = ParseEnum(kLowerLimitBys, scope, key, val);
    return;
  }
  if (key == "recheck_occupancy_target") {
    c.recheck_occupancy_target = ParseBool(scope, key, val);
    return;
  }
  if (key == "restart_after_rejection") {
    c.restart_after_rejection = ParseBool(scope, key, val);
    return;
  }
  if (key == "clear_history_after_rejection") {
    c.clear_history_after_rejection = ParseBool(scope, key, val);
    return;
  }
  if (key == "back_up_doubling") {
    c.back_up_doubling = ParseBool(scope, key, val);
    return;
  }
  if (key == "back_up_before_peak") {
    c.back_up_before_peak = ParseBool(scope, key, val);
    return;
  }
  if (key == "limit_below_starting_order") {
    c.limit_below_starting_order = ParseBool(scope, key, val);
    return;
  }
  if (key == "time_fit_checks") {
    c.time_fit_checks = ParseBool(scope, key, val);
    return;
  }
  // length.search.timeout is given in microseconds (see ApplyOccupancyKey).
  if (key == "search.timeout") {
    c.timeout_us = ParseInt(scope, key, val);
    return;
  }
  UnknownKey(scope, key);
}

// --- presets ---
//
// A preset is a named bundle of "key value" pairs applied to a pass
// scope BEFORE explicit keys (which override). Applying a preset runs
// its pairs through the same per-scope key parser, so a preset key the
// target pass doesn't have (e.g. `search` on the length pass, or
// `policy` on the occupancy pass) is the same fatal "unknown setting" as
// if the user wrote it directly. That implicitly scopes each preset to
// the pass whose keys it uses.
//
// The occupancy presets capture today's real configurations and carry
// the search budget each path uses now (flat BFS-DP: 10s, matching
// BfsDpSettings::ForOccupancyPass; decompose: 5s, matching
// DecomposeAndScheduleOptions::Make), so wiring (step 3) is a no-behavior-change swap.
// `max-length` is the length-pass baseline: flat DFS, maximize length.
using PresetPairs = std::vector<std::pair<StringRef, StringRef>>;

std::optional<PresetPairs> GetPreset(StringRef name) {
  if (name == "flat-dfs") {
    return PresetPairs{
        {"formation", "none"}, {"search", "dfs"}, {"decompose", "off"}};
  }
  if (name == "flat-bfsdp") {
    return PresetPairs{{"formation", "none"},
                       {"search", "bfsdp"},
                       {"decompose", "off"},
                       {"search.timeout", "10000000"}}; // 10s in us
  }
  if (name == "decompose-mincut") {
    return PresetPairs{{"decompose", "on"},
                       {"formation", "mincut"},
                       {"search", "bfsdp+dfs"},
                       {"mode", "serialized"},
                       {"search.timeout", "5000000"}}; // 5s in us
  }
  if (name == "decompose-mincut-interleave") {
    return PresetPairs{{"decompose", "on"},
                       {"formation", "mincut"},
                       {"search", "dfs"},
                       {"mode", "interleaved"},
                       {"search.timeout", "5000000"}}; // 5s in us
  }
  if (name == "decompose-domtree") {
    return PresetPairs{{"decompose", "on"},
                       {"formation", "domtree"},
                       {"search", "dfs"},
                       {"mode", "serialized"},
                       {"search.timeout", "5000000"}}; // 5s in us
  }
  if (name == "max-length") {
    return PresetPairs{{"formation", "none"}, {"policy", "max"}};
  }
  return std::nullopt;
}

PresetPairs LoadPreset(StringRef name) {
  std::optional<PresetPairs> preset = GetPreset(name);
  if (!preset) {
    report_fatal_error(Twine("misched.txt: unknownpreset '") + name +
                       "'");
  }
  return *preset;
}

// The preset name for a scope is its `preset` key, if any.
StringRef GetPresetName(const std::map<std::string, std::string> *kv) {
  if (!kv) {
    return StringRef();
  }
  auto it = kv->find("preset");
  if (it == kv->end()) {
    return StringRef();
  }
  return StringRef(it->second);
}

void BuildOccupancy(const std::map<std::string, std::string> *kv,
                    OccupancyConfig &c) {
  StringRef preset_name = GetPresetName(kv);
  if (!preset_name.empty()) {
    for (const auto &p : LoadPreset(preset_name)) {
      ApplyOccupancyKey(p.first, p.second, c);
    }
  }
  if (kv) {
    for (const auto &p : *kv) {
      if (p.first != "preset") {
        // Track explicit (non-preset) flat-timeout keys: only these conflict
        // with a per-instruction budget (a preset-supplied timeout is a default
        // the per-instruction budget silently overrides).
        if (p.first == "search.timeout") {
          c.timeout_explicitly_set = true;
        }
        if (p.first == "inner_search.timeout") {
          c.inner_timeout_explicitly_set = true;
        }
        ApplyOccupancyKey(p.first, p.second, c);
      }
    }
  }
}

// `base_explicitly_set` reports whether loop_weight_base appeared as an
// explicit key: it is only meaningful under region_weighting=loop_depth,
// and setting it while the weighting is none is a config contradiction —
// validated by the caller after ALL keys are applied, so key order in
// misched.txt doesn't matter.
void ApplyMinAdjustedLengthKey(StringRef key, StringRef val,
                               MinAdjustedLengthConfig &c,
                               bool &base_explicitly_set) {
  StringRef scope = "min_adjusted_length";
  if (key == "region_weighting") {
    c.region_weighting = ParseEnum(kRegionWeightings, scope, key, val);
    return;
  }
  if (key == "loop_weight_base") {
    c.loop_weight_base = ParseInt(scope, key, val);
    base_explicitly_set = true;
    return;
  }
  if (key == "tie_break") {
    c.tie_break = ParseEnum(kOccupancyTieBreaks, scope, key, val);
    return;
  }
  UnknownKey(scope, key);
}

// No presets for this scope — just the explicit keys.
void BuildMinAdjustedLength(const std::map<std::string, std::string> *kv,
                            MinAdjustedLengthConfig &c) {
  bool base_explicitly_set = false;
  if (kv) {
    for (const auto &p : *kv) {
      ApplyMinAdjustedLengthKey(p.first, p.second, c, base_explicitly_set);
    }
  }
  if (base_explicitly_set &&
      c.region_weighting != RegionWeighting::kLoopDepth) {
    report_fatal_error(
        "misched.txt: min_adjusted_length.loop_weight_base requires "
        "region_weighting=loop_depth");
  }
  // A weight base below 1 would make deeper loops weigh LESS (or zero
  // out); base 1 is the legitimate "depth-blind" corner.
  if (c.loop_weight_base < 1) {
    report_fatal_error(
        "misched.txt: min_adjusted_length.loop_weight_base must be >= 1");
  }
}

void ApplyOccupancySelectionKey(StringRef key, StringRef val,
                                OccupancySelectionConfig &c) {
  StringRef scope = "occupancy_selection";
  if (key == "method") {
    c.method = ParseEnum(kOccupancySelectionMethods, scope, key, val);
    return;
  }
  if (key == "max_unchanged_steps") {
    c.max_unchanged_steps = ParseInt(scope, key, val);
    return;
  }
  if (key == "tie_break") {
    c.tie_break = ParseEnum(kOccupancyTieBreaks, scope, key, val);
    return;
  }
  UnknownKey(scope, key);
}

// No presets for this scope. Its settings do nothing unless
// `select_optimal_occupancy` is on, so setting one without it is an error.
void BuildOccupancySelection(const std::map<std::string, std::string> *kv,
                             bool select_optimal_occupancy,
                             OccupancySelectionConfig &c) {
  if (!kv) {
    return;
  }
  if (!select_optimal_occupancy) {
    report_fatal_error("misched.txt: occupancy_selection settings require "
                       "select_optimal_occupancy");
  }
  for (const auto &p : *kv) {
    ApplyOccupancySelectionKey(p.first, p.second, c);
  }
  if (c.max_unchanged_steps < 0) {
    report_fatal_error("misched.txt: occupancy_selection.max_unchanged_steps "
                       "must be >= 0");
  }
}

// Parses load_tiers.passes. For example, "vector,lds+scalar" gives two passes.
// The first selects vector and FLAT loads, the second LDS and scalar loads.
// GDS loads have no name here, so they never get tiers.
std::vector<LoadTypes> ParseLoadTierPasses(StringRef scope, StringRef key,
                                           StringRef val) {
  const StringRef expected =
      "comma-separated passes, each one or more of vector|lds|scalar joined by "
      "'+', using each type at most once";
  std::vector<LoadTypes> passes;

  // Types that already have a pass. A second pass over the same loads could
  // only add constraints to tiers we already accepted.
  std::set<StringRef> used_names;

  SmallVector<StringRef, 4> pass_specs;
  val.split(pass_specs, ',');
  for (StringRef pass_spec : pass_specs) {
    LoadTypes load_types = LoadTypes::None();

    SmallVector<StringRef, 4> type_names;
    pass_spec.split(type_names, '+');
    for (StringRef type_name : type_names) {
      if (type_name == "vector") {
        // FLAT instructions usually access global memory too.
        load_types.vector = true;
        load_types.flat = true;
      } else if (type_name == "lds") {
        load_types.lds = true;
      } else if (type_name == "scalar") {
        load_types.scalar = true;
      } else {
        BadValue(scope, key, val, expected);
      }

      const bool is_new = used_names.insert(type_name).second;
      if (!is_new) {
        BadValue(scope, key, val, expected);
      }
    }
    passes.push_back(load_types);
  }
  return passes;
}

// Writes the passes the way load_tiers.passes spells them.
std::string FormatLoadTierPasses(ArrayRef<LoadTypes> passes) {
  std::vector<std::string> pass_specs;
  for (const LoadTypes &load_types : passes) {
    std::vector<std::string> type_names;
    if (load_types.vector) {
      type_names.push_back("vector");
    }
    if (load_types.lds) {
      type_names.push_back("lds");
    }
    if (load_types.scalar) {
      type_names.push_back("scalar");
    }
    pass_specs.push_back(llvm::join(type_names, "+"));
  }
  return llvm::join(pass_specs, ",");
}

// No presets for this scope. Its settings do nothing unless `load_tiers` is
// on, so setting one without it is an error.
void BuildLoadTiers(const std::map<std::string, std::string> *kv,
                    bool load_tiers, std::vector<LoadTypes> &passes,
                    TierEdgePolicy &edge_policy) {
  const StringRef scope = "load_tiers";
  passes = ParseLoadTierPasses(scope, "passes", "vector");
  if (!kv) {
    return;
  }
  if (!load_tiers) {
    report_fatal_error(
        "misched.txt: load_tiers.* settings require load_tiers");
  }
  for (const auto &p : *kv) {
    if (p.first == "passes") {
      passes = ParseLoadTierPasses(scope, p.first, p.second);
    } else if (p.first == "edges") {
      edge_policy = ParseEnum(kTierEdgePolicies, scope, p.first, p.second);
    } else {
      UnknownKey(scope, p.first);
    }
  }
}

void ApplyPipeMixKey(StringRef key, StringRef val, PipeMixConfig &c) {
  StringRef scope = "pipe_mix";
  if (key == "length_slack_percent") {
    c.length_slack_percent = ParseInt(scope, key, val);
    return;
  }
  if (key == "spacing_ceiling") {
    c.spacing_ceiling = ParseInt(scope, key, val);
    return;
  }
  if (key == "curve") {
    c.curve = ParseEnum(kPipeMixCurves, scope, key, val);
    return;
  }
  if (key == "track_other") {
    c.track_other = ParseBool(scope, key, val);
    return;
  }
  if (key == "reset_on_barrier") {
    c.reset_on_barrier = ParseBool(scope, key, val);
    return;
  }
  // pipe_mix.search.timeout is given in microseconds (see
  // ApplyOccupancyKey). No presets exist for this scope, so any
  // occurrence is an explicit user key.
  if (key == "search.timeout") {
    c.timeout_us = ParseInt(scope, key, val);
    c.timeout_explicitly_set = true;
    return;
  }
  UnknownKey(scope, key);
}

// No presets for this scope — just the explicit keys. Range and
// cross-flag validation happens in Build() after the flag mirror.
void BuildPipeMix(const std::map<std::string, std::string> *kv,
                  PipeMixConfig &c) {
  if (kv) {
    for (const auto &p : *kv) {
      ApplyPipeMixKey(p.first, p.second, c);
    }
  }
}

// One key of the registers.* scope: count_by, or a count of registers to keep
// free below every register limit (see RegisterBufferConfig).
void ApplyRegistersKey(StringRef key, StringRef val, RegisterBufferConfig &c,
                       RegisterCountMethod &count_method) {
  StringRef scope = "registers";
  if (key == "count_by") {
    count_method = ParseEnum(kRegisterCountMethods, scope, key, val);
    return;
  }

  // The field this key sets.
  int *buffer = nullptr;
  if (key == "vgpr_buffer") {
    buffer = &c.vgpr_buffer;
  } else if (key == "sgpr_buffer") {
    buffer = &c.sgpr_buffer;
  } else {
    UnknownKey(scope, key);
  }

  // A negative buffer would let Hier go past its limits.
  const int buffer_value = ParseInt(scope, key, val);
  if (buffer_value < 0) {
    BadValue(scope, key, val, "a non-negative integer");
  }

  *buffer = buffer_value;
}

// No presets for this scope, just the explicit keys.
void BuildRegisters(const std::map<std::string, std::string> *kv,
                    RegisterBufferConfig &c,
                    RegisterCountMethod &count_method) {
  if (kv) {
    for (const auto &p : *kv) {
      ApplyRegistersKey(p.first, p.second, c, count_method);
    }
  }
}

// Only depth-first searches of whole regions can assign registers. BFS-DP
// merges orders of the same instructions, which can have different registers
// free.
void ValidateRegisterCountMethod(const HierarchicalConfig &hs) {
  if (hs.occupancy.compare_free_registers &&
      hs.register_count_method != RegisterCountMethod::kHighestAssigned) {
    report_fatal_error("misched.txt: occupancy.compare_free_registers "
                       "requires registers.count_by=highest_assigned");
  }
  if (hs.length.compare_free_registers &&
      hs.register_count_method != RegisterCountMethod::kAverage) {
    report_fatal_error("misched.txt: length.compare_free_registers requires "
                       "registers.count_by=average");
  }
  if (hs.register_count_method == RegisterCountMethod::kLive) {
    return;
  }
  if (hs.occupancy.search != Search::kDfs || hs.occupancy.decompose ||
      hs.occupancy.formation.strategy != SubgraphFormationStrategy::kNone ||
      hs.length.formation.strategy != SubgraphFormationStrategy::kNone) {
    report_fatal_error("misched.txt: registers.count_by=highest_assigned and "
                       "average require occupancy.search=dfs and no "
                       "subgraphs");
  }
}

void BuildLength(const std::map<std::string, std::string> *kv, LengthConfig &c) {
  StringRef preset_name = GetPresetName(kv);
  if (!preset_name.empty()) {
    for (const auto &p : LoadPreset(preset_name)) {
      ApplyLengthKey(p.first, p.second, c);
    }
  }
  if (kv) {
    for (const auto &p : *kv) {
      if (p.first != "preset") {
        // Explicit (non-preset) flat timeout conflicts with a per-instruction
        // budget (see BuildOccupancy).
        if (p.first == "search.timeout") {
          c.timeout_explicitly_set = true;
        }
        ApplyLengthKey(p.first, p.second, c);
      }
    }
  }

  // The checks issue whole regions in their starting order, which can break up
  // subgraphs.
  if ((c.order_by_fit != LengthFitOrdering::kOff || c.simulate_allocation) &&
      c.formation.strategy != SubgraphFormationStrategy::kNone) {
    report_fatal_error("misched.txt: length.order_by_fit and "
                       "length.simulate_allocation require "
                       "length.formation=none");
  }

  if (c.restart_after_rejection && !c.simulate_allocation) {
    report_fatal_error("misched.txt: length.restart_after_rejection requires "
                       "length.simulate_allocation");
  }
  if (c.clear_history_after_rejection && !c.simulate_allocation) {
    report_fatal_error("misched.txt: length.clear_history_after_rejection "
                       "requires length.simulate_allocation");
  }
  if ((c.back_up_before_peak || c.back_up_doubling) &&
      !c.clear_history_after_rejection) {
    report_fatal_error("misched.txt: length.back_up_before_peak and "
                       "length.back_up_doubling require "
                       "length.clear_history_after_rejection");
  }
  if (c.back_up_before_peak && c.back_up_doubling) {
    report_fatal_error("misched.txt: length.back_up_before_peak and "
                       "length.back_up_doubling can't be combined");
  }
  if (c.limit_below_starting_order && !c.simulate_allocation &&
      c.vgprs_held_back == 0) {
    report_fatal_error("misched.txt: length.limit_below_starting_order "
                       "requires length.simulate_allocation or "
                       "length.vgprs_held_back");
  }

  if (c.order_by_fit == LengthFitOrdering::kOff ||
      c.order_by_fit == LengthFitOrdering::kOne) {
    if (c.known_tail_cache || c.time_fit_checks) {
      report_fatal_error("misched.txt: length.known_tail_cache and "
                         "length.time_fit_checks require length.order_by_fit "
                         "to be all, no_wait_first or "
                         "no_wait_until_nearly_full");
    }
    return;
  }
  if (c.free_registers_when_nearly_full) {
    report_fatal_error("misched.txt: length.free_registers_when_nearly_full "
                       "can only be combined with length.order_by_fit=one");
  }
}

// --- constraint validation (axis constraints, design doc §4.3) ---

// Formation params are shared by both passes, so validate them in one place.
void ValidateFormation(StringRef scope, const FormationConfig &fc) {
  if (fc.mode == SubgraphScheduleMode::kInterleaved &&
      fc.strategy == SubgraphFormationStrategy::kNone) {
    report_fatal_error(Twine("misched.txt: ") + scope +
                       ".mode=interleaved requires formation != none");
  }
  // target_size feeds k = ceil(N / target_size) in min-cut: 0 divides by zero,
  // and a negative size is meaningless.
  if (fc.min_cut.target_subgraph_size < 1) {
    report_fatal_error(Twine("misched.txt: ") + scope +
                       ".formation.target_size must be >= 1");
  }
  // imbalance_ratio is a cap multiplier where 1.0 forces even part sizes; below
  // 1.0 is degenerate (non-finite was already rejected by ParseFloat).
  if (fc.min_cut.imbalance_ratio < 1.0f) {
    report_fatal_error(Twine("misched.txt: ") + scope +
                       ".formation.ratio must be >= 1.0");
  }
}

void ValidateOccupancy(const OccupancyConfig &c) {
  ValidateFormation("occupancy", c.formation);
  // The two occupancy-target knobs pull opposite directions: one removes the
  // target so the pass squeezes maximally on every region, the other caps it.
  if (c.optimize_every_region_past_occupancy_target &&
      c.max_occ_above_input.has_value()) {
    report_fatal_error(
        "misched.txt: occupancy.optimize_every_region_past_occupancy_target "
        "and occupancy.max_occ_above_input are mutually exclusive");
  }
  if (c.decompose && c.formation.strategy == SubgraphFormationStrategy::kNone) {
    report_fatal_error(
        "misched.txt: occupancy.decompose requires formation != none");
  }
  // Recursive decompose is a refinement of mincut decompose; it is meaningless
  // without both.
  if (c.decompose_recursive &&
      (!c.decompose ||
       c.formation.strategy != SubgraphFormationStrategy::kMinCut)) {
    report_fatal_error("misched.txt: occupancy.decompose_recursive requires "
                       "occupancy.decompose and formation=mincut");
  }
  // A per-level part cap below 2 cannot split.
  if (c.decompose_recursive && c.decompose_max_parts < 2) {
    report_fatal_error(
        "misched.txt: occupancy.decompose_max_parts must be >= 2");
  }
  if (c.fallback_timeout_us.has_value() && c.search != Search::kBfsDpDfs) {
    report_fatal_error("misched.txt: occupancy.search.fallback_timeout "
                       "requires search=bfsdp+dfs");
  }
  // Timeouts are wall-clock budgets in us: 0 means "no timeout" (run to
  // completion); a negative budget is meaningless.
  if (c.timeout_us < 0) {
    report_fatal_error("misched.txt: occupancy.search.timeout must be "
                       ">= 0 (0 = no timeout)");
  }
  if (c.fallback_timeout_us.has_value() && *c.fallback_timeout_us < 0) {
    report_fatal_error("misched.txt: occupancy.search.fallback_timeout "
                       "must be >= 0 (0 = no timeout)");
  }
  if (c.max_occ_above_input.has_value() && *c.max_occ_above_input < 0) {
    report_fatal_error(
        "misched.txt: occupancy.max_occ_above_input must be >= 0");
  }
  // BFS-DP isn't equipped for spill-area; the refine-spill-area policies are
  // DFS-only.
  if ((c.policy == OccupancyPolicy::kIntegerOccupancyRefineSpillArea ||
       c.policy == OccupancyPolicy::kContinuousOccupancyRefineSpillArea) &&
      c.search != Search::kDfs) {
    report_fatal_error(
        "misched.txt: occupancy.policy refine-spill-area variants "
        "require occupancy.search=dfs (BFS-DP is not equipped for spill area)");
  }
  // BFS-DP maximizes regardless of the function occupancy target, so the cap
  // is only honored by DFS (whose ShouldEndSearch reads that target).
  if (c.max_occ_above_input.has_value() && c.search != Search::kDfs) {
    report_fatal_error("misched.txt: occupancy.max_occ_above_input "
                       "requires occupancy.search=dfs (BFS-DP ignores the cap)");
  }
  // Decompose's outer search has no "BFS-DP only" branch — it always pairs
  // BFS-DP with a DFS fallback. search=bfsdp (no-fallback) only makes sense
  // on the flat path; rejecting it under decompose=on avoids the silent
  // promotion to bfsdp+dfs.
  if (c.decompose && c.search == Search::kBfsDp) {
    report_fatal_error(
        "misched.txt: occupancy.decompose=on with occupancy.search=bfsdp "
        "is not supported (decompose's outer always pairs BFS-DP with a DFS "
        "fallback; use search=bfsdp+dfs or search=dfs)");
  }
}

void ValidateLength(const LengthConfig &c) {
  ValidateFormation("length", c.formation);
}

// Reject unknown scopes up front. The generic config only routes
// dotted "<scope>.<key>" settings into the scoped store (the global
// toggles are bare flags).
void RejectUnknownScopes(
    const std::map<std::string, std::map<std::string, std::string>> &scoped) {
  for (const auto &entry : scoped) {
    const std::string &scope = entry.first;
    if (scope == "occupancy" || scope == "length" ||
        scope == "min_adjusted_length" || scope == "pipe_mix" ||
        scope == "registers" || scope == "occupancy_selection" ||
        scope == "load_tiers") {
      continue;
    }
    report_fatal_error(Twine("misched.txt: unknownscope '") + scope +
                       "'");
  }
}

// Global toggles are bare flags on the generic config (their spelling ->
// field mapping and validation live there); mirror them into typed
// fields, applying flag-implication rules.
void MirrorFlags(const MachineInstrSchedulerConfig::Flags &flags,
                 HierarchicalConfig &hs) {
  hs.malicious = flags.malicious;
  hs.run_shakedowns = flags.run_shakedowns;
  hs.dump_subgraph_dag = flags.dump_subgraph_dag;
  hs.dump_search_outcomes = flags.dump_search_outcomes;
  hs.scale_edge_latencies = flags.scale_edge_latencies;
  hs.live_out_latency = flags.live_out_latency;
  hs.enforce_ideal_memory_tiers = flags.enforce_ideal_memory_tiers;
  hs.skip_occupancy_pass = flags.skip_occupancy_pass;
  hs.skip_length_pass = flags.skip_length_pass;
  hs.length_ignore_occupancy = flags.length_ignore_occupancy;
  hs.verify_with_llvm_tracker = flags.verify_with_llvm_tracker;
  hs.load_tiers = flags.load_tiers;
  hs.occupancy_selection.enabled = flags.select_optimal_occupancy;
  hs.min_adjusted_length_config.enabled = flags.min_adjusted_length;
  hs.pipe_mix_config.enabled = flags.enable_pipe_mix_pass;
  // Ignoring the occupancy target in the length pass makes the maximize-occupancy
  // pass pointless, so it implies skipping it.
  if (hs.length_ignore_occupancy) {
    hs.skip_occupancy_pass = true;
  }
}

// Whether `search` runs BFS-DP, alone or with its DFS fallback.
bool UsesBfsDp(Search search) {
  return search == Search::kBfsDp || search == Search::kBfsDpDfs;
}

// Cross-pass / cross-toggle invariants, checked after every flag and
// scoped key has been applied so key order in misched.txt does not
// matter.
void ValidatePassComposition(const HierarchicalConfig &hs) {
  // Memory tiers are supported only with DFS occupancy searches. BFS-DP is
  // no longer maintained, so the tier work was never made to fit it.
  const bool occupancy_pass_uses_bfs_dp =
      UsesBfsDp(hs.occupancy.search) || UsesBfsDp(hs.occupancy.inner_search);
  if (hs.enforce_ideal_memory_tiers && occupancy_pass_uses_bfs_dp) {
    report_fatal_error("misched.txt: enforce_ideal_memory_tiers requires "
                       "occupancy.search=dfs and occupancy.inner_search=dfs "
                       "(BFS-DP is not supported with memory tiers)");
  }

  if (hs.UsesWholeKernelScheduleSearch()) {
    if (hs.skip_occupancy_pass) {
      report_fatal_error("misched.txt: load_tiers and "
                         "select_optimal_occupancy each "
                         "require the occupancy pass (remove "
                         "skip_occupancy_pass / length_ignore_occupancy)");
    }
    if (hs.enforce_ideal_memory_tiers) {
      report_fatal_error("misched.txt: load_tiers and "
                         "select_optimal_occupancy require "
                         "an initial occupancy pass without tier constraints "
                         "(remove enforce_ideal_memory_tiers)");
    }
    if (hs.min_adjusted_length_config.enabled) {
      report_fatal_error("misched.txt: min_adjusted_length cannot be combined "
                         "with load_tiers or select_optimal_occupancy");
    }
    // This option makes the register tracker report an occupancy target no
    // schedule can reach. load_tiers would then reject every set of tiers, and
    // select_optimal_occupancy couldn't try different targets.
    if (hs.occupancy.optimize_every_region_past_occupancy_target) {
      report_fatal_error("misched.txt: load_tiers and "
                         "select_optimal_occupancy each require an occupancy "
                         "target (remove occupancy.optimize_every_region_"
                         "past_occupancy_target)");
    }
  }
  if (hs.load_tiers && occupancy_pass_uses_bfs_dp) {
    report_fatal_error("misched.txt: load_tiers requires occupancy.search=dfs "
                       "and occupancy.inner_search=dfs (BFS-DP is not "
                       "supported with memory tiers)");
  }
  if (hs.load_tiers && hs.pipe_mix_config.enabled) {
    report_fatal_error("misched.txt: enable_pipe_mix_pass cannot be combined "
                       "with load_tiers because the pipe-mix pass does not "
                       "preserve the selected load tiers");
  }

  // The min-adjusted-length pass sweeps tiers from the post-occupancy-pass
  // kernel ceiling down to the launch floor, seeding every tier's search
  // with the occupancy pass's output (feasible at every tier at or below
  // the ceiling). Without the occupancy pass there is no trustworthy top
  // tier and no feasible seed, so the combination is rejected rather than
  // silently sweeping from an unproven ceiling. length_ignore_occupancy
  // implies skip_occupancy_pass, so it is rejected transitively.
  if (hs.min_adjusted_length_config.enabled && hs.skip_occupancy_pass) {
    report_fatal_error("misched.txt: min_adjusted_length requires the "
                       "occupancy pass (remove skip_occupancy_pass / "
                       "length_ignore_occupancy)");
  }
  // The pipe-mix pass searches within a slack of the input schedule
  // the second pass produced; without a length pass (or its
  // replacement) there is no such schedule to mix
  // within.
  if (hs.pipe_mix_config.enabled && hs.skip_length_pass &&
      !hs.min_adjusted_length_config.enabled &&
      !hs.occupancy_selection.enabled) {
    report_fatal_error("misched.txt: enable_pipe_mix_pass requires the "
                       "length pass, min_adjusted_length or "
                       "select_optimal_occupancy "
                       "(remove skip_length_pass or enable a replacement)");
  }
  // The subgraph-DAG dump targets real region graphs (it derives
  // identity and target info from real instructions), while shakedowns
  // exercise synthetic test graphs that have none. Dumping during
  // shakedowns is meaningless and unsupported, so the two toggles are
  // mutually exclusive.
  if (hs.dump_subgraph_dag && hs.run_shakedowns) {
    report_fatal_error("misched.txt: dump_subgraph_dag and "
                       "run_shakedowns cannot both be enabled; shakedowns "
                       "operate on synthetic graphs that are not dumpable");
  }
}

void ValidatePipeMix(const PipeMixConfig &c) {
  if (c.length_slack_percent < 0) {
    report_fatal_error(
        "misched.txt: pipe_mix.length_slack_percent must be >= 0");
  }
  // 64 matches PipeStalenessTracker::kMaxSpacingCeiling (the tracker
  // fatal-checks the same range at construction; this check exists to
  // fail at config parse with the misched.txt spelling in the message).
  if (c.spacing_ceiling < 1 || c.spacing_ceiling > 64) {
    report_fatal_error(
        "misched.txt: pipe_mix.spacing_ceiling must be in [1, 64]");
  }
}

// Per-instruction scheduling-time budgets are unscoped global settings;
// mirror them into the pass each drives, and reject combinations with
// an explicit flat timeout (a budget and a flat timeout contradict).
void MirrorAndValidateTimeBudgets(
    const MachineInstrSchedulerConfig::GlobalSettings &global_settings,
    HierarchicalConfig &hs) {
  hs.occupancy.time_per_instr_us = global_settings.time_per_instr_occupancy_us;
  hs.length.time_per_instr_us = global_settings.time_per_instr_length_us;
  hs.pipe_mix_config.time_per_instr_us =
      global_settings.time_per_instr_pipe_mix_us;

  // The per-instruction occupancy budget only supports plain and single-level
  // decompose, all-DFS, and cannot coexist with an explicit flat timeout.
  if (hs.occupancy.time_per_instr_us.has_value()) {
    if (hs.occupancy.search != Search::kDfs) {
      report_fatal_error("misched.txt: time_per_instr_occupancy_us requires "
                         "occupancy.search=dfs");
    }
    if (hs.occupancy.decompose &&
        hs.occupancy.inner_search != Search::kDfs) {
      report_fatal_error("misched.txt: time_per_instr_occupancy_us requires "
                         "occupancy.inner_search=dfs");
    }
    if (hs.occupancy.decompose_recursive) {
      report_fatal_error("misched.txt: time_per_instr_occupancy_us is not "
                         "supported with occupancy.decompose_recursive");
    }
    if (hs.occupancy.timeout_explicitly_set) {
      report_fatal_error("misched.txt: set either time_per_instr_occupancy_us "
                         "or occupancy.search.timeout, not both");
    }
    if (hs.occupancy.inner_timeout_explicitly_set) {
      report_fatal_error("misched.txt: set either time_per_instr_occupancy_us "
                         "or occupancy.inner_search.timeout, not both");
    }
  }
  if (hs.length.time_per_instr_us.has_value() &&
      hs.length.timeout_explicitly_set) {
    report_fatal_error("misched.txt: set either time_per_instr_length_us or "
                       "length.search.timeout, not both");
  }
  if (hs.pipe_mix_config.time_per_instr_us.has_value() &&
      hs.pipe_mix_config.timeout_explicitly_set) {
    report_fatal_error("misched.txt: set either time_per_instr_pipe_mix_us "
                       "or pipe_mix.search.timeout, not both");
  }
}

} // namespace

HierarchicalConfig
HierarchicalConfig::Build(const MachineInstrSchedulerConfig &cfg) {
  const std::map<std::string, std::map<std::string, std::string>> &scoped =
      cfg.GetAllScopedSettings();
  RejectUnknownScopes(scoped);

  auto find_scope =
      [&](StringRef s) -> const std::map<std::string, std::string> * {
    auto it = scoped.find(s.str());
    return it == scoped.end() ? nullptr : &it->second;
  };

  HierarchicalConfig hs;

  BuildOccupancy(find_scope("occupancy"), hs.occupancy);
  BuildLength(find_scope("length"), hs.length);
  BuildMinAdjustedLength(find_scope("min_adjusted_length"),
                         hs.min_adjusted_length_config);
  BuildOccupancySelection(find_scope("occupancy_selection"),
                          cfg.GetFlags().select_optimal_occupancy,
                          hs.occupancy_selection);
  BuildLoadTiers(find_scope("load_tiers"), cfg.GetFlags().load_tiers,
                 hs.load_tier_passes, hs.load_tier_edge_policy);
  BuildPipeMix(find_scope("pipe_mix"), hs.pipe_mix_config);
  BuildRegisters(find_scope("registers"), hs.register_buffers,
                 hs.register_count_method);

  ValidateOccupancy(hs.occupancy);
  ValidateLength(hs.length);
  ValidatePipeMix(hs.pipe_mix_config);
  ValidateRegisterCountMethod(hs);

  MirrorFlags(cfg.GetFlags(), hs);
  ValidatePassComposition(hs);
  MirrorAndValidateTimeBudgets(cfg.GetGlobalSettings(), hs);
  hs.order_files = cfg.GetOrderFiles();

  return hs;
}

const HierarchicalConfig &HierarchicalConfig::Get() {
  static const HierarchicalConfig cfg =
      Build(MachineInstrSchedulerConfig::GetConfig());
  return cfg;
}

std::string HierarchicalConfig::ToString() const {
  std::string out;
  raw_string_ostream os(out);
  os << "HierarchicalConfig:\n";
  os << "\toccupancy: formation="
     << EnumName(kFormationStrategies, occupancy.formation.strategy)
     << " search=" << EnumName(kSearches, occupancy.search)
     << " inner_search=" << EnumName(kSearches, occupancy.inner_search)
     << " policy=" << EnumName(kOccupancyPolicies, occupancy.policy)
     << " decompose=" << (occupancy.decompose ? "on" : "off")
     << " decompose_recursive="
     << (occupancy.decompose_recursive ? "on" : "off")
     << " decompose_max_parts=" << occupancy.decompose_max_parts
     << " max_occ_above_input="
     << (occupancy.max_occ_above_input.has_value()
             ? std::to_string(*occupancy.max_occ_above_input)
             : "off")
     << " optimize_every_region_past_occupancy_target="
     << (occupancy.optimize_every_region_past_occupancy_target ? "on" : "off")
     << " compare_free_registers="
     << (occupancy.compare_free_registers ? "on" : "off")
     << " mode=" << EnumName(kScheduleModes, occupancy.formation.mode)
     << " ratio=" << occupancy.formation.min_cut.imbalance_ratio
     << " target_size=" << occupancy.formation.min_cut.target_subgraph_size
     << " timeout_us=" << occupancy.timeout_us
     << " fallback_timeout_us=" << occupancy.GetFallbackTimeoutUs()
     << (occupancy.fallback_timeout_us.has_value() ? "" : " (=timeout)")
     << " inner_timeout_us=" << occupancy.inner_timeout_us
     << " inner_fallback_timeout_us=" << occupancy.GetInnerFallbackTimeoutUs()
     << (occupancy.inner_fallback_timeout_us.has_value() ? "" : " (=inner_timeout)")
     << " time_per_instr_us="
     << (occupancy.time_per_instr_us.has_value()
             ? std::to_string(*occupancy.time_per_instr_us)
             : "off")
     << "\n";
  os << "\tlength: formation="
     << EnumName(kFormationStrategies, length.formation.strategy)
     << " mode=" << EnumName(kScheduleModes, length.formation.mode)
     << " ratio=" << length.formation.min_cut.imbalance_ratio
     << " target_size=" << length.formation.min_cut.target_subgraph_size
     << " policy=" << EnumName(kLengthPolicies, length.policy)
     << " free_registers_when_nearly_full="
     << (length.free_registers_when_nearly_full ? "on" : "off")
     << " order_by_fit=" << EnumName(kLengthFitOrderings, length.order_by_fit)
     << " known_tail_cache=" << (length.known_tail_cache ? "on" : "off")
     << " compare_free_registers="
     << (length.compare_free_registers ? "on" : "off")
     << " vgprs_held_back=" << length.vgprs_held_back
     << " simulate_allocation=" << (length.simulate_allocation ? "on" : "off")
     << " lower_limit_by=" << EnumName(kLowerLimitBys, length.lower_limit_by)
     << " recheck_occupancy_target="
     << (length.recheck_occupancy_target ? "on" : "off")
     << " restart_after_rejection="
     << (length.restart_after_rejection ? "on" : "off")
     << " clear_history_after_rejection="
     << (length.clear_history_after_rejection ? "on" : "off")
     << " back_up_before_peak="
     << (length.back_up_before_peak ? "on" : "off")
     << " back_up_doubling=" << (length.back_up_doubling ? "on" : "off")
     << " limit_below_starting_order="
     << (length.limit_below_starting_order ? "on" : "off")
     << " time_fit_checks=" << (length.time_fit_checks ? "on" : "off")
     << " timeout_us=" << length.timeout_us << " time_per_instr_us="
     << (length.time_per_instr_us.has_value()
             ? std::to_string(*length.time_per_instr_us)
             : "off")
     << "\n";
  os << "\tglobals: malicious=" << (malicious ? "on" : "off")
     << " run_shakedowns=" << (run_shakedowns ? "on" : "off")
     << " dump_subgraph_dag=" << (dump_subgraph_dag ? "on" : "off")
     << " dump_search_outcomes=" << (dump_search_outcomes ? "on" : "off")
     << " scale_edge_latencies=" << (scale_edge_latencies ? "on" : "off")
     << " live_out_latency=" << (live_out_latency ? "on" : "off")
     << " enforce_ideal_memory_tiers="
     << (enforce_ideal_memory_tiers ? "on" : "off")
     << " skip_occupancy_pass=" << (skip_occupancy_pass ? "on" : "off")
     << " skip_length_pass=" << (skip_length_pass ? "on" : "off")
     << " length_ignore_occupancy=" << (length_ignore_occupancy ? "on" : "off")
     << " verify_with_llvm_tracker="
     << (verify_with_llvm_tracker ? "on" : "off")
     << " load_tiers=" << (load_tiers ? "on" : "off")
     << " load_tiers.passes=" << FormatLoadTierPasses(load_tier_passes)
     << " load_tiers.edges="
     << EnumName(kTierEdgePolicies, load_tier_edge_policy)
     << "\n";
  os << "\toccupancy_selection: enabled="
     << (occupancy_selection.enabled ? "on" : "off") << " method="
     << EnumName(kOccupancySelectionMethods, occupancy_selection.method)
     << " max_unchanged_steps=" << occupancy_selection.max_unchanged_steps
     << " tie_break="
     << EnumName(kOccupancyTieBreaks, occupancy_selection.tie_break)
     << "\n";
  os << "\tmin_adjusted_length: enabled="
     << (min_adjusted_length_config.enabled ? "on" : "off")
     << " region_weighting="
     << EnumName(kRegionWeightings,
                 min_adjusted_length_config.region_weighting)
     << " loop_weight_base=" << min_adjusted_length_config.loop_weight_base
     << " tie_break=" << EnumName(kOccupancyTieBreaks,
                                  min_adjusted_length_config.tie_break)
     << "\n";
  os << "\tpipe_mix: enabled=" << (pipe_mix_config.enabled ? "on" : "off")
     << " length_slack_percent=" << pipe_mix_config.length_slack_percent
     << " spacing_ceiling=" << pipe_mix_config.spacing_ceiling
     << " curve=" << EnumName(kPipeMixCurves, pipe_mix_config.curve)
     << " track_other=" << (pipe_mix_config.track_other ? "on" : "off")
     << " reset_on_barrier="
     << (pipe_mix_config.reset_on_barrier ? "on" : "off")
     << " timeout_us=" << pipe_mix_config.timeout_us
     << " time_per_instr_us="
     << (pipe_mix_config.time_per_instr_us.has_value()
             ? std::to_string(*pipe_mix_config.time_per_instr_us)
             : "off")
     << "\n";
  os << "\tregisters: vgpr_buffer=" << register_buffers.vgpr_buffer
     << " sgpr_buffer=" << register_buffers.sgpr_buffer << " count_by="
     << EnumName(kRegisterCountMethods, register_count_method) << "\n";
  if (order_files.empty()) {
    os << "\torder_files: none\n";
  } else {
    os << "\torder_files:\n";
    for (const std::string &order_file : order_files) {
      os << "\t\t" << order_file << "\n";
    }
  }
  return os.str();
}

void HierarchicalConfig::DebugPrint() const {
  llvm::outs() << "===== HierarchicalConfig (typed, from misched.txt) =====\n";
  llvm::outs() << ToString();
  llvm::outs() << "========================================================\n";
  llvm::outs().flush();
}
