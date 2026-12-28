#ifndef LLVM_CODEGEN_MACHINE_INSTR_SCHEDULER_CONFIG_H
#define LLVM_CODEGEN_MACHINE_INSTR_SCHEDULER_CONFIG_H

#include <string>
#include <unordered_map>
#include <vector>
#include <map>
#include <optional>
#include <set>
#include <iosfwd>

#include "llvm/IR/Function.h"

namespace llvm {

class MachineInstrSchedulerConfig {
    public:
        enum class Scheduler {
            Default,
            InvalidOption,
            MaxOccupancy,
            MaxIlp,
            IterativeMaxOccupancy,
            IterativeMaxIlp,
            AcoOptSched,
            BnbOptSched,
            HierarchicalScheduler
        };

        // The instruction timing tables that misched.txt's `timing_model=<name>`
        // setting can choose between. A timing model gives each instruction's
        // latency and its use of the hardware units. AMDGPU applies the choice
        // on GFX9 and later GPUs, when it sets up GCNSubtarget.
        enum class TimingModel {
            // No `timing_model` setting: LLVM's own timing for the GPU.
            kDefault,
            // `custom`
            kCustom,
            // `fast_memory`: global memory has the latency of LDS.
            kFastMemory,
            // `measured`: values measured on a Radeon VII (gfx906).
            kMeasured,
            // `measured_high_fidelity`: a later, separate set of Radeon VII
            // measurements. The only model whose micro-op count
            // (MCSchedClassDesc::NumMicroOps) is a measured issue delay: the
            // cycles until the same wave can issue its next instruction.
            kMeasuredHighFidelity,
        };

        // Every boolean flag settable as a bare token in misched.txt (e.g.
        // `skip_length_pass`). The flag's spelling IS its field name; the
        // spelling -> field table in the .cpp (kFlagSpecs) is the single
        // source of truth for which flags are valid. Read via GetFlags().
        struct Flags {
            // Generic / middle-end (any scheduler).
            bool disable_post_ra_scheduling = false;
            bool enable_runtime_unroll = false;
            // Make `unroll_threshold=` an authoritative ceiling, not just a
            // base: AMDGPU's getUnrollingPreferences raises UP.Threshold
            // per-loop toward its private/LDS boost ceilings (2700/1000 by
            // default), which would silently override any swept value below
            // them. With this flag those ceilings are clamped down to the
            // configured unroll_threshold -- the same treatment loops with
            // explicit `amdgpu.loop.unroll.threshold` metadata already get.
            // No effect unless unroll_threshold is also set. Consumed in
            // AMDGPUTargetTransformInfo.cpp.
            bool unroll_threshold_overrides_boosts = false;
            // Skip LICM on the device (AMDGPU) side -- an occupancy experiment:
            // LICM hoists loop-invariant values, lengthening live ranges and
            // raising register pressure. Consumed in LICM.cpp.
            bool disable_licm = false;
            // Disable memory-op clustering for every scheduler. All of them
            // (MaxOccupancy pre-RA, the shared post-RA pass, OptSched, and the
            // HierarchicalScheduler) build their load/store cluster edges through
            // createLoad/StoreClusterDAGMutation, so gating those factories on
            // this flag turns clustering off uniformly. Consumed in
            // MachineScheduler.cpp. (Note: MaxILP adds no cluster mutation
            // pre-RA, so only its post-RA schedule is affected.)
            bool disable_mem_clustering = false;
            // Per-kernel occupancy target, MaxOccupancy side: when a
            // `kernel d/<sig>/<min>,<max>` line supplies a `max`, MaxOccupancy's
            // occupancy-raising reschedule stages (the UnclusteredHighRP bump and
            // the PreRARemat init cap -- the only callers of
            // GetEffectiveMaxWavesPerEU) clamp to that max so they will not
            // ratchet occupancy above the configured target. Set this flag to
            // skip that clamp: GetEffectiveMaxWavesPerEU returns the raw attribute
            // max, so those stages maximize occupancy up to the attribute max as
            // usual. Scoped to those two sites only -- the MFI-ctor cap, the
            // MaxOccupancy factory, and Hierarchical's ApplyOccupancyTargetCap are
            // unaffected. Consumed in GCNSchedStrategy.cpp.
            bool disable_max_occ_effective_max_waves_cap = false;
            // Use LLVM's original SGPR -> occupancy table
            // (GCNSubtarget::getOccupancyWithNumSGPRsLegacy: <=80 -> 10,
            // <=88 -> 9, <=100 -> 8 on VI-GFX9) instead of the default
            // trap-aware one. The original table ignores the 16 SGPRs the
            // hardware adds per wave when a trap handler is installed (always
            // under KFD with CWSR enabled), so it overstates occupancy for
            // SGPR-limited kernels; the default inverts getMaxNumSGPRs, which
            // reserves them. Consumed in AMDGPUSubtarget.cpp and in OptSched's
            // host-side bb_spill.hip.cpp.
            bool legacy_sgpr_occupancy_table = false;
            // OptSched (AcoOptSched, BnbOptSched).
            bool run_on_all_functions = false;
            bool run_regardless_of_heuristic_outcome = false;
            bool use_continuous_occupancy_score = false;
            // HierarchicalScheduler toggles.
            bool malicious = false;
            bool run_shakedowns = false;
            bool dump_subgraph_dag = false;
            bool dump_search_outcomes = false;
            bool scale_edge_latencies = false;
            // HierarchicalScheduler: count live-out latency in the region
            // graphs it schedules. The exit then waits for values that leave
            // the region, so the length objective rewards issuing them early
            // (ScheduleGraph::AddLiveOutLatencyEdges). The length analyzer
            // always counts it, whatever this says. Consumed via
            // HierarchicalConfig.
            bool live_out_latency = false;
            // HierarchicalScheduler: add memory tier edges to every region
            // graph it builds, so no instruction of a later ideal memory tier
            // can go before one of an earlier tier
            // (ScheduleGraph::EnforceIdealMemoryTiers). Consumed via
            // HierarchicalConfig.
            bool enforce_ideal_memory_tiers = false;
            bool skip_occupancy_pass = false;
            bool skip_length_pass = false;
            // HierarchicalScheduler length pass: ignore the occupancy target.
            // The length DFS normally prunes any schedule whose register-only
            // occupancy would fall below the function occupancy target ("Gate 1"
            // in SearchPolicies.cpp); with this set, that gate is skipped so the
            // length pass optimizes length unconstrained by occupancy (the
            // spill-regression gates still apply). Implies skip_occupancy_pass:
            // maximizing occupancy first is pointless when the length pass will
            // ignore the target anyway. Consumed via HierarchicalConfig.
            bool length_ignore_occupancy = false;
            // HierarchicalScheduler: before a search accepts a better order,
            // recount its registers with LLVM's tracker, and reject the order
            // if LLVM's count allows fewer waves than ours. Off by default,
            // because LLVM's tracker can overcount: it counts register parts
            // that are read but never written. Consumed via
            // HierarchicalConfig.
            bool verify_with_llvm_tracker = false;
            // HierarchicalScheduler: replace the length pass with the
            // min-adjusted-length pass. Every reachable occupancy tier o
            // (the post-occupancy-pass kernel ceiling down to the launch
            // floor) gets its own full schedule: each region min-length
            // scheduled under tier o's register budget with edge latencies
            // divided by o (the adjusted lens). The tier with the smallest
            // kernel-wide adjusted length sum wins; its schedules are
            // committed and the kernel occupancy target is set to that
            // tier. Consumed via HierarchicalConfig.
            bool min_adjusted_length = false;

            // Either flag below selects Hier's kernel schedule search after
            // the initial occupancy pass. The flags can be used together.

            // Group loads into tiers within each region at every occupancy
            // target the search tries. The load_tiers.passes setting picks
            // the types of loads, by default vector and FLAT.
            bool load_tiers = false;

            // Schedule the whole kernel at several occupancy targets and
            // keep the schedule predicted to perform best. The
            // occupancy_selection.method setting picks how to predict that.
            // With load_tiers alone, the search uses the target set by
            // the initial occupancy pass.
            bool select_optimal_occupancy = false;

            // HierarchicalScheduler pipe-mix pass: after the length pass, a
            // third per-region search maximizes intermix credit (spreading
            // each HW issue pipe's instructions evenly for co-issue) subject
            // to a length-slack, occupancy, and spill bound. Knobs live in
            // the `pipe_mix.*` scope. Consumed via HierarchicalConfig.
            bool enable_pipe_mix_pass = false;
        };

        // Every unscoped global setting writable as `<name>=<value>` in
        // misched.txt (e.g. `unroll_threshold=300`, `timing_model=fast_memory`).
        // Each is std::optional so an unset knob leaves the consumer's own
        // default untouched (timing_model uses TimingModel::kDefault for this
        // instead). The spelling -> field tables in the .cpp
        // (kGlobalIntSettingBindings for ints, kGlobalStringSettingBindings for strings)
        // are the single source of truth for which settings are valid. Read via
        // GetGlobalSettings(). These are generic middle-end knobs (e.g. the
        // loop-unroll preferences AMDGPU reads in getUnrollingPreferences, or the
        // alternate sched model AMDGPU swaps to in GCNSubtarget).
        struct GlobalSettings {
            std::optional<int> unroll_threshold;
            std::optional<int> partial_unroll_threshold;
            std::optional<int> runtime_unroll_factor;
            // Per-array cap, in 32-bit words, on alloca-to-register (vector)
            // promotion in the AMDGPU backend. When set it REPLACES both stock
            // gates in tryPromoteAllocaToVector: the quarter-of-MaxVGPRs size
            // budget and the fixed 16-element cap. 0 disables promotion
            // entirely; one word = one VGPR lane-slot, so the value is a direct
            // register cost bound. unset = stock policy, bit-for-bit. Consumed
            // in AMDGPUPromoteAlloca.cpp.
            std::optional<int> promote_alloca_max_words;
            // Per-instruction scheduling time budget (ms per instruction in a
            // region), applied to BOTH OptSched and the HierarchicalScheduler so
            // the two can be compared given equal wall-clock effort. Separate
            // knobs for the occupancy pass and the length pass (usually set
            // equal). A region's budget is this value times its instruction
            // count. Consumed by OptSched (BnB region/length timeouts; ACO host
            // loop deadline) and the HierarchicalScheduler (per-region search
            // timeout). Microseconds so that sub-millisecond per-region budgets
            // can be expressed and enforced (the schedulers carry the budget in
            // microseconds internally). unset = leave each scheduler's own
            // default in place.
            std::optional<int> time_per_instr_occupancy_us;
            std::optional<int> time_per_instr_length_us;
            // Same per-instruction budget scheme for the pipe-mix pass
            // (HierarchicalScheduler only). Conflicts with an explicit
            // pipe_mix.search.timeout, same as the other two.
            std::optional<int> time_per_instr_pipe_mix_us;
            // Per-class load-latency overrides (cycles). Substituted into the
            // dependence graph at GCNSubtarget::adjustSchedDependency, the one
            // point every scheduler's buildSchedGraph passes through -- so an
            // override applies uniformly to MaxOccupancy, MaxIlp, OptSched
            // (ACO/BnB), the HierarchicalScheduler, and the schedule-length
            // analyzer's lenses. Data-dependence edges whose producer is a
            // load of the given class only; unset = the timing model's own
            // latency stands. The eventual profile-feedback path (measured
            // per-kernel VMEM latency fed back from the characterize runs)
            // lands on these same knobs.
            std::optional<int> vmem_load_latency;
            std::optional<int> smem_load_latency;
            std::optional<int> lds_load_latency;
            // The alternate target sched (timing) model to swap in, e.g.
            // `timing_model=fast_memory`. Unknown names are rejected when
            // misched.txt is parsed. The target (AMDGPU) does the swap.
            TimingModel timing_model = TimingModel::kDefault;
            // Global occupancy target applied to EVERY function, written as
            // `all_kernels_occupancy = <min>,<max>` -- the same `<min>,<max>`
            // grammar (and `0`-preserves-that-bound semantics) as a per-kernel
            // `kernel .../<min>,<max>` line, but with no signature: the default
            // for all functions. The min becomes an amdgpu-waves-per-eu floor on
            // every function; the max becomes the occupancy ceiling each
            // scheduler consumes its own way (MaxOccupancy / HierarchicalScheduler
            // / MaxIlp). An explicit per-kernel `kernel` line overrides this
            // global for that one function. unset = no global override. Parsed as
            // a pair (not via the int table) so it shares the kernel-line waves
            // grammar; stored split into the two bounds below.
            std::optional<int> all_kernels_min_waves;
            std::optional<int> all_kernels_max_waves;
        };

        // Per-kernel load-latency overrides, from
        // `kernel_latencies <m|d>/<sig>/vmem=N,smem=N,lds=N` lines. Each key
        // is optional and defaults to unset (at least one per line); a line
        // may fill any subset of the fields for its kernel, and re-setting a
        // field that is already set for that kernel is a fatal error -- an
        // accidental duplicate fails loudly rather than silently winning.
        // Same units (cycles) and consumer
        // (GCNSubtarget::adjustSchedDependency) as the GlobalSettings latency
        // knobs: for that kernel a per-kernel value wins over the global
        // knob, and an unset one falls back to it. Kept out of FunctionConfig
        // deliberately -- "has a FunctionConfig entry" is OptSched's
        // per-function opt-in and the fallback test for
        // all_kernels_occupancy, and a latency-only entry must not perturb
        // either. Intended source: measured per-kernel latencies fed back
        // from the profiler's characterize runs.
        struct KernelLatencies {
            std::optional<int> vmem_load_latency;
            std::optional<int> smem_load_latency;
            std::optional<int> lds_load_latency;
        };

        // A class to represent per-function configuration info
        class FunctionConfig {
            public:
                std::string ToString() const;

                FunctionConfig(const std::string &demangled_signature,
                               std::optional<int> optsched_occupancy_limit,
                               std::optional<int> min_waves_per_eu,
                               std::optional<int> max_waves_per_eu);

                std::string func_signature_;

                // Single-value `kernel .../<T>` form: an occupancy limit consumed
                // only by OptSched. Non-OptSched schedulers reject it (see
                // SetFunctionWavesPerEUAttributeBasedOnConfig) -- they target
                // occupancy through the `<min>,<max>` pair form below. Mutually
                // exclusive with the pair.
                std::optional<int> optsched_occupancy_limit_;

                // Pair `kernel .../<min>,<max>` form: per-kernel amdgpu-waves-per-eu
                // overrides. nullopt = preserve the function's existing bound (the
                // misched.txt `0` sentinel maps to nullopt here). Applied by
                // SetFunctionWavesPerEUAttributeBasedOnConfig as a pure replacement
                // of each set bound (no min/max merge).
                std::optional<int> min_waves_per_eu_;
                std::optional<int> max_waves_per_eu_;
        };


        // Demangle a C++ (Itanium ABI) mangled function signature.
        // Fatal error if demangling fails.
        static std::string DemangleFunctionSignature(const std::string &mangled_signature);

        // Return true if there is scheduler configuration
        bool HasConfig() const;

        // Return the configuration
        static const MachineInstrSchedulerConfig &GetConfig();

        // Return true if we have configuration information for function
        bool HasFunctionConfig(const Function &function) const;
        bool HasFunctionConfigForMangledFunctionSignature(const llvm::StringRef &mangled_signature) const;

        // Return the FunctionConfig for the function with a given mangled signature
        // Return nullptr if not found
        const FunctionConfig *GetFunctionConfigFromMangledFunctionSignature(const llvm::StringRef &mangled_signature) const;

        // Return the per-kernel latency overrides for the function with the
        // given mangled signature, or nullptr if none were configured.
        const KernelLatencies *GetKernelLatenciesForMangledFunctionSignature(
            llvm::StringRef mangled_signature) const;

        // Per-function scheduler filter, from `kernel_scheduler_only` /
        // `kernel_scheduler_skip <m|d>/<signature>` lines. True iff the
        // CONFIGURED scheduler should schedule `function`; false means the
        // function keeps the schedule the stock pipeline produced (the
        // default MaxOccupancy machine scheduler always runs first, so a
        // filtered-out function's code matches a plain default build).
        // With no filter lines, always true. This is the canonical
        // per-function gating mechanism for every non-default scheduler;
        // OptSched's older opt-in (a bare `kernel` line registers a
        // function into OptSched) still works but is deprecated in favor
        // of these lines. Consumers: the HierarchicalScheduler pass
        // (finalizeSchedule early-out) and OptSched (isOptSchedEnabled).
        bool ConfiguredSchedulerAppliesTo(const Function &function) const;
        bool ConfiguredSchedulerAppliesToMangledFunctionSignature(
            llvm::StringRef mangled_signature) const;

        // If there is a configuration for function, set waves per eu attribute
        // for the function based on the configuration
        void SetFunctionWavesPerEUAttributeBasedOnConfig(Function &function) const;

        // Effective occupancy-max ceiling for `function`: its per-kernel
        // `kernel .../<min>,<max>` max if it has one, otherwise the global
        // all_kernels_occupancy max. The two are mutually exclusive (rejected at
        // parse time), so at most one is ever set. Every occupancy-max consumer
        // (the MFI-ctor cap, the MaxOccupancy target, Hierarchical's
        // ApplyOccupancyTargetCap) routes through this so a global default reaches
        // them all. nullopt = no ceiling configured.
        std::optional<int> GetEffectiveMaxWavesPerEUForFunction(const Function &function) const;

        // Return the configured scheduler
        Scheduler GetScheduler() const;

        // Return true if AcoOptSched is the configured scheduler
        bool IsAcoOptSched() const;

        // Return true if BnbOptSched is the configured scheduler
        bool IsBnbOptSched() const;

        // Return true if any OptSched variant (ACO or BnB) is the configured scheduler
        bool IsOptSched() const;

        // Return true if HierarchicalScheduler is the configured scheduler
        bool IsHierarchicalScheduler() const;

        // The typed boolean flags parsed from misched.txt. Read e.g.
        // `GetConfig().GetFlags().skip_length_pass`.
        const Flags &GetFlags() const { return flags_; }

        // The paths from misched.txt's `order_file` lines.
        const std::vector<std::string> &GetOrderFiles() const { return order_files_; }

        // The typed unscoped global settings parsed from misched.txt. Read e.g.
        // `GetConfig().GetGlobalSettings().unroll_threshold`.
        const GlobalSettings &GetGlobalSettings() const { return global_settings_; }

        // Convenience: return true if post-RA scheduling is disabled
        bool IsPostRASchedulingDisabled() const { return flags_.disable_post_ra_scheduling; }

        // The occupancy.* / length.* scoped "<scope>.<key> = <value>" settings,
        // stored uninterpreted here and given typed meaning by AMDGPU's
        // HierarchicalConfig. (Transitional: these fold into this config's own
        // typed fields in a later step; the bare-flag bools already have.)
        const std::map<std::string, std::map<std::string, std::string>> &
        GetAllScopedSettings() const { return scoped_; }

        // Debug printing stuff
        void DebugPrint() const;
        std::string ToString() const;

        //========================================================================================
        // jbaile
        //========================================================================================
        // Return the configured scheduler as a string (e.g. "MaxIlp").
        std::string GetSchedulerAsString() const;
        //========================================================================================

    private:
        MachineInstrSchedulerConfig();

        // Constructor stages, in call order. Resolve the config file's
        // path (MISCHED_CONFIG_FILE env var, else ./misched.txt; fatal if
        // the env var is set but unreadable) ...
        static std::string ResolveConfigFilePath();
        // ... parse it line by line (trim, skip blanks and # comments) ...
        void ParseConfigFile(std::ifstream &misched_config_file);
        // ... dispatching each line on its first word (the per-function
        // line kinds `kernel`, `kernel_latencies`, `kernel_scheduler_only`
        // / `_skip`, and `order_file`; anything else is whitespace-tokenized
        // option tokens) ...
        void ParseConfigLine(llvm::StringRef trimmed);
        // ... then enforce the cross-line rules that need the whole file
        // parsed (exactly one scheduler; scheduler-filter support;
        // all_kernels_occupancy vs per-kernel waves exclusivity).
        void ValidateParsedConfig() const;

        // Return the FunctionConfig for the function with a given demangled signature
        // Return nullptr if not found
        const FunctionConfig *GetFunctionConfigFromDemangledFunctionSignature(const std::string &demangled_signature) const;

        // Return the FunctionConfig for the function with a given mangled signature
        // Return nullptr if not found
        const FunctionConfig *GetFunctionConfigFromMangledFunctionSignature(const std::string &mangled_signature) const;

        // Return true iff we had a function configuration for function with the
        // given demangled signature
        bool HasFunctionConfigForDemangledFunctionSignature(const std::string &demangled_signature) const;

        // Return true iff we had a function configuration for function with the
        // given mangled signature
        bool HasFunctionConfigForMangledFunctionSignature(const std::string &mangled_signature) const;

        // Get the configuration for a function
        const FunctionConfig *GetFunctionConfig(const Function &function) const;

        // Parse one whitespace-delimited option token from a non-`kernel` line.
        // A bare token is a scheduler name or a boolean flag (a Flags field). A
        // `<key>=<value>` token is a setting: a scoped `<scope>.<key>=<value>`
        // (occupancy.* / length.*) is stored uninterpreted for
        // HierarchicalConfig, while an unscoped global setting (e.g. an unroll
        // knob like `unroll_threshold`) is applied to its own typed field.
        // An unknown or malformed token is a fatal error.
        void ParseOptionToken(const std::string &token);

        // Set the scheduler from a bare scheduler-name token; fatal on a
        // second, conflicting name. Returns false if `tok` is not a scheduler
        // name.
        bool TrySetSchedulerFromToken(llvm::StringRef tok);

        // Apply a `<key>=<value>` setting: an unscoped key to its typed global
        // field (via SetGlobalIntSettingIfKnown), a scoped `<scope>.<subkey>` to
        // the uninterpreted scoped store.
        void ApplySetting(llvm::StringRef key, llvm::StringRef value);

        // If `name` is a known flag spelling, set that flag and return true;
        // otherwise return false. Defined over kFlagBindings (in the .cpp), the
        // single list of valid flags.
        bool SetFlagIfKnown(llvm::StringRef name);

        // If `key` is a known unscoped global setting, parse `value` into its
        // typed GlobalSettings field and return true; otherwise return false.
        // Defined over kGlobalIntSettingBindings (in the .cpp), the single list of
        // valid global settings. Fatal on a value that is not a non-negative int.
        bool SetGlobalIntSettingIfKnown(llvm::StringRef key, llvm::StringRef value);

        // If `key` is a known unscoped string-valued global setting, store
        // `value` in its typed GlobalSettings field and return true; otherwise
        // return false. Defined over kGlobalStringSettingBindings (in the .cpp). The
        // value is stored uninterpreted -- its validity is the consumer's job.
        bool SetGlobalStringSettingIfKnown(llvm::StringRef key, llvm::StringRef value);

        // Parse a `kernel <m|d>/<signature>/ ...` per-function line (the text
        // after the leading `kernel` keyword).
        void ParseKernelLine(const std::string &rest);

        // Parse a `kernel_latencies <m|d>/<signature>/vmem=N,smem=N,lds=N`
        // per-function line (the text after the leading `kernel_latencies`
        // keyword).
        void ParseKernelLatenciesLine(const std::string &rest);

        // Parse a `kernel_scheduler_only` / `kernel_scheduler_skip
        // <m|d>/<signature>` per-function scheduler-filter line (the text
        // after the leading keyword; `only_mode` says which keyword).
        // Unlike the kernel/kernel_latencies grammar there is no field
        // after the signature, so only the FIRST '/' splits tag from
        // signature -- a demangled signature containing '/' (e.g.
        // `operator/`) parses correctly. Fatal on: mixing the two line
        // kinds in one config, duplicate signature within the kind.
        void ParseKernelSchedulerFilterLine(const std::string &rest,
                                            bool only_mode);

        // Parse an `order_file <path>` line (the text after the leading
        // `order_file` keyword). Fatal on: an empty or unreadable path, or a
        // path listed twice.
        void ParseOrderFileLine(const std::string &rest);

        // Map a scheduler-name token to the Scheduler enum, or
        // Scheduler::InvalidOption if it is not a scheduler name.
        static Scheduler GetSchedulerFromName(llvm::StringRef name);

        // Map a `timing_model=<name>` value to the TimingModel enum, or
        // std::nullopt if it is not a timing model name.
        static std::optional<TimingModel>
        GetTimingModelFromName(llvm::StringRef name);

        bool has_config_ = false;
        Scheduler mi_scheduler_ = Scheduler::Default;
        bool scheduler_set_ = false;
        std::unordered_map<std::string, FunctionConfig> demangled_func_signature_to_config_;
        std::unordered_map<std::string, KernelLatencies> demangled_func_signature_to_latencies_;

        // Per-function scheduler filter (see ConfiguredSchedulerAppliesTo).
        // kNone = no filter lines seen (configured scheduler applies
        // everywhere); kOnly / kSkip = the mode of the filter lines seen
        // (mixing modes is rejected at parse). Signatures are stored
        // demangled, in a std::set so iteration (config echo) is in a
        // stable sorted order.
        enum class KernelSchedulerFilterMode { kNone, kOnly, kSkip };
        KernelSchedulerFilterMode kernel_scheduler_filter_mode_ =
            KernelSchedulerFilterMode::kNone;
        std::set<std::string> kernel_scheduler_filter_signatures_;

        // Paths from `order_file` lines. Each names a file giving one
        // function's instruction order, which the hierarchical scheduler's
        // pass replays.
        std::vector<std::string> order_files_;

        // Typed boolean flags (the spelling -> field table is in the .cpp).
        Flags flags_;

        // Typed unscoped global settings (the spelling -> field table is in the
        // .cpp). Each field is unset until misched.txt provides a value.
        GlobalSettings global_settings_;

        // Transitional store for occupancy.* / length.* scoped settings, read
        // by HierarchicalConfig. Folded into typed fields in a later step.
        std::map<std::string, std::map<std::string, std::string>> scoped_;

        inline static const std::unordered_map<Scheduler, std::string> scheduler_to_str_ {
            {Scheduler::Default, "Default"},
            {Scheduler::MaxOccupancy, "MaxOccupancy"},
            {Scheduler::MaxIlp, "MaxIlp"},
            {Scheduler::IterativeMaxOccupancy, "IterativeMaxOccupancy"},
            {Scheduler::IterativeMaxIlp, "IterativeMaxIlp"},
            {Scheduler::AcoOptSched, "AcoOptSched"},
            {Scheduler::BnbOptSched, "BnbOptSched"},
            {Scheduler::HierarchicalScheduler, "HierarchicalScheduler"}
        };


        MachineInstrSchedulerConfig(const MachineInstrSchedulerConfig &) = delete;
        void operator=(const MachineInstrSchedulerConfig &) = delete;
};

} // end namespace llvm

#endif // LLVM_CODEGEN_MACHINE_INSTR_SCHEDULER_CONFIG_H
