#include "llvm/Analysis/MachineInstrSchedulerConfig.h"

#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/ADT/StringSwitch.h"
#include "llvm/ADT/Twine.h"
#include "llvm/Demangle/Demangle.h"
#include "llvm/Support/raw_ostream.h"
#include "llvm/Support/ErrorHandling.h"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>

using namespace llvm;

namespace {
    const std::string waves_per_eu_attr = "amdgpu-waves-per-eu";

    // A flag binding pairs a misched.txt spelling with the Flags field it
    // controls. The field is held as a pointer-to-data-member
    // (`bool Flags::*`): it names *which* bool field of Flags, independent of
    // any object. Bind it to an instance with the `.*` operator --
    // `flags.*binding.field` -- to read or write that field. One binding
    // therefore serves both the parser (write) and ToString (read), so the
    // list of valid flags lives in exactly one place (kFlagBindings).
    using Flags = MachineInstrSchedulerConfig::Flags;
    struct FlagBinding {
        StringRef name;
        bool Flags::*field;
    };
    const FlagBinding kFlagBindings[] = {
        {"disable_post_ra_scheduling", &Flags::disable_post_ra_scheduling},
        {"enable_runtime_unroll", &Flags::enable_runtime_unroll},
        {"unroll_threshold_overrides_boosts",
         &Flags::unroll_threshold_overrides_boosts},
        {"disable_licm", &Flags::disable_licm},
        {"disable_mem_clustering", &Flags::disable_mem_clustering},
        {"disable_max_occ_effective_max_waves_cap",
         &Flags::disable_max_occ_effective_max_waves_cap},
        {"legacy_sgpr_occupancy_table", &Flags::legacy_sgpr_occupancy_table},
        {"run_on_all_functions", &Flags::run_on_all_functions},
        {"run_regardless_of_heuristic_outcome", &Flags::run_regardless_of_heuristic_outcome},
        {"use_continuous_occupancy_score", &Flags::use_continuous_occupancy_score},
        {"malicious", &Flags::malicious},
        {"run_shakedowns", &Flags::run_shakedowns},
        {"dump_subgraph_dag", &Flags::dump_subgraph_dag},
        {"dump_search_outcomes", &Flags::dump_search_outcomes},
        {"scale_edge_latencies", &Flags::scale_edge_latencies},
        {"live_out_latency", &Flags::live_out_latency},
        {"enforce_ideal_memory_tiers", &Flags::enforce_ideal_memory_tiers},
        {"keep_memory_clause_pass", &Flags::keep_memory_clause_pass},
        {"skip_occupancy_pass", &Flags::skip_occupancy_pass},
        {"skip_length_pass", &Flags::skip_length_pass},
        {"length_ignore_occupancy", &Flags::length_ignore_occupancy},
        {"verify_with_llvm_tracker", &Flags::verify_with_llvm_tracker},
        {"min_adjusted_length", &Flags::min_adjusted_length},
        {"load_tiers", &Flags::load_tiers},
        {"select_optimal_occupancy", &Flags::select_optimal_occupancy},
        {"enable_pipe_mix_pass", &Flags::enable_pipe_mix_pass},
    };

    // Return the binding for flag `name`, or nullptr if `name` is not a known
    // flag spelling.
    const FlagBinding *FindFlag(StringRef name) {
        for (const auto &binding : kFlagBindings) {
            if (name == binding.name) {
                return &binding;
            }
        }
        return nullptr;
    }

    // The same single-source-of-truth pattern for unscoped global integer
    // settings: each binding pairs a misched.txt spelling with the GlobalSettings
    // field it controls, held as a pointer-to-data-member
    // (`std::optional<int> GlobalSettings::*`). One binding serves both the
    // parser (write) and ToString (read), so the list of valid global settings
    // lives in exactly one place (kGlobalIntSettingBindings).
    using GlobalSettings = MachineInstrSchedulerConfig::GlobalSettings;
    struct GlobalIntSettingBinding {
        StringRef name;
        std::optional<int> GlobalSettings::*field;
    };
    const GlobalIntSettingBinding kGlobalIntSettingBindings[] = {
        {"unroll_threshold", &GlobalSettings::unroll_threshold},
        {"partial_unroll_threshold", &GlobalSettings::partial_unroll_threshold},
        {"runtime_unroll_factor", &GlobalSettings::runtime_unroll_factor},
        {"promote_alloca_max_words", &GlobalSettings::promote_alloca_max_words},
        {"time_per_instr_occupancy_us", &GlobalSettings::time_per_instr_occupancy_us},
        {"time_per_instr_length_us", &GlobalSettings::time_per_instr_length_us},
        {"time_per_instr_pipe_mix_us", &GlobalSettings::time_per_instr_pipe_mix_us},
        {"vmem_load_latency", &GlobalSettings::vmem_load_latency},
        {"smem_load_latency", &GlobalSettings::smem_load_latency},
        {"lds_load_latency", &GlobalSettings::lds_load_latency},
    };

    // Return the binding for global setting `name`, or nullptr if `name` is not
    // a known global-setting spelling.
    const GlobalIntSettingBinding *FindGlobalIntSetting(StringRef name) {
        for (const auto &binding : kGlobalIntSettingBindings) {
            if (name == binding.name) {
                return &binding;
            }
        }
        return nullptr;
    }

    // The same single-source-of-truth pattern for unscoped string-valued global
    // settings, held as a pointer-to-data-
    // member (`std::optional<std::string> GlobalSettings::*`). One binding serves
    // both the parser (write) and ToString (read).
    struct GlobalStringSettingBinding {
        StringRef name;
        std::optional<std::string> GlobalSettings::*field;
    };
    // No setting is string-valued at the moment. To add one, add its row here and
    // raise the array size. A std::array because a plain array can't be empty.
    const std::array<GlobalStringSettingBinding, 0> kGlobalStringSettingBindings = {};

    // Return the binding for string setting `name`, or nullptr if `name` is not
    // a known string-setting spelling.
    const GlobalStringSettingBinding *FindGlobalStringSetting(StringRef name) {
        for (const auto &binding : kGlobalStringSettingBindings) {
            if (name == binding.name) {
                return &binding;
            }
        }
        return nullptr;
    }

    // The names `timing_model=<name>` accepts, each with its TimingModel. Both
    // the parser (name to model) and ToString (model to name) use this table.
    // TimingModel::kDefault has no name: it means the setting is absent.
    using TimingModel = MachineInstrSchedulerConfig::TimingModel;
    struct TimingModelName {
        StringRef name;
        TimingModel model;
    };
    const TimingModelName kTimingModelNames[] = {
        {"custom", TimingModel::kCustom},
        {"fast_memory", TimingModel::kFastMemory},
        {"measured", TimingModel::kMeasured},
        {"measured_high_fidelity", TimingModel::kMeasuredHighFidelity},
    };

    // Parse a `<min>,<max>` waves pair -- the grammar shared by a per-kernel
    // `kernel .../<min>,<max>` line's pair form and the global
    // `all_kernels_occupancy = <min>,<max>` setting. Each entry is >= 0; the `0`
    // sentinel preserves that bound (left unset in the output). Fatal error on a
    // non-pair, a negative/non-integer entry, or min > max. `context` names the
    // caller in error messages (e.g. the offending line).
    void ParseWavesPair(StringRef spec, const Twine &context,
                        std::optional<int> &min_waves,
                        std::optional<int> &max_waves) {
        SmallVector<StringRef, 2> wave_fields;
        spec.split(wave_fields, ',');
        int parsed_min = 0;
        int parsed_max = 0;
        if (wave_fields.size() != 2 ||
            wave_fields[0].getAsInteger(10, parsed_min) || parsed_min < 0 ||
            wave_fields[1].getAsInteger(10, parsed_max) || parsed_max < 0) {
            report_fatal_error(context + ": invalid waves pair '" + spec +
                               "' (expected `<min>,<max>` with each >= 0; 0 "
                               "preserves that bound)");
        }
        // 0 = preserve => leave that bound unset.
        if (parsed_min != 0) {
            min_waves = parsed_min;
        }
        if (parsed_max != 0) {
            max_waves = parsed_max;
        }
        if (min_waves.has_value() && max_waves.has_value() &&
            *min_waves > *max_waves) {
            report_fatal_error(context + ": min waves (" + Twine(*min_waves) +
                               ") > max waves (" + Twine(*max_waves) + ")");
        }
    }

    // Parse a `vmem=N,smem=N,lds=N` per-kernel latency spec (each key
    // optional, at least one required; values are latencies in cycles,
    // >= 0). Writes each present key into the matching KernelLatencies
    // field. Re-setting a field that is already set is a fatal error (the
    // set-once rule): a line may fill any subset of the fields and later
    // lines may fill the others, but an accidental duplicate fails loudly
    // rather than silently winning. Fatal error on an unknown key or a
    // malformed value. `context` names the offending line in error messages.
    using KernelLatencies = MachineInstrSchedulerConfig::KernelLatencies;
    void ParseLatencySpec(StringRef spec, const Twine &context,
                          KernelLatencies &latencies) {
        SmallVector<StringRef, 3> entries;
        spec.split(entries, ',');
        for (StringRef entry : entries) {
            size_t eq = entry.find('=');
            if (eq == StringRef::npos || eq == 0 || eq + 1 == entry.size()) {
                report_fatal_error(context + ": malformed latency entry '" +
                                   entry +
                                   "' (expected `<vmem|smem|lds>=<cycles>`)");
            }
            StringRef key = entry.substr(0, eq);
            StringRef value = entry.substr(eq + 1);
            std::optional<int> *field = nullptr;
            if (key == "vmem") {
                field = &latencies.vmem_load_latency;
            } else if (key == "smem") {
                field = &latencies.smem_load_latency;
            } else if (key == "lds") {
                field = &latencies.lds_load_latency;
            } else {
                report_fatal_error(context + ": unknown latency key '" + key +
                                   "' (expected vmem, smem, or lds)");
            }
            if (field->has_value()) {
                report_fatal_error(context + ": latency '" + key +
                                   "' is already set");
            }
            int parsed = 0;
            if (value.getAsInteger(10, parsed) || parsed < 0) {
                report_fatal_error(context + ": latency '" + key +
                                   "' has invalid value '" + value +
                                   "' (expected an integer >= 0)");
            }
            *field = parsed;
        }
    }

    // Resolve the `<m|d>/<signature>` prefix shared by the per-function line
    // kinds (`kernel`, `kernel_latencies`) to the demangled signature the
    // per-function maps are keyed on. Fatal error on an empty signature or an
    // unknown tag. `context` names the offending line in error messages.
    std::string ResolveKernelSignature(StringRef tag, StringRef signature,
                                       const Twine &context) {
        if (signature.empty()) {
            report_fatal_error(context + " has an empty signature");
        }
        if (tag == "d" || tag == "D") {
            return signature.str();
        }
        if (tag == "m" || tag == "M") {
            return MachineInstrSchedulerConfig::DemangleFunctionSignature(
                signature.str());
        }
        report_fatal_error(context +
                           " must start with 'm' (mangled) or 'd' (demangled), "
                           "got '" + tag + "'");
    }

    // Split a string according to whitespace
    // Return split strings as a vector
    std::vector<std::string> SplitByWhitespace(const std::string &input) {
        std::istringstream stream(input);
        std::vector<std::string> tokens{
            std::istream_iterator<std::string>{stream},
            std::istream_iterator<std::string>{}
        };
        return tokens;
    }

} // end namespace

std::string MachineInstrSchedulerConfig::DemangleFunctionSignature(const std::string &mangled_signature) {
    char *demangled = llvm::itaniumDemangle(mangled_signature);
    if (!demangled) {
        // Names not using Itanium mangling (e.g. C symbols, runtime helpers
        // like __cxa_pure_virtual) are returned unchanged.
        return mangled_signature;
    }
    std::string result(demangled);
    std::free(demangled);
    return result;
}

const MachineInstrSchedulerConfig &MachineInstrSchedulerConfig::GetConfig() {
    static MachineInstrSchedulerConfig mi_config;
    return mi_config;
}

bool MachineInstrSchedulerConfig::HasConfig() const {
    return has_config_;
}

bool MachineInstrSchedulerConfig::IsAcoOptSched() const {
    return mi_scheduler_ == Scheduler::AcoOptSched;
}

bool MachineInstrSchedulerConfig::IsBnbOptSched() const {
    return mi_scheduler_ == Scheduler::BnbOptSched;
}

bool MachineInstrSchedulerConfig::IsOptSched() const {
    return IsAcoOptSched() || IsBnbOptSched();
}

bool MachineInstrSchedulerConfig::IsHierarchicalScheduler() const {
    return mi_scheduler_ == Scheduler::HierarchicalScheduler;
}

MachineInstrSchedulerConfig::Scheduler MachineInstrSchedulerConfig::GetScheduler() const {
    return mi_scheduler_;
}

MachineInstrSchedulerConfig::Scheduler
MachineInstrSchedulerConfig::GetSchedulerFromName(llvm::StringRef name) {
    return StringSwitch<Scheduler>(name)
        .Case("MaxOccupancy", Scheduler::MaxOccupancy)
        .Case("MaxIlp", Scheduler::MaxIlp)
        .Case("IterativeMaxOccupancy", Scheduler::IterativeMaxOccupancy)
        .Case("IterativeMaxIlp", Scheduler::IterativeMaxIlp)
        .Case("AcoOptSched", Scheduler::AcoOptSched)
        .Case("BnbOptSched", Scheduler::BnbOptSched)
        .Case("HierarchicalScheduler", Scheduler::HierarchicalScheduler)
        .Default(Scheduler::InvalidOption);
}

std::optional<MachineInstrSchedulerConfig::TimingModel>
MachineInstrSchedulerConfig::GetTimingModelFromName(llvm::StringRef name) {
    for (const TimingModelName &entry : kTimingModelNames) {
        if (name == entry.name) {
            return entry.model;
        }
    }
    return std::nullopt;
}

bool MachineInstrSchedulerConfig::SetFlagIfKnown(llvm::StringRef name) {
    if (const FlagBinding *binding = FindFlag(name)) {
        flags_.*(binding->field) = true;
        return true;
    }
    return false;
}

bool MachineInstrSchedulerConfig::SetGlobalIntSettingIfKnown(llvm::StringRef key,
                                                          llvm::StringRef value) {
    const GlobalIntSettingBinding *binding = FindGlobalIntSetting(key);
    if (!binding) {
        return false;
    }
    // Every global setting is a non-negative integer (a threshold or a count).
    int parsed = 0;
    if (value.getAsInteger(10, parsed) || parsed < 0) {
        report_fatal_error(Twine("misched.txt: setting '") + key +
                           "' has invalid value '" + value +
                           "' (expected an integer >= 0)");
    }
    global_settings_.*(binding->field) = parsed;
    return true;
}

bool MachineInstrSchedulerConfig::SetGlobalStringSettingIfKnown(llvm::StringRef key,
                                                          llvm::StringRef value) {
    const GlobalStringSettingBinding *binding = FindGlobalStringSetting(key);
    if (!binding) {
        return false;
    }
    // Stored uninterpreted; the consumer validates it.
    global_settings_.*(binding->field) = value.str();
    return true;
}

bool MachineInstrSchedulerConfig::TrySetSchedulerFromToken(llvm::StringRef tok) {
    Scheduler scheduler = GetSchedulerFromName(tok);
    if (scheduler == Scheduler::InvalidOption) {
        return false;
    }
    if (scheduler_set_ && scheduler != mi_scheduler_) {
        report_fatal_error(Twine("misched.txt: conflicting scheduler '") + tok +
                           "' (already set to '" + GetSchedulerAsString() + "')");
    }
    mi_scheduler_ = scheduler;
    scheduler_set_ = true;
    return true;
}

void MachineInstrSchedulerConfig::ApplySetting(llvm::StringRef key,
                                               llvm::StringRef value) {
    size_t dot = key.find('.');
    if (dot == StringRef::npos) {
        // all_kernels_occupancy = <min>,<max>: a global occupancy default for
        // every function, sharing the per-kernel `<min>,<max>` grammar. It is a
        // pair, so it is parsed here rather than through the scalar int table;
        // stored split into the two GlobalSettings bounds.
        if (key == "all_kernels_occupancy") {
            ParseWavesPair(value, "misched.txt: all_kernels_occupancy",
                           global_settings_.all_kernels_min_waves,
                           global_settings_.all_kernels_max_waves);
            return;
        }
        // timing_model = <name>: parsed here because its value is an enum, which
        // neither the int table nor the string table holds.
        if (key == "timing_model") {
            std::optional<TimingModel> model = GetTimingModelFromName(value);
            if (!model) {
                report_fatal_error(Twine("misched.txt: unknown timing_model '") +
                                   value + "'");
            }
            global_settings_.timing_model = *model;
            return;
        }
        // Unscoped global setting -> its typed field (integer, then string).
        if (SetGlobalIntSettingIfKnown(key, value)) {
            return;
        }
        if (SetGlobalStringSettingIfKnown(key, value)) {
            return;
        }
        // A known flag written in "key=value" form: point at the bare-flag
        // spelling rather than calling the name unknown.
        if (FindFlag(key)) {
            report_fatal_error(Twine("misched.txt: '") + key +
                               "' is a flag, not a setting; write it bare "
                               "(drop '=" + value + "')");
        }
        report_fatal_error(Twine("misched.txt: unknown setting '") + key + "'");
    }
    // Scoped "<scope>.<subkey>=<value>". Both halves must be non-empty, and a
    // given "<scope>.<subkey>" may be set only once -- the order-independent
    // grammar makes a silent last-wins overwrite a real ambiguity.
    StringRef scope = key.substr(0, dot);
    StringRef subkey = key.substr(dot + 1);
    if (scope.empty() || subkey.empty()) {
        report_fatal_error(Twine("misched.txt: malformed scoped setting '") + key +
                           "' (empty scope or key)");
    }
    std::map<std::string, std::string> &scope_settings = scoped_[scope.str()];
    if (scope_settings.count(subkey.str())) {
        report_fatal_error(Twine("misched.txt: duplicate setting '") + key + "'");
    }
    // Stored uninterpreted here; HierarchicalConfig validates the scope/key and
    // maps it to a typed field.
    scope_settings[subkey.str()] = value.str();
}

void MachineInstrSchedulerConfig::ParseOptionToken(const std::string &token) {
    size_t eq = token.find('=');
    if (eq == std::string::npos) {
        // A bare token is a scheduler name or a boolean flag.
        StringRef tok(token);
        if (TrySetSchedulerFromToken(tok)) {
            return;
        }
        if (SetFlagIfKnown(tok)) {
            return;
        }
        report_fatal_error(Twine("misched.txt: unknown option '") + tok + "'");
    }
    // A token with '=' is a "<key>=<value>" setting; the key must be non-empty.
    if (eq == 0) {
        report_fatal_error(Twine("misched.txt: setting has an empty key: '") +
                           token + "'");
    }
    ApplySetting(StringRef(token).substr(0, eq), StringRef(token).substr(eq + 1));
}

void MachineInstrSchedulerConfig::ParseKernelLine(const std::string &rest) {
    // Grammar: <m|d>/<signature>/[waves]. Split keeping empty fields so a
    // missing field is rejected, not silently shifted into another position
    // (e.g. `d//4` must fail, not read "4" as the signature).
    SmallVector<StringRef, 4> fields;
    StringRef(rest).split(fields, '/');
    if (fields.size() < 2 || fields.size() > 3) {
        report_fatal_error(Twine("misched.txt: malformed kernel line '") + rest +
                           "' (expected `kernel <m|d>/<signature>/[waves]`)");
    }

    std::string demangled_func_signature = ResolveKernelSignature(
        fields[0], fields[1],
        Twine("misched.txt: kernel line '") + rest + "'");

    // The optional 3rd field is a per-function occupancy override, in one of two
    // mutually exclusive forms:
    //   <T>            single value: an occupancy limit consumed only by OptSched
    //                  (must be >= 1). Non-OptSched schedulers reject it.
    //   <min>,<max>    a bound pair for the amdgpu-waves-per-eu attribute; each
    //                  entry is a pure replacement of that bound, and 0 means
    //                  "preserve the function's existing bound".
    // Absent => just register the function (no override), which still opts it into
    // OptSched, since OptSched's per-function opt-in is "has a config entry".
    std::optional<int> optsched_occupancy_limit;
    std::optional<int> min_waves;
    std::optional<int> max_waves;
    if (fields.size() == 3) {
        SmallVector<StringRef, 2> wave_fields;
        fields[2].split(wave_fields, ',');
        if (wave_fields.size() == 1) {
            int parsed = 0;
            if (wave_fields[0].getAsInteger(10, parsed) || parsed < 1) {
                report_fatal_error(Twine("misched.txt: kernel line '") + rest +
                                   "' has invalid waves '" + fields[2] +
                                   "' (expected an integer >= 1)");
            }
            optsched_occupancy_limit = parsed;
        } else if (wave_fields.size() == 2) {
            ParseWavesPair(fields[2],
                           Twine("misched.txt: kernel line '") + rest + "'",
                           min_waves, max_waves);
        } else {
            report_fatal_error(Twine("misched.txt: kernel line '") + rest +
                               "' has malformed waves field '" + fields[2] +
                               "' (expected `<waves>` or `<min>,<max>`)");
        }
    }

    if (demangled_func_signature_to_config_.count(demangled_func_signature)) {
        report_fatal_error(Twine("misched.txt: duplicate kernel configuration for '") +
                           demangled_func_signature + "'");
    }
    demangled_func_signature_to_config_.emplace(
        demangled_func_signature,
        FunctionConfig(demangled_func_signature, optsched_occupancy_limit,
                       min_waves, max_waves));
}

void MachineInstrSchedulerConfig::ParseKernelSchedulerFilterLine(
    const std::string &rest, bool only_mode) {
    const char *keyword =
        only_mode ? "kernel_scheduler_only" : "kernel_scheduler_skip";
    // Grammar: <m|d>/<signature>. No field follows the signature, so only
    // the FIRST '/' is a delimiter -- a demangled signature containing '/'
    // (e.g. `operator/`) stays intact.
    size_t slash = rest.find('/');
    if (slash == std::string::npos) {
        report_fatal_error(Twine("misched.txt: malformed ") + keyword +
                           " line '" + rest + "' (expected `" + keyword +
                           " <m|d>/<signature>`)");
    }
    std::string demangled_func_signature = ResolveKernelSignature(
        StringRef(rest).substr(0, slash), StringRef(rest).substr(slash + 1),
        Twine("misched.txt: ") + keyword + " line '" + rest + "'");

    // The two line kinds are opposite polarities of one filter; mixing
    // them in a single config has no coherent meaning, so the second
    // kind to appear trips a fatal error (order-independent: whichever
    // kind is in the minority still gets reported as the conflict).
    KernelSchedulerFilterMode line_mode = only_mode
                                              ? KernelSchedulerFilterMode::kOnly
                                              : KernelSchedulerFilterMode::kSkip;
    if (kernel_scheduler_filter_mode_ != KernelSchedulerFilterMode::kNone &&
        kernel_scheduler_filter_mode_ != line_mode) {
        report_fatal_error(
            "misched.txt: kernel_scheduler_only and kernel_scheduler_skip "
            "lines cannot be mixed in one config");
    }
    kernel_scheduler_filter_mode_ = line_mode;

    if (!kernel_scheduler_filter_signatures_.insert(demangled_func_signature)
             .second) {
        report_fatal_error(Twine("misched.txt: duplicate ") + keyword +
                           " line for '" + demangled_func_signature + "'");
    }
}

void MachineInstrSchedulerConfig::ParseKernelLatenciesLine(const std::string &rest) {
    // Grammar: <m|d>/<signature>/<latency spec>. Split keeping empty fields
    // so a missing field is rejected, not silently shifted into another
    // position (same rationale as ParseKernelLine).
    SmallVector<StringRef, 4> fields;
    StringRef(rest).split(fields, '/');
    if (fields.size() != 3) {
        report_fatal_error(Twine("misched.txt: malformed kernel_latencies line '") +
                           rest +
                           "' (expected `kernel_latencies "
                           "<m|d>/<signature>/vmem=N,smem=N,lds=N`)");
    }

    std::string demangled_func_signature = ResolveKernelSignature(
        fields[0], fields[1],
        Twine("misched.txt: kernel_latencies line '") + rest + "'");

    // First sight of a kernel creates its (all-unset) entry; ParseLatencySpec
    // then fills the named fields, rejecting a re-set of an already-set one.
    ParseLatencySpec(
        fields[2], Twine("misched.txt: kernel_latencies line '") + rest + "'",
        demangled_func_signature_to_latencies_[demangled_func_signature]);
}

void MachineInstrSchedulerConfig::ParseOrderFileLine(const std::string &rest) {
    if (rest.empty()) {
        report_fatal_error("misched.txt: order_file line has no path "
                           "(expected `order_file <path>`)");
    }

    // The file must be readable now, so a typo in the path stops the compile
    // instead of leaving the function unreplayed. A relative path resolves
    // against the compiler's working directory, as misched.txt itself does.
    std::ifstream probe(rest);
    if (!probe) {
        report_fatal_error(Twine("misched.txt: order_file '") + rest +
                           "' is not readable");
    }

    // A path listed twice is fatal, like a duplicate kernel_scheduler_only line.
    for (const std::string &existing : order_files_) {
        if (existing == rest) {
            report_fatal_error(Twine("misched.txt: duplicate order_file line "
                                     "for '") + rest + "'");
        }
    }

    order_files_.push_back(rest);
}

std::string MachineInstrSchedulerConfig::ResolveConfigFilePath() {
    // If the MISCHED_CONFIG_FILE environment variable is set, it must name
    // a readable config file -- anything else (missing file, empty value)
    // is a fatal error, so an intended config can never silently fail to
    // apply. If unset, fall back to misched.txt in the compiler's CWD. The
    // env var exists because the CWD lookup breaks under out-of-source
    // builds: cmake runs the compiler from build/, not from the directory
    // where the driver script wrote misched.txt. Environment propagates
    // through the whole cmake/make/hipcc subprocess chain; CWD does not.
    const char *env_config_path = ::getenv("MISCHED_CONFIG_FILE");
    if (env_config_path != nullptr) {
        std::ifstream probe(env_config_path);
        if (!probe) {
            report_fatal_error(Twine("MISCHED_CONFIG_FILE is set but not "
                                     "readable: '") + env_config_path + "'");
        }
        return env_config_path;
    }
    return "misched.txt";
}

void MachineInstrSchedulerConfig::ParseConfigLine(llvm::StringRef trimmed) {
    size_t ws = trimmed.find_first_of(" \t");
    StringRef first_word = trimmed.substr(0, ws);
    // The per-function line kinds are dispatched on their keyword and are
    // NOT whitespace-tokenized: signatures contain spaces, so everything
    // after the keyword goes to the line kind's own parser.
    StringRef rest =
        (ws == StringRef::npos) ? StringRef() : trimmed.substr(ws).trim();
    if (first_word == "kernel") {
        ParseKernelLine(rest.str());
        return;
    }
    if (first_word == "kernel_latencies") {
        ParseKernelLatenciesLine(rest.str());
        return;
    }
    if (first_word == "kernel_scheduler_only" ||
        first_word == "kernel_scheduler_skip") {
        ParseKernelSchedulerFilterLine(rest.str(),
                                       first_word == "kernel_scheduler_only");
        return;
    }
    // A path can contain spaces too, so the whole rest of the line is the path.
    if (first_word == "order_file") {
        ParseOrderFileLine(rest.str());
        return;
    }
    // Anything else is a whitespace-separated list of option tokens (a
    // scheduler name, a bare flag, or a `<key>=<value>` setting).
    for (const std::string &token : SplitByWhitespace(trimmed.str())) {
        ParseOptionToken(token);
    }
}

void MachineInstrSchedulerConfig::ParseConfigFile(
    std::ifstream &misched_config_file) {
    std::string line;
    while (std::getline(misched_config_file, line)) {
        StringRef trimmed = StringRef(line).trim();
        if (trimmed.empty() || trimmed.front() == '#') {
            continue;
        }
        ParseConfigLine(trimmed);
    }
}

void MachineInstrSchedulerConfig::ValidateParsedConfig() const {
    if (!scheduler_set_) {
        report_fatal_error("misched.txt: no scheduler specified");
    }

    // The per-function scheduler filter is enforced by the schedulers
    // that run as passes AFTER the stock machine scheduler (a
    // filtered-out function keeps the stock schedule). Schedulers that
    // ARE the stock pass (MaxOccupancy, MaxIlp, the Iterative
    // variants) have nothing to fall back to, so a filter with them is
    // rejected rather than silently ignored.
    if (kernel_scheduler_filter_mode_ != KernelSchedulerFilterMode::kNone &&
        mi_scheduler_ != Scheduler::HierarchicalScheduler &&
        mi_scheduler_ != Scheduler::AcoOptSched &&
        mi_scheduler_ != Scheduler::BnbOptSched) {
        report_fatal_error(
            Twine("misched.txt: kernel_scheduler_only/skip lines are not "
                  "supported with scheduler '") + GetSchedulerAsString() +
            "' (supported: HierarchicalScheduler, AcoOptSched, "
            "BnbOptSched)");
    }

    // all_kernels_occupancy (a blanket occupancy default) is mutually
    // exclusive with any per-kernel waves override: mixing a global default
    // with a per-kernel `<min>,<max>` (or the single-value OptSched limit) is
    // ambiguous. Checked after the full parse so it holds regardless of line
    // order. A bare `kernel <m|d>/<sig>` with no waves field is fine -- it
    // only registers the function and carries no override.
    if (global_settings_.all_kernels_min_waves.has_value() ||
        global_settings_.all_kernels_max_waves.has_value()) {
        for (const auto &entry : demangled_func_signature_to_config_) {
            const FunctionConfig &function_config = entry.second;
            if (function_config.min_waves_per_eu_.has_value() ||
                function_config.max_waves_per_eu_.has_value() ||
                function_config.optsched_occupancy_limit_.has_value()) {
                report_fatal_error(
                    Twine("misched.txt: all_kernels_occupancy cannot be "
                          "combined with a per-kernel waves setting for '") +
                    function_config.func_signature_ + "'");
            }
        }
    }

    // Some waves settings are only meaningful with certain schedulers;
    // the two rules below check that. Enforced here, at parse time,
    // rather than in SetFunctionWavesPerEUAttributeBasedOnConfig: that
    // function only runs for functions present in the module being
    // compiled, which would make the config's validity depend on which
    // TU happens to get compiled. Neither rule applies when the
    // configured scheduler is OptSched: the single-value waves form is
    // precisely OptSched's per-function occupancy input, and OptSched
    // steers occupancy internally rather than through the
    // amdgpu-waves-per-eu attribute these rules protect.
    if (!IsOptSched()) {
        for (const auto &entry : demangled_func_signature_to_config_) {
            const FunctionConfig &function_config = entry.second;
            // A single-value waves field is an OptSched-only input.
            // Non-OptSched schedulers steer occupancy through
            // amdgpu-waves-per-eu, which needs the explicit `<min>,<max>`
            // pair form.
            if (function_config.optsched_occupancy_limit_.has_value()) {
                report_fatal_error(
                    Twine("misched.txt: single-value waves for '") +
                    function_config.func_signature_ +
                    "' is OptSched-only; use `<min>,<max>` instead");
            }
        }
        // A `<min>,<max>` MAX (per-kernel or all_kernels) caps how far
        // a scheduler may raise occupancy. It has no shared enforcement
        // point: unlike the MIN, it is never written to the
        // amdgpu-waves-per-eu attribute (see
        // SetFunctionWavesPerEUAttributeBasedOnConfig for why), so it
        // only takes effect where the configured scheduler itself reads
        // the config and applies the cap inside its own occupancy
        // logic. MaxOccupancy, HierarchicalScheduler, and MaxIlp do;
        // under any other scheduler the value would silently do
        // nothing, so it is rejected instead.
        bool any_max_configured = global_settings_.all_kernels_max_waves
                                      .has_value();
        const FunctionConfig *max_example = nullptr;
        for (const auto &entry : demangled_func_signature_to_config_) {
            if (entry.second.max_waves_per_eu_.has_value()) {
                any_max_configured = true;
                max_example = &entry.second;
                break;
            }
        }
        bool max_supported = mi_scheduler_ == Scheduler::MaxOccupancy ||
                             mi_scheduler_ == Scheduler::HierarchicalScheduler ||
                             mi_scheduler_ == Scheduler::MaxIlp;
        if (any_max_configured && !max_supported) {
            std::string subject =
                max_example != nullptr
                    ? "for '" + max_example->func_signature_ + "'"
                    : std::string("(all_kernels_occupancy)");
            report_fatal_error(
                Twine("misched.txt: `<min>,<max>` max-waves ") + subject +
                " is only supported with MaxOccupancy, "
                "HierarchicalScheduler, or MaxIlp");
        }
    }
}

MachineInstrSchedulerConfig::MachineInstrSchedulerConfig() {
    // misched.txt is a line-oriented, order-independent config; see
    // ParseConfigLine for the line grammar and ResolveConfigFilePath for
    // how the file is located. Cross-line rules live in
    // ValidateParsedConfig, which runs after the whole file is parsed so
    // they hold regardless of line order.
    std::ifstream misched_config_file(ResolveConfigFilePath());
    if (!misched_config_file) {
        return;  // no config; has_config_ stays false
    }
    has_config_ = true;
    ParseConfigFile(misched_config_file);
    ValidateParsedConfig();
    DebugPrint();
}

const MachineInstrSchedulerConfig::FunctionConfig *MachineInstrSchedulerConfig::GetFunctionConfigFromDemangledFunctionSignature(const std::string &demangled_signature) const {
    auto name_config_itr = demangled_func_signature_to_config_.find(demangled_signature);
    if(name_config_itr == demangled_func_signature_to_config_.end()) {
        return nullptr;
    }
    return &(name_config_itr->second);
}

const MachineInstrSchedulerConfig::FunctionConfig *MachineInstrSchedulerConfig::GetFunctionConfigFromMangledFunctionSignature(const std::string &mangled_signature) const {
    std::string demangled_name = DemangleFunctionSignature(mangled_signature);
    return GetFunctionConfigFromDemangledFunctionSignature(demangled_name);
}

const MachineInstrSchedulerConfig::FunctionConfig *MachineInstrSchedulerConfig::GetFunctionConfigFromMangledFunctionSignature(const llvm::StringRef &mangled_signature) const {
    return GetFunctionConfigFromMangledFunctionSignature(mangled_signature.str());
}

bool MachineInstrSchedulerConfig::
    ConfiguredSchedulerAppliesToMangledFunctionSignature(
        llvm::StringRef mangled_signature) const {
    if (kernel_scheduler_filter_mode_ == KernelSchedulerFilterMode::kNone) {
        return true;
    }
    bool listed = kernel_scheduler_filter_signatures_.count(
                      DemangleFunctionSignature(mangled_signature.str())) > 0;
    return kernel_scheduler_filter_mode_ == KernelSchedulerFilterMode::kOnly
               ? listed
               : !listed;
}

bool MachineInstrSchedulerConfig::ConfiguredSchedulerAppliesTo(
    const Function &function) const {
    return ConfiguredSchedulerAppliesToMangledFunctionSignature(
        function.getName());
}

const MachineInstrSchedulerConfig::KernelLatencies *
MachineInstrSchedulerConfig::GetKernelLatenciesForMangledFunctionSignature(
    llvm::StringRef mangled_signature) const {
    std::string demangled_name = DemangleFunctionSignature(mangled_signature.str());
    auto itr = demangled_func_signature_to_latencies_.find(demangled_name);
    if (itr == demangled_func_signature_to_latencies_.end()) {
        return nullptr;
    }
    return &itr->second;
}

bool MachineInstrSchedulerConfig::HasFunctionConfigForDemangledFunctionSignature(const std::string &demangled_signature) const {
    auto name_config_itr = demangled_func_signature_to_config_.find(demangled_signature);
    return name_config_itr != demangled_func_signature_to_config_.end();
}

bool MachineInstrSchedulerConfig::HasFunctionConfigForMangledFunctionSignature(const std::string &mangled_signature) const {
    std::string demangled_name = DemangleFunctionSignature(mangled_signature);
    return HasFunctionConfigForDemangledFunctionSignature(demangled_name);
}

bool MachineInstrSchedulerConfig::HasFunctionConfigForMangledFunctionSignature(const llvm::StringRef &mangled_signature) const {
    return HasFunctionConfigForMangledFunctionSignature(mangled_signature.str());
}

bool MachineInstrSchedulerConfig::HasFunctionConfig(const Function &function) const {
    return HasFunctionConfigForMangledFunctionSignature(function.getName().str());
}

const MachineInstrSchedulerConfig::FunctionConfig *MachineInstrSchedulerConfig::GetFunctionConfig(const Function &function) const {
    return GetFunctionConfigFromMangledFunctionSignature(function.getName().str());
}

void MachineInstrSchedulerConfig::SetFunctionWavesPerEUAttributeBasedOnConfig(Function &function) const {
    // OptSched configurations use a different mechanism to control register pressure / occupancy
    if(IsOptSched()) {
        return;
    }
    // Resolve the effective occupancy bounds for this function: its per-kernel
    // `kernel .../<min>,<max>` entry if it has one, otherwise the global
    // all_kernels_occupancy default that applies to every function. The two are
    // mutually exclusive by construction (rejected at parse time), so this is a
    // plain either/or -- never a merge.
    std::optional<int> min_override;
    std::optional<int> max_override;
    if (HasFunctionConfig(function)) {
        const FunctionConfig *config = GetFunctionConfig(function);
        // A single-value (OptSched-only) limit with a non-OptSched
        // scheduler was rejected by ValidateParsedConfig at parse time,
        // so only the pair form can be present here.
        min_override = config->min_waves_per_eu_;
        max_override = config->max_waves_per_eu_;
    } else {
        // No per-kernel entry: fall back to the global default (each nullopt if
        // all_kernels_occupancy was not set).
        min_override = global_settings_.all_kernels_min_waves;
        max_override = global_settings_.all_kernels_max_waves;
    }

    // The `<min>,<max>` pair splits into two very different things.
    //
    // The MAX is a "don't optimize occupancy past this" ceiling. It is NEVER
    // written to the amdgpu-waves-per-eu attribute: an attribute max pads reserved
    // registers and caps the waves the runtime launches regardless of real
    // register use, which is exactly what we want to avoid. So the max is not
    // applied here at all -- it takes effect only inside schedulers that read
    // it and apply it to their own occupancy decisions (ValidateParsedConfig
    // rejects it for schedulers that don't):
    //   - MaxOccupancy: caps its occupancy target at scheduler start
    //     (createGCNMaxOccupancyMachineScheduler calls MFI->limitOccupancy(max)).
    //   - HierarchicalScheduler: caps its per-kernel occupancy target
    //     (GetPerKernelOccupancyTarget).
    //   - MaxIlp: never raises occupancy, so a cap is vacuously honored.

    // The MIN is a genuine occupancy / register-allocator floor and is written to
    // amdgpu-waves-per-eu for any scheduler (positional: a lone value is the min,
    // so the max field stays at the hardware default -- never a cap, no padding).
    // An unset min (the `0` sentinel) leaves the function's waves-per-eu alone.
    // getWavesPerEU is patched (honor_misched_min) to keep a misched min even when
    // it falls below the flat-work-group-size floor, instead of discarding it back
    // to the default range.
    if(!min_override.has_value()) {
        return;
    }
    function.removeFnAttr(waves_per_eu_attr);
    function.addFnAttr(waves_per_eu_attr, std::to_string(*min_override));
}

std::optional<int>
MachineInstrSchedulerConfig::GetEffectiveMaxWavesPerEUForFunction(
    const Function &function) const {
    // Per-kernel max wins when present; otherwise the global default. Mutually
    // exclusive by construction, so this is a plain either/or.
    if (const FunctionConfig *config = GetFunctionConfig(function)) {
        if (config->max_waves_per_eu_.has_value()) {
            return config->max_waves_per_eu_;
        }
    }
    return global_settings_.all_kernels_max_waves;
}

MachineInstrSchedulerConfig::FunctionConfig::FunctionConfig(const std::string &demangled_signature,
                                                            std::optional<int> optsched_occupancy_limit,
                                                            std::optional<int> min_waves_per_eu,
                                                            std::optional<int> max_waves_per_eu) {
    func_signature_ = demangled_signature;
    optsched_occupancy_limit_ = optsched_occupancy_limit;
    min_waves_per_eu_ = min_waves_per_eu;
    max_waves_per_eu_ = max_waves_per_eu;
}

std::string MachineInstrSchedulerConfig::FunctionConfig::ToString() const {
    std::string result = "\t" + func_signature_ +  "\n";
    if(optsched_occupancy_limit_.has_value()) {
        result += "\t\toptsched_occupancy_limit_:" + std::to_string(optsched_occupancy_limit_.value()) + "\n";
    }
    if(min_waves_per_eu_.has_value()) {
        result += "\t\tmin_waves_per_eu_:" + std::to_string(min_waves_per_eu_.value()) + "\n";
    }
    if(max_waves_per_eu_.has_value()) {
        result += "\t\tmax_waves_per_eu_:" + std::to_string(max_waves_per_eu_.value()) + "\n";
    }
    return result;
}

std::string MachineInstrSchedulerConfig::GetSchedulerAsString() const {
    return scheduler_to_str_.at(mi_scheduler_);
}

std::string MachineInstrSchedulerConfig::ToString() const {
    std::string result;

    // Scheduler
    result += "Scheduler: " + GetSchedulerAsString() + "\n";

    // Flags (only those that are set)
    std::string flag_lines;
    for (const auto &binding : kFlagBindings) {
        if (flags_.*(binding.field)) {
            flag_lines += "\t\t" + binding.name.str() + "\n";
        }
    }
    if (!flag_lines.empty()) {
        result += "\tFlags:\n" + flag_lines;
    }

    // Global settings (only those that are set)
    std::string setting_lines;
    for (const auto &binding : kGlobalIntSettingBindings) {
        if (std::optional<int> value = global_settings_.*(binding.field)) {
            setting_lines += "\t\t" + binding.name.str() + " = " +
                             std::to_string(*value) + "\n";
        }
    }
    for (const auto &binding : kGlobalStringSettingBindings) {
        if (const std::optional<std::string> &value = global_settings_.*(binding.field)) {
            setting_lines += "\t\t" + binding.name.str() + " = " + *value + "\n";
        }
    }
    // No row matches TimingModel::kDefault, so an absent setting prints nothing.
    for (const TimingModelName &entry : kTimingModelNames) {
        if (global_settings_.timing_model == entry.model) {
            setting_lines += "\t\ttiming_model = " + entry.name.str() + "\n";
        }
    }
    // all_kernels_occupancy is a pair stored outside the scalar table; emit it in
    // the same `<min>,<max>` form it was written (0 = an unset/preserved bound).
    if (global_settings_.all_kernels_min_waves.has_value() ||
        global_settings_.all_kernels_max_waves.has_value()) {
        setting_lines +=
            "\t\tall_kernels_occupancy = " +
            std::to_string(global_settings_.all_kernels_min_waves.value_or(0)) +
            "," +
            std::to_string(global_settings_.all_kernels_max_waves.value_or(0)) +
            "\n";
    }
    if (!setting_lines.empty()) {
        result += "\tGlobal settings:\n" + setting_lines;
    }

    // Scoped settings
    if (!scoped_.empty()) {
        result += "\tScoped settings:\n";
        for (const auto &scope_entry : scoped_) {
            for (const auto &kv : scope_entry.second) {
                std::string scope_prefix =
                    scope_entry.first.empty() ? "" : scope_entry.first + ".";
                result += "\t\t" + scope_prefix + kv.first + " = " + kv.second + "\n";
            }
        }
    }

    // Per-func options
    for(const auto &signature_config : demangled_func_signature_to_config_) {
        result += signature_config.second.ToString();
    }

    // Per-function scheduler filter (std::set iteration = sorted, so the
    // echo is stable across runs regardless of line order in the file)
    if (kernel_scheduler_filter_mode_ != KernelSchedulerFilterMode::kNone) {
        result += std::string("\tScheduler filter (") +
                  (kernel_scheduler_filter_mode_ ==
                           KernelSchedulerFilterMode::kOnly
                       ? "configured scheduler ONLY on"
                       : "configured scheduler SKIPS") +
                  "):\n";
        for (const std::string &signature :
             kernel_scheduler_filter_signatures_) {
            result += "\t\t" + signature + "\n";
        }
    }

    // Per-kernel latency overrides
    for (const auto &signature_latencies : demangled_func_signature_to_latencies_) {
        const KernelLatencies &latencies = signature_latencies.second;
        result += "\t" + signature_latencies.first + " latencies:\n";
        if (latencies.vmem_load_latency.has_value()) {
            result += "\t\tvmem_load_latency:" +
                      std::to_string(*latencies.vmem_load_latency) + "\n";
        }
        if (latencies.smem_load_latency.has_value()) {
            result += "\t\tsmem_load_latency:" +
                      std::to_string(*latencies.smem_load_latency) + "\n";
        }
        if (latencies.lds_load_latency.has_value()) {
            result += "\t\tlds_load_latency:" +
                      std::to_string(*latencies.lds_load_latency) + "\n";
        }
    }

    // Order files, as listed in misched.txt
    if (!order_files_.empty()) {
        result += "\tOrder files:\n";
        for (const std::string &order_file : order_files_) {
            result += "\t\t" + order_file + "\n";
        }
    }

    return result;
}

void MachineInstrSchedulerConfig::DebugPrint() const {
    llvm::outs() << "============= Howdy from MachineInstrSchedulerConfig ================\n";
    llvm::outs() << ToString();
    llvm::outs().flush();
    llvm::outs() << "=====================================================================\n";
}
