//===- SearchOutcomeLog.cpp - Per-search outcome CSV ---------------------===//
//
// Implementation. See SearchOutcomeLog.h for the contract.
//
//===----------------------------------------------------------------------===//

#include "SearchOutcomeLog.h"

#include "HierarchicalConfig.h"
#include <fstream>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

namespace {

constexpr const char *kFile = "search_outcomes.csv";
std::vector<SearchOutcome> g_rows;

bool Enabled() { return HierarchicalConfig::Get().dump_search_outcomes; }

const char *CauseStr(SearchTerminationCause c) {
  switch (c) {
  case SearchTerminationCause::kFullyExplored:
    return "fully_explored";
  case SearchTerminationCause::kTimedOut:
    return "timed_out";
  case SearchTerminationCause::kPolicySatisfied:
    return "policy_satisfied";
  case SearchTerminationCause::kNoImprovement:
    return "no_improvement";
  }
  return "unknown";
}

void AppendOpt(std::string &out, const std::optional<int> &v) {
  out += ',';
  if (v.has_value()) {
    out += std::to_string(*v);
  }
}

void AppendOpt(std::string &out, const std::optional<int64_t> &v) {
  out += ',';
  if (v.has_value()) {
    out += std::to_string(*v);
  }
}

void AppendOpt(std::string &out, const std::optional<float> &v) {
  out += ',';
  if (v.has_value()) {
    out += std::to_string(*v);
  }
}

// Derived step-rate column: steps / ms. Blank when either input is
// unset or ms is 0 (a sub-millisecond run — rate not meaningful).
void AppendRate(std::string &out, const std::optional<int> &steps,
                const std::optional<int> &ms) {
  out += ',';
  if (steps.has_value() && ms.has_value() && *ms > 0) {
    out += std::to_string(static_cast<float>(*steps) / *ms);
  }
}

}  // namespace

void RecordSearchOutcome(const SearchOutcome &row) {
  if (!Enabled()) {
    return;
  }
  g_rows.push_back(row);
}

void FlushSearchOutcomes() {
  if (!Enabled() || g_rows.empty()) {
    return;
  }
  // Truncate on the first flush of this process so each compilation
  // produces one clean, single-format file (re-running overwrites rather
  // than appending); later per-function flushes in the same process
  // append. Avoids piling up duplicate or mixed-format rows across runs
  // and binary versions.
  //
  // -j NOTE: this truncate-first + ofstream scheme is NOT safe under
  // `make -j` — parallel clang processes each truncate on their first flush
  // and clobber each other's rows. Accepted for now (dump_search_outcomes is
  // a debugging toggle, rarely used under -j). schedule_length_analysis.csv
  // shares this exact limitation; if it bites, switch both to the O_APPEND
  // atomic-per-row scheme kernel_resource_usage.csv uses.
  static bool started = false;
  std::ofstream f(kFile, started ? std::ios::app : std::ios::trunc);
  if (!started) {
    f << "function,pass,region,slot,nodes,term_cause,winner,bfs_pct,"
         "orig_vgpr,orig_sgpr,fin_vgpr,fin_sgpr,"
         "orig_spill_area,fin_spill_area,"
         "orig_len,fin_len,improved,"
         "bfs_ms,bfs_steps,bfs_rate,dfs_ms,dfs_steps,dfs_rate\n";
    started = true;
  }
  for (const SearchOutcome &r : g_rows) {
    std::string line = r.function + "," + r.pass + "," +
                       std::to_string(r.region) + "," + r.slot + "," +
                       std::to_string(r.nodes) + "," + CauseStr(r.term_cause) +
                       "," + r.winner;
    AppendOpt(line, r.bfs_pct);
    AppendOpt(line, r.orig_vgpr);
    AppendOpt(line, r.orig_sgpr);
    AppendOpt(line, r.fin_vgpr);
    AppendOpt(line, r.fin_sgpr);
    AppendOpt(line, r.orig_spill_area);
    AppendOpt(line, r.fin_spill_area);
    AppendOpt(line, r.orig_len);
    AppendOpt(line, r.fin_len);
    line += ',';
    if (r.improved.has_value()) {
      line += *r.improved ? "1" : "0";
    }
    AppendOpt(line, r.bfs_ms);
    AppendOpt(line, r.bfs_steps);
    AppendRate(line, r.bfs_steps, r.bfs_ms);
    AppendOpt(line, r.dfs_ms);
    AppendOpt(line, r.dfs_steps);
    AppendRate(line, r.dfs_steps, r.dfs_ms);
    f << line << "\n";
  }
  g_rows.clear();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
