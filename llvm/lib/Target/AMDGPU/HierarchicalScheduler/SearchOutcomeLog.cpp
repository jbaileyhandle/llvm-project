//===- SearchOutcomeLog.cpp - Per-search outcome CSV ---------------------===//
//
// Implementation. See SearchOutcomeLog.h for the contract.
//
//===----------------------------------------------------------------------===//

#include "SearchOutcomeLog.h"

#include "AppendToCsv.h"
#include "HierarchicalConfig.h"
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

namespace {

constexpr const char *kFile = "search_outcomes.csv";

constexpr const char *kColumnNames =
    "function,pass,region,slot,nodes,term_cause,winner,bfs_pct,"
    "orig_vgpr,orig_sgpr,fin_vgpr,fin_sgpr,"
    "orig_spill_area,fin_spill_area,"
    "orig_len,fin_len,improved,"
    "bfs_ms,bfs_steps,bfs_rate,dfs_ms,dfs_steps,dfs_rate\n";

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
  std::string rows;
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
    rows += line + "\n";
  }
  AppendToCsv(kFile, kColumnNames, rows);
  g_rows.clear();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
