//===- ScheduleTiming.cpp - Cycle counts for one schedule -----------------===//

#include "ScheduleTiming.h"

#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/ADT/ArrayRef.h"
#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {

ScheduleTiming ComputeScheduleTiming(const ScheduleConstructor &schedule) {
  ScheduleTiming timing;

  // ComputeCriticalPaths already summed the service times for each unit.
  const ScheduleGraph &graph = schedule.GetGraph();
  if (!graph.HasCriticalPaths()) {
    report_fatal_error("ComputeScheduleTiming: missing graph timing data");
  }
  timing.service_time_by_unit = graph.GetTotalIssueCyclesByUnit().vec();

  // The length tracker advances once per scheduling unit, including entry
  // and exit. Take back the cycles of those with no hardware unit. Subgraph
  // proxies consume no cycles.
  timing.length = schedule.GetScheduleLength();
  for (const ScheduleNode *node : schedule.GetScheduleOrder()) {
    if (!node->IsSubgraphProxy() && node->GetUnitIssueCycles().empty()) {
      timing.length -= node->GetCyclesUntilNextIssue();
    }
  }

  return timing;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
