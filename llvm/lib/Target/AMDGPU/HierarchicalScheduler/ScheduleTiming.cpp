//===- ScheduleTiming.cpp - Cycle counts for one schedule -----------------===//

#include "ScheduleTiming.h"

#include <cstddef>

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

KernelTiming ComputeKernelTiming(ArrayRef<ScheduleTiming> region_timings,
                                 ArrayRef<float> region_frequencies) {
  if (region_timings.size() != region_frequencies.size()) {
    report_fatal_error("ComputeKernelTiming: need one frequency per region");
  }

  KernelTiming kernel;
  for (size_t i = 0; i < region_timings.size(); ++i) {
    const ScheduleTiming &region = region_timings[i];
    const float frequency = region_frequencies[i];

    kernel.length += frequency * region.length;

    // Regions can cover different numbers of units. Grow the totals to fit
    // the largest.
    const size_t num_units = region.service_time_by_unit.size();
    if (kernel.service_time_by_unit.size() < num_units) {
      kernel.service_time_by_unit.resize(num_units, 0);
    }
    for (size_t unit = 0; unit < num_units; ++unit) {
      kernel.service_time_by_unit[unit] +=
          frequency * region.service_time_by_unit[unit];
    }
  }
  return kernel;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
