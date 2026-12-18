//===- TierPressure.cpp - Register pressure by memory tier ----------------===//

#include "TierPressure.h"

#include <algorithm>
#include <optional>
#include <vector>

#include "GCNRegPressure.h"
#include "GCNRegisterTracker.h"
#include "GCNSubtarget.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// ScheduleTiers lists the nodes in each tier. During replay we need the
// reverse lookup, including whether a node has no assigned tier.
std::vector<std::optional<int>> BuildTierByGraphLocalId(
    const ScheduleGraph &graph, const ScheduleTiers &tiers) {
  std::vector<std::optional<int>> tier_by_id(graph.GetNumGraphLocalIds());
  for (int tier = 0; tier < tiers.GetNumTiersIncludingEmpty(); ++tier) {
    for (int id : tiers.graph_local_ids_by_tier[tier]) {
      if (id < 0 || id >= graph.GetNumGraphLocalIds()) {
        report_fatal_error("ComputeTierPressures: invalid graph-local ID");
      }
      if (tier_by_id[id].has_value()) {
        report_fatal_error("ComputeTierPressures: duplicate node in tiers");
      }
      tier_by_id[id] = tier;
    }
  }
  return tier_by_id;
}

// Keep measuring after the first violation. A later instruction can raise
// the peak and increase the number of registers we need to free.
void RecordPressure(TierRegisterPressure &pressure, const ScheduleNode &node,
                    int register_count) {
  pressure.peak_register_count =
      std::max(pressure.peak_register_count, register_count);
  if (register_count > pressure.budget && !pressure.first_violation) {
    pressure.first_violation = &node;
  }
}

}  // namespace

ScheduleTierPressures ComputeTierPressures(
    const ScheduleConstructor &schedule, const ScheduleTiers &tiers,
    int target_occupancy) {
  if (tiers.GetNumTiers() == 0) {
    return {};
  }
  if (target_occupancy <= 0) {
    report_fatal_error("ComputeTierPressures: occupancy must be positive");
  }

  const ScheduleGraph &graph = schedule.GetGraph();
  const GCNSubtarget &subtarget = graph.GetSubtarget();
  const bool unified_vgpr_file = subtarget.hasGFX90AInsts();
  const auto tier_by_id = BuildTierByGraphLocalId(graph, tiers);
  TierPressure initial;
  initial.vgpr.budget = static_cast<int>(
      GCNRegisterTracker::GetBufferedMaxVGPRs(subtarget, target_occupancy));
  initial.sgpr.budget = static_cast<int>(
      GCNRegisterTracker::GetBufferedMaxSGPRs(subtarget, target_occupancy));

  // Preserve tier numbers even if the assignment skips a tier.
  ScheduleTierPressures pressures;
  pressures.by_tier.resize(tiers.GetNumTiersIncludingEmpty(), initial);
  GCNRegisterTracker tracker(graph);
  int current_tier = 0;
  int scheduled_units = 0;
  for (const ScheduleNode *node : schedule.GetScheduleOrder()) {
    if (node->IsSubgraphProxy()) {
      continue;
    }
    ++scheduled_units;

    // Charge the entry node and leading untiered instructions to tier 0.
    // Switch tiers before measuring the first node assigned to a later tier.
    const std::optional<int> tier = tier_by_id[node->GetGraphLocalId()];
    if (tier.has_value()) {
      if (*tier < current_tier) {
        report_fatal_error(
            "ComputeTierPressures: schedule violates tier order");
      }
      current_tier = *tier;
    }

    // Keep the tracker across tier boundaries so live values carry over.
    // Schedule returns the pressure before dying inputs are released.
    const GCNRegPressure peak = tracker.Schedule(node);
    TierPressure &pressure = pressures.by_tier[current_tier];
    RecordPressure(pressure.vgpr, *node,
                   static_cast<int>(peak.getVGPRNum(unified_vgpr_file)));
    RecordPressure(pressure.sgpr, *node, static_cast<int>(peak.getSGPRNum()));
  }
  if (scheduled_units != graph.NumSchedulingUnits()) {
    report_fatal_error("ComputeTierPressures: incomplete region schedule");
  }
  return pressures;
}

std::optional<int> ScheduleTierPressures::FindFirstViolatingTier() const {
  for (int tier = 0; tier < static_cast<int>(by_tier.size()); ++tier) {
    if (by_tier[tier].ExceedsBudget()) {
      return tier;
    }
  }
  return std::nullopt;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
