//===- TierPressure.cpp - Register pressure by memory tier ----------------===//

#include "TierPressure.h"

#include <algorithm>
#include <optional>
#include <vector>

#include "GCNRegPressure.h"
#include "GCNRegisterTracker.h"
#include "RegisterOccupancyModel.h"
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
  for (int tier = 0; tier < tiers.GetNumTiers(); ++tier) {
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
                    int register_count, int excess) {
  pressure.peak_register_count =
      std::max(pressure.peak_register_count, register_count);
  pressure.peak_excess = std::max(pressure.peak_excess, excess);

  if (excess > 0 && !pressure.first_violation) {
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
  const auto tier_by_id = BuildTierByGraphLocalId(graph, tiers);
  const RegisterOccupancyModel &model = graph.GetRegisterOccupancyModel();

  ScheduleTierPressures pressures;
  pressures.by_tier.resize(tiers.GetNumTiers());

  // The first violation can occur in a tier containing only users of
  // earlier loads. Remember which tier the last selected load came from.
  std::optional<ScheduleTierPressures::LoadAndTier> last_load;
  bool saw_violation = false;

  // Replay the schedule once to measure each tier's peak pressure and
  // identify the last selected load at the first budget violation.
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
    const int id = node->GetGraphLocalId();
    const std::optional<int> tier = tier_by_id[id];
    if (tier.has_value()) {
      const bool is_selected_load =
          !tiers.roles_by_graph_local_id.empty() &&
          tiers.roles_by_graph_local_id[id].is_selected_load;

      // Every tier edge policy keeps the selected loads in tier order. With
      // kOrderedLoads, another instruction can issue after we reach a later
      // tier, so never go back to an earlier one.
      if (is_selected_load && *tier < current_tier) {
        report_fatal_error(
            "ComputeTierPressures: selected loads violate tier order");
      }
      current_tier = std::max(current_tier, *tier);

      // Record each selected load before measuring pressure because the
      // load itself may be the first instruction to exceed the budget.
      if (is_selected_load) {
        last_load = ScheduleTierPressures::LoadAndTier{node, *tier};
      }
    }

    // Keep the tracker across tier boundaries so live values carry over.
    // Schedule returns the pressure before dying inputs are released.
    const GCNRegPressure peak = tracker.Schedule(node);
    const RegisterUsage usage = model.EvaluatePressure(peak, target_occupancy);

    TierPressure &pressure = pressures.by_tier[current_tier];
    RecordPressure(pressure.vgpr, *node, usage.vgpr_count, usage.vgpr_excess);
    RecordPressure(pressure.sgpr, *node, usage.sgpr_count, usage.sgpr_excess);
    pressure.lowest_continuous_score = std::min(
        pressure.lowest_continuous_score, model.GetContinuousScore(peak));

    // Live-ins can exceed the budget before any load issues. In that case
    // the first violation has no associated load, even if later ones do.
    if (!saw_violation && usage.ExceedsBudget()) {
      pressures.last_load_at_first_violation = last_load;
      saw_violation = true;
    }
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
