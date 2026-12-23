//===- OccupancySelection.cpp - Score a kernel's occupancy ----------------===//

#include "OccupancySelection.h"

#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {

OccupancyScorer MakeOccupancyScorer(OccupancySelectionMethod method) {
  OccupancyScorer scorer;
  switch (method) {
  case OccupancySelectionMethod::kLengthPerWave:
    // Pretend that waves sharing a SIMD never slow each other down. Running 5
    // waves of a 1000-cycle schedule together then takes 1000 cycles, which
    // is 200 cycles per wave. Fewer cycles per wave is better.
    //
    // Real waves compete for the hardware units, so this favors high
    // occupancy too much when a unit is close to fully busy.
    scorer.score = [](const KernelTiming &timing, int occupancy) {
      return timing.length / static_cast<float>(occupancy);
    };
    scorer.higher_is_better = false;
    return scorer;
  case OccupancySelectionMethod::kMva:
    report_fatal_error("occupancy_selection.method=mva is not implemented "
                       "yet. Use length_per_wave");
  case OccupancySelectionMethod::kBusiestUnitUtilization:
    report_fatal_error("occupancy_selection.method=busiest_unit_utilization "
                       "is not implemented yet. Use length_per_wave");
  }
  llvm_unreachable("unknown OccupancySelectionMethod");
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
