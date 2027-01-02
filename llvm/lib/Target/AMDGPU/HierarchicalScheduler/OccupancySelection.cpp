//===- OccupancySelection.cpp - Score a kernel's occupancy ----------------===//

#include "OccupancySelection.h"

#include <algorithm>
#include <cmath>

#include "MeanValueAnalysis.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/ADT/Twine.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/MC/MCSchedule.h"
#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {

namespace {

// Whether the timing model has measured service times.
bool HasMeasuredServiceTimes() {
  using TimingModel = MachineInstrSchedulerConfig::TimingModel;
  const TimingModel timing_model =
      MachineInstrSchedulerConfig::GetConfig().GetGlobalSettings().timing_model;
  return timing_model == TimingModel::kMeasured ||
         timing_model == TimingModel::kMeasuredHighFidelity;
}

// Stops the compile unless the timing model has measured service times. The
// other models give nearly every instruction a service time of 1, which says
// little about how busy a unit is.
void RequireMeasuredServiceTimes(StringRef method_name) {
  if (!HasMeasuredServiceTimes()) {
    report_fatal_error(Twine("occupancy_selection.method=") + method_name +
                       " needs measured service times. Set timing_model to "
                       "measured or measured_high_fidelity");
  }
}

// Estimates the fraction of time that the kernel's busiest hardware unit is
// busy when `occupancy` waves share a SIMD.
//
// The busiest unit is the one with the largest service time in the kernel. A
// lone wave keeps it busy for service_time / length of the time. Assume each
// wave does so independently of the others. The unit is then idle only when
// no wave is using it.
//
// For example, a wave that uses the unit for 200 of its 1000 cycles leaves it
// idle 0.8 of the time. With 5 waves it is idle 0.8^5 = 0.33 of the time, so
// it is busy 0.67 of the time.
//
// Every schedule of a kernel needs the same service time from the unit, so the
// busier it is, the sooner the kernel finishes.
float EstimateBusiestUnitUtilization(const KernelTiming &timing,
                                     int occupancy) {
  float busiest_service_time = 0;
  for (const float service_time : timing.service_time_by_unit) {
    busiest_service_time = std::max(busiest_service_time, service_time);
  }
  if (busiest_service_time == 0) {
    return 0;
  }

  // The fraction of its running time that one wave keeps the unit busy.
  //
  // A wave can hand a unit work faster than the unit finishes it, and the
  // schedule length doesn't include the time that work waits in line. So a long
  // run of loads can need more service time than the schedule's whole length.
  // The unit is then always busy, even with one wave, so stop at 1.
  const float busy_with_one_wave =
      std::min(1.0f, busiest_service_time / timing.length);
  const float idle_with_one_wave = 1 - busy_with_one_wave;

  // The unit is idle only when every wave leaves it idle at the same time. The
  // waves are assumed independent, so multiply the idle fraction by itself once
  // per wave.
  const float idle_with_all_waves =
      std::pow(idle_with_one_wave, static_cast<float>(occupancy));
  const float busy_with_all_waves = 1 - idle_with_all_waves;
  return busy_with_all_waves;
}

// Works out how long one wave uses each hardware unit in a run of the kernel,
// and how long it uses none. Works for the measured timing models only.
WaveServiceTimes ComputeWaveServiceTimes(const KernelTiming &timing,
                                         const MCSchedModel &sched_model) {
  // The measured timing models list a shared unit's service times in GPU
  // clocks, but the vector ALU's in cycles of 4 clocks. Convert the shared
  // units to cycles too. For example, a load that keeps vector memory busy for
  // 4 clocks is listed as 4 and becomes 1 cycle.
  constexpr float kClocksPerCycle = 4;

  WaveServiceTimes wave_service_times;
  float S_service_time_total = 0;
  const int num_units = static_cast<int>(timing.service_time_by_unit.size());
  for (int unit = 0; unit < num_units; ++unit) {
    const float service_time = timing.service_time_by_unit[unit];
    if (service_time == 0) {
      continue;
    }

    // Only the vector ALU is private to a SIMD. It is found by name because
    // its index differs between timing models.
    if (StringRef(sched_model.getProcResource(unit)->Name) == "HWVALU") {
      wave_service_times.S_service_time_vector_alu = service_time;
      S_service_time_total += wave_service_times.S_service_time_vector_alu;
    } else {
      const float S_service_time = service_time / kClocksPerCycle;
      wave_service_times.S_service_time_shared_units.push_back(S_service_time);
      S_service_time_total += S_service_time;
    }
  }

  // The units can work on a wave's instructions at the same time, so their
  // times can add up to more than the schedule's length.
  wave_service_times.Z_think_time =
      std::max(0.0f, timing.length - S_service_time_total);
  return wave_service_times;
}

}  // namespace

bool CanScoreWithTimingModel(OccupancySelectionMethod method) {
  return method == OccupancySelectionMethod::kLengthPerWave ||
         HasMeasuredServiceTimes();
}

OccupancyScorer MakeOccupancyScorer(OccupancySelectionMethod method,
                                    const MCSchedModel &sched_model) {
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
    RequireMeasuredServiceTimes("mva");
    scorer.score = [&sched_model](const KernelTiming &timing, int occupancy) {
      return PredictThroughputWithMultiClassMva(
          ComputeWaveServiceTimes(timing, sched_model), occupancy);
    };
    scorer.higher_is_better = true;
    return scorer;
  case OccupancySelectionMethod::kBusiestUnitUtilization:
    RequireMeasuredServiceTimes("busiest_unit_utilization");
    scorer.score = EstimateBusiestUnitUtilization;
    scorer.higher_is_better = true;
    return scorer;
  }
  llvm_unreachable("unknown OccupancySelectionMethod");
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
