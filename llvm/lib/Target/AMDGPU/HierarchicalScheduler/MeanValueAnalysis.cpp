//===- MeanValueAnalysis.cpp - Queueing model of one CU -------------------===//
//
// Each name starts with the letter that textbooks on multi-class mean value
// analysis use, followed by its meaning. A suffix says what it is for: one
// unit, one class of waves, or the total.
//
//   N_num_waves       waves in a class. The waves on one SIMD form a class.
//   S_service_time    how long one wave keeps a unit busy in one run of the
//                     kernel.
//   Z_think_time      how long a wave uses no unit in one run.
//   Q_queue_length    the average number of waves at a unit. This includes the
//                     wave being served, not just those waiting.
//   R_residence_time  how long one wave spends at a unit in one run, waiting
//                     and being served.
//   X_throughput      waves that finish per cycle.
//
// Units are numbered with the vector ALUs of SIMDs 0 to 3 first, then the units
// that the SIMDs share.
//
//===----------------------------------------------------------------------===//

#include "MeanValueAnalysis.h"

#include <array>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

namespace {

// A compute unit has four SIMDs. The waves on each one form a class.
constexpr int kNumSimdClasses = 4;

// Each SIMD has its own vector ALU.
constexpr int kNumVectorAlus = kNumSimdClasses;

// The number of waves in each class.
using Population = std::array<int, kNumSimdClasses>;

// Holds each unit's queue length for every population with 0 to
// max_waves_per_class waves in each class. All queue lengths start at 0.
class QueueLengthTable {
 public:
  QueueLengthTable(int max_waves_per_class, int num_units)
      : num_wave_counts_(max_waves_per_class + 1), num_units_(num_units) {
    // Each class can have 0, 1, ... or max_waves_per_class waves, which is
    // num_wave_counts_ choices. The classes are independent, so multiply the
    // choices of all of them. With up to 5 waves that is 6 * 6 * 6 * 6 = 1296
    // populations.
    int num_populations = 1;
    for (int simd_class = 0; simd_class < kNumSimdClasses; ++simd_class) {
      num_populations *= num_wave_counts_;
    }
    queue_lengths_.assign(num_populations * num_units_, 0.0f);
  }

  float &Q_queue_length(const Population &N_num_waves, int unit) {
    // Read the four wave counts as the digits of one number.
    int population_index = 0;
    for (const int N_num_waves_class : N_num_waves) {
      population_index =
          population_index * num_wave_counts_ + N_num_waves_class;
    }
    return queue_lengths_[population_index * num_units_ + unit];
  }

 private:
  int num_wave_counts_;
  int num_units_;
  std::vector<float> queue_lengths_;
};

inline bool IsVectorAlu(int unit) { return unit < kNumVectorAlus; }

// Position of a shared unit in WaveServiceTimes::S_service_time_shared_units.
inline int GetSharedUnitIndex(int unit) { return unit - kNumVectorAlus; }

// How long one wave of the class keeps the unit busy in one run.
float GetServiceTime(const WaveServiceTimes &wave_service_times, int unit,
                     int simd_class) {
  if (IsVectorAlu(unit)) {
    // A wave uses only its own SIMD's vector ALU.
    return unit == simd_class ? wave_service_times.S_service_time_vector_alu
                              : 0;
  }
  return wave_service_times
      .S_service_time_shared_units[GetSharedUnitIndex(unit)];
}

// Fills in the queue lengths for this population, and returns the compute
// unit's total throughput. The table must already hold the queue lengths of
// every population with one wave fewer.
float SolvePopulation(const WaveServiceTimes &wave_service_times,
                      const Population &N_num_waves, int num_units,
                      QueueLengthTable &table) {
  float X_throughput_total = 0;
  // For the current class.
  std::vector<float> R_residence_time_by_unit(num_units);

  for (int simd_class = 0; simd_class < kNumSimdClasses; ++simd_class) {
    if (N_num_waves[simd_class] == 0) {
      continue;
    }

    // The arrival theorem, the key to MVA: a wave that arrives at a unit finds,
    // on average, the queue that would be there if the wave itself didn't
    // exist. So look up the queue lengths for one wave fewer in this class.
    Population N_num_waves_minus_one = N_num_waves;
    --N_num_waves_minus_one[simd_class];

    // R = S * (1 + Q with one wave fewer), for each unit
    //
    // The arriving wave waits for the Q waves ahead of it to be served and then
    // takes its own turn, the 1.
    //
    // This counts a full S for the wave being served, even though it has
    // already had some of its service. MVA assumes that service times vary
    // randomly with an exponential distribution. Then the time already served
    // says nothing about the time left, which is still S on average, so the
    // formula is exact.
    //
    // Real instructions take a nearly fixed time. A wave being served then has
    // only about half of S left on average, so the formula can overestimate
    // the wait.
    float R_residence_time_total = 0;
    for (int unit = 0; unit < num_units; ++unit) {
      const float S_service_time =
          GetServiceTime(wave_service_times, unit, simd_class);
      const float Q_queue_length_on_arrival =
          table.Q_queue_length(N_num_waves_minus_one, unit);
      R_residence_time_by_unit[unit] =
          S_service_time * (1 + Q_queue_length_on_arrival);
      R_residence_time_total += R_residence_time_by_unit[unit];
    }

    // Residence time covers only the units, so add the think time to get the
    // length of one whole run of the kernel.
    const float time_per_run =
        R_residence_time_total + wave_service_times.Z_think_time;

    // X = N / (Z + sum of R over the units), for this class
    //
    // Each of the class's N waves finishes once per time_per_run cycles.
    const float X_throughput_class =
        static_cast<float>(N_num_waves[simd_class]) / time_per_run;
    X_throughput_total += X_throughput_class;

    // Q = sum of X * R over the classes, for each unit
    //
    // This is Little's law: the average number of waves at a unit is the rate
    // at which they arrive times how long each one stays.
    for (int unit = 0; unit < num_units; ++unit) {
      table.Q_queue_length(N_num_waves, unit) +=
          X_throughput_class * R_residence_time_by_unit[unit];
    }
  }
  return X_throughput_total;
}

}  // namespace

float PredictThroughputWithMultiClassMva(
    const WaveServiceTimes &wave_service_times, int waves_per_simd) {
  const int num_shared_units =
      static_cast<int>(wave_service_times.S_service_time_shared_units.size());
  const int num_units = kNumVectorAlus + num_shared_units;
  QueueLengthTable table(waves_per_simd, num_units);

  // Counting up in every class solves each population after those with one wave
  // fewer. It starts with no waves, where every queue is empty, and ends with
  // waves_per_simd waves in all four classes.
  float X_throughput_total = 0;
  Population N_num_waves;
  for (N_num_waves[0] = 0; N_num_waves[0] <= waves_per_simd; ++N_num_waves[0]) {
    for (N_num_waves[1] = 0; N_num_waves[1] <= waves_per_simd;
         ++N_num_waves[1]) {
      for (N_num_waves[2] = 0; N_num_waves[2] <= waves_per_simd;
           ++N_num_waves[2]) {
        for (N_num_waves[3] = 0; N_num_waves[3] <= waves_per_simd;
             ++N_num_waves[3]) {
          X_throughput_total = SolvePopulation(wave_service_times, N_num_waves,
                                               num_units, table);
        }
      }
    }
  }
  return X_throughput_total;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
