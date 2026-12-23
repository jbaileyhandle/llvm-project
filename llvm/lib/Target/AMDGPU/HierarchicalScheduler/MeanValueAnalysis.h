//===- MeanValueAnalysis.h - Queueing model of one CU ----------*- C++ -*-===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEANVALUEANALYSIS_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEANVALUEANALYSIS_H

#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

/// How one wave spends its time in one run of the kernel, not counting any
/// time it waits for other waves. Each name starts with the letter that mean
/// value analysis textbooks use for it.
///
/// All times are in scheduler cycles. One is 4 GPU clocks, the time a vector
/// ALU takes for a simple instruction such as v_add_f32. For example, a load
/// that keeps the vector memory unit busy for 4 GPU clocks counts as 1 cycle.
struct WaveServiceTimes {
  // The total time that the wave's instructions keep a unit busy. Each SIMD
  // has its own vector ALU. The other units are shared by the four SIMDs of a
  // compute unit, and have one entry each.
  float S_service_time_vector_alu = 0;
  std::vector<float> S_service_time_shared_units;

  // The time that the wave uses no unit. It is mostly spent waiting for
  // results.
  float Z_think_time = 0;
};

/// Predict the throughput of one compute unit, in waves finished per cycle,
/// when each of its four SIMDs runs `waves_per_simd` waves.
///
/// A wave that needs a busy unit waits in line for it. More waves keep the
/// units busier but also make the lines longer, so the throughput rises less
/// and less. It never exceeds what the busiest unit can serve.
///
/// This uses exact multi-class mean value analysis (MVA), from Reiser and
/// Lavenberg, "Mean-Value Analysis of Closed Multichain Queuing Networks",
/// JACM 1980. The waves of each SIMD form a class, because only they use that
/// SIMD's vector ALU. MVA treats a wave's visits to the units as random. It
/// knows how much time a wave needs from each unit, but not in what order.
float PredictThroughputWithMultiClassMva(
    const WaveServiceTimes &wave_service_times, int waves_per_simd);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_MEANVALUEANALYSIS_H
