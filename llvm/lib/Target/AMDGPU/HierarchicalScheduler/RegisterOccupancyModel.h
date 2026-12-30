//===- RegisterOccupancyModel.h - Register limits and occupancy -*- C++ -*-===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTEROCCUPANCYMODEL_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTEROCCUPANCYMODEL_H

namespace llvm {

struct GCNRegPressure;
class GCNSubtarget;
class MachineFunction;

namespace hierarchical_scheduler {

struct RegisterBufferConfig;

/// The most registers an order may have live at once.
struct RegisterLimits {
  int max_vgprs;
  int max_sgprs;
};

/// Register counts at one point in a schedule and how far each count
/// exceeds its budget for the target occupancy. The configured buffers
/// reduce the budgets. They do not increase the measured counts.
struct RegisterUsage {
  int vgpr_count = 0;
  int sgpr_count = 0;

  /// Each excess is zero when the corresponding count fits its budget.
  int vgpr_excess = 0;
  int sgpr_excess = 0;

  bool ExceedsBudget() const { return vgpr_excess > 0 || sgpr_excess > 0; }
};

/// Estimates how many waves can reside on one SIMD at a given register
/// pressure. The scheduler also uses the model in reverse to find the
/// VGPR and SGPR budgets for a target occupancy.
///
/// Pass the register counts exactly as the pressure tracker measured them.
/// The model leaves room for the allocator, which may need adjacent
/// registers for a single value. For example, on gfx906 the hardware
/// limit at four waves is 64 VGPRs per wave. A buffer of three reduces
/// the budget to 61. Conversely, a measured pressure of 61 counts as
/// 64 when computing occupancy.
///
/// Both accessors return a shared, immutable model for a given subtarget
/// and pair of register buffers.
class RegisterOccupancyModel {
public:
  /// Uses the scheduler's registers.vgpr_buffer and registers.sgpr_buffer
  /// settings from misched.txt.
  static const RegisterOccupancyModel &GetConfigured(const GCNSubtarget &st);

  /// Uses explicit buffer values so a test can evaluate the same pressure
  /// with different reservations in one compiler invocation. The model
  /// copies the values from `buffers`.
  static const RegisterOccupancyModel &Get(const GCNSubtarget &st,
                                           const RegisterBufferConfig &buffers);

  /// Returns the per-wave budget for `occupancy` waves per SIMD. If the
  /// buffer consumes the entire hardware allowance, the budget is zero.
  int GetMaxVGPRs(int occupancy) const;
  int GetMaxSGPRs(int occupancy) const;

  /// Returns the most registers each wave may have allocated if `occupancy`
  /// waves are to fit on a SIMD. Compare these with registers that were
  /// allocated, or predicted to be (see AllocationSimulator), not with
  /// registers that are live.
  ///
  /// Unlike GetMaxVGPRs and GetMaxSGPRs, these don't subtract the buffers.
  /// The buffers leave room for what the allocator needs beyond the live
  /// registers, and an allocated count already includes that.
  ///
  /// The SGPR limit is for a wave's total: the SGPRs the allocator hands out
  /// plus the few that LLVM adds for special registers such as VCC. For
  /// example, 80 SGPRs fit at eight waves on gfx906 with the trap handler. If
  /// LLVM adds 4, the allocator can hand out 76.
  int GetMaxAllocatedVGPRs(int occupancy) const;
  int GetMaxAllocatedSGPRs(int occupancy) const;

  /// Compares the measured pressure with the per-wave register budgets
  /// for `occupancy_target` waves per SIMD. The VGPR count includes
  /// accumulator registers according to the subtarget's allocation rules.
  RegisterUsage EvaluatePressure(const GCNRegPressure &pressure,
                                 int occupancy_target) const;

  /// Returns the smaller of the wave counts supported by VGPRs and SGPRs.
  /// Use this to compare schedules on register pressure alone.
  int GetRegisterOnlyOccupancy(const GCNRegPressure &pressure) const;

  /// Returns how many waves fit on a SIMD if each has this many registers
  /// allocated. Pass registers that were allocated, or predicted to be (see
  /// AllocationSimulator), not registers that are live.
  ///
  /// Unlike the functions that take a pressure, this doesn't add the buffers.
  /// The buffers leave room for what the allocator needs beyond the live
  /// registers, and an allocated count already includes that.
  ///
  /// `sgprs` is a wave's total: the SGPRs the allocator hands out plus the few
  /// that LLVM adds for special registers such as VCC.
  ///
  /// For example, on gfx906 31 VGPRs allow eight waves and 32 SGPRs allow ten,
  /// so eight waves fit.
  int GetAllocatedOccupancy(int vgprs, int sgprs) const;

  /// Returns the occupancy this region allows when choosing a target for
  /// the kernel. The function's LDS use and maximum waves per SIMD can
  /// each lower the occupancy that registers alone would allow.
  ///
  /// The caller checks the launch minimum separately. If the registers
  /// can support only three waves and the kernel requires at least four,
  /// this returns three so the scheduler can detect the shortfall.
  int GetAllFactorsOccupancy(const MachineFunction &mf,
                             const GCNRegPressure &pressure) const;

  /// Predicts whether the schedule would need to spill registers to run
  /// `launch_floor` waves per SIMD, the minimum the kernel must support.
  /// Use the per-file checks to identify which pressure to reduce.
  ///
  /// For example, suppose a kernel on gfx906 requires at least four
  /// waves per SIMD. With no buffer, each wave can use up to 64 VGPRs.
  /// At a peak of 65 VGPRs, both IsVGPRInSpillRegime and IsInSpillRegime
  /// return true even if all the SGPRs fit.
  bool IsVGPRInSpillRegime(const GCNRegPressure &pressure,
                           int launch_floor) const;
  bool IsSGPRInSpillRegime(const GCNRegPressure &pressure,
                           int launch_floor) const;
  bool IsInSpillRegime(const GCNRegPressure &pressure, int launch_floor) const;

  static constexpr int kOccScoreMultiplier = 1000;

  /// Scores register occupancy on a continuous scale so the scheduler
  /// can reward pressure reductions even before another wave fits.
  /// Higher scores are better.
  ///
  /// Each register file scores 1000 points per wave, plus a fraction of
  /// 1000 proportional to progress toward its next occupancy threshold.
  /// The schedule gets the lower of the VGPR and SGPR scores because
  /// another wave needs room in both files.
  /// A file over its hardware limit instead scores -1 per excess register.
  ///
  /// On gfx906, eight waves fit at 32 VGPRs and nine fit at 28. Reducing
  /// the total from 32 to 30 saves two of the four VGPRs needed to fit
  /// the ninth wave. The VGPR score rises from 8000 to 8500. If the SGPR
  /// score is 7500, the schedule still scores 7500 in both cases.
  int GetContinuousScore(const GCNRegPressure &pressure) const;

private:
  // The score for a given total register count depends only on the
  // subtarget. Models with different buffers share these lookup tables.
  struct ScoreTables;
  RegisterOccupancyModel(const GCNSubtarget &st,
                         const RegisterBufferConfig &buffers,
                         const ScoreTables &tables);

  const GCNSubtarget &st_;
  const ScoreTables &tables_;
  const int vgpr_buffer_;
  const int sgpr_buffer_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTEROCCUPANCYMODEL_H
