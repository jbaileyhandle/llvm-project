//===-- SIScheduleJbaileCustomGfx906.td - jbaile custom gfx906 models ---===//
// Runtime-swappable alternate gfx906 sched models, selected via misched.txt's
// `timing_model=<name>` option (see AMDGPUSubtarget). Each model is bound to a
// synthetic processor in GCNProcessors.td so TableGen emits it; end users still
// compile with -mcpu=gfx906.
//
// All models share one recipe (JbaileGfx906ModelBody): the gfx906 baseline
// (SIQuarterSpeedModel) with the global-memory latency and the VALU issue
// cycles and latencies left as blanks to fill in. Each model just fills those
// blanks -- so every model is an exact copy of the baseline except the values
// it overrides, with no duplicated tables.
//
// Issue cycles: how many cycles an instruction holds the VALU
// (ResourceCycles on HWVALU), so how long before the wave can issue its next
// VALU instruction. One cycle is one full-rate VALU instruction, 4 GPU clocks.
// The in-tree model holds the VALU for 1 cycle for every instruction.
//
// Latency: how many cycles after an instruction issues a later instruction can
// read its result.

// The gfx906 baseline recipe. The blanks: global-memory (VMEM) latency, the
// issue cycles of each multi-cycle VALU class (defaulting to 1, the in-tree
// value), and the latency of each VALU class whose measured latency differs
// from the in-tree one (defaulting to the in-tree value). SICommonWriteRes
// supplies the common writes (VMEM = VMEMLatency, the WriteTrans32 and
// WriteQuarterRate32 issue cycles, the WriteFloatCvt latency); the rest is
// SIQuarterSpeedModel's VALU/InstRW specifics verbatim, plus the blanks.
multiclass JbaileGfx906ModelBody<int VMEMLatency,
                                 int Trans32IssueCycles = 1,
                                 int Bit64IssueCycles = 1,
                                 int IntMulIssueCycles = 1,
                                 int DoubleIssueCycles = 1,
                                 int DoubleAddIssueCycles = 1,
                                 int DoubleCvtIssueCycles = 1,
                                 int Trans64IssueCycles = 1,
                                 int QuarterRate32IssueCycles = 1,
                                 int FloatCvtLatency = 4,
                                 int IntMulLatency = 4,
                                 int FloatFMALatency = 16,
                                 int DoubleLatency = 16,
                                 int DoubleAddLatency = 8,
                                 int DoubleCvtLatency = 4,
                                 int Trans64Latency = 16> {
  defm : SICommonWriteRes<VMEMLatency, Trans32IssueCycles,
                          QuarterRate32IssueCycles, FloatCvtLatency>;

  let RetireOOO = 1 in {
  let ResourceCycles = [Bit64IssueCycles] in
  def : HWVALUWriteRes<Write64Bit,       2>;
  let ResourceCycles = [IntMulIssueCycles] in
  def : HWVALUWriteRes<WriteIntMul,      IntMulLatency>;
  def : HWVALUWriteRes<WriteFloatFMA,    FloatFMALatency>;
  let ResourceCycles = [DoubleIssueCycles] in
  def : HWVALUWriteRes<WriteDouble,      DoubleLatency>;
  let ResourceCycles = [DoubleAddIssueCycles] in
  def : HWVALUWriteRes<WriteDoubleAdd,   DoubleAddLatency>;
  let ResourceCycles = [DoubleCvtIssueCycles] in
  def : HWVALUWriteRes<WriteDoubleCvt,   DoubleCvtLatency>;
  let ResourceCycles = [Trans64IssueCycles] in
  def : HWVALUWriteRes<WriteTrans64,     Trans64Latency>;
  }

  def : InstRW<[WriteCopy], (instrs COPY)>;
  def : InstRW<[WriteCopy], (instrs PRED_COPY)>;
  def : InstRW<[Write64Bit, MIReadVGPR], (instregex "^V_ACCVGPR_WRITE_B32_e64$")>;
  def : InstRW<[Write2PassMAI,  MIMFMARead], (instregex "^V_MFMA_..._4X4X")>;
  def : InstRW<[Write8PassMAI,  MIMFMARead], (instregex "^V_MFMA_..._16X16X")>;
  def : InstRW<[Write16PassMAI, MIMFMARead], (instregex "^V_MFMA_..._32X32X")>;
}

// `timing_model=custom`: passthrough -- byte-identical to the in-tree gfx906
// model (VMEM = 80). Kept as an A/B control for the swap mechanism.
def SIGfx906JbaileCustomModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileCustomModel in {
  defm : JbaileGfx906ModelBody<80>;
}

// `timing_model=fast_memory`: baseline with global-memory latency lowered to LDS
// access latency (5). Everything else identical to the baseline.
def SIGfx906JbaileFastMemModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileFastMemModel in {
  defm : JbaileGfx906ModelBody<5>;
}

// `timing_model=measured_issue_cycles`: baseline with each VALU class's issue
// cycles and latency set from measurements on the Radeon VII. MI50/MI60 are
// also gfx906 but run FP64 at half rate, so these numbers are for the Radeon
// VII.
//
// How they were measured: valu_latency.cu in the gfx906_op_timing repo (raw
// output in valu_latency_results.txt there).
// - Each case is one kernel launched as one group of 64 threads: one wave,
//   alone on its SIMD. The kernel reads the shader clock (s_memtime) before
//   and after a loop of updates with the instruction under test (e.g.
//   x = fma(x, b, c)); the smallest of 5 launches is kept.
// - Issue cycles: each thread keeps 8 independent values. The 8 updates of a
//   step don't wait on each other, so the time per instruction is how long
//   each one holds the VALU.
// - Latency: each thread keeps 1 value, so each update waits on the one
//   before. The time per instruction is the later of the VALU coming free and
//   the result being ready.
// - Each case runs with 4 loop sizes (16 to 128 instructions per loop trip),
//   and a straight-line fit of the time per instruction against
//   1 / (instructions per trip) removes the cost of the loop's own
//   instructions (27 to 64 clocks per trip). Each loop was checked in the
//   assembly.
// - Every case came out within 0.3 clocks of 4, 8, 16 or 32 clocks (1, 2, 4
//   or 8 cycles), and in every class the latency equals the issue cycles: a
//   dependent instruction never waits longer than the VALU is busy. Chains
//   that alternate between classes (e.g. v_rcp_f64 -> v_fma_f64) take the
//   sum of their issue cycles, so one latency per class holds whichever
//   class reads the result.
//
// Class, cycles (issue cycles = latency), and the instructions measured
// (clocks per instruction, independent / dependent):
//   Write32Bit          1  v_add_f32, v_mul_f32, v_add_u32 4.0 / 4.1 (the
//                          in-tree values, so not overridden)
//   WriteFloatFMA       1  v_div_fmas_f32, v_div_scale_f32 4.0 / 4.2
//   WriteFloatCvt       1  f32 <-> i32 and f32 <-> f16 conversions 4.0 / 4.0
//   WriteTrans32        4  v_rcp_f32, v_exp_f32, v_sin_f32 16.0 / 16.0
//   WriteQuarterRate32  4  v_qsad_pk_u16_u8 16.0 / 16.2
//   Write64Bit          2  v_lshlrev_b64 8.0 / 8.2 (v_swap_b32 below)
//   WriteIntMul         2  v_mul_lo_u32, v_mul_hi_u32 8.0 / 8.2,
//                          v_mad_u64_u32 8.3 / 8.2
//   WriteDouble         4  v_div_fmas_f64, v_div_scale_f64 16.0 / 16.2,
//                          v_trig_preop_f64 16.0 / 16.1
//   WriteDoubleAdd      4  v_fma_f64, v_add_f64, v_mul_f64, v_div_fixup_f64
//                          16.0 / 16.2 (half-rate members below)
//   WriteDoubleCvt      2  f64 <-> f32 and f64 <-> i32 conversions 8.0 / 8.0
//   WriteTrans64        8  v_rcp_f64, v_rsq_f64, v_sqrt_f64 32.0 / 32.0
// v_fma_f32 (Write32Bit) takes 5 clocks when one source is an SGPR and 4 when
// all three are VGPRs: a quarter cycle, below this model's resolution.
// Not measured, but take their class's values:
//   WriteTrans32        the f16 transcendentals, and the other f32 ones:
//                       v_cos, v_log, v_rsq, v_sqrt, v_rcp_iflag and the
//                       clamp/legacy variants.
//   WriteFloatCvt       the class's other 32-bit and 16-bit conversions.
//   WriteQuarterRate32  v_mqsad_u32_u8.
//   Write64Bit          the other 64-bit shifts, the 64-bit integer compares,
//                       the f64 v_cmpx compares, V_MOV_B64_PSEUDO (2
//                       v_mov_b32, so 2 is right), and VGPR COPYs wider than
//                       32 bits (WriteCopy; 2 is right for 64 bits, low for
//                       wider copies).
//   WriteIntMul         v_mad_i64_i32, v_mul_lo_i32, v_mul_hi_i32.
//   WriteDoubleAdd      the f64 compares (v_cmp_*_f64, v_cmp_class_f64): 4.
// Not measured at all: how soon a scalar or memory instruction can read a
// VALU result. Those readers get the same latency as VALU readers.
def SIGfx906JbaileMeasuredIssueModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileMeasuredIssueModel in {
  defm : JbaileGfx906ModelBody</*VMEMLatency=*/80,
                               /*Trans32IssueCycles=*/4,
                               /*Bit64IssueCycles=*/2,
                               /*IntMulIssueCycles=*/2,
                               /*DoubleIssueCycles=*/4,
                               /*DoubleAddIssueCycles=*/4,
                               /*DoubleCvtIssueCycles=*/2,
                               /*Trans64IssueCycles=*/8,
                               /*QuarterRate32IssueCycles=*/4,
                               /*FloatCvtLatency=*/1,
                               /*IntMulLatency=*/2,
                               /*FloatFMALatency=*/1,
                               /*DoubleLatency=*/4,
                               /*DoubleAddLatency=*/4,
                               /*DoubleCvtLatency=*/2,
                               /*Trans64Latency=*/8>;

  // WriteDoubleAdd mixes speeds: these members measured at half rate (2
  // cycles, issue and latency), not quarter rate: v_fract_f64,
  // v_frexp_mant_f64 8.0 / 8.0, v_ldexp_f64 8.0 / 8.2, v_max_f64 + v_min_f64
  // 8.0 / 8.1, v_floor_f64 / v_trunc_f64 / v_ceil_f64 / v_rndne_f64 8.0 / 8.0
  // (v_frexp_exp_i32_f64 not measured; assumed like v_frexp_mant_f64).
  def JbaileWriteDoubleAddHalfRate : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteDoubleAddHalfRate],
               (instregex "^V_(FRACT|LDEXP|FREXP_MANT|FREXP_EXP_I32|MIN|MAX|FLOOR|TRUNC|CEIL|RNDNE)_F64_")>;

  // v_swap_b32 writes two registers, so its SchedRW lists Write64Bit twice,
  // and TableGen adds up the two writes' VALU cycles (2 x Bit64IssueCycles =
  // 4). It measured 8.0 / 8.0 clocks: 2 cycles in all. Each write here holds
  // the VALU for 1 cycle, so the sum is 2. Latency stays Write64Bit's 2.
  def JbaileWriteSwapHalf : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let RetireOOO = 1;
  }
  // instregex, not instrs: this file is included before the instruction
  // definitions, so they can't be named directly here.
  def : InstRW<[JbaileWriteSwapHalf, JbaileWriteSwapHalf],
               (instregex "^V_SWAP_B32$")>;

  // S_MOV_B64_IMM_PSEUDO is a scalar move (it expands to s_mov_b64 or two
  // s_mov_b32), but its SchedRW adds Write64Bit, which would hold the VALU for
  // Bit64IssueCycles. It holds only the SALU here.
  def : InstRW<[WriteSALU], (instregex "^S_MOV_B64_IMM_PSEUDO$")>;
}
