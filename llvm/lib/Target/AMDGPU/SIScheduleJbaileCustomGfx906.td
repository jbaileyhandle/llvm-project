//===-- SIScheduleJbaileCustomGfx906.td - jbaile custom gfx906 models ---===//
// Runtime-swappable alternate gfx906 sched models, selected via misched.txt's
// `timing_model=<name>` option (see AMDGPUSubtarget). Each model is bound to a
// synthetic processor in GCNProcessors.td so TableGen emits it; end users still
// compile with -mcpu=gfx906.
//
// All models share one recipe (JbaileGfx906ModelBody): the gfx906 baseline
// (SIQuarterSpeedModel) with the global-memory latency and the VALU issue
// cycles left as blanks to fill in. Each model just fills those blanks -- so
// every model is an exact copy of the baseline except the values it overrides,
// with no duplicated tables.
//
// Issue cycles: how many cycles an instruction holds the VALU
// (ResourceCycles on HWVALU), so how long before the wave can issue its next
// VALU instruction. One cycle is one full-rate VALU instruction, 4 GPU clocks.
// The in-tree model holds the VALU for 1 cycle for every instruction.

// WriteDoubleAdd's latency, shared by the class and by the measured model's
// half-rate WriteDoubleAdd members, so the two can't drift apart.
defvar JbaileGfx906DoubleAddLatency = 8;

// The gfx906 baseline recipe, with global-memory (VMEM) latency and the issue
// cycles of each multi-cycle VALU class as the blanks. The issue cycles
// default to 1, the in-tree value. SICommonWriteRes supplies the common writes
// (VMEM = VMEMLatency, WriteTrans32 issue cycles = Trans32IssueCycles); the
// rest is SIQuarterSpeedModel's VALU/InstRW specifics verbatim, plus the issue
// cycles.
multiclass JbaileGfx906ModelBody<int VMEMLatency,
                                 int Trans32IssueCycles = 1,
                                 int Bit64IssueCycles = 1,
                                 int IntMulIssueCycles = 1,
                                 int DoubleIssueCycles = 1,
                                 int DoubleAddIssueCycles = 1,
                                 int DoubleCvtIssueCycles = 1,
                                 int Trans64IssueCycles = 1> {
  defm : SICommonWriteRes<VMEMLatency, Trans32IssueCycles>;

  let RetireOOO = 1 in {
  let ResourceCycles = [Bit64IssueCycles] in
  def : HWVALUWriteRes<Write64Bit,       2>;
  let ResourceCycles = [IntMulIssueCycles] in
  def : HWVALUWriteRes<WriteIntMul,      4>;
  def : HWVALUWriteRes<WriteFloatFMA,    16>;
  let ResourceCycles = [DoubleIssueCycles] in
  def : HWVALUWriteRes<WriteDouble,      16>;
  let ResourceCycles = [DoubleAddIssueCycles] in
  def : HWVALUWriteRes<WriteDoubleAdd,    JbaileGfx906DoubleAddLatency>;
  let ResourceCycles = [DoubleCvtIssueCycles] in
  def : HWVALUWriteRes<WriteDoubleCvt,    4>;
  let ResourceCycles = [Trans64IssueCycles] in
  def : HWVALUWriteRes<WriteTrans64,     16>;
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

// `timing_model=measured_issue_cycles`: baseline with each multi-cycle VALU
// class holding the VALU for its measured issue cycles. Latencies are the
// baseline's (see "Latencies" below).
//
// How the cycles were measured: the fp64_rate.cu microbenchmark, in the
// reorder_test_cases sandbox repo under
// investigations/2026_12_07_memory_tier_schedules/fp64_rate (raw output in
// fp64_rate_results.txt there), run on the Radeon VII. MI50/MI60 are also
// gfx906 but run FP64 at half rate, so these numbers are for the Radeon VII.
// - Each case is one kernel launched as one group of 64 threads: one wave,
//   alone on its SIMD.
// - Each thread keeps 8 independent values and updates each one 4096 times
//   with the instruction under test (e.g. x = fma(x, b, c)). The 8 updates
//   of a step don't wait on each other, so the time per instruction is how
//   long each one holds the VALU before the next can issue.
// - The kernel reads the shader clock (s_memtime) before and after the loop.
//   Clocks / (4096 x 8) is clocks per instruction; the smallest of 5 launches
//   is kept.
// - Each loop was checked in the assembly: 32 copies of the instruction under
//   test plus 3 scalar loop instructions. Where the compiler folded or
//   replaced the updates, inline asm keeps them as written.
// - A full-rate v_add_f32 measures 5.2 clocks: 4 (64 lanes on a 16-lane SIMD)
//   plus about 1 of loop overhead. Every case landed near 4, 8, 16 or 32
//   clocks plus that overhead, so cycles = clocks / 4, rounded down.
//
// Latencies: the same microbenchmark with 1 value per thread (each update
// waits on the previous one) gives a dependent-instruction time, but it is
// not used: its loop overhead is 3 scalar instructions per 4 updates, too
// large next to the differences being measured, so latency needs its own
// measurement before it changes.
//
// Class, cycles, and the instructions measured (clocks per instruction):
//   WriteTrans32    4  v_rcp_f32 17.0, v_exp_f32 16.9, v_sin_f32 17.0
//   Write64Bit      2  v_lshlrev_b64 9.1 (v_swap_b32 below)
//   WriteIntMul     2  v_mul_lo_u32 9.3, v_mul_hi_u32 9.3, v_mad_u64_u32 10.1
//   WriteDouble     4  v_div_fmas_f64 17.4, v_div_scale_f64 18.0,
//                      v_trig_preop_f64 16.9
//   WriteDoubleAdd  4  v_fma_f64 / v_add_f64 / v_mul_f64 17.5,
//                      v_div_fixup_f64 17.5 (half-rate members below)
//   WriteDoubleCvt  2  f64 <-> f32 and f64 <-> i32 conversions 8.5
//   WriteTrans64    8  v_rcp_f64 / v_rsq_f64 / v_sqrt_f64 32.9
// Not measured, so left at 1: WriteFloatCvt, WriteQuarterRate32,
// WriteFloatFMA.
// Not measured, but take their class's value:
//   WriteTrans32    the f16 transcendentals, and the other f32 ones: v_cos,
//                   v_log, v_rsq, v_sqrt, v_rcp_iflag and the clamp/legacy
//                   variants.
//   Write64Bit      the other 64-bit shifts, the 64-bit integer compares, the
//                   f64 v_cmpx compares, V_MOV_B64_PSEUDO (2 v_mov_b32, so 2
//                   is right), and VGPR COPYs wider than 32 bits (WriteCopy;
//                   2 is right for 64 bits, low for wider copies).
//   WriteIntMul     v_mad_i64_i32, v_mul_lo_i32, v_mul_hi_i32.
//   WriteDoubleAdd  the f64 compares (v_cmp_*_f64, v_cmp_class_f64): 4.
def SIGfx906JbaileMeasuredIssueModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileMeasuredIssueModel in {
  defm : JbaileGfx906ModelBody</*VMEMLatency=*/80,
                               /*Trans32IssueCycles=*/4,
                               /*Bit64IssueCycles=*/2,
                               /*IntMulIssueCycles=*/2,
                               /*DoubleIssueCycles=*/4,
                               /*DoubleAddIssueCycles=*/4,
                               /*DoubleCvtIssueCycles=*/2,
                               /*Trans64IssueCycles=*/8>;

  // WriteDoubleAdd mixes speeds: these members measured at half rate (2
  // cycles), not quarter rate: v_fract_f64 9.0, v_ldexp_f64 9.1,
  // v_frexp_mant_f64 9.0, v_max_f64 + v_min_f64 8.5, v_floor_f64 /
  // v_trunc_f64 / v_ceil_f64 / v_rndne_f64 9.0 (v_frexp_exp_i32_f64 not
  // measured; assumed like v_frexp_mant_f64). Same latency as the class.
  def JbaileWriteDoubleAddHalfRate : SchedWriteRes<[HWVALU]> {
    let Latency = JbaileGfx906DoubleAddLatency;
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteDoubleAddHalfRate],
               (instregex "^V_(FRACT|LDEXP|FREXP_MANT|FREXP_EXP_I32|MIN|MAX|FLOOR|TRUNC|CEIL|RNDNE)_F64_")>;

  // v_swap_b32 writes two registers, so its SchedRW lists Write64Bit twice,
  // and TableGen adds up the two writes' VALU cycles (2 x Bit64IssueCycles =
  // 4). It measured 8.9 clocks: 2 cycles in all. Each write here holds the VALU
  // for 1 cycle, so the sum is 2. Latency stays Write64Bit's 2.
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
