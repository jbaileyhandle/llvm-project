//===-- SIScheduleJbaileCustomGfx906.td - jbaile custom gfx906 models ---===//
// Alternate gfx906 timing models, chosen at run time with misched.txt's
// `timing_model=<name>` (see AMDGPUSubtarget). Each is bound to a made-up
// processor in GCNProcessors.td so TableGen emits it; users still compile with
// -mcpu=gfx906.
//
// How timing is written here:
// - Each instruction carries a label naming its timing group (a SchedWrite),
//   e.g. v_add_f64 is WriteDoubleAdd.
// - A model gives each label a timing. HWVALUWriteRes<WriteDoubleAdd, 8>:
//   runs on the vector ALU (HWVALU); its result is ready 8 cycles after it
//   starts (latency).
// - ResourceCycles: how many cycles it keeps the vector ALU busy (issue
//   cycles), 1 if not set. `let ResourceCycles = [4] in def ...` sets it for
//   the definition that follows.
// - SchedWriteRes defines a one-off timing; InstRW gives a timing to the
//   instructions whose names match a pattern, overriding their label's.
// - A multiclass is a reusable block of definitions; `defm : Name<args>`
//   stamps it out with those arguments.
// One cycle is one full-rate vector instruction: 4 GPU clocks.

// The recipe every model here uses: the in-tree gfx906 model
// (SIQuarterSpeedModel), with the numbers a model may change as parameters.
// Each defaults to its in-tree value.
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
  // Timings shared by all AMDGPU models (SISchedule.td). A label can have only
  // one timing per model, so the ones set there are changed through its
  // parameters.
  defm : SICommonWriteRes<VMEMLatency, Trans32IssueCycles,
                          QuarterRate32IssueCycles, FloatCvtLatency>;

  // gfx906's slower vector classes: latency, and issue cycles where they can
  // differ from 1. RetireOOO matters only to llvm-mca.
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

  // Unchanged from SIQuarterSpeedModel.
  def : InstRW<[WriteCopy], (instrs COPY)>;
  def : InstRW<[WriteCopy], (instrs PRED_COPY)>;
  def : InstRW<[Write64Bit, MIReadVGPR], (instregex "^V_ACCVGPR_WRITE_B32_e64$")>;
  def : InstRW<[Write2PassMAI,  MIMFMARead], (instregex "^V_MFMA_..._4X4X")>;
  def : InstRW<[Write8PassMAI,  MIMFMARead], (instregex "^V_MFMA_..._16X16X")>;
  def : InstRW<[Write16PassMAI, MIMFMARead], (instregex "^V_MFMA_..._32X32X")>;
}

// `timing_model=custom`: identical to the in-tree gfx906 model. A control for
// the model swap itself.
def SIGfx906JbaileCustomModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileCustomModel in {
  defm : JbaileGfx906ModelBody<80>;
}

// `timing_model=fast_memory`: global-memory latency lowered to LDS latency
// (5); everything else in-tree.
def SIGfx906JbaileFastMemModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileFastMemModel in {
  defm : JbaileGfx906ModelBody<5>;
}

// `timing_model=measured`: numbers measured on the Radeon VII (MI50/MI60 run
// FP64 at half rate, so theirs differ). So far: each vector class's issue
// cycles and latency.
//
// Measured with valu_latency.cu in the gfx906_op_timing repo (method and raw
// numbers in its README): one wave alone on its SIMD times a loop of the
// instruction, with 8 independent values per thread (issue cycles) and with 1
// value whose every update waits on the last (latency); a fit over 4 loop
// sizes removes the loop's own cost. In every class the dependent instruction
// waited exactly the issue cycles, also when the result fed another class, so
// latency = issue cycles throughout.
//
// Class, cycles (issue = latency), and the instructions measured:
//   WriteFloatFMA       1  v_div_fmas_f32, v_div_scale_f32
//   WriteFloatCvt       1  f32 <-> i32, f32 <-> f16 conversions
//   WriteTrans32        4  v_rcp_f32, v_exp_f32, v_sin_f32
//   WriteQuarterRate32  4  v_qsad_pk_u16_u8
//   Write64Bit          2  v_lshlrev_b64, v_swap_b32
//   WriteIntMul         2  v_mul_lo_u32, v_mul_hi_u32, v_mad_u64_u32
//   WriteDouble         4  v_div_fmas_f64, v_div_scale_f64, v_trig_preop_f64
//   WriteDoubleAdd      4  v_fma_f64, v_add_f64, v_mul_f64, v_div_fixup_f64
//                       2  its half-rate members (below)
//   WriteDoubleCvt      2  f64 <-> f32, f64 <-> i32 conversions
//   WriteTrans64        8  v_rcp_f64, v_rsq_f64, v_sqrt_f64
// Full-rate instructions (Write32Bit) measured 1, the in-tree value. A class's
// unmeasured members take its values; 64-bit VGPR copies use Write64Bit, so
// wider copies are undercounted. Not measured: scalar instructions, LDS, and
// how soon a scalar or memory instruction can use a vector result.
def SIGfx906JbaileMeasuredModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileMeasuredModel in {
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

  // Half-rate f64 instructions: LLVM labels them WriteDoubleAdd along with
  // fma/add/mul, but they measured twice as fast, so they get 2 cycles, issue
  // and latency. (v_frexp_exp_i32_f64 wasn't measured; assumed like
  // v_frexp_mant_f64.)
  def JbaileWriteDoubleAddHalfRate : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteDoubleAddHalfRate],
               (instregex "^V_(FRACT|LDEXP|FREXP_MANT|FREXP_EXP_I32|MIN|MAX|FLOOR|TRUNC|CEIL|RNDNE)_F64_")>;

  // v_swap_b32 writes two registers, so it carries Write64Bit twice, and an
  // instruction's issue cycles are the sum over its labels: 2 + 2. It measured
  // 2 in all, so each of its two writes gets 1. (instregex, not instrs: this
  // file is read before the instructions are defined.)
  def JbaileWriteSwapHalf : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteSwapHalf, JbaileWriteSwapHalf],
               (instregex "^V_SWAP_B32$")>;

  // S_MOV_B64_IMM_PSEUDO is a scalar move, but LLVM also labels it Write64Bit,
  // which here would keep the vector ALU busy for 2 cycles. It gets the scalar
  // label only.
  def : InstRW<[WriteSALU], (instregex "^S_MOV_B64_IMM_PSEUDO$")>;
}
