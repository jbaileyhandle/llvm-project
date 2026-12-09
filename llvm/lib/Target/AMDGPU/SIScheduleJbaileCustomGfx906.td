//===-- SIScheduleJbaileCustomGfx906.td - jbaile custom gfx906 models ---===//
// Alternate timing models for gfx906. A timing model tells the instruction
// scheduler how long each instruction takes. Pick one with
// `timing_model=<name>` in misched.txt (read in AMDGPUSubtarget.cpp). Each model
// is tied to a made-up processor name in GCNProcessors.td, because TableGen
// only generates models that some processor uses; you still compile with
// -mcpu=gfx906.
//
// How the timings are written (TableGen, LLVM's language for tables like this):
// - Each instruction names its timing with a SchedWrite, set where the
//   instruction is defined. E.g. v_add_f64 uses WriteDoubleAdd.
// - A model gives each SchedWrite two numbers:
//     latency: cycles from the instruction starting until an instruction that
//       uses its result can start.
//     issue cycles: cycles the instruction keeps the vector ALU busy; the ALU
//       starts nothing else meanwhile. LLVM's name for this is ResourceCycles.
//   One cycle is the time v_add_f32 keeps the vector ALU busy: 4 GPU clocks,
//   since a wave's 64 threads go through the ALU's 16 lanes.
// - `def : HWVALUWriteRes<WriteDoubleAdd, 8>;` gives WriteDoubleAdd a latency
//   of 8, on the vector ALU. It takes no issue cycles; they are 1 unless a
//   `let` sets them.
// - `let ResourceCycles = [4] in` on the line before a definition sets its
//   issue cycles to 4. `let Field = value in` sets a field on the next
//   definition, or on every definition inside the { } that follows it.
//   ResourceCycles is a list with one number per hardware unit the instruction
//   uses, hence the brackets; here there is one unit, the vector ALU.
// - RetireOOO = 1 is copied from the in-tree model. Only llvm-mca (LLVM's tool
//   that simulates machine code) reads it; the compiler ignores it.
// - To time some instructions differently from the rest of their SchedWrite, a
//   model defines a new SchedWrite with its own numbers (SchedWriteRes) and
//   assigns it to those instructions by name (InstRW, with a regular
//   expression). This affects only the model it is written in.
// - A multiclass is like a function whose body is a list of definitions.
//   `defm : Name<arguments>;` adds those definitions, with those argument
//   values, to the model being defined.

// JbaileGfx906ModelBody: the in-tree gfx906 timings (SIQuarterSpeedModel in
// SISchedule.td), written out again here so a model can change some numbers.
// Each argument is one of those numbers and defaults to the in-tree value, so
// `defm : JbaileGfx906ModelBody<80>;` gives exactly the in-tree timings.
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
  // The timings every AMDGPU model shares (SICommonWriteRes in SISchedule.td).
  // TableGen won't let one model time the same SchedWrite twice, so we can't
  // change these after this line; the numbers we change are passed in instead.
  defm : SICommonWriteRes<VMEMLatency, Trans32IssueCycles,
                          QuarterRate32IssueCycles, FloatCvtLatency>;

  // The SchedWrites in-tree gfx906 times itself (the measured model's comment,
  // further down, lists the instructions each covers). Each `def` gives one
  // SchedWrite its latency; the `let ResourceCycles` line before it sets its
  // issue cycles. WriteFloatFMA has no `let`, so its issue cycles stay 1.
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

  // Instructions in-tree gfx906 times by name, copied unchanged.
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

// `timing_model=measured`: numbers measured on this machine's Radeon VII: the
// latency and issue cycles of each vector-ALU SchedWrite, of LDS instructions,
// and of scalar loads (the last two at the end of this model). (MI50/MI60 run
// f64 at half the f32 rate, this card at a quarter, so theirs differ.)
//
// How they were measured (valu_latency.cu in the gfx906_op_timing repo; its
// README has the details and raw numbers): one wave, alone on its SIMD, runs a
// loop of the instruction, timed with the GPU clock. The loop's own
// instructions are subtracted out.
// - Issue cycles: each thread updates 8 values that don't depend on each
//   other, so an instruction waits only for the busy vector ALU.
// - Latency: each thread updates 1 value, so each instruction waits for the
//   previous one's result, or for the busy ALU if that takes longer.
//
// Why latency = issue cycles: in every SchedWrite both runs took the same time
// per instruction (within 0.2 clocks), also when the result fed a different
// SchedWrite. So a result is always ready by the time the vector ALU is free
// again. The true latency may be shorter, but between vector instructions that
// changes nothing, since the next one waits for the free ALU anyway; this
// model uses the issue cycles, the largest latency the runs allow. A likely
// reason: the ALU works through a wave's 64 threads 16 at a time, in order, so
// the next instruction starts on the 16 threads whose results finished first.
//
// Measured cycles (latency = issue cycles), and the instructions measured:
//   WriteFloatFMA       1  v_div_fmas_f32, v_div_scale_f32
//   WriteFloatCvt       1  f32 <-> i32, f32 <-> f16 conversions
//   WriteTrans32        4  v_rcp_f32, v_exp_f32, v_sin_f32
//   WriteQuarterRate32  4  v_qsad_pk_u16_u8
//   Write64Bit          2  v_lshlrev_b64, v_swap_b32
//   WriteIntMul         2  v_mul_lo_u32, v_mul_hi_u32, v_mad_u64_u32
//   WriteDouble         4  v_div_fmas_f64, v_div_scale_f64, v_trig_preop_f64
//   WriteDoubleAdd      4  v_fma_f64, v_add_f64, v_mul_f64, v_div_fixup_f64
//                       2  some other f64 instructions (below)
//   WriteDoubleCvt      2  f64 <-> f32, f64 <-> i32 conversions
//   WriteTrans64        8  v_rcp_f64, v_rsq_f64, v_sqrt_f64
// v_add_f32 and the other full-rate instructions (Write32Bit) measured 1, the
// in-tree number. Instructions not measured get their SchedWrite's numbers.
// Copies of vector registers wider than 32 bits use Write64Bit (2 cycles), so
// copies wider than 64 bits are counted short. Scalar ALU instructions
// (s_add_u32, s_mul_i32, s_lshl_b64, s_and_b64) measured 1 cycle of latency
// and 1 issue cycle, the in-tree numbers (pipe_timing.cu).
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

  // LLVM gives these f64 instructions WriteDoubleAdd, like v_add_f64 (4
  // cycles), but they measured 2. So here they get their own SchedWrite:
  // latency 2, issue cycles (ResourceCycles) 2. The regular expression matches
  // their names, e.g. V_FLOOR_F64_e64. v_frexp_exp_i32_f64 wasn't measured;
  // it is assumed to match v_frexp_mant_f64.
  def JbaileWriteDoubleAddHalfRate : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteDoubleAddHalfRate],
               (instregex "^V_(FRACT|LDEXP|FREXP_MANT|FREXP_EXP_I32|MIN|MAX|FLOOR|TRUNC|CEIL|RNDNE)_F64_")>;

  // v_swap_b32 writes two registers, so LLVM gives it Write64Bit twice, once
  // per register, and an instruction's issue cycles add up over its
  // SchedWrites: 2 + 2 = 4. It measured 2, so here it gets this SchedWrite
  // twice instead: latency 2, and 1 issue cycle each (no ResourceCycles line).
  // It is matched with a regular expression (instregex) because a plain name
  // list (instrs) needs the instruction defined before this file is read.
  def JbaileWriteSwapHalf : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteSwapHalf, JbaileWriteSwapHalf],
               (instregex "^V_SWAP_B32$")>;

  // S_MOV_B64_IMM_PSEUDO is a scalar instruction, but LLVM gives it Write64Bit,
  // a vector SchedWrite, as well as WriteSALU, so in this model it would keep
  // the vector ALU busy for 2 cycles. Here it gets WriteSALU only.
  def : InstRW<[WriteSALU], (instregex "^S_MOV_B64_IMM_PSEUDO$")>;

  // ---- LDS and scalar loads ----
  // Measured with pipe_timing.cu and wave_overlap.cu (gfx906_op_timing repo).
  //
  // In-tree, LDS instructions and scalar loads (s_load_dword ...) share one
  // unit, HWLGKM, with a latency of 5 and 1 issue cycle each. On this card a
  // wave's LDS reads and scalar loads run at the same time: 4 ds_read_b128
  // then 4 s_load_dwordx4 take as long as the LDS reads alone. So here scalar
  // loads get a unit of their own, JbaileHWSMEM, and HWLGKM holds only LDS
  // instructions.
  //
  // LDS issue cycles: how long the instruction keeps the LDS busy, so how long
  // before the next LDS instruction can start. The LDS is shared by the 4
  // SIMDs of a compute unit (CU). With 4 waves reading at once, one per SIMD,
  // the time per instruction per wave was
  //   2 cycles per 4 bytes per thread for reads (b32 2, b64 4, b128 8), and
  //   about 2 + 2 per 4 bytes per thread for writes (b32 4, b64 6, b128 10).
  // A wave alone on the CU is up to twice as fast for 64- and 128-bit
  // instructions; the model uses the 4-wave numbers because every SIMD
  // normally runs the same kernel. b96 wasn't measured and is filled in from
  // the pattern. read2/write2 (two values per thread) are timed like one value
  // of their combined size, which matched for read2_b32 and read2_b64.
  //
  // LDS latency: cycles from the instruction starting until an instruction
  // that uses its result can start, measured with one wave and nothing else
  // using the LDS (in-tree: 5 for every LDS instruction). Reads: b32 14, b64
  // 15, b128 16. Writes (the time until s_waitcnt lets the wave go on): b32 15,
  // b128 18. b96 and 64-bit writes are filled in between.
  //
  // LDS atomics (ds_add_u32 and the like) keep the in-tree numbers: they
  // aren't matched below. ds_add_u32 measured like ds_write_b32.
  //
  // The regular expressions match the instruction's name and its gfx9 form,
  // e.g. DS_READ_B32 and DS_READ_B32_gfx9.
  class JbaileWriteLds<int latency, int issue_cycles> : SchedWriteRes<[HWLGKM]> {
    let Latency = latency;
    let ResourceCycles = [issue_cycles];
    let RetireOOO = 1;
  }
  def JbaileWriteLdsRead32  : JbaileWriteLds<14, 2>;
  def JbaileWriteLdsRead64  : JbaileWriteLds<15, 4>;
  def JbaileWriteLdsRead96  : JbaileWriteLds<16, 6>;
  def JbaileWriteLdsRead128 : JbaileWriteLds<16, 8>;
  def JbaileWriteLdsWrite32  : JbaileWriteLds<15, 4>;
  def JbaileWriteLdsWrite64  : JbaileWriteLds<16, 6>;
  def JbaileWriteLdsWrite96  : JbaileWriteLds<17, 8>;
  def JbaileWriteLdsWrite128 : JbaileWriteLds<18, 10>;
  def : InstRW<[JbaileWriteLdsRead32],
               (instregex "^DS_READ_(B32|U8|I8|U16|I16|ADDTID_B32)",
                          "^DS_(BPERMUTE|PERMUTE|SWIZZLE)_B32")>;
  def : InstRW<[JbaileWriteLdsRead64],
               (instregex "^DS_READ_B64", "^DS_READ2(ST64)?_B32")>;
  def : InstRW<[JbaileWriteLdsRead96], (instregex "^DS_READ_B96")>;
  def : InstRW<[JbaileWriteLdsRead128],
               (instregex "^DS_READ_B128", "^DS_READ2(ST64)?_B64")>;
  def : InstRW<[JbaileWriteLdsWrite32],
               (instregex "^DS_WRITE_(B32|B16|B8|ADDTID_B32|SRC2_B32)")>;
  def : InstRW<[JbaileWriteLdsWrite64],
               (instregex "^DS_WRITE_(B64|SRC2_B64)", "^DS_WRITE2(ST64)?_B32")>;
  def : InstRW<[JbaileWriteLdsWrite96], (instregex "^DS_WRITE_B96")>;
  def : InstRW<[JbaileWriteLdsWrite128],
               (instregex "^DS_WRITE_B128", "^DS_WRITE2(ST64)?_B64")>;

  // Scalar loads: latency 10 (in-tree 5), measured with the data already in
  // the scalar cache, and 1 issue cycle on their own unit (see above). Other
  // scalar memory instructions (s_memtime, s_dcache_inv, scalar stores) keep
  // the in-tree numbers.
  def JbaileHWSMEM : ProcResource<1> {
    let BufferSize = 1;
  }
  def JbaileWriteSLoad : SchedWriteRes<[JbaileHWSMEM]> {
    let Latency = 10;
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteSLoad], (instregex "^S_(BUFFER_)?LOAD_DWORD")>;
}
