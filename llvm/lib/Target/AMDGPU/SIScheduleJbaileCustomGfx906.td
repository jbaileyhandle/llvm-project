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
// latency and issue cycles of each vector-ALU SchedWrite, and of LDS, scalar
// memory and vector memory instructions (the last three at the end of this
// model). llvm/docs/AMDGPUMeasuredTimingModel.md lists every number, how it
// was measured, and what is still unknown. (MI50/MI60 run f64 at half the f32
// rate, this card at a quarter, so theirs differ.)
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
// per instruction (within 0.3 clocks), also when the result fed a different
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
// in-tree number, with or without a scalar-register operand
// (valu_scalar_source.cu). Back to back, 8-byte instructions take 1.25 cycles
// when their address is 4 bytes past a multiple of 8; the model can't see
// addresses, so it keeps 1.
// Instructions not measured get their SchedWrite's numbers.
// Copies of vector registers wider than 32 bits use Write64Bit (2 cycles), so
// copies wider than 64 bits are counted short. Scalar ALU instructions
// (s_add_u32, s_mul_i32, s_lshl_b64, s_and_b64) measured 1 cycle of latency
// and 1 issue cycle, the in-tree numbers (pipe_timing.cu). s_and_b64 was timed
// only as a chain of dependent instructions; at 1 cycle each, its issue
// cycles can't be more than 1.
def SIGfx906JbaileMeasuredModel : SISchedMachineModel;
let SchedModel = SIGfx906JbaileMeasuredModel in {
  // Cycles from a vector load's start until its result can be used, with the
  // data in DRAM (see "Vector memory" at the end of this model). `defvar`
  // names a number so it is written once.
  defvar JbaileVmemLatency = 155;
  defm : JbaileGfx906ModelBody</*VMEMLatency=*/JbaileVmemLatency,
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

  // f64 compares (v_cmp_gt_f64 and the rest, v_cmpx_*_f64, v_cmp_class_f64)
  // get WriteDoubleAdd too, but v_cmp_gt_f64 and v_cmp_ngt_f64 measured 2
  // issue cycles, like the 64-bit integer compares (valu_coverage.cu). Their
  // result goes to VCC or a scalar register, so latency wasn't measured; it is
  // set equal to the issue cycles, as for the other vector instructions.
  def : InstRW<[JbaileWriteDoubleAddHalfRate],
               (instregex "^V_CMPX?_[A-Z0-9]+_F64_")>;

  // v_swap_b32 writes two registers, so LLVM gives it Write64Bit twice, once
  // per register, and an instruction's issue cycles add up over its
  // SchedWrites: 2 + 2 = 4. It measured 2, so here it gets this SchedWrite
  // twice instead: latency 2, and 1 issue cycle each (no ResourceCycles line).
  // It is matched with a regular expression (instregex) because a plain name
  // list (instrs) needs the instruction defined before this file is read. The
  // pattern has no `$` at the end, so it also matches the gfx9 machine-code
  // form, V_SWAP_B32_vi, which llvm-mca reads.
  def JbaileWriteSwapHalf : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteSwapHalf, JbaileWriteSwapHalf],
               (instregex "^V_SWAP_B32")>;

  // S_MOV_B64_IMM_PSEUDO is a scalar instruction, but LLVM gives it Write64Bit,
  // a vector SchedWrite, as well as WriteSALU, so in this model it would keep
  // the vector ALU busy for 2 cycles. Here it gets WriteSALU only.
  def : InstRW<[WriteSALU], (instregex "^S_MOV_B64_IMM_PSEUDO$")>;

  // Vector instructions that also write a scalar register (the carry of
  // v_add_co_u32 and the other carry adds and subtracts, the VCC result of
  // v_div_scale_*, v_mad_u64_u32 and v_mad_i64_i32) get WriteSALU for that
  // result, so here they would use the scalar issue slot (HWSALU), which
  // scalar loads also use in this model. The hardware doesn't do that: a
  // v_cmp wave writing VCC doesn't slow an s_add_u32 wave on the same SIMD
  // (wave_overlap.cu). So here that result gets JbaileWriteValuSgprResult,
  // which uses no unit (empty list) and keeps WriteSALU's latency of 1. (The
  // same wave's next scalar ALU instruction does wait; see "Gaps" in
  // llvm/docs/AMDGPUMeasuredTimingModel.md.) The `(_CO)?` covers the gfx9
  // machine-code names, e.g. V_ADDC_CO_U32_e32_gfx9 for V_ADDC_U32_e32.
  def JbaileWriteValuSgprResult : SchedWriteRes<[]> {
    let Latency = 1;
    let RetireOOO = 1;
  }
  def : InstRW<[Write32Bit, JbaileWriteValuSgprResult],
               (instregex "^V_(ADD|SUB|SUBREV)_CO_U32_",
                          "^V_(ADDC|SUBB|SUBBREV)(_CO)?_U32_")>;
  def : InstRW<[WriteFloatFMA, JbaileWriteValuSgprResult],
               (instregex "^V_DIV_SCALE_F32_")>;
  def : InstRW<[WriteDouble, JbaileWriteValuSgprResult],
               (instregex "^V_DIV_SCALE_F64_")>;
  def : InstRW<[WriteIntMul, JbaileWriteValuSgprResult],
               (instregex "^V_MAD_(U64_U32|I64_I32)_")>;

  // The 16-bit three-source instructions v_fma_f16, v_mad_f16, v_mad_u16,
  // v_mad_i16 and v_div_fixup_f16 measured 2 cycles in their gfx9 forms (names
  // with _gfx9, e.g. V_FMA_F16_gfx9_e64) and 1 in their older forms (the
  // assembler's v_fma_legacy_f16 and so on, e.g. V_FMA_F16_e64), which keep
  // Write32Bit (valu_scalar_source.cu). Latency = issue cycles, as for the
  // other vector instructions.
  def JbaileWriteHalfRate16 : SchedWriteRes<[HWVALU]> {
    let Latency = 2;
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def : InstRW<[JbaileWriteHalfRate16],
               (instregex "^V_(FMA|MAD|DIV_FIXUP)_F16_gfx9", "^V_MAD_(U16|I16)_gfx9")>;

  // ---- LDS and scalar loads ----
  // Measured with pipe_timing.cu, wave_overlap.cu, cu_sharing.cu and
  // latency_chase.cu (gfx906_op_timing repo).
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
  // normally runs the same kernel. b96 takes as long as b128 (cu_sharing.cu).
  // read2/write2 (two values per thread) are timed like one value of their
  // combined size, which matched for read2_b32 and read2_b64.
  //
  // LDS latency: cycles from the instruction starting until an instruction
  // that uses its result can start, measured with one wave and nothing else
  // using the LDS (in-tree: 5 for every LDS instruction). Reads, with each
  // thread reading its own consecutive bytes, the mean over the 4 SIMDs
  // (lds_latency.cu): b32 and narrower 13, b64 and read2_b32 14, b96 and b128
  // 16, read2_b64 17. With threads 16 bytes apart, so that threads share LDS
  // banks, b32 and b64 take 1 cycle more. Writes (the time until s_waitcnt lets
  // the wave go on, threads 16 bytes apart): b32 15, b128 18. b96 and 64-bit
  // writes are filled in between.
  //
  // ds_bpermute_b32 and ds_permute_b32 (each thread reads, or sends, another
  // thread's value; no LDS memory is read) keep the LDS busy 6 cycles per
  // instruction with 4 waves, one per SIMD: 3 times ds_read_b32. Latency 15
  // (lds_permute.cu, lds_latency.cu). ds_swizzle_b32 measured the same as
  // ds_read_b32.
  //
  // LDS atomics. Issue cycles: ds_add_u32, ds_add_rtn_u32 and ds_max_u32 4,
  // like ds_write_b32; ds_cmpst_rtn_b32 6, like ds_write2_b32 (it sends two
  // values per thread). Latency, one at a time: ds_add_rtn_u32 15,
  // ds_cmpst_rtn_b32 16. The other 32-bit integer atomics are timed like
  // ds_add_u32, ds_mskor and ds_wrxchg2 like ds_cmpst, and the 64-bit atomics
  // like the writes that send as many bytes (not measured).
  // ds_add_f32 and ds_add_rtn_f32 are far slower: with 4 waves, one per SIMD,
  // each wave finished one per 192 cycles (a wave alone: one per 48), whatever
  // the values and addresses; one alone takes 30 cycles from start to result.
  // Float min/max and the other LDS instructions keep the in-tree numbers;
  // none appears in the 362 benchmarks.
  //
  // The regular expressions match the instruction's name and its gfx9 form,
  // e.g. DS_READ_B32 and DS_READ_B32_gfx9.
  class JbaileWriteLds<int latency, int issue_cycles> : SchedWriteRes<[HWLGKM]> {
    let Latency = latency;
    let ResourceCycles = [issue_cycles];
    let RetireOOO = 1;
  }
  def JbaileWriteLdsRead32  : JbaileWriteLds<13, 2>;
  def JbaileWriteLdsRead64  : JbaileWriteLds<14, 4>;
  def JbaileWriteLdsRead96  : JbaileWriteLds<16, 8>;
  def JbaileWriteLdsRead128 : JbaileWriteLds<16, 8>;
  def JbaileWriteLdsRead2B64 : JbaileWriteLds<17, 8>;
  def JbaileWriteLdsPermute : JbaileWriteLds<15, 6>;
  def JbaileWriteLdsWrite32  : JbaileWriteLds<15, 4>;
  def JbaileWriteLdsWrite64  : JbaileWriteLds<16, 6>;
  def JbaileWriteLdsWrite96  : JbaileWriteLds<17, 10>;
  def JbaileWriteLdsWrite128 : JbaileWriteLds<18, 10>;
  def JbaileWriteLdsAtomic32          : JbaileWriteLds<15, 4>;
  def JbaileWriteLdsAtomic32TwoValues : JbaileWriteLds<16, 6>;
  def JbaileWriteLdsAtomic64          : JbaileWriteLds<16, 6>;
  def JbaileWriteLdsAtomic64TwoValues : JbaileWriteLds<18, 10>;
  def JbaileWriteLdsAddF32            : JbaileWriteLds<30, 192>;
  def : InstRW<[JbaileWriteLdsAtomic32],
               (instregex "^DS_(ADD|SUB|RSUB|INC|DEC|MIN|MAX|AND|OR|XOR)(_RTN)?_(U32|I32|B32)",
                          "^DS_WRXCHG_RTN_B32")>;
  def : InstRW<[JbaileWriteLdsAtomic32TwoValues],
               (instregex "^DS_(CMPST|MSKOR)(_RTN)?_(B32|F32)",
                          "^DS_WRXCHG2(ST64)?_RTN_B32")>;
  def : InstRW<[JbaileWriteLdsAtomic64],
               (instregex "^DS_(ADD|SUB|RSUB|INC|DEC|MIN|MAX|AND|OR|XOR)(_RTN)?_(U64|I64|B64)",
                          "^DS_WRXCHG_RTN_B64")>;
  def : InstRW<[JbaileWriteLdsAtomic64TwoValues],
               (instregex "^DS_(CMPST|MSKOR)(_RTN)?_(B64|F64)",
                          "^DS_WRXCHG2(ST64)?_RTN_B64")>;
  def : InstRW<[JbaileWriteLdsAddF32], (instregex "^DS_ADD(_RTN)?_F32")>;
  def : InstRW<[JbaileWriteLdsRead32],
               (instregex "^DS_READ_(B32|U8|I8|U16|I16|ADDTID_B32)", "^DS_SWIZZLE_B32")>;
  def : InstRW<[JbaileWriteLdsPermute], (instregex "^DS_(BPERMUTE|PERMUTE)_B32")>;
  def : InstRW<[JbaileWriteLdsRead64],
               (instregex "^DS_READ_B64", "^DS_READ2(ST64)?_B32")>;
  def : InstRW<[JbaileWriteLdsRead96], (instregex "^DS_READ_B96")>;
  def : InstRW<[JbaileWriteLdsRead128], (instregex "^DS_READ_B128")>;
  def : InstRW<[JbaileWriteLdsRead2B64], (instregex "^DS_READ2(ST64)?_B64")>;
  def : InstRW<[JbaileWriteLdsWrite32],
               (instregex "^DS_WRITE_(B32|B16|B8|ADDTID_B32|SRC2_B32)")>;
  def : InstRW<[JbaileWriteLdsWrite64],
               (instregex "^DS_WRITE_(B64|SRC2_B64)", "^DS_WRITE2(ST64)?_B32")>;
  def : InstRW<[JbaileWriteLdsWrite96], (instregex "^DS_WRITE_B96")>;
  def : InstRW<[JbaileWriteLdsWrite128],
               (instregex "^DS_WRITE_B128", "^DS_WRITE2(ST64)?_B64")>;

  // Scalar loads: latency 10 (in-tree 5), measured with the data already in
  // the scalar cache (latency_chase.cu; from the L2 51, from DRAM 133). Issue
  // cycles (cu_sharing.cu), the same with 1 wave and with 4, one per SIMD:
  // - 1 cycle of the scalar ALU (HWSALU): a SIMD issues one scalar ALU
  //   instruction or one scalar load per cycle, not both.
  // - Cycles of the scalar-load unit (JbaileHWSMEM, see above): 1 for loads of
  //   up to 16 bytes (s_load_dwordx4), 2 for x8, 4 for x16. These add up
  //   across the waves of a SIMD.
  // ResourceCycles lists one number per unit, in the order the units are
  // listed in SchedWriteRes<[...]>. Other scalar memory instructions
  // (s_memtime, s_dcache_inv, scalar stores, s_scratch_load) keep the in-tree
  // numbers.
  def JbaileHWSMEM : ProcResource<1> {
    let BufferSize = 1;
  }
  class JbaileWriteSLoad<int smem_cycles>
      : SchedWriteRes<[HWSALU, JbaileHWSMEM]> {
    let Latency = 10;
    let ResourceCycles = [1, smem_cycles];
    let RetireOOO = 1;
  }
  def JbaileWriteSLoadUpTo16Bytes : JbaileWriteSLoad<1>;
  def JbaileWriteSLoadX8          : JbaileWriteSLoad<2>;
  def JbaileWriteSLoadX16         : JbaileWriteSLoad<4>;
  def : InstRW<[JbaileWriteSLoadUpTo16Bytes],
               (instregex "^S_(BUFFER_)?LOAD_DWORD(X2|X4)?_")>;
  def : InstRW<[JbaileWriteSLoadX8], (instregex "^S_(BUFFER_)?LOAD_DWORDX8_")>;
  def : InstRW<[JbaileWriteSLoadX16],
               (instregex "^S_(BUFFER_)?LOAD_DWORDX16_")>;

  // ---- Vector memory ----
  // Measured with cu_sharing.cu and latency_chase.cu (gfx906_op_timing repo).
  //
  // Latency: JbaileVmemLatency (155), a load from DRAM. From the L1 it is 32,
  // from the L2 68; the model can't know where the data is and uses DRAM
  // (in-tree: 80 for every vector-memory instruction). Atomics that return a
  // value: 160 from DRAM (about 100 from the L2). Stores and atomics without a
  // result have nothing to wait for; they get 155 too.
  //
  // Issue cycles: the 4 SIMDs of a CU share one vector-memory unit (HWVMEM)
  // for loads, stores and atomics alike. With 4 waves, one per SIMD, each
  // wave's share of it per instruction was, in cycles:
  //   loads:  up to 4 bytes per thread 4 (4.3), 8 to 16 bytes 16;
  //   stores: 1 byte 5, 2 or 4 bytes 6, 8 or 12 bytes 16, 16 bytes 18;
  //   global_atomic_add 16, and 20 when it returns the old value;
  //   cmpswap returning the old value 24, cmpswap_x2 32.
  // As for the LDS, the model uses the 4-wave numbers because every SIMD
  // normally runs the same kernel; a wave alone on the CU gets the unit to
  // itself and is up to 4 times as fast.
  //
  // Buffer instructions measured the same as global ones. Scratch ones (the
  // compiler spills with buffer instructions on gfx906) are timed like global
  // ones, not measured. Flat instructions also use the LDS: about 2 cycles of
  // its share per load and 4 per store, given by a second SchedWrite on HWLGKM
  // (an instruction's issue cycles add up over its SchedWrites; its result's
  // latency comes from the first). Flat stores: 4 bytes 7, 16 bytes 20
  // (measured); 1 or 2 bytes like 4, 8 or 12 bytes 18 (filled in). Flat
  // atomics are timed like global ones and their LDS use isn't modeled (5 uses
  // in 1 of the 362 benchmarks).
  //
  // The other atomics are filled in by the bytes each thread sends: 4 (swap,
  // add, and, ...) like add; 8 (cmpswap, which sends the compare value and the
  // new one, and the _x2 forms of the 4-byte ones) like cmpswap; 16
  // (cmpswap_x2) like cmpswap_x2. Without a result each takes 4 fewer, as add
  // does. Instructions not matched below keep 1 issue cycle and latency 155:
  // buffer format loads and stores, image instructions, loads into the LDS
  // (buffer_load_dword ... lds), and the float atomics gfx906 doesn't have.
  class JbaileWriteVmem<int latency, int issue_cycles>
      : SchedWriteRes<[HWVMEM]> {
    let Latency = latency;
    let ResourceCycles = [issue_cycles];
    let RetireOOO = 1;
  }
  defvar JbaileAtomicResultLatency = 160;
  def JbaileWriteVmemLoadUpTo4Bytes   : JbaileWriteVmem<JbaileVmemLatency, 4>;
  def JbaileWriteVmemLoad8To16Bytes   : JbaileWriteVmem<JbaileVmemLatency, 16>;
  def JbaileWriteVmemStore1Byte       : JbaileWriteVmem<JbaileVmemLatency, 5>;
  def JbaileWriteVmemStore2Or4Bytes   : JbaileWriteVmem<JbaileVmemLatency, 6>;
  def JbaileWriteVmemStore8Or12Bytes  : JbaileWriteVmem<JbaileVmemLatency, 16>;
  def JbaileWriteVmemStore16Bytes     : JbaileWriteVmem<JbaileVmemLatency, 18>;
  def JbaileWriteFlatStoreUpTo4Bytes  : JbaileWriteVmem<JbaileVmemLatency, 7>;
  def JbaileWriteFlatStore8Or12Bytes  : JbaileWriteVmem<JbaileVmemLatency, 18>;
  def JbaileWriteFlatStore16Bytes     : JbaileWriteVmem<JbaileVmemLatency, 20>;
  def JbaileWriteVmemAtomic4Bytes     : JbaileWriteVmem<JbaileVmemLatency, 16>;
  def JbaileWriteVmemAtomic4BytesResult
      : JbaileWriteVmem<JbaileAtomicResultLatency, 20>;
  def JbaileWriteVmemAtomic8Bytes     : JbaileWriteVmem<JbaileVmemLatency, 20>;
  def JbaileWriteVmemAtomic8BytesResult
      : JbaileWriteVmem<JbaileAtomicResultLatency, 24>;
  def JbaileWriteVmemAtomic16Bytes    : JbaileWriteVmem<JbaileVmemLatency, 28>;
  def JbaileWriteVmemAtomic16BytesResult
      : JbaileWriteVmem<JbaileAtomicResultLatency, 32>;
  def JbaileWriteFlatLdsLoad : SchedWriteRes<[HWLGKM]> {
    let ResourceCycles = [2];
    let RetireOOO = 1;
  }
  def JbaileWriteFlatLdsStore : SchedWriteRes<[HWLGKM]> {
    let ResourceCycles = [4];
    let RetireOOO = 1;
  }

  // The regular expressions match the global, scratch, buffer and flat forms
  // and the gfx9 encoding of each (e.g. GLOBAL_LOAD_DWORD_vi), never the
  // loads into the LDS. (_|$) means "then _ or the end of the name", so DWORD
  // doesn't also match DWORDX2. In atomic names, _RTN marks the forms that
  // return the old value and _X2 the 64-bit ones; (_[a-z]|$) rules both out,
  // since the encoding suffixes (_vi) are lower case. `#` joins strings.
  defvar JbaileLoadUpTo4Bytes = "(UBYTE|SBYTE|USHORT|SSHORT|SHORT_D16|DWORD)";
  defvar JbaileBufferAddress = "_(OFFSET|OFFEN|IDXEN|BOTHEN|ADDR64)";
  defvar JbaileAtomicOps = "(SWAP|ADD|SUB|SMIN|UMIN|SMAX|UMAX|AND|OR|XOR|INC|DEC)";
  defvar JbaileAtomic8Bytes = "(CMPSWAP|" # JbaileAtomicOps # "_X2)";
  def : InstRW<[JbaileWriteVmemLoadUpTo4Bytes],
               (instregex "^(GLOBAL|SCRATCH)_LOAD_" # JbaileLoadUpTo4Bytes # "(_|$)",
                          "^BUFFER_LOAD_" # JbaileLoadUpTo4Bytes # "(_D16|_D16_HI|_HI)?(_TFE)?" # JbaileBufferAddress)>;
  def : InstRW<[JbaileWriteVmemLoad8To16Bytes],
               (instregex "^(GLOBAL|SCRATCH)_LOAD_DWORDX[234]",
                          "^BUFFER_LOAD_DWORDX[234]_")>;
  def : InstRW<[JbaileWriteVmemLoadUpTo4Bytes, JbaileWriteFlatLdsLoad],
               (instregex "^FLAT_LOAD_" # JbaileLoadUpTo4Bytes # "(_|$)")>;
  def : InstRW<[JbaileWriteVmemLoad8To16Bytes, JbaileWriteFlatLdsLoad],
               (instregex "^FLAT_LOAD_DWORDX[234]")>;
  def : InstRW<[JbaileWriteVmemStore1Byte],
               (instregex "^(GLOBAL|SCRATCH)_STORE_BYTE", "^BUFFER_STORE_BYTE_")>;
  def : InstRW<[JbaileWriteVmemStore2Or4Bytes],
               (instregex "^(GLOBAL|SCRATCH)_STORE_(SHORT|DWORD)(_|$)",
                          "^BUFFER_STORE_(SHORT|DWORD)_")>;
  def : InstRW<[JbaileWriteVmemStore8Or12Bytes],
               (instregex "^(GLOBAL|SCRATCH)_STORE_DWORDX[23]",
                          "^BUFFER_STORE_DWORDX[23]_")>;
  def : InstRW<[JbaileWriteVmemStore16Bytes],
               (instregex "^(GLOBAL|SCRATCH)_STORE_DWORDX4",
                          "^BUFFER_STORE_DWORDX4_")>;
  def : InstRW<[JbaileWriteFlatStoreUpTo4Bytes, JbaileWriteFlatLdsStore],
               (instregex "^FLAT_STORE_(BYTE|SHORT|DWORD)(_|$)")>;
  def : InstRW<[JbaileWriteFlatStore8Or12Bytes, JbaileWriteFlatLdsStore],
               (instregex "^FLAT_STORE_DWORDX[23]")>;
  def : InstRW<[JbaileWriteFlatStore16Bytes, JbaileWriteFlatLdsStore],
               (instregex "^FLAT_STORE_DWORDX4")>;
  def : InstRW<[JbaileWriteVmemAtomic4Bytes],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_" # JbaileAtomicOps # "(_SADDR)?(_[a-z]|$)",
                          "^BUFFER_ATOMIC_" # JbaileAtomicOps # JbaileBufferAddress # "(_[a-z]|$)")>;
  def : InstRW<[JbaileWriteVmemAtomic4BytesResult],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_" # JbaileAtomicOps # "(_SADDR)?_RTN",
                          "^BUFFER_ATOMIC_" # JbaileAtomicOps # JbaileBufferAddress # "_RTN")>;
  def : InstRW<[JbaileWriteVmemAtomic8Bytes],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_" # JbaileAtomic8Bytes # "(_SADDR)?(_[a-z]|$)",
                          "^BUFFER_ATOMIC_" # JbaileAtomic8Bytes # JbaileBufferAddress # "(_[a-z]|$)")>;
  def : InstRW<[JbaileWriteVmemAtomic8BytesResult],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_" # JbaileAtomic8Bytes # "(_SADDR)?_RTN",
                          "^BUFFER_ATOMIC_" # JbaileAtomic8Bytes # JbaileBufferAddress # "_RTN")>;
  def : InstRW<[JbaileWriteVmemAtomic16Bytes],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_CMPSWAP_X2(_SADDR)?(_[a-z]|$)",
                          "^BUFFER_ATOMIC_CMPSWAP_X2" # JbaileBufferAddress # "(_[a-z]|$)")>;
  def : InstRW<[JbaileWriteVmemAtomic16BytesResult],
               (instregex "^(GLOBAL|FLAT)_ATOMIC_CMPSWAP_X2(_SADDR)?_RTN",
                          "^BUFFER_ATOMIC_CMPSWAP_X2" # JbaileBufferAddress # "_RTN")>;
}
