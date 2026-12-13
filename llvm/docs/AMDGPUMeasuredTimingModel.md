# The measured gfx906 timing model: what we know, how, and what's missing

`timing_model=measured` in misched.txt makes the compiler schedule with
`SIGfx906JbaileMeasuredModel`, defined in
`llvm/lib/Target/AMDGPU/SIScheduleJbaileCustomGfx906.td`. Its numbers come from
microbenchmarks run on this machine's Radeon VII (gfx906), in the
gfx906_op_timing repo: `/home/jbaile/gpu2/gfx906_op_timing`, GitHub
`jbaileyhandle/gfx906_op_timing` (private). Each program's `*_results.txt`
holds its raw output. This doc lists the model's numbers, how each was
measured, and what is still unknown or assumed.

## What the model describes

The model describes one wave's instructions. For each instruction it gives:

- **Latency**: cycles from the instruction's start until an instruction that
  uses its result can start.
- **Busy time** (LLVM: `ResourceCycles`): for each unit the instruction uses,
  the cycles during which that unit can't start another instruction. In the
  model this holds up only the wave's next instruction for the same unit;
  instructions for other units can start meanwhile.

A wave starts at most one instruction per cycle (LLVM: `IssueWidth = 1`;
AMD: "At most 1 instruction per wavefront may be issued", see "How a SIMD
issues").

A **cycle** is 4 GPU clocks: the time a full-rate vector instruction such as
`v_add_f32` keeps the vector ALU busy, since a wave's 64 threads go through the
ALU's 16 lanes. The benchmarks report clocks; model numbers are clocks divided
by 4, rounded to the nearest whole cycle.

### The units

A compute unit has 4 SIMDs. AMD's GCN slides (2019 HIP training, slides
22-25) and the Vega whitepaper (Figure 6) give each SIMD its own vector unit
and vector registers. The compute unit has one scalar unit, one branch and
message unit, one 64 KiB LDS and one 16 KiB L1 vector data cache, shared by
its 4 SIMDs. The scalar data cache is shared by up to 4 compute units (AMD's
Hot Chips 2012 slides, slide 18; that describes first-generation GCN, and none
of the newer sources says).

| Model unit | Hardware | Do the 4 SIMDs slow each other? (measured) | What the model charges |
|---|---|---|---|
| `HWVALU` | The vector ALU; each SIMD has its own. | (not shared) | One wave's busy time. |
| `HWSALU` | The scalar ALU, one per compute unit. Scalar loads also take 1 cycle of it (see below). | No: `s_add_u32` took 4.3 clocks with 1 wave on the compute unit and with 4, one per SIMD. | 1 cycle per scalar instruction and per scalar load. |
| `JbaileHWSMEM` | Scalar loads. Added for this model (see below). | No, on one compute unit: `s_load_dwordx16` took 16.0 clocks with 1 wave and with 4. Other compute units not tested. | 1 cycle for loads up to 16 bytes, 2 for `x8`, 4 for `x16`. |
| `HWLGKM` | The LDS, one per compute unit. (Named after the `lgkmcnt` wait counter; the in-tree model puts scalar loads on it too.) | Yes: `ds_read_b128` took 16 clocks with 1 wave, 32 per wave with 4. | The clocks per instruction each wave got with 4 waves, one per SIMD, in cycles. |
| `HWVMEM` | Vector memory: the compute unit's path to memory and its L1. | Yes: `global_load_dwordx4` took 16 clocks with 1 wave, 64 per wave with 4. | As for the LDS. |
| `HWBranch` | The branch and message unit, one per compute unit. | No: a taken `s_branch` took 20.3 clocks with 1 wave and with 4. | In-tree numbers. |

**Why the shared scalar ALU doesn't slow the SIMDs.** Each clock the compute
unit considers the waves of one SIMD, in turn (AMD's 2019 GCN slides; see "How
a SIMD issues"), so each SIMD gets a turn every 4 clocks. With 4 SIMDs each
running `s_add_u32`, the compute unit ran one per clock in total, one per SIMD
per 4 clocks: as many as the turns allow, and as fast as one SIMD alone.

**Why the LDS and vector memory do.** Their rates per compute unit match AMD's
figures (Hot Chips 2012). With 4 waves, `ds_read_b128` moved 128 bytes per
clock; AMD gives the LDS "64 dwords per 2 clks". `global_load_dwordx4` moved
64 bytes per clock; AMD gives the L1 "64 Bytes / CU / clock". One wave alone
already used half the LDS rate and all of the vector-memory rate, so 4 SIMDs
together must share them.

**`JbaileHWSMEM`.** The in-tree model puts scalar loads on `HWLGKM`, the LDS
unit. That says an LDS read and a scalar load can't run at once, but they do:
4 `ds_read_b128` then 4 `s_load_dwordx4` took 111 clocks, the reads alone 109
(pipe_timing). So this model gives scalar loads their own unit. A scalar load
also takes 1 cycle of `HWSALU`, because on one SIMD scalar loads and scalar
ALU instructions do slow each other (cu_sharing: one wave of each on a SIMD
issued about 1 per cycle together). AMD's slides put them in one issue
category ("SALU, SGPR load/store"), which fits. The rest of an `x8` or `x16`
load's time is on `JbaileHWSMEM` and holds up only other scalar loads. The
`Jbaile` prefix marks names added in this fork.

**One wave's view of shared units.** The model sees one wave, so for the LDS
and vector memory it charges each instruction the time a wave got when all 4
SIMDs ran the same instructions at once. That is right when the other SIMDs
are about as busy with the same kind of instruction. When they aren't (fewer
waves, or kernels that rarely touch memory), the real time is shorter, by up
to 4 times for vector memory and 2 for the LDS.

## What HierarchicalScheduler takes from this model

> Out of date: PR #3 has since merged. Hier now also reads busy time: after a
> vector instruction the wave waits its vector-ALU busy time (1 cycle after
> anything else), and the schedule's issue limit is the busiest unit's total
> busy time. See `ScheduleNode::GetCyclesUntilNextIssue` in
> `HierarchicalScheduler/ScheduleGraph.h` and `AMDGPUIssueCyclesDesign.md`.

Three different numbers govern when a wave's next instruction can start:

- **Latency.** Hier uses it. LLVM's dependence graph gives the edge from an
  instruction to each user of its result the instruction's latency, and Hier
  reads those edges. misched.txt's load-latency settings can replace the
  latency of vector, scalar and LDS loads.
- **Wait after an instruction**: how long the same wave can't start its next
  instruction, whatever that is. On this branch Hier uses 1 cycle after every
  instruction (`ScheduleNode::IssueSlotsConsumed` in
  `HierarchicalScheduler/ScheduleGraph.h`), whatever the model says.
- **Busy time.** Hier doesn't read it on this branch. llvm-mca shows it (see
  the end of this doc).

Busy time and the wait after an instruction are not the same thing:

- After a vector ALU instruction they are equal. `v_sqrt_f64` keeps the vector
  ALU busy 8 cycles, and the wave's next instruction, of any kind, waits those
  8 cycles: `v_sqrt_f64` then 4 `s_add` took 12 cycles, not 8 (pipe_timing).
- After a memory instruction they differ. `global_load_dwordx4` keeps vector
  memory busy 16 cycles (each SIMD's share), but the same wave's next `v_add`
  waits only 4 cycles, and a scalar instruction less ("Hold after a memory
  instruction" in Gaps). The model has no number for that wait.

PR #3 (branch `jbailey_pipe_busy_cycles`, not merged as of 2026-12-13) makes
Hier wait a vector instruction's `HWVALU` busy time after it, and 1 cycle
after everything else; see `llvm/docs/AMDGPUIssueCyclesDesign.md` on that
branch.

## How the numbers were measured

### What every program does

- The instructions under test are written as inline assembly, so the compiler
  can't reorder, merge or drop them.
- A kernel runs a loop of them. Each wave reads the GPU's clock counter
  (`s_memtime`, in core clocks) before and after its loop. Clocks per
  instruction = the loop's clocks / instructions run.
- Each case is launched 5 times and the fastest launch is kept, except in
  lds_latency (below): a lone wave's LDS latency depends on which SIMD it runs
  on, so the fastest launch is the luckiest SIMD.
- Each launch is one workgroup, so all its waves run on one compute unit. The
  hardware deals a workgroup's waves out to the 4 SIMDs in turn: with 4 waves
  each SIMD gets one, with 8 each gets two. wave_overlap, cu_sharing,
  latency_chase, lds_permute and valu_scalar_source read each wave's SIMD from
  its HW_ID register and check this.
- "Independent" runs give busy time: each thread keeps 8 values and updates
  them in turn, so no instruction waits for the one before it, only for the
  unit. "Chain" runs give latency: each thread keeps 1 value and each
  instruction reads the previous one's result.

### The programs

**`valu_latency.cu`** (vector ALU; one wave, the only one on the GPU). For each
vector instruction class, an independent run and a chain run, each with 16,
32, 64 and 128 instructions per loop trip. The loop's own instructions
(3 scalar instructions per trip) add a cost per trip; fitting
`clocks per instruction = own time + cost per trip / instructions per trip`
over the four runs separates the two. Also short chains that mix instructions
of different classes, to check that their latencies add up.

**`valu_coverage.cu`** (vector ALU; one wave). The same two runs for about 60
more instructions common in the benchmarks, with 256 instructions per loop
trip and no fit (the loop cost, about 0.1 clock per instruction, stays in).
Sources are vector registers unless the instruction needs a scalar one.
Instructions whose result goes only to VCC or a scalar register (compares,
`v_readlane_b32`) get only the independent run.

**`pipe_timing.cu`** (one wave; the same fit as valu_latency). Each test
repeats a short fixed sequence:

- scalar ALU instructions, chain and independent;
- a handoff: a vector instruction writes VCC or a scalar register and a scalar
  instruction reads it; compared with a control where the scalar instruction
  reads something else;
- memory: 1, 4 or 8 LDS reads or writes, scalar loads or vector loads, then an
  `s_waitcnt` for all of them. With 1, the time is from the instruction's
  start until its data is back (latency, plus the wait);
- overlap: `v_sqrt_f64` (8 cycles of vector ALU), then scalar, LDS or memory
  instructions. If their time hid under the square root's, the wave would have
  issued them while its vector ALU was busy; it doesn't;
- LDS and scalar loads together: 4 `ds_read_b128`, 4 `s_load_dwordx4`, then a
  wait, against each alone.

**`wave_overlap.cu`** (two waves per SIMD, and throughput).

- Pairs: one workgroup of 8 waves; waves 0-3 run role A and waves 4-7 role B,
  so each SIMD has one wave of each. Each wave times its own loop. If role B
  runs as fast next to A as alone, the SIMD ran both at once. Only the time
  both waves were running counts.
- Throughput: one LDS instruction or scalar load per loop step, up to 12 in
  flight, with 1 wave on the compute unit and with 4 (one per SIMD). Several
  LDS busy times come from here.
- The hold: one memory instruction, then k independent `v_add`. If the time is
  about the sum of the two alone times, the memory instruction held the wave;
  if about the larger of them, it didn't.

**`cu_sharing.cu`** (the source of the shared-unit busy times).

- Each case is a stream of one kind of instruction: 4 per loop step (2 for
  LDS), then an `s_waitcnt` that lets 12 stay in flight. It runs with 1 wave
  on the compute unit and with 4, one per SIMD, and reports clocks per
  instruction per wave (the mean over the waves). Equal times mean the unit
  keeps up with 4 SIMDs.
- Loads read the same addresses in every wave, so they hit the L1: dword loads
  read 1 KiB (four 256-byte blocks, 4 bytes per thread), `x4` loads 4 KiB.
  Stores go to each wave's own 16 KiB. The times include the loop and the
  wait, about 1 clock per instruction (2 for the LDS).
- Then 2 to 4 roles at once, one wave of each role on every SIMD (8 to 16
  waves), each role's speed compared with its speed alone. Only the time all
  waves were running counts; a wave's steps outside it are assumed to have run
  at its alone speed. The first role's waves are the oldest.

**`latency_chase.cu`** (load latency, by pointer chase).

- Each load's address is the previous load's result, so the time per load is
  its latency (from one load's start to the next one's).
- Vector loads: all 64 threads run `global_load_dword`; each step reads one
  256-byte block whose values hold the next block's offset. Blocks are visited
  in a random order. Growing the data from 4 KiB to 512 MiB moves it from the
  L1 to the L2 to DRAM. Scalar loads: the same with `s_load_dword` and
  64-byte blocks. LDS: `ds_read_b32` within 16 KiB.
- Each wave first walks the chain untimed (up to 65,536 steps) so the caches
  hold what fits, then times 4,096 steps.
- Each runs with 1 wave, with 4 (one per SIMD, each chasing its own chain),
  and at some sizes with 4 more waves keeping the same unit busy
  (`global_load_dwordx4` or `ds_read_b128`).
- Atomics: `global_atomic_add` glc and `ds_add_rtn_u32` adding 0, whose
  returned old value is the next offset. `ds_add_rtn_f32` and
  `ds_cmpst_rtn_b32` don't chase: each is followed by a wait for its result.

**`lds_latency.cu`** (LDS read latency, by chase; one wave).

- Each read's address is the previous read's result, with an `s_waitcnt`
  after each; each LDS location holds its own address. Each thread reads its
  own consecutive bytes (thread t reads bytes t × size onward). `ds_read_b32`
  and `ds_read_b64` are repeated with threads 16 bytes apart, pipe_timing's
  spacing, as a check. `ds_bpermute_b32` and `ds_swizzle_b32`, which read no
  LDS memory, chain through the value.
- The timed loop is one inline-asm block of 256 reads per trip (loop cost
  about 0.1 clock per read, left in). It starts at a multiple of 32 bytes,
  with 0 to 7 4-byte `s_nop`s at the top of each trip.
- Each of the 8 placements is launched 40 times. The fastest launch on each
  SIMD is kept (about one launch in a few hundred is thousands of clocks
  slow); the result is the mean over the 4 SIMDs and 8 placements.

**`lds_bank_conflicts.cu`** (LDS read latency with bank conflicts; one wave).

- lds_latency's chase and method, with thread t reading at t × a spacing.
  The spacing sets how many different 4-byte words land on one of the LDS's
  32 banks (byte address a is in bank (a / 4) mod 32).
- `ds_read_b32` with threads 0, 4, 8, 16, 32, 64, 128 and 132 bytes apart;
  `ds_read_b64` 0 and 8 to 256; `ds_read_b128` 0 and 16 to 512. 0 means
  every thread reads the same word; 132 (33 words) is the usual padding that
  spreads a column of a 32-word-wide array over all 32 banks.

**`lds_permute.cu`** (`ds_bpermute_b32`, `ds_permute_b32`,
`ds_swizzle_b32`; `ds_read_b32` as a check).

- Busy time as in cu_sharing: 2 instructions then an `s_waitcnt` that lets 12
  stay in flight, with 1 wave and with 4 (one per SIMD). It also reports the
  time from the first wave's start to the last wave's finish, to check that
  the 4 waves ran side by side.
- `ds_bpermute_b32` and `ds_permute_b32` with each thread exchanging with its
  own lane, lane ^ 1, lane + 1, lane ^ 32 and (bpermute) lane 0.

**`valu_scalar_source.cu`** (vector ALU with a scalar-register operand).

- About 20 instructions, mostly three-source, each with all sources in vector
  registers and with one in a scalar register; `v_fma_f32` with the scalar in
  each position and with a constant instead.
- Each case runs twice, with and without a 4-byte `s_nop` at the top of each
  loop trip, so the instructions sit at the two alignments an 8-byte
  instruction can have (address a multiple of 8, or 4 more). The kernel reads
  its own address (`s_getpc_b64`) to label the runs.
- Independent and chain runs with one wave, as in valu_coverage, and an
  independent run with two waves per SIMD timed per SIMD (first wave's start
  to last wave's finish): if the extra time is the ALU being busy, it grows;
  if it is a gap in one wave's issue, the other wave fills it.

### One number worked through: `global_load_dwordx4`, 16 cycles busy, 155 latency

- One wave alone on a compute unit, issuing `global_load_dwordx4` over and over
  without waiting for the data (up to 12 in flight), started one every 16
  clocks (cu_sharing).
- Four waves, one per SIMD, each doing the same: each wave started one every
  64 clocks.
- So the compute unit as a whole handled one every 16 clocks either way:
  64 bytes per clock, AMD's figure for the L1.
- The model charges each `global_load_dwordx4` 64 clocks = 16 cycles of
  `HWVMEM`: with the other SIMDs equally busy, one wave can start one every 16
  cycles.
- Those 16 cycles hold up only the wave's next vector-memory instruction. In
  the model, a `v_add` right after the load can start the next cycle. On the
  GPU it waits 4 cycles ("Hold after a memory instruction" in Gaps).
- The latency is separate: a chain of `global_load_dword`s, each using the
  previous one's result, with the data in DRAM, took 620 clocks = 155 cycles
  per load (latency_chase).

## The numbers

"Measured" means the number comes from a test of that instruction. "Filled in"
means it wasn't measured; the rule says where the number comes from. "In-tree"
means the in-tree gfx906 number is kept.

### Vector ALU (`HWVALU`)

Latency is set equal to busy time for every vector instruction. For each
measured instruction, the chain run took the same time per instruction as the
independent run, within 0.3 clocks. So each result was ready by the time the
ALU could start the next instruction: the latency is at most the busy time,
for the instructions that used it in these tests. The model uses that upper
bound.

| Instructions | Cycles | Evidence |
|---|---|---|
| `v_add_f32` and the rest of Write32Bit | 1 | Measured: valu_latency (`v_add_u32`, `v_fma_f32`) and valu_coverage (`v_mov_b32`, `v_cndmask_b32`, `v_add3_u32`, `v_bfe_u32`, `v_perm_b32`, `v_pk_fma_f16`, `v_add_co_u32`, 32- and 16-bit compares, `v_readlane_b32`, and others). |
| Full-rate instructions with a scalar-register operand | 1 | valu_scalar_source: the same time as with vector registers only (`v_fma_f32`, `v_mad_f32`, `v_add3_u32`, `v_mad_u32_u24`, `v_lshl_add_u32`, `v_bfe_u32`, `v_perm_b32`, `v_med3_f32`, `v_pk_fma_f16`, `v_cndmask_b32_e64`, and others). |
| `v_fma_f16`, `v_mad_f16`, `v_mad_u16`, `v_mad_i16`, `v_div_fixup_f16` (gfx9 forms, `_gfx9` in LLVM's names) | 2 | Measured (valu_scalar_source). Their older forms, which the compiler also emits (`v_fma_legacy_f16`, `v_mad_legacy_f16`, `v_mad_legacy_u16`), measured 1 and keep Write32Bit. Rare: `v_fma_f16` has 6 uses in the 362 builds. |
| `v_div_fmas_f32`, `v_div_scale_f32` (WriteFloatFMA) | 1 | Measured. |
| f32 ↔ i32, f32 ↔ f16 conversions (WriteFloatCvt) | 1 | Measured as round trips (e.g. f32 → i32 → f32), so each direction is half the pair. |
| `v_rcp_f32`, `v_exp_f32`, `v_sin_f32`, `v_rcp_iflag_f32` (WriteTrans32) | 4 | Measured. |
| `v_qsad_pk_u16_u8` (WriteQuarterRate32) | 4 | Measured. |
| `v_lshlrev_b64`, `v_lshrrev_b64` (Write64Bit), `v_swap_b32` | 2 | Measured. |
| `v_mul_lo_u32`, `v_mul_hi_u32`, `v_mad_u64_u32` (WriteIntMul) | 2 | Measured. |
| 64-bit compares: `v_cmp_eq_u64`, `v_cmp_lt_i64`, `v_cmp_gt_f64`, `v_cmp_ngt_f64` | 2 | Busy time measured (valu_coverage). Their result goes to VCC; latency not measured, set equal. |
| Other f64 compares, `v_cmpx_*_f64`, `v_cmp_class_f64` | 2 | Filled in: like the measured f64 compares. |
| `v_fma_f64`, `v_add_f64`, `v_mul_f64`, `v_div_fixup_f64` (WriteDoubleAdd) | 4 | Measured. |
| `v_fract_f64`, `v_ldexp_f64`, `v_frexp_mant_f64`, `v_floor_f64`, `v_trunc_f64`, `v_ceil_f64`, `v_rndne_f64`, `v_min_f64`, `v_max_f64` | 2 | Measured (`v_min_f64` and `v_max_f64` as a pair). |
| `v_frexp_exp_i32_f64` | 2 | Filled in: like `v_frexp_mant_f64`. |
| `v_div_fmas_f64`, `v_div_scale_f64`, `v_trig_preop_f64` (WriteDouble) | 4 | Measured (`v_div_scale_f64`: its vector result only). |
| f64 ↔ f32, f64 ↔ i32 conversions (WriteDoubleCvt) | 2 | Measured as round trips. |
| `v_rcp_f64`, `v_rsq_f64`, `v_sqrt_f64` (WriteTrans64) | 8 | Measured. |
| Copies of vector registers wider than 64 bits | 2 | In-tree SchedWrite (Write64Bit); too short. |

- Unmeasured vector instructions get their SchedWrite's number. Counted in the
  362 HeCBench builds (instructions in the code, not instructions executed),
  the instructions measured by name are about 89% of vector-ALU instructions;
  counting every compare as covered by the measured compares, about 98%.
- Vector instructions that also write a scalar register (the carry of
  `v_add_co_u32` and the other carry adds and subtracts, the VCC result of
  `v_div_scale_*`, `v_mad_u64_u32`, `v_mad_i64_i32`): in-tree, that result also
  takes a cycle of `HWSALU`. In this model it uses no unit, with latency 1.
  Evidence: a `v_cmp` wave writing VCC doesn't slow an `s_add_u32` wave on the
  same SIMD (wave_overlap: 18 against 17 clocks per 4 `s_add`).

### Scalar ALU and scalar loads (`HWSALU`, `JbaileHWSMEM`)

| Instructions | Latency | `HWSALU` | `JbaileHWSMEM` | Evidence |
|---|---|---|---|---|
| `s_add_u32`, `s_mul_i32`, `s_lshl_b64`, `s_and_b64` | 1 | 1 | | Measured (pipe_timing). `s_and_b64` only as a chain; at 1 cycle per instruction, its busy time can't be more than 1. |
| `s_load_dword` | 10 | 1 | 1 | Latency measured with the data in the scalar cache: 40 clocks (pipe_timing), 42 (latency_chase). Busy time measured (cu_sharing). |
| `s_load_dwordx2`, `x4` | 10 | 1 | 1 | Busy time measured; latency filled in (like `s_load_dword`). |
| `s_load_dwordx8` | 10 | 1 | 2 | Busy time measured; latency filled in. |
| `s_load_dwordx16` | 10 | 1 | 4 | Busy time measured; latency filled in. |
| `s_buffer_load_*` | as `s_load` of the same size | | | Filled in. |

- Busy time (cu_sharing): `s_load_dword`, `x2` and `x4` took 5.3-5.8 clocks
  per load, `x8` 8.2, `x16` 16.0, with 1 wave or 4. Less about 1 clock of loop
  and wait cost: 1, 2 and 4 cycles.
- On one SIMD, an `s_load_dwordx16` takes 1 cycle of `HWSALU`: an older `x16`
  wave slows an `s_add` wave on the same SIMD only to 1.3 times. The rest of
  its 4 cycles holds up only scalar loads, and that time adds up across a
  SIMD's waves (an `s_load_dword` wave and an `x16` wave on one SIMD: 12.4 and
  25.4 clocks per load).
- The model uses the scalar-cache latency, 10 cycles. From the L2 it is 51
  cycles, from DRAM 133 (latency_chase). Assumption: scalar loads mostly read
  kernel arguments and constants that many waves share, which stay cached.
- In-tree numbers kept for `s_memtime`, `s_dcache_inv`, scalar stores and
  `s_scratch_load`.

### LDS (`HWLGKM`)

Busy time: the clocks per instruction each wave got with 4 waves, one per
SIMD, in cycles (cu_sharing, wave_overlap, lds_permute). Latency: one wave
alone; for reads, each thread reading its own consecutive bytes, the mean
over the 4 SIMDs (lds_latency); for writes and atomics, pipe_timing and
latency_chase.

| Instructions | Latency | Busy | Evidence |
|---|---|---|---|
| `ds_read_b32` | 13 | 2 | Both measured (latency 51.2 clocks). |
| `ds_read_u16` | 13 | 2 | Both measured. |
| `ds_read_u8`, `i8`, `i16` | 13 | 2 | Latency measured; busy filled in like `ds_read_b32`. |
| `ds_swizzle_b32` | 13 | 2 | Both measured: the same as `ds_read_b32`. |
| `ds_bpermute_b32`, `ds_permute_b32` | 15 | 6 | Measured (lds_permute, lds_latency): 24 clocks per instruction per wave with 4 waves, against 8.6 for `ds_read_b32`; 10.6 with one wave. Which lane a thread exchanges with makes no difference. Latency 59.2 clocks (`ds_bpermute_b32`; `ds_permute_b32` took the same in lds_permute). Common: 29,597 `ds_bpermute_b32` in 54 of the 362 builds. |
| `ds_read_b64` | 14 | 4 | Both measured (56.2 clocks). |
| `ds_read2_b32` | 14 | 4 | Both measured (56.2 clocks). |
| `ds_read_b96` | 16 | 8 | Both measured (63.2 clocks). |
| `ds_read_b128` | 16 | 8 | Both measured (63.2 clocks). |
| `ds_read2_b64` | 17 | 8 | Both measured (68.2 clocks); `ds_read2st64_b64` filled in. |
| `ds_write_b32` (`b16`, `b8` filled in) | 15 | 4 | Both measured; latency is the time until `s_waitcnt` let the wave go on. |
| `ds_write_b64` | 16 | 6 | Busy measured; latency filled in (between `b32` and `b128`). |
| `ds_write2_b32` | 16 | 6 | Filled in: like `ds_write_b64`. |
| `ds_write_b96` | 17 | 10 | Busy measured; latency filled in. |
| `ds_write_b128` | 18 | 10 | Both measured. |
| `ds_write2_b64` | 18 | 10 | Filled in: like `ds_write_b128`. |
| `ds_add_u32`, `ds_add_rtn_u32`, `ds_max_u32` | 15 | 4 | Busy measured for all three; latency for `ds_add_rtn_u32` (58 clocks). |
| Other 32-bit integer atomics | 15 | 4 | Filled in: like `ds_add_u32`. |
| `ds_cmpst_rtn_b32` | 16 | 6 | Both measured (latency 62 clocks). |
| `ds_cmpst_b32`, `ds_mskor_b32`, `ds_wrxchg2_rtn_b32` | 16 | 6 | Filled in: like `ds_cmpst_rtn_b32` (two values per thread). |
| 64-bit integer atomics | 16 | 6 | Filled in: like `ds_write_b64`. |
| `ds_cmpst_b64`, `ds_mskor_b64`, `ds_wrxchg2_rtn_b64` | 18 | 10 | Filled in: like `ds_write_b128`. |
| `ds_add_f32`, `ds_add_rtn_f32` | 30 | 192 | Both measured; see below. |
| `ds_min_f32`, `ds_max_f32`, `ds_append`, GWS and the rest | 5 | 1 | In-tree. None appears in the 362 builds. |

- With 4 waves, reads moved 128 bytes per clock: 2 cycles per 4 bytes per
  thread. Writes took about 2 + 2 per 4 bytes. `b96` took as long as `b128`.
- `ds_add_f32`: streaming with 4 waves, each wave finished one every 768
  clocks (192 cycles); one wave alone, one every 192 clocks (48 cycles),
  whether the adds went to the same words or spread out. But 4 waves that
  waited for each `ds_add_rtn_f32`'s result before the next got one every 256
  clocks (64 cycles), and one wave alone took 118 clocks (30 cycles). So its
  cost depends on how many are in flight, which one number can't capture; the
  model uses the streaming number. It appears in 3 of the 362 builds.
- Addresses: cu_sharing's LDS reads and writes up to 8 bytes used each
  thread's own consecutive words; `b96` used 16 bytes per thread; the atomic
  tests put the same thread of each wave on the same words. pipe_timing's LDS
  tests spaced threads 16 bytes apart, so 4 threads of each 32 shared one of
  the LDS's 32 banks (4 bytes wide; threads hitting the same bank take
  turns). In lds_latency that spacing added 1 cycle to `ds_read_b32` (56.2
  against 51.2 clocks) and `ds_read_b64` (60.2 against 56.2). The read
  latencies above use consecutive addresses, with no bank conflicts (see
  "LDS bank conflicts" in Gaps for the cost of conflicts); the write and
  atomic latencies are still from the 16-byte spacing.
- Which SIMD: a lone wave's `ds_read_b32` chain took 48.2 clocks per read on
  SIMD 3 and 52.2 on SIMDs 0-2 (lds_latency); an earlier run of 600 launches
  found the same split on every compute unit. `b96`, `b128`, the 8- and 16-bit reads, `ds_bpermute_b32` and
  `ds_swizzle_b32` showed the same 4-clock difference; `b64`, the read2s and
  the 16-byte-spaced reads didn't. The model uses the mean over the 4 SIMDs.

### Vector memory (`HWVMEM`; flat instructions also `HWLGKM`)

Busy time: the clocks per instruction each wave got with 4 waves, one per
SIMD, in cycles (cu_sharing). Clocks are given as 1 wave / 4 waves.

| Instructions | Busy | Evidence |
|---|---|---|
| `global_load_dword`, `ubyte`, `ushort` | 4 | Measured: about 9 / 17.4 clocks. |
| Other loads of up to 4 bytes per thread | 4 | Filled in. |
| `global_load_dwordx2`, `x3`, `x4` | 16 | Measured: 16.0 / 64.0. |
| `global_store_byte` | 5 | Measured: 21.3 / 21.1. |
| `global_store_short`, `dword` | 6 | Measured: 24.6 / 22.9 and about 25 / 23.8. |
| `global_store_dwordx2`, `x3` | 16 | Measured: 27.8 / 64.0, 29.3 / 64.0. |
| `global_store_dwordx4` | 18 | Measured: 31.3 / 70.9. |
| `global_atomic_add` | 16 | Measured: 27.8 / 64.0. |
| `global_atomic_add` returning the old value (glc) | 20 | Measured: 29.7 / 80.0. |
| `global_atomic_cmpswap` glc | 24 | Measured: 32.9 / 95.9. |
| `global_atomic_cmpswap_x2` glc | 32 | Measured: 37.9 / 128.0. |
| Other 4-byte atomics (`swap`, `and`, `smax`, ...) | 16, glc 20 | Filled in: like `add`. |
| Their `_x2` forms; `cmpswap` without glc | 20, glc 24 | Filled in: they send 8 bytes per thread, like `cmpswap`; without glc 4 fewer, as for `add`. |
| `cmpswap_x2` without glc | 28 | Filled in the same way. |
| `buffer_load_dword`, `dwordx4`; `buffer_store_dword`, `dwordx4` | as global | Measured: within 0.13 clocks of global, except `buffer_store_dwordx4`: 68.6 clocks against 70.9 (17.2 cycles against 17.7; the model gives both 18). |
| Other buffer instructions | as global | Filled in. |
| `scratch_*` | as global | Filled in. gfx906 code spills with buffer instructions; `scratch_*` appears in none of the 362 builds. |
| `flat_load_dword`, `flat_load_dwordx4` | 4, 16; plus 2 of `HWLGKM` | Busy measured: 9.1 / 17.4, 16.0 / 64.0. LDS cost measured for `dword` (below). |
| `flat_store_dword` | 7; plus 4 of `HWLGKM` | Measured: 24.9 / 28.6; LDS cost below. |
| `flat_store_dwordx4` | 20; plus 4 of `HWLGKM` | Busy measured: 30.7 / 78.0. LDS cost filled in (like `dword`). |
| Other flat loads and stores | byte/short stores 7, `x2`/`x3` stores 18; plus LDS as above | Filled in. |
| Flat atomics | as global; no LDS cost | Filled in. 5 uses in 1 of the 362 builds. |
| Buffer format loads and stores, image instructions, loads into the LDS | 1 | In-tree. Unused in the builds, except 24 `image_sample_lz` in one. |

- **The LDS cost of flat instructions.** A `ds_read_b32` wave next to a
  `flat_load_dword` wave on each SIMD slowed from 8.63 to 14.89 clocks per
  read, while the flat loads kept their speed. So the reads got 8.63 / 14.89 =
  58% of the LDS and the flat loads took the other 42%. One flat load came
  every 17.4 clocks per wave; 42% of that is 7.3 clocks = 1.8 cycles per flat
  load. Flat stores, the same way: 8.63 → 17.65 clocks, 51% of 28.6 clocks =
  3.7 cycles. `global_load_dword` didn't slow the LDS reads (8.45 clocks);
  buffer instructions weren't tested next to them.
- **Loads and stores share the rate.** A `global_load_dword` wave and a
  `global_store_dword` wave on each SIMD took 40.0 clocks each, against 17.4
  and 23.0 alone: the sum. That was tested for dword loads and stores only.
  Atomics are assumed to share it too.
- **Latency of loads: 155 cycles.** Measured with `global_load_dword` chasing
  pointers through 6-64 MiB of data (DRAM): 617-624 clocks with one wave.
  From the L1 cache (up to 16 KiB) it was 127-131 clocks (32 cycles); from the
  L2 (24 KiB - 2 MiB) 268-275 (68 cycles); past 256 MiB 673-680 (about 170).
  The model can't know where the data is and uses DRAM. Other load widths:
  filled in. Stores and atomics without glc have no result; they get 155
  too.
- **Latency of atomics with glc: 160 cycles.** Measured for
  `global_atomic_add` glc with 64 MiB of data: 633-645 clocks. With 4 KiB or
  1 MiB: 394-401 clocks (about 100 cycles), the same for both, which fits
  AMD's statement that global atomics are "Performed in L2 cache" (Hot Chips
  2012, slide 30). Other atomics with glc: filled in.

### Not timed from measurements

| What | Model | Measured | Does it matter? |
|---|---|---|---|
| Branches | In-tree: latency 8, 1 cycle of `HWBranch` | A taken `s_branch` costs its wave about 5 cycles; `s_cbranch_execz` not taken about 1.5. | No: a branch ends a scheduling region. |
| `s_waitcnt`, `s_nop` | In-tree: 1 cycle of `HWSALU` | 1 cycle, and they don't use the scalar ALU. | No: they're added after scheduling. |
| Instructions that write EXEC | In-tree | The next vector instruction doesn't wait. | No: they end a scheduling region. |
| `s_barrier` | In-tree: latency 500, 1 cycle of `HWBranch` | 5.3 clocks with 1 wave, 9.3 with 4 when all arrive together. | Barely: it writes no register, so no dependence carries its latency, and Hier uses an instruction's own latency only for registers live out of a region. |

## How a SIMD issues

AMD's description of the GCN compute unit's scheduler (2019 HIP training,
slides 26-27; the deck covers the MI50 and MI60, both gfx906):

- "At each clock, waves on 1 SIMD unit are considered for execution (Round
  Robin scheduling among SIMDs)"
- "At most 1 instruction per wavefront may be issued"
- "At most 1 instruction from each category may be issued (S/V ALU, S/V GPR,
  LDS, global, branch, etc)"
- "Maximum of 5 instructions issued to wavefronts on a single SIMD, per cycle
  per CU"
- Separate decode and issue for: "VALU, VGPR load/store"; "SALU, SGPR
  load/store"; "LDS load/store"; "Global mem load/store"; "Special
  instructions (NoOps, barriers, branch instructions)".

The measurements agree for what was tested (cu_sharing): a `v_add`, an
`s_add`, a `ds_read_b32` and a `global_load_dword` wave on one SIMD each kept
their alone speed, 2.55 instructions per cycle together. Of these kinds, only
scalar ALU instructions and scalar loads slowed each other, the two that AMD
puts in one category. When two waves competed for one unit, the results
favored the wave started first; that suggests the older wave goes first, but
doesn't prove it (see Gaps).

## Gaps

### Measured, but the model can't express them yet

Each of these makes a wave wait before its own next instruction while the
units stay free for other waves. The model has only busy time (which holds up
the wave's next instruction for the same unit) and latency (which holds up
only instructions that use the result), so neither fits. Decision
(2026-12-13): recorded here; a later change teaches Hier these waits
separately from busy time.

- **Hold after a memory instruction** (wave_overlap, one wave): the wave's next
  vector-ALU instruction started no sooner than 4 cycles after an LDS read or
  a vector load started; after an LDS write, 3 cycles plus 1 per vector
  register the write reads (`ds_write_b32` 5, `ds_write_b128` 8); after
  `s_load_dword`, 2. Scalar instructions partly overlap the hold. The tests
  had an `s_waitcnt` between the memory instruction and the vector
  instructions. For stores the hold is hidden by the store's own repeat time
  (24-28 clocks), so the store value is a guess.
- **Where the code sits** (valu_scalar_source): back to back, 8-byte vector
  instructions (the VOP3 encoding) took 5.1 clocks instead of 4.2 when their
  addresses were 4 bytes past a multiple of 8, with one wave; with two waves
  per SIMD, 4.4 against 4.1 per instruction, so the other wave fills most of
  the gap. 4-byte instructions and instructions of 2 cycles or more were
  unaffected. The scheduler runs before addresses are chosen. (An earlier
  finding that `v_fma_f32` takes 1.25 cycles with a scalar-register operand
  was this: 452 of the 480 such instructions in that test sat at the slow
  alignment.)
- **LDS bank conflicts** (lds_bank_conflicts): each bank delivers one 4-byte
  word per clock, counted over all 64 threads of the wave. Past a few words
  on the busiest bank, each further word adds 1 clock: a read takes 48 clocks
  plus the busiest bank's word count for `b32` and `b128`, 52 plus it for
  `b64`, and never less than the conflict-free latency. Threads reading the
  same word don't conflict. Cycles, one wave alone (mean over the 4 SIMDs):

  | Words on the busiest bank | `ds_read_b32` | `ds_read_b64` | `ds_read_b128` |
  |---|---|---|---|
  | 1-2 | 12.8 (consecutive) | 14.05 | 15.8 |
  | 4 | 13.05 | 14.05 (consecutive) | |
  | 8 | 14.05 | 15.05 | 15.8 (consecutive) |
  | 16 | 16.05 | 17.05 | 16.05 |
  | 32 | 20.05 | 21.05 | 20.05 |
  | 64 (every thread on one bank) | 28.05 | 29.05 | 28.05 |

  The worst case, about 2.2 times the conflict-free latency, is a column read
  of an unpadded 32-word-wide array (threads 128 bytes apart); padding the
  rows to 33 words removed the conflicts completely. The model can't see
  addresses and keeps the conflict-free numbers, on the assumption that LDS
  code is usually written to avoid conflicts. Busy time with conflicts wasn't
  measured; at one word per bank per clock, every thread on one bank would
  hold the LDS for 64 clocks per instruction instead of 2.
- **Vector writes of a scalar register** (pipe_timing): after a vector
  instruction that writes a scalar register (`v_cmp` to VCC, the carry of
  `v_add_co_u32`, `v_readfirstlane_b32`), the same wave's next scalar ALU
  instruction started no sooner than 5 cycles after it, whether or not it
  reads that register.
- **DPP after a write** (valu_coverage): a DPP instruction that reads the
  previous instruction's result needs 2 wait states (LLVM's hazard pass adds
  `s_nop 1`), 2 more cycles. Independent instructions between them count
  toward the 2.

### Depends on what other waves do

- **The 4-SIMD sharing assumption.** A kernel can run on all 4 SIMDs and still
  issue few memory instructions; then a wave's loads go faster than the model
  says, by up to 4 times.
- **Other compute units' scalar loads.** The scalar data cache is shared by up
  to 4 compute units (AMD, 2012). Every test ran on one compute unit, so
  whether other compute units' scalar loads slow ours isn't known.
- **Latency under load** (latency_chase): with 4 more waves keeping the
  vector memory busy, a load's latency rose to 196 cycles when those waves
  started later than the chasing waves. When they started earlier, the
  chase's timed part ran only after they finished; whether its untimed
  warm-up ran meanwhile isn't known. LDS latency rose to 35 cycles (busy waves
  started later) and 40 (earlier), from 14. The model uses the latency
  without load.
- **Where the data is**: the model assumes DRAM for vector loads and the scalar
  cache for scalar loads (other levels above).
- **L2 and DRAM bandwidth**: all busy times above have loads hitting the L1.
  When data comes from the L2 or DRAM, a limit shared by all compute units may
  be tighter; not measured.

### Measured, but the model rounds it away

- `ds_add_f32`: 192, 64, 48 or 30 cycles depending on how many are in flight
  (above); modeled as 192.

### Not measured; worth measuring

- Latency of wider vector loads, of scalar loads wider than a dword, and of
  atomics other than `add` (only `global_load_dword`, `s_load_dword` and
  `global_atomic_add` glc were chased).
- Atomics side by side with loads and stores (assumed to share the rate);
  the LDS cost of flat atomics and of flat `x4` stores.
- Address patterns: LDS writes and atomics with consecutive addresses, and
  with bank conflicts; how bank conflicts change busy time (read latency:
  above); threads at scattered addresses; many threads' atomics to one
  address; the per-thread pattern of spills.
- Which SIMD, for anything but LDS reads: the other single-wave latencies
  (vector and scalar loads, writes, atomics) are the fastest of 5 launches,
  so they may be a cycle low.
- Pairs of instructions beyond those above: deliberately not every
  instruction after every other.
- Other gfx906 GPUs: MI50 and MI60 aren't tested here (they are said to run
  f64 at half the f32 rate; this card runs it at a quarter).

### Interpretations the measurements don't establish

- **What sets the vector-memory rate.** `global_load_dwordx4` with 4 waves
  reached 64 bytes per clock, AMD's figure for the L1. But `dwordx2` and `x3`
  took as long as `x4` (32 and 48 bytes per clock), so bytes alone don't set
  the rate. It may also depend on how many loads are in flight (cu_sharing
  waits after every 4 until at most 12 remain); no other setting was tried.
- **The older wave goes first.** The side-by-side runs favor the wave started
  first (lower wave number). They estimate the slower wave's rate from the
  time all waves ran, assuming each wave ran at its alone speed outside that
  time, so the extreme results (e.g. 98,392 clocks per instruction) are rough.
- **Past 256 MiB, address translation misses.** A guess for why vector-load
  latency rises again; no counter was read.
- **The L2 doesn't keep data across launches.** From an earlier run whose
  output wasn't saved.
- **4-wave scalar latencies at 4-64 MiB are lower** (302-489 clocks against
  377-532 with one wave) because the 4 chases bring lines into the L2 for each
  other: a guess.
- **Core clock.** The programs don't record it. Latencies to DRAM in clocks
  depend on it.

## Known problems in the benchmark programs

Neither changes a number above.

- cu_sharing: the compiler reads and overwrites the load registers before the
  final wait for the loads, because the loads are inline assembly it can't
  see. Only the checksum (which keeps the compiler from deleting the loop) can
  be wrong: the timestamps are in scalar registers and are copied to vector
  registers only after the wait.
- wave_overlap: the rows under "One wave" in `wave_overlap_results.txt` ran
  4 waves, one per SIMD (the label is fixed in the program for the next run).

## Checking the model's numbers

llvm-mca prints each instruction's latency and the units it uses under a
model, for a file of assembly lines:

```
llvm-mca -mtriple=amdgcn-amd-amdhsa -mcpu=gfx906_jbaile_measured \
  -iterations=1 -instruction-info -resource-pressure file.s
```

`gfx906_jbaile_measured` is the processor name the measured model is tied to
(GCNProcessors.td); compile with `-mcpu=gfx906` and `timing_model=measured`.
llvm-mca also shows the in-tree costs the model keeps, e.g. 1 cycle of
`HWSALU` for `s_nop`.

## Sources

- AMD, "Introduction to AMD GPU Programming with HIP" (training slides,
  2019-09-06), slides 22-27, "The GCN Compute Unit (CU)". Copy:
  `~/Dropbox/Grad_School/Research/gpu2/resources_and_training/hardware_and_occupancy/AMD_GPU_HIP_training_20190906.pdf`.
- AMD, "Radeon's next-generation Vega architecture" (whitepaper), Figure 6,
  "The 'Vega' NCU". Copy: `amd-vega-architecture.pdf` in the same folder.
- AMD, "Graphics Core Next", Hot Chips 2012 (Mantor), slides 18, 19, 29, 30
  (first-generation GCN; the only one of these that gives the scalar cache's
  sharing and the LDS and L1 rates):
  https://old.hotchips.org/wp-content/uploads/hc_archives/hc24/HC24-3-ManyCore/HC24.28.315-AMD.GCN.mantor_v1.pdf
