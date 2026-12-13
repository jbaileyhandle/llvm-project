# HierarchicalScheduler: instructions that take more than one cycle to issue

HierarchicalScheduler estimates how long a region's schedule takes, to choose
between instruction orders. It used to count one cycle per instruction. On
gfx906 some instructions take longer to issue: under the measured timing model
(`timing_model=measured`), `v_fma_f64` takes 4 cycles and `v_sqrt_f64` 8. This
doc says what was measured and how the scheduler accounts for it.

A cycle here is 4 GPU clocks: the time of one full-rate vector instruction such
as `v_add_f32` (a wave's 64 threads pass through the 16-lane SIMD in 4 groups).

## Terms

- **Wave**: 64 threads issuing one instruction stream, in program order.
  Several waves share one SIMD.
- **Unit**: a hardware unit that runs one kind of instruction: vector ALU,
  scalar ALU, LDS, vector memory, scalar memory. A CU has 4 SIMDs, and each
  wave runs on one of them. Each SIMD has its own vector ALU; the other units
  are shared by all 4.
- **Issue cycles**: how many cycles a unit needs for an instruction before it
  can start another one. LLVM's timing model gives each instruction its issue
  cycles on each unit it uses (`ResourceCycles`). It also gives a **latency**:
  the cycles until the instruction's result can be used.
- **Cycles until next issue**: how many cycles after an instruction issues its
  own wave can issue its next instruction.

## What was measured

On this machine's Radeon VII, with the programs in the gfx906_op_timing repo
(numbers in its README).

1. **After a vector instruction, the wave's next instruction, of any kind,
   waits for the vector instruction's issue cycles.** `v_sqrt_f64` (8 issue
   cycles) then 4 `s_add` takes 12 cycles, not 8. The `s_add`s don't use the
   square root's result, so this is the wave waiting, not latency. (Issue
   cycles themselves were measured with 8 independent instructions in a row,
   and latency with a chain of instructions that each use the previous
   result.)
2. **Different waves use different units at the same time.** While one wave's
   `v_sqrt_f64` runs, a second wave on the same SIMD issues scalar, LDS and
   memory instructions at full speed. Two waves each running
   `v_sqrt_f64 ; 4 s_add` take 16 cycles per loop each: the vector ALU's
   2 × 8, not 2 × 12. A wave running `v_cmp` and a wave running `s_add` each
   run at full speed together, so the SIMD issues about 1.7 instructions per
   cycle. (Each wave reads which SIMD it is on from its HW_ID register; the
   test checks that each pair shared one.)
3. **After a memory instruction, how long the wave's next instruction waits
   depends on what it is.** A vector instruction waits 4 cycles after an LDS
   read or a global load, 5–8 after an LDS write (3 + the vector registers it
   reads), 2 after a scalar load. Another memory instruction waits less: back
   to back, `ds_read_b32` issues every 2 cycles, `ds_read_b128` every 4, and
   `global_load_dword` about every 1.
4. **After a vector instruction writes a scalar register** (`v_cmp` writing
   VCC), the wave's next scalar ALU instruction waits until 5 cycles after it.

## Design

**One wave's schedule length** (`ScheduleLengthTracker`). An instruction
issues when the wave can issue again and its inputs are ready:

    start(N)      = max(current_cycle, max over predecessors P of start(P) + latency(P, N))
    current_cycle = start(N) + cycles_until_next_issue(N)

`cycles_until_next_issue(N)` is N's issue cycles on the vector ALU if N is a
vector instruction (fact 1), and 1 otherwise. The search's lower bound and the
graph's length floor add up these values where they used to count
instructions.

Why only vector instructions: only after them is the wait the same whatever
comes next. After a memory instruction it depends on the next instruction
(fact 3), and after a vector instruction that writes a scalar register it
applies only to scalar instructions (fact 4). One number per instruction can't
describe either.

**Several waves** (the optional `min_adjusted_length` pass). This pass is off
unless `min_adjusted_length` is set in misched.txt. It schedules the kernel at
each occupancy and keeps the one with the smallest estimated time per wave
(AMDGPUMinAdjustedLengthScheduler.md). The estimate is the larger of two lower
limits on the time between waves finishing. One is the busiest unit's work: a
unit works on one instruction at a time, every wave's instructions for it wait
their turn, and different units work at the same time (fact 2). So:

    region issue time = max over units of total issue cycles

The instruction count (one cycle per instruction, whatever its unit) isn't a
lower limit: one SIMD issued about 1.7 instructions per cycle (fact 2).

The time between waves finishing is per SIMD, so each unit's total has to be
one SIMD's share of that unit. Each SIMD has its own vector ALU; the other units
are shared by the CU's 4 SIMDs. Unit by unit:

| Unit | Each SIMD's own? | Issue cycles in the measured model | Right as one SIMD's share? |
|---|---|---|---|
| Vector ALU | Yes | Measured with one wave | Yes |
| LDS | No | Measured with all 4 SIMDs using the LDS at once (`ds_read_b128`: 8 cycles, against 4 for one wave alone) | Yes, when all 4 SIMDs run this kernel (the usual case) |
| Scalar ALU | No | 1, measured with one wave | Unknown: not measured with 4 SIMDs |
| Vector memory | No | 1 (the default model's number) | Unknown: the 4-SIMD run gave invalid numbers |
| Scalar memory | No | 1 (the default model's number) | Unknown: the 4-SIMD run was limited by its wait instruction |

Also not measured: whether a SIMD caps how many instructions it issues per
cycle in total. Two at once (vector and scalar) ran at full speed.

Issue cycles come from the timing model
(`ScheduleGraph::SetIssueCyclesFromSchedModel`). Under the default timing model
(no `timing_model` in misched.txt), every gfx906 instruction takes 1 issue
cycle, so one wave's schedule length is unchanged (dfs_test's assembly is
identical). `min_adjusted_length`'s issue time does change: the busiest unit's
instruction count instead of all instructions.

## Not modeled yet

Facts 3 and 4: waits that depend on what the next instruction is.
