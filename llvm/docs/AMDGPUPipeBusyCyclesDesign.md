# HierarchicalScheduler: instructions that take more than one cycle

HierarchicalScheduler estimates how long a region's schedule takes, to choose
between instruction orders. Its first model gave every instruction one cycle.
On gfx906 some take longer: `v_fma_f64` keeps the vector ALU busy 4 cycles,
`v_sqrt_f64` 8 (the `timing_model=measured` numbers). This doc says what was
measured about such instructions and how the scheduler accounts for them.

One cycle here is 4 GPU clocks: the time a full-rate vector instruction such as
`v_add_f32` takes, because a wave's 64 threads pass through the 16-lane SIMD in
4 groups.

## Terms

- **Wave**: 64 threads that issue one instruction stream, in program order.
  Several waves share one SIMD.
- **Pipe**: a hardware unit that runs one kind of instruction: vector ALU,
  scalar ALU, LDS, vector memory, scalar memory. The timing model calls them
  processor resources (`HWVALU`, ...).
- **Busy cycles**: how long an instruction keeps its pipe from starting another
  instruction (the timing model's `ResourceCycles`).
- **Hold**: how long an instruction keeps its own wave from issuing its next
  instruction.

## What was measured

On this machine's Radeon VII, with the programs in the gfx906_op_timing repo
(numbers in its README).

1. **A long vector instruction holds its wave.** While a wave's own
   `v_sqrt_f64` runs, the wave issues nothing, to any pipe: `v_sqrt_f64` then
   4 `s_add` takes 12 cycles, not 8.
2. **Across waves, the pipes are separate.** While one wave's `v_sqrt_f64`
   runs, a second wave on the same SIMD issues scalar, LDS and memory
   instructions at full speed. Two waves each running `v_sqrt_f64 ; 4 s_add`
   take 16 cycles per loop each: the vector ALU's 2 × 8, not 2 × 12.
3. **A memory instruction delays its wave's next vector instruction**: 4 cycles
   after an LDS read or a global load, 5–8 after an LDS write (3 + the vector
   registers it reads), 2 after a scalar load. The wave's next memory
   instruction can go sooner: back to back, `ds_read_b32` issues every 2 cycles
   and `global_load_dword` about every 1.
4. **A vector instruction that writes a scalar register** (`v_cmp` writing VCC)
   delays the wave's next scalar ALU instruction until 5 cycles after it
   started.

## Design

**One wave's schedule length** (`ScheduleLengthTracker`). Each instruction
starts when its wave is free and its inputs are ready, then holds the wave
(fact 1):

    start(N)      = max(current_cycle, max over predecessors P of cycle(P) + latency(P, N))
    current_cycle = start(N) + hold(N)

`hold(N)` is the instruction's busy cycles on the vector ALU, or 1 if it doesn't
use the vector ALU. The lower bound that prunes the search, and the graph's
length floor, add up the remaining holds. The pipes themselves aren't tracked
within one wave: for the vector ALU the hold covers it (fact 1); for the LDS,
see "Not modeled yet".

**Several waves** (the occupancy pass's `min_adjusted_length` estimate). The
waves on one SIMD share its pipes (fact 2), so per wave a region costs at least
its busiest pipe's total busy cycles:

    region cost = max(instruction count, max over pipes of total busy cycles)

Busy cycles and holds come from the timing model
(`ScheduleGraph::SetPipeBusyFromSchedModel`). Under the in-tree model,
schedules are unchanged (dfs_test's assembly is identical).

## Not modeled yet

- Facts 3 and 4, the delays before the wave's next vector or scalar
  instruction. Holding the wave for them would be wrong: the next memory
  instruction doesn't wait, so a run of loads would cost up to 4x too much. One
  option: a memory instruction sets the earliest cycle the wave's next vector
  instruction can start. Not decided.
- Two LDS instructions in a row from one wave: the second waits for the LDS to
  finish taking the first (4 cycles apart for `ds_read_b128`, 2 for
  `ds_read_b32`). The model starts it 1 cycle after the first.
- A region that ends while the vector ALU is still busy: the next region's
  first vector instruction would wait. Regions are scheduled separately.
