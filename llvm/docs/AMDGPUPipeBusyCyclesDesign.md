# HierarchicalScheduler: counting how long each pipe stays busy

Status: plan (2026-12-08). Step 2 of the measured timing model work; step 1
(the `timing_model=measured` numbers) is merged. Agreed with the user on
2026-12-08 before implementation. If the code later differs, see
`ScheduleLengthTracker.h`; this file is not kept in sync.

## The problem

HierarchicalScheduler's length model gives every instruction one cycle: the
next instruction can start one cycle later (unless it waits for a result).
The measured timing model says some vector instructions keep the vector ALU
busy longer: `v_fma_f64` 4 cycles, `v_rcp_f64` 8. Two independent
`v_fma_f64` can't start 1 cycle apart; they start 4 apart.

The trap: the GPU has several pipes (vector ALU, scalar ALU, LDS, vector
memory, ...), and a busy pipe only blocks instructions that need that pipe.
While a `v_sqrt_f64` keeps the vector ALU busy for 8 cycles, the wave can
still issue a load. So busy cycles must NOT be summed over all instructions
into one total. They are counted per pipe.

(Measured since: true across waves, not within one wave. See "Measured
outcome" below.)

One limit does apply across pipes: a wave issues its instructions in program
order, at most one per cycle. So the load gets through during the
`v_sqrt_f64` only if it comes before the next vector instruction in the
order. A vector instruction waiting for the busy vector ALU holds up every
instruction behind it. Putting the load first is the scheduler's job.

Units: one cycle = 4 GPU clocks, the time a full-rate vector instruction
keeps the vector ALU busy.

## Facts the plan relies on, and how they are checked

Measured on the Radeon VII with the `gfx906_op_timing` programs before step 2
is built (results in that repo's README):

1. A load, an LDS instruction, or a scalar instruction issued right after a
   long vector instruction starts without waiting for the vector ALU.
2. A vector instruction placed between them makes the later instruction
   wait (in-order issue).
3. Whether LDS and scalar-memory instructions block each other (the timing
   model puts both on one unit, HWLGKM).
4. Whether a 32-bit transcendental (`v_rcp_f32`, 4 cycles) blocks ordinary
   vector instructions (same pipe) or not.

If a measurement contradicts this plan, the plan changes before the code.

### Measured outcome (2026-12-08)

`pipe_timing.cu` (one wave) and `wave_overlap.cu` (two waves on one SIMD);
numbers in the gfx906_op_timing README.

1. False within one wave, true across waves. A wave alone issues nothing while
   its own `v_sqrt_f64` (8 cycles) runs: `sqrt ; 4 s_add` takes 12 cycles,
   not 8, and the same for an LDS read, a global load or a scalar load after
   the sqrt. A second wave on the same SIMD issues scalar, LDS and memory
   instructions at full speed meanwhile; only its vector instructions wait.
   Two waves each running `sqrt ; 4 s_add` take 16 cycles per update each:
   the vector ALU's 2 x 8, not 2 x 12.
2. Moot, given 1.
3. LDS reads and scalar loads don't block each other. The measured model now
   gives scalar loads their own unit (step 1).
4. Same pipe: `v_rcp_f32 ; 2 v_add_f32` takes 4 + 2 cycles.

Other waits found, all per wave (another wave on the SIMD is not slowed):

- After a vector instruction that writes a scalar register (`v_cmp`,
  `v_readfirstlane`, the carry of `v_add_co_u32`), the wave's next scalar ALU
  instruction waits until 5 cycles after it started, even one that doesn't
  read that register.
- A vector instruction waits until 4 cycles after the wave's last LDS or
  global-memory instruction started.
- An LDS instruction holds its wave 1 cycle per vector register it reads.

What this means for the plan:

- The per-pipe busy counts are right for what waves share. The occupancy
  score's `max(count, busiest unit)` per wave times the waves matches the
  two-wave run (2 x 8 = 16).
- The length tracker models one wave, and there it is optimistic: it lets
  scalar, LDS and memory instructions start during the wave's own long vector
  instruction. Measured, they wait. A possible change, NOT made (the user
  decides): a vector instruction holds the wave for its busy cycles,
  `current_cycle = start(N) + busy(N, HWVALU)`. The lower bound's first term
  and the graph floor would then count each vector instruction's busy cycles
  instead of 1. (Since made, 2026-12-09: see `GetWaveHoldCycles` in
  ScheduleGraph.h and the class comment of ScheduleLengthTracker.h.)
- The three per-wave waits above aren't modeled. (Since changed,
  2026-12-09: the last two are now memory instructions' holds under
  `timing_model=measured`; see `MeasuredMemoryHoldCycles` in
  ScheduleGraph.cpp.)

## Where the numbers come from

Each instruction's timing class lists the timing model's units it uses (its
"processor resources": HWVALU, HWSALU, HWLGKM, HWVMEM, HWBranch, HWExport)
and, for each, how many cycles it keeps that unit busy (`ResourceCycles`,
1 when not set). In C++ these are the `MCWriteProcResEntry` records of the
instruction's `MCSchedClassDesc` (`ProcResourceIdx`, `Cycles`).

- The graph stores, per scheduling-unit node, the list of (unit, busy cycles)
  pairs. Usually one pair; a few instructions list two units.
- Entry/exit sentinels and subgraph proxies use no unit.
- Instructions that emit no machine code (meta instructions) still get
  whatever their class says; that is the in-tree behavior too.

Each pipe is one of the model's units. The model is the single source of
truth: when a new measurement says, e.g., LDS instructions keep the LDS busy
2 cycles, the number goes in the model and the scheduler picks it up.

## Length tracker (ScheduleLengthTracker)

(Since changed, 2026-12-09: no per-unit state; each instruction holds the
wave instead. See the class comment of ScheduleLengthTracker.h.)

State added: `unit_free_cycle_[u]`, the first cycle unit u can start a new
instruction (0 at the start).

Scheduling node N:

    start(N) = max( current_cycle,                       // in-order, 1 per cycle
                    max over scheduled predecessors P:   // results ready
                        cycle(P) + max(latency(P->N), 1),
                    max over N's units u:                // its pipes free
                        unit_free_cycle_[u] )
    for each unit u of N:  unit_free_cycle_[u] = start(N) + busy(N, u)
    current_cycle = start(N) + 1

Bubbles are counted as now: `start(N) - current_cycle` before the update.
Undo: the step record saves the previous `unit_free_cycle_` of N's units.

Kept as is: `IssueSlotsConsumed()` stays 1. It is the in-order issue slot,
which every instruction takes regardless of pipe. Edge weights in the
critical paths (`max(latency, 1)`) stay too: a busy pipe delays only
instructions on that pipe, so it is not a property of the edge.

## Lower bound during search (GetLengthLowerBound)

(Since changed, 2026-12-09: no per-unit term; see `GetLengthLowerBound` in
ScheduleLengthTracker.h.)

Today: `max(current_cycle + unscheduled count, max over scheduled n of
(cycle(n) + cp_from_exit(n) + 1))`. Added, per unit u:

    unit_free_cycle_[u] + remaining_busy[u] - max_busy[u] + 1

- `remaining_busy[u]`: total busy cycles of the unscheduled instructions
  that use u, updated on Schedule/Unschedule.
- Why it holds: those instructions take turns on u, so the last of them
  starts no earlier than `unit_free_cycle_[u] + remaining_busy[u] -
  busy(last)`, and the length is at least that start + 1. `max_busy[u]`
  (the largest busy count among u's instructions in the graph) stands in
  for `busy(last)`, which is not known yet.
- Only applied when `remaining_busy[u] > 0`.

The per-node earliest/latest cycle windows (`min_schedule_cycle`,
`max_schedule_cycle`) are unchanged; they ignore pipe contention, which
only makes real schedules longer, so they stay valid bounds.

## Graph length floor (ScheduleGraph::GetGraphLengthFloor)

(Since changed, 2026-12-09: no per-unit term; see `GetGraphLengthFloor` in
ScheduleGraph.h.)

Today: `max(scheduling units, critical path + 1)`. Added: per unit u,
`total_busy[u] - max_busy[u] + 1`, by the same argument with nothing
scheduled. The floor feeds the length search's stopping test and the
reports (`floor=` in the logs, memory viz, ideal-time analysis).

## Occupancy score (min adjusted length)

Today: `score = max(issue_floor, residency_floor)`, where `issue_floor`
sums each region's instruction count (times its weight). Change: each
region contributes `max(instruction count, max over units of total busy
cycles)`. With several waves on a SIMD, the waves share the vector ALU, so
a region can't average less than its vector-ALU busy time per wave.

## Behavior under the in-tree model

Every unit's busy count is 1 in the in-tree gfx906 model (MFMA units would
differ, but the tracker already rejects them). Then `unit_free_cycle_[u]`
never exceeds `current_cycle`, each added bound is at most the instruction
count, and the occupancy term is unchanged. So schedules without
`timing_model=measured` must be identical; check dfs_test's assembly.

## Tests

(Since changed, 2026-12-09: see `RunWaveHoldShakedown` in Shakedowns.cpp.)

- Shakedown, small graph: two independent 4-cycle vector instructions and a
  load. Order (fma, fma, load) has length longer than (fma, load, fma); the
  load does not wait for the vector ALU when it comes second; the second fma
  starts 4 cycles after the first.
- Undo: Schedule/Unschedule restores `unit_free_cycle_` and the lower bound.
- The lower bound never exceeds the final length in random orders.
- dfs_test assembly identical under the in-tree model; a f64-heavy kernel
  (e.g. grrt) gets a higher floor under `timing_model=measured`.

## Open questions (for the user, not decided here)

- Several waves: the hardware issues up to one instruction per category per
  cycle from different waves (see `HwPipeClass.h`), so across waves the
  "all instructions share one port" part of `issue_floor` may be too strict.
  This plan keeps it, because changing it changes the in-tree behavior.
- If LDS and scalar memory turn out not to block each other, the timing
  model's shared HWLGKM unit should be split; that is a model change.
  (Measured: they don't. Split in the measured model, 2026-12-08.)
- A region ends while the vector ALU may still be busy; the next region's
  first vector instruction would wait. Not modeled (regions are scheduled
  separately).
