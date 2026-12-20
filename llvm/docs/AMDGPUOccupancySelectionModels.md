# Choosing occupancy when waves compete for execution units

A short schedule may require so many registers that only two waves fit on
a SIMD. A longer schedule might fit six. Which one finishes more waves in
the same time? The [vector tier scheduler plan](AMDGPUVectorTierSchedulerPlan.md)
proposes estimating the time between successive wave completions on one
SIMD. Call that interval **T**. A smaller T means higher throughput.

The busiest execution unit sets a lower bound on T. Other units can still
delay a wave on its way to that unit. This report compares two ways to
estimate that delay and examines what happens when memory requests keep
using a resource after the wave has moved on.

**The main finding is about ties.** On 125 saved occupancy sweeps, the
two rules below chose different schedules 31 times. In 27 of those cases
the second rule scored both choices exactly alike. Most of the observed
difference came from how we broke ties. The evidence for modeling
contention on secondary units is much thinner than the 31 changes suggest.

## What to measure in a finished schedule

Consider one `GLOBAL_LOAD_DWORDX2` under the
[measured gfx906 timing model](AMDGPUMeasuredTimingModel.md). Hier allows
the wave to issue its next instruction one cycle later. The load consumes
16 cycles of the SIMD's share of vector memory throughput. An instruction
that uses the result may have to wait 155 cycles. These numbers answer
three different questions.

| Measurement | Question | Where Hier records it |
|---|---|---|
| Wave issue time | When can this wave issue another instruction? | `ScheduleNode::GetCyclesUntilNextIssue()` |
| Unit busy time | How much throughput does the instruction consume on each unit? | `ScheduleNode::GetUnitIssueCycles()` |
| Dependency latency | When can a dependent instruction issue? | Latencies on the schedule graph's edges |

The [length tracker](../lib/Target/AMDGPU/HierarchicalScheduler/ScheduleLengthTracker.cpp)
advances the wave by its issue time. If the next instruction still has
unavailable inputs, the tracker counts the extra cycles as bubbles.
Measure the final order with unscaled latencies. For each region, retain
the following values before freeing its graph.

- **L** is the length of one wave's schedule, from `GetCurrentCycle()`.
- **B** is the time the wave spends idle, from `GetTotalBubbles()`.
- **I[u]** is the wave issue time charged to issue category u. Charge
  each instruction once. For example, a scalar load issues through the
  scalar path even though it also uses scalar memory.
- **D[u]** is the total busy time on unit u, from
  `ScheduleGraph::GetTotalIssueCyclesByUnit()`. Count every unit the
  timing model lists for an instruction.
- **F** accounts for issue time with no modeled hardware unit. For
  example, the tracker advances one cycle for each synthetic entry and
  exit node. Preserve these cycles in L without inventing a hardware
  queue for them. Subgraph proxies consume no cycles.

The accounting check is `L = B + F + sum(I[u])`. In particular,
`L - sum(D[u])` does **not** measure idle time.

For a whole kernel, multiply each region's measurements by its estimated
executions per wave and add them. Use the same weights for all quantities.
For instance, if an entry region uses 30 vector and 10 scalar cycles and
a loop body uses 10 vector and 30 scalar cycles twice, the totals are
50 vector and 70 scalar. The busiest unit needs 70 cycles. Taking the
largest count in each region before adding would give 30 + 2 × 30 = 90
and would miss the possibility of concurrent vector and scalar work.

### How the busiest unit can require more cycles than the schedule

The vector-tier build of `hypterm-3` at target three issues four global
loads at cycles 52, 53, 54 and 55. The main region has 69 loads and five
stores of two 32-bit words per thread. Each costs 16 vector memory cycles.
That makes 74 × 16 = 1,184 busy cycles in a region of length 968.

The entry region executes once and the main region has estimated frequency
0.5 relative to entry. The saved timeline gives these totals per wave.

| Quantity | Calculation | Cycles |
|---|---|---:|
| Schedule length | 44 + 0.5 × 968 | 528 |
| Vector memory busy time | 0.5 × 74 × 16 | 592 |
| Wave issue time for those memory operations | 0.5 × 74 × 1 | 37 |
| All classified wave issue time | 296.5 vector + 25 scalar + 37 vector memory | 358.5 |
| Other issue time in the offline reconstruction | 17.5 | 17.5 |
| Idle time | 528 − 358.5 − 17.5 | 152 |

The wave can submit requests faster than the shared unit can serve a
steady stream of them. The 16-cycle cost assumes the four SIMDs share
the unit as in the throughput measurement. It does not require a wave to
wait 16 cycles before issuing another load. Retain both 528 and 592.
Replacing the recorded length with 592 would add 64 fictitious cycles
to the wave's timeline.

## Rule 1. Estimate utilization of the busiest unit

Let D be the largest kernel-wide D[u]. Let N be the estimated number of
resident waves per SIMD that the candidate can support, accounting for
the kernel's limiting region and launch constraints. A requested occupancy
of four can produce a schedule that actually fits six.

For integer N and 0 < D ≤ L, assume each wave is at an independently
sampled position in its schedule. A wave leaves the busiest unit free a
fraction 1 − D/L of the time. The probability that all N leave it free
is (1 − D/L) raised to N. Treat the remaining fraction U as useful busy
time. Each wave needs D busy cycles, so the interval between completions
is D divided by that fraction.

```text
U = 1 − (1 − D/L)^N
T = D / U
```

When D ≥ L, the study uses T = D because the unit is already at its
modeled capacity. When D = 0, use the limit T = L/N. These cases keep the
raw measurements intact. The capacity bound follows from counting work.
The estimate of how often waves fill each other's gaps depends on the
independence assumption.

Why not add the utilization estimates? If a wave actually completes every
75 cycles and requires 60, 30 and 10 cycles on three units, useful
utilization must average 80%, 40% and 13.3% respectively. All three
follow from the same completion rate. For fixed work, any fixed positive
weighted sum of those actual utilizations ranks candidates identically.
Independent request probabilities can disagree because waiting at one
unit changes when a wave reaches the others.

## Rule 2. Estimate waiting at each issue path

[Mean value analysis](https://www.cs.rochester.edu/u/sandhya/csc173/notes/10_queueing.pdf#page=3)
(MVA) estimates waiting in a system with a fixed number of customers
circulating through queues. Model each resident wave as a customer.
When a wave finishes, another takes its place. Each issue category has
one queue. A wave can wait on its own dependencies without occupying any
queue. This is an approximation to GPU execution. Actual instructions
arrive in correlated sequences and have different service times.

Start with empty queues. For each population n from one through N, use
the average number of waves waiting or receiving service at each queue
with n − 1 waves present. Call this number Q[u]. Under the queueing
model, the arriving wave expects that much work ahead of it, in units
of its own average service requirement.

```text
R[u] = I[u] × (1 + Q[u])
wave residence time = B + F + sum(R[u])
T_issue = wave residence time / n
Q[u] = R[u] / T_issue
```

R[u] includes both issue and waiting time at that queue. The final line
uses Little's law. For example, if a wave spends 96 cycles at a queue
and a wave finishes every 73 cycles, that queue contains 96 / 73 = 1.32
waves on average. Use the updated counts for the next population.

Once the calculation reaches N, enforce the resource throughput bound.

```text
T = max(T_issue, D)
```

Keeping the bound outside the recurrence lets the queues describe the
wave's issue sequence. It also means that this rule cannot predict how
backlogged memory requests delay their consumers before bandwidth becomes
the limiting factor.

### A two-wave example

Suppose L = 100 and three units require 60, 30 and 10 issue cycles.
There are no idle cycles. With one wave, T is 100 and the mean queue
populations are 0.6, 0.3 and 0.1. With two waves, the predicted times
are 60 × 1.6 = 96, 30 × 1.3 = 39 and 10 × 1.1 = 11. Each wave takes
146 cycles. Two waves complete every 146 cycles on average, so T = 73.

Now move ten cycles of work from the second unit to the third. The
busiest unit still needs 60 cycles. MVA predicts
(96 + 20 × 1.2 + 20 × 1.2) / 2 = 72 cycles per completion.
The busiest-unit rule predicts 60 / (1 − 0.4²) = 71.43 in both cases.

## What changed on the saved benchmarks?

The December 2026 study in the `reorder_test_cases` repository saved
compiler timelines and GPU measurements under
`investigations/2026_12_13_second_opinion`. These comparisons reuse
those measurements. They do not measure a new LLVM implementation.

An initial experiment fed resource busy times directly into MVA. It
required total resource work to fit inside L. That failed for 78 of
435 schedules, leaving only 89 complete sweeps. Four choices changed
on that subset, including faster choices in `hotspot3D` and
`quant3MatMul`. **Neither of those improvements carried over to the
issue-based calculation below.**

The modified calculation uses all 435 candidates. Each of the 125
sweeps compares distinct binaries for one kernel under one scheduler.
Within a sweep, retain the highest requested target on exact ties.

| Comparison with the busiest-unit choice | Sweeps |
|---|---:|
| MVA selected the same binary | 94 |
| MVA gave both binaries the same score at the resource bound | 27 |
| MVA predicted a strictly shorter interval for its choice | 4 |

The four strict preferences represent two pairs of binaries. Both vector
tiers and two passes produced each pair. On `rtm8-1`, changing from target
three to four gave 1,040,754,233 / 1,007,553,211 = 1.0330× measured
speedup, within the study's repeat variability. On `degrid-1`, changing
from target two to five gave 14,650,118,194 / 15,039,945,905 = 0.9741×,
a slowdown. Modeling only the largest issue queue while keeping the same
resource bound reversed these four decisions and no others.

### Why the two schedules for `lsqt-8` tied

The MaxOccupancy schedule for target three was faster on the GPU.
The busiest-unit rule picked it. Issue-based MVA also favored it until
we applied the throughput bound. All predicted intervals below are in
cycles per completed wave.

| Measurement or prediction | Target 3 | Target 4 |
|---|---:|---:|
| Waves the schedule could accommodate per SIMD | 3 | 6 |
| Single-wave length L | 4,138.88 | 10,510.41 |
| Time spent issuing vector memory instructions per wave | 168.19 | 168.19 |
| Vector memory unit (VMEM) busy time per wave | 2,445.47 | 2,445.47 |
| Busiest-unit rule | 2,625.28 | 3,072.67 |
| Issue-based MVA before the bound | 1,863.19 | 2,077.21 |
| Issue-based MVA after the bound | 2,445.47 | 2,445.47 |
| MVA using full unit busy times as service demands | 2,761.53 | 2,769.14 |

MVA accounts for both service and waiting. Which service we model
matters. At target three, the queue for issuing VMEM instructions has
168.19 cycles of service per wave. MVA predicts 12.41 more cycles of
waiting to issue. The resulting 1,863.19 cycles per completion describes
how fast waves could issue their instructions. It says nothing about
whether VMEM can service those requests at that rate.

Enforcing `T = max(T_issue, D)` raises both predictions to 2,445.47.
Returning exactly D implies the unit is busy 100% of the time. That
assumption comes from using the throughput bound as our prediction
whenever it dominates. The busiest-unit rule instead estimates that
VMEM is busy 93.2% of the time at target three and 79.6% at target four.
Neither figure is a measured utilization.

The last row reruns MVA with each unit's busy time as its service
demand and `L − sum(D[u])` as the time outside the queues. At target
three, VMEM service now takes 2,445.47 cycles per wave and the model
adds 3,091.11 cycles of waiting for VMEM. This calculation favors the
faster schedule, but it assumes the wave waits for service to finish
before it can do other work. For an asynchronous load the wave can
continue issuing independent instructions. The same calculation would
require negative time outside the queues in the `hypterm-3` example.

The saved sweep broke the tie in favor of target four. Its measured
speedup relative to target three was 14,375,022,246 / 17,384,795,408
= 0.8269×. The scores explain the selection. They cannot establish why
the GPU ran the two schedules at different speeds.
A sweep that simply preserves the first minimum will silently change
behavior if its direction changes.

### Whole-benchmark speedup

Here each kernel can also retain its scheduler's ordinary build, which
wins exact ties. Sum the chosen kernels' measured cycles within each
benchmark. Divide ordinary MaxOccupancy's total by that sum, then take
the geometric mean across all 40 benchmarks. Both columns include the
scheduler's own effect. Compare across a row to isolate target selection.

| Scheduler | Busiest unit | Issue-based MVA |
|---|---:|---:|
| MaxOccupancy | 1.0387× | 1.0379× |
| Hier | 1.0780× | 1.0791× |
| Vector tiers | 1.0985× | 1.0994× |
| Two passes | 1.1010× | 1.1023× |

For vector tiers the ratio between columns is about 1.00084×. The
small difference and the prevalence of ties give little reason to
prefer one model yet.

### How to reproduce the estimates

Use the candidate lists and launch estimates from `predict.py` and the
per-unit costs from `static_features.py`. For consecutive entries in
the raw `schedule_length_viz` timeline, subtract the bubbles before the
second entry from the difference in issue cycles. The remainder is the
first entry's wave issue time. End the final entry at the region length.
Use the block frequencies from `memory_viz`. Assign scalar loads to the
scalar issue queue and place entries without a recognized opcode in F.
Check that classified issue time, other issue time and recorded bubbles
sum to the raw length. The compiler can use its actual scheduling
classes instead of reconstructing them from opcode text.

The offline study interpolates T between neighboring integer wave counts
when launch constraints give a fractional N of at least one. Below one,
the modified rule uses max(D, L/N). No sweep-only comparison had N below
one. The busiest-unit reference keeps the earlier study's convention of
max(D, L)/N below one.

## Deferred work on asynchronous contention

The open question is how to model a wave that submits a request, keeps
issuing instructions while the request waits and receives service, and
stalls only if the queue fills or a result arrives too late. The first
implementation can collect issue time and resource busy time separately
and compare the two selection rules without resolving this question.

Consider a load issued at cycle zero with a modeled result latency of
155 cycles. An extra 30 cycles of waiting moves its result to cycle 185.
How much of that delay reaches the consumer depends on the schedule.

| Consumer ready from all other inputs | Original issue | Delayed issue | Added stall |
|---:|---:|---:|---:|
| 100 | 155 | 185 | 30 |
| 170 | 170 | 185 | 15 |
| 200 | 200 | 200 | 0 |

The slack is the original consumer issue cycle minus the original
result-ready cycle. For extra queueing delay W, the local stall is
max(0, W − slack). If W varies, average this expression over possible
delays. A delay that occurs only occasionally can exceed the slack even
when the average delay fits.

Two approaches could supply W.

1. **Estimate a backlog distribution for each resource.** Given T and
   the request count per wave, estimate the arrival rate. In each cycle,
   remove up to one cycle of outstanding work and add the work brought
   by new requests. A probability model for arrivals then gives a
   distribution over backlog sizes. The rate alone cannot distinguish
   a burst of loads from equally spaced loads. A finite queue also
   requires a rule for delaying the issuing wave when the queue fills.
2. **Simulate memory events for several waves.** Advance directly between
   requests, instructions that must wait for their results, and wave
   completions. Retain the intervening issue time. This preserves bursts
   and dependencies but requires a way to connect regions across branches
   and loop iterations. Execution frequencies alone do not specify that
   order.

Either approach must distinguish extra contention from delays already
included in measured latencies. It must also propagate delayed readiness
through dependencies. Two late loads feeding one add delay it until the
later result arrives. Summing both stalls would count overlapping time
twice. The aggregate measurements used by the first two rules lose this
information. A later experiment would need the individual requests,
their issue cycles and the dependencies that make instructions wait.
