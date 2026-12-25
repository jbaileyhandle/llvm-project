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

For the proposed timing experiments, start with the three measurements
below and then see [how to use them in mean value analysis](#using-measured-service-times-in-mean-value-analysis).
The intervening sections explain the two rules tested on the saved data.

## Three measurements for each instruction

Hier needs to answer two questions. How long does one wave take to
execute a particular instruction order? How frequently can waves finish
when several of them compete for the same hardware? The first question
requires **latency and issue delay**. The second also requires **service
time**.

| Measurement | Question | Proposed gfx906 experiment |
|---|---|---|
| Dependency latency | How soon after this instruction issues can another instruction use its result? | Time a chain in which each operation needs the previous result. For loads, each result supplies the next address. |
| Issue delay | How soon can this wave issue independent work? | Measure the extra time to insert the instruction before 64 independent vector adds in one wave. |
| Service time | How much of a unit's capacity does one operation consume? | Divide elapsed clocks by the number of independent operations completed on that unit. Check that doubling from four to eight waves per compute unit leaves the rate stable. |

Record all three in **GPU clocks**. The [existing gfx906 timing
model](AMDGPUIssueCyclesDesign.md) uses four GPU clocks per Hier cycle.
The [GCN hardware](https://gpuopen.com/learn/gcn-memory-coalescing/)
has four SIMD vector units per compute unit (CU). A full-rate vector add
takes four clocks per wave on one SIMD. Four SIMDs can collectively
complete one such add per clock. The clock conversion and the number of
units are separate facts.

The issue experiment estimates one fixed delay with a vector add as
the next instruction. Keep the same wait in both versions of a load
test. If it still stalls after the adds, the difference includes part
of the load latency. For vector load throughput, use a small, warmed,
coalesced working set and verify that extra loads cause negligible L2
traffic. This estimates the capacity of the local memory path including
L1. A throughput measurement alone cannot tell us how long the hardware
holds a particular request, or split its cost across multiple units.

### From an instruction order to one wave's length

Start the wave at clock zero. For each instruction in order, wait until
both the wave and the instruction's inputs are ready. Use unscaled
latencies when scoring the finished schedule.

```text
start = max(next issue clock, ready clocks of all inputs)
idle clocks added = start − next issue clock
result ready = start + dependency latency
next issue clock = start + issue delay
```

Suppose a load has latency 100, issue delay 4 and service time 16.
These are illustrative GPU clocks. An independent add takes four clocks
to issue. With two such adds between the load and its first use, the
wave issues the load at 0 and the adds at 4 and 8. It can issue again
at 12, but the result arrives at 100. The wave stalls for **88 clocks**.
With no intervening adds it would stall for 100 − 4 = 96 clocks.
The 16 clocks of service do not advance this timeline a second time.

For a region, **L** ends after the last issue delay or when the last
required live-out value becomes ready, whichever is later. A live-out
value is a result needed beyond the region. Count each instruction's
issue delay once, even if it uses two units. The remaining time in L
is **B**, the dependency stalls including any final wait for live-outs.

The [length tracker](../lib/Target/AMDGPU/HierarchicalScheduler/ScheduleLengthTracker.cpp)
also schedules synthetic entry and exit nodes. Exclude their artificial
work when predicting throughput, but preserve the result-ready times.
For example, [`AddLiveOutLatencyEdges`](../lib/Target/AMDGPU/HierarchicalScheduler/ScheduleGraph.cpp)
subtracts one **Hier cycle** from a live-out latency because the exit
itself takes one. A load issued at cycle 0 with latency 100 can therefore
start the exit at 99 and finish at 100. Dropping the exit cycle without
restoring the latency would give 99. An instruction with no recorded
hardware unit can still take time to issue.

In Hier, dependency latencies live on graph edges. Each
[`ScheduleNode`](../lib/Target/AMDGPU/HierarchicalScheduler/ScheduleGraph.h)
exposes the issue delay through `GetCyclesUntilNextIssue()` and the
modeled costs on individual units through `GetUnitIssueCycles()`.
`ScheduleGraph::GetTotalIssueCyclesByUnit()` sums the latter. The
tracker's `GetCurrentCycle()` and `GetTotalBubbles()` include the
effects of graph boundaries. Subgraph proxies consume no cycles.

### From service times to work per wave

For each unit, add the service times of all operations that use it.
For example, ten loads needing 16 clocks each impose 160 clocks of
service demand on the shared vector memory unit. The load count is
the number of visits. The 16 is the service time per visit. Their
product is the demand per wave. When operations differ in width or
cost, sum their individual demands.

For a whole kernel, multiply each region's measurements by its estimated
executions per wave and add them. Use the same weights for all quantities.
For instance, suppose the following costs already reflect each SIMD’s
share of capacity. An entry region uses 30 vector and 10 scalar cycles.
A loop body uses 10 vector and 30 scalar cycles twice. The totals are
50 vector and 70 scalar. The busiest unit needs 70 cycles. Taking the
largest count in each region before adding would give 30 + 2 × 30 = 90
and would miss the possibility of concurrent vector and scalar work.

That comparison requires a common scope. The busiest-unit rule predicts
one SIMD's completion interval. If all four SIMDs run the same kernel
at the same rate, each has a quarter of a shared unit's capacity.
For this rule, **D[u]** is demand on unit u per wave multiplied by four
for shared units, unchanged for a private vector unit. The full-CU
queueing model below counts all four SIMDs' requests explicitly and
uses the original service times. Multiplying by four there as well
would charge for sharing twice.

### How the saved study measured these quantities

The following benchmark results use the original Hier cycles and
recorded region lengths, including synthetic nodes. They predate the
proposed experiments. For example, the [measured gfx906 timing
model](AMDGPUMeasuredTimingModel.md) gives `GLOBAL_LOAD_DWORDX2` a
one-cycle issue delay, 16 cycles of one SIMD's share of vector memory
throughput and a result latency of 155 cycles.

The study took D[u] from per-unit costs already expressed per SIMD.
It assigned each instruction's issue delay to one issue category
**I[u]** or to **F** for unclassified time. A scalar load counted once
on the scalar issue path. Thus `L = B + F + sum(I[u])` in the saved
data. Adding the same delay to every unit an instruction uses would
break that identity.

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

## Using measured service times in mean value analysis

The saved study asked how long a wave waits **to issue**. To estimate
contention for the units themselves, put the measured service demand
at each queue instead. The study also tried this with the old per-SIMD
costs for one class of waves. It did not test new measurements or the
full-CU model below.

### One class of waves

First consider waves that can all visit the same units. Let S[u] be
the total service demand per wave on unit u, in GPU clocks. In a closed
queueing model a wave is either at one queue or spending time outside
all queues. Call that outside time **Z**, often called think time.

Start with zero waves at each unit. At each population n from 1 through
the number of resident waves, calculate the following quantities.

```text
R[u] = S[u] × (1 + Q[u] from the previous population)
time per wave = Z + sum(R[u])
T = time per wave / n
Q[u] = R[u] / T
```

R[u] includes service and waiting. Q[u] counts waves waiting or being
served on average. At n = 1 there is no queueing, so matching the
single-wave length requires `Z = L − sum(S[u])`.

Consider the first 100 clocks of the load example with two adds.
Suppose the two adds require eight clocks of vector service in total.
The serial queueing model assigns 16 clocks to memory and eight to the
vector unit. That leaves **Z = 100 − 16 − 8 = 76 clocks**. Using the
88 idle clocks in the example for Z would predict 112 clocks for one wave.
The extra 12 are exactly the difference between the load's service
time and its issue delay.

With one wave the mean queue populations are 16/100 and 8/100. With
two waves the model predicts memory residence of 16 × 1.16 = 18.56
and vector residence of 8 × 1.08 = 8.64 clocks. The interval between
completions is (76 + 18.56 + 8.64) / 2 = **51.6 clocks**.

This choice of Z preserves the one-wave total when service fits inside
L. It does not establish that the wave really stops during service.
If simultaneous work on several units makes the sum exceed L, no
nonnegative Z can reproduce that timeline. Flag the case instead of
silently setting Z to zero. Recheck the scope of each service time
before concluding that overlap is the cause.

### Multi-class MVA for one CU

Two waves on different SIMDs use separate vector units, but they
compete for the same vector memory unit. Give each SIMD its own
class of waves and its own vector queue. Use one queue each for the
shared scalar, scalar memory, vector memory and local data share (LDS)
resources. A wave has zero demand on the other three vector queues.
Use the same schedule length and outside time for all four classes
when they run the same code. Each shared queue receives the original
per-wave service demand, with no multiplier for the number of SIMDs.

For example, at two resident waves per SIMD the population is
`(2, 2, 2, 2)`. To find the wait for a wave from SIMD 0, ask how many
waves it would find at each unit with that wave removed. This requires
the queue counts at `(1, 2, 2, 2)`. Repeat for each class that has waves.

Why can't we add one wave at a time in round-robin order? Consider
just two SIMDs at `(2, 1)`. A wave from the first competes with the
waves in `(1, 1)`. The sole wave from the second competes with those
in `(2, 0)` and has its private vector unit to itself. Both waits
contribute to the population of the shared memory queue at `(2, 1)`.
One path through the populations would omit one of them.

Let n[c] be the number of waves in class c. For each active class and
unit, let A[c,u] be the mean **total** population of that unit with one
class-c wave removed. S[c,u] is the demand per wave of class c on
unit u. Z[c] is that class's time outside the queues. Use the following
[multi-class MVA equations](https://www.sce.carleton.ca/rads/lqns/ExamplesCollection/ex5ReplicatedBusinessSystem/al-omari-performancemodelingofreplicationtechniques.pdf#page=40).

```text
R[c,u] = S[c,u] × (1 + A[c,u])
X[c] = n[c] / (Z[c] + sum over units of R[c,u])
Q[c,u] = X[c] × R[c,u]
```

For the exact recurrence, start with empty queues. For each population
and active class c, sum Q over all classes at the smaller population
with one fewer wave of class c to get A[c,u]. A class with no waves
contributes zero.

X[c] is the completion rate on SIMD c. Add the four rates to get
the CU rate. With equal populations and identical work, the average
interval **per SIMD** is `4 / sum(X[c])`. For example, one completion
every 20 clocks across the CU means one every 80 clocks per SIMD.

### Approximating the queue lengths

Exact multi-class MVA for this queueing model can reuse each smaller
population once. At ten waves per SIMD there are up to 11⁴ = 14,641
population vectors including zero, before exploiting symmetry. These
are intermediate calculations for one schedule. We still compile only
the occupancy targets we want to compare.

The [Bard–Schweitzer approximation, equation 2.4](https://www.sce.carleton.ca/rads/lqns/ExamplesCollection/ex5ReplicatedBusinessSystem/al-omari-performancemodelingofreplicationtechniques.pdf#page=41)
works at the requested population alone. Suppose two waves from SIMD 0
contribute an average of 0.6 waves to a shared queue. Estimate that
removing one leaves 0.3. Leave the contributions from the other SIMDs
unchanged.

1. Estimate Q[c,u] from the equations above with no waiting.
2. For every active class, estimate
   `A[c,u] = sum over classes of Q[*,u] − Q[c,u] / n[c]`.
3. Recompute R, X and Q for all classes from those estimates. Repeat
   until the rates and queue lengths stabilize. Flag nonconvergence.

This saves the work of solving smaller populations. It still assumes
that each wave visits only one queue at a time. Compare its predictions
with exact multi-class MVA on the same inputs to isolate the error from
the approximation. Neither calculation resolves overlapping service.

## Deferred work on asynchronous contention

The open question is how to model a wave that submits a request, keeps
issuing instructions while the request waits and receives service, and
stalls only if the queue fills or a result arrives too late. The measurements
above let us compare the selection rules while this question remains open.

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
