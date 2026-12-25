# Vector tiers in the AMDGPU hierarchical scheduler

The proposed pass in the hierarchical scheduler (Hier) starts independent
vector loads before issuing instructions that need their results. This lets
memory requests overlap, but each result needs registers until its last use.
If the registers would prevent enough waves from fitting, the scheduler
moves some loads later and tries again.

Two decisions happen at different scales. A **memory tier** groups instructions
within one scheduling region. The [tier edge policy](#tier-edge-policies)
determines which instructions must issue before instructions in later tiers.
Instructions outside the tiers remain free to move wherever dependencies allow.

An **occupancy target** specifies how many waves the kernel should
accommodate per SIMD (single instruction, multiple data unit). The first
implementation chooses tiers at one target. A later extension compares
whole-kernel schedules at several targets.

[Implementation sequence](#implementation-sequence) · [Search flow](#where-the-search-runs) · [Utilization model](#later-choose-a-target-by-predicted-utilization)

## Where the search runs

[RunHierarchicalScheduler](../lib/Target/AMDGPU/HierarchicalScheduler/ScheduleDAGHierarchicalScheduler.cpp)
already runs an occupancy pass before choosing between the ordinary length
pass and [minimum adjusted length](AMDGPUMinAdjustedLengthScheduler.md).
Add tiers as a third choice at that point. The C++ sketches follow the
[project coding rules](../AGENTS.md). They show the proposed
`vector_tiers` configuration field and helper functions alongside existing
LLVM calls. They omit initialization and optional passes.

```cpp
void RunHierarchicalScheduler() {
  const HierarchicalConfig& config = HierarchicalConfig::Get();
  RunMaximizeOccupancyPass();

  if (config.vector_tiers) {
    const int target = static_cast<int>(mfi_->getOccupancy());
    ApplyKernelSchedule(ScheduleKernelWithTiers(target));
  } else if (config.min_adjusted_length_config.enabled) {
    RunMinimizeAdjustedLengthPass();
  } else if (!config.skip_length_pass) {
    RunLengthPass();
  }
}
```

The first pass establishes the target and a starting order for each
region. Run it without the existing
`enforce_ideal_memory_tiers` option, which adds edges to every region graph.
Otherwise the very tiers we intend to relax could already have lowered the
target.

The occupancy search inside a trial answers a different question. **Can this
region meet the target with these tier edges?** If a trial falls short, change
the tiers while keeping the kernel target fixed. For example, if the first pass
reached six waves and the trial reached four, the next trial still aims for six.

## Find a feasible order, then shorten it

Start each selected load as early as its dependencies allow. Place every
direct user of its result at least one tier later. The first version selects
vector loads and FLAT loads, which can address more than one memory space.

Suppose loads A and B are independent and load C uses A's result as its
address. Ideally A and B issue in tier zero. C belongs in tier one. This lets
both requests start before the wave needs A. The occupancy search can reorder
instructions within the constraints before we give up that overlap.

The default `LoadTypes` selects vector and FLAT loads.
`RegionCandidate` stores one region's order and measurements.
`KernelCandidate` collects these results until the scheduler chooses a
whole-kernel order. A latency divisor of one keeps the single-wave
latencies intact for the utilization estimate.

```cpp
KernelCandidate ScheduleKernelWithTiers(int target) {
  SetOccupancyTarget(*mfi_, MF, target);
  const LoadTypes load_types{};
  KernelCandidate candidate;

  for (const RegionInfo& region : regions_) {
    WithRegionGraph(region, /*latency_divisor=*/1, [&](ScheduleGraph& base) {
      candidate.AddRegion(
          ScheduleRegionWithTiers(region, base, target, load_types));
    });
  }
  return candidate;
}

RegionCandidate ScheduleRegionWithTiers(const RegionInfo& region,
                                        ScheduleGraph& base, int target,
                                        const LoadTypes& load_types) {
  const auto& st = MF.getSubtarget<GCNSubtarget>();
  auto memory = MemoryGraph::Build(base, st);
  ScheduleTiers tiers = memory->GetIdealScheduleTiers(load_types);

  while (true) {
    auto trial = base.Clone();
    trial->EnforceMemoryTiers(tiers, st, MF);
    ScheduleConstructor order = trial->GetInputScheduleConstructor();
    if (!MeetsOccupancyAndSpillLimits(order, target)) {
      SearchForOccupancy(*trial, target, order);
    }
    if (MeetsOccupancyAndSpillLimits(order, target)) {
      return MinimizeLength(*trial, order, target);
    }

    const auto violation = FindPressureViolation(order, tiers, target);
    if (!RelaxTiers(*memory, tiers, violation)) {
      llvm::report_fatal_error(DescribeFailure(region, target, violation));
    }
  }
}
```

The proposed `SearchForOccupancy` updates `order` with the best schedule
found, even if it times out. Check that order before relaxing any tiers.
`RelaxTiers` updates the assignment and returns whether it made progress.

Run length search **once per region and target**, after finding a feasible
order. Keep its tier edges and enforce the same occupancy and spill bounds.
Retain the feasible order if length search finds no improvement.

### Why select loads instead of tiering every memory operation?

The goal is to issue independent loads before using their results while
leaving the occupancy search free to place unrelated stores. For example,
putting an independent store in tier zero forces the scheduler to finish
computing the store's address and data before any instruction in tier one.
That can delay the first use of a load whose result is already available.

With `GetIdealTiers(load_types)`, a store gets a tier if it directly uses
a selected load's result. A barrier gets a tier if the graph requires a
selected load to precede it. All original dependencies still apply.

There is a tradeoff. Suppose load A supplies the value for store S, barrier B
must follow S, and load C must follow B. The original `GetIdealTiers()`
models the barrier's wait for the store as a separate tier. Even when both
loads are selected, the selective algorithm only counts the wait for A.

| Assignment | Tier 0 | Tier 1 | Tier 2 |
|---|---|---|---|
| Original, all memory nodes | A | S | B, C |
| Selective, both loads | A | S, B, C | |

Both assignments require A, S, B, C in that order. The difference is whether
other work in tier one must also precede B and C. Keep selective tiers for
this scheduler. When interpreting tier counts, remember that a store can
still delay a barrier even when they share a tier.

### Tier edge policies

Keep the same tier assignment, including barriers, under all three policies.
The policy controls which ordering edges `ScheduleGraph::EnforceMemoryTiers`
adds for occupancy and length search. All original dependencies still apply.

Here a **user** is any instruction that waits for a selected load. This
includes a load that uses another load's result as its address, a store that
uses the result, and a barrier that must follow a selected load. Record
whether an instruction is a selected load and whether it waits for one
separately, since both can be true.

| Policy | What must precede what across tiers? |
|---|---|
| 1. Full ordering (current) | Every member of an earlier tier precedes every member of every later tier. |
| 2. Ordered loads (proposed default) | Every selected load precedes every member of every later tier. |
| 3. Loads before users | Every selected load precedes every user in every later tier. |

Suppose tier zero contains independent loads A and B. Tier one contains
load C, which uses A's result, and independent load D, which we moved
out of tier zero to reduce register pressure. Both relaxed policies require
A and B to precede C, even though C needs only A. Policy 2 also requires
A and B to precede D. Policy 3 lets D issue first.

Start with policy 2 because the selected loads still issue in tier order.
This lets us use the first selected load of each new group to mark the
start of that group when measuring pressure. Under either relaxed policy,
a user can issue after a load in a later tier, so the current pressure
walk cannot assume that all tier members issue in tier order. Under policy
3 even the loads can issue out of tier order.

Keep all three policies configurable for comparison. The proposed default
has no established performance advantage.

### Step 1b. What happens if we move one load later?

When several loads could relieve pressure, prefer a move that preserves
the number of tiers containing selected loads. Evaluate each candidate
against the same current assignment before committing to a move.

Suppose A and B are independent loads, C loads from an address supplied
by A, and X and Y use the results of C and B respectively.

| Assignment | Tier 0 | Tier 1 | Tier 2 | Tier 3 | Load tiers | Total tiers |
|---|---|---|---|---|---|---|
| Ideal | A, B | C, Y | X | | 2 | 3 |
| Move B | A | B, C | X, Y | | 2 | 3 |
| Move A | B | A, Y | C | X | 3 | 4 |

Moving B delays Y, which can still share the last tier with X. Moving A
delays both C and X and creates a third tier containing loads. Given similar
pressure relief, try moving B first.

The proposed search interface uses instructions from `ScheduleGraph`.

```cpp
ScheduleTiers current = memory->GetIdealScheduleTiers(load_types);
ScheduleTiers candidate = memory->BumpLoadToNextTier(current, load);
```

* `ScheduleTiers` retains the `LoadTypes` selection. An absent selection
  represents the original all-node algorithm. `LoadTypes::All()` selects
  every load and still uses the selective rules for stores and barriers.
  `GetNumTiers()` counts all instruction tiers. `GetNumLoadTiers()` counts
  those containing a selected load. Neither counts the synthetic sink,
  which has no instruction.
* [MemoryGraph](../lib/Target/AMDGPU/HierarchicalScheduler/MemoryGraph.h)
  handles both conversions internally with `ToMemoryTiers()` and
  `ToScheduleTiers()` (formerly `ToOriginalTiers()`). Look up the supplied
  `ScheduleNode` by graph-local ID. A trial clone preserves that ID but
  has its own node addresses.
* The private `MoveLoadToTier()` copies the assignment and moves the selected
  load to a specified later tier, creating a final tier if needed. The
  public operation requests exactly one tier later. Reject requests to move
  earlier and report a fatal error if the move leaves an empty tier.
* Share `PropagateTierConstraints()` with ideal tier construction. Visit
  nodes in topological order. Start each participating node at zero for
  ideal tiers or at its assigned tier for a move. Raise it only as far as
  its predecessors require. This preserves earlier moves and leaves unrelated
  nodes in place.

### What needs to change in Hier

* **Trial graphs.** Reuse [the tier edges](AMDGPUMemoryTiersPlan.md) and
  `ScheduleGraph::EnforceMemoryTiers`. Implement `ScheduleGraph::Clone()`,
  currently a stub, preserving graph-local node IDs. Always start from the
  base graph so edges from an earlier trial cannot constrain the next one.
* **Pressure and retries.** Walk the candidate order with
  `GCNRegisterTracker`, using the same register budgets and spill checks as
  the searches. Report the register class, excess and tier to reconsider. Move
  selected loads to the next tier, creating a tier if necessary. Defer the
  choice of loads and whether to adjust several tiers before searching
  again. The fatal error is a temporary diagnostic for a stalled relaxation.
* **Applying orders.** Separate the search in
  `ScheduleRegionForMaximumOccupancy` from its call to `ApplyScheduleOrder`.
  Buffer instruction orders as `MachineInstr *` values, as the adjusted-length
  pass does. A trial graph and its schedule constructor expire when the
  region callback returns.

## Later, choose a target by predicted utilization

A shorter schedule can compensate for fitting fewer waves. Estimate how
often the busiest execution unit has useful work, then convert that estimate
to **T, the average interval between completed waves**. One wave can spend
much longer than T on the SIMD while others make progress.

### 1. Compute the busiest unit's work per wave

For region `r`, let `w[r]` be its estimated executions per wave, `length[r]`
its raw single-wave length including waits, and `busy[r,u]` the sum of the
cycles its instructions occupy unit `u`. Read the latter from
`GetTotalIssueCyclesByUnit()`. Use [busy time](AMDGPUMeasuredTimingModel.md)
for this sum. A load may occupy the issue path for four cycles yet take 155
cycles to return. Its exposed wait contributes to the length.

```text
L    = sum over regions r of w[r] × length[r]
D[u] = sum over regions r of w[r] × busy[r,u]
D    = maximum D[u] over units u
```

Use the same weights for both sums and unscaled latencies for L. The current
adjusted-length pass takes the busiest unit in each region before summing.
Here we sum each unit's work first, since waves in different regions can
issue to different units simultaneously.

| Region | Visits | Length per visit | Vector cycles per visit | Scalar cycles per visit |
|---|---:|---:|---:|---:|
| Entry | 1 | 40 | 10 | 30 |
| Loop body | 2 | 30 | 20 | 10 |

The example gives L = 40 + 2 × 30 = 100 cycles. Vector work is 10 + 2 × 20
= 50 cycles and scalar work is 30 + 2 × 10 = 50. Thus D = 50. Taking the
maximum inside each region would give 30 + 2 × 20 = 70.

### 2. Estimate how many gaps other waves fill

Let N be the candidate's estimated resident waves per SIMD, accounting for
the limiting region and known launch constraints. Use the occupancy its
orders can support, which may differ from the requested target.

For the derivation assume a positive integer N and 0 < D ≤ L. The waves
occupy independent, uniformly sampled positions in their
schedules. One wave wants the busiest unit for a fraction D/L of its cycles.
It leaves the unit idle with probability 1 − D/L. All N waves leave it idle
with probability (1 − D/L) raised to N. The complement estimates the busy
fraction U.

```text
U = 1 − (1 − D/L)^N
```

With two waves in the example, U = 1 − (1 − 50/100)² = 0.75. Of the 50
cycles the first wave leaves free, the second fills about 25. Correlated
stalls and contention can change the actual overlap.

### 3. Convert busy time into completion spacing

Over C steady-state cycles, K completed waves require about K × D busy
cycles on the limiting unit. Divide busy cycles by C to get utilization and
divide C by K to get elapsed cycles per completion.

```text
U = K × D / C
T = C / K
U = D / T
T = D / U = D / (1 − (1 − D/L)^N)
```

The example gives T = 50 / 0.75 ≈ 66.67 cycles per completion. With both
slots occupied, Little's law gives an average residence time of
2 × (50 / 0.75) ≈ 133.33 cycles per wave. With one wave T equals L. As U
approaches 100%, T approaches D and additional waves buy less.

Why does the largest D[u] give the longest predicted interval? For any used
unit, set q = 1 − D[u]/L. Its interval is L × (1 − q)/(1 − q^N), or
L divided by the sum of the first N powers of q starting at 1. Increasing
D[u] decreases q, so the interval can only increase or stay the same.

When D stays constant across candidates, maximizing U picks the same
schedule as minimizing T. If the work changes, compare T directly. A build
needing more work can keep the unit busier and still finish fewer waves.

## Sweep and reuse

Replace the single call to `ScheduleKernelWithTiers` with a loop from the
kernel's minimum occupancy up to the first pass's result. Keep the same
first-pass input for every target. Score each complete candidate, then set
the kernel occupancy to the winner's achieved estimate and apply only its
orders. Do not add a general preference for lower occupancy on close scores.

Try low to high so a region order found with a generous register budget can
be reused at tighter targets. For example, an order using 38 vector registers
still fits when the budget falls from 64 to 40, but needs a new search at 36.
Recheck scalar pressure, spill bounds and tier constraints too. A feasible
cached order can seed a new search. Skipping search is a heuristic when the
previous search timed out or the tier constraints change.
Compare with an uncached sweep before relying on that shortcut.

## Implementation sequence

The first milestone is a working vector-tier scheduler at **one fixed
occupancy**. That gives us a baseline for measuring what target selection
adds. Each numbered step is intended to be independently reviewable.
Use the existing [shakedowns](../lib/Target/AMDGPU/HierarchicalScheduler/Shakedowns.cpp)
for small graphs and compiler checks on real regions. Keep the new path
disabled by default.

### A. Schedule vector loads at one target

- [x] **1. Define tiers for selected loads.** Added
  `MemoryGraph::GetIdealTiers(const LoadTypes&)` and checked independent
  and dependent loads, barriers, unrelated scalar loads and ordering
  through untiered nodes. Preserved the original all-node overload.
- [ ] **1b. Move one selected load to the next tier.** Implement the
  [single-load operation](#step-1b-what-happens-if-we-move-one-load-later)
  and both tier counts. Test moves with and without a new tier, repeated
  moves, barriers, invalid moves and preservation of the input assignment.
- [ ] **2. Isolate trials.** Implement `ScheduleGraph::Clone()`. Enforce
  different tier assignments on two copies of one region. Check that both
  keep the original node IDs and that neither changes the other's edges,
  starting order or pressure measurements.
- [ ] **3. Separate occupancy search from applying its result.** Extract the
  search from `ScheduleRegionForMaximumOccupancy`. The existing caller still
  applies the order. A trial caller can inspect it without moving instructions
  or lowering the kernel target. Compare the original path's orders and
  occupancy before and after the refactor.
- [ ] **4. Locate a pressure violation.** Walk the order returned by search
  and report the instruction, register class, excess and relevant tier.
  Compare the trace with `GCNRegisterTracker` on regions that fit, exceed
  the budget, or peak between loads. This step only diagnoses the problem.
- [ ] **5. Design and test one relaxation step.** Review the traces from
  step 4 before deciding which loads to move and how many. Start with one
  tier per retry so the next search measures the effect. Use step 1b to
  compare candidate moves and avoid emptying a tier. Keep the temporary
  fatal diagnostic if relaxation cannot make progress.

  **Which loads can we move?** Consider loads from earlier tiers whose
  results are still live when pressure first exceeds the budget. In the
  `loads_6_sum` test, tier 0 ended with six load results and one address
  offset live, using all seven available VGPRs. Tier 1 contained only adds.
  Hier counted the first add's result before releasing its two inputs,
  bringing the peak to eight. Try moving a load used only by the last add
  from tier 0 to tier 1. This would let the scheduler issue the first add
  and free its inputs before issuing that load.
- [ ] **6. Schedule one complete region.** Connect the trials to length
  search. Test an order that already fits, one that needs occupancy search
  alone and one that needs repeated relaxation. Verify that the target stays
  fixed and length search runs once on the accepted tiers. If the searches
  form different subgraphs, transfer the feasible instruction order to a
  fresh graph with the same tier edges.
- [ ] **7. Integrate the kernel pass.** Wire the proposed `vector_tiers`
  option into Hier. Check configuration conflicts, buffer the region orders
  and apply them together. Compile a multi-region kernel where only one
  region needs relaxation. Check every final order against its tiers and
  register budget. With the option off, compare assembly with the original
  compiler on deterministic test cases.

### B. Choose occupancy for the whole kernel

- [ ] **8. Test the score in isolation.** Compute the [per-unit totals and
  completion interval](#later-choose-a-target-by-predicted-utilization) for
  a finished candidate. Check the two-region example, a single wave,
  full utilization and a case where achieved occupancy differs from the
  request. Keep the fixed-target decision unchanged.
- [ ] **9. Sweep without caching.** Start every target from the same first-pass
  orders. Record requested occupancy, achieved occupancy and score. Verify
  that only the winning orders and occupancy are committed. Keep this
  implementation as the reference for reuse.

### C. Evaluate extensions separately

- [ ] **10. Reuse region orders.** Compare a low-to-high cached sweep with
  step 9. Count searches avoided, measure compilation time and inspect any
  changed winners. Distinguish seeding a search from skipping it.
- [ ] **11. Try cascading relaxation.** Compare moving loads through several
  tiers before rechecking pressure with the one-tier retries from step 5.
  Measure retries, compile time and changes in the final schedule.
- [ ] **12. Add local data share and scalar loads.** Hold vector assignments
  fixed and test each additional load type independently. Verify that
  scalar and vector pressure use their respective budgets.

Steps 10–12 are independent experiments. For performance comparisons, keep
the benchmark inputs, group bounds and compiler settings fixed. Compare
ordinary Hier, fixed-target tiers and tiers with selection before attributing
a gain to the occupancy rule.
