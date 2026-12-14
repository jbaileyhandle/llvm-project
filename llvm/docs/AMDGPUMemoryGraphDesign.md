# MemoryGraph: a memory-op view of a region for MLP search

2026-10-27, updated 2026-11. Draft design, nothing implemented yet. Pseudo-code
is at the level of a sketch, not final code.

Companion docs: `AMDGPUMemoryGraphImplementationPlan.md` is the plan for building
this, and lists the compiler behavior the first model leaves out. Where the two
disagree, the plan wins. `AMDGPUWaitcntRules.md` has the compiler's wait rules in
full.

## 0. Goal and reasoning

Maximize memory-level parallelism (MLP) without exceeding the register
pressure ceiling. The ceiling is known before any of this runs: it comes
from the occupancy tier being targeted.

**Why a separate graph.** The space of full schedules is far too large to
explore. The working theory is that a region's performance is mostly set
by how well its memory latency overlaps; the other instructions are short
enough that their order matters mainly through register pressure. So the
plan is to decide the memory part first, on a graph small enough to
reason about, and let the existing scheduler fill in everything else.

**The menu.** The MemoryGraph produces a list of candidate memory
orderings spanning the achievable MLP range, from the ideal down to fully
serialized, with several different candidates at each level. Candidates
are tried from the highest MLP down: each is imposed on the full graph,
the scheduler fills in the other instructions, and the first candidate
whose result fits under the ceiling wins. More overlap means more loaded
values live at once, so sliding down the menu is how register pressure
gets traded for MLP. The MemoryGraph does not model register pressure
itself; the full graph does that after the fill-in.

The steps:

1. compute the region's **ideal MLP** (unit latency);
2. **score** any valid ordering of the graph's nodes;
3. build the **menu** of candidate orderings;
4. **impose** a chosen candidate on the full graph.

Background on the MLP measures: AMDGPUMemoryLevelParallelismAnalysis.md
(section 2 measures a schedule, section 3 is the unit-latency stage
method).

## 1. Vocabulary

- **Original graph**: the region's ScheduleGraph.
- **Tracked load**: a load of a type the score's `LoadTypes` picks
  (section 2). Only tracked loads count in MLP. Tracking changes no timing.
- **User of load L**: a node with a data edge (`ScheduleEdge::kData`) from
  L, meaning it reads a register L defines. Only *direct* users count.
- **Memory node**: a node of the MemoryGraph. The memory nodes are every
  memory op (loads and stores of every type), every user of a load, and
  every `s_barrier`. One instruction can play several roles, for example a
  load whose address comes from another load's data (pointer chasing).
- **Memory node index**: a memory node's position in the MemoryGraph's
  own arrays, 0 to n−1.
- **Counter**: the hardware counter a memory op counts in, vmcnt or
  lgkmcnt (section 2). Some FLAT ops count in both.
- **Strong edge**: an edge that enforces ordering. Cluster and weak hints
  (`IsWeakEdge()`) are not strong.
- **The walk**: the procedure in section 5.3 that replays an ordering
  and advances a clock only when a user has to wait for data.
- **Round**: one step of the walk's clock when every operation takes 1
  (section 6.5, 6.6). Loads issued in the same round are in flight
  together.

## 2. Classifying memory ops and their counters

The classifier handles every memory type, and every memory op it recognizes goes
in the graph, since any of them can make a wait longer. Which loads count toward
MLP is a separate choice, `LoadTypes`, passed when scoring (sections 4 and
5). It changes no timing.

```
enum class MemAccess { kLoad, kStore };
enum class MemType   { kVector, kFlat, kScalar, kLds, kGds };

struct MemOpInfo {
  MemAccess access;
  MemType   type;
  bool      counts_in_vmcnt;
  bool      counts_in_lgkmcnt;
}

struct LoadTypes {
  // Default: vector and FLAT only.
  bool vector = true;
  bool flat   = true;
  bool scalar = false;
  bool lds    = false;
  bool gds    = false;

  static LoadTypes All();
  bool Includes(const MemoryNode &node) const;
}

optional<MemOpInfo> ClassifyMemOp(mi, st)
```

The counter fields are stored, not worked out from the type, because FLAT ops
don't all use the same counters:

| Instruction | Type | vmcnt | lgkmcnt |
|---|---|---|---|
| Vector memory (`isVMEM`), except buffer invalidates | vector | yes | no |
| `global_*`, `scratch_*` | vector | yes | no |
| `flat_*` with flat address space info, or no memory info | FLAT | yes | yes |
| `flat_*` with global-only memory info | FLAT | yes | no |
| `flat_*` with LDS-only memory info | FLAT | no | yes |
| Scalar memory (`isSMRD`) | scalar | no | yes |
| LDS (`isDS`, not GDS) | LDS | no | yes |
| GDS | GDS | no | yes |

**How the scheduler distinguishes loads from stores.** A load defines a
register that later instructions can wait on. A store has no register result.
This follows how `SIInsertWaitcnts` records each counted operation against
the registers it defines, including implicit definitions. An atomic that
returns a value therefore counts as a load. An atomic with no register
result counts as a store.

**Atomics are covered.** They fall under the same rows of the table as other ops
in their family: `global_atomic_*` is vector, `flat_atomic_*` is FLAT, `ds_add_*`
and the like are LDS.

How the counters behave on gfx906, from `SIInsertWaitcnts.cpp`
(`WaitEventMaskForInst`, `getVmemWaitEventType`, `counterOutOfOrder`)
and `AMDGPUBaseInfo.cpp` (bit widths):

- **vmcnt** counts every outstanding vector-memory op, loads *and*
  stores. gfx906 has no separate store counter (`hasVscnt()` is false).
  - A store increments vmcnt when it issues and decrements it when it
    completes.
  - The counter is treated as decrementing in issue order. A wait is
    written "stall until at most N ops are outstanding". To make sure
    load B is done, N is set to the number of ops issued *after* B, so
    the wait also covers every op issued before B, stores included.
  - Nothing needs a store itself to finish. A store only delays a wait
    for a load issued after it, or a full drain (for example `vmcnt(0)`
    before a barrier or release fence). A store issued after the loads
    being waited on never blocks anything.
  - 6 bits on gfx9: at most 63 outstanding.
- **lgkmcnt** counts LDS, GDS, scalar memory and messages in one counter.
  - Scalar loads can return out of order. While any scalar load is
    pending, every lgkm wait is `lgkmcnt(0)`: drain the whole queue.
  - Mixing event types in the counter has the same effect.
  - **4 bits on gfx9: at most 15 outstanding.** Past that, the compiler
    waits for max−1 instead of the exact count (`getWaitCountMax`), so
    waits become conservative. This could matter in LDS-heavy regions. The
    first model leaves counter limits out.
- vmcnt and lgkmcnt are independent. A wait on one never covers ops in
  the other.
- A FLAT that counts in both counters makes every vmcnt or lgkmcnt wait a
  wait for 0 on gfx9 (`hasFlatLgkmVMemCountInOrder()` is false), until both
  counters have drained after it (section 5.2).

## 3. Construction

```
// Organized like ScheduleGraph: nodes are reserved up front so pointers stay valid,
// edges hold node pointers, each node stores its own id and topo index, and results
// per node are vectors indexed by topo index.

enum class MemoryNodeKind {
  kMemOp,     // a load or store; mem_op_info says which
  kBarrier,   // s_barrier
  kUserOnly,  // not a memory op, only uses a load's data
  kSink,      // the end of the region; waits for every load, has no instruction
}

struct MemoryEdge {
  MemoryNode *node            // the connected node
  bool        waits_for_data
}

// Being a user is separate from the kind, because one instruction can be both a
// load and a user: a load whose address comes from another load's data.
class MemoryNode {
  int                 id               // this node's position in nodes_
  int                 topo_index
  MemoryNodeKind      kind
  ScheduleNode       *original_node    // valid while the original graph lives
  const MachineInstr *original_instr   // stable across graph rebuilds
  optional<MemOpInfo> mem_op_info      // set when kind is kMemOp
  int                 latency          // how long this op takes (below)
  vector<MemoryNode*> loads_used       // loads this node directly reads
  vector<MemoryEdge>  successors
  vector<MemoryEdge>  predecessors
}

class MemoryGraph {
  vector<MemoryNode>  nodes_           // reserved up front, never reallocated
  vector<MemoryNode*> topo_order_
  MemoryNode         *sink_
  DenseMap<const ScheduleNode*, MemoryNode*> memory_node_of_   // original node -> memory node
}

MemoryGraph Build(original, st):
  original.ComputeTransitiveReductionAndReachability()   // strong edges only (section 9)

  // 1. Memory ops and barriers.
  for node in original.topo_order:
    if info = ClassifyMemOp(node.instr, st):
      AddMemoryNode(node, kMemOp).mem_op_info = info
    else if IsWaveRendezvous(node.instr):
      AddMemoryNode(node, kBarrier)

  // 2. Direct users of loads.
  for each load L:
    for edge in L.original_node.Successors():
      if edge.IsDataEdge() and edge.node is not the original exit node:
        U = memory_node_of_.get(edge.node) or AddMemoryNode(edge.node, kUserOnly)
        U.loads_used.push(L)

  // 3. Edges: one per reachable pair (transitive closure).
  for each pair of memory nodes (A, B), A != B:
    if original.IsReachableInDag(A.original_node, B.original_node):
      AddEdge(A, B, waits_for_data = IsLoad(A) and A in B.loads_used)

  // 4. Sink: the end of the region. It waits for every load.
  sink_ = AddSyntheticNode(kSink)
  for each memory node M:
    AddEdge(M, sink_, waits_for_data = IsLoad(M))

  ComputeTopologicalOrder()
```

**What an edge means.**

- **Ordering only** (`waits_for_data` false): B can't issue before A, but in the
  zero-issue-time model (section 5) it can issue at the same instant.
- **Waits for data** (`waits_for_data` true): B must wait for A's data to come
  back.

Reachability alone does not mean waiting. If B is reachable from load A
only through ordering edges (for example A → store S → load B, kept in
order because the addresses might alias), B doesn't need A's data. Any
instruction that does need A's data, directly or not, sits after one of
A's direct users. Those users are memory nodes and their edges wait for data,
so waits still propagate along chains.

**"Load B depends on load A"** means B is reachable, through strong
edges, from one of A's direct users. Equivalently, some MemoryGraph path
from A to B contains an edge that waits for data.

**What `waits_for_data` is for.** It says a wait is needed, not how long. How
long comes from the load's latency, which lives on the node.

**Latency of each operation.** One number per operation. By default it's LLVM's
latency from `SUnit::Latency`: on gfx906, vector and FLAT 80, LDS and scalar 5.
The `misched.txt` load-latency settings replace those numbers, and LLVM only
applies them to dependence edges, so the graph reads those settings itself.

**Barriers.** `s_barrier` sits inside regions, not at their edges. A barrier node
adds no ordering of its own. Its edges come from reachability like every other
node's, so a non-invariant load stays on its side of the barrier, while an
invariant load or a user that isn't a memory op can sit on either side.

**The sink.** The sink is the region's end, matching `ScheduleGraph`'s exit node.
It waits for every load, like a barrier at the end of the region. So every load
has a waiter, and a load nobody uses in the region needs no special handling in
the walk. There's no source node: a node with no predecessors starts at time 0,
and `ScheduleGraph`'s entry node exists to own live-in registers, which this graph
doesn't have.

**Size.** Closure edges grow as n². That's fine at tens of memory nodes, and this
graph is never transitively reduced.

## 4. Ideal MLP

```
struct MlpMeasure {
  int   summed_load_flight_time   // each tracked load's flight time, added up
  int   any_load_in_flight_time   // time during which any tracked load is in flight
  float mlp                       // summed_load_flight_time ÷ any_load_in_flight_time;
                                  // 0 when any_load_in_flight_time is 0
}

struct IdealScore {
  MlpMeasure latency_based_mlp    // each tracked load in flight from its start until
                                  // its start plus its latency
  int        elapsed_time         // when the last load's data is back, tracked or not
}

IdealScore Ideal(latency_setting, load_types):
  // start[node]: the earliest time node can run. Indexed by topo index, like
  // ScheduleGraph's per-node tables.
  for node in topo_order_:
    start[node] = max over each predecessor:
                    start[predecessor] + latency(predecessor)   if that edge waits for data
                    start[predecessor]                          if it's ordering only
                  or 0 if node has no predecessors
  flights = for each load where load_types.Includes(load):
              [start[load], start[load] + latency(load))
  return IdealScore {
    latency_based_mlp = MeasureMlp(flights),   // section 5's Mlp, keeping its parts
    elapsed_time      = start[sink_],
  }
```

`elapsed_time` is how long the longest chain of waiting takes, where each load in the
chain waits on the data of the one before it. Those loads can't overlap, so the region
can't finish its memory work any faster than this. The sink waits for every load,
tracked or not, so its start is that time.

`latency_based_mlp` counts only the loads `load_types` picks (by default vector
and FLAT). Its denominator is the time during which any of them is in flight (the MLP
doc, section 2.4), not `elapsed_time`. The two differ when untracked loads leave
stretches with no tracked load in flight.

The latency setting is either every operation takes 1, or LLVM's latency. With 1 and
every load tracked, `elapsed_time` is the number of stages, D, in the MLP doc, and `mlp`
is NumLoads ÷ D. When every op in the graph has the same LLVM latency, the two settings
give the same `mlp`.

**Why time and not a count of loads.** A count isn't even an upper bound once
latencies differ. Take two parallel vector loads (100) and a chain of four LDS
loads (1 each), all tracked. Counting gives 6 ÷ 4 = 1.5, but the real value is
(100 + 100 + 4) ÷ 100 = 2.04.

**What to compare it against.** `ScoreOrder` (section 5) reports the same quantities for
one order.
- `elapsed_time`: an order's is never less than ideal's, whatever is tracked. Ideal
  starts every op as early as the edges allow, and in an order, waits and drains can
  only start ops later. This is the bound to check.
- `latency_based_mlp.summed_load_flight_time`: the same for every order, since each
  tracked load is in flight for exactly its latency.
- `latency_based_mlp.mlp`: no bound in general. Ideal starts every load as early as
  possible, which can spread the tracked loads out. Example, with only vector loads
  tracked: A is a vector load (80) with no predecessors, and B is a vector load (80)
  that needs the data of U, an LDS load (5). Ideal runs A over [0, 80) and B over
  [5, 85), for 160 ÷ 85 = 1.88. The order U, B, A runs both over [5, 85), for
  160 ÷ 80 = 2.0.

  When every load in the graph is tracked, an order's never exceeds ideal's. Ideal's
  `elapsed_time` is then the length of a chain of loads, each starting when the one
  before it has its data back. An order has to run that chain's loads one after another
  too, so its `any_load_in_flight_time` is at least ideal's, over the same summed time.
  With no stores in the graph either, an order's walk leaves no gaps, so this is the
  same as the `elapsed_time` comparison. A store can leave a gap: a wait for a load also
  waits for any store issued before it in the same counter, which can finish later.
- `use_based_mlp`: not comparable. A load can stay in flight far longer than its
  latency, so it can exceed ideal's.

**It may not be reachable.** Ideal ignores the wait queues. In an order, a wait also
waits for everything issued before its load in the same counter, and a FLAT that counts
in both counters or an `s_barrier` forces a drain. So a region may not reach ideal's
`elapsed_time`.

## 5. Scoring an ordering

> **Partly out of date (2026-11-08).** Since this was written:
> - `memory_time` is now `elapsed_time`.
> - `Mlp` returns an `MlpMeasure`, which keeps its numerator and denominator
>   (`MemoryGraph.h`).
> - Pop times are chained per queue (`WaitQueues.h`).
>
> Where this section and the code disagree, the code is right.

### 5.1 Model

- The input is an ordering: every memory node, consistent with the edges,
  with the sink last.
- Issuing takes zero time, and any number of instructions can issue at
  once. Time advances only when a user must wait for data.
- Instructions that aren't memory nodes are ignored.

**Latency setting** (where each memory op's latency comes from):

| Setting | Latency |
|---|---|
| `kUnit` | 1 for every load and store |
| `kLlvm` | LLVM's latency for that op (section 3) |

`kLlvm` already gives vector and FLAT the same latency and LDS a much lower one, so
no per-type latencies are needed. Scalar's default 5 is lower than measured. The
permanent fix is an alternate timing model (`timing_model=<name>` in `misched.txt`),
which the graph picks up through `SUnit::Latency`.

**Every walk reports MLP two ways,** because a load can stop counting as in flight at
two different points:

| A load is in flight until… | Answers |
|---|---|
| the first waiter that covers it runs (5.2). The main number. | how many loads the schedule leaves un-waited at once; the number that survives when real latency is longer than the estimate |
| its data returns (5.2) | how many loads overlap, if the latencies are right. The one to compare against section 4's ideal. |

### 5.2 Wait rules

A chosen subset of `AMDGPUWaitcntRules.md`. The implementation plan lists what's left
out.

**What the hardware guarantees.** The rules below follow from what AMD's ISA manual for
gfx906 says about the order in which memory ops are reported done. Quotes are from the
"Vega" 7nm Instruction Set Architecture Reference Guide, 26 November 2019 (the MI50 ISA):

- **Ops of one kind are reported done in order; different kinds aren't.** "Instructions of
  a given type return in order, but instructions of different types can complete
  out-of-order. For example, both GDS and LDS instructions use LGKM_cnt, but they can
  return out-of-order." (§4.4, p. 23.) So waiting for one op also waits for every op of
  its kind issued before it, and a counter holding more than one kind can only be trusted
  at 0. Observed: c21, c23.
- **vmcnt holds one kind.** Vector memory "reads and writes return in the order they were
  issued, including mixing reads and writes" (§4.4, p. 24), and `global_*` and `scratch_*`
  use only vmcnt (§9.4, §9.5, p. 79).
- **Scalar memory is out of order even with itself.** "Scalar memory reads and writes can
  return data out-of-order from how they were issued; they can return partial results at
  different times when the read crosses two cache lines. … Because the instructions can
  return out-of-order, the only sensible way to use this counter is to implement
  S_WAITCNT 0" (§7.3, p. 49). Scalar loads go through the scalar data cache, where some
  hit and some miss, so the count says how many are outstanding but not which. Observed:
  c43 (scalar loads alone), c44 (a scalar store makes an LDS wait a drain).
- **A FLAT counts in both counters.** FLAT instructions "are executed as both an LDS and a
  Buffer instruction; so, they increment both VM_CNT and LGKM_CNT and are not considered
  done until both have been decremented", "can complete out of order with each other", and
  "the only sensible S_WAITCNT value to use after FLAT instructions is zero" (§9.2–9.2.2,
  p. 78). The compiler narrows this to FLATs whose memory info doesn't rule out either kind
  of memory (c03, c05).

The manual is saved at
`~/Dropbox/Grad_School/Research/papers/gpu2/Vega_7nm_Shader_ISA_26November2019.pdf`,
downloaded from https://gpuopen.com/download/Vega_7nm_Shader_ISA_26November2019.pdf.

**Effective return time.** Within one counter, op B is reported done only after every
op issued before it:

  effective_return(B) = max(issue(B) + latency(B), effective_return(previous op in B's counter))

**What a wait covers.** The hardware has no "wait for load B" instruction. A wait says
"stall until at most N ops are outstanding in this counter", and the compiler sets N to
the number of ops issued after B. So a wait covers B and everything issued before it in
that counter, but nothing after it, and nothing in the other counter.

Example: issue V1, V2, V3, then a user of V2. The wait is `vmcnt(1)`. It covers V1 and
V2, and V3 stays in flight.

**A drain means waiting until a counter reaches 0.** In the same example, `vmcnt(0)`
would make the user of V2 wait for V3 too. A wait becomes a drain when:

- it's an `s_barrier`: both counters drain;
- it's an lgkmcnt wait and a scalar load is outstanding, or more than one kind of op is
  outstanding in lgkmcnt, such as LDS and GDS;
- cautious mode is on.

**Cautious mode.** A FLAT counts in both counters if its memory info doesn't rule out
either kind of memory: the info says flat address space, or there's no info at all. While
such a FLAT might still be running, the compiler can't trust the counts, so every vmcnt
or lgkmcnt wait becomes a wait for 0.

A wait for 0 on a counter proves everything issued in that counter has finished, and the
compiler needs that proof from both counters. Neither wait has to be for the FLAT's own
data. This is the compiler's real rule (`hasPendingFlat`, `applyWaitcnt`).

The model needs no extra state for this. Such a FLAT sits in both wait queues (5.3), and
while cautious mode is on every wait is a drain, so the FLAT can only leave a queue through
a drain. "The FLAT is still in a queue" therefore means exactly "that queue hasn't drained
since the FLAT". So:

> Cautious mode is on while a FLAT that counts in both counters is still in either wait
> queue.

Several FLATs in a row need nothing extra: if an older one is still in a queue, so is the
newer one, and a drain removes both.

### 5.3 Pseudo-code

The walk goes through the order one node at a time, keeping a clock. Each node may wait,
which can move the clock, and then may issue. The terms used below:

- **Wait queue.** One for each hardware counter, vmcnt and lgkmcnt. The hardware only keeps
  a count. The model keeps a list of the ops issued and not yet waited on, oldest first,
  because it has to know which loads a wait applies to. An op that counts in both counters
  is in both queues. `WaitQueues` holds the two, and is the only thing the walk talks to.
- **Waited on.** An op is waited on when a wait covers it (5.2), and it then leaves that
  queue. The first time this happens to a load is its `first_wait_time`, which is where the
  load stops counting in `use_based_mlp`.
- **Wait.** Wait for one op: that op and everything before it in its queue. The clock moves
  to that op's effective return. Ops after it stay in the queue.
- **Drain.** Wait for everything in a queue (5.2). The clock moves to the effective return
  of the newest op in that queue, and the queue empties.
- **When a drain replaces a wait.** When the compiler can't trust the count: cautious mode
  is on (5.2), the queue holds a scalar load, or the queue holds more than one kind of op.
  The vmcnt queue only ever holds one kind, so the last two only happen in lgkmcnt.
- **Raw and effective return.** An op's raw return is its issue time plus its latency: when
  its data is actually back. Its effective return is when the program can know that, which
  can be later, because a counter only reports an op done once everything issued before it
  is done (5.2). Effective return decides when a wait ends. Raw return decides how long a
  load is in flight for `latency_based_mlp`, so a fast load stuck behind a slow one isn't
  counted as in flight for longer than its own latency.

```
struct OrderScore {
  float use_based_mlp              // a load is in flight until a use waits on it; the main number
  float latency_based_mlp          // a load is in flight until its raw return; compare to ideal
  int   memory_time                // how long the region's memory work takes in this order
  int   peak_outstanding_vmcnt     // to notice if regions get near the counter limit
  int   peak_outstanding_lgkmcnt
}

// One counter's queue.
class WaitQueue {
  list of (op, effective_return) ops   // issued and not yet waited on, oldest first
  int last_return = 0                  // effective return of the newest op
  int peak_size = 0

  Add(op, effective_return):
    append (op, effective_return) to ops
    last_return = effective_return
    peak_size = max(peak_size, size of ops)

  // Wait for op. Returns when the wait ends, and the ops it removed: op and everything
  // before it.
  (end, removed) Wait(op):
    removed = op and everything before it, taken out of ops
    return (op's effective_return, removed)

  // Wait for everything. Returns when the wait ends, and the ops it removed.
  (end, removed) Drain():
    removed = everything, taken out of ops
    return (last_return, removed)

  bool Holds(op)
  bool HoldsOutOfOrderKinds()          // a scalar load, or more than one kind of op
  bool HoldsFlatInBothCounters()       // a FLAT that counts in both counters
}

// Both queues, and the rules that involve both.
class WaitQueues {
  WaitQueue vmcnt, lgkmcnt

  // Issue op into each queue it counts in. A counter reports an op done only after
  // everything issued before it in that counter, so the op can't be known done before
  // the newest op already there.
  Issue(op, raw_return):
    effective_return = raw_return
    for each queue op counts in:  effective_return = max(effective_return, queue.last_return)
    for each queue op counts in:  queue.Add(op, effective_return)

  // Everything a node must wait for before it runs, given the loads it reads. Returns
  // when the waits end, and every op they removed.
  (end, removed) WaitFor(loads):
    cautious = CautiousMode()          // decided once, before any of this node's waits
    for each load in loads, for each queue that holds it:
      if ShouldDrain(queue, cautious):
        add the result of queue.Drain()
      else:
        add the result of queue.Wait(load)
    return (the latest end, all removed ops)

  // s_barrier.
  (end, removed) DrainAll():
    return the combined result of vmcnt.Drain() and lgkmcnt.Drain()

  private:
  // Whether the compiler would turn a wait on this queue into a drain, because it can't
  // trust the count: cautious mode is on, a scalar load can finish out of order, or a mix
  // of kinds can (5.2).
  bool ShouldDrain(queue, cautious):
    return cautious or queue.HoldsOutOfOrderKinds()

  // A FLAT that counts in both counters makes every wait a drain until both queues have
  // drained after it (5.2). While cautious mode is on, it can only leave a queue through
  // a drain, so "still in a queue" means exactly "that queue hasn't drained since".
  bool CautiousMode():
    return vmcnt.HoldsFlatInBothCounters() or lgkmcnt.HoldsFlatInBothCounters()
}

OrderScore ScoreOrder(order, latency_setting):     // order ends with the sink
  time = 0
  queues = WaitQueues()

  for node in order:
    // 1. Wait, if this node needs to. A node can be both a user and a load.
    if node is a barrier:
      (end, removed) = queues.DrainAll()
    else:
      (end, removed) = queues.WaitFor(node.loads_used)

    // The node waits for all of them at once, so the clock moves once, to the latest.
    // Every removed op was waited on at that moment.
    time = max(time, end)
    for each op in removed:
      // Only a FLAT that counts in both counters sits in two queues, so only it can be
      // waited on twice. Its first wait is when it stopped being in flight; keep that.
      if op has no first_wait_time yet:
        first_wait_time[op] = time

    // 2. Issue, if this node is a load or store.
    if node.mem_op_info:
      issue_time[node] = time
      raw_return[node] = time + Latency(node, latency_setting)
      queues.Issue(node, raw_return[node])

  use_based_intervals     = for each tracked load: [issue_time[load], first_wait_time[load])
  latency_based_intervals = for each tracked load: [issue_time[load], raw_return[load])

  return OrderScore {
    use_based_mlp            = Mlp(use_based_intervals),
    latency_based_mlp        = Mlp(latency_based_intervals),
    // The walk's total time. It can be larger than both MLP denominators, by time
    // spent waiting while no tracked load is in flight, such as behind a store or an
    // untracked load: a real cost, but not time a tracked load is in flight.
    memory_time              = time,
    peak_outstanding_vmcnt   = queues.vmcnt.peak_size,
    peak_outstanding_lgkmcnt = queues.lgkmcnt.peak_size,
  }

// Average number of intervals that overlap, over the time when at least one is open
// (the MLP doc, sections 2.1–2.3): total length of all intervals ÷ length of their union.
// An interval of zero length adds nothing, so uses at the same instant need no special
// handling.
float Mlp(intervals)
```

The sink is an ordinary user of every load, so every load gets a `first_wait_time`, and a
load nobody uses in the region needs no special case.

Every memory op is in the queues, tracked or not, so every type's waits and cautious mode
are modeled. Tracking only picks which loads the MLPs count.

### 5.4 MLP by type (later)

For now each walk reports one MLP over all tracked loads. With the default tracking,
vector and FLAT, that's the number we want. Vector latency is what dominates
performance, and FLAT has the same latency.

MLP by type may be worth adding later. "One vector load and three LDS loads in flight"
is not meaningfully 4: they're different resources, with different latencies and
different counters. For one type, the denominator would be the time during which at
least one load *of that type* is in flight.

Until then, tracking just one type gives that type's MLP. The walk still sees every
type's waits, because tracking changes no timing.

## 6. Building the menu

### 6.1 What the menu has to vary

Every ordering the walk can produce has the same shape: a sequence of
rounds, each one being "some users wait, then some loads and stores
issue". So two things describe an ordering for MLP purposes:

1. **How many loads are issued before each wait.** This is the overlap,
   and it is also what drives register pressure: every load in flight
   holds its destination registers.
2. **Which loads those are.** Two orderings with the same overlap can
   hold different values live, which matters once the full graph is
   filled in.

The menu therefore needs one knob that moves (1) smoothly from "all
loads before any wait" down to "one load per wait", and variation in (2)
at each knob setting.

### 6.2 Backbone: windowed list scheduling

A list scheduler over the MemoryGraph with a **window W**: the most loads
allowed in flight at once. W is the knob. W = ∞ gives the ideal ordering
(loads as early as dependencies allow); W = 1 gives full serialization.
Every integer in between is a rung of the menu.

```
Ordering WindowedSchedule(W, priority):
  state: clock, outstanding queues, ready list, in_flight = loads issued and not yet covered
  order = []
  while nodes remain:
    // Users whose data is already back cost nothing and free registers: take them first.
    if some ready user has every load it reads already returned (WaitTime <= clock):
      take it
    else if in_flight < W and some ready load or store exists:
      take the one `priority` ranks highest
    else if some ready user exists:
      take the ready user whose wait ends earliest     // the cheapest clock advance
    else:
      // Only loads are ready, the window is full, and no user can run: the in-flight
      // loads' users all need a load that hasn't issued. The window is soft here.
      take the highest-priority ready load
    append it to order and update the walk state
  return order + [sink]
```

Why it fits the goal:

- **W is the pressure slider.** W loads in flight means W destination
  tuples live, so each rung down the menu frees registers in a
  predictable way. The fill-in step still measures real pressure; W only
  orders the candidates.
- **Cheap.** One pass per candidate, so dozens of candidates per region
  cost nothing next to a scheduler run.
- **It never delays a user whose data is back.** Such a user costs no
  time under the model and only extends a live range if delayed.
- **A window per type** (one for vector, one for LDS) is a natural extension
  once LDS is tracked: vector loads are the expensive overlap and LDS loads are
  cheap in latency but still cost registers.

Variation at a fixed W comes from `priority`, which decides which ready
load to issue first:

- longest time to the sink first, counting only edges that wait for data
  (critical loads early);
- program order;
- fewest destination registers first;
- randomized with a seed.

Different priorities put different loads in flight together, which is
the variation the fill-in step needs. Duplicate orderings are dropped.

Each candidate is scored with `ScoreOrder` and the menu is sorted by
`use_based_mlp`. The W used to make a candidate is recorded with it.

**Holding users back.** The "take returned users first" rule ends each
load's use-based in-flight time as early as the model allows. If the goal
is to leave loads un-waited for longer than the estimated latency, add a
slack S: hold a user until clock ≥ its wait time + S. S = 0 is the rule
above.

### 6.3 Checking the backbone: exhaustive search on small regions

```
vector<Candidate> EnumerateOrders(latency_setting, max_orders):
  DFS over the ready list, recording ScoreOrder for every complete ordering,
  pruned by the first-use rule below; stop at max_orders.
```

Its job is validation: on regions small enough to enumerate, compare the
best exhaustive score at each number of rounds against what the windowed
scheduler found at the same W. That measures how much the heuristic
loses before anyone depends on it.

**First-use rule** (a pruning heuristic). For two loads in the same
queue, where A was issued before B: A's first use must not come after
B's first use. The reasoning: waiting on B also waits on A, so A's data
is ready by then, and moving A's first use up to just before B's costs
nothing *if the moved user's predecessors are all already in place*.
When they aren't, moving them too can change the queue order of other
loads, so the rule can discard orderings that are genuinely different.
It is kept because it collapses user permutations that only reorder
simultaneous uses. If the rule leaves no valid ordering at all (A forced
before B by an ordering chain while A's users need B's data), waive it
for that pair.

**Size.** With n independent loads in one queue, each with one user, the
rule leaves n! load orders × Cₙ interleavings of uses, where Cₙ is the
Catalan number ((2n)! / ((n+1)! · n!)): the number of ways to interleave
n issues and n uses, each sequence in a fixed order, so that every use
comes after its own issue. For n = 8 that is 40,320 × 1,430 ≈ 58
million. A cap is mandatory, and this is why the search is a check, not
the backbone.

### 6.4 If the backbone proves too coarse: dominance-pruned search

If exhaustive comparison shows the windowed scheduler missing good
candidates, the middle ground is a search over partial orderings with
dominance, in the pattern of the existing PartitionDag / history
trackers: the state is (set of scheduled memory nodes, clock, queue
contents), and among partial orderings with the same state only the best
is kept. Target one number of rounds T at a time, pruning prefixes that
can no longer finish in T rounds (the longest remaining chain of loads that
wait on each other, from any unissued load, exceeds T − clock). Don't build
this until the comparison
says it's needed.

### 6.5 From rounds to an ordering (for round-based generators)

If a generator produces round numbers instead of an ordering (section
6.4, section 6.6, or any sampler over round assignments), two rules make
the walk reproduce those rounds:

- **Every round must be closed by a wait**: for every round k before the
  last, some user in round k+1 directly uses a load issued in round k.
  Without this the walk's clock never reaches k+1 and the rounds after it
  collapse, so the ordering's real MLP is higher than the label says.
- **Within a round, users go before loads and stores** unless an edge
  forces otherwise, so no user waits on an op from its own round (this is
  what trips the lgkmcnt drain). Remaining ties break by topological
  index.

### 6.6 Alternative generator: assign rounds directly

The stage method in the MLP doc (its sections 3 and 4.2) suggests a
different generator. Instead of ordering ops one at a time, give each
load a round number and let section 6.5 turn the assignment into an
ordering. The number of rounds, T, is the knob.

Each load v has a legal range of rounds:

- **earliest(v)**: 1 if v waits on no other load; otherwise one more
  than the highest round among the loads it waits on. This is v's stage
  from the stage method.
- **latest(v)**: T minus the number of loads on the longest wait chain
  that starts at v (counting v), plus 1. Any later and the chain after v
  would not fit in T rounds.

Ordering-only edges narrow the range further: a load can't be in an
earlier round than an op it must follow. Each user goes in the round
after the latest round among the loads it reads, and a store goes in any
round at or after its predecessors'.

The menu then varies two things:

1. **T**, from ideal's `memory_time` with every operation taking 1 (every
   load as early as possible) up to the number of loads (one load per
   round). Fewer rounds means more overlap.
2. **The placement within each range** at a fixed T. Loads with slack
   (earliest < latest) can be pushed later to spread the in-flight set
   out, or pulled earlier to bunch it. The MLP doc's example is a chain
   of four loads plus four independent ones: with T = 4, the independent
   loads can all sit in round 1, giving round sizes (5, 1, 1, 1), or one
   per round, giving (2, 2, 2, 2). Same T, same average MLP, very
   different peak pressure.

That last point is why this is not the backbone. T counts rounds, not
loads in flight, so a rung of this menu does not move register pressure
predictably the way a rung of W does (6.2). It is the natural generator
when the goal is to explore *shapes* at a fixed MLP, and it is the output
format of the dominance search in 6.4. Build it if the exhaustive
comparison (6.3) shows the windowed scheduler missing good candidates
that differ in shape rather than in W.

## 7. Imposing a candidate on the full graph

Only two things in a candidate affect its timeline:

- the issue order of loads and stores (it fixes the queues);
- for each user, which loads are issued before it and which after.

The relative order of users among themselves does not matter to MLP, and
fixing it would only take freedom away from the fill-in scheduler. So
impose exactly the two facts above:

```
void ApplyOrder(order, target_graph):
  // target_graph: a build of the same region from the SAME instruction order
  // as the graph the MemoryGraph was built from.
  previous_op = null
  for memory node m in order (without the sink):
    node = target_graph.NodeFor(original_instr[m])     // MachineInstr -> SUnit -> node
    if IsLoad(m) or IsStore(m):
      if previous_op: AddEdge(previous_op, node)        // issue order
      for each user u placed before m in order: AddEdge(NodeFor(u), node)
      previous_op = node
    else:                                               // a pure user
      if previous_op: AddEdge(previous_op, node)        // issued-before set
  // AddEdge = target_graph.AddEdge(from, to, kMemoryOrderEdge, latency 0)
```

- **Same instruction order.** `buildSchedGraph` directs may-alias memory
  edges from the earlier instruction to the later one *in the current
  order*. If a pass reorders the region between the MemoryGraph build and
  the target build, those edges flip and the added edges can close a
  cycle. Build both from the same order, or re-check reachability before
  each added edge.
- **Rebuilds, not copies.** ScheduleGraph can't be copied, and the
  scheduler rebuilds it for every pass (`WithRegionGraph`). `ScheduleNode*`
  and `SUnit*` are invalid after a rebuild, so the lookup goes through
  `original_instr`, which survives rebuilds.
- **Edge kind.** A strong edge that adds no latency. `kSubgraphOrderEdge`
  already has those semantics, but a dedicated kind keeps dumps and
  debugging clear.
- **Redundant edges** (a user→load edge already implied by the chain)
  are harmless; the existing transitive reduction removes them.

After the edges are added, the existing scheduler fills in the other
instructions, and the result's register pressure is checked against the
ceiling. If it fails, the next candidate down the menu is tried.

## 8. Standalone class, not a subclass of ScheduleGraph

| | Standalone | Subclass / reuse ScheduleGraph |
|---|---|---|
| Nodes and edges | Integer indices, plain vectors | `ScheduleNode` wraps an SUnit or a proxy; `ScheduleEdge` kinds and latencies mean something else |
| Construction | Small | `BuildFromSUnits` / `BuildFromNodeSubset` copy only *direct* edges, so a closure variant would be needed |
| Register state | None needed | A `NodeRegInfoTable` and a live-in/live-out boundary are required but meaningless for a subset |
| Search | Windowed list scheduler plus a small DFS (section 6) | The existing searches drive `ScheduleConstructor`, which always carries `GCNRegisterTracker` and optimizes length/pressure `Score`s, not MLP |
| Class design | Free | No virtual methods; factories return `unique_ptr<ScheduleGraph>`; non-copyable and non-movable |

Register pressure is judged on the full graph after `ApplyOrder`, with
the existing machinery, so the MemoryGraph doesn't need it.

## 9. Prerequisite: strong-edge-only reachability (done)

Done in commit `6a4a37ec6eff`.
`ScheduleGraph::ComputeTransitiveReductionAndReachability` now skips weak
edges (`kCluster` / `kWeak`, the ordering hints `BuildFromSUnits` copies
in), so reachability, the reduced graph, and the dominator tree built on
top of them reflect strong edges only. A shakedown adds weak edges to the
test DAG and checks that they change neither reachability nor the reduced
graph.

No effect on today's schedules is expected: cluster edges are added by
DAG mutations, which run only in `postprocessDAG()`, and `WithRegionGraph`
calls only `buildSchedGraph()`.

## 10. Open questions

1. **True FLAT ops.** Resolved: FLAT is its own type, and one that counts
   in both counters is in both queues and turns on cautious mode (5.2).
2. **Hardware ordering.** The compiler treats vmcnt as decrementing in
   issue order for loads and stores together, and lgkm same-type ops in
   order except scalar loads. The compiler's behavior is now observed
   (`AMDGPUWaitcntRules.md`). Whether the hardware requires it hasn't been
   checked against AMD's documentation.
3. **Weak edges from `buildSchedGraph()`.** Believed not to happen;
   unverified.
4. **Latency numbers per type.** Resolved: LLVM's latencies already give
   vector and FLAT the same latency and LDS a much lower one, and the
   `misched.txt` latency settings override them. Scalar's default is too
   low; the fix is an alternate timing model (section 5.1).
5. **Combining MLP by type into one objective.** Deferred: one MLP over all
   tracked types for now (5.4).
6. **Region end for `use_based_mlp`.** A load with no use in the region
   ends at the region's end, when the sink waits for it. Its value is
   consumed by a later region, so this undercounts its window.
7. **Deadlock rule in the windowed scheduler** (6.2, last branch): issue
   the highest-priority load, or the one whose issue unblocks the most
   users?
8. **Non-first users.** Their position never affects MLP but does affect
   live ranges. The backbone places them as early as possible; is that
   always what the fill-in step wants?

## 11. Plan, and cheap probes before building the menu

### 11.1 First steps (planned)

Decided order (2026-11-01): steps 1–3 below, in that order, then the peak
decomposition (11.2.2) last, after deciding exactly what it should
report. The other probes in 11.2 stay on record but are not planned.

1. **The MemoryGraph itself** (section 3), with the two helpers:
   `Ideal()` (section 4) and `ScoreOrder()` (section 5).
2. **An MLP analysis pass**, modeled on `ScheduleDAGLengthAnalyzer`:
   runs after the last real scheduler, rebuilds each region's graph
   from the final instruction order, builds the MemoryGraph, and reports
   ideal MLP and the observed schedule's MLP (per class, both interval
   modes). Analysis only; it never reorders.
3. **A sweep** over the shortlist kernels, build-only with the analysis
   enabled, reporting ideal and observed MLP at the default occupancy
   and at occupancy − 1.

> **Steps 2 and 3 out of date (2026-11-10).** The analysis reports each
> kernel's memory time instead of MLP: scheduled and ideal elapsed time,
> weighted by block frequency, and their ratio (`MemoryTimeAnalysis.h`). It
> runs inside `ScheduleDAGLengthAnalyzer` rather than as its own pass.

Step 3 is probe 11.2.1 below. What it measures: whether the register
ceiling is what limits MaxOccupancy's achieved MLP. If observed MLP barely
moves when the budget grows, the ceiling isn't binding and the menu
can't help; if it jumps, the ceiling is binding and the question becomes
how much of that MLP could fit under the original ceiling with better
choices.

### 11.2 Probes that estimate headroom without building the menu

Comparing ideal to observed MLP shows the gap to the *unconstrained*
ideal. It doesn't say how much of that gap can be closed under the
register ceiling. These probes get at that question cheaply.

1. **Relax the ceiling.** Pin occupancy one or two tiers lower and
   measure observed MLP, pressure and runtime. Interpretation as in
   11.1.
2. **Decompose the pressure peak** (planned, last; details still to be
   decided). For regions at or near the register ceiling, split the
   live registers at the peak by where each value's life begins and
   ends, which says how much of the peak any ordering can move:

   | begins | ends | scheduler control |
   |---|---|---|
   | before the region | after the region | none (pass-through) |
   | before the region | in the region | the kill can move earlier |
   | in the region | after the region | the def can move later |
   | in the region | in the region | full |

   Within the values defined in the region, split off those written by
   a load, in two sub-cases: no use yet (held for memory latency, the
   MLP cost) and already used at least once (held for reuse, like any
   other value). The analyzer's register tracker already has the live
   set at every step, and the graph's entry and exit nodes own the
   live-in and live-out registers, so each group is a per-register
   lookup. Count in the same weighted units as the peak so the groups
   add up to it.

   Still to decide before building it: whether to report the peak step
   only or every step within some margin of it; the transient peak (new
   defs landed, dying uses not yet released) versus the after-instruction
   live set; and what the numbers are for. One use: the budget any memory
   ordering can spend is roughly (ceiling − everything not under the
   scheduler's control), so the achievable loads-in-flight cap is that
   divided by the average load width. An estimate, not a bound: more
   overlap also lengthens address and index live ranges.
3. **A manual menu with `sched_group_barrier`.**
   `__builtin_amdgcn_sched_group_barrier(mask, size, sync_id)` tells the
   scheduler to place groups of N instructions of a class (VMEM loads,
   VALU, …) in a given order. It works through a DAG mutation
   (`createIGroupLPDAGMutation`, already registered in the target
   machine), so the default MaxOccupancy pipeline honors it with no
   compiler changes. For two or three shortlist kernels, write a few
   hand-chosen memory orderings (all loads first; two batches;
   interleaved), compile normally, and compare pressure, occupancy,
   spills and runtime. This is the menu built by hand, judged by the
   real register allocator and real hardware. If no hand ordering beats
   MaxOccupancy under the same ceiling, the automated version won't
   either; if one does, it shows what kind of ordering wins. Forced
   groups ignore pressure, so some orderings will drop a tier or spill;
   that is a result. Only the first scheduling pass sees the mutation,
   so run with the hierarchical scheduler off.
4. **Existing search results as evidence.** The hierarchical
   scheduler's length pass already searches for minimum
   latency-exposed length under a register budget, which is close to
   maximum MLP under the ceiling. Where that search ran to completion
   and found nothing better than the plain pipeline, that is a direct
   statement about headroom on those regions, with two possible
   readings: limited search (timeouts, region size, latency-model
   error) or little real headroom. Probes 1–3 don't depend on the
   latency model, so they separate the two.

### 11.3 A mechanism worth checking alongside

Spill reloads are vector loads, so a reload's `s_waitcnt vmcnt(N)` waits
in issue order for every vector-memory op issued before it. A reload
placed mid-region would therefore drain the whole queue and collapse the
MLP of the surrounding loads, which would explain why even light
spilling costs far more than the reload's own latency. This is a
hypothesis. The `s_waitcnt` values before reloads in a spilling kernel's
ISA would confirm or kill it, and the MLP analysis pass (11.1 step 2)
would show it directly as a drop in observed MLP around the reload.
