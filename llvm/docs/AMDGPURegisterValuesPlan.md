# Register values: fixing the Hier register tracker's overcount

Status: design agreed 2026-11-29. Steps 1 and 2 are committed. Steps 3 to 8 are
not started. Mark each step done here as it finishes.

All code paths below are under `llvm/lib/Target/AMDGPU/HierarchicalScheduler/`
unless they say otherwise.

## 1. The problem

`GCNRegisterTracker` counts the readers left for each virtual register and frees
the whole register when that count reaches 0. Being live-out counts as a read.
That rule is right for SSA code, but scheduling runs after SSA form is gone, so
one register can hold several values in turn.

What goes wrong:

1. **Loop registers.** A register can be read early and rewritten later. Nothing
   needs it in between, but the rewrite's live-out read keeps it counted.
2. **Lanes.** A register is freed all at once, not lane by lane.
3. **Writes nothing reads** aren't counted. LLVM counts them at their
   instruction.
4. **Subgraphs.** `ComputeSubgraphRegisterBoundary` assumes each lane of each
   register is written once. That's false here.

Evidence, from the crc64 benchmark (MaxOccupancy build):

| | Our tracker | LLVM's | Allocated |
|---|---|---|---|
| VGPR peak, whole kernel | 44 | 31 | 32 |
| VGPR peak, region 14 | 44 | 28 | |
| SGPR peak, region 14 | 18 | 20 | |
| VGPR peak, MaxIlp build | 67 | 57 | 58 |

The investigation is in
`/home/jbaile/gpu2/sandbox/investigations/2026_11_28_crc64_tracker_above_allocated/`
(read its `README.md`; it was written before steps 1 and 2).

## 2. Goals

- **Simplicity and generality come first.** It should be possible to change or
  extend this later without replacing the approach. Keep special cases out.
- Our VGPR and SGPR peaks for a region match LLVM's `GCNDownwardRPTracker` for
  the same order.
- The tracker works for every valid order the search tries, including undo.
- `Schedule` and `Unschedule` stay fast. The search is limited by wall-clock
  time.
- New tests use hand-made tables and graphs, with no compiled program.
- One lasting representation of register info, not two.
- 16-bit halves of a register don't need special handling, but must not stop
  the compile with an error.

## 3. The design

### 3.1 Values

Keep the tracker's rule (count readers left, free at zero). Change what it
counts: **values** instead of registers.

- A **lane** is one bit of a `LaneBitmask`, as in LLVM. On AMDGPU each bit is a
  16-bit half, so a 32-bit register has 2 lanes and a 64-bit one has 4. Our
  code never needs to know that.
- A **register lane** is one lane of one virtual register. Its **register lane
  id** is its position in the table's list of register lanes.
- A **value** is one write of one register lane, plus the nodes that read that
  write. Each value has exactly one writer.

From here on, where it's clear which register is meant, "lane" is short for
"register lane". Names in the code always use the full term.

Example: crc64's loop register `%833` is live-in, read, rewritten, and live-out.
Today that is one thing that's counted the whole way through. With values it's
two per lane: the live-in value, freed at its last read, and the rewrite's
value, counted from the rewrite on.

### 3.2 The table (`NodeRegInfo.h`)

Maps, and vectors used like maps, are named `x_to_y`.

```cpp
// One lane of one virtual register. `lane` is one bit of a LaneBitmask.
struct RegisterLane {
  unsigned reg;
  LaneBitmask lane;
};

// One write of one register lane, and how many nodes read that write.
struct RegisterValue {
  int register_lane_id;       // index into the table's register lanes
  int writer_graph_local_id;  // the node that writes it
  int reader_count;           // nodes that read it; the exit node reads
                              // live-outs
};

struct NodeRegInfo {
  SmallVector<int, 8> values_written;  // value ids
  SmallVector<int, 8> values_read;     // value ids
};

class NodeRegInfoTable {
  std::vector<NodeRegInfo> entries_;          // indexed by graph_local_id
  std::vector<RegisterLane> register_lanes_;  // indexed by register lane id
  std::vector<RegisterValue> values_;         // indexed by value id
};
```

Register lanes and values are numbered from 0, so the tracker can use plain
arrays. A write nothing reads is a value with `reader_count == 0`; it needs no
separate list. A subgraph proxy's entry is empty.

### 3.3 Numbering the values

Filling a table has two stages:

1. **Record** each node's register reads and writes as (register, lane mask).
   `BuildForGraph` does this from the instructions, as it does today. It also
   records writes marked dead, in a separate `dead_defs` list next to `defs`
   and `uses`. Until step 7, `defs` must keep leaving dead writes out, because
   the old tracker still reads it. Tests record by hand with `AddDef` /
   `AddDeadDef` / `AddUse`.
2. **Number**, in `NodeRegInfoTable::NumberValues(order)`. `order` is the
   input order as graph_local_ids: the entry node, the instructions, the exit
   node. Walk it, keeping "the current value" for each lane.
   - Handle a node's reads before its writes, so an in-place update
     (`R = ADD 20, R`) reads the old value.
   - A read of a lane reads that lane's current value. List the value once per
     node and add 1 to its `reader_count`.
   - A write of a lane starts a new value, written by this node, which becomes
     the lane's current value. Writes come from both `defs` and `dead_defs`.
     These don't need merging. If a node has the same lane in both lists, it
     writes two values there, but the tracker still counts the lane once.
   - The entry node writes the live-in lanes. The exit node reads the live-out
     lanes.
   - Every node with defs, dead defs or uses must be in `order` exactly once.
     Subgraph proxies have none, so they can be left out.
   - Stop with an error if the table already has values, a node is in `order`
     twice, or a node that must be in `order` is missing.

Real graphs and tests run the same stage 2. Once steps 3 to 7 are done, the
(register, mask) lists from stage 1 exist only while a table is being built.

**Where the input order comes from.** Only `BuildForGraph` needs it, and it
builds it from the graph it's given: the entry node, then the graph's node list
without the entry and exit nodes, then the exit node. It numbers the values
there and returns the finished table. No other function receives an order.
Tests pass their own.

The node list holds the instructions in the order they sit in the block:
`CreateLeafNodesFromSUnits` creates one node per instruction in the order LLVM
hands them over. `Nodes()` doesn't document that. `PopulateInputScheduleConstructor`
relies on it too, and stops the compile if the instructions aren't in strictly
increasing input order. It runs right after the table is built.
`BuildForGraph`'s comment should say it relies on this and name that check.

The numbering uses input order, not topological order, because the input order
is the program whose meaning the values record. The two give the same numbering
whenever the edges order every read and write (see section 4).

A subgraph runs no numbering walk and needs no order (see 3.7).

Numbering uses only each node's reads and writes, not LiveIntervals. During a
search LiveIntervals still describes the input order, so it can't be relied on
for other orders.

**Open point for step 3:** a read of a lane that has no current value (nothing
in the region wrote it and it isn't live-in). Skip the read, and note in the
step's report whether this ever happens on dfs_test.

### 3.4 Tracker rules (`GCNRegisterTracker`)

State:

| Today | New |
|---|---|
| `DenseMap<unsigned, int> remaining_uses_`, per register | `std::vector<int> value_id_to_readers_left_` |
| none | `std::vector<int> register_lane_id_to_live_value_count_` |
| `live_regs_`: each register's mask of occupied lanes | unchanged |
| `cur_pressure_`, `max_pressure_` | unchanged |
| `def_prev_masks`, `kill_masks` in the undo record | removed |

`Schedule(node)`, in the same three phases as today:

1. Each value the node writes becomes live.
2. Record the peak.
3. Each value the node reads loses one reader. Free every value that now has
   no readers left, including a value this node just wrote that has
   `reader_count == 0`.

`Unschedule(node)` is the same arithmetic backwards. Nothing needs saving
except what the undo record already holds for the peak and the areas.

**Turning live values into a register count.** A lane is occupied while at
least one live value is in it:

- A value becoming live adds 1 to
  `register_lane_id_to_live_value_count_[register_lane_id]`. A value being
  freed subtracts 1.
- Only when that number goes 0→1 or 1→0: flip the lane's bit in the register's
  mask in `live_regs_`, and call `GCNRegPressure::inc(reg, old_mask, new_mask)`
  to adjust `cur_pressure_`.

Nothing is recomputed when the count is read. Each `inc` call changes one bit,
which satisfies its requirement that a call only adds lanes or only removes
them.

Why the number is there: during `R = ADD 20, R` the old and new values are both
live in the same lanes. The numbers go 1→2→1, the mask never changes, and R is
counted once, as LLVM does. For `R2 = ADD 20, R1` the values are in different
registers, so both are counted at that instruction. No "in-place update" flag
or check is needed, and `Unschedule` needs none either.

16-bit halves: `inc` calls `SIRegisterInfo::getNumCoveredRegs`, which counts a
32-bit register once if either of its two bits is set. So halves need no code.

Whether a value is live depends only on which nodes are scheduled, not their
order. The search's pruning relies on that.

### 3.5 Ranking counts

These `GCNRegisterTracker` functions are called from `SearchPolicies.cpp`. The
unit changes from "one register of any size" to "one value".

| Function | New meaning |
|---|---|
| `GetDefCount` | values the node writes that have readers |
| `CountLastUses` | values the node reads that have one reader left |
| `GetNetDefMinusLastUse` | the difference |

A 64-bit register now weighs twice a 32-bit one. The "pure reader" filter
(`GetDefCount == 0`) keeps its meaning.

### 3.6 ILP tracker (`IlpTracker.cpp`)

Same rule and same unit as today: a write of a register opens an entry, and the
first later read closes it and scores the distance. The key changes from the
register to **(writer node, register)**.

- A write opens one entry per register written, however many values that is.
- A read looks up the entry for the value it reads. If it's already closed
  (for example by the register's other half), it does nothing.
- Values with `reader_count == 0` don't open an entry.
- The special case in `OpenDefs` for a re-def with no read in between goes
  away, since a rewrite has a different key.

Scores are expected to change where a register is rewritten.

### 3.7 Subgraph tables

A subgraph's table is the parent's table cut down to the values its members
touch:

- A value written by a non-member is written by the subgraph's entry node.
- A value read by any non-member gets one read by the subgraph's exit node.
  A value has an outside reader when the parent's `reader_count` is higher than
  the number of members that read it.
- A value no member reads or writes isn't listed by any node of the subgraph,
  so its tracker never counts it. This keeps today's rule that registers
  passing through a subgraph aren't counted in it.
- Lanes and values keep the parent's ids. The subgraph's table has the same
  lanes and the same number of values as the parent's, and each member's
  entry is copied as it is. No numbering walk runs for a subgraph, so a
  subgraph needs no input order.

Example, parent nodes A, B, C, D with subgraph {B, C}:

| Parent value | Written by | Read by | In the subgraph's table |
|---|---|---|---|
| v1 | A | B | written by entry, read by B |
| v2 | B | C | written by B, read by C |
| v3 | C | D | written by C, read by exit |
| v4 | B | C, D | written by B, read by C and exit |
| v5 | A | D | present but listed by no node |
| v6 | C | nobody | written by C, no readers |

This is one function on `NodeRegInfoTable` that takes the parent's table and
the members. It needs no graph, so it can be tested on a hand-made table. It
replaces `ComputeSubgraphRegisterBoundary`, and `BuildSubgraphRegInfoTable`
becomes a call to it. `CreateSubgraphBoundaryNodes` stops taking live-in and
live-out masks. A subgraph of a subgraph needs nothing extra.

**Possible later change, not planned:** renumber a subgraph's lanes and values
from 0, keeping only the ones its members touch. That would make a subgraph
tracker's arrays as small as the subgraph instead of as large as the parent.
Do it only if the arrays' size turns out to matter.

### 3.8 Other readers of the table

- `ScheduleGraph::GetLiveOutRegs`: the registers and lanes of the values the
  exit node reads.
- `ComputeEdgePeakComposition`, `DescribeRegOps`: take lanes from the node's
  values. Expected to be mechanical; say so if it isn't.
- Not affected: `RegisterTracker.cpp` (the old tracker, with its own lists) and
  `MemoryViz.cpp` (builds its own lists).

## 4. What the design relies on

- **The same reads fall between the same writes in every valid order.** The
  numbering is done once, on the input order, so it's right for another order
  only if this holds.
  - **Registers with more than one write: checked in the code.**
    `buildSchedGraph` orders all the writes and keeps each read between the
    same two writes. Hier copies those edges.
  - **Registers with one write in the whole function: LLVM's assumption, not
    an edge.** LLVM adds no edge from a read to a later write of such a
    register (`addVRegDefDeps` in `lib/CodeGen/ScheduleDAGInstrs.cpp` returns
    at its `hasOneDef` shortcut). It assumes the one write comes before every
    read. A read above the only write, in the same block, needs a loop
    register with no value before the loop. Whether that ever happens in our
    benchmarks hasn't been checked.
  - If the search did swap such a pair, the program would be wrong. That's a
    gap in LLVM's graph, which LLVM's own schedulers share, and not something
    the tracker decides. The register count would still be right: the old and
    new values are in the same lanes, so the register is counted once, as
    LLVM would count it.
- **Speed is unmeasured.** One value per bit means a 32-bit register does twice
  the bookkeeping. If step 5 shows a slowdown, values could cover several bits
  that are always written and read together. That would change only the
  numbering. Don't do it unless the measurement calls for it.
- **Agreement with LLVM is a prediction**, supported by crc64 and by the
  direction of the 11 `DIFF` lines (see step 5). It isn't proven.
- `llvm/docs/AMDGPURegisterHalvesPlan.md` (parked) would change the edges
  between the 32-bit halves of 64-bit registers. Per-lane values should fit it.
  That hasn't been checked.

## 5. Steps

Each step builds and passes its checks on its own. Ask for commit approval at
each commit point, and push after committing.

### Done

- **Step 1** (3ad6f10ec087). `RegisterCompositionAnalysis` warns when our
  region peak differs from LLVM's downward tracker. Warnings start with
  `RegisterCompositionAnalysis WARNING:`.
- **Step 2** (abfbf4de6006). The checks against LLVM's upward tracker start
  from the graph's live-outs.

### Step 3: values in the table

- Add `RegisterLane`, `RegisterValue`, `values_written` / `values_read`, and
  the numbering walk.
- `BuildForGraph` also records writes marked dead, for numbering only.
- `defs` / `uses` stay exactly as they are (still without dead writes), and
  nothing reads the values yet.
- Existing hand-made tests that fill a table get one added call that numbers
  the values.
- New shakedown on hand-made tables:
  - a loop register (live-in, read, rewritten, live-out)
  - an in-place update
  - a 64-bit register written one half at a time
  - a write nothing reads
  - a register that only passes through
- Checks: shakedowns pass; dfs_test assembly is unchanged.

### Step 4: subgraph tables

- Add the function from 3.7 and use it to fill a subgraph table's values.
- The old boundary code stays, still filling `defs` / `uses`.
- New shakedown using the example table in 3.7.
- Checks: shakedowns pass; dfs_test assembly is unchanged.

### Step 5: switch the tracker

- `GCNRegisterTracker` follows 3.4. The ranking counts follow 3.5. The readers
  in 3.8 other than `GetLiveOutRegs` switch too.
- Before the change, record the search's calls per second on crc64 region 14,
  to compare afterwards.
- Checks:
  - crc64 MaxOccupancy VGPR peak goes 44→31; MaxIlp goes 67→57.
  - crc64 MaxOccupancy region 14 goes 44→28 VGPRs and 18→20 SGPRs.
  - Step 1's warnings on crc64 are gone.
  - Count the `<-- DIFF` lines the dfs_test tracker shakedown prints
    (`VerifyGCNRegisterTracker`; 11 today, all with our count higher). If
    there are none, change the shakedown so a difference fails. If any remain,
    report each one and decide with the user.
  - MaxOccupancy and MaxIlp assembly is unchanged. Hier's may change.
  - A Hier build's log shows no new rejections from
    `VerifyPressureWithLlvmTracker`.
  - Calls per second, before and after.
- **Then stop for a review by Fable** before step 6. The review covers the new
  tracker code and whether the search's pruning still holds.

### Step 6: switch the ILP tracker

- `IlpTracker` follows 3.6.
- Checks: shakedowns pass. Score changes are expected; report how large.

### Step 7: remove the old lists

- Delete `defs` / `uses`, `dead_defs`, `RegMask` and
  `ComputeSubgraphRegisterBoundary`. Remove the mask arguments of
  `CreateSubgraphBoundaryNodes`.
- `GetLiveOutRegs` reads values.
- The (register, mask) lists from stage 1 of 3.3 move out of the table, so
  they exist only while a table is being built.
- Checks: it builds; shakedowns pass; dfs_test assembly matches step 6's.

### Step 8: collect the data again

- Re-run the register-composition collection over the 80 benchmarks. This is
  needed anyway for clean regression data.
- Look at whatever step 1 warnings that run prints.

## 6. Expected side effects

- Hier's schedules can change, because its pressure numbers drop.
- The hand-picked `registers.vgpr_buffer` / `registers.sgpr_buffer` may be too
  small until the regression replaces them.
- The overnight results in
  `/home/jbaile/Dropbox/Grad_School/Research/logs/2026_11/2026_11_28/` were
  collected before the fix. They serve as the "before".

## 7. Commands

```
cd /home/jbaile/gpu2/llvm_repos/llvm-project/build && ninja LLVMAMDGPUCodeGen

cd /home/jbaile/gpu2/sandbox/HierarchicalSchedulerUnitTests/dfs_test
make SCHEDULER="HierarchicalScheduler run_shakedowns" > shakedown.log 2>&1
```

Environment for the dfs_test build:
`HIP_CLANG_PATH=/home/jbaile/gpu2/llvm_repos/llvm-project/build/bin`,
`ROCM_PATH=/opt/rocm-5.7.1`, `/opt/rocm-5.7.1/bin` on `PATH`, and
`MISCHED_CONFIG_FILE` unset.

Never run ninja while another build is running.

Compare assembly ignoring the `.ident` line. Hier's occupancy search is
wall-clock limited, so compare Hier assembly only on dfs_test.
