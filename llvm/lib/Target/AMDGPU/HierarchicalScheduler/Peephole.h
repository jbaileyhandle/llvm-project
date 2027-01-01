//===- Peephole.h - Lower a region's register use in windows ----*- C++ -*-===//
//
// The occupancy pass's last step, if occupancy.peephole is on. It takes the
// order that the other searches found, and searches it again one window at a
// time. A window is a range of neighboring instructions. They can take any
// order that their dependencies allow, while every other instruction stays
// where it is.
//
// It helps because the other searches have limits that a window doesn't. A
// search of the whole region often runs out of time long before it has tried
// most orders. Decompose fixes the order inside each subgraph before it
// combines them, so it can't change those orders anymore. A window is small
// enough to search well, and it can hold instructions from several subgraphs.
//
// A region's occupancy only depends on the place where it uses the most
// registers. So the peephole always works there, and not on the whole region.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_PEEPHOLE_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_PEEPHOLE_H

#include "SearchDeadlines.h"
#include "SearchResult.h"

namespace llvm {

class LiveIntervals;

namespace hierarchical_scheduler {

class ScheduleGraph;

/// Lowers the register use of `graph`'s input order. The result always has a
/// schedule, and its occupancy score is at least the input order's.
///
/// It repeats these steps:
///   1. Find the instruction where the order uses the most registers.
///   2. Search a window of 16 instructions around it. If that doesn't help, try
///      windows that start further back or further ahead, then bigger ones, up
///      to 48 instructions.
///   3. As soon as a window helps, keep its order and go back to step 1.
///
/// The result's termination cause says why it stopped:
///   - kPolicySatisfied: the order meets the kernel's occupancy target.
///   - kNoImprovement: no window helped.
///   - kTimedOut: it reached `deadline`.
///
/// Searching a window takes at most `time_per_instr_us` for each of its
/// instructions, and never goes on past `deadline`.
SearchResult RunPeephole(const ScheduleGraph &graph, const LiveIntervals &lis,
                         int time_per_instr_us, SearchDeadline deadline);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_PEEPHOLE_H
