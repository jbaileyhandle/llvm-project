//===- RegisterCompositionAnalysis.cpp - Live registers at the peak -------===//
//
// See RegisterCompositionAnalysis.h.
//
//===----------------------------------------------------------------------===//

#include "RegisterCompositionAnalysis.h"

#include <fstream>
#include <memory>
#include <string>

#include "CsvUtil.h"
#include "GCNRegPressure.h"
#include "GCNSubtarget.h"
#include "RegionInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "SearchProgressLog.h"
#include "llvm/ADT/StringRef.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/ScheduleDAG.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

namespace {

using PressurePeak = RegisterCompositionAnalysis::PressurePeak;

// The two register files.
enum class RegisterFile { kVgpr, kSgpr };

// The register file's name, for messages.
StringRef RegisterFileName(RegisterFile file) {
  return (file == RegisterFile::kVgpr) ? "VGPR" : "SGPR";
}

// The tracker's count for the register file in `pressure`.
int CountFor(RegisterFile file, const GCNRegPressure &pressure,
             const GCNSubtarget &st) {
  if (file == RegisterFile::kVgpr) {
    return static_cast<int>(pressure.getVGPRNum(st.hasGFX90AInsts()));
  }
  return static_cast<int>(pressure.getSGPRNum());
}

// Where one register file's count peaks in a region's final order.
struct RegionPeak {
  int count = 0;  // the tracker's count at the peak
  int step = -1;  // the first step that reaches it
};

// Walk 1: schedules `order` with a fresh tracker and finds the step where the
// register file's count peaks. Each step's count is the one Schedule()
// returns: after the step's defs are live and before its dying uses are freed.
RegionPeak FindRegionPeak(RegisterFile file, const ScheduleGraph &graph,
                          ArrayRef<const ScheduleNode *> order) {
  const GCNSubtarget &st = graph.GetSubtarget();
  GCNRegisterTracker tracker(graph);

  RegionPeak peak;
  for (int step = 0; step < static_cast<int>(order.size()); ++step) {
    const int count = CountFor(file, tracker.Schedule(order[step]), st);

    // Keep the first step that reaches the highest count.
    if (count > peak.count) {
      peak.count = count;
      peak.step = step;
    }
  }
  return peak;
}

// Walk 2: replays `order` with a fresh tracker up to `step`, and returns the
// live registers at the point that step's Schedule() counts. They're taken
// just before the step is scheduled, since ComputeEdgePeakComposition answers
// for a node that's about to be.
RegisterComposition ComputeCompositionAtStep(
    const ScheduleGraph &graph, ArrayRef<const ScheduleNode *> order, int step) {
  GCNRegisterTracker tracker(graph);
  for (int earlier_step = 0; earlier_step < step; ++earlier_step) {
    tracker.Schedule(order[earlier_step]);
  }
  return tracker.ComputeEdgePeakComposition(order[step]);
}

// The groups' live lanes, summed.
int SumLiveLanes(const RegisterSizeGroups &groups) {
  int live_lanes = 0;
  for (const RegisterSizeGroup &group : groups) {
    live_lanes += group.live_lanes;
  }
  return live_lanes;
}

// Check 2 (see RegisterCompositionAnalysis.h): warns if the groups' live lanes
// don't add up to the tracker's count at the peak.
void WarnIfLanesDiffer(RegisterFile file, const MachineFunction &mf,
                       const PressurePeak &peak) {
  const int group_lanes = SumLiveLanes(peak.groups);
  if (group_lanes == peak.tracker_register_count) {
    return;
  }
  llvm::outs() << "RegisterCompositionAnalysis WARNING: " << mf.getName()
               << " region " << *peak.region_index << ": the "
               << RegisterFileName(file) << " groups' live lanes add up to "
               << group_lanes << ", but the tracker counts "
               << peak.tracker_register_count << "\n";
}

// Replaces `function_peak` with the region's peak for the register file, if
// that's higher than every earlier region's.
void UpdatePeak(RegisterFile file, const ScheduleGraph &graph,
                ArrayRef<const ScheduleNode *> order, int region_index,
                PressurePeak &function_peak) {
  // Walk 1: where this file's count peaks in the region.
  const RegionPeak region_peak = FindRegionPeak(file, graph, order);

  // Only a peak higher than every earlier region's replaces the function's.
  if (region_peak.count <= function_peak.tracker_register_count) {
    return;
  }

  // Walk 2: the live registers at that step.
  const RegisterComposition composition =
      ComputeCompositionAtStep(graph, order, region_peak.step);

  function_peak.tracker_register_count = region_peak.count;
  function_peak.region_index = region_index;
  function_peak.groups =
      (file == RegisterFile::kVgpr) ? composition.vgpr : composition.sgpr;
  WarnIfLanesDiffer(file, graph.GetMachineFunction(), function_peak);
}

// Prints one register file's peak and its non-empty groups as one line.
void PrintPeak(RegisterFile file, const PressurePeak &peak) {
  llvm::outs() << "\t" << RegisterFileName(file) << " peak "
               << peak.tracker_register_count;
  if (!peak.region_index) {
    llvm::outs() << " (no live registers)\n";
    return;
  }
  llvm::outs() << " in region " << *peak.region_index << ":";
  for (const RegisterSizeGroup &group : peak.groups) {
    if (group.virtual_register_count == 0) {
      continue;
    }
    llvm::outs() << " size " << group.size << ": "
                 << group.virtual_register_count << " registers, "
                 << group.live_lanes << " live lanes;";
  }
  llvm::outs() << "\n";
}

// Appends one register file's columns to a CSV row: the tracker's count at
// the peak, the peak's region (empty when none), then each group's register
// count and live lanes, in kRegisterSizes order.
void AppendPeakColumns(const PressurePeak &peak, raw_ostream &row) {
  row << "," << peak.tracker_register_count << ",";
  if (peak.region_index) {
    row << *peak.region_index;
  }
  for (const RegisterSizeGroup &group : peak.groups) {
    row << "," << group.virtual_register_count << "," << group.live_lanes;
  }
}

// Appends a function's peaks as one row of register_composition.csv (one line
// in the file):
//   function,
//   vgpr_count,vgpr_region,
//   vgpr_size_1_registers,vgpr_size_1_live_lanes, ... (each size in
//     kRegisterSizes: 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 16, 32),
//   sgpr_count,sgpr_region,
//   sgpr_size_1_registers,sgpr_size_1_live_lanes, ... (the same sizes)
// The function is the demangled signature kernel_resource_usage.csv uses, so
// the harness can match kernels across the two files. A signature has commas
// between its parameters, so it's quoted.
//
// Like ideal_time_analysis.csv: each clang process of a build appends and
// never empties the file, the harness deletes it before each build, and
// there's no header row, since every process would write its own.
void AppendCsvRow(StringRef mangled_function_name, const PressurePeak &vgpr,
                  const PressurePeak &sgpr) {
  std::string row;
  raw_string_ostream row_stream(row);

  // The function, then each register file's columns.
  row_stream << QuoteCsvField(
      MachineInstrSchedulerConfig::DemangleFunctionSignature(
          mangled_function_name.str()));
  AppendPeakColumns(vgpr, row_stream);
  AppendPeakColumns(sgpr, row_stream);
  row_stream << "\n";

  // Several clang processes of one build can append at the same time. Sending
  // the whole row in one write to a file opened for appending keeps rows from
  // mixing (see AppendCsvRow in MemoryTimeAnalysis.cpp).
  std::ofstream csv_file("register_composition.csv", std::ios::app);
  if (!csv_file) {
    return;
  }
  csv_file << row_stream.str();
}

// Warns if our tracker's peak for a region differs from LLVM's, for one
// register file. Both peaks must be for the same instruction order.
void WarnIfPeakDiffersFromLlvm(RegisterFile file, const MachineFunction &mf,
                               int region_index,
                               const GCNRegPressure &tracker_peak,
                               const GCNRegPressure &llvm_peak) {
  const GCNSubtarget &st = mf.getSubtarget<GCNSubtarget>();
  const int tracker_count = CountFor(file, tracker_peak, st);
  const int llvm_count = CountFor(file, llvm_peak, st);
  if (tracker_count == llvm_count) {
    return;
  }
  llvm::outs() << "RegisterCompositionAnalysis WARNING: " << mf.getName()
               << " region " << region_index << ": our tracker's "
               << RegisterFileName(file) << " peak is " << tracker_count
               << ", but LLVM's is " << llvm_count << "\n";
}

} // namespace

RegisterCompositionAnalysis::RegisterCompositionAnalysis(
    const MachineFunction *mf, const LiveIntervals *lis)
    : mf_(mf), lis_(lis) {}

void RegisterCompositionAnalysis::AnalyzeRegion(MutableArrayRef<SUnit> sunits,
                                                const RegionInfo &region,
                                                int region_index) {
  // A region with no instructions has no live registers to add.
  if (sunits.empty()) {
    return;
  }

  // The region's graph, from its final order. Register tracking doesn't use
  // latencies, so the latency settings don't matter; these leave the edges as
  // LLVM gave them.
  std::unique_ptr<ScheduleGraph> graph = ScheduleGraph::BuildFromSUnits(
      sunits, *mf_, *lis_, mf_->getRegInfo(), region,
      /*latency_divisor=*/1, /*count_live_out_latency=*/false);

  // Our tracker's peak is only a number of live registers with
  // registers.count_by=live. Otherwise there's nothing to compare below.
  RecordAssignedRegisters(*graph, mf_->getName(), region_index);
  if (graph->GetInputScheduleConstructor()
          .GetPressureTracker()
          .GetAssignerOrNull() != nullptr) {
    return;
  }

  // Compare our tracker's peaks with LLVM's. Both are for the final order: our
  // tracker scheduled it when the graph was built, and we run LLVM's
  // GCNDownwardRPTracker over it.
  const GCNRegPressure &tracker_peak =
      graph->GetInputScheduleConstructor().GetPressureTracker().GetPeakPressure();

  // Walk [begin, end) forward, letting LLVM's downward tracker
  // compute the per-dimension peak pressure from LiveIntervals.
  GCNDownwardRPTracker llvm_tracker(*lis_);
  GCNRegPressure llvm_peak;
  if (llvm_tracker.reset(*region.Begin())) {
    llvm_tracker.advance(region.Begin(), region.End());
    llvm_peak = llvm_tracker.moveMaxPressure();
  }

  WarnIfPeakDiffersFromLlvm(RegisterFile::kVgpr, *mf_, region_index,
                            tracker_peak, llvm_peak);
  WarnIfPeakDiffersFromLlvm(RegisterFile::kSgpr, *mf_, region_index,
                            tracker_peak, llvm_peak);

  // The final order: the entry node, which makes the region's live-in
  // registers live, then the instructions, then the exit node.
  const ArrayRef<const ScheduleNode *> order =
      graph->GetInputScheduleConstructor().GetScheduleOrder();

  // Each register file's peak, if it's higher than every earlier region's.
  UpdatePeak(RegisterFile::kVgpr, *graph, order, region_index, vgpr_peak_);
  UpdatePeak(RegisterFile::kSgpr, *graph, order, region_index, sgpr_peak_);
}

void RegisterCompositionAnalysis::Report() const {
  llvm::outs() << "\n=== Register-composition analysis: " << mf_->getName()
               << " ===\n";
  PrintPeak(RegisterFile::kVgpr, vgpr_peak_);
  PrintPeak(RegisterFile::kSgpr, sgpr_peak_);
  AppendCsvRow(mf_->getName(), vgpr_peak_, sgpr_peak_);
}
