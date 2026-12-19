//===- ScheduleDAGLengthAnalyzer.cpp - Schedule-length analysis ----------===//
//
// Implementation of the standalone schedule-length / bubble analysis pass.
// See ScheduleDAGLengthAnalyzer.h for the design rationale.
//
//===----------------------------------------------------------------------===//

#include "ScheduleDAGLengthAnalyzer.h"
#include "GCNSubtarget.h"
#include "RegionInfo.h"
#include "ScheduleLengthAnalysis.h"
#include "llvm/Analysis/MachineInstrSchedulerConfig.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/Support/raw_ostream.h"

#define DEBUG_TYPE "machine-scheduler"

using namespace llvm;
using namespace llvm::hierarchical_scheduler;

ScheduleDAGLengthAnalyzer::ScheduleDAGLengthAnalyzer(
    MachineFunction &mf, const MachineLoopInfo *mli, AAResults *aa,
    LiveIntervals *lis)
    : ScheduleDAGInstrs(mf, mli, /*RemoveKillFlags=*/false), aa_(aa),
      lis_(lis), memory_time_analysis_(&mf, mli, lis),
      memory_viz_(&mf, mli, lis), register_composition_analysis_(&mf, lis) {}

void ScheduleDAGLengthAnalyzer::schedule() {
  // scheduleRegions has already called enterRegion, so RegionBegin/RegionEnd
  // bound this region's final instruction order (whatever the previous
  // scheduler pass produced). Build the SUnit DAG over that order and analyze
  // it.
  //
  // We deliberately do NOT reorder. The MachineFunction is left exactly as we
  // found it: buildSchedGraph only reads the MIR to construct SUnits, and
  // because we never call moveInstruction the instruction order is unchanged
  // and placeDebugValues is unnecessary (no DBG_VALUE needs repositioning).
  buildSchedGraph(aa_);

  const GCNSubtarget &st =
      static_cast<const GCNSubtarget &>(MF.getSubtarget());

  if (!printed_banner_) {
    llvm::outs() << "\n=== Schedule-length analysis: " << MF.getName()
                 << " ===\n";
    printed_banner_ = true;
  }

  // Both analyses label the region with the same visit-order index (see
  // RegionInfo::GetIndex).
  const int region_index = region_index_++;
  RegionInfo region(RegionBegin, RegionEnd, *lis_, region_index, SUnits);

  // Schedule length and bubbles.
  RegionViz viz = ScheduleLengthAnalyzer::AnalyzeRegionFinalSchedule(
      SUnits, st, MF, *lis_, MF.getRegInfo(), region, region_index);

  // Memory time. It also takes the region's raw-lens length and floor, for
  // the whole schedule times, so it runs before viz is moved away below.
  memory_time_analysis_.AnalyzeRegion(SUnits, region, region_index,
                                      viz.raw.length, viz.raw.floor);
  memory_viz_.AnalyzeRegion(SUnits, region, region_index, viz.raw.length,
                            viz.raw.floor);

  // The live registers at the region's VGPR and SGPR peaks.
  register_composition_analysis_.AnalyzeRegion(SUnits, region, region_index);

  // Keep the region's length data for the viewer's JSON.
  regions_by_block_[BB->getNumber()].push_back(std::move(viz));
}

void ScheduleDAGLengthAnalyzer::finalizeSchedule() {
  // Report the function's memory time and its register peaks. This comes
  // before the early return below, so a function with no regions still gets
  // its rows.
  memory_time_analysis_.Report();
  register_composition_analysis_.Report();

  // Flush one JSON file per function for the HTML viewer. Skip functions with
  // no schedulable region (nothing to visualize).
  if (regions_by_block_.empty()) {
    return;
  }
  const std::string scheduler =
      MachineInstrSchedulerConfig::GetConfig().GetSchedulerAsString();
  ScheduleLengthAnalyzer::WriteVizJson(MF, scheduler, regions_by_block_);
  memory_viz_.WriteJson(scheduler);
}
