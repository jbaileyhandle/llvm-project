# HierarchicalScheduler source files. Compiled as part of AMDGPUCodeGen
# (not a separate library) so we can call functions from GCNRegPressure,
# SIRegisterInfo, etc. without circular link dependencies.
#
# The parent CMakeLists.txt does add_subdirectory(HierarchicalScheduler)
# before add_llvm_target(AMDGPUCodeGen ...) to pick up this variable,
# then includes ${HIERARCHICAL_SCHEDULER_SOURCES} in the source list.
#
# Paths are relative to the parent directory (lib/Target/AMDGPU/).

set(HIERARCHICAL_SCHEDULER_SOURCES
  HierarchicalScheduler/ScheduleDAGHierarchicalScheduler.cpp
  HierarchicalScheduler/WholeKernelScheduleSearch.cpp
  HierarchicalScheduler/ScheduleDAGLengthAnalyzer.cpp
  HierarchicalScheduler/HierarchicalConfig.cpp
  HierarchicalScheduler/Shakedowns.cpp
  HierarchicalScheduler/MaliciousScheduler.cpp
  HierarchicalScheduler/OrderReplay.cpp
  HierarchicalScheduler/InstrText.cpp
  HierarchicalScheduler/ScheduleGraph.cpp
  HierarchicalScheduler/DominatorTree.cpp
  HierarchicalScheduler/RegisterTracker.cpp
  HierarchicalScheduler/GCNRegisterTracker.cpp
  HierarchicalScheduler/RegisterOccupancyModel.cpp
  HierarchicalScheduler/MemoryGraph.cpp
  HierarchicalScheduler/TierPressure.cpp
  HierarchicalScheduler/WaitQueues.cpp
  HierarchicalScheduler/MlpTracker.cpp
  HierarchicalScheduler/NodeRegInfo.cpp
  HierarchicalScheduler/ScheduleLengthTracker.cpp
  HierarchicalScheduler/IlpTracker.cpp
  HierarchicalScheduler/HwPipeClass.cpp
  HierarchicalScheduler/PipeStalenessTracker.cpp
  HierarchicalScheduler/MaxScheduleCycleHeap.cpp
  HierarchicalScheduler/ScheduleConstructor.cpp
  HierarchicalScheduler/RegionInfo.cpp
  HierarchicalScheduler/BranchAndBoundSearch.cpp
  HierarchicalScheduler/FinishableSetCache.cpp
  HierarchicalScheduler/FitOrderedReadyList.cpp
  HierarchicalScheduler/RegisterSearchLimits.cpp
  HierarchicalScheduler/SearchPolicies.cpp
  HierarchicalScheduler/SubgraphInfo.cpp
  HierarchicalScheduler/SubgraphFormation.cpp
  HierarchicalScheduler/ScheduleSubgraph.cpp
  HierarchicalScheduler/ScheduleTiming.cpp
  HierarchicalScheduler/DecomposeAndSchedule.cpp
  HierarchicalScheduler/Peephole.cpp
  HierarchicalScheduler/SubgraphDagDump.cpp
  HierarchicalScheduler/AppendToCsv.cpp
  HierarchicalScheduler/SearchOutcomeLog.cpp
  HierarchicalScheduler/SearchProgressLog.cpp
  HierarchicalScheduler/ScheduledSetTracker.cpp
  HierarchicalScheduler/ParetoHistoryTracker.cpp
  HierarchicalScheduler/PressureHistoryTracker.cpp
  HierarchicalScheduler/PartitionDag.cpp
  HierarchicalScheduler/BfsDpSearch.cpp
  HierarchicalScheduler/MinCutFormation.cpp
  HierarchicalScheduler/ScheduleLengthAnalysis.cpp
  HierarchicalScheduler/MeanValueAnalysis.cpp
  HierarchicalScheduler/MemoryTimeAnalysis.cpp
  HierarchicalScheduler/MemoryViz.cpp
  HierarchicalScheduler/OccupancySelection.cpp
  HierarchicalScheduler/RegisterCompositionAnalysis.cpp
  HierarchicalScheduler/FunctionLiveRanges.cpp
  HierarchicalScheduler/AllocationSimulator.cpp
  HierarchicalScheduler/AllocationCheck.cpp
  PARENT_SCOPE
)

# Build the dagP partitioner (used by MinCutFormation) as a static library,
# so the `dagp` target exists before AMDGPUCodeGen links it.
add_subdirectory(dagp)

# NOTE: We would like to keep asserts enabled in our code even in release
# builds (-UNDEBUG), but this causes ABI incompatibility with the rest of LLVM.
# Some LLVM classes have different layouts depending on NDEBUG (e.g., extra
# debug-only fields), so mixing assert-enabled and assert-disabled code in the
# same process causes memory corruption. We must match the rest of LLVM's
# NDEBUG setting.
