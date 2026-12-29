//===- AllocationSimulator.h - Predict LLVM's VGPR allocation ---*- C++ -*-===//
//
// Predicts how many VGPRs LLVM's register allocator will use for a function's
// current instruction order.
//
// Counting live registers can be too low. A 128-bit register needs four places
// in a row, and the free places may not be next to each other. How often that
// happens depends on the order in which the allocator gives registers their
// places, so this copies that order (DefaultPriorityAdvisor::getPriority in
// RegAllocGreedy.cpp). Each register gets the lowest place where it fits.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H

namespace llvm {

class LiveIntervals;
class MachineFunction;
class RegisterClassInfo;

namespace hierarchical_scheduler {

/// Returns one more than the highest VGPR in use. `lis` must match the
/// function's current order.
///
/// It needs the whole function, because a register can be live in several
/// regions. That makes it too slow to run at every step of a search.
///
/// It leaves out:
///   - Physical VGPRs, such as the kernel's inputs, and the allocator's
///     preference for giving both sides of a copy the same register.
///   - Moving registers that already have a place, splitting and spilling. So
///     it's less reliable for functions that need more VGPRs than there are.
///   - Later passes that change how long registers are live. The main one is
///     SIFormMemoryClauses.
int SimulateVgprAllocation(const MachineFunction &mf, const LiveIntervals &lis,
                           const RegisterClassInfo &register_class_info);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H
