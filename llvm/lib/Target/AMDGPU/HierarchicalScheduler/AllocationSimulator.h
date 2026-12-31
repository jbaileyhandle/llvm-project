//===- AllocationSimulator.h - Predict LLVM's allocation --------*- C++ -*-===//
//
// Predicts how many VGPRs and SGPRs LLVM's register allocator will use.
//
// Counting live registers can be too low. A 128-bit register needs four
// registers in a row, and the free ones may not be next to each other. SGPRs
// add another limit: a 64-bit value has to start at an even register, and wider
// ones at a multiple of four.
//
// How many registers go to waste depends on the order in which the allocator
// deals with the virtual registers. So this works like LLVM's allocator (the
// "greedy" one, RegAllocGreedy.cpp): it sorts the virtual registers by the same
// rules, then gives each one the first physical registers that are free
// whenever it's live.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H

#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/Register.h"
#include "llvm/MC/LaneBitmask.h"

#include <vector>

namespace llvm {

class GCNSubtarget;
class LiveIntervals;
class MachineFunction;
class RegisterClassInfo;
class TargetRegisterClass;

namespace hierarchical_scheduler {

class FunctionLiveRanges;

/// The registers a function needs, counted as in the compiler's own report:
/// one more than the highest register in use.
struct RegisterCounts {
  int vgprs;
  /// Includes the extra ones that LLVM reserves above the highest one in use.
  /// They count toward the wave limit. On gfx906 there are usually 4, for VCC
  /// and the XNACK mask.
  int sgprs;
};

/// Predicts the allocation of one function. The constructor collects what
/// doesn't depend on the order of the instructions, so Simulate can be called
/// for many orders.
///
/// It leaves out:
///   - Everything the allocator does when a virtual register doesn't fit at
///     first: moving others out of the way, splitting and spilling. One that
///     doesn't fit is counted as if there were more registers. So the
///     prediction is less reliable for functions that need more registers than
///     there are.
///   - Function calls, which keep values out of some registers.
///   - Passes between the scheduler and the allocator that change how long
///     values are live. SIFormMemoryClauses keeps the addresses of neighbouring
///     loads live until the last of those loads, so the prediction can be too
///     low. It only runs after Hier if misched.txt has keep_memory_clause_pass.
///     SIOptimizeExecMaskingPreRA deletes the instruction that restores
///     the exec mask just before the program ends, so the prediction is often 2
///     SGPRs too high.
class AllocationSimulator {
 public:
  AllocationSimulator(const MachineFunction &mf, const LiveIntervals &lis,
                      const RegisterClassInfo &register_class_info);

  /// VirtualRegister::choices points into this object.
  AllocationSimulator(const AllocationSimulator &) = delete;
  AllocationSimulator &operator=(const AllocationSimulator &) = delete;

  /// Returns the registers LLVM should need if every register is live when
  /// `live_ranges` says.
  ///
  /// Looks at the whole function, because a value can be live in several
  /// regions. That makes it too slow to run at every step of a search.
  RegisterCounts Simulate(const FunctionLiveRanges &live_ranges) const;

  /// Returns the highest counts for which everything fits. If Simulate returns
  /// more, some values had no register. Assumes that the function uses VCC.
  RegisterCounts GetMostAvailable() const;

 private:
  // What the simulator needs to know about one virtual register.
  //
  // Physical registers are given by their number: 7 stands for v7 or s7,
  // depending on is_sgpr. VCC's halves count as SGPRs 106 and 107, which is how
  // instructions encode them. A wide virtual register is placed by its first
  // number: if a 64-bit one is placed at 4, it gets 4 and 5.
  struct VirtualRegister {
    int index;  // Register::virtReg2Index
    bool is_sgpr;

    // One mask for each 32-bit part, in order. It says which of LiveIntervals'
    // lanes belong to that part.
    SmallVector<LaneBitmask, 4> part_lanes;

    // Where it may be placed, in the order the allocator tries them. All
    // registers of the same class share one list.
    const std::vector<int> *choices;

    // Where the allocator would rather place it. These are tried first. For
    // example, if it's copied from s4, placing it at s4 makes the copy
    // unnecessary.
    SmallVector<int, 2> preferred_choices;

    // Used by GetRank.
    int class_priority;       // LLVM's priority for the register's class
    bool always_global;       // see Rank::is_global
    int num_class_registers;  // how many its class has available
  };

  // Decides when a virtual register gets its turn. The allocator goes through
  // them by, in this order of importance:
  //   1. has_preference: ones with preferred choices go first.
  //   2. is_global: then ones that are live in more than one block. Very long
  //      ones count as global too.
  //   3. class_priority: then the ones whose class has a higher priority. In
  //      this target, wider registers have a higher one.
  //   4. distance: for global ones, how long they're live, longest first. For
  //      the others, how far from the end of the function they start, so the
  //      earliest goes first.
  // LLVM has a setting that swaps 2 and 3 (class_before_global_), and one that
  // reverses the order of the ones that aren't global (reverse_local_).
  struct Rank {
    bool has_preference;
    bool is_global;
    int class_priority;
    int distance;
  };

  // Works out the rank from when the register is live.
  Rank GetRank(const VirtualRegister &reg,
               const FunctionLiveRanges &live_ranges) const;

  // Whether a register with rank `a` gets its turn before one with rank `b`.
  // Returns false if they're equal.
  bool GoesBefore(const Rank &a, const Rank &b) const;

  // How many extra SGPRs LLVM reserves for VCC, flat scratch and XNACK.
  int GetNumExtraSgprs(bool uses_vcc) const;

  const GCNSubtarget &subtarget_;
  bool class_before_global_;
  bool reverse_local_;

  std::vector<VirtualRegister> registers_;

  // For each register class, the numbers at which its registers can be placed.
  // LLVM's list, so it follows the alignment rules for SGPRs and leaves out
  // reserved registers.
  DenseMap<const TargetRegisterClass *, std::vector<int>> class_to_choices_;

  // The register that each of LLVM's register units belongs to. Units are what
  // FunctionLiveRanges uses for physical registers.
  struct UnitRegister {
    unsigned unit;
    bool is_sgpr;
    int number;
  };
  std::vector<UnitRegister> unit_registers_;

  // Physical registers that instructions mention before allocation, such as the
  // ones that hold the kernel's inputs. They count as used even if nothing else
  // is placed there. Doesn't include the extra SGPRs.
  RegisterCounts used_already_;
  bool uses_vcc_already_;
  bool uses_flat_scratch_;

  // How many VGPRs and SGPRs this function may use.
  RegisterCounts available_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_ALLOCATIONSIMULATOR_H
