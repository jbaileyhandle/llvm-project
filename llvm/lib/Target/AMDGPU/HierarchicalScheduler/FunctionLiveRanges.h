//===- FunctionLiveRanges.h - When registers are live -----------*- C++ -*-===//
//
// Records when every register of a function is live, and works out how that
// changes if a region's instructions are put in another order.
//
// LLVM's LiveIntervals only describes the order the instructions are in now.
// To ask it about another order, the instructions would have to be moved and
// later moved back. The classes here answer the same question without touching
// the function, so a search can ask about orders it may not keep.
//
// Times are plain integers, made from an instruction's number and a slot:
//
//   time = number * kTimePerInstruction + slot
//
// Instructions are numbered in function order. The start of each block gets a
// number too. The slot says which step of the instruction is meant, because an
// instruction doesn't read and write all its registers at the same moment.
// RegionReorder::Access lists the slots.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FUNCTIONLIVERANGES_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FUNCTIONLIVERANGES_H

#include "llvm/ADT/ArrayRef.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/Register.h"
#include "llvm/CodeGen/SlotIndexes.h"
#include "llvm/MC/LaneBitmask.h"

#include <map>
#include <utility>
#include <vector>

namespace llvm {

class LiveIntervals;
class LiveRange;
class MachineFunction;
class MachineInstr;

namespace hierarchical_scheduler {

/// How far apart the times of neighbouring instructions are. It's LLVM's normal
/// distance between two instructions, so that lengths of time can be compared
/// with the limits in LLVM's allocator.
constexpr int kTimePerInstruction = SlotIndex::InstrDist;

/// A period during which a register, or part of one, is live: from `start` up
/// to but not including `end`. LLVM's LiveRange::Segment, with our times.
struct LiveSegment {
  int start;
  int end;

  bool operator==(const LiveSegment &other) const {
    return start == other.start && end == other.end;
  }
};

/// Everything about when one register or part is live: its segments, in order
/// of time. There are several if it's written again after its last read. They
/// don't overlap.
using LiveTimes = SmallVector<LiveSegment, 2>;

/// When a virtual register is live.
struct RegisterLiveTimes {
  /// One or more of the register's 32-bit parts that are live at the same
  /// times.
  struct Part {
    LaneBitmask lanes;  // which parts
    LiveTimes times;
  };

  /// When any part of the register is live.
  LiveTimes whole;

  /// Parts that are live at different times. Empty if LiveIntervals doesn't
  /// tell the parts apart, and then every part is live for all of `whole`.
  SmallVector<Part, 2> parts;
};

/// When every register of a function is live, in the function's current order.
/// To ask about another order, use RegionReorder.
class FunctionLiveRanges {
 public:
  /// `lis` isn't const because it computes the live ranges of physical
  /// registers the first time they're asked for.
  FunctionLiveRanges(const MachineFunction &mf, LiveIntervals &lis);

  /// RegionReorder keeps pointers into this object.
  FunctionLiveRanges(const FunctionLiveRanges &) = delete;
  FunctionLiveRanges &operator=(const FunctionLiveRanges &) = delete;

  /// Indexed by Register::virtReg2Index. A register that is never live has no
  /// segments.
  ArrayRef<RegisterLiveTimes> GetVirtualRegisters() const {
    return virtual_registers_;
  }

  /// Register units (LLVM's numbering of the smallest pieces of physical
  /// registers) that the function already uses, such as the ones holding the
  /// kernel's inputs. Leaves out reserved registers.
  const std::map<unsigned, LiveTimes> &GetPhysicalUnits() const {
    return unit_to_times_;
  }

  /// The time of the end of the function.
  int GetEndTime() const { return end_time_; }

 private:
  friend class RegionReorder;

  // Convert from LLVM's way of describing time to this file's integers (see the
  // top of the file). LLVM's LiveIntervals gives a register's live range as a
  // LiveRange, a list of segments that each start and end at a SlotIndex. The
  // first function converts one SlotIndex, the second a whole LiveRange.
  int SlotIndexToTime(SlotIndex index) const;
  LiveTimes LiveRangeToTimes(const LiveRange &range) const;

  // LLVM's SlotIndex for each of our numbers: numbered_indexes_[n] belongs to
  // the instruction or block start with number n.
  std::vector<SlotIndex> numbered_indexes_;
  int end_time_ = 0;

  std::vector<RegisterLiveTimes> virtual_registers_;
  std::map<unsigned, LiveTimes> unit_to_times_;
};

/// When every register of a function would be live if one region's instructions
/// were in another order. Call SetOrder with the order, and then GetLiveRanges.
///
/// Example: a region has instructions A, B, C, D numbered 10 to 13. A writes a
/// register, and B and C read it, so it's live from 10 to 12. In the order
/// A, B, D, C, it's live from 10 to 13.
///
/// The slow part happens once, in the constructor: finding the registers whose
/// live times depend on the region's order, and the instructions that write and
/// read them. For each order, SetOrder only looks up where those instructions
/// are now. So it's cheap to try many orders of one region.
class RegionReorder {
 public:
  /// The region is [begin, end).
  RegionReorder(MachineBasicBlock::iterator begin,
                MachineBasicBlock::iterator end, const MachineFunction &mf,
                LiveIntervals &lis);

  /// The live ranges for the order last given to SetOrder. Before the first
  /// call, they're those of the function's own order.
  const FunctionLiveRanges &GetLiveRanges() const { return live_ranges_; }

  /// Updates the live ranges for `order`, which must hold each of the region's
  /// instructions once, leaving out debug instructions. Each call replaces the
  /// previous one's order.
  ///
  /// `order` must keep the scheduling graph's dependencies, as every order from
  /// Hier's searches does. This relies on one of them in particular: writes to
  /// the same register stay in the same order, even if they write different
  /// parts. The graph guarantees that because it's built without lane masks, so
  /// it treats any two writes to a register as dependent.
  void SetOrder(ArrayRef<MachineInstr *> order);

 private:
  // One read or write of a register by one of the region's instructions, such
  // as "C's read". It has no time, because that depends on where the order puts
  // the instruction. GetTimeInNewOrder works out the time.
  //
  // `slot` is the step within the instruction, numbered like SlotIndex's slots.
  // It isn't a number of cycles. It decides whether an instruction's output may
  // use the same register as one of its inputs:
  //   1  An early-clobber output is written. That's before the inputs are done,
  //      so it can't share a register with them.
  //   2  Inputs are read for the last time and normal outputs are written, so
  //      they can share a register.
  //   3  An output that nothing reads stops being live.
  struct Access {
    int instruction;  // position in the region's original order, from 0
    int slot;
  };

  // A segment that starts in the region, ends in it, or both, so its times
  // depend on the region's order. SetOrder uses this to work them out.
  //
  // Take the example above, where A writes a register and B and C read it. The
  // segment starts at A's write. It ends at B's or C's read, whichever comes
  // later in the new order.
  struct OrderDependentSegment {
    // The start. If the register is already live when the region starts, that's
    // `fixed_start`, and no order changes it. Otherwise it's `write`.
    bool live_in;
    int fixed_start;
    Access write;

    // The end. If the register is still live when the region ends, that's
    // `fixed_end`. Otherwise it's the latest of `reads`. If nothing reads the
    // register, `reads` holds the instruction that writes it.
    bool live_out;
    int fixed_end;
    SmallVector<Access, 4> reads;
  };

  // What SetOrder needs to work out when one register is live in a new order.
  //
  // Example: the region is A, B, C, D, numbered 10 to 13. A register is live
  // from 2 to 5, in an earlier block. Then A writes it again, and B and C read
  // it, so it's also live from 10 to 12.
  //   - `fixed` holds "2 to 5". No order of this region changes that.
  //   - `order_dependent` holds "written by A, read by B and C".
  // For the order A, B, D, C, SetOrder sets `*times` to "2 to 5, 10 to 13".
  //
  // If a register has parts that are live at different times, each part has its
  // own ChangingTimes.
  struct ChangingTimes {
    LiveTimes *times;  // the register's entry in the FunctionLiveRanges
    LiveTimes fixed;
    SmallVector<OrderDependentSegment, 2> order_dependent;
  };

  // Prepares one register or part for SetOrder. `times` says when it's live
  // now, and `reads` are the region's reads of it. If the region's order can
  // change `times`, this adds a ChangingTimes for it to changing_. Otherwise it
  // does nothing.
  void AddIfChanging(LiveTimes &times, ArrayRef<Access> reads);

  // Returns the time at which `access` happens in the order last given to
  // SetOrder.
  //
  // Example: in the region A, B, C, D, numbered 10 to 13, `access` is C's read,
  // at slot 2. For the order A, B, D, C, instruction C is number 13, so the
  // result is 13 * kTimePerInstruction + 2.
  int GetTimeInNewOrder(const Access &access) const;

  FunctionLiveRanges live_ranges_;

  // The times of the region's first instruction and of whatever follows its
  // last one. Reordering doesn't change them.
  int region_start_;
  int region_end_;

  // Where each instruction was in the original order, and where that puts it in
  // the order last given to SetOrder. Positions count from 0 at the start of
  // the region.
  DenseMap<const MachineInstr *, int> instruction_to_original_position_;
  std::vector<int> original_to_new_position_;

  // Every register and part whose live times depend on the region's order.
  std::vector<ChangingTimes> changing_;
};

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_FUNCTIONLIVERANGES_H
