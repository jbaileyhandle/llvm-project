//===- FunctionLiveRanges.cpp - When registers are live -------------------===//
//
// Implementation. See FunctionLiveRanges.h.
//
//===----------------------------------------------------------------------===//

#include "FunctionLiveRanges.h"

#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"

#include <algorithm>
#include <cassert>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// A SlotIndex says which instruction it's at, and which step (slot) within that
// instruction. This returns the slot, from 0 to 3. See Access in the header for
// what they mean.
//
// A SlotIndex can also stand for the start of a block, where a value that is
// live into the block begins. Then the slot is 0.
int GetSlot(SlotIndex index) { return index.getBaseIndex().distance(index); }

// When `operand` reads its register. Normally that's the register slot. An
// input that must share a register with an early-clobber output is read
// slightly earlier. This is the rule of LiveIntervalCalc::extendToUses.
SlotIndex GetReadIndex(const MachineOperand &operand,
                       const LiveIntervals &lis) {
  const MachineInstr &instr = *operand.getParent();
  bool early_clobber = false;
  unsigned output = 0;
  if (operand.isDef()) {
    early_clobber = operand.isEarlyClobber();
  } else if (instr.isRegTiedToDefOperand(operand.getOperandNo(), &output)) {
    // The instruction overwrites this input: in X = A * B + X, the old and new
    // X share a register. The old value has to end where the new one starts,
    // and an early-clobber output starts at an earlier slot. The call above set
    // `output` to the position of the new X among the operands.
    early_clobber = instr.getOperand(output).isEarlyClobber();
  }
  return lis.getInstructionIndex(instr).getRegSlot(early_clobber);
}

// Whether `operand` reads the part of its virtual register given by `lanes`
// (LLVM's bitmask for parts of a register). If `lanes` has all bits set, the
// question is whether it reads the register as a whole.
//
// Example: X is a 64-bit register with halves X.lo and X.hi.
//   - Reading X.lo reads X.lo and X as a whole, but not X.hi.
//   - Reading X reads all three.
//   - Writing X.lo doesn't read either half. But it counts as reading X as a
//     whole: X.hi keeps its value, so X has to be live before the write. If
//     X.hi has no value yet, LLVM marks the write as undef, and it doesn't
//     count.
//
// These are the rules of LiveIntervalCalc::extendToUses.
bool ReadsLanes(const MachineOperand &operand, LaneBitmask lanes,
                const TargetRegisterInfo &tri) {
  if (!operand.readsReg()) {
    return false;
  }
  if (lanes.all()) {
    return true;
  }
  if (operand.isDef()) {
    return false;
  }
  return operand.getSubReg() == 0 ||
         (tri.getSubRegIndexLaneMask(operand.getSubReg()) & lanes).any();
}

}  // namespace

FunctionLiveRanges::FunctionLiveRanges(const MachineFunction &mf,
                                       LiveIntervals &lis) {
  const MachineRegisterInfo &mri = mf.getRegInfo();
  const TargetRegisterInfo &tri = *mf.getSubtarget().getRegisterInfo();

  // Step 1: number the instructions in function order. Each block's start gets
  // a number too, because a value that is live into a block begins there.
  //
  // Example: two blocks with instructions A, B and C, D are numbered
  //   0 start of block 1,  1 A,  2 B,  3 start of block 2,  4 C,  5 D.
  //
  // LLVM's own numbers aren't used as times because they have uneven gaps after
  // instructions have been moved. RegionReorder relies on neighbouring
  // instructions being exactly kTimePerInstruction apart.
  for (const MachineBasicBlock &block : mf) {
    numbered_indexes_.push_back(lis.getMBBStartIdx(&block));
    for (const MachineInstr &instr : block) {
      // Debug instructions have no SlotIndex, and don't keep registers live.
      if (!instr.isDebugOrPseudoInstr()) {
        numbered_indexes_.push_back(lis.getInstructionIndex(instr));
      }
    }
  }
  end_time_ = static_cast<int>(numbered_indexes_.size()) * kTimePerInstruction;

  // Step 2: copy when each virtual register is live, converted to our times.
  virtual_registers_.resize(mri.getNumVirtRegs());
  for (unsigned i = 0; i < mri.getNumVirtRegs(); ++i) {
    const Register reg = Register::index2VirtReg(i);

    // Skip registers that no instruction uses. Earlier passes leave some
    // behind. Their entry stays empty, which means never live.
    if (mri.reg_nodbg_empty(reg) || !lis.hasInterval(reg)) {
      continue;
    }

    // LLVM's interval says when the register as a whole is live. Its subranges
    // say the same for parts of it, and exist only if LLVM tracks the parts
    // separately.
    const LiveInterval &interval = lis.getInterval(reg);
    virtual_registers_[i].whole = LiveRangeToTimes(interval);
    for (const LiveInterval::SubRange &range : interval.subranges()) {
      virtual_registers_[i].parts.push_back(
          {range.LaneMask, LiveRangeToTimes(range)});
    }
  }

  // Step 3: the same for physical registers. Before allocation, instructions
  // mention only a few of them, such as VCC and the ones that hold the kernel's
  // inputs. Virtual registers can't be placed there while those are live.
  //
  // LLVM records this per register unit instead of per register, because
  // registers overlap: s4 is also half of s[4:5]. Both share s4's units, so a
  // unit may already have been added through another register.
  //
  // Register number 0 means "no register", so start at 1.
  for (unsigned reg = 1; reg < tri.getNumRegs(); ++reg) {
    if (mri.reg_nodbg_empty(reg)) {
      continue;
    }
    for (MCRegUnit unit : tri.regunits(reg)) {
      // The allocator never uses reserved registers, such as EXEC, so it
      // doesn't matter when they're live.
      if (!mri.isReservedRegUnit(unit) && unit_to_times_.count(unit) == 0) {
        unit_to_times_[unit] = LiveRangeToTimes(lis.getRegUnit(unit));
      }
    }
  }
}

int FunctionLiveRanges::SlotIndexToTime(SlotIndex index) const {
  // Find the index's number: its position in numbered_indexes_, which is
  // sorted.
  //
  // The end of a block is a SlotIndex too. For most blocks it's the same as the
  // start of the next block, so it's in the list. The end of the last block
  // isn't. It's later than everything in the list, so it gets the next number,
  // which makes its time equal to end_time_.
  auto it = llvm::lower_bound(numbered_indexes_, index.getBaseIndex());
  const int number = static_cast<int>(it - numbered_indexes_.begin());
  return number * kTimePerInstruction + GetSlot(index);
}

LiveTimes FunctionLiveRanges::LiveRangeToTimes(const LiveRange &range) const {
  LiveTimes times;
  for (const LiveRange::Segment &segment : range) {
    times.push_back(
        {SlotIndexToTime(segment.start), SlotIndexToTime(segment.end)});
  }
  return times;
}

RegionReorder::RegionReorder(MachineBasicBlock::iterator begin,
                             MachineBasicBlock::iterator end,
                             const MachineFunction &mf, LiveIntervals &lis,
                             FunctionLiveRanges &live_ranges) {
  const TargetRegisterInfo &tri = *mf.getSubtarget().getRegisterInfo();
  const MachineRegisterInfo &mri = mf.getRegInfo();

  // Step 1: go through the region once. Record each instruction's position, and
  // sort the operands by register, to have all reads of a register together.
  std::map<Register, SmallVector<const MachineOperand *, 4>> reg_to_operands;
  region_start_ = -1;
  for (const MachineInstr &instr : make_range(begin, end)) {
    if (instr.isDebugOrPseudoInstr()) {
      continue;
    }

    // The region starts at its first real instruction.
    if (region_start_ < 0) {
      region_start_ =
          live_ranges.SlotIndexToTime(lis.getInstructionIndex(instr));
    }

    // Until SetOrder is called, every instruction is where it was.
    const int position =
        static_cast<int>(instruction_to_original_position_.size());
    instruction_to_original_position_[&instr] = position;
    original_to_new_position_.push_back(position);

    for (const MachineOperand &operand : instr.operands()) {
      if (operand.isReg() && operand.getReg()) {
        reg_to_operands[operand.getReg()].push_back(&operand);
      }
    }
  }
  region_end_ =
      region_start_ + static_cast<int>(original_to_new_position_.size()) *
                          kTimePerInstruction;

  // Describes the read that `operand` makes.
  const auto get_read = [&](const MachineOperand &operand) {
    return Access{
        instruction_to_original_position_.lookup(operand.getParent()),
        GetSlot(GetReadIndex(operand, lis))};
  };

  // Steps 2 and 3 find the registers whose live times the order can change. For
  // each register, they list the region's reads of it and pass that list to
  // AddIfChanging. A register that no instruction in the region mentions is
  // either live through all of it or not at all, so only the ones collected
  // above matter.

  // Step 2: virtual registers.
  //
  // LLVM may track parts of a register separately, and an instruction may read
  // only some of them. So each part needs its own list. For example, if
  // instruction A reads the low half of a 64-bit register and B reads all of
  // it, the low half's reads are A and B, and the high half's only B.
  //
  // get_reads makes such a list: the operands that read any of `lanes`, which
  // is LLVM's bit mask for parts of a register.
  const auto get_reads = [&](ArrayRef<const MachineOperand *> operands,
                             LaneBitmask lanes) {
    SmallVector<Access, 4> reads;
    for (const MachineOperand *operand : operands) {
      if (ReadsLanes(*operand, lanes, tri)) {
        reads.push_back(get_read(*operand));
      }
    }
    return reads;
  };

  for (const auto &[reg, operands] : reg_to_operands) {
    if (!reg.isVirtual()) {
      continue;
    }
    RegisterLiveTimes &live =
        live_ranges.virtual_registers_[Register::virtReg2Index(reg)];

    // The register as a whole, and then each part that is tracked separately.
    AddIfChanging(live.whole, get_reads(operands, LaneBitmask::getAll()));
    for (RegisterLiveTimes::Part &part : live.parts) {
      AddIfChanging(part.times, get_reads(operands, part.lanes));
    }
  }

  // Step 3: physical registers.
  //
  // These overlap: s4 is also half of s[4:5]. So their live times are recorded
  // per register unit, the pieces that registers are made of, and both of these
  // registers contain s4's units. A unit's list of reads is complete only after
  // visiting every register that contains it. For example, instruction A reads
  // s4 and instruction B reads s[4:5]:
  //   visiting s4      adds A to the reads of s4's units
  //   visiting s[4:5]  adds B to the reads of s4's units and of s5's units
  // s4 is then known to be needed until both A and B have run.
  std::map<unsigned, SmallVector<Access, 4>> unit_to_reads;
  for (const auto &[reg, operands] : reg_to_operands) {
    if (!reg.isPhysical()) {
      continue;
    }
    for (MCRegUnit unit : tri.regunits(reg.asMCReg())) {
      // The allocator never uses reserved registers, such as EXEC, so
      // FunctionLiveRanges doesn't record when they're live.
      if (mri.isReservedRegUnit(unit)) {
        continue;
      }

      // Look up the unit's list of reads. This creates an empty list if there
      // is none yet, which matters for a unit that is written but never read,
      // such as VCC when an add's carry goes unused. The write still occupies
      // VCC for a moment, and that moment moves with the add. The loop below
      // only visits units that have a list.
      SmallVector<Access, 4> &reads = unit_to_reads[unit];

      // Add this register's reads to that list. `reads` is a reference, so this
      // changes unit_to_reads itself. Operands that only write the register are
      // skipped.
      for (const MachineOperand *operand : operands) {
        if (operand->readsReg()) {
          reads.push_back(get_read(*operand));
        }
      }
    }
  }

  // Now the lists are complete.
  for (const auto &[unit, reads] : unit_to_reads) {
    AddIfChanging(live_ranges.unit_to_times_[unit], reads);
  }
}

void RegionReorder::AddIfChanging(LiveTimes &times, ArrayRef<Access> reads) {
  // Finds the read or write that happens at `time`, which must be in the
  // region. This is the reverse of the formula at the top of the header.
  const auto to_access = [&](int time) {
    const int since_start = time - region_start_;
    return Access{since_start / kTimePerInstruction,
                  since_start % kTimePerInstruction};
  };

  ChangingTimes changing;
  changing.times = &times;
  for (const LiveSegment &segment : times) {
    // Is the register already live when the region starts, and is it still live
    // when the region ends? The second test has >= because a value that is live
    // out of the block ends exactly where the block does, and the region may
    // end there too.
    const bool live_in = segment.start < region_start_;
    const bool live_out = segment.end >= region_end_;

    // The order can't change a segment that is entirely before or after the
    // region, or one that covers all of it.
    const bool outside =
        segment.end <= region_start_ || segment.start >= region_end_;
    if (outside || (live_in && live_out)) {
      changing.fixed.push_back(segment);
      continue;
    }

    // What's left starts in the region, ends in it, or both.
    OrderDependentSegment dependent = {};
    dependent.live_in = live_in;
    dependent.live_out = live_out;

    if (live_in) {
      dependent.fixed_start = segment.start;
    } else {
      // A segment that starts in the region starts at a write.
      dependent.write = to_access(segment.start);
    }

    if (live_out) {
      dependent.fixed_end = segment.end;
    } else {
      // Begin with whatever ends the segment now. That's normally the last
      // read, which the loop below adds again, and that does no harm. But if
      // nothing reads the register, it's the write itself, and the loop adds
      // nothing.
      dependent.reads.push_back(to_access(segment.end));

      // Add the reads of this segment. The register may have other segments,
      // with reads of their own. A read belongs to the segment that is live
      // when the reading instruction starts.
      for (const Access &read : reads) {
        const int instruction_start =
            region_start_ + read.instruction * kTimePerInstruction;
        if (segment.start < instruction_start &&
            instruction_start < segment.end) {
          dependent.reads.push_back(read);
        }
      }
    }
    changing.order_dependent.push_back(std::move(dependent));
  }

  if (!changing.order_dependent.empty()) {
    changing_.push_back(std::move(changing));
  }
}

int RegionReorder::GetTimeInNewOrder(const Access &access) const {
  const int new_position = original_to_new_position_[access.instruction];
  return region_start_ + new_position * kTimePerInstruction + access.slot;
}

void RegionReorder::SetOrder(ArrayRef<MachineInstr *> order) {
  // Record where each instruction goes. GetTimeInNewOrder uses this below.
  assert(order.size() == original_to_new_position_.size() &&
         "the order must hold every instruction of the region once");
  for (int new_position = 0; new_position < static_cast<int>(order.size());
       ++new_position) {
    auto it = instruction_to_original_position_.find(order[new_position]);
    assert(it != instruction_to_original_position_.end() &&
           "instruction from outside the region");
    original_to_new_position_[it->second] = new_position;
  }

  // Rebuild the live times of every register that the order can change.
  for (ChangingTimes &changing : changing_) {
    LiveTimes &times = *changing.times;
    times = changing.fixed;

    for (const OrderDependentSegment &dependent : changing.order_dependent) {
      LiveSegment segment;
      segment.start = dependent.live_in ? dependent.fixed_start
                                        : GetTimeInNewOrder(dependent.write);

      // Unless it's live out of the region, it ends at the read that comes last
      // in the new order. That may be another one than before.
      if (dependent.live_out) {
        segment.end = dependent.fixed_end;
      } else {
        segment.end = GetTimeInNewOrder(dependent.reads.front());
        for (const Access &read : dependent.reads) {
          segment.end = std::max(segment.end, GetTimeInNewOrder(read));
        }
      }
      assert(segment.start < segment.end && "read before it's written");
      times.push_back(segment);
    }

    // The fixed segments were added first, so put them all in order of time.
    llvm::sort(times, [](const LiveSegment &a, const LiveSegment &b) {
      return a.start < b.start;
    });
  }
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
