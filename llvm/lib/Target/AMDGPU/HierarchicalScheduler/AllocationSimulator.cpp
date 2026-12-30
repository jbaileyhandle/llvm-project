//===- AllocationSimulator.cpp - Predict LLVM's allocation ----------------===//
//
// Implementation. See AllocationSimulator.h.
//
//===----------------------------------------------------------------------===//

#include "AllocationSimulator.h"

#include "FunctionLiveRanges.h"
#include "GCNSubtarget.h"
#include "SIMachineFunctionInfo.h"
#include "SIRegisterInfo.h"
#include "Utils/AMDGPUBaseInfo.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/RegisterClassInfo.h"

#include <algorithm>
#include <tuple>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// A virtual register that doesn't fit anywhere is placed at a register that
// doesn't exist, with this number or a higher one. Real VGPRs and SGPRs all
// have lower numbers.
constexpr int kFirstNonexistent = 256;

// When one physical register is in use.
class PhysicalRegister {
 public:
  // Whether it's in use at any of these times.
  bool Overlaps(const LiveTimes &times) const {
    for (const LiveSegment &segment : times) {
      // Earlier segments are over before this one starts, and later ones start
      // even later. So only the first that isn't over needs checking.
      auto it = FirstEndingAfter(segment.start);
      if (it != segments_.end() && it->start < segment.end) {
        return true;
      }
    }
    return false;
  }

  // Marks it as in use at these times.
  void Add(const LiveTimes &times) {
    for (LiveSegment segment : times) {
      // Normally the register is free then, and this just inserts the segment.
      // But LLVM records physical registers in 16-bit halves, which arrive here
      // one after the other and are often live at the same time. So replace any
      // segments that overlap this one by a single segment that covers them
      // all.
      auto first = FirstEndingAfter(segment.start);
      auto last = first;
      while (last != segments_.end() && last->start < segment.end) {
        segment.start = std::min(segment.start, last->start);
        segment.end = std::max(segment.end, last->end);
        ++last;
      }
      segments_.insert(segments_.erase(first, last), segment);
    }
  }

  bool IsUsed() const { return !segments_.empty(); }

 private:
  // The first segment that isn't over yet at `time`. A binary search works
  // because segments don't overlap: sorted by start, they're also sorted by
  // end.
  std::vector<LiveSegment>::const_iterator FirstEndingAfter(int time) const {
    return std::upper_bound(
        segments_.begin(), segments_.end(), time,
        [](int t, const LiveSegment &segment) { return t < segment.end; });
  }

  // In order of time.
  std::vector<LiveSegment> segments_;
};

// All VGPRs, or all SGPRs, and when each is in use. Registers are given by
// their number, as in AllocationSimulator::VirtualRegister.
class RegisterFile {
 public:
  RegisterFile() : registers_(kFirstNonexistent) {}

  // Whether a virtual register that is live at the times in `live` can be
  // placed at `start`. It needs one physical register for each entry of
  // `part_lanes`.
  bool Fits(int start, const RegisterLiveTimes &live,
            ArrayRef<LaneBitmask> part_lanes) const {
    for (int part = 0; part < static_cast<int>(part_lanes.size()); ++part) {
      // Nonexistent registers are added when they're first used, so any past
      // the end of the list are free.
      const int number = start + part;
      if (number >= static_cast<int>(registers_.size())) {
        return true;
      }

      // Each part only has to fit while that part is live. If LiveIntervals
      // doesn't tell the parts apart, they're all live at the same times.
      if (live.parts.empty()) {
        if (registers_[number].Overlaps(live.whole)) {
          return false;
        }
        continue;
      }
      for (const RegisterLiveTimes::Part &live_part : live.parts) {
        if ((live_part.lanes & part_lanes[part]).any() &&
            registers_[number].Overlaps(live_part.times)) {
          return false;
        }
      }
    }
    return true;
  }

  // Places a virtual register at `start`. The parameters are those of Fits.
  void Place(int start, const RegisterLiveTimes &live,
             ArrayRef<LaneBitmask> part_lanes) {
    const int end = start + static_cast<int>(part_lanes.size());
    if (end > static_cast<int>(registers_.size())) {
      registers_.resize(end);
    }
    for (int part = 0; part < static_cast<int>(part_lanes.size()); ++part) {
      if (live.parts.empty()) {
        registers_[start + part].Add(live.whole);
        continue;
      }
      for (const RegisterLiveTimes::Part &live_part : live.parts) {
        if ((live_part.lanes & part_lanes[part]).any()) {
          registers_[start + part].Add(live_part.times);
        }
      }
    }
  }

  // Marks one physical register as in use at these times.
  void AddPhysical(int number, const LiveTimes &times) {
    registers_[number].Add(times);
  }

  bool IsUsed(int number) const { return registers_[number].IsUsed(); }

  // One more than the highest register in use, looking only at numbers below
  // `end`. 0 if none is in use.
  int CountUpTo(int end) const {
    while (end > 0 && !registers_[end - 1].IsUsed()) {
      --end;
    }
    return end;
  }

  // How many registers had to be added to make everything fit.
  int GetNumNonexistent() const {
    return static_cast<int>(registers_.size()) - kFirstNonexistent;
  }

 private:
  std::vector<PhysicalRegister> registers_;
};

// `copy` copies between `reg`, a virtual register, and some other register. If
// the other one is physical, returns the place for `reg` that would make the
// copy unnecessary. Returns 0 if there isn't one.
//
// Example: for "%5.sub1 = COPY $sgpr9", the second half of the 64-bit register
// %5 should be s9, so the result is s[8:9].
//
// This is the rule of VirtRegAuxInfo::copyHint.
MCRegister GetCopiedPhysicalRegister(const MachineInstr &copy, Register reg,
                                     const MachineRegisterInfo &mri,
                                     const SIRegisterInfo &tri) {
  const bool writes_reg = copy.getOperand(0).getReg() == reg;
  const MachineOperand &mine = copy.getOperand(writes_reg ? 0 : 1);
  const MachineOperand &other = copy.getOperand(writes_reg ? 1 : 0);
  if (!other.getReg().isPhysical()) {
    return MCRegister();
  }

  const MCRegister copied =
      other.getSubReg() ? tri.getSubReg(other.getReg(), other.getSubReg())
                        : other.getReg().asMCReg();
  // If `reg` can be the copied register itself, that's the answer. Otherwise
  // only a part of `reg` may be involved. Then look for a wider physical
  // register that has the copied one in that part.
  const TargetRegisterClass *rc = mri.getRegClass(reg);
  if (rc->contains(copied)) {
    return copied;
  }
  if (mine.getSubReg()) {
    return tri.getMatchingSuperReg(copied, mine.getSubReg(), rc);
  }
  return MCRegister();
}

}  // namespace

AllocationSimulator::AllocationSimulator(
    const MachineFunction &mf, const LiveIntervals &lis,
    const RegisterClassInfo &register_class_info)
    : subtarget_(mf.getSubtarget<GCNSubtarget>()) {
  const MachineRegisterInfo &mri = mf.getRegInfo();
  const SIRegisterInfo &tri = *subtarget_.getRegisterInfo();
  reverse_local_ = tri.reverseLocalAssignment();
  class_before_global_ = tri.regClassPriorityTrumpsGlobalness(mf);

  // Step 1: describe every virtual register that has to be placed.
  for (unsigned i = 0; i < mri.getNumVirtRegs(); ++i) {
    const Register reg = Register::index2VirtReg(i);
    if (mri.reg_nodbg_empty(reg) || !lis.hasInterval(reg) ||
        lis.getInterval(reg).empty()) {
      continue;
    }

    const TargetRegisterClass *rc = mri.getRegClass(reg);
    VirtualRegister info;
    info.index = static_cast<int>(i);
    info.is_sgpr = SIRegisterInfo::isSGPRClass(rc);

    // Lane masks only tell parts apart if there are several.
    const int width = static_cast<int>(tri.getRegSizeInBits(*rc)) / 32;
    if (width == 1) {
      info.part_lanes.push_back(LaneBitmask::getAll());
    } else {
      for (int part = 0; part < width; ++part) {
        info.part_lanes.push_back(tri.getSubRegIndexLaneMask(
            SIRegisterInfo::getSubRegFromChannel(part)));
      }
    }

    // What GetRank needs. Which blocks a register is live in doesn't depend on
    // the order inside a region, so it can be looked up here once.
    info.class_priority = rc->AllocationPriority;
    info.always_global =
        rc->GlobalPriority || !lis.intervalIsInOneMBB(lis.getInterval(reg));
    info.num_class_registers =
        static_cast<int>(register_class_info.getNumAllocatableRegs(rc));

    // Where it can be placed.
    if (class_to_choices_.count(rc) == 0) {
      std::vector<int> &choices = class_to_choices_[rc];
      for (MCPhysReg choice : register_class_info.getOrder(rc)) {
        choices.push_back(static_cast<int>(tri.getHWRegIndex(choice)));
      }
    }

    // Where the allocator would rather place it. It looks at copies first. If
    // there are none, it uses a preference that an earlier pass may have set.
    // For example, a comparison has a shorter encoding if it writes to VCC, so
    // SIShrinkInstructions asks for VCC.
    //
    // The allocator also tries to give both sides of a copy between two virtual
    // registers the same place. That's left out here.
    const auto add_preference = [&](MCRegister preferred) {
      if (preferred &&
          is_contained(register_class_info.getOrder(rc), preferred)) {
        info.preferred_choices.push_back(
            static_cast<int>(tri.getHWRegIndex(preferred)));
      }
    };
    bool has_copies = false;
    for (const MachineInstr &instr : mri.reg_nodbg_instructions(reg)) {
      if (instr.isCopy()) {
        has_copies = true;
        add_preference(GetCopiedPhysicalRegister(instr, reg, mri, tri));
      }
    }
    const Register hint = mri.getSimpleHint(reg);
    if (!has_copies && hint.isPhysical()) {
      add_preference(hint.asMCReg());
    }
    registers_.push_back(std::move(info));
  }

  // Point each register to its class's list of choices. This waits until now
  // because adding a class to the map can move the lists already in it.
  for (VirtualRegister &info : registers_) {
    const Register reg = Register::index2VirtReg(info.index);
    info.choices = &class_to_choices_.find(mri.getRegClass(reg))->second;
  }

  // Step 2: go through the physical registers. Note which units each one has,
  // and which are in use before anything is allocated.
  const auto add_units = [&](MCRegister reg, bool is_sgpr) {
    const int number = static_cast<int>(tri.getHWRegIndex(reg));
    for (MCRegUnit unit : tri.regunits(reg)) {
      unit_registers_.push_back({unit, is_sgpr, number});
    }
  };
  used_already_ = {0, 0};
  for (MCPhysReg reg : AMDGPU::VGPR_32RegClass) {
    add_units(reg, /*is_sgpr=*/false);
    if (mri.isPhysRegUsed(reg)) {
      const int number = static_cast<int>(tri.getHWRegIndex(reg));
      used_already_.vgprs = std::max(used_already_.vgprs, number + 1);
    }
  }
  for (MCPhysReg reg : AMDGPU::SGPR_32RegClass) {
    add_units(reg, /*is_sgpr=*/true);
    if (mri.isPhysRegUsed(reg)) {
      const int number = static_cast<int>(tri.getHWRegIndex(reg));
      used_already_.sgprs = std::max(used_already_.sgprs, number + 1);
    }
  }

  // VCC isn't one of the numbered SGPRs, so it's handled separately. Using it
  // doesn't raise the highest SGPR, but it adds to the extra ones.
  add_units(AMDGPU::VCC_LO, /*is_sgpr=*/true);
  add_units(AMDGPU::VCC_HI, /*is_sgpr=*/true);
  uses_vcc_already_ = mri.isPhysRegUsed(AMDGPU::VCC_LO) ||
                      mri.isPhysRegUsed(AMDGPU::VCC_HI);

  // Flat scratch also adds extra SGPRs. This follows
  // AMDGPUResourceUsageAnalysis, but leaves out one rare case: inline assembly
  // that uses flat scratch in a function that doesn't set it up.
  uses_flat_scratch_ =
      mf.getInfo<SIMachineFunctionInfo>()->hasFlatScratchInit() &&
      (mri.isPhysRegUsed(AMDGPU::FLAT_SCR_LO) ||
       mri.isPhysRegUsed(AMDGPU::FLAT_SCR_HI));

  available_.vgprs = static_cast<int>(
      register_class_info.getOrder(&AMDGPU::VGPR_32RegClass).size());
  available_.sgprs = static_cast<int>(
      register_class_info.getOrder(&AMDGPU::SGPR_32RegClass).size());
}

// Follows DefaultPriorityAdvisor::getPriority in RegAllocGreedy.cpp.
AllocationSimulator::Rank AllocationSimulator::GetRank(
    const VirtualRegister &reg, const FunctionLiveRanges &live_ranges) const {
  const LiveTimes &times = live_ranges.GetVirtualRegisters()[reg.index].whole;

  // How long the register is live in total.
  int size = 0;
  for (const LiveSegment &segment : times) {
    size += segment.end - segment.start;
  }

  Rank rank;
  rank.has_preference = !reg.preferred_choices.empty();
  rank.class_priority = reg.class_priority;

  // A register that stays in one block still counts as global if it's live for
  // more instructions than twice the number of registers in its class. The
  // limit is LLVM's.
  const bool very_long =
      size / kTimePerInstruction > 2 * reg.num_class_registers;
  rank.is_global = reg.always_global || (very_long && !reverse_local_);

  // LLVM measures these distances from instruction to instruction, ignoring
  // slots, and in units of 4 (SlotIndex::getApproxInstrDistance).
  const auto instruction_distance = [](int from, int to) {
    return (to / kTimePerInstruction - from / kTimePerInstruction) *
           (kTimePerInstruction / 4);
  };
  if (rank.is_global) {
    rank.distance = size;
  } else if (reverse_local_) {
    rank.distance = instruction_distance(0, times.back().end);
  } else {
    rank.distance =
        instruction_distance(times.front().start, live_ranges.GetEndTime());
  }

  // LLVM packs the whole rank into 32 bits, with 24 for the distance. Larger
  // distances all count as the largest one that fits.
  rank.distance = std::min(rank.distance, (1 << 24) - 1);
  return rank;
}

bool AllocationSimulator::GoesBefore(const Rank &a, const Rank &b) const {
  const auto key = [&](const Rank &rank) {
    const int global = rank.is_global ? 1 : 0;
    return class_before_global_
               ? std::make_tuple(rank.has_preference, rank.class_priority,
                                 global, rank.distance)
               : std::make_tuple(rank.has_preference, global,
                                 rank.class_priority, rank.distance);
  };
  return key(a) > key(b);
}

RegisterCounts AllocationSimulator::Simulate(
    const FunctionLiveRanges &live_ranges) const {
  // Step 1: sort the virtual registers in the order the allocator takes them.
  // GetRank and GoesBefore decide that. If two registers have exactly the same
  // rank, the one with the lower number goes first, as in LLVM: %7 before %12.
  std::vector<std::pair<Rank, const VirtualRegister *>> waiting;
  waiting.reserve(registers_.size());
  for (const VirtualRegister &reg : registers_) {
    waiting.push_back({GetRank(reg, live_ranges), &reg});
  }
  llvm::sort(waiting, [&](const auto &a, const auto &b) {
    if (GoesBefore(a.first, b.first)) {
      return true;
    }
    if (GoesBefore(b.first, a.first)) {
      return false;
    }
    return a.second->index < b.second->index;
  });

  // Step 2: mark when physical registers are already in use, for example to
  // hold the kernel's inputs until they're copied.
  RegisterFile vgprs;
  RegisterFile sgprs;
  for (const UnitRegister &unit_register : unit_registers_) {
    auto it = live_ranges.GetPhysicalUnits().find(unit_register.unit);
    if (it != live_ranges.GetPhysicalUnits().end()) {
      RegisterFile &file = unit_register.is_sgpr ? sgprs : vgprs;
      file.AddPhysical(unit_register.number, it->second);
    }
  }

  // Step 3: place the virtual registers one by one. LLVM places all SGPRs
  // before any VGPR. Here they're mixed, which gives the same result because
  // the two kinds never compete for a register.
  for (const auto &entry : waiting) {
    const VirtualRegister *reg = entry.second;
    RegisterFile &file = reg->is_sgpr ? sgprs : vgprs;
    const RegisterLiveTimes &live =
        live_ranges.GetVirtualRegisters()[reg->index];

    // Whether the register can be placed at physical registers `start`,
    // `start` + 1, and so on, for as long as it's live. It takes as many as it
    // is wide: a 64-bit register with `start` 4 takes numbers 4 and 5.
    const auto fits = [&](int start) {
      return file.Fits(start, live, reg->part_lanes);
    };

    // Try the preferred choices, then all others.
    auto preferred = llvm::find_if(reg->preferred_choices, fits);
    if (preferred != reg->preferred_choices.end()) {
      file.Place(*preferred, live, reg->part_lanes);
      continue;
    }
    auto choice = llvm::find_if(*reg->choices, fits);
    if (choice != reg->choices->end()) {
      file.Place(*choice, live, reg->part_lanes);
      continue;
    }

    // No physical register is free for as long as this one is live. LLVM would
    // now start moving and splitting registers, or spill. Instead, pretend
    // there are more registers, numbered from kFirstNonexistent (256), and take
    // the first that's free. Step 4 counts how many were needed.
    //
    // For example, if none of these three fits in a real register:
    //   %5, live from 10 to 20, goes in 256
    //   %6, live from 15 to 30, goes in 257, because %5 is still in 256
    //   %7, live from 25 to 40, goes in 256, because %5 is over
    // This needed 2 extra registers.
    //
    // The loop always ends, because an extra register that nothing uses yet is
    // free.
    int start = kFirstNonexistent;
    while (!fits(start)) {
      ++start;
    }
    file.Place(start, live, reg->part_lanes);
  }

  // Step 4: count. If everything fit, the count is one more than the highest
  // register in use. Otherwise it's all available registers plus the ones that
  // were added, so an order that is further from fitting gets a higher count.
  //
  // For example, a kernel that uses only v0, v1 and v9 counts as using 10
  // VGPRs, because the hardware gives it all registers from v0 up to the
  // highest one.
  //
  // Some registers are in use before anything is placed, because the hardware
  // puts the kernel's inputs there. They count too. For example, if the address
  // of the kernel's arguments is in s[4:5], and virtual registers were placed
  // only in s0 to s3, the kernel uses 6 SGPRs, not 4.
  RegisterCounts counts;
  if (vgprs.GetNumNonexistent() > 0) {
    counts.vgprs = available_.vgprs + vgprs.GetNumNonexistent();
  } else {
    const int num_real_vgprs = AMDGPU::VGPR_32RegClass.getNumRegs();
    counts.vgprs =
        std::max(used_already_.vgprs, vgprs.CountUpTo(num_real_vgprs));
  }
  if (sgprs.GetNumNonexistent() > 0) {
    counts.sgprs = available_.sgprs + sgprs.GetNumNonexistent();
  } else {
    // This stops before VCC, whose numbers are higher than any normal SGPR's.
    const int num_normal_sgprs = AMDGPU::SGPR_32RegClass.getNumRegs();
    counts.sgprs =
        std::max(used_already_.sgprs, sgprs.CountUpTo(num_normal_sgprs));
  }

  // Add the extra SGPRs that LLVM reserves for VCC, flat scratch and XNACK.
  const SIRegisterInfo &tri = *subtarget_.getRegisterInfo();
  const bool uses_vcc =
      uses_vcc_already_ ||
      sgprs.IsUsed(static_cast<int>(tri.getHWRegIndex(AMDGPU::VCC_LO))) ||
      sgprs.IsUsed(static_cast<int>(tri.getHWRegIndex(AMDGPU::VCC_HI)));
  counts.sgprs += GetNumExtraSgprs(uses_vcc);
  return counts;
}

RegisterCounts AllocationSimulator::GetMostAvailable() const {
  RegisterCounts most = available_;
  most.sgprs += GetNumExtraSgprs(/*uses_vcc=*/true);
  return most;
}

int AllocationSimulator::GetNumExtraSgprs(bool uses_vcc) const {
  return static_cast<int>(AMDGPU::IsaInfo::getNumExtraSGPRs(
      &subtarget_, uses_vcc, uses_flat_scratch_,
      subtarget_.getTargetID().isXnackOnOrAny()));
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
