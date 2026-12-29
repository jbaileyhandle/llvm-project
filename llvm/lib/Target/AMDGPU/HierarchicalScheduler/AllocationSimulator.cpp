//===- AllocationSimulator.cpp - Predict LLVM's VGPR allocation -----------===//
//
// Implementation. See AllocationSimulator.h.
//
//===----------------------------------------------------------------------===//

#include "AllocationSimulator.h"

#include "GCNSubtarget.h"
#include "SIRegisterInfo.h"
#include "llvm/CodeGen/LiveIntervals.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/RegisterClassInfo.h"

#include <algorithm>
#include <map>
#include <tuple>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// A virtual register waiting for a place. Its fields after `interval` are what
// the allocator sorts by.
struct WaitingRegister {
  const LiveInterval *interval;
  int width;  // in 32-bit parts
  bool is_global;
  int class_priority;
  unsigned distance;

  // Whether the allocator places this one before `other`.
  bool GoesBefore(const WaitingRegister &other,
                  bool class_matters_more) const {
    const int first = class_matters_more ? class_priority : is_global;
    const int second = class_matters_more ? is_global : class_priority;
    const int other_first =
        class_matters_more ? other.class_priority : other.is_global;
    const int other_second =
        class_matters_more ? other.is_global : other.class_priority;
    const auto rank = std::make_tuple(first, second, distance);
    const auto other_rank =
        std::make_tuple(other_first, other_second, other.distance);
    if (rank != other_rank) {
      return rank > other_rank;
    }
    return interval->reg() < other.interval->reg();
  }
};

// When one VGPR is in use. Maps where each stretch starts to where it ends.
class PlaceSchedule {
 public:
  bool Overlaps(const LiveRange &range) const {
    for (const LiveRange::Segment &segment : range) {
      // The last stretch that starts before the segment ends. Stretches don't
      // overlap each other, so no earlier one can end later.
      auto it = start_to_end_.lower_bound(segment.end);
      if (it != start_to_end_.begin() && std::prev(it)->second > segment.start) {
        return true;
      }
    }
    return false;
  }

  void Add(const LiveRange &range) {
    for (const LiveRange::Segment &segment : range) {
      start_to_end_[segment.start] = segment.end;
    }
  }

 private:
  std::map<SlotIndex, SlotIndex> start_to_end_;
};

// Calls `visit(part, range)` for every 32-bit part of the register and every
// range of time it's live. A register whose parts are all live together has a
// single range for all of them. Stops when `visit` returns false.
template <typename Visit>
bool ForEachLivePart(const WaitingRegister &reg, const SIRegisterInfo &tri,
                     Visit visit) {
  for (int part = 0; part < reg.width; ++part) {
    if (!reg.interval->hasSubRanges()) {
      if (!visit(part, static_cast<const LiveRange &>(*reg.interval))) {
        return false;
      }
      continue;
    }
    const LaneBitmask part_mask = tri.getSubRegIndexLaneMask(
        SIRegisterInfo::getSubRegFromChannel(part));
    for (const LiveInterval::SubRange &range : reg.interval->subranges()) {
      if ((range.LaneMask & part_mask).any() &&
          !visit(part, static_cast<const LiveRange &>(range))) {
        return false;
      }
    }
  }
  return true;
}

WaitingRegister Describe(const LiveInterval &interval,
                         const MachineFunction &mf, const LiveIntervals &lis,
                         const RegisterClassInfo &register_class_info,
                         bool reverse_local) {
  const SIRegisterInfo &tri = *mf.getSubtarget<GCNSubtarget>().getRegisterInfo();
  const TargetRegisterClass &rc =
      *mf.getRegInfo().getRegClass(interval.reg());
  SlotIndexes &indexes = *lis.getSlotIndexes();

  WaitingRegister reg;
  reg.interval = &interval;
  reg.width = tri.getRegSizeInBits(rc) / 32;
  reg.class_priority = rc.AllocationPriority;

  // Local registers go in the order they're first needed, and global ones
  // longest first. This follows getPriority, except that it leaves out
  // registers that were split or have a preferred physical register.
  const unsigned size = interval.getSize();
  const bool treat_as_global =
      rc.GlobalPriority ||
      (!reverse_local && size / SlotIndex::InstrDist >
                             2 * register_class_info.getNumAllocatableRegs(&rc));
  reg.is_global =
      treat_as_global || lis.intervalIsInOneMBB(interval) == nullptr;
  if (reg.is_global) {
    reg.distance = size;
  } else if (reverse_local) {
    reg.distance =
        indexes.getZeroIndex().getApproxInstrDistance(interval.endIndex());
  } else {
    reg.distance =
        interval.beginIndex().getApproxInstrDistance(indexes.getLastIndex());
  }
  reg.distance = std::min(reg.distance, (1u << 24) - 1);
  return reg;
}

}  // namespace

int SimulateVgprAllocation(const MachineFunction &mf, const LiveIntervals &lis,
                           const RegisterClassInfo &register_class_info) {
  const MachineRegisterInfo &mri = mf.getRegInfo();
  const SIRegisterInfo &tri = *mf.getSubtarget<GCNSubtarget>().getRegisterInfo();
  const bool reverse_local = tri.reverseLocalAssignment();
  const bool class_matters_more = tri.regClassPriorityTrumpsGlobalness(mf);

  std::vector<WaitingRegister> waiting;
  for (unsigned i = 0; i < mri.getNumVirtRegs(); ++i) {
    const Register reg = Register::index2VirtReg(i);
    if (mri.reg_nodbg_empty(reg) || !lis.hasInterval(reg) ||
        lis.getInterval(reg).empty() ||
        !SIRegisterInfo::hasVGPRs(mri.getRegClass(reg))) {
      continue;
    }
    waiting.push_back(Describe(lis.getInterval(reg), mf, lis,
                               register_class_info, reverse_local));
  }
  llvm::sort(waiting, [&](const WaitingRegister &a, const WaitingRegister &b) {
    return a.GoesBefore(b, class_matters_more);
  });

  std::vector<PlaceSchedule> places;
  for (const WaitingRegister &reg : waiting) {
    // Places past the end of the vector are always free.
    int start = 0;
    while (!ForEachLivePart(reg, tri, [&](int part, const LiveRange &range) {
      const int place = start + part;
      return place >= static_cast<int>(places.size()) ||
             !places[place].Overlaps(range);
    })) {
      ++start;
    }

    if (static_cast<int>(places.size()) < start + reg.width) {
      places.resize(start + reg.width);
    }
    ForEachLivePart(reg, tri, [&](int part, const LiveRange &range) {
      places[start + part].Add(range);
      return true;
    });
  }
  return places.size();
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
