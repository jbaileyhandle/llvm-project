//===- RegisterAssigner.h - Which registers an order would use -*- C++ -*-===//
//
// Gives each virtual register a place in the register file as a search issues
// instructions, to predict how many registers an order needs.
//
// The number of live registers can be too low a prediction, because a wide
// register needs consecutive places. For example, suppose v0 and v2 are in use
// and v1 is free. A 64-bit register can't use v1, so it goes in v3 and v4. Only
// 4 registers are live, but the code needs 5 (v0 to v4).
//
// Each register goes in the lowest place where it fits, when it's first
// written, and gives the place back once nothing needs it. This isn't LLVM's
// allocator, which sees the whole function and doesn't place registers in the
// order they're written. So this is a prediction, not a promise.
//
// Assumes that VGPRs can start anywhere, 64-bit SGPRs start at an even number,
// and wider SGPRs start at a multiple of 4. s32 is never used, because LLVM
// reserves it.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERASSIGNER_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERASSIGNER_H

#include "NodeRegInfo.h"
#include "llvm/ADT/SmallVector.h"
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace llvm {
namespace hierarchical_scheduler {

/// A number of registers in each file. Also used for limits.
struct RegisterCounts {
  int vgprs = 0;
  int sgprs = 0;
};

/// How many registers of each width would fit in the free places of both
/// files. For VGPRs and SGPRs separately: how many 1-wide, 2-wide, 3-wide and
/// 4-wide registers, each counted as if only that width were placed.
///
/// Two partial orders that issued the same instructions have the same live
/// registers, but maybe in different places. The one with more room for every
/// width is probably easier to finish. It's not certain, because this doesn't
/// say when each place in use will become free, or cover wider registers.
class FreeRegisters {
 public:
  FreeRegisters() = default;

  /// The number of free `width`-wide registers. `width` is from 1 to 4.
  void SetVgprs(int width, int count) { Set(width - 1, count); }
  void SetSgprs(int width, int count) { Set(width + 3, count); }
  int GetVgprs(int width) const { return Get(width - 1); }
  int GetSgprs(int width) const { return Get(width + 3); }

  /// Whether there's at least as much room as in `other`, for every width.
  bool IsAtLeast(const FreeRegisters &other) const {
    // Compares the 8 counts at once. Each has 8 bits, and is below 128. Setting
    // the top bit of each before subtracting keeps it from borrowing from the
    // next one, and the bit stays set only if the count was large enough.
    constexpr uint64_t kTopBits = 0x8080808080808080ULL;
    return (((counts_ | kTopBits) - other.counts_) & kTopBits) == kTopBits;
  }

 private:
  static constexpr int kMaxCount = 127;

  void Set(int index, int count) {
    counts_ |= static_cast<uint64_t>(count > kMaxCount ? kMaxCount : count)
               << (8 * index);
  }
  int Get(int index) const { return (counts_ >> (8 * index)) & 0xff; }

  uint64_t counts_ = 0;
};

/// The places in use in both register files: bit i is set if register i is.
struct PlacesInUse {
  static constexpr int kWords = 8;
  static constexpr int kPlaces = kWords * 64;
  using Bits = std::array<uint64_t, kWords>;

  Bits vgprs{};
  Bits sgprs{};

  /// Counts the free places below `limits`.
  FreeRegisters CountFree(const RegisterCounts &limits) const;

  /// One more than the highest register in use in each file.
  RegisterCounts CountUpToHighest() const;
};

class RegisterAssigner {
 public:
  /// Says when an instruction's inputs give back their places, if it's their
  /// last use.
  ///   kBeforeResults - first, so its results can use the same places. LLVM's
  ///                    allocator usually allows this.
  ///   kAfterResults  - after its results have places, so they can't share.
  ///                    GCNRegisterTracker counts live registers this way.
  enum class FreeInputs { kBeforeResults, kAfterResults };

  RegisterAssigner(const ScheduleGraph &graph, FreeInputs free_inputs);

  /// Returns how many registers are needed while `node` issues: one more than
  /// the highest one in use.
  RegisterCounts Schedule(const ScheduleNode *node);

  /// Reverses the latest Schedule, exactly. `node` must be the same one.
  void Unschedule(const ScheduleNode *node);

  const PlacesInUse &GetPlacesInUse() const { return in_use_; }

  /// Whether everything is as it was before the first Schedule.
  bool IsAtStart() const;

  /// The places in use after the first `count` instructions that were issued.
  const PlacesInUse &GetPlacesInUseAfter(int count) const;

 private:
  // A virtual register. A "channel" is one of its 32-bit parts.
  struct RegisterShape {
    bool is_vgpr;
    int width;          // in channels
    int alignment;      // its place must be a multiple of this
    int first_channel;  // where its channels start in the vectors below
    bool only_passes_through;  // live at the entry, and nothing reads it
  };

  // What stays the same for a graph, shared by every copy of this object.
  struct Shapes {
    std::vector<RegisterShape> registers;
    std::vector<int> value_id_to_register;
    std::vector<int> value_id_to_channel;  // within its register
  };

  struct RegisterState {
    int place = -1;     // its first channel's place, or -1 if it has none
    uint32_t held = 0;  // the channels whose places are in use
  };

  struct Step {
    PlacesInUse in_use_before;
    // The registers this step may have changed, and their states before it.
    SmallVector<std::pair<int, RegisterState>, 6> changed;
  };

  void InitShapes(const ScheduleGraph &graph);

  // Marks one of the values that `node` writes or reads.
  void Write(int value_id);
  void Read(int value_id);
  void RemoveIfUnread(int value_id);

  // Saves the register's state if this step hasn't changed it yet.
  void SaveState(Step &step, int register_id);

  // Gives places to the registers `info` writes that have none.
  void PlaceResults(const NodeRegInfo &info);
  int FindPlace(const RegisterShape &shape, uint32_t needed) const;

  // Works out which of a register's channels need their places, and frees the
  // others. `is_being_written` says that the current instruction writes it.
  void UpdateHeld(int register_id, bool is_being_written);

  // The channels with a live value, and those that will still be written.
  uint32_t GetLiveChannels(const RegisterShape &shape) const;
  uint32_t GetUnwrittenChannels(const RegisterShape &shape) const;

  PlacesInUse::Bits &GetBits(const RegisterShape &shape) {
    return shape.is_vgpr ? in_use_.vgprs : in_use_.sgprs;
  }

  const NodeRegInfoTable *table_;
  FreeInputs free_inputs_;
  std::shared_ptr<const Shapes> shapes_;

  std::vector<int> value_id_to_readers_left_;
  std::vector<int> channel_to_live_values_;
  std::vector<int> channel_to_unwritten_values_;
  std::vector<RegisterState> registers_;
  PlacesInUse in_use_;
  std::vector<Step> steps_;
};

/// What Hier's searches use with registers.count_by=highest_assigned and average.
constexpr RegisterAssigner::FreeInputs kSearchFreeInputs =
    RegisterAssigner::FreeInputs::kBeforeResults;

/// What an order needs, measured by issuing it from the start.
struct AssignedRegisterUse {
  RegisterCounts needed;  // the most RegisterAssigner needs at any point

  // The free places below `needed`, after the first instruction that leaves the
  // most VGPRs in use. The SGPR counts are for the same point.
  FreeRegisters free_at_peak;
};

AssignedRegisterUse MeasureAssignedRegisters(
    const ScheduleGraph &graph, ArrayRef<const ScheduleNode *> order,
    RegisterAssigner::FreeInputs free_inputs);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_REGISTERASSIGNER_H
