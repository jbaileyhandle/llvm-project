//===- RegisterAssigner.cpp - Which registers an order would use ---------===//
//
// Implementation. See RegisterAssigner.h.
//
//===----------------------------------------------------------------------===//

#include "RegisterAssigner.h"

#include "GCNSubtarget.h"
#include "SIRegisterInfo.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/ADT/bit.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/ErrorHandling.h"

#include <algorithm>

namespace llvm {
namespace hierarchical_scheduler {

namespace {

constexpr int kReservedSgpr = 32;

bool IsSet(const PlacesInUse::Bits &bits, int place) {
  return (bits[place / 64] >> (place % 64)) & 1;
}

// Sets or clears the places of `channels`, for a register at `place`.
void SetPlaces(PlacesInUse::Bits &bits, int place, uint32_t channels,
               bool in_use) {
  while (channels != 0) {
    const int bit = place + llvm::countr_zero(channels);
    channels &= channels - 1;
    const uint64_t mask = uint64_t{1} << (bit % 64);
    if (in_use) {
      bits[bit / 64] |= mask;
    } else {
      bits[bit / 64] &= ~mask;
    }
  }
}

int GetHighestCount(const PlacesInUse::Bits &bits) {
  for (int word = PlacesInUse::kWords - 1; word >= 0; --word) {
    if (bits[word] != 0) {
      return word * 64 + 64 - llvm::countl_zero(bits[word]);
    }
  }
  return 0;
}

// The first place at or after `from` whose bit is `value`, or `limit` if
// there's none before it.
int FindNext(const PlacesInUse::Bits &bits, int from, int limit, bool value) {
  while (from < limit) {
    uint64_t word = bits[from / 64];
    if (!value) {
      word = ~word;
    }
    word >>= from % 64;
    if (word != 0) {
      return std::min(limit, from + llvm::countr_zero(word));
    }
    from = (from / 64 + 1) * 64;
  }
  return limit;
}

}  // namespace

// ============================================================================
// PlacesInUse
// ============================================================================

FreeRegisters PlacesInUse::CountFree(const RegisterCounts &limits) const {
  FreeRegisters free;

  // VGPRs: a gap of n places holds n / width registers, wherever it starts.
  {
    int counts[4] = {};
    const int limit = std::min(limits.vgprs, kPlaces);
    int start = FindNext(vgprs, 0, limit, /*value=*/false);
    while (start < limit) {
      const int end = FindNext(vgprs, start, limit, /*value=*/true);
      for (int width = 1; width <= 4; ++width) {
        counts[width - 1] += (end - start) / width;
      }
      start = FindNext(vgprs, end, limit, /*value=*/false);
    }
    for (int width = 1; width <= 4; ++width) {
      free.SetVgprs(width, counts[width - 1]);
    }
  }

  // SGPRs: count only the starting places that the alignment allows. For
  // example, a gap from 3 to 8 holds pairs at 4 and 6, and one quad at 4.
  {
    Bits bits = sgprs;
    bits[kReservedSgpr / 64] |= uint64_t{1} << (kReservedSgpr % 64);
    int counts[4] = {};
    const int limit = std::min(limits.sgprs, kPlaces);
    int start = FindNext(bits, 0, limit, /*value=*/false);
    while (start < limit) {
      const int end = FindNext(bits, start, limit, /*value=*/true);
      const int first_even = (start + 1) / 2 * 2;
      const int first_multiple_of_4 = (start + 3) / 4 * 4;
      counts[0] += end - start;
      counts[1] += std::max(0, end - first_even) / 2;
      // A 96-bit register uses 3 places of a group of 4.
      counts[2] += std::max(0, end - first_multiple_of_4 + 1) / 4;
      counts[3] += std::max(0, end - first_multiple_of_4) / 4;
      start = FindNext(bits, end, limit, /*value=*/false);
    }
    for (int width = 1; width <= 4; ++width) {
      free.SetSgprs(width, counts[width - 1]);
    }
  }
  return free;
}

RegisterCounts PlacesInUse::CountUpToHighest() const {
  return {GetHighestCount(vgprs), GetHighestCount(sgprs)};
}

// ============================================================================
// RegisterAssigner
// ============================================================================

RegisterAssigner::RegisterAssigner(const ScheduleGraph &graph,
                                   FreeInputs free_inputs)
    : table_(&graph.GetNodeRegInfoTable()), free_inputs_(free_inputs) {
  InitShapes(graph);

  const int value_count = table_->GetNumValues();
  value_id_to_readers_left_.reserve(value_count);
  for (int value_id = 0; value_id < value_count; ++value_id) {
    value_id_to_readers_left_.push_back(
        table_->GetValue(value_id).reader_count);
    const int register_id = shapes_->value_id_to_register[value_id];
    ++channel_to_unwritten_values_[shapes_->registers[register_id]
                                       .first_channel +
                                   shapes_->value_id_to_channel[value_id]];
  }
}

void RegisterAssigner::InitShapes(const ScheduleGraph &graph) {
  const MachineRegisterInfo &mri = graph.GetMachineFunction().getRegInfo();
  const SIRegisterInfo &tri = *graph.GetSubtarget().getRegisterInfo();
  auto shapes = std::make_shared<Shapes>();

  DenseMap<unsigned, int> reg_to_id;
  int channel_count = 0;
  for (int value_id = 0; value_id < table_->GetNumValues(); ++value_id) {
    const RegisterValue &value = table_->GetValue(value_id);
    const RegisterLane &lane = table_->GetRegisterLane(value.register_lane_id);
    const auto [it, is_new] =
        reg_to_id.try_emplace(lane.reg, shapes->registers.size());
    if (is_new) {
      RegisterShape shape;
      shape.is_vgpr = !tri.isSGPRReg(mri, lane.reg);
      shape.width = std::max(
          1, static_cast<int>(
                 tri.getRegSizeInBits(*mri.getRegClass(lane.reg)) / 32));
      shape.alignment =
          shape.is_vgpr ? 1 : (shape.width <= 2 ? shape.width : 4);
      shape.first_channel = channel_count;
      shape.only_passes_through = true;
      channel_count += shape.width;
      shapes->registers.push_back(shape);
    }
    shapes->value_id_to_register.push_back(it->second);

    // LLVM's lane masks have two bits for each 32-bit part of a register.
    const int channel = llvm::countr_zero(lane.lane.getAsInteger()) / 2;
    if (channel >= shapes->registers[it->second].width) {
      report_fatal_error("RegisterAssigner: a lane is outside its register");
    }
    shapes->value_id_to_channel.push_back(channel);
  }

  // A register only passes through if no instruction of the region touches it.
  // The entry node writes it and the exit node reads it.
  //
  // Go through the graph's nodes, not its input order: the graph makes a
  // register tracker, and so a RegisterAssigner, to build that order.
  for (const ScheduleNode &graph_node : graph.Nodes()) {
    const ScheduleNode *node = &graph_node;
    if (!node->IsRealInstruction()) {
      continue;
    }
    const NodeRegInfo &info = table_->GetForNode(node);
    for (int value_id : info.values_read) {
      shapes->registers[shapes->value_id_to_register[value_id]]
          .only_passes_through = false;
    }
    for (int value_id : info.values_written) {
      shapes->registers[shapes->value_id_to_register[value_id]]
          .only_passes_through = false;
    }
  }

  channel_to_live_values_.assign(channel_count, 0);
  channel_to_unwritten_values_.assign(channel_count, 0);
  registers_.assign(shapes->registers.size(), RegisterState());
  shapes_ = std::move(shapes);
}

void RegisterAssigner::Write(int value_id) {
  const int channel =
      shapes_->registers[shapes_->value_id_to_register[value_id]]
          .first_channel +
      shapes_->value_id_to_channel[value_id];
  ++channel_to_live_values_[channel];
  --channel_to_unwritten_values_[channel];
}

void RegisterAssigner::Read(int value_id) {
  if (--value_id_to_readers_left_[value_id] == 0) {
    --channel_to_live_values_
        [shapes_->registers[shapes_->value_id_to_register[value_id]]
             .first_channel +
         shapes_->value_id_to_channel[value_id]];
  }
}

void RegisterAssigner::RemoveIfUnread(int value_id) {
  if (table_->GetValue(value_id).reader_count == 0) {
    --channel_to_live_values_
        [shapes_->registers[shapes_->value_id_to_register[value_id]]
             .first_channel +
         shapes_->value_id_to_channel[value_id]];
  }
}

uint32_t RegisterAssigner::GetLiveChannels(const RegisterShape &shape) const {
  uint32_t channels = 0;
  for (int i = 0; i < shape.width; ++i) {
    if (channel_to_live_values_[shape.first_channel + i] > 0) {
      channels |= uint32_t{1} << i;
    }
  }
  return channels;
}

uint32_t RegisterAssigner::GetUnwrittenChannels(
    const RegisterShape &shape) const {
  uint32_t channels = 0;
  for (int i = 0; i < shape.width; ++i) {
    if (channel_to_unwritten_values_[shape.first_channel + i] > 0) {
      channels |= uint32_t{1} << i;
    }
  }
  return channels;
}

void RegisterAssigner::SaveState(Step &step, int register_id) {
  for (const auto &[saved_id, state] : step.changed) {
    if (saved_id == register_id) {
      return;
    }
  }
  step.changed.push_back({register_id, registers_[register_id]});
}

void RegisterAssigner::UpdateHeld(int register_id, bool is_being_written) {
  const RegisterShape &shape = shapes_->registers[register_id];
  RegisterState &state = registers_[register_id];
  if (state.place < 0) {
    return;
  }

  // While any channel is live, keep the places of the channels that will still
  // be written. The whole register has to stay in one place, so nothing else
  // can use them. For example, a loop may fill a 128-bit register one channel
  // at a time.
  uint32_t held = GetLiveChannels(shape);
  if (held != 0 || is_being_written) {
    held |= GetUnwrittenChannels(shape);
  }

  PlacesInUse::Bits &bits = GetBits(shape);
  SetPlaces(bits, state.place, state.held, /*in_use=*/false);
  SetPlaces(bits, state.place, held, /*in_use=*/true);
  state.held = held;
  if (held == 0) {
    state.place = -1;
  }
}

int RegisterAssigner::FindPlace(const RegisterShape &shape,
                                uint32_t needed) const {
  const PlacesInUse::Bits &bits = shape.is_vgpr ? in_use_.vgprs : in_use_.sgprs;
  for (int place = 0; place + shape.width <= PlacesInUse::kPlaces;
       place += shape.alignment) {
    // Skip full words quickly.
    if (bits[place / 64] == ~uint64_t{0}) {
      place = (place / 64 + 1) * 64 - shape.alignment;
      continue;
    }
    bool fits = true;
    for (uint32_t left = needed; left != 0 && fits; left &= left - 1) {
      const int channel_place = place + llvm::countr_zero(left);
      fits = !IsSet(bits, channel_place) &&
             (shape.is_vgpr || channel_place != kReservedSgpr);
    }
    if (fits) {
      return place;
    }
  }
  report_fatal_error("RegisterAssigner: ran out of places");
}

void RegisterAssigner::PlaceResults(const NodeRegInfo &info) {
  SmallVector<int, 4> unplaced;
  for (int value_id : info.values_written) {
    const int register_id = shapes_->value_id_to_register[value_id];
    if (registers_[register_id].place < 0 &&
        !llvm::is_contained(unplaced, register_id)) {
      unplaced.push_back(register_id);
    }
  }

  // This matters most for the entry node, which writes everything that's live
  // when the region starts. Like LLVM, place wide registers first. Then place
  // the ones that stay live through the whole region, so that the places that
  // become free later are next to each other.
  std::stable_sort(unplaced.begin(), unplaced.end(), [&](int a, int b) {
    const RegisterShape &a_shape = shapes_->registers[a];
    const RegisterShape &b_shape = shapes_->registers[b];
    if (a_shape.width != b_shape.width) {
      return a_shape.width > b_shape.width;
    }
    return a_shape.only_passes_through && !b_shape.only_passes_through;
  });

  for (int register_id : unplaced) {
    const RegisterShape &shape = shapes_->registers[register_id];
    const uint32_t needed =
        GetLiveChannels(shape) | GetUnwrittenChannels(shape);
    RegisterState &state = registers_[register_id];
    state.place = FindPlace(shape, needed);
    state.held = needed;
    SetPlaces(GetBits(shape), state.place, needed, /*in_use=*/true);
  }
}

RegisterCounts RegisterAssigner::Schedule(const ScheduleNode *node) {
  steps_.emplace_back();
  Step &step = steps_.back();
  step.in_use_before = in_use_;
  if (!node->IsSchedulingUnit()) {
    return in_use_.CountUpToHighest();
  }

  const NodeRegInfo &info = table_->GetForNode(node);
  for (int value_id : info.values_written) {
    SaveState(step, shapes_->value_id_to_register[value_id]);
  }
  const int written_count = step.changed.size();
  for (int value_id : info.values_read) {
    SaveState(step, shapes_->value_id_to_register[value_id]);
  }

  if (free_inputs_ == FreeInputs::kBeforeResults) {
    for (int value_id : info.values_read) {
      Read(value_id);
    }
    // The registers this node writes are first in `changed`. One of them can
    // also be an input, and must then keep its place.
    for (int i = 0; i < static_cast<int>(step.changed.size()); ++i) {
      UpdateHeld(step.changed[i].first, /*is_being_written=*/i < written_count);
    }
  }

  for (int value_id : info.values_written) {
    Write(value_id);
  }
  PlaceResults(info);
  const RegisterCounts needed = in_use_.CountUpToHighest();

  if (free_inputs_ == FreeInputs::kAfterResults) {
    for (int value_id : info.values_read) {
      Read(value_id);
    }
  }
  for (int value_id : info.values_written) {
    RemoveIfUnread(value_id);
  }
  for (const auto &[register_id, state] : step.changed) {
    UpdateHeld(register_id, /*is_being_written=*/false);
  }
  return needed;
}

void RegisterAssigner::Unschedule(const ScheduleNode *node) {
  if (steps_.empty()) {
    report_fatal_error("RegisterAssigner: Unschedule without Schedule");
  }
  const Step &step = steps_.back();
  if (node->IsSchedulingUnit()) {
    const NodeRegInfo &info = table_->GetForNode(node);
    for (int value_id : info.values_written) {
      const int channel =
          shapes_->registers[shapes_->value_id_to_register[value_id]]
              .first_channel +
          shapes_->value_id_to_channel[value_id];
      if (table_->GetValue(value_id).reader_count != 0) {
        --channel_to_live_values_[channel];
      }
      ++channel_to_unwritten_values_[channel];
    }
    for (int value_id : info.values_read) {
      if (value_id_to_readers_left_[value_id]++ == 0) {
        ++channel_to_live_values_
            [shapes_->registers[shapes_->value_id_to_register[value_id]]
                 .first_channel +
             shapes_->value_id_to_channel[value_id]];
      }
    }
    for (const auto &[register_id, state] : step.changed) {
      registers_[register_id] = state;
    }
  }
  in_use_ = step.in_use_before;
  steps_.pop_back();
}

bool RegisterAssigner::IsAtStart() const {
  for (int value_id = 0; value_id < table_->GetNumValues(); ++value_id) {
    if (value_id_to_readers_left_[value_id] !=
        table_->GetValue(value_id).reader_count) {
      return false;
    }
  }
  return llvm::all_of(channel_to_live_values_,
                      [](int count) { return count == 0; }) &&
         llvm::all_of(registers_, [](const RegisterState &state) {
           return state.place < 0 && state.held == 0;
         });
}

const PlacesInUse &RegisterAssigner::GetPlacesInUseAfter(int count) const {
  if (count == static_cast<int>(steps_.size())) {
    return in_use_;
  }
  return steps_[count].in_use_before;
}

// ============================================================================
// Measuring a whole order
// ============================================================================

AssignedRegisterUse MeasureAssignedRegisters(
    const ScheduleGraph &graph, ArrayRef<const ScheduleNode *> order,
    RegisterAssigner::FreeInputs free_inputs) {
  AssignedRegisterUse use;
  RegisterAssigner assigner(graph, free_inputs);
  PlacesInUse at_peak;
  int most_vgprs_in_use = 0;
  for (const ScheduleNode *node : order) {
    const RegisterCounts needed = assigner.Schedule(node);
    use.needed.vgprs = std::max(use.needed.vgprs, needed.vgprs);
    use.needed.sgprs = std::max(use.needed.sgprs, needed.sgprs);

    // The places in use after the node issued.
    const PlacesInUse &in_use = assigner.GetPlacesInUse();
    int vgprs_in_use = 0;
    for (uint64_t word : in_use.vgprs) {
      vgprs_in_use += llvm::popcount(word);
    }
    if (vgprs_in_use > most_vgprs_in_use) {
      most_vgprs_in_use = vgprs_in_use;
      at_peak = in_use;
    }
  }
  use.free_at_peak = at_peak.CountFree(use.needed);

  // Searches rely on Unschedule reversing Schedule exactly. Check it here,
  // where it costs little: undoing the whole order must leave nothing in use.
  for (const ScheduleNode *node : llvm::reverse(order)) {
    assigner.Unschedule(node);
  }
  const RegisterCounts left = assigner.GetPlacesInUse().CountUpToHighest();
  if (left.vgprs != 0 || left.sgprs != 0 || !assigner.IsAtStart()) {
    report_fatal_error("RegisterAssigner: undoing an order left registers in "
                       "use");
  }
  return use;
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
