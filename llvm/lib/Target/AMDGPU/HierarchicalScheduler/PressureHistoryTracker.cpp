//===- PressureHistoryTracker.cpp - Pressure history-based domination -----===//
//
// Implementation. See header for the contract.
//
//===----------------------------------------------------------------------===//

//========================================================================================
// jbaile
//========================================================================================

#include "PressureHistoryTracker.h"
#include "HierarchicalConfig.h"
#include "ScheduleConstructor.h"
#include "llvm/Support/ErrorHandling.h"
#include <algorithm>

namespace llvm {
namespace hierarchical_scheduler {

PressureHistoryTracker::PressureHistoryTracker(
    const ScheduledSetTracker *scheduled_set_tracker,
    const ScheduleConstructor *working_schedule_constructor,
    const ScoreRecipe &recipe)
    : scheduled_set_tracker_(scheduled_set_tracker),
      working_schedule_constructor_(working_schedule_constructor),
      recipe_(recipe),
      compare_free_registers_(
          working_schedule_constructor != nullptr &&
          HierarchicalConfig::Get().occupancy.compare_free_registers) {
  if (scheduled_set_tracker_ == nullptr) {
    report_fatal_error(
        "PressureHistoryTracker: scheduled_set_tracker must not be null");
  }
  // working_schedule_constructor_ is permitted to be null -- see
  // header for the test-fixture contract.
  //
  // Recipe checks (see PHT.h for each predicate's doc):
  //   - IsApplicableToRecipe: routing. DfsSearch already gates
  //     construction on this; the re-check here catches any other
  //     caller that bypassed the gate.
  //   - IsParetoSoundForRecipe: tiebreak-slot soundness. Pareto-
  //     dominance prune is only sound when every slot's suffix
  //     contribution is partition-determined; this catches recipes
  //     that route here but mix in an unsound tiebreak slot (e.g.
  //     pressure-primary + length tiebreak).
  if (!IsApplicableToRecipe(recipe_)) {
    report_fatal_error(
        "PressureHistoryTracker: recipe does not route to PHT "
        "(primary dim is not pressure-derived; see "
        "PressureHistoryTracker::IsApplicableToRecipe)");
  }
  if (!IsParetoSoundForRecipe(recipe_)) {
    report_fatal_error(
        "PressureHistoryTracker: recipe contains a slot whose "
        "suffix contribution depends on prefix order; full-Score "
        "Pareto dominance would be unsound (see "
        "PressureHistoryTracker::IsParetoSoundForRecipe)");
  }
}

PressureHistoryTracker::RegisterUse
PressureHistoryTracker::GetCurrentRegisterUse() const {
  const GCNRegisterTracker &tracker =
      working_schedule_constructor_->GetPressureTracker();
  RegisterUse use;
  use.in_use = tracker.GetAssignerOrNull()->GetPlacesInUse();
  use.needed.vgprs = static_cast<int>(tracker.GetPeakVGPRNum());
  use.needed.sgprs = static_cast<int>(tracker.GetPeakSGPRNum());
  return use;
}

bool PressureHistoryTracker::HasAsManyFree(const RegisterUse &a,
                                           const RegisterUse &b) {
  RegisterCounts limits;
  limits.vgprs = std::max(a.needed.vgprs, b.needed.vgprs);
  limits.sgprs = std::max(a.needed.sgprs, b.needed.sgprs);
  return a.in_use.CountFree(limits).IsAtLeast(b.in_use.CountFree(limits));
}

bool PressureHistoryTracker::DoesDominate(const Score &a_score,
                                          const RegisterUse *a_registers,
                                          const Score &b_score,
                                          const RegisterUse *b_registers) const {
  return a_score.Dominates(b_score) &&
         (!compare_free_registers_ ||
          HasAsManyFree(*a_registers, *b_registers));
}

bool PressureHistoryTracker::IsDominatedElseRecord() {
  if (working_schedule_constructor_ == nullptr) {
    report_fatal_error(
        "PressureHistoryTracker::IsDominatedElseRecord(): bound working "
        "schedule constructor must be non-null for this overload; either "
        "bind it at construction or call the explicit-Score overload");
  }
  return IsDominatedElseRecord(
      working_schedule_constructor_->GetScore(recipe_));
}

bool PressureHistoryTracker::IsDominatedElseRecord(
    const Score &current_score) {
  // Heterogeneous lookup via PartitionKeyView avoids copying the
  // bitset on the existing-bucket path. DenseMap dispatches on
  // signature for the hash bucket, then disambiguates with the
  // full bitset via DenseMapInfo<PartitionKey>::isEqual.
  PartitionKeyView view = scheduled_set_tracker_->GetPartitionKeyView();

  auto it = table_.find_as(view);
  Bucket *bucket = (it == table_.end()) ? nullptr : &it->second;

  std::optional<RegisterUse> current_registers;
  if (compare_free_registers_) {
    current_registers = GetCurrentRegisterUse();
  }
  const RegisterUse *current_registers_or_null =
      current_registers ? &*current_registers : nullptr;

  // Pareto dominance walk: if any existing entry dominates
  // current_score on every slot, prune.
  if (bucket != nullptr) {
    for (const Entry &entry : *bucket) {
      if (DoesDominate(entry.best_score, GetRegisterUse(entry), current_score,
                       current_registers_or_null)) {
        prune_count_.Increment();
        return true;
      }
    }
  }

  // Not dominated. If inserting would push past the soft cap, skip
  // recording but don't claim dominance (we already verified no
  // recorded entry dominates current).
  if (total_entries_ >= kMaxEntries) {
    memory_cap_hit_.Set();
    return false;
  }

  Entry current_entry{current_score};
  if (current_registers) {
    current_entry.registers_index = static_cast<int>(registers_.size());
    registers_.push_back(*current_registers);
  }

  if (bucket == nullptr) {
    // First visit to this partition. Build the owning key and seed
    // a one-element bucket.
    PartitionKey key = scheduled_set_tracker_->GetPartitionKey();
    Bucket fresh;
    fresh.push_back(current_entry);
    table_[std::move(key)] = std::move(fresh);
    total_entries_++;
    return false;
  }

  // Pareto trim: drop existing entries that current_score now
  // dominates -- they're obsolete on the new frontier. (The walk
  // above already confirmed no existing entry dominates current,
  // so trimming can't remove a dominator of the new entry.) Then
  // push the new entry.
  int size_before = static_cast<int>(bucket->size());
  bucket->erase(std::remove_if(bucket->begin(), bucket->end(),
                               [&](const Entry &e) {
                                 return DoesDominate(
                                     current_score, current_registers_or_null,
                                     e.best_score, GetRegisterUse(e));
                               }),
                bucket->end());
  int removed = size_before - static_cast<int>(bucket->size());
  bucket->push_back(current_entry);
  total_entries_ += 1 - removed;
  return false;
}

void PressureHistoryTracker::Reset() {
  table_.clear();
  registers_.clear();
  total_entries_ = 0;
  prune_count_.ResetCurrentRun();
  memory_cap_hit_.ResetCurrentRun();
}

void PressureHistoryTracker::InsertEntryForTest(
    const PartitionKey &key, Entry entry) {
  table_[key].push_back(std::move(entry));
  total_entries_++;
}

ArrayRef<PressureHistoryTracker::Entry>
PressureHistoryTracker::GetBucketForTest(const PartitionKey &key) const {
  auto it = table_.find(key);
  if (it == table_.end()) {
    return {};
  }
  return it->second;
}

} // namespace hierarchical_scheduler
} // namespace llvm

//========================================================================================
