//===- KnownTails.cpp - Which partial orders can be finished -------------===//
//
// Implementation. See KnownTails.h.
//
//===----------------------------------------------------------------------===//

#include "KnownTails.h"

#include "GCNSubtarget.h"
#include "ScheduleConstructor.h"
#include "ScheduleGraph.h"
#include "llvm/Support/ErrorHandling.h"

#include <algorithm>
#include <chrono>
#include <random>

namespace llvm {
namespace hierarchical_scheduler {

// ============================================================================
// KnownTailCache
// ============================================================================

KnownTailCache::KnownTailCache(const ScheduleGraph &graph,
                               bool compare_free_registers)
    : compare_free_registers_(compare_free_registers) {
  // The same seed every time, so that compiles are repeatable.
  std::mt19937_64 random(/*seed=*/1);
  topo_index_to_hash_.reserve(graph.Size());
  uint64_t all_issued = 0;
  for (int i = 0; i < static_cast<int>(graph.Size()); ++i) {
    topo_index_to_hash_.push_back(random());
  }
  for (const ScheduleNode *node :
       graph.GetInputScheduleConstructor().GetScheduleOrder()) {
    all_issued ^= GetNodeHash(node);
  }

  all_issued_hash_ = all_issued;
  Clear();
}

void KnownTailCache::Clear() {
  sets_.clear();
  set_to_free_registers_.clear();
  free_registers_count_ = 0;

  // Once every instruction has issued, nothing is left that could go over the
  // limits.
  Insert(all_issued_hash_, FreeRegisters());
}

uint64_t KnownTailCache::GetNodeHash(const ScheduleNode *node) const {
  return topo_index_to_hash_[node->GetTopoIndex()];
}

bool KnownTailCache::Contains(uint64_t set_hash,
                              const FreeRegisters &free) const {
  if (!compare_free_registers_) {
    return sets_.contains(set_hash);
  }
  const auto it = set_to_free_registers_.find(set_hash);
  return it != set_to_free_registers_.end() &&
         llvm::any_of(it->second, [&](const FreeRegisters &known) {
           return free.IsAtLeast(known);
         });
}

void KnownTailCache::Insert(uint64_t set_hash, const FreeRegisters &free) {
  if (IsFull() || Contains(set_hash, free)) {
    return;
  }
  if (!compare_free_registers_) {
    sets_.insert(set_hash);
    return;
  }

  // Drop the ones that were easier than this one.
  SmallVector<FreeRegisters, 1> &known = set_to_free_registers_[set_hash];
  free_registers_count_ -= known.size();
  llvm::erase_if(known, [&](const FreeRegisters &other) {
    return other.IsAtLeast(free);
  });
  known.push_back(free);
  free_registers_count_ += known.size();
}

// ============================================================================
// FitChecker
// ============================================================================

FitChecker::FitChecker(const ScheduleGraph &graph, const RegisterLimits &limits,
                       KnownTailCache *cache, bool measure_time)
    : limits_(limits),
      cache_(cache),
      measure_time_(measure_time),
      has_accumulators_(graph.GetSubtarget().hasGFX90AInsts()),
      starting_order_(
          graph.GetInputScheduleConstructor().GetScheduleOrder()),
      tracker_(graph) {
  const GCNRegisterTracker &start =
      graph.GetInputScheduleConstructor().GetPressureTracker();
  starting_order_needs_ = {static_cast<int>(start.GetPeakVGPRNum()),
                           static_cast<int>(start.GetPeakSGPRNum())};

  topo_index_to_position_.assign(graph.Size(), -1);
  for (int i = 0; i < static_cast<int>(starting_order_.size()); ++i) {
    topo_index_to_position_[starting_order_[i]->GetTopoIndex()] = i;
  }
  position_to_issued_.assign(starting_order_.size(), false);
}

int FitChecker::GetPosition(const ScheduleNode *node) const {
  const int position = topo_index_to_position_[node->GetTopoIndex()];
  if (position < 0) {
    report_fatal_error("FitChecker: node " + Twine(node->GetId()) +
                       " isn't in the starting order");
  }
  return position;
}

bool FitChecker::Issue(const ScheduleNode *node) {
  // Schedule returns the pressure while the node's results and the registers
  // it reads are both live, which is what the search's own limit check sees.
  const GCNRegPressure pressure = tracker_.Schedule(node);
  issued_.push_back(node);
  position_to_issued_[GetPosition(node)] = true;
  while (first_left_ < static_cast<int>(starting_order_.size()) &&
         position_to_issued_[first_left_]) {
    ++first_left_;
  }
  if (cache_ != nullptr) {
    issued_hash_ ^= cache_->GetNodeHash(node);
  }
  return static_cast<int>(pressure.getVGPRNum(has_accumulators_)) <=
             limits_.max_vgprs &&
         static_cast<int>(pressure.getSGPRNum()) <= limits_.max_sgprs;
}

void FitChecker::UndoIssue() {
  const ScheduleNode *node = issued_.back();
  issued_.pop_back();
  tracker_.Unschedule(node);
  const int position = GetPosition(node);
  position_to_issued_[position] = false;
  first_left_ = std::min(first_left_, position);
  if (cache_ != nullptr) {
    issued_hash_ ^= cache_->GetNodeHash(node);
  }
}

FreeRegisters FitChecker::CountFreeAfter(int count) const {
  if (cache_ == nullptr || !cache_->ComparesFreeRegisters()) {
    return FreeRegisters();
  }
  return tracker_.CountFreePlaces(
      tracker_.GetAssignerOrNull()->GetPlacesInUseAfter(count),
      {limits_.max_vgprs, limits_.max_sgprs});
}

void FitChecker::LowerLimits(const RegisterLimits &limits) {
  limits_ = limits;
  ++limits_version_;
  starting_order_fits_ = false;
  if (cache_ != nullptr) {
    cache_->Clear();
  }
}

bool FitChecker::StartingOrderFits() const {
  return starting_order_needs_.max_vgprs <= limits_.max_vgprs &&
         starting_order_needs_.max_sgprs <= limits_.max_sgprs;
}

void FitChecker::Schedule(const ScheduleNode *node) { Issue(node); }

void FitChecker::Unschedule() { UndoIssue(); }

const ScheduleNode *FitChecker::NextInStartingOrder() const {
  if (first_left_ == static_cast<int>(starting_order_.size())) {
    return nullptr;
  }
  return starting_order_[first_left_];
}

bool FitChecker::Fits(const ScheduleNode *node) {
  ++stats_.checks;
  bool fits;
  if (measure_time_) {
    const auto start = std::chrono::steady_clock::now();
    fits = FitsWithoutTiming(node);
    stats_.check_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now() - start)
                           .count();
  } else {
    fits = FitsWithoutTiming(node);
  }
  stats_.fits += fits;
  return fits;
}

bool FitChecker::FitsWithoutTiming(const ScheduleNode *node) {
  const int issued_before = issued_.size();
  const int position = GetPosition(node);

  // Sets we pass that aren't in the cache. If this check succeeds, each of
  // them has a tail that fits: the rest of the order issued here.
  SmallVector<std::pair<uint64_t, FreeRegisters>, 64> passed_sets;

  const ScheduleNode *next = node;
  bool fits = false;
  while (true) {
    ++stats_.steps;
    if (!Issue(next)) {
      break;
    }

    if (cache_ != nullptr) {
      ++stats_.lookups;
      const FreeRegisters free = CountFreeAfter(issued_.size());
      if (cache_->Contains(issued_hash_, free)) {
        ++stats_.hits;
        fits = true;
        break;
      }
      passed_sets.push_back({issued_hash_, free});
    } else if (starting_order_fits_ && first_left_ > position &&
               tracker_.GetAssignerOrNull() == nullptr) {
      // Everything up to the candidate's own place in the starting order has
      // been issued. The same instructions would have been issued by following
      // the starting order to this point, and we know the rest fits from there.
      //
      // For example, suppose A B C D E is left and fits in that order. To check
      // D, we issue D A B C. What's left is E, just as after A B C D.
      //
      // That's not enough if registers are given places. The same registers are
      // live after D A B C, but maybe in different places. So check the rest.
      fits = true;
      break;
    }

    next = NextInStartingOrder();
    if (next == nullptr) {
      fits = true;
      break;
    }
  }

  while (static_cast<int>(issued_.size()) > issued_before) {
    UndoIssue();
  }
  if (fits) {
    for (const auto &[set, free] : passed_sets) {
      cache_->Insert(set, free);
    }
  }
  return fits;
}

void FitChecker::RecordCurrentOrderFits() {
  if (cache_ == nullptr) {
    return;
  }

  // An order over the limits can't be finished within them.
  if (static_cast<int>(tracker_.GetPeakVGPRNum()) > limits_.max_vgprs ||
      static_cast<int>(tracker_.GetPeakSGPRNum()) > limits_.max_sgprs) {
    return;
  }

  // Take instructions off the end, and record what's left each time. Stop at a
  // set that's already in the cache. When it was added, or when the search was
  // last there, the sets before it on this order were recorded too.
  uint64_t set_hash = issued_hash_;
  for (int i = static_cast<int>(issued_.size()) - 1;
       i >= 0 && !cache_->IsFull(); --i) {
    const FreeRegisters free = CountFreeAfter(i + 1);
    if (cache_->Contains(set_hash, free)) {
      break;
    }
    cache_->Insert(set_hash, free);
    ++stats_.learned_sets;
    set_hash ^= cache_->GetNodeHash(issued_[i]);
  }
}

// ============================================================================
// FitOrderedReadyList
// ============================================================================

FitOrderedReadyList::FitOrderedReadyList(FitChecker *checker,
                                         ArrayRef<Candidate> ranked,
                                         LengthFitOrdering ordering,
                                         bool registers_nearly_full,
                                         bool current_order_fits)
    : checker_(checker),
      fit_matters_more_(
          ordering == LengthFitOrdering::kAll ||
          (ordering == LengthFitOrdering::kNoWaitUntilNearlyFull &&
           registers_nearly_full)),
      current_order_fits_(current_order_fits),
      // Without a cache, the starting order is the only tail that's ever
      // checked. With one, this isn't used.
      starting_order_fits_(current_order_fits &&
                           checker->GetCache() == nullptr),
      limits_version_(checker->GetLimitsVersion()) {
  entries_.reserve(ranked.size());
  for (const Candidate &candidate : ranked) {
    entries_.push_back({candidate});
  }
}

void FitOrderedReadyList::CheckNextInStartingOrder() {
  const ScheduleNode *next = checker_->NextInStartingOrder();
  for (Entry &entry : entries_) {
    if (entry.candidate.node == next) {
      starting_order_fits_ =
          Check(entry) && checker_->GetCache() == nullptr;
      return;
    }
  }
}

bool FitOrderedReadyList::Check(Entry &entry) {
  if (entry.status == Status::kNotChecked) {
    const bool fits = checker_->Fits(entry.candidate.node);
    entry.status = fits ? Status::kFits : Status::kUnknown;

    // The search got here by issuing an unknown, and now there's a way to
    // finish after all. Remember that for every step that led here.
    if (fits && !current_order_fits_) {
      ++checker_->GetStats().learned;
      checker_->RecordCurrentOrderFits();
      current_order_fits_ = true;
    }
  }
  return entry.status == Status::kFits;
}

FitOrderedReadyList::Entry *FitOrderedReadyList::FindFit(bool has_to_wait) {
  for (Entry &entry : entries_) {
    if (entry.status != Status::kHandedOut &&
        entry.candidate.has_to_wait == has_to_wait && Check(entry)) {
      return &entry;
    }
  }
  return nullptr;
}

// Call only after FindFit found nothing among the same instructions, so all
// that are left were checked.
FitOrderedReadyList::Entry *FitOrderedReadyList::FindUnknown(
    bool has_to_wait) {
  for (Entry &entry : entries_) {
    if (entry.status == Status::kUnknown &&
        entry.candidate.has_to_wait == has_to_wait) {
      return &entry;
    }
  }
  return nullptr;
}

FitOrderedReadyList::Choice FitOrderedReadyList::Next() {
  // What fit within the old limits may not fit within lower ones.
  if (limits_version_ != checker_->GetLimitsVersion()) {
    limits_version_ = checker_->GetLimitsVersion();
    current_order_fits_ = false;
    starting_order_fits_ = false;
    for (Entry &entry : entries_) {
      if (entry.status != Status::kHandedOut) {
        entry.status = Status::kNotChecked;
      }
    }
  }

  // The search has moved on and come back since the last call, so set this
  // again.
  checker_->SetStartingOrderFits(starting_order_fits_);
  if (!current_order_fits_) {
    // Do this one first, because its answer makes the other checks shorter. It
    // has no effect after the first call, unless the limits were lowered.
    CheckNextInStartingOrder();
    checker_->SetStartingOrderFits(starting_order_fits_);
  }

  Entry *entry = FindFit(/*has_to_wait=*/false);
  if (entry == nullptr) {
    if (fit_matters_more_) {
      entry = FindFit(/*has_to_wait=*/true);
    }
    if (entry == nullptr) {
      entry = FindUnknown(/*has_to_wait=*/false);
    }
    if (entry == nullptr && !fit_matters_more_) {
      entry = FindFit(/*has_to_wait=*/true);
    }
    if (entry == nullptr) {
      entry = FindUnknown(/*has_to_wait=*/true);
    }
  }
  if (entry == nullptr) {
    return {nullptr, false};
  }

  const bool fits = entry->status == Status::kFits;
  entry->status = Status::kHandedOut;
  return {entry->candidate.node, fits};
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
