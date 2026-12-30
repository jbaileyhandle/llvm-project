//===- FinishableSetCache.cpp - Sets that can be finished -----------------===//
//
// Implementation. See FinishableSetCache.h.
//
//===----------------------------------------------------------------------===//

#include "FinishableSetCache.h"

#include "ScheduleGraph.h"

#include <random>

namespace llvm {
namespace hierarchical_scheduler {

FinishableSetCache::FinishableSetCache(const ScheduleGraph &graph) {
  // Always use the same seed, so that compiling the same code twice gives the
  // same hashes.
  std::mt19937_64 random(/*seed=*/1);

  const int num_nodes = static_cast<int>(graph.Size());
  topo_index_to_hash_.reserve(num_nodes);
  for (int i = 0; i < num_nodes; ++i) {
    topo_index_to_hash_.push_back(random());
  }
}

void FinishableSetCache::SetLimits(const RegisterLimits &limits) {
  if (limits.max_vgprs == limits_.max_vgprs &&
      limits.max_sgprs == limits_.max_sgprs) {
    return;
  }
  limits_ = limits;
  sets_.clear();
}

uint64_t FinishableSetCache::GetNodeHash(const ScheduleNode *node) const {
  return topo_index_to_hash_[node->GetTopoIndex()];
}

void FinishableSetCache::Insert(uint64_t set_hash) {
  if (static_cast<int64_t>(sets_.size()) >= kMaxSets) {
    return;
  }
  sets_.insert(set_hash);
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
