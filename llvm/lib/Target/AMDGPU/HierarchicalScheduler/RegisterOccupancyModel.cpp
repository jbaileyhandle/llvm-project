//===- RegisterOccupancyModel.cpp - Register limits and occupancy ---------===//

#include "RegisterOccupancyModel.h"

#include <algorithm>
#include <map>
#include <mutex>
#include <tuple>
#include <vector>

#include "GCNRegPressure.h"
#include "GCNSubtarget.h"
#include "HierarchicalConfig.h"
#include "SIMachineFunctionInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/Support/ErrorHandling.h"

namespace llvm {
namespace hierarchical_scheduler {
namespace {

// Convert one register file's integer occupancies into continuous scores.
// Both tables use the register count as the index.
std::vector<int> BuildScoreTable(
    const std::vector<int> &occupancy_by_count, int max_waves) {
  constexpr int kPointsPerWave = RegisterOccupancyModel::kOccScoreMultiplier;
  const int limit = static_cast<int>(occupancy_by_count.size()) - 1;

  // The ceiling for an occupancy is the most registers a wave can use
  // and still achieve it. Occupancy never rises as the register count
  // rises, so the last count we see for each occupancy is its ceiling.
  // Occupancies that no register count gives keep a ceiling of -1.
  // The lowest occupancy's ceiling is the hardware register limit.
  std::vector<int> ceiling_by_occupancy(max_waves + 1, -1);
  for (int count = 0; count <= limit; ++count) {
    ceiling_by_occupancy[occupancy_by_count[count]] = count;
  }

  std::vector<int> score_by_count(limit + 1);
  for (int count = 0; count <= limit; ++count) {
    const int occ = occupancy_by_count[count];
    const int ceiling = ceiling_by_occupancy[occ];

    // The floor is the ceiling of the next attainable occupancy, or
    // zero if we already have maximum occupancy. We have to search
    // because some register files skip occupancy levels. On gfx906
    // with the trap handler, 65 to 80 SGPRs allow eight waves, but
    // 64 allow ten. No count gives nine waves, so the floor for eight
    // waves is the ceiling for ten waves (64 SGPRs).
    int floor = 0;
    for (int higher_occ = occ + 1; higher_occ <= max_waves; ++higher_occ) {
      if (ceiling_by_occupancy[higher_occ] >= 0) {
        floor = ceiling_by_occupancy[higher_occ];
        break;
      }
    }

    // A higher occupancy always requires fewer registers. The floor
    // and ceiling can coincide only if the maximum occupancy requires
    // zero registers, leaving no range over which to award credit.
    if (ceiling == floor) {
      report_fatal_error("RegisterOccupancyModel: empty occupancy band");
    }

    // Award partial credit for each register saved below the ceiling.
    // In the example above, 72 SGPRs is halfway from 80 to 64, so
    // the score is 8000 + 1000 * (80 - 72) / (80 - 64) = 8500.
    const int credit =
        kPointsPerWave * (ceiling - count) / (ceiling - floor);
    score_by_count[count] = occ * kPointsPerWave + credit;
  }
  return score_by_count;
}

// The last entry is the hardware limit. One register beyond it scores
// -1, two beyond it score -2, and so on.
int ScoreForCount(const std::vector<int> &scores, unsigned count) {
  if (count >= scores.size()) {
    const auto limit = scores.size() - 1;
    return -static_cast<int>(count - limit);
  }
  return scores[count];
}

// LLVM's occupancy functions take unsigned register counts. Combine
// VGPRs and AGPRs according to the subtarget before adding the buffer.
struct BufferedCounts {
  BufferedCounts(const GCNSubtarget &st, const GCNRegPressure &pressure,
                 int vgpr_buffer, int sgpr_buffer)
      : vgpr(pressure.getVGPRNum(st.hasGFX90AInsts()) +
             static_cast<unsigned>(vgpr_buffer)),
        sgpr(pressure.getSGPRNum() + static_cast<unsigned>(sgpr_buffer)) {}

  unsigned vgpr;
  unsigned sgpr;
};

}  // namespace

struct RegisterOccupancyModel::ScoreTables {
  explicit ScoreTables(const GCNSubtarget &st) {
    // Use the same occupancy functions as GetRegisterOnlyOccupancy.
    // This matters for SGPRs because legacy_sgpr_occupancy_table changes
    // getOccupancyWithNumSGPRs without changing getMaxNumSGPRs.
    const int vgpr_limit = static_cast<int>(st.getAddressableNumVGPRs());
    std::vector<int> vgpr_occupancy_by_count(vgpr_limit + 1);
    for (int count = 0; count <= vgpr_limit; ++count) {
      vgpr_occupancy_by_count[count] =
          static_cast<int>(st.getOccupancyWithNumVGPRs(count));
    }

    const int sgpr_limit = static_cast<int>(st.getAddressableNumSGPRs());
    std::vector<int> sgpr_occupancy_by_count(sgpr_limit + 1);
    for (int count = 0; count <= sgpr_limit; ++count) {
      sgpr_occupancy_by_count[count] =
          static_cast<int>(st.getOccupancyWithNumSGPRs(count));
    }

    const int max_waves = static_cast<int>(st.getMaxWavesPerEU());
    vgpr = BuildScoreTable(vgpr_occupancy_by_count, max_waves);
    sgpr = BuildScoreTable(sgpr_occupancy_by_count, max_waves);
  }

  std::vector<int> vgpr;
  std::vector<int> sgpr;
};

RegisterOccupancyModel::RegisterOccupancyModel(
    const GCNSubtarget &st, const RegisterBufferConfig &buffers,
    const ScoreTables &tables)
    : st_(st), tables_(tables), vgpr_buffer_(buffers.vgpr_buffer),
      sgpr_buffer_(buffers.sgpr_buffer) {}

const RegisterOccupancyModel &
RegisterOccupancyModel::GetConfigured(const GCNSubtarget &st) {
  return Get(st, HierarchicalConfig::Get().register_buffers);
}

const RegisterOccupancyModel &
RegisterOccupancyModel::Get(const GCNSubtarget &st,
                            const RegisterBufferConfig &buffers) {
  if (buffers.vgpr_buffer < 0 || buffers.sgpr_buffer < 0) {
    report_fatal_error("RegisterOccupancyModel: negative register buffer");
  }

  // Cache one set of score tables per subtarget and one model per
  // combination of subtarget, VGPR buffer and SGPR buffer. std::map
  // keeps references to both tables and models valid across insertions.
  using ModelKey = std::tuple<const GCNSubtarget *, int, int>;
  static std::map<const GCNSubtarget *, ScoreTables> tables_by_subtarget;
  static std::map<ModelKey, RegisterOccupancyModel> models;
  static std::mutex cache_mutex;

  // Only cache access needs the lock. Searches read the immutable model
  // directly after Get returns.
  std::lock_guard<std::mutex> lock(cache_mutex);

  const ModelKey key{&st, buffers.vgpr_buffer, buffers.sgpr_buffer};
  const auto existing = models.find(key);
  if (existing != models.end()) {
    return existing->second;
  }

  // Build the score tables once per subtarget. All buffer sizes use
  // the same tables.
  if (tables_by_subtarget.find(&st) == tables_by_subtarget.end()) {
    tables_by_subtarget.emplace(&st, ScoreTables(st));
  }
  const ScoreTables &tables = tables_by_subtarget.at(&st);

  // Return a reference to the model stored in the cache.
  models.emplace(key, RegisterOccupancyModel(st, buffers, tables));
  return models.at(key);
}

int RegisterOccupancyModel::GetMaxVGPRs(int occupancy) const {
  const int limit = static_cast<int>(st_.getMaxNumVGPRs(occupancy));
  return std::max(0, limit - vgpr_buffer_);
}

int RegisterOccupancyModel::GetMaxSGPRs(int occupancy) const {
  const int limit =
      static_cast<int>(st_.getMaxNumSGPRs(occupancy, /*Addressable=*/true));
  return std::max(0, limit - sgpr_buffer_);
}

int RegisterOccupancyModel::GetMaxAllocatedVGPRs(int occupancy) const {
  return static_cast<int>(st_.getMaxNumVGPRs(occupancy));
}

int RegisterOccupancyModel::GetMaxAllocatedSGPRs(int occupancy) const {
  // With Addressable=true, this would never return more than 102, the SGPRs
  // that instructions can name as s0 to s101. That would be too low for a
  // total, because the extra ones that LLVM adds come on top of those.
  return static_cast<int>(
      st_.getMaxNumSGPRs(occupancy, /*Addressable=*/false));
}

RegisterUsage RegisterOccupancyModel::EvaluatePressure(
    const GCNRegPressure &pressure, int occupancy_target) const {
  RegisterUsage usage;
  usage.vgpr_count =
      static_cast<int>(pressure.getVGPRNum(st_.hasGFX90AInsts()));
  usage.sgpr_count = static_cast<int>(pressure.getSGPRNum());

  // The budgets already reserve the configured register buffers.
  usage.vgpr_excess =
      std::max(0, usage.vgpr_count - GetMaxVGPRs(occupancy_target));
  usage.sgpr_excess =
      std::max(0, usage.sgpr_count - GetMaxSGPRs(occupancy_target));
  return usage;
}

int RegisterOccupancyModel::GetRegisterOnlyOccupancy(
    const GCNRegPressure &pressure) const {
  const BufferedCounts counts(st_, pressure, vgpr_buffer_, sgpr_buffer_);
  return static_cast<int>(std::min(st_.getOccupancyWithNumVGPRs(counts.vgpr),
                                   st_.getOccupancyWithNumSGPRs(counts.sgpr)));
}

int RegisterOccupancyModel::GetAllocatedOccupancy(int vgprs,
                                                  int sgprs) const {
  return static_cast<int>(std::min(st_.getOccupancyWithNumVGPRs(vgprs),
                                   st_.getOccupancyWithNumSGPRs(sgprs)));
}

int RegisterOccupancyModel::GetAllFactorsOccupancy(
    const MachineFunction &mf, const GCNRegPressure &pressure) const {
  const BufferedCounts counts(st_, pressure, vgpr_buffer_, sgpr_buffer_);
  const auto *mfi = mf.getInfo<SIMachineFunctionInfo>();
  const unsigned occupancy = st_.computeOccupancy(
      mf.getFunction(), mfi->getLDSSize(), counts.sgpr, counts.vgpr);
  return static_cast<int>(std::min(occupancy, mfi->getMaxWavesPerEU()));
}

// Compare measured pressure directly with the budgets. GetMaxVGPRs
// and GetMaxSGPRs have already subtracted the buffers.
bool RegisterOccupancyModel::IsVGPRInSpillRegime(
    const GCNRegPressure &pressure, int launch_floor) const {
  return static_cast<int>(pressure.getVGPRNum(st_.hasGFX90AInsts())) >
         GetMaxVGPRs(launch_floor);
}

bool RegisterOccupancyModel::IsSGPRInSpillRegime(
    const GCNRegPressure &pressure, int launch_floor) const {
  return static_cast<int>(pressure.getSGPRNum()) > GetMaxSGPRs(launch_floor);
}

bool RegisterOccupancyModel::IsInSpillRegime(
    const GCNRegPressure &pressure, int launch_floor) const {
  return IsVGPRInSpillRegime(pressure, launch_floor) ||
         IsSGPRInSpillRegime(pressure, launch_floor);
}

int RegisterOccupancyModel::GetContinuousScore(
    const GCNRegPressure &pressure) const {
  const BufferedCounts counts(st_, pressure, vgpr_buffer_, sgpr_buffer_);
  return std::min(ScoreForCount(tables_.vgpr, counts.vgpr),
                  ScoreForCount(tables_.sgpr, counts.sgpr));
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
