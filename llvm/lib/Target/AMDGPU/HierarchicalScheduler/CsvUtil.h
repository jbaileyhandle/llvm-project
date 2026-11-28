//===- CsvUtil.h - Helpers for the analyses' CSV rows ------------*- C++ -*-===//
//
// Shared by the analyses that append rows to CSV files in the compile's
// working directory (MemoryTimeAnalysis, RegisterCompositionAnalysis).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_CSVUTIL_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_CSVUTIL_H

#include "llvm/ADT/StringRef.h"
#include <string>

namespace llvm {
namespace hierarchical_scheduler {

/// `field` as one CSV value: wrapped in double quotes, with any double quote
/// inside it doubled, so a CSV reader keeps its commas as part of the value.
inline std::string QuoteCsvField(StringRef field) {
  std::string quoted = "\"";
  for (char c : field) {
    if (c == '"') {
      quoted += '"';
    }
    quoted += c;
  }
  quoted += '"';
  return quoted;
}

} // namespace hierarchical_scheduler
} // namespace llvm

#endif // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_CSVUTIL_H
