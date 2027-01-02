//===- AppendToCsv.h - Adds rows to a shared CSV file ---------*- C++ -*-===//
//
// A program with several source files is compiled by several clang processes,
// often in the same directory. This lets all of them write to one CSV file
// without losing each other's rows.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_APPENDTOCSV_H
#define LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_APPENDTOCSV_H

#include <string>

namespace llvm {
namespace hierarchical_scheduler {

/// Adds `rows` to the end of the file at `path`. If the file is missing or
/// empty, writes `column_names` first. Both have to end with a newline.
///
/// The file is never emptied, because its rows may be from another source file
/// of the same program. So delete it before compiling a program again.
///
/// Does nothing if the file can't be opened, since a log must never break a
/// compile.
void AppendToCsv(const char *path, const std::string &column_names,
                 const std::string &rows);

}  // namespace hierarchical_scheduler
}  // namespace llvm

#endif  // LLVM_LIB_TARGET_AMDGPU_HIERARCHICALSCHEDULER_APPENDTOCSV_H
