//===- AppendToCsv.cpp - Adds rows to a shared CSV file -----------------===//
//
// Implementation. See AppendToCsv.h.
//
//===----------------------------------------------------------------------===//

#include "AppendToCsv.h"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace llvm {
namespace hierarchical_scheduler {

void AppendToCsv(const char *path, const std::string &column_names,
                 const std::string &rows) {
  const int file = ::open(path, O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (file < 0) {
    return;
  }

  // With make -j, the processes run at the same time. The lock makes sure that
  // only one of them finds the file empty and writes the column names, and that
  // their rows don't mix. Closing the file releases it.
  ::flock(file, LOCK_EX);

  struct stat info;
  const bool is_empty = ::fstat(file, &info) == 0 && info.st_size == 0;
  const std::string text = is_empty ? column_names + rows : rows;

  // One write can stop early, so repeat until everything is written.
  size_t written = 0;
  while (written < text.size()) {
    const ssize_t count =
        ::write(file, text.data() + written, text.size() - written);
    if (count <= 0) {
      break;
    }
    written += count;
  }

  ::close(file);
}

}  // namespace hierarchical_scheduler
}  // namespace llvm
