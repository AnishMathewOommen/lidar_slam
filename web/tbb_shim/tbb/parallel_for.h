#pragma once
#include "blocked_range.h"
#ifdef __EMSCRIPTEN_PTHREADS__
#include <vector>
#include "threads.h"
#endif
namespace tbb {
template <typename Range, typename Body>
void parallel_for(const Range& range, const Body& body) {
  if (range.empty()) return;
#ifdef __EMSCRIPTEN_PTHREADS__
  std::vector<Range> parts;
  detail_threads::pieces(range, detail_threads::kDepth, parts);
  detail_threads::run(parts.size(), [&](std::size_t i) { body(parts[i]); });
#else
  body(range);
#endif
}
}  // namespace tbb
