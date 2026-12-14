// Multi-threaded backing for the tbb_shim loops (web/build_wasm.sh --threads): the top of the
// split tree a serial run would walk, at most kDepth levels, is cut into pieces that run on
// web/threads/web_parallel.h's pool; each piece then runs exactly as the serial shim would, and
// the pieces' results are combined in the same tree order, so the outcome is bit for bit the
// serial one whatever the thread count. Without pthreads the pieces run in order on the caller.
#pragma once
#include <cstddef>
#include <exception>
#include <mutex>
#include <vector>
#include "blocked_range.h"
#ifdef __EMSCRIPTEN_PTHREADS__
#include "web_parallel.h"
#endif

namespace tbb {
namespace detail_threads {
// Up to 2^kDepth pieces: enough to balance 8 threads over uneven pieces.
constexpr int kDepth = 6;

template <typename Range>
void pieces(Range range, int depth, std::vector<Range>& out) {
  if (depth == 0 || !range.is_divisible()) {
    out.push_back(range);
    return;
  }
  Range right(range, split{});
  pieces(range, depth - 1, out);
  pieces(right, depth - 1, out);
}

// Calls f(i) for every i in [0, n), in parallel where pthreads are on. The first exception
// thrown is rethrown on the calling thread once every call has returned.
template <typename F>
void run(std::size_t n, const F& f) {
  std::exception_ptr error;
  std::mutex error_mutex;
  const auto guarded = [&](int i, int) {
    try {
      f(static_cast<std::size_t>(i));
    } catch (...) {
      std::lock_guard<std::mutex> lock(error_mutex);
      if (!error) error = std::current_exception();
    }
  };
#ifdef __EMSCRIPTEN_PTHREADS__
  web_parallel::parallel_for(static_cast<int>(n), static_cast<int>(n), guarded);
#else
  for (std::size_t i = 0; i < n; ++i) guarded(static_cast<int>(i), 0);
#endif
  if (error) std::rethrow_exception(error);
}

inline int concurrency() {
#ifdef __EMSCRIPTEN_PTHREADS__
  return web_parallel::threads();
#else
  return 1;
#endif
}
}  // namespace detail_threads
}  // namespace tbb
