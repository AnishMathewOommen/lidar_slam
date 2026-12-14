#pragma once
#ifdef __EMSCRIPTEN_PTHREADS__
#include "threads.h"
#endif
namespace tbb {
namespace this_task_arena {
#ifdef __EMSCRIPTEN_PTHREADS__
inline int max_concurrency() { return detail_threads::concurrency(); }
#else
inline int max_concurrency() { return 1; }
#endif
}  // namespace this_task_arena
}  // namespace tbb
