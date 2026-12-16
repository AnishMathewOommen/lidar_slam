// A small thread pool for the multi-threaded WebAssembly backend (web/build_wasm_backend.sh
// --threads, Emscripten pthreads): the parallel loop of NDT-OMP's computeDerivatives runs on it
// instead of OpenMP, which Emscripten does not provide (web/patches/ndt_omp_threads.patch).
//
// parallel_for(n, slots, body) splits [0, n) into `slots` contiguous chunks and calls
// body(index, chunk) for every index, each chunk on one thread and in order. The caller keeps one
// accumulator per chunk and adds them in chunk order afterwards, so the result depends on the
// number of chunks (fixed, kSlots) but not on how many threads ran them or which one ran which.
// Without pthreads everything runs on the calling thread. A loop started from inside a running
// loop (on a pool thread or on the calling thread while it takes chunks) runs serially there.
#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>

namespace web_parallel {

// Chunks per loop: enough to balance up to 8 threads, few enough that per-chunk accumulators
// cost nothing. The answer depends on this number, never on the thread count.
constexpr int kSlots = 32;

#ifdef __EMSCRIPTEN_PTHREADS__
class Pool {
 public:
  static Pool& instance() {
    static Pool pool;
    return pool;
  }
  int threads() const { return workers_ + 1; }

  void run(int n, int slots, const std::function<void(int, int)>& body) {
    if (workers_ == 0 || slots <= 1 || inside()) {
      runSerial(n, slots, body);
      return;
    }
    inside() = true;
    std::unique_lock<std::mutex> lock(mutex_);
    job_ = &body;
    n_ = n;
    slots_ = slots;
    next_.store(0);
    done_.store(0);
    generation_.fetch_add(1);
    lock.unlock();
    wake_.notify_all();
    work(false);
    spin([this] { return finished(); });
    lock.lock();
    finished_.wait(lock, [this] { return finished(); });
    job_ = nullptr;
    inside() = false;
  }

 private:
  Pool() {
    const unsigned hw = std::thread::hardware_concurrency();
    const int extra = std::max(0, std::min(int(hw ? hw : 1), 8) - 1);
    // Detached: the pool lives as long as the module, and a joinable std::thread would abort
    // when the static is destroyed.
    for (int i = 0; i < extra; ++i) std::thread([this] { loop(); }).detach();
    workers_ = extra;
  }
  // Waits up to kSpin for `ready` without sleeping: loops follow each other within microseconds
  // (one per ICP iteration), and waking a sleeping thread costs about as much as a small loop.
  template <typename Ready>
  static void spin(const Ready& ready) {
    const auto until = std::chrono::steady_clock::now() + kSpin;
    while (!ready()) {
      if (std::chrono::steady_clock::now() > until) return;
    }
  }
  static constexpr std::chrono::microseconds kSpin{100};
  // Whether this thread is running chunks of a loop: pool threads always are.
  static bool& inside() {
    static thread_local bool value = false;
    return value;
  }
  static void runSerial(int n, int slots, const std::function<void(int, int)>& body) {
    for (int c = 0; c < slots; ++c) {
      const int begin = int((long long)n * c / slots), end = int((long long)n * (c + 1) / slots);
      for (int i = begin; i < end; ++i) body(i, c);
    }
  }
  // A loop is over once every chunk ran and no pool thread is still taking chunks: one that
  // drew an index past the end must not compare it against the next loop's slots_.
  bool finished() const { return done_.load() == slots_ && active_.load() == 0; }
  // Takes chunks until none is left; counts the ones it ran. A pool thread entered as active.
  void work(bool pool_thread) {
    int ran = 0;
    for (int c; (c = next_.fetch_add(1)) < slots_;) {
      const int begin = int((long long)n_ * c / slots_), end = int((long long)n_ * (c + 1) / slots_);
      for (int i = begin; i < end; ++i) (*job_)(i, c);
      ++ran;
    }
    if (ran || pool_thread) {
      std::lock_guard<std::mutex> lock(mutex_);
      done_.fetch_add(ran);
      if (pool_thread) active_.fetch_sub(1);
      if (finished()) finished_.notify_one();
    }
  }
  void loop() {
    inside() = true;
    unsigned long long seen = 0;
    for (;;) {
      spin([&] { return generation_.load() != seen; });
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [&] { return generation_.load() != seen && job_; });
      seen = generation_.load();
      active_.fetch_add(1);
      lock.unlock();
      work(true);
    }
  }

  int workers_ = 0;
  std::mutex mutex_;
  std::condition_variable wake_, finished_;
  const std::function<void(int, int)>* job_ = nullptr;
  int n_ = 0, slots_ = 0;
  std::atomic<int> next_{0}, done_{0}, active_{0};
  std::atomic<unsigned long long> generation_{0};
};
inline int threads() { return Pool::instance().threads(); }
template <typename Body>
void parallel_for(int n, int slots, Body&& body) {
  const std::function<void(int, int)> f = body;
  Pool::instance().run(n, slots, f);
}
#else
inline int threads() { return 1; }
template <typename Body>
void parallel_for(int n, int slots, Body&& body) {
  for (int c = 0; c < slots; ++c) {
    const int begin = int((long long)n * c / slots), end = int((long long)n * (c + 1) / slots);
    for (int i = begin; i < end; ++i) body(i, c);
  }
}
#endif

}  // namespace web_parallel
