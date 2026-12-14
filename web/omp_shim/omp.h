// Serial stand-in for the OpenMP runtime, for single-threaded WebAssembly builds of the backend
// (NDT-OMP, small_gicp, graph_based_slam). Force-included (-include) and compiled without
// -fopenmp: _OPENMP is defined so the libraries take their OpenMP code path (NDT-OMP's own
// !_OPENMP fallback defines non-inline functions in a header), the pragmas are ignored, and every
// parallel loop runs in order on thread 0, as a one-thread OpenMP run does.
#pragma once
#ifndef _OPENMP
#define _OPENMP 201511
#endif
#ifdef __cplusplus
extern "C" {
#endif
static inline int omp_get_max_threads(void) { return 1; }
static inline int omp_get_num_threads(void) { return 1; }
static inline int omp_get_thread_num(void) { return 0; }
static inline int omp_get_num_procs(void) { return 1; }
static inline void omp_set_num_threads(int n) { (void)n; }
static inline int omp_in_parallel(void) { return 0; }
#ifdef __cplusplus
}
#endif
