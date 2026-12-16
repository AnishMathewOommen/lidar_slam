// Serial deterministic reductions with oneTBB's split tree; with pthreads (threads.h) the top of
// that tree runs in parallel and the result stays bit for bit the serial one.
#pragma once
#include <memory>
#include <utility>
#include <vector>
#include "blocked_range.h"
#ifdef __EMSCRIPTEN_PTHREADS__
#include "threads.h"
#endif
namespace tbb {
namespace detail_serial {
template <typename Range, typename Value, typename RealBody, typename Reduction>
Value deterministic(Range range, const Value& identity, const RealBody& body,
                    const Reduction& reduction) {
  if (range.empty()) return identity;
  if (!range.is_divisible()) return body(range, identity);
  Range right(range, split{});
  Value left_value = deterministic(range, identity, body, reduction);
  Value right_value = deterministic(right, identity, body, reduction);
  return reduction(left_value, right_value);
}
template <typename Range, typename Body>
void deterministic_body(Range range, Body& body) {
  if (range.empty()) return;
  if (!range.is_divisible()) {
    body(range);
    return;
  }
  Range right(range, split{});
  deterministic_body(range, body);
  Body right_body(body, split{});
  deterministic_body(right, right_body);
  body.join(right_body);
}
}  // namespace detail_serial
#ifdef __EMSCRIPTEN_PTHREADS__
namespace detail_threads {
// Combines the pieces' values as detail_serial::deterministic combines its subtrees.
template <typename Range, typename Value, typename Reduction>
Value combine(Range range, int depth, std::vector<Value>& values, std::size_t& next, const Reduction& reduction) {
  if (depth == 0 || !range.is_divisible()) return std::move(values[next++]);
  Range right(range, split{});
  Value left_value = combine(range, depth - 1, values, next, reduction);
  Value right_value = combine(right, depth - 1, values, next, reduction);
  return reduction(left_value, right_value);
}
template <typename Range, typename Value, typename RealBody, typename Reduction>
Value deterministic(const Range& range, const Value& identity, const RealBody& body, const Reduction& reduction) {
  if (range.empty()) return identity;
  std::vector<Range> parts;
  pieces(range, kDepth, parts);
  std::vector<Value> values(parts.size(), identity);
  run(parts.size(), [&](std::size_t i) {
    values[i] = detail_serial::deterministic(parts[i], identity, body, reduction);
  });
  std::size_t next = 0;
  return combine(range, kDepth, values, next, reduction);
}
// Joins the pieces' bodies as detail_serial::deterministic_body joins its subtrees; returns the
// piece whose body holds the subtree's result (its leftmost).
template <typename Range, typename Body>
std::size_t join(Range range, int depth, std::vector<Body*>& bodies, std::size_t& next) {
  if (depth == 0 || !range.is_divisible()) return next++;
  Range right(range, split{});
  const std::size_t left_piece = join(range, depth - 1, bodies, next);
  const std::size_t right_piece = join(right, depth - 1, bodies, next);
  bodies[left_piece]->join(*bodies[right_piece]);
  return left_piece;
}
// The leftmost piece runs on `body` itself, every other on a body split from it, each starting
// from the same state as the serial walk's right bodies.
template <typename Range, typename Body>
void deterministic_body(const Range& range, Body& body) {
  if (range.empty()) return;
  std::vector<Range> parts;
  pieces(range, kDepth, parts);
  std::vector<std::unique_ptr<Body>> owned;
  std::vector<Body*> bodies{&body};
  for (std::size_t i = 1; i < parts.size(); ++i) {
    owned.emplace_back(new Body(body, split{}));
    bodies.push_back(owned.back().get());
  }
  run(parts.size(), [&](std::size_t i) { detail_serial::deterministic_body(parts[i], *bodies[i]); });
  std::size_t next = 0;
  join(range, kDepth, bodies, next);
}
}  // namespace detail_threads
namespace detail_run = detail_threads;
#else
namespace detail_run = detail_serial;
#endif
template <typename Range, typename Value, typename RealBody, typename Reduction>
Value parallel_reduce(const Range& range, const Value& identity, const RealBody& body,
                      const Reduction& reduction) {
  if (range.empty()) return identity;
#ifdef __EMSCRIPTEN_PTHREADS__
  // Every reduction RKO-LIO runs this way is exact (max, or), so any split gives its result.
  std::vector<Range> parts;
  detail_threads::pieces(range, detail_threads::kDepth, parts);
  std::vector<Value> values(parts.size(), identity);
  detail_threads::run(parts.size(), [&](std::size_t i) { values[i] = body(parts[i], identity); });
  Value result = values[0];
  for (std::size_t i = 1; i < values.size(); ++i) result = reduction(result, values[i]);
  return result;
#else
  return body(range, identity);
#endif
}
template <typename Range, typename Value, typename RealBody, typename Reduction>
Value parallel_deterministic_reduce(const Range& range, const Value& identity,
                                    const RealBody& body, const Reduction& reduction) {
  return detail_run::deterministic(range, identity, body, reduction);
}
template <typename Range, typename Body>
void parallel_deterministic_reduce(const Range& range, Body& body) {
  detail_run::deterministic_body(range, body);
}
}  // namespace tbb
