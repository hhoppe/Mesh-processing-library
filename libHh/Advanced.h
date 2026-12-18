// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_ADVANCED_H_
#define MESH_PROCESSING_LIBHH_ADVANCED_H_

#include "libHh/Hh.h"

namespace hh {

// E.g.:  unroll<6>([&](int j) { _a[j] = min(l._a[j], r._a[j]); });
template <int n, typename Func> constexpr void unroll(Func func) {
  [&]<int... Is>(std::integer_sequence<int, Is...>) { (func(Is), ...); }(std::make_integer_sequence<int, n>());
}

template <int n, int nmax, std::invocable<int> Func> void unroll_max(Func func) {
  if constexpr (n <= nmax) {
    unroll<n>(func);
  } else {
    for_int(i, n) func(i);
  }
}

// Convenience function for hashing.
template <typename T> [[nodiscard]] size_t my_hash(const T& v) { return std::hash<T>()(v); }

namespace details {

[[nodiscard]] inline size_t boost_hash_mix(size_t x) {
  static_assert(sizeof(size_t) == 8);
  const uint64_t m = 0xe9846af9b1a615d;
  x ^= x >> 32;
  x *= m;
  x ^= x >> 32;
  x *= m;
  x ^= x >> 28;
  return x;
}

inline void boost_hash_combine_size_t(size_t& seed, size_t value) { seed = boost_hash_mix(seed + 0x9e3779b9 + value); }

}  // namespace details

template <typename T> [[nodiscard]] size_t hash_combine(size_t seed, const T& v) {
  details::boost_hash_combine_size_t(seed, my_hash(v));
  return seed;
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_ADVANCED_H_
