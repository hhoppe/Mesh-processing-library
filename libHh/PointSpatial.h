// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_POINTSPATIAL_H_
#define MESH_PROCESSING_LIBHH_POINTSPATIAL_H_

#include <bit>  // popcount().

#include "libHh/Array.h"
#include "libHh/Geometry.h"
#include "libHh/Map.h"
#include "libHh/PriorityQueue.h"
#include "libHh/Stat.h"
#include "libHh/Vec.h"

#if 0
{
  const PointSpatial spatial(points);  // Points within the unit cube; ids are indices; the resolution is automatic.
  for (const auto [i, d2] : spatial.search(p)) {  // In order of increasing distance.
    if (d2 > square(radius)) break;
    process(i);
  }
  auto search = spatial.search(p);
  for (const auto [i, d2] : search | truncate(k)) process(i);  // The k nearest points.

  PointSpatial<Vertex> spatial_v(30);  // A grid of 30^3 cells, into which points are entered (and removed).
  for (Vertex v : mesh.vertices()) spatial_v.enter(v, mesh.point(v));
  // Only the nearest vertex, if within maxd; maxd is only a request, so the search may return farther points.
  auto search_v = spatial_v.search(p, maxd);
  if (!ranges::empty(search_v) && (*search_v.begin()).d2 <= square(maxd)) process_vertex((*search_v.begin()).id);
}
#endif

namespace hh {

// Spatial data structure for points with ids of type T (e.g., int or Vertex) within the unit cube, for efficient
// queries of the points nearest to a given point (see search()).  It is a uniform grid of gn^3 cells, of which
// only the occupied cells are stored, in a hashed map.  The points are copied.
template <typename T = int> class PointSpatial : noncopyable {
 public:
  static constexpr int k_max_gn = 1023;  // 10 bits per coordinate.
  explicit PointSpatial(int gn) : _gn(gn), _gni(1.f / assertx(gn)) { assertx(gn > 0 && gn <= k_max_gn); }
  // Enter the points with ids equal to their indices, in a grid whose occupied cells hold about points_per_cell
  // points on average (see grid_resolution()).  Warn if the points are too nonuniform for a uniform grid.
  explicit PointSpatial(CArrayView<Point> points, float points_per_cell = 16.f) requires std::same_as<T, int>
      : PointSpatial(grid_resolution(points, points_per_cell)) {
    for_int(i, points.num()) enter(i, points[i]);
    warn_if_nonuniform(points.num(), points_per_cell);
  }
  ~PointSpatial() { clear(); }
  void clear() {
    for (const auto& cell : _map.values()) HH_SSTAT(Spspcelln, cell.num());
    _map.clear();
  }
  void enter(T id, const Point& p) { _map[encode(indices_from_point(p))].push(Entry{id, p}); }
  void remove(T id, const Point& p);  // The entry must exist, else die.
  void shrink_to_fit() {              // Often just fragments memory.
    for (auto& cell : _map.values()) cell.shrink_to_fit();
  }
  [[nodiscard]] int gn() const { return _gn; }
  // Search for the points nearest to p, in order of increasing distance; the search is lazy, so that each step does
  // only the work needed to find the next nearest point.  The maxdis is only a request; the search may return points
  // that lie farther.  Usage:
  //   for (const auto [id, d2] : spatial.search(p)) ...  // The bindings are by value (a prvalue Result).
  //   auto search = spatial.search(p);  // A named search may be piped, e.g. "search | truncate(k)".
  class Search;
  [[nodiscard]] Search search(const Point& p, float maxdis = 10.f) const { return Search(*this, p, maxdis); }

  // Returns a grid resolution for which the cells occupied by the points hold about points_per_cell points on
  // average.  Because the occupancy is measured, this adapts to points that sample a surface (whose occupied cells
  // grow as gn^2) rather than fill a volume (gn^3).
  [[nodiscard]] static int grid_resolution(CArrayView<Point> points, float points_per_cell = 16.f);

 private:
  using Ind = Vec3<int>;
  struct Entry {
    T id;
    Point p;
  };
  const int _gn;                // The grid size.
  const float _gni;             // 1.f / _gn
  Map<int, Array<Entry>> _map;  // Encoded cell indices -> entries in the cell.

  [[nodiscard]] static int index_from_float(float f, int gn) {
    if (f < 0.f) ASSERTX(f > -.01f), f = 0.f;
    if (f >= .99999f) ASSERTX(f < 1.01f), f = .99999f;
    return int(f * gn);
  }
  [[nodiscard]] Ind indices_from_point(const Point& p) const {
    const Ind ci(index_from_float(p[0], _gn), index_from_float(p[1], _gn), index_from_float(p[2], _gn));
    ASSERTX(indices_inbounds(ci));
    return ci;
  }
  [[nodiscard]] bool indices_inbounds(const Ind& ci) const {
    return ci[0] >= 0 && ci[0] < _gn && ci[1] >= 0 && ci[1] < _gn && ci[2] >= 0 && ci[2] < _gn;
  }
  [[nodiscard]] float float_from_index(int i) const { return i * _gni; }
  [[nodiscard]] static int encode(const Ind& ci) { return (ci[0] << 20) | (ci[1] << 10) | ci[2]; }
  [[nodiscard]] const Array<Entry>* cell(const Ind& ci) const { return _map.find_ptr(encode(ci)); }
  void warn_if_nonuniform(int num_points, float points_per_cell) const;
};

// The search returned by PointSpatial::search().
template <typename T> class PointSpatial<T>::Search : noncopyable {
 public:
  ~Search() {
    HH_SSTAT(Sssncellsv, _ncellsv);
    HH_SSTAT(Sssnelemsv, _nelemsv);
  }
  struct Result {
    T id;
    float d2;  // Squared distance.
  };
  using Iterator = CursorIterator<Search>;
  [[nodiscard]] Iterator begin() noexcept { return Iterator(*this); }
  [[nodiscard]] std::default_sentinel_t end() const noexcept { return {}; }
  // Also the customization point for ranges::empty(), whose begin() == end() fallback requires a forward range.
  [[nodiscard]] bool empty() const noexcept { return _done; }

 private:
  friend PointSpatial;
  friend CursorIterator<Search>;
  using Ind = Vec3<int>;
  // Built-in storage of the priority queue, which avoids heap allocation in most searches.
  static constexpr int k_inline_capacity = 256;
  const PointSpatial& _spatial;
  const Point _pcenter;
  const float _maxdis;
  Result _result{};
  bool _done{false};
  PriorityQueue<T, k_inline_capacity> _pq;  // The entered points, ordered by squared distance.
  int _pq_capacity{k_inline_capacity};
  Vec2<Ind> _ssi;      // Search space indices (extents).
  float _disbv2{0.f};  // Squared distance to the search space boundary.
  int _axis{-1};       // Axis to expand next.
  int _dir{-1};        // Direction in which to expand next (0, 1).
  int _ncellsv{0};     // Number of cells visited.
  int _nelemsv{0};     // Number of points entered into the queue.

  Search(const PointSpatial& spatial, const Point& p, float maxdis);
  [[nodiscard]] const Result& current() const { return _result; }
  void advance();  // Set _result to the next closest point, or set _done.
  void consider(const Ind& ci);
  void get_closest_next_cell();
  void expand_search_space();
};

//----------------------------------------------------------------------------

template <typename T> void PointSpatial<T>::remove(T id, const Point& p) {
  const int en = encode(indices_from_point(p));
  Array<Entry>& ar = _map.get(en);
  int ind = -1;
  for_int(i, ar.num()) {
    if (ar[i].id == id) {
      assertx(ind < 0);
      ind = i;
    }
  }
  assertx(ind >= 0);
  ar.erase(ind, 1);
  if (ar.empty()) _map.remove(en);
}

template <typename T> int PointSpatial<T>::grid_resolution(CArrayView<Point> points, float points_per_cell) {
  assertx(points_per_cell > 0.f);
  const int n = points.num();
  if (!n) return 1;
  // The occupancy is measured using a bit per cell, which limits the measured resolutions.
  constexpr int k_max_measured_gn = 512;  // 16 MiB of bits.
  const auto mean_occupancy = [&](int gn) {
    Array<uint64_t> bits(narrow_cast<int>((int64_t{gn} * gn * gn + 63) / 64), uint64_t{0});
    for (const Point& p : points) {
      const int64_t i =
          (int64_t{index_from_float(p[0], gn)} * gn + index_from_float(p[1], gn)) * gn + index_from_float(p[2], gn);
      bits[narrow_cast<int>(i / 64)] |= uint64_t{1} << (i % 64);
    }
    int64_t num_occupied = 0;
    for (const uint64_t word : bits) num_occupied += std::popcount(word);
    return float(n) / float(num_occupied);
  };
  // Start with the resolution that is right for points filling the volume.
  int gn = clamp(int(std::cbrt(float(n) / points_per_cell)), 1, k_max_measured_gn);
  float occupancy = mean_occupancy(gn);
  float dim = 2.f;  // Estimate of the dimension of the point distribution, refined from the measurements.
  for_int(iter, 4) {
    if (abs(std::log(occupancy / points_per_cell)) < std::log(1.25f)) break;  // Within 25% of the target.
    const int new_gn = clamp(int(gn * std::pow(occupancy / points_per_cell, 1.f / dim) + .5f), 1, k_max_gn);
    if (new_gn == gn) break;
    if (new_gn > k_max_measured_gn) return new_gn;
    const float new_occupancy = mean_occupancy(new_gn);
    if (new_occupancy != occupancy)
      dim = clamp(std::log(occupancy / new_occupancy) / std::log(float(new_gn) / float(gn)), 1.f, 3.f);
    gn = new_gn, occupancy = new_occupancy;
  }
  return gn;
}

template <typename T> void PointSpatial<T>::warn_if_nonuniform(int num_points, float points_per_cell) const {
  // The search time grows with the number of points per visited cell, so overfull cells are costly.
  int num_in_overfull_cells = 0;
  for (const auto& cell : _map.values())
    if (cell.num() > 8.f * points_per_cell) num_in_overfull_cells += cell.num();
  if (num_in_overfull_cells > num_points / 4) Warning("PointSpatial: the points are too nonuniform for a grid");
}

template <typename T>
PointSpatial<T>::Search::Search(const PointSpatial& spatial, const Point& p, float maxdis)
    : _spatial(spatial), _pcenter(p), _maxdis(maxdis) {
  const Ind ci = _spatial.indices_from_point(_pcenter);
  assertx(_spatial.indices_inbounds(ci));
  for_int(i, 2) _ssi[i] = ci;
  consider(ci);
  get_closest_next_cell();
  advance();  // Compute the closest point, so that begin() and empty() need not do any work.
}

template <typename T> void PointSpatial<T>::Search::advance() {
  for (;;) {
    if (_pq.empty()) {
      if (_disbv2 >= square(_maxdis)) return void(_done = true);
      expand_search_space();
      continue;
    }
    const float dis2 = _pq.min_priority();
    if (dis2 > _disbv2) {
      expand_search_space();
      continue;
    }
    _result = {_pq.remove_min(), dis2};
    return;
  }
}

template <typename T> void PointSpatial<T>::Search::consider(const Ind& ci) {
  _ncellsv++;
  const auto* cell = _spatial.cell(ci);
  if (!cell) return;
  const int num = _pq.num() + cell->num();
  if (num > _pq_capacity) {
    // Grow the storage in large steps, because repeated reallocations contend for the heap in parallel searches.
    _pq_capacity = max(2 * num, 1024);
    _pq.reserve(_pq_capacity);
  }
  for (const auto& e : *cell) _pq.enter(e.id, dist2(_pcenter, e.p));
  _nelemsv += cell->num();
}

template <typename T> void PointSpatial<T>::Search::get_closest_next_cell() {
  float mindis = 1e10f;
  for_int(c, 3) {
    if (_ssi[0][c] > 0) {
      float a = _pcenter[c] - _spatial.float_from_index(_ssi[0][c]);
      if (a < 0.f) assertx(a > -1e-7f), a = 0.f;
      if (a < mindis) {
        mindis = a;
        _axis = c;
        _dir = 0;
      }
    }
    if (_ssi[1][c] < _spatial._gn - 1) {
      float a = _spatial.float_from_index(_ssi[1][c] + 1) - _pcenter[c];
      if (a < 0.f) assertx(a > -1e-7f), a = 0.f;
      if (a < mindis) {
        mindis = a;
        _axis = c;
        _dir = 1;
      }
    }
  }
  // The value mindis may be large if all of space has been searched.
  _disbv2 = square(mindis);
}

template <typename T> void PointSpatial<T>::Search::expand_search_space() {
  ASSERTX(_axis >= 0 && _axis < 3 && _dir >= 0 && _dir <= 1);
  _ssi[_dir][_axis] += _dir ? 1 : -1;
  Vec2<Ind> bi = _ssi;
  bi[0][_axis] = bi[1][_axis] = _ssi[_dir][_axis];
  // Consider the layer whose axis's value is _ssi[_dir][_axis].
  for (const Ind& cit : range(bi[0], bi[1] + 1)) consider(cit);
  get_closest_next_cell();
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_POINTSPATIAL_H_
