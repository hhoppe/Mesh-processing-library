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
  const PointSpatial spatial(points, {});  // Points within the unit cube; ids are indices.  The grid adapts to them.
  for (const auto [i, d2] : spatial.search(p)) {  // In order of increasing distance.
    if (d2 > square(radius)) break;
    process(i);
  }
  auto search = spatial.search(p);
  for (const auto [i, d2] : search | truncate(k)) process(i);  // The k nearest points.

  const PointSpatial spatial4(points, {.points_per_cell = 4.f});  // A finer grid, with fewer points per cell.
  // Only the nearest point, if within maxd; maxd is only a request, so the search may return farther points.
  auto search4 = spatial4.search(p, maxd);
  if (!ranges::empty(search4) && (*search4.begin()).d2 <= square(maxd)) process((*search4.begin()).id);
}
#endif

namespace hh {

// Spatial data structure over an array of points within the unit cube, for efficient queries of the points nearest
// to a given point (see search()); the ids of the points are their indices in the array.  It is a uniform grid of
// gn^3 cells, of which only the occupied cells are stored, in a hashed map; but if the points are too nonuniform for
// a grid (e.g., a dense cluster amid sparse points), it is instead a kd-tree, which is searched best-first.  The
// points are copied.
class PointSpatial : noncopyable {
 public:
  struct Options {
    float points_per_cell{16.f};  // Desired mean number of points in the occupied cells (see grid_resolution()).
    int verbose{1};               // 0=quiet; 1=default (report the use of a kd-tree).
  };
  // Enter the points, choosing the representation.
  explicit PointSpatial(CArrayView<Point> points, Options options);
  ~PointSpatial() {
    for (const auto& cell : _map.values()) HH_SSTAT(Spspcelln, cell.num());
  }
  // Search for the points nearest to p, in order of increasing distance; the search is lazy, so that each step does
  // only the work needed to find the next nearest point.  The maxdis is only a request; the search may return points
  // that lie farther.  Usage:
  //   for (const auto [id, d2] : spatial.search(p)) ...  // The bindings are by value (a prvalue Result).
  //   auto search = spatial.search(p);  // A named search may be piped, e.g. "search | truncate(k)".
  class Search;
  [[nodiscard]] Search search(const Point& p, float maxdis = 10.f) const;

  // Returns a grid resolution for which the cells occupied by the points hold about points_per_cell points on
  // average.  Because the occupancy is measured, this adapts to points that sample a surface (whose occupied cells
  // grow as gn^2) rather than fill a volume (gn^3).
  [[nodiscard]] static int grid_resolution(CArrayView<Point> points, float points_per_cell = 16.f);

 private:
  using Ind = Vec3<int>;
  static constexpr int k_max_gn = 1023;  // 10 bits per coordinate (see encode()).
  struct Entry {
    int id;
    Point p;
  };
  int _gn;                      // The grid size.
  float _gni;                   // 1.f / _gn
  Map<int, Array<Entry>> _map;  // Encoded cell indices -> entries in the cell.
  // The kd-tree, used instead of the grid if the points are too nonuniform: a median split of the widest extent of
  // each node's points, down to leaves of at most k_kd_leaf_size points.
  static constexpr int k_kd_leaf_size = 16;
  struct KdNode {
    Vec3<float> lo, hi;  // Bounding box of the points of the subtree.
    int a, b;            // Range of these points in _kd_entries.
    int l, r;            // Indices of the children, or -1 for a leaf.
  };
  Array<KdNode> _kd_nodes;   // Empty unless the representation is a kd-tree (whose root is at index 0).
  Array<Entry> _kd_entries;  // The points, ordered as in the leaves of the kd-tree.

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
  // Returns true if more than a quarter of the points lie in cells holding over 8 times points_per_cell points (and
  // over 64), which make the searches costly, because the points are too nonuniform for a uniform grid.
  [[nodiscard]] bool has_too_many_points_in_overfull_cells(float points_per_cell) const;
  [[nodiscard]] bool is_kdtree() const { return _kd_nodes.num() > 0; }
  void build_kdtree(CArrayView<Point> points);
  int build_kd_node(int a, int b);  // Returns the index of the node.
};

// The search returned by PointSpatial::search().
class PointSpatial::Search : noncopyable {
 public:
  ~Search() {
    HH_SSTAT(Sssncellsv, _ncellsv);
    HH_SSTAT(Sssnelemsv, _nelemsv);
  }
  struct Result {
    int id;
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
  // Built-in storage of the priority queue, which avoids heap allocation in most searches.
  static constexpr int k_inline_capacity = 256;
  const PointSpatial& _spatial;
  const Point _pcenter;
  const float _maxdis;
  Result _result{};
  bool _done{false};
  // The ids of the entered points, ordered by squared distance; for a kd-tree, it holds instead the indices of
  // entries, and also nodes as -(node index + 1), keyed by the squared distance to their box.
  PriorityQueue<int, k_inline_capacity> _pq;
  int _pq_capacity{k_inline_capacity};
  Vec2<Ind> _ssi;      // Search space indices (extents).
  float _disbv2{0.f};  // Squared distance to the search space boundary.
  int _axis{-1};       // Axis to expand next.
  int _dir{-1};        // Direction in which to expand next (0, 1).
  int _ncellsv{0};     // Number of grid cells (or kd-tree nodes) visited.
  int _nelemsv{0};     // Number of points entered into the queue.

  Search(const PointSpatial& spatial, const Point& p, float maxdis);
  [[nodiscard]] const Result& current() const { return _result; }
  void advance();  // Set _result to the next closest point, or set _done.
  void advance_kdtree();
  [[nodiscard]] float box_dist2(int node_index) const;
  void reserve_for(int num_more);
  void consider(const Ind& ci);
  void get_closest_next_cell();
  void expand_search_space();
};

//----------------------------------------------------------------------------

inline PointSpatial::PointSpatial(CArrayView<Point> points, Options options)
    : _gn(grid_resolution(points, options.points_per_cell)), _gni(1.f / _gn) {
  assertx(_gn > 0 && _gn <= k_max_gn);
  for_int(i, points.num()) _map[encode(indices_from_point(points[i]))].push(Entry{i, points[i]});
  if (has_too_many_points_in_overfull_cells(options.points_per_cell)) {
    if (options.verbose >= 1)
      showdf("PointSpatial: the %d points are too nonuniform for a grid (gn=%d); using a kd-tree\n", points.num(),
             _gn);
    _map.clear();
    build_kdtree(points);
  }
}

inline void PointSpatial::build_kdtree(CArrayView<Point> points) {
  _kd_entries.init(points.num());
  for_int(i, points.num()) _kd_entries[i] = Entry{i, points[i]};
  _kd_nodes.reserve(4 * points.num() / k_kd_leaf_size + 2);
  build_kd_node(0, points.num());
}

inline int PointSpatial::build_kd_node(int a, int b) {
  const int node_index = _kd_nodes.num();
  KdNode node{Vec3<float>(BIGFLOAT, BIGFLOAT, BIGFLOAT), Vec3<float>(-BIGFLOAT, -BIGFLOAT, -BIGFLOAT), a, b, -1, -1};
  for (int i = a; i < b; i++)
    for_int(c, 3) node.lo[c] = min(node.lo[c], _kd_entries[i].p[c]), node.hi[c] = max(node.hi[c], _kd_entries[i].p[c]);
  _kd_nodes.push(node);
  if (b - a <= k_kd_leaf_size) return node_index;
  int axis = 0;
  for_int(c, 3) if (node.hi[c] - node.lo[c] > node.hi[axis] - node.lo[axis]) axis = c;
  const int m = (a + b) / 2;
  // Break ties by id, so that the tree does not depend on the implementation of nth_element().
  ranges::nth_element(_kd_entries.begin() + a, _kd_entries.begin() + m, _kd_entries.begin() + b, {},
                      [axis](const Entry& e) { return std::pair(e.p[axis], e.id); });
  const int l = build_kd_node(a, m);
  const int r = build_kd_node(m, b);
  _kd_nodes[node_index].l = l, _kd_nodes[node_index].r = r;
  return node_index;
}

inline PointSpatial::Search PointSpatial::search(const Point& p, float maxdis) const {
  return Search(*this, p, maxdis);
}

inline int PointSpatial::grid_resolution(CArrayView<Point> points, float points_per_cell) {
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
    // If the finer cells barely separate the points (e.g., ones that coincide), refining further would only make the
    // grid sparser; keep the coarser resolution.
    if (new_gn > gn && new_occupancy > .9f * occupancy) break;
    if (new_occupancy != occupancy)
      dim = clamp(std::log(occupancy / new_occupancy) / std::log(float(new_gn) / float(gn)), 1.f, 3.f);
    gn = new_gn, occupancy = new_occupancy;
  }
  return gn;
}

inline bool PointSpatial::has_too_many_points_in_overfull_cells(float points_per_cell) const {
  int num_points = 0, num_in_overfull_cells = 0;
  for (const auto& cell : _map.values()) {
    num_points += cell.num();
    if (cell.num() > max(8.f * points_per_cell, 64.f)) num_in_overfull_cells += cell.num();
  }
  return num_in_overfull_cells > num_points / 4;
}

inline PointSpatial::Search::Search(const PointSpatial& spatial, const Point& p, float maxdis)
    : _spatial(spatial), _pcenter(p), _maxdis(maxdis) {
  if (_spatial.is_kdtree()) {
    _pq.enter(-1, box_dist2(0));  // The root node.
    advance();
    return;
  }
  const Ind ci = _spatial.indices_from_point(_pcenter);
  assertx(_spatial.indices_inbounds(ci));
  for_int(i, 2) _ssi[i] = ci;
  consider(ci);
  get_closest_next_cell();
  advance();  // Compute the closest point, so that begin() and empty() need not do any work.
}

inline void PointSpatial::Search::advance() {
  if (_spatial.is_kdtree()) return advance_kdtree();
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

// The best-first search of the kd-tree: a node popped from the queue enters its children (or its points).
inline void PointSpatial::Search::advance_kdtree() {
  for (;;) {
    if (_pq.empty()) return void(_done = true);
    const float dis2 = _pq.min_priority();
    const int value = _pq.remove_min();
    if (value >= 0) return void(_result = {_spatial._kd_entries[value].id, dis2});
    const KdNode& node = _spatial._kd_nodes[-value - 1];
    _ncellsv++;
    if (node.l < 0) {
      reserve_for(node.b - node.a);
      for (int e = node.a; e < node.b; e++) _pq.enter(e, dist2(_pcenter, _spatial._kd_entries[e].p));
      _nelemsv += node.b - node.a;
    } else {
      reserve_for(2);
      _pq.enter(-(node.l + 1), box_dist2(node.l));
      _pq.enter(-(node.r + 1), box_dist2(node.r));
    }
  }
}

inline float PointSpatial::Search::box_dist2(int node_index) const {
  const KdNode& node = _spatial._kd_nodes[node_index];
  float d2 = 0.f;
  for_int(c, 3) {
    const float q = _pcenter[c];
    const float a = q < node.lo[c] ? node.lo[c] - q : q > node.hi[c] ? q - node.hi[c] : 0.f;
    d2 += square(a);
  }
  return d2;
}

inline void PointSpatial::Search::reserve_for(int num_more) {
  const int num = _pq.num() + num_more;
  if (num > _pq_capacity) {
    // Grow the storage in large steps, because repeated reallocations contend for the heap in parallel searches.
    _pq_capacity = max(2 * num, 1024);
    _pq.reserve(_pq_capacity);
  }
}

inline void PointSpatial::Search::consider(const Ind& ci) {
  _ncellsv++;
  const auto* cell = _spatial.cell(ci);
  if (!cell) return;
  reserve_for(cell->num());
  for (const auto& e : *cell) _pq.enter(e.id, dist2(_pcenter, e.p));
  _nelemsv += cell->num();
}

inline void PointSpatial::Search::get_closest_next_cell() {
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

inline void PointSpatial::Search::expand_search_space() {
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
