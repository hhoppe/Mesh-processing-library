// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_SPATIAL_H_
#define MESH_PROCESSING_LIBHH_SPATIAL_H_

#include "libHh/Array.h"
#include "libHh/Geometry.h"
#include "libHh/Map.h"
#include "libHh/PriorityQueue.h"
#include "libHh/Stat.h"
#include "libHh/Univ.h"
#include "libHh/Vec.h"

namespace hh {

namespace details { class BaseSpatialSearch; }

// Spatial data structure (a uniform grid over the unit cube) for efficient queries like "closest_elements".
class Spatial : noncopyable {  // An abstract class.
 public:
  static constexpr int k_max_gn = 1023;  // 10 bits per coordinate.
  explicit Spatial(int gn) : _gn(gn), _gni(1.f / assertx(gn)) { assertx(_gn > 0 && _gn <= k_max_gn); }
  virtual ~Spatial() = default;
  virtual void clear() = 0;

 protected:
  friend details::BaseSpatialSearch;
  const int _gn;     // The grid size.
  const float _gni;  // 1.f / _gn

  using Ind = Vec3<int>;
  [[nodiscard]] bool inbounds(int i) const { return i >= 0 && i < _gn; }
  [[nodiscard]] bool indices_inbounds(const Ind& ci) const {
    return inbounds(ci[0]) && inbounds(ci[1]) && inbounds(ci[2]);
  }
  [[nodiscard]] int index_from_float(float fd) const;
  [[nodiscard]] float float_from_index(int i) const { return i * _gni; }
  [[nodiscard]] Ind indices_from_point(const Point& p) const {
    Ind ci;
    for_int(c, 3) ci[c] = index_from_float(p[c]);
    return ci;
  }
  [[nodiscard]] Point point_from_indices(const Ind& ci) const {
    Point p;
    for_int(c, 3) p[c] = float_from_index(ci[c]);
    return p;
  }
  [[nodiscard]] int encode(const Ind& ci) const { return (ci[0] << 20) | (ci[1] << 10) | ci[2]; }  // k_max_gn implied.
  [[nodiscard]] Ind decode(int en) const;

  // For BaseSpatialSearch:
  // Priority queue of the elements of a spatial search, ordered by distance.  Its built-in storage (1 KB) avoids
  // heap allocation in most searches, which enter tens of elements.
  using DistanceQueue = PriorityQueue<Univ, 64>;

  // Add elements from cell ci to priority queue with priority equal to distance from pcenter squared.
  virtual void add_cell(const Ind& ci, DistanceQueue& pq, const Point& pcenter) const = 0;

  virtual Univ pq_id(Univ pqe) const = 0;  // Given a pq entry, return the id.
};

namespace details {

class BasePointSpatial : public Spatial {
 public:
  explicit BasePointSpatial(int gn) : Spatial(gn) {}
  ~BasePointSpatial() override { BasePointSpatial::clear(); }
  void clear() override;
  // Die unless id != 0.
  void enter(Univ id, const Point* pp);   // Note: pp is not copied; no ownership is taken.
  void remove(Univ id, const Point* pp);  // Must exist, else die.
  void shrink_to_fit();                   // Often just fragments memory.

 private:
  void add_cell(const Ind& ci, DistanceQueue& pq, const Point& pcenter) const override;
  [[nodiscard]] Univ pq_id(Univ pqe) const override;
  struct Node {
    Univ id;
    const Point* p;
  };
  Map<int, Array<Node>> _map;  // Encoded cube index -> Array.
};

}  // namespace details

// Spatial data structure for point elements.
template <typename T> class PointSpatial : public details::BasePointSpatial {
 public:
  explicit PointSpatial(int gn) : BasePointSpatial(gn) {}
  void enter(T id, const Point* pp) { BasePointSpatial::enter(Conv<T>::e(id), pp); }
  void remove(T id, const Point* pp) { BasePointSpatial::remove(Conv<T>::e(id), pp); }
};

// Spatial data structure for point elements indexed by an integer.
class IPointSpatial : public Spatial {
 public:
  explicit IPointSpatial(int gridn, CArrayView<Point> arp);
  ~IPointSpatial() override { IPointSpatial::clear(); }
  void clear() override;

 private:
  void add_cell(const Ind& ci, DistanceQueue& pq, const Point& pcenter) const override;
  [[nodiscard]] Univ pq_id(Univ pqe) const override;

  const Point* _pp;
  Map<int, Array<int>> _map;  // Encoded cube index -> Array of point indices.
};

namespace details {

class BaseSpatialSearch : noncopyable {
 public:
  // The pmaxdis is only a request; you may get objects that lie farther.
  explicit BaseSpatialSearch(const Spatial* pspatial, const Point& p, float maxdis = 10.f);
  ~BaseSpatialSearch();
  struct Result {
    Univ id;
    float d2;  // Squared distance.
  };

  // Also the customization point for ranges::empty(), whose begin() == end() fallback requires a forward range.
  [[nodiscard]] bool empty() const noexcept { return _done; }

 protected:
  void advance();  // Set _result to the next closest element, or set _done.
  [[nodiscard]] const Result& current() const { return _result; }

 private:
  friend Spatial;
  Result _result{};
  bool _done{false};
  using Ind = Vec3<int>;
  const Spatial& _spatial;
  const Point _pcenter;
  float _maxdis;
  Spatial::DistanceQueue _pq;  // The pq of entries by distance.
  Vec2<Ind> _ssi;              // Search space indices (extents).
  float _disbv2{0.f};          // Distance to the search space boundary.
  int _axis{-1};               // Axis to expand next.
  int _dir{-1};                // Direction in which to expand next (0, 1).
  int _ncellsv{0};
  int _nelemsv{0};

  void get_closest_next_cell();
  void expand_search_space();
  void consider(const Ind& ci);
};

}  // namespace details

// Search for nearest element(s) from a given query point.
template <typename T> class SpatialSearch : public details::BaseSpatialSearch {
 public:
  SpatialSearch(const Spatial* pspatial, const Point& pp, float pmaxdis = 10.f)
      : BaseSpatialSearch(pspatial, pp, pmaxdis) {}
  struct Result {
    T id;
    float d2;  // Squared distance.
  };
  // Single-pass iteration in order of increasing distance: "for (const auto [id, d2] : ss) ...".
  // The bindings are by value because operator*() returns a prvalue Result (the Univ id is converted).
  using Iterator = CursorIterator<SpatialSearch>;
  [[nodiscard]] Iterator begin() noexcept { return Iterator(*this); }
  [[nodiscard]] std::default_sentinel_t end() const noexcept { return {}; }

 private:
  friend CursorIterator<SpatialSearch>;
  [[nodiscard]] Result current() const {
    const auto& [id, d2] = BaseSpatialSearch::current();
    return {Conv<T>::d(id), d2};
  }
};

//----------------------------------------------------------------------------

inline int Spatial::index_from_float(float fd) const {
  float f = fd;
  if (f < 0.f) {
    ASSERTX(f > -.01f);
    f = 0.f;
  }
  if (f >= .99999f) {
    ASSERTX(f < 1.01f);
    f = .99999f;
  }
  return int(f * _gn);
}

inline Spatial::Ind Spatial::decode(int en) const {
  Ind ci;
  // Note: k_max_gn implied here.
  ci[2] = en & ((1 << 10) - 1);
  en = en >> 10;
  ci[1] = en & ((1 << 10) - 1);
  en = en >> 10;
  ci[0] = en;
  return ci;
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_SPATIAL_H_
