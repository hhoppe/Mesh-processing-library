// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_
#define MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_

#include "libHh/Bbox.h"
#include "libHh/Facedistance.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"
#include "libHh/Parallel.h"
#include "libHh/Timer.h"
#include "libHh/Vector4.h"

#if 0
{
  const TriangleBvh bvh(mesh);
  const auto [f, bary, clp, d2] = bvh.search(p);
  if (const auto [f2, pint] = bvh.first_along_segment(p1, p2); f2) process(f2, pint);
}
#endif

namespace hh {

// Bounding volume hierarchy over the triangles of a mesh (or over a list of triangles, each associated with a mesh
// face), for fast closest-triangle queries from arbitrary points, and for the first intersection along a segment.
// Unlike the uniform grid of MeshSearch, it adapts to the density of the triangles, and it remains fast for points
// that are far from the mesh.  The mesh must not be modified during the lifetime of the hierarchy.
// MeshSearch uses it for its global searches.
// The type TFace identifies a face, with the value k_no_face for none.  It is usually hh::Face (see TriangleBvh
// below), but it can be an index, for a mesh that is not a GMesh, e.g. GeneralTriangleBvh<int, -1>.
template <typename TFace, TFace k_no_face> class GeneralTriangleBvh : noncopyable {
 public:
  struct Triangle {
    Vec3<Point> points;
    TFace face;
  };

  explicit GeneralTriangleBvh(const GMesh& mesh) requires std::same_as<TFace, Face>
      : GeneralTriangleBvh(triangles_of_mesh(mesh)) {}

  // Several triangles may be associated with the same face (e.g., the two triangles of a quadrilateral).
  explicit GeneralTriangleBvh(CArrayView<Triangle> triangles) {
    HH_STIMER("__trianglebvh_build");
    // The references to the triangles.  A long thin triangle whose box is much larger than the triangle (e.g., a
    // sliver oblique to the axes) is entered as several pieces, each with the box of its part within a slab, so
    // its boxes do not overlap those of many other triangles ("early split clipping", Ernst and Greiner, 2007).
    Array<int> first_ref(triangles.num() + 1);
    parallel_for({.cycles_per_elem = 60}, range(triangles.num()), [&](const int i) {  //
      first_ref[i + 1] = num_pieces(triangles[i].points);
    });
    first_ref[0] = 0;
    for_int(i, triangles.num()) first_ref[i + 1] += first_ref[i];
    _num = first_ref.last();
    const int n = _num;
    Array<Bbox<float, 3>> ref_boxes(n);
    Array<int> ref_triangle(n);
    parallel_for({.cycles_per_elem = 50}, range(triangles.num()), [&](const int i) {
      const Vec3<Point>& points = triangles[i].points;
      const int m = first_ref[i + 1] - first_ref[i];
      const Bbox bbox{points};
      const int axis = arg_max(bbox[1] - bbox[0]);
      for_int(k, m) {
        const int ref = first_ref[i] + k;
        ref_triangle[ref] = i;
        if (m == 1) {
          ref_boxes[ref] = bbox;
        } else {
          const float a = k == 0 ? bbox[0][axis] : interp(bbox[1][axis], bbox[0][axis], float(k) / m);
          const float b = k == m - 1 ? bbox[1][axis] : interp(bbox[1][axis], bbox[0][axis], float(k + 1) / m);
          ref_boxes[ref] = clipped_box(points, axis, a, b);
        }
      }
    });
    while ((n >> _depth) > k_max_leaf_triangles) _depth++;
    struct Entry {
      Point center;
      int index;
    };
    Array<Entry> entries(n);
    parallel_for({.cycles_per_elem = 5}, range(n), [&](const int i) {  //
      entries[i] = {interp(ref_boxes[i][0], ref_boxes[i][1]), i};
    });
    for_int(level, _depth) {
      const uint64_t cycles_per_elem = uint64_t(n >> level) * 30;
      parallel_for({.cycles_per_elem = cycles_per_elem}, range(1 << level), [&](const int j) {
        ArrayView<Entry> subentries = entries.slice(node_begin(level, j), node_begin(level, j + 1));
        const Bbox bbox{subentries | views::transform([](const Entry& entry) { return entry.center; })};
        const int axis = arg_max(bbox[1] - bbox[0]);
        const int middle = node_begin(level + 1, 2 * j + 1) - node_begin(level, j);
        ranges::nth_element(subentries, subentries.begin() + middle, {},
                            [axis](const Entry& entry) { return entry.center[axis]; });
      });
    }
    _triangles.init(n);  // A copy of the triangle of each reference, in the order of the leaves.
    parallel_for({.cycles_per_elem = 60}, range(n), [&](const int i) {  //
      _triangles[i] = triangles[ref_triangle[entries[i].index]];
    });
    _nodes.init(2 << _depth);
    parallel_for({.cycles_per_elem = 130}, range(1 << _depth), [&](const int j) {
      Bbox<float, 3> bbox;
      for_intL(i, node_begin(_depth, j), node_begin(_depth, j + 1)) bbox.union_with(ref_boxes[entries[i].index]);
      _nodes[(1 << _depth) + j] = {to_vector4(bbox[0]), to_vector4(bbox[1])};
    });
    for (int node = (1 << _depth) - 1; node >= 1; --node) {
      const Node& child0 = _nodes[2 * node];
      const Node& child1 = _nodes[2 * node + 1];
      _nodes[node] = {min(child0.low, child1.low), max(child0.high, child1.high)};
    }
    // Enlarge the boxes slightly, so that rounding errors in the box tests of first_along_segment() cannot exclude
    //  a box that the segment touches.
    const float pad = 1e-6f * max(max_abs_element(_nodes[1].low), max_abs_element(_nodes[1].high));
    const Vector4 pad4(pad, pad, pad, 0.f);
    for (Node& node : _nodes.slice(1, _nodes.num())) node = {node.low - pad4, node.high + pad4};
  }

  struct Result {
    TFace face;  // It is k_no_face if no triangle lies closer than the max_d2 of search().
    Bary bary;
    Point clp;  // The closest point on the triangle.
    float d2;   // The squared distance from the query point to clp.
  };
  // Find the triangle closest to point p, among those whose squared distance is less than max_d2.  Among
  // equidistant triangles, the result is deterministic but arbitrary.  (Seeding the search with the triangle of a
  // nearby query was measured to be slower: the closest-first descent already finds the closest triangle quickly.)
  [[nodiscard]] Result search(const Point& p, float max_d2 = BIGFLOAT) const {
    Result result{k_no_face, Bary{}, Point{}, max_d2};
    const Vector4 p4 = to_vector4(p);
    struct Pending {
      int node;
      float d2;
    };
    Vec<Pending, 32> stack;
    int num_stack = 0;
    int node = 1;
    for (;;) {
      if (node < (1 << _depth)) {
        Pending child0{2 * node, node_dist2(p4, 2 * node)};
        Pending child1{2 * node + 1, node_dist2(p4, 2 * node + 1)};
        if (child1.d2 < child0.d2) std::swap(child0, child1);  // Visit the closer child first.
        if (child1.d2 < result.d2) stack[num_stack++] = child1;
        if (child0.d2 < result.d2) {
          node = child0.node;
          continue;
        }
      } else {
        const int j = node - (1 << _depth);
        for_intL(i, node_begin(_depth, j), node_begin(_depth, j + 1)) {
          const auto proj = project_point_triangle(p, _triangles[i].points);
          if (proj.d2 < result.d2) result = {_triangles[i].face, proj.bary, proj.clp, proj.d2};
        }
      }
      do {
        if (!num_stack) return result;
        --num_stack;
      } while (stack[num_stack].d2 >= result.d2);
      node = stack[num_stack].node;
    }
  }

  struct SegmentResult {
    TFace face;  // It is k_no_face if the segment intersects no triangle.
    Point pint;  // The intersection point closest to p1.
  };
  // Find the first intersection of the segment (p1, p2) with the triangles, i.e., the one closest to p1.  The test
  // is watertight: a segment that crosses an edge or vertex shared by triangles intersects at least one of them.
  [[nodiscard]] SegmentResult first_along_segment(const Point& p1, const Point& p2) const {
    SegmentResult result{k_no_face, Point{}};
    const Vector vray = p2 - p1;
    const float vray2 = mag2(vray);
    if (!vray2) return result;
    // A zero component of vray gives a huge but finite inverse, so that its slab is either unbounded or empty.
    const Vector4 inv4(1.f / (vray[0] ? vray[0] : 1e-30f), 1.f / (vray[1] ? vray[1] : 1e-30f),
                       1.f / (vray[2] ? vray[2] : 1e-30f), 0.f);
    const Vector4 p4 = to_vector4(p1);
    const auto node_entry = [&](int node) {  // Parameter t of the entry of the segment into the box, or BIGFLOAT.
      const Vector4 ta = (_nodes[node].low - p4) * inv4, tb = (_nodes[node].high - p4) * inv4;
      const Vector4 tmin = min(ta, tb), tmax = max(ta, tb);
      const float tnear = max({tmin[0], tmin[1], tmin[2], 0.f});
      const float tfar = min({tmax[0], tmax[1], tmax[2], 1.f});
      return tnear <= tfar ? tnear : BIGFLOAT;
    };
    float tbest = BIGFLOAT;
    struct Pending {
      int node;
      float t;
    };
    Vec<Pending, 32> stack;
    int num_stack = 0;
    int node = 1;
    if (node_entry(node) == BIGFLOAT) return result;
    for (;;) {
      if (node < (1 << _depth)) {
        Pending child0{2 * node, node_entry(2 * node)};
        Pending child1{2 * node + 1, node_entry(2 * node + 1)};
        if (child1.t < child0.t) std::swap(child0, child1);  // Visit the nearer child first.
        if (child1.t < tbest) stack[num_stack++] = child1;
        if (child0.t < tbest) {
          node = child0.node;
          continue;
        }
      } else {
        const int j = node - (1 << _depth);
        for_intL(i, node_begin(_depth, j), node_begin(_depth, j + 1)) {
          if (const auto pint = intersect_segment_watertight(p1, p2, _triangles[i].points)) {
            if (const float t = dot(*pint - p1, vray) / vray2; t < tbest) {
              tbest = t;
              result = {_triangles[i].face, *pint};
            }
          }
        }
      }
      do {
        if (!num_stack) return result;
        --num_stack;
      } while (stack[num_stack].t >= tbest);
      node = stack[num_stack].node;
    }
  }

 private:
  static constexpr int k_max_leaf_triangles = 4;
  static constexpr int k_max_pieces = 16;
  struct Node {
    Vector4 low, high;  // Bounding box, with zero fourth coordinates.
  };
  int _num;  // Number of references to triangles.
  int _depth{0};
  Array<Triangle> _triangles;
  Array<Node> _nodes;

  // Number of pieces into which to split the triangle, based on the ratio of the surface area of its box to its
  // area, which ranges from about 4 to about 10 for a well-shaped triangle, depending on its orientation.  A lower
  // threshold would also split the mildly elongated triangles of meshes from scans, which did not speed up their
  // searches.
  [[nodiscard]] static int num_pieces(const Vec3<Point>& points) {
    const Bbox bbox{points};
    const Vector diagonal = bbox[1] - bbox[0];
    const float box_area = 2.f * (diagonal[0] * diagonal[1] + diagonal[1] * diagonal[2] + diagonal[2] * diagonal[0]);
    const float area = .5f * mag(cross(points[0], points[1], points[2]));
    const float ratio = box_area / max(area, 1e-30f);
    // The comparisons also handle a NaN ratio (one piece) and an infinite one (k_max_pieces).
    if (!(ratio >= 256.f)) return 1;
    return ratio >= 128.f * k_max_pieces ? k_max_pieces : int(ratio / 128.f);
  }

  // Box of the part of the triangle within the slab a <= p[axis] <= b.
  [[nodiscard]] static Bbox<float, 3> clipped_box(const Vec3<Point>& points, int axis, float a, float b) {
    Bbox<float, 3> bbox;
    for_int(i, 3) {
      const Point& p = points[i];
      const Point& q = points[mod3(i + 1)];
      if (p[axis] >= a && p[axis] <= b) bbox.union_with(p);
      for (const float plane : {a, b}) {
        if ((p[axis] < plane) != (q[axis] < plane)) {  // The edge crosses the plane.
          Point r = p + (q - p) * ((plane - p[axis]) / (q[axis] - p[axis]));
          r[axis] = plane;
          bbox.union_with(r);
        }
      }
    }
    return bbox;
  }

  [[nodiscard]] static Array<Triangle> triangles_of_mesh(const GMesh& mesh) {
    const Array<Face> faces(mesh.faces());
    Array<Triangle> triangles(faces.num());
    parallel_for({.cycles_per_elem = 100}, range(faces.num()), [&](const int i) {  //
      triangles[i] = {mesh.triangle_points(faces[i]), faces[i]};
    });
    return triangles;
  }
  [[nodiscard]] static Vector4 to_vector4(const Point& p) { return Vector4(p[0], p[1], p[2], 0.f); }
  [[nodiscard]] int node_begin(int level, int j) const { return int((int64_t{j} * _num) >> level); }
  [[nodiscard]] float node_dist2(const Vector4& p4, int node) const {
    const Node& n = _nodes[node];
    return mag2(max(max(n.low - p4, p4 - n.high), Vector4(0.f)));
  }

  // Intersection of the segment (p1, p2) with the triangle, if any.  The inside test is watertight, as in Woop,
  // Benthin, and Wald, "Watertight ray/triangle intersection", JCGT 2013: each vertex is projected along the
  // segment onto a plane perpendicular to it (identically for all the triangles sharing the vertex), and the edge
  // functions of the projected vertices are evaluated exactly in double precision, so that the triangles sharing
  // an edge or a vertex agree exactly on which side of it the segment passes.  The intersection point is that of
  // the segment with the plane of the triangle.
  [[nodiscard]] static std::optional<Point> intersect_segment_watertight(const Point& p1, const Point& p2,
                                                                         const Vec3<Point>& triangle) {
    const Vector vray = p2 - p1;
    const int kz = arg_max(abs(vray)), kx = mod3(kz + 1), ky = mod3(kz + 2);
    const float sx = vray[kx] / vray[kz], sy = vray[ky] / vray[kz];
    Vec3<Vec2<float>> q;  // Projected vertices.
    for_int(i, 3) {
      const Vector v = triangle[i] - p1;
      q[i] = V(v[kx] - sx * v[kz], v[ky] - sy * v[kz]);
    }
    // Each product of two floats is exact in double precision, so the sign of each edge function is exact.
    const auto edge_function = [&](int i, int j) {
      return double(q[i][0]) * double(q[j][1]) - double(q[i][1]) * double(q[j][0]);
    };
    const double e0 = edge_function(1, 2), e1 = edge_function(2, 0), e2 = edge_function(0, 1);
    const bool inside = (e0 >= 0. && e1 >= 0. && e2 >= 0.) || (e0 <= 0. && e1 <= 0. && e2 <= 0.);
    if (!inside || (e0 == 0. && e1 == 0. && e2 == 0.)) return {};  // (The segment lies in the triangle plane.)
    return intersect_segment_with_plane(p1, p2, plane_of_triangle(triangle));
  }
};

using TriangleBvh = GeneralTriangleBvh<Face, nullptr>;

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_
