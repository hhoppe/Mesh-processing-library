// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_
#define MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_

#include "libHh/Bbox.h"
#include "libHh/Facedistance.h"
#include "libHh/GMesh.h"
#include "libHh/Parallel.h"
#include "libHh/Timer.h"
#include "libHh/Vector4.h"

#if 0
{
  const TriangleBvh bvh(mesh);
  const auto [f, bary, clp, d2] = bvh.search(p);
}
#endif

namespace hh {

// Bounding volume hierarchy over the triangles of a mesh, for fast closest-triangle queries from arbitrary points.
// Unlike the uniform grid of MeshSearch, it adapts to the density of the triangles, and it remains fast for points
// that are far from the mesh.  The mesh must not be modified during the lifetime of the hierarchy.
// MeshSearch uses it for its global searches.
// It is a complete binary tree: the children of node i are nodes 2 * i and 2 * i + 1, the root is node 1, and the node
// at offset j within level l spans the triangles [j * n / 2^l, (j + 1) * n / 2^l).
class TriangleBvh : noncopyable {
 public:
  explicit TriangleBvh(const GMesh& mesh) : _num(mesh.num_faces()) {
    HH_STIMER("__trianglebvh_build");
    const int n = _num;
    const Array<Face> faces(mesh.faces());
    while ((n >> _depth) > k_max_leaf_triangles) _depth++;
    struct Entry {
      Point center;
      int index;
    };
    Array<Entry> entries(n);
    parallel_for(range(n), [&](const int i) {
      const Bbox bbox{mesh.triangle_points(faces[i])};
      entries[i] = {interp(bbox[0], bbox[1]), i};
    });
    for_int(level, _depth) {
      const uint64_t cycles_per_elem = uint64_t(n >> level) * 20;
      parallel_for({.cycles_per_elem = cycles_per_elem}, range(1 << level), [&](const int j) {
        ArrayView<Entry> subentries = entries.slice(node_begin(level, j), node_begin(level, j + 1));
        const Bbox bbox{subentries | views::transform([](const Entry& entry) { return entry.center; })};
        const int axis = arg_max(bbox[1] - bbox[0]);
        const int middle = node_begin(level + 1, 2 * j + 1) - node_begin(level, j);
        std::nth_element(subentries.begin(), subentries.begin() + middle, subentries.end(),
                         [&](const Entry& a, const Entry& b) { return a.center[axis] < b.center[axis]; });
      });
    }
    _triangles.init(n);
    parallel_for(range(n), [&](const int i) {
      const Face f = faces[entries[i].index];
      _triangles[i] = {mesh.triangle_points(f), f};
    });
    _nodes.init(2 << _depth);
    parallel_for(range(1 << _depth), [&](const int j) {
      Bbox<float, 3> bbox;
      for_intL(i, node_begin(_depth, j), node_begin(_depth, j + 1)) {
        for (const Point& p : _triangles[i].points) bbox.union_with(p);
      }
      _nodes[(1 << _depth) + j] = {to_vector4(bbox[0]), to_vector4(bbox[1])};
    });
    for (int node = (1 << _depth) - 1; node >= 1; --node) {
      const Node& child0 = _nodes[2 * node];
      const Node& child1 = _nodes[2 * node + 1];
      _nodes[node] = {min(child0.low, child1.low), max(child0.high, child1.high)};
    }
  }

  struct Result {
    Face face;  // It is nullptr if no triangle lies closer than the max_d2 of search().
    Bary bary;
    Point clp;  // The closest point on the triangle.
    float d2;   // The squared distance from the query point to clp.
  };
  // Find the triangle closest to point p, among those whose squared distance is less than max_d2.  Among equidistant
  // triangles, the result is deterministic but arbitrary.  (Seeding the search with the triangle of a nearby query
  // was measured to be slower: the closest-first descent already finds the closest triangle quickly.)
  [[nodiscard]] Result search(const Point& p, float max_d2 = BIGFLOAT) const {
    Result result{nullptr, Bary{}, Point{}, max_d2};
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

 private:
  static constexpr int k_max_leaf_triangles = 4;
  struct Triangle {
    Vec3<Point> points;
    Face face;
  };
  struct Node {
    Vector4 low, high;  // Bounding box, with zero fourth coordinates.
  };
  const int _num;
  int _depth{0};
  Array<Triangle> _triangles;
  Array<Node> _nodes;

  [[nodiscard]] static Vector4 to_vector4(const Point& p) { return Vector4(V(p[0], p[1], p[2], 0.f)); }
  [[nodiscard]] int node_begin(int level, int j) const { return int((int64_t{j} * _num) >> level); }
  [[nodiscard]] float node_dist2(const Vector4& p4, int node) const {
    const Node& n = _nodes[node];
    return mag2(max(max(n.low - p4, p4 - n.high), Vector4(0.f)));
  }
};

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_TRIANGLEBVH_H_
