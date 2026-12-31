// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_SPHEREPARAM_PLYEDITOR_H_
#define MESH_PROCESSING_PROGS_SPHEREPARAM_PLYEDITOR_H_

#include "libHh/Array.h"
#include "libHh/PlyMesh.h"

namespace hh {

// Local edits (edge splits and edge collapses) of a manifold triangle mesh stored in a PlyMesh, which is much
// smaller and faster to read and write than a GMesh.
//
// PlyEditor owns its mesh, and updates the adjacency with each split or collapse.  In contrast, PlyAdjacency (in
// libHh/PlyMeshOp.h) is a read-only snapshot of any mesh, which a change of the faces invalidates; PlyEditor uses
// it once, to initialize its own adjacency.
//
// The mesh must be manifold and have only triangles.  It may have boundaries, but not at the edges that are split
// or collapsed.
//
// Corner k = 3 * f + j is the corner j of face f, and also denotes the half-edge from its vertex to the vertex of
// the next corner of f.  New elements are appended, and removed ones are only marked, so the indices remain valid
// until finish().
class PlyEditor : noncopyable {
 public:
  explicit PlyEditor(PlyMesh ply);  // Die if the mesh is not a manifold triangle mesh.
  // Remove the marked elements (and the attributes of the edges that no longer exist), and return the mesh.  Its
  // wedges are not yet regrouped; see canonicalize() in PlyMeshOp.h.
  [[nodiscard]] PlyMesh finish();

  // The numbers of vertices and faces include the removed ones.
  [[nodiscard]] int num_vertices() const { return _vertex_corner.num(); }
  [[nodiscard]] int num_faces() const { return _face_removed.num(); }
  [[nodiscard]] bool is_removed_vertex(int v) const { return _vertex_corner[v] < 0; }
  [[nodiscard]] bool is_removed_face(int f) const { return _face_removed[f]; }

  [[nodiscard]] static int face(int k) { return k / 3; }
  [[nodiscard]] static int next(int k) { return k % 3 == 2 ? k - 2 : k + 1; }
  [[nodiscard]] static int prev(int k) { return k % 3 == 0 ? k + 2 : k - 1; }
  [[nodiscard]] int vertex(int k) const { return _ply._wedge_vertex[_ply._face_vertices[k]]; }
  // Returns the vertex at the destination of half-edge k, i.e., that of the next corner.
  [[nodiscard]] int dest_vertex(int k) const { return vertex(next(k)); }
  // Returns the opposite half-edge, or -1 if half-edge k is on a boundary.
  [[nodiscard]] int opp(int k) const { return _opp[k]; }
  // Returns whichever of the two half-edges k and opp(k) goes from the smaller to the larger vertex index, or k if
  // the edge is on a boundary.
  [[nodiscard]] int canonical_half_edge(int k) const {
    return _opp[k] < 0 || vertex(k) < dest_vertex(k) ? k : _opp[k];
  }
  [[nodiscard]] bool is_boundary_vertex(int v) const { return _opp[prev(corners(v)[0])] < 0; }
  [[nodiscard]] Vec3<int> triangle_vertices(int f) const {
    return V(vertex(3 * f + 0), vertex(3 * f + 1), vertex(3 * f + 2));
  }
  // Returns the corners of vertex v, clockwise (starting at the boundary, if any).
  [[nodiscard]] InlinedArray<int, 10> corners(int v) const;
  // Returns the vertices adjacent to vertex v.
  [[nodiscard]] InlinedArray<int, 10> neighbors(int v) const;

  // Split the interior edge of half-edge k (from v1 to v2) at a new vertex, whose position, normal, rgb, and uv
  // are interpolated with weight frac1 for v1, separately on the two sides of the edge if these have different
  // wedges.  The two faces are replaced by four new faces with the same attributes.  Returns the new vertex.
  int split_edge(int k, float frac1);
  // Returns true if neither vertex of the edge of k is on a boundary, and its collapse would not duplicate an edge.
  [[nodiscard]] bool legal_edge_collapse(int k) const;
  // Collapse the edge of k into vertex(k), which moves to its midpoint; dest(k) is removed.  Each attribute that
  // is unique at both vertices keeps its value at vertex(k); otherwise, each remaining face keeps its own values,
  // so that it does not get the value of another chart.
  void collapse_edge(int k);
  // Give corner k its own copy of its wedge; returns that new wedge.
  int unshare_wedge(int k);

  // The mesh, of which the caller may only modify the wedge attributes.
  [[nodiscard]] PlyMesh& ply() { return _ply; }

 private:
  PlyMesh _ply;               // Its arrays _wedge_vertex, _vertex_labels, and _face_labels are present.
  Array<int> _opp;            // For each corner.
  Array<int> _vertex_corner;  // For each vertex, one of its corners, or -1 if it is removed.
  Array<bool> _face_removed;
  int _max_vertex_label;
  int _max_face_label;

  int add_interpolated_wedge(int w1, int w2, float frac1, int v);
  int add_face(int source_face, const Vec3<int>& wedges);
  void link(int k1, int k2) {  // Make k1 and k2 opposite half-edges, or make k1 a boundary if k2 == -1.
    _opp[k1] = k2;
    if (k2 >= 0) _opp[k2] = k1;
  }
};

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_SPHEREPARAM_PLYEDITOR_H_
