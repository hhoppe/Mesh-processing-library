// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_PLYMESHOP_H_
#define MESH_PROCESSING_LIBHH_PLYMESHOP_H_

#include "libHh/Array.h"
#include "libHh/PlyMesh.h"

// Adjacency of a PlyMesh, and conversion to the form that GMesh::to_ply() would produce, for programs that modify a
// PlyMesh directly rather than through a GMesh.  As in PlyMesh, a "wedge" is a PLY vertex, a "vertex" is a mesh
// vertex, and a "corner" is an index into PlyMesh::_face_vertices.
//
// PlyAdjacency is a read-only snapshot of the adjacency of any mesh, including one with polygons, boundaries, and
// non-manifold vertices.  Changing the faces invalidates it.  (See progs/SphereParam/PlyEditor.h for local edits that
// update the adjacency of a manifold triangle mesh.)

namespace hh {

// For each vertex v, a list [v] of its wedges or corners, in increasing order.
class VertexLists {
 public:
  [[nodiscard]] static VertexLists wedges(const PlyMesh& ply);
  [[nodiscard]] static VertexLists corners(const PlyMesh& ply);
  [[nodiscard]] int num() const { return _start.num() - 1; }  // Number of vertices.
  [[nodiscard]] CArrayView<int> operator[](int v) const { return _elements.slice(_start[v], _start[v + 1]); }

 private:
  Array<int> _start;     // The list of vertex v is _elements[_start[v] .. _start[v + 1]).
  Array<int> _elements;  // The concatenated lists.
};

// Remove the elements that GMesh::from_ply() would skip (with the same warnings):
// - the illegal faces, i.e., in order, each face with fewer than 3 vertices, a repeated vertex, or a directed edge
//   already used by an earlier kept face; and
// - the listed edges (PlyMesh::_edge_vertices) that are not in the remaining faces.
void remove_illegal_elements(PlyMesh& ply);

// The adjacency of the faces of a mesh `ply` across their edges.
//
// A corner k is an index into ply._face_vertices; in a mesh of triangles, k = 3 * f + j is the corner j of face f.
// It also denotes a half-edge: the directed edge of its face from its vertex to the vertex of the next corner.
//
// The adjacency is computed at construction, and keeps a reference to the mesh.  It becomes invalid if faces are
// added, removed, reordered, or reversed.  It remains valid if a corner is made to refer to another wedge (a modified
// value in ply._face_vertices), even one of another vertex, as when splitting a vertex.
class PlyAdjacency : noncopyable {
 public:
  // If a half-edge has several opposites, because several faces share the same directed edge (see
  // remove_illegal_elements()), an arbitrary one of them is chosen.
  explicit PlyAdjacency(const PlyMesh& ply);
  [[nodiscard]] const PlyMesh& ply() const { return _ply; }
  [[nodiscard]] int num_corners() const { return _opp.num(); }
  // Returns the opposite half-edge (in the face across the edge), or -1 if half-edge k is on a boundary.
  [[nodiscard]] int opp(int k) const { return _opp[k]; }
  // Returns the face of corner k.
  [[nodiscard]] int face(int k) const { return all_triangles() ? k / 3 : _corner_face[k]; }
  // Returns the next corner (counterclockwise) in the face of corner k.
  [[nodiscard]] int next(int k) const {
    if (all_triangles()) return k % 3 == 2 ? k - 2 : k + 1;
    const int f = _corner_face[k];
    return k + 1 < _ply._face_start[f + 1] ? k + 1 : _ply._face_start[f];
  }
  // Returns the previous corner in the face of corner k.
  [[nodiscard]] int prev(int k) const {
    if (all_triangles()) return k % 3 == 0 ? k + 2 : k - 1;
    const int f = _corner_face[k];
    return k > _ply._face_start[f] ? k - 1 : _ply._face_start[f + 1] - 1;
  }
  // Returns the vertex of corner k, i.e., the origin of half-edge k.
  [[nodiscard]] int vertex(int k) const { return _ply.mesh_vertex(_ply._face_vertices[k]); }
  // Returns the vertex at the destination of half-edge k, i.e., that of the next corner.
  [[nodiscard]] int dest_vertex(int k) const { return vertex(next(k)); }
  // Returns the corner of the same vertex in the next face clockwise, or -1 at a boundary (as Mesh::clw_corner()).
  [[nodiscard]] int clw_corner(int k) const { return _opp[k] >= 0 ? next(_opp[k]) : -1; }
  // Returns the corner of the same vertex in the next face counterclockwise, or -1 at a boundary.
  [[nodiscard]] int ccw_corner(int k) const { return _opp[prev(k)]; }
  // Returns the opposite half-edges of all the corners, leaving the adjacency unusable.
  [[nodiscard]] Array<int> release_opp() { return std::move(_opp); }

 private:
  const PlyMesh& _ply;
  Array<int> _opp;          // For each corner.
  Array<int> _corner_face;  // The face of each corner, or empty if all the faces are triangles.
  [[nodiscard]] bool all_triangles() const { return _corner_face.empty(); }
};

// Order and merge the wedges as GMesh::to_ply() does.  If keep_wedges, it keeps the wedges used by faces in their
// order, followed by one wedge for each isolated vertex.  Otherwise, each new wedge is a maximal run of corners around
// a vertex that are contiguous across edges whose two endpoints each have the same attributes in the two adjacent
// faces, created at the first corner of its run in the face order, and the new wedges are ordered by vertex and then
// by creation.  In both cases, the other wedges are dropped.  The adjacency is that of the mesh, or nullptr if
// unknown.
void order_wedges(PlyMesh& ply, bool keep_wedges, const PlyAdjacency* adjacency = nullptr);

// Transform the mesh into the form that GMesh::to_ply() would produce from GMesh::from_ply(ply); see order_wedges().
void canonicalize(PlyMesh& ply, bool keep_wedges, const PlyAdjacency* adjacency = nullptr);

// Pack two integers into a hash key, e.g. for a Set of directed edges (v0, v1).
[[nodiscard]] inline uint64_t pack_int_pair(int i0, int i1) { return (uint64_t(uint32_t(i0)) << 32) | uint32_t(i1); }

// Read a mesh file in any of the supported formats: PLY, OBJ, or a text mesh file (*.m), possibly compressed (*.gz).
// A PLY file is read as is.  For the others, the result is that of GMesh::read() and GMesh::to_ply(), but an OBJ file
// (named *.obj or *.obj.gz) is read without a GMesh, which is much faster and needs much less memory.
[[nodiscard]] PlyMesh read_mesh_as_ply(const string& filename);

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_PLYMESHOP_H_
