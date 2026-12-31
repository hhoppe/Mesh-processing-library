// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_WORKMESH_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_WORKMESH_H_

#include "libHh/Array.h"
#include "libHh/Bbox.h"
#include "libHh/PMesh.h"

namespace hh {

struct PlyMesh;
struct RawMesh;  // Defined in MeshInput.cpp.

// An edge, identified by the face f and the index j of the face corner opposite the edge, i.e., the edge between
// the face corners mod3(j + 1) and mod3(j + 2), across which lies the face opp_face(f, j).
struct EdgeHandle {
  int f;
  int j;
};

using MCorner = PmCorner;

// The mesh being simplified: an AWMesh in which removed faces and wedges are tombstoned rather than deleted, plus
// per-vertex information.  It is created only by its own members (read() or the explicit constructors), which
// establish its invariants.  Its members write(), write_ply(), extract_gmesh(), ok(), and read() hide those of
// WMesh and AWMesh, which would ignore the removed faces or not establish the invariants.
class WorkMesh : public AWMesh {
 public:
  WorkMesh() = default;
  // Take a complete AWMesh (_opp.num() == 3 * _faces.num()), keeping its _opp; a mesh built from scratch is passed as
  // AWMesh(std::move(wmesh)), and a PMeshIter, which stays in use, is copied as AWMesh(pmi).  The vertex and face ids
  // become the indices plus one.  The wedge normals are normalized, as when reading a file; die if one is zero, since
  // such a mesh could not be simplified.
  explicit WorkMesh(AWMesh&& awmesh, const PMeshInfo& pminfo);
  // As if gmesh.to_ply() were written to a PLY file and read (so rgb is quantized to 8 bits, and the vertex and face
  // ids become their ordinals plus one).
  explicit WorkMesh(const GMesh& gmesh);
  // Read the rest of a mesh file, after GMeshInput has read its header (the leading '#' lines of a .m file, or the
  // given lines through "end_header" of a PLY file), including adjacency, normals, wedges, and materials.  The mesh
  // must be empty.
  void read(std::istream& is, CArrayView<string> ply_header_lines);

  static constexpr uchar k_vflag_removed = 1;
  static constexpr uchar k_vflag_global = 2;
  static constexpr uchar k_vflag_boundary = 4;  // Set by build_vertex_adjacency(); kept by collapses.
  static constexpr int k_face_removed = -2;     // Value of _faces[f].wedges[0] for a removed face.

  Array<int> _someface;            // For each vertex, some live adjacent face; -1 if the vertex is removed.
  Array<uchar> _vflags;            // For each vertex, a combination of k_vflag_*.
  Array<int> _vertex_original_id;  // For each vertex, its 1-based id in the .m file (or ordinal + 1 in a .ply file).
  Array<int> _face_original_id;    // For each face, its 1-based id in the .m file (or ordinal + 1 in a .ply file).
  bool _has_rgb{false};
  bool _has_uv{false};

  [[nodiscard]] bool face_alive(int f) const { return _faces[f].wedges[0] != k_face_removed; }
  [[nodiscard]] bool vertex_alive(int v) const { return !(_vflags[v] & k_vflag_removed); }
  [[nodiscard]] int vertex(int f, int j) const { return _wedges[_faces[f].wedges[j]].vertex; }
  [[nodiscard]] int num_live_faces() const;
  [[nodiscard]] int num_live_vertices() const;
  [[nodiscard]] Bbox<float, 3> bbox() const;  // Over the live vertices.
  [[nodiscard]] bool is_boundary_vertex(int v) const { return _vflags[v] & k_vflag_boundary; }
  [[nodiscard]] int degree(int v) const;  // Number of adjacent edges.
  // Corners; also see the member functions corner(), ccw_corner(), and clw_corner() of AWMesh.
  [[nodiscard]] int corner_vertex(MCorner c) const { return vertex(c.f, c.j); }
  [[nodiscard]] int corner_wedge(MCorner c) const { return _faces[c.f].wedges[c.j]; }
  [[nodiscard]] static MCorner ccw_face_corner(MCorner c) { return MCorner{c.f, mod3(c.j + 1)}; }
  [[nodiscard]] static MCorner clw_face_corner(MCorner c) { return MCorner{c.f, mod3(c.j + 2)}; }
  // Returns the face across the edge (a, b) from face f, or -1 if f < 0 or the edge is a boundary.
  [[nodiscard]] int face_across(int f, int a, int b) const;
  // Returns true if the vertex v has more than one wedge.
  [[nodiscard]] bool vertex_has_multiple_wedges(int v) const;

  // As AWMesh::ccw_faces() and ccw_vertices(), but without the clw walk to find the start for an interior vertex.
  // The range ccw_corners() has the corner of v in each of these faces.
  struct WVC_sentinel {
    int _stopf;
  };
  struct WVC_iterator {
    using iterator_concept = std::forward_iterator_tag;
    using value_type = MCorner;
    using difference_type = std::ptrdiff_t;
    const WorkMesh* _mesh{};
    MCorner _c;
    bool _beg{};
    [[nodiscard]] bool operator==(const WVC_iterator& rhs) const { return _c.f == rhs._c.f && _beg == rhs._beg; }
    [[nodiscard]] bool operator==(WVC_sentinel s) const { return !_beg && _c.f == s._stopf; }
    [[nodiscard]] MCorner operator*() const noexcept { return _c; }
    WVC_iterator& operator++() {
      _beg = false;
      _c = _mesh->ccw_corner(_c);
      return *this;
    }
    WVC_iterator operator++(int) {
      auto t = *this;
      ++*this;
      return t;
    }
  };
  struct WVC_range : std::ranges::view_interface<WVC_range> {
    const WorkMesh* _mesh;
    MCorner _start;
    int _stopf;
    [[nodiscard]] WVC_iterator begin() const noexcept { return WVC_iterator{_mesh, _start, true}; }
    [[nodiscard]] WVC_sentinel end() const noexcept { return WVC_sentinel{_stopf}; }
  };
  [[nodiscard]] MCorner start_corner(int v, int f) const {
    MCorner c = corner(v, f);
    if (is_boundary_vertex(v))
      while (const MCorner c2 = clw_corner(c)) c = c2;  // The most clw corner.
    return c;
  }
  [[nodiscard]] WVC_range ccw_corners(int v, int f) const {
    return WVC_range{{}, this, start_corner(v, f), is_boundary_vertex(v) ? k_undefined : f};
  }
  [[nodiscard]] auto ccw_faces(int v, int f) const {
    return ccw_corners(v, f) | views::transform([](MCorner c) { return c.f; });
  }
  struct WVV_iterator {
    using iterator_concept = std::forward_iterator_tag;
    using value_type = std::pair<int, int>;
    using difference_type = std::ptrdiff_t;
    WVV_iterator() = default;
    WVV_iterator(const WorkMesh& mesh, MCorner c) : _mesh(&mesh), _c(c) {
      _vv = mesh.vertex(c.f, mod3(c.j + 1));
      _stopv = _vv;
      _nextv = mesh.vertex(c.f, mod3(c.j + 2));
    }
    [[nodiscard]] bool operator==(const WVV_iterator& rhs) const { return _vv == rhs._vv && _c.f == rhs._c.f; }
    [[nodiscard]] bool operator==(std::default_sentinel_t) const { return _vv == k_undefined; }
    [[nodiscard]] std::pair<int, int> operator*() const noexcept { return std::pair{_vv, _c.f}; }
    WVV_iterator& operator++() {
      _vv = _nextv;
      _nextv = k_undefined;
      if (const MCorner c = _mesh->ccw_corner(_c)) {
        _c = c;
        if (const int v = _mesh->vertex(c.f, mod3(c.j + 2)); v != _stopv) _nextv = v;
      }
      return *this;
    }
    WVV_iterator operator++(int) {
      auto t = *this;
      ++*this;
      return t;
    }
    const WorkMesh* _mesh{};
    MCorner _c;
    int _vv{k_undefined}, _nextv{k_undefined}, _stopv{k_undefined};
  };
  struct WVV_range : std::ranges::view_interface<WVV_range> {
    const WorkMesh* _mesh;
    MCorner _start;
    [[nodiscard]] WVV_iterator begin() const noexcept { return WVV_iterator(*_mesh, _start); }
    [[nodiscard]] std::default_sentinel_t end() const noexcept { return {}; }
  };
  [[nodiscard]] WVV_range ccw_vertices(int v, int f) const { return WVV_range{{}, this, start_corner(v, f)}; }

  // Write the live mesh in the .m format, as MeshSimplify's write_mesh() does.
  void write(std::ostream& os) const;
  // Write the live mesh as a PLY file (binary unless PLY_BINARY=0), with one PLY vertex per wedge.
  void write_ply(std::ostream& os) const;
  // Returns the live mesh as a GMesh.
  [[nodiscard]] GMesh extract_gmesh() const;
  // Returns the live part of the mesh as a compact AWMesh: vertices ordered by original id, wedge i being the first
  // wedge of vertex i (for i < num_vertices) and the additional wedges following, and faces in their current order.
  [[nodiscard]] AWMesh compact_awmesh() const;
  // Returns a PMeshInfo describing the live mesh as the full mesh of a progressive mesh (with no vsplits).
  [[nodiscard]] PMeshInfo full_mesh_info() const;
  // Verify the invariants over the live faces and vertices.
  void ok() const;

 private:
  // Given a complete _opp, set _someface and the vertex flags (marking the vertices referenced by no face as
  // removed, with a warning).  Die on a vertex whose faces do not form a single fan.
  void build_vertex_adjacency();
  // Common to the reading paths: the wedges and vertex flags, both adjacencies, and the attributes of the wedges.
  void finish_reading(RawMesh& raw, CArrayView<Vector> ply_normals);
  // Used by read() and WorkMesh(const GMesh&).  If has_wids, the wedges of the mesh ply are preserved.
  void read_from_ply(PlyMesh ply, bool has_wids);
};

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_WORKMESH_H_
