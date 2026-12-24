// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/PlyMeshOp.h"

#include <cmath>       // NAN
#include <functional>  // std::function
#include <sstream>     // std::ostringstream

#include "libHh/GMesh.h"
#include "libHh/Timer.h"
using namespace hh;

namespace {

// Return a mesh with the given faces, and with one wedge per vertex.
PlyMesh create_mesh(int nv, CArrayView<Array<int>> faces) {
  PlyMesh ply;
  for_int(v, nv) ply._points.push(Point(float(v), float(v * v), 0.f));
  ply._face_start.push(0);
  for (const Array<int>& face : faces) {
    ply._face_vertices.push_array(face);
    ply._face_start.push(ply._face_vertices.num());
  }
  return ply;
}

// Return the contents of the mesh as an ASCII file.
string to_text(const PlyMesh& ply) {
  std::ostringstream oss;
  my_setenv("PLY_BINARY", "0");
  write_ply(oss, ply);
  return oss.str();
}

// Compare all the functions of PlyAdjacency with those of a Mesh with the same faces, whose vertices must be nice.
void check_adjacency(const string& name, const PlyMesh& ply) {
  const GMesh mesh = GMesh::from_ply(ply);
  const PlyAdjacency adj(ply);
  assertx(adj.num_corners() == ply._face_vertices.num());
  // Return the index of a corner of the Mesh, or -1 if it is nullptr.
  const auto index = [&](Corner c) {
    if (!c) return -1;
    const int f = mesh.face_id(mesh.corner_face(c)) - 1, v = mesh.vertex_id(mesh.corner_vertex(c)) - 1;
    for_intL(k, ply._face_start[f], ply._face_start[f + 1]) if (ply.mesh_vertex(ply._face_vertices[k]) == v) return k;
    assertnever("");
  };
  int num_boundary = 0;
  for_int(f, ply.num_faces()) for_intL(k, ply._face_start[f], ply._face_start[f + 1]) {
    const int v = ply.mesh_vertex(ply._face_vertices[k]);
    const Corner c = mesh.corner(mesh.id_vertex(v + 1), mesh.id_face(f + 1));
    assertx(index(c) == k);
    assertx(adj.face(k) == f && adj.vertex(k) == v);
    assertx(adj.next(k) == index(mesh.ccw_face_corner(c)));
    assertx(adj.prev(k) == index(mesh.clw_face_corner(c)));
    assertx(adj.clw_corner(k) == index(mesh.clw_corner(c)));
    assertx(adj.ccw_corner(k) == index(mesh.ccw_corner(c)));
    assertx(adj.dest_vertex(k) == adj.vertex(adj.next(k)));
    const int opp = adj.opp(k);
    if (opp < 0) {
      num_boundary++;
    } else {
      assertx(adj.opp(opp) == k && adj.vertex(opp) == adj.dest_vertex(k) && adj.dest_vertex(opp) == v);
    }
  }
  showf("%s: corners=%d boundary=%d\n", name.c_str(), adj.num_corners(), num_boundary);
}

void test_adjacency() {
  check_adjacency("tetrahedron", create_mesh(4, V(Array{0, 1, 2}, Array{0, 2, 3}, Array{0, 3, 1}, Array{1, 3, 2})));
  // An open fan of three triangles around vertex 0.
  check_adjacency("triangles", create_mesh(5, V(Array{0, 1, 2}, Array{3, 0, 2}, Array{3, 4, 0})));
  // A quad, a triangle, and a pentagon.
  const PlyMesh polygons = create_mesh(7, V(Array{0, 1, 2, 3}, Array{2, 1, 4}, Array{3, 2, 4, 5, 6}));
  check_adjacency("polygons", polygons);
  SHOW(PlyAdjacency(polygons).release_opp());
  // A seam: two triangles that share the edge of vertices (1, 2) but no wedges.
  PlyMesh seam = create_mesh(6, V(Array{0, 1, 2}, Array{4, 3, 5}));
  seam._points[3] = seam._points[1], seam._points[4] = seam._points[2];
  seam._wedge_vertex = {0, 1, 2, 1, 2, 3};
  check_adjacency("seam", seam);
}

void test_vertex_lists() {
  PlyMesh ply = create_mesh(5, V(Array{0, 1, 2}, Array{4, 3, 2}));
  ply._wedge_vertex = {1, 0, 2, 0, 3};  // Vertex 0 has the wedges 1 and 3.
  const VertexLists wedges = VertexLists::wedges(ply), corners = VertexLists::corners(ply);
  assertx(wedges.num() == 4 && corners.num() == 4);
  for_int(v, 4) SHOW(v, wedges[v], corners[v]);
}

void test_remove_illegal_elements() {
  // Each illegal face violates a single rule.
  const Array<int> faces[] = {
      {0, 1, 2},     // Legal.
      {0, 5},        // Too few vertices.
      {3, 5, 2, 5},  // A repeated vertex; the directed edges of this skipped face remain available.
      {2, 1, 4},     // Legal.
      {3, 2, 1},     // It repeats the directed edge (2, 1).
      {1, 3, 2},     // Likewise.
      {4, 1, 3, 5},  // Legal.
  };
  PlyMesh ply = create_mesh(6, faces);
  ply._face_ids = {1, 2, 3, 4, 5, 6, 7};
  ply._edge_vertices = {V(1, 0), V(2, 3), V(5, 3), V(0, 5)};
  ply._edge_keys.push(PlyMesh::Key{"sharp", 0, {1.f, 1.f, 1.f, 0.f}});
  remove_illegal_elements(ply);
  SHOW(ply._face_vertices, ply._face_start, ply._face_ids, ply._edge_vertices, ply._edge_keys[0].values);
  const string text = to_text(ply);
  remove_illegal_elements(ply);
  assertx(to_text(ply) == text);
}

// Return the result of converting the mesh to a GMesh and back.  The GMesh identifies the wedges by "wid" keys, so
// that to_ply() keeps them; without these keys, it creates the wedges anew.
PlyMesh convert_through_gmesh(const PlyMesh& ply, bool keep_wedges) {
  GMesh mesh = GMesh::from_ply(ply);
  if (!keep_wedges) {
    for (Vertex v : mesh.vertices()) {
      mesh.update_string(v, "wid", nullptr);
      for (Corner c : mesh.corners(v)) mesh.update_string(c, "wid", nullptr);
    }
  }
  PlyMesh ply2 = mesh.to_ply();
  ply2._comments.init(0);  // The diagnostics.
  return ply2;
}

// Verify that canonicalize() gives the same mesh as a conversion through a GMesh, and that it is idempotent.
void check_canonicalize(const string& name, const std::function<PlyMesh()>& create) {
  for (const bool keep_wedges : {true, false}) {
    PlyMesh ply = create();
    const string expected = to_text(convert_through_gmesh(ply, keep_wedges));
    const int num_wedges = ply._points.num();
    canonicalize(ply, keep_wedges);
    const string text = to_text(ply);
    if (text != expected) SHOW(text, expected);
    assertx(text == expected);
    const PlyAdjacency adjacency(ply);
    canonicalize(ply, keep_wedges, &adjacency);
    assertx(to_text(ply) == text);
    showf("%s: keep_wedges=%d wedges=%d->%d materials=%d face_keys=%d\n", name.c_str(), keep_wedges, num_wedges,
          ply._points.num(), ply._materials.num(), ply._face_keys.num());
  }
}

// Return two triangles that share the edge of vertices (0, 2), with a wedge per corner, and an isolated vertex 4.
PlyMesh create_wedge_mesh() {
  PlyMesh ply = create_mesh(7, V(Array{0, 1, 2}, Array{3, 4, 5}));
  ply._wedge_vertex = {0, 1, 2, 0, 2, 3, 4};
  ply._points[3] = ply._points[0], ply._points[4] = ply._points[2];
  ply._uvs.init(7, Uv(0.f, 0.f));
  return ply;
}

void test_canonicalize() {
  check_canonicalize("merged", create_wedge_mesh);
  check_canonicalize("seam", [] {
    PlyMesh ply = create_wedge_mesh();
    ply._uvs[4] = Uv(0.5f, 0.25f);  // The wedges of vertex 0 are equal but separated, since those of vertex 2 differ.
    return ply;
  });
  check_canonicalize("unused", [] {
    PlyMesh ply = create_wedge_mesh();
    ply._face_vertices[3] = 0;  // Wedge 3 is no longer used.
    return ply;
  });
  check_canonicalize("keys", [] {
    PlyMesh ply = create_wedge_mesh();
    ply._wedge_keys.push(PlyMesh::Key{"sph", 1, {1.f, 2.f, 3.f, 1.f, 3.f, NAN, NAN}});
    ply._wedge_keys.push(PlyMesh::Key{"absent", 1, {NAN, NAN, NAN, NAN, NAN, NAN, NAN}});
    ply._wedge_keys.push(PlyMesh::Key{"flag", 0, {1.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f}});
    ply._face_keys.push(PlyMesh::Key{"size", 1, {NAN, 2.5f}});
    ply._face_colors = {Pixel(255, 0, 0), Pixel(0, 255, 0)};
    // These are unordered, V(1, 2) has no attribute, and V(0, 1) replaces the earlier V(1, 0).
    ply._edge_vertices = {V(5, 3), V(4, 3), V(1, 0), V(1, 2), V(0, 1)};
    ply._edge_keys.push(PlyMesh::Key{"width", 1, {1.f, 2.f, 3.f, NAN, 4.f}});
    ply._vertex_ids = {1, 2, 3, 4, 5};  // Consecutive, so omitted.
    ply._face_ids = {3, 8};
    return ply;
  });
  check_canonicalize("matids", [] {
    PlyMesh ply = create_wedge_mesh();
    ply._materials = {"unused", "matid=2 a", "matid=0 b"};
    ply._face_matids = {1, 2};
    return ply;
  });
  // Up to 1000 distinct face strings become materials; with more, the numeric attributes remain separate.
  for (const int nf : {1000, 1001}) {
    check_canonicalize(sform("faces%d", nf), [&] {
      PlyMesh ply = create_mesh(nf + 2, Array<Array<int>>::create(nf, [](int f) { return Array{0, f + 1, f + 2}; }));
      ply._face_keys.push(PlyMesh::Key{"size", 1, Array<float>::create(nf, [](int f) { return float(f); })});
      return ply;
    });
  }
}

}  // namespace

int main() {
  Timer::set_show_times(-1);
  test_adjacency();
  test_vertex_lists();
  test_remove_illegal_elements();
  test_canonicalize();
}
