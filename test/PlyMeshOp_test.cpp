// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/PlyMeshOp.h"

#include <cmath>       // NAN
#include <functional>  // std::function
#include <sstream>     // std::ostringstream

#include "libHh/GMesh.h"
#include "libHh/MeshOp.h"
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
  ply.write_ply(oss);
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

void test_genus_string() {
  // The two isolated vertices do not affect the genus.
  const PlyMesh ply = create_mesh(6, V(Array{0, 1, 2}, Array{0, 2, 3}, Array{0, 3, 1}, Array{1, 3, 2}));
  const string s = ply_genus_string(PlyAdjacency(ply));
  SHOW(s);
  assertx(s == mesh_genus_string(GMesh::from_ply(ply)));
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
  ply._face_labels = {0, 1, 2, 3, 4, 5, 6};
  ply._edge_vertices = {V(1, 0), V(2, 3), V(5, 3), V(0, 5)};
  ply._edge_keys.push(PlyMesh::Key{"sharp", 0, {1.f, 1.f, 1.f, 0.f}});
  remove_illegal_elements(ply);
  SHOW(ply._face_vertices, ply._face_start, ply._face_labels, ply._edge_vertices, ply._edge_keys[0].values);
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
    ply._vertex_labels = {0, 1, 2, 3, 4};  // Consecutive, so omitted.
    ply._face_labels = {2, 7};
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
    // Likewise if the attributes are within the material strings; only the numeric ones are then moved out of them.
    check_canonicalize(sform("materials%d", nf), [&] {
      PlyMesh ply = create_mesh(nf + 2, Array<Array<int>>::create(nf, [](int f) { return Array{0, f + 1, f + 2}; }));
      ply._face_matids = Array<int>(range(nf));
      ply._materials = Array<string>::create(nf, [](int f) {
        return sform("matid=%d rgb=(%.2f 0 1) mat=\"m %d\" size=%d%s", f % 3, float(f % 5) * .2f, f % 3, f,
                     f % 2 ? " odd" : "");
      });
      return ply;
    });
  }
}

// Verify that reading a text mesh file directly gives the same mesh as reading it through a GMesh.
void check_read_m(const string& name, const string& text) {
  std::istringstream iss(text), iss2(text);
  GMesh mesh;
  mesh.read(iss);
  PlyMesh expected = mesh.to_ply();
  expected._comments.init(0);  // The diagnostics.
  bool has_wids;
  PlyMesh ply = PlyMesh::read_m(iss2, &has_wids);
  const int num_wedges = ply._points.num();
  ply.check_wedges();
  remove_illegal_elements(ply);
  canonicalize(ply, has_wids);
  const string result = to_text(ply), expected_result = to_text(expected);
  if (result != expected_result) SHOW(result, expected_result);
  assertx(result == expected_result);
  showf("%s: has_wids=%d faces=%d wedges=%d->%d materials=%d edges=%d\n", name.c_str(), has_wids, ply.num_faces(),
        num_wedges, ply._points.num(), ply._materials.num(), ply._edge_vertices.num());
}

void test_read_m() {
  const string vertices = "Vertex 1  0 0 0\nVertex 2  1 0 0\nVertex 3  1 1 0\nVertex 4  0 1 0\n";
  const string faces = "Face 1  1 2 3\nFace 2  1 3 4\n";
  check_read_m("plain", vertices + faces);
  check_read_m("format",
               "# comment\n\nVertex 1  0 .5 +1\r\nVertex 2  1 0 0 {}\n# c\nVertex 3 1 1 -1e-3\nFace 1 1 2 3 {a}");
  check_read_m("no_faces", vertices);
  // The ids are neither ordered nor consecutive; vertex 7 is isolated; there are polygons.
  check_read_m("ids",
               "Vertex 9  0 0 0 {a=1}\nVertex 2  1 0 0\nVertex 7  5 5 5 {a=2}\nVertex 3  1 1 0\nVertex 5  0 1 0\n"
               "Face 8  9 2 3 5\nFace 3  5 3 7 {b}\nFace 4  3 2 7\nVertex 30  1 2 3\nCorner 3 8 {a=5}\n");
  check_read_m("auto_ids", vertices + "Face 0  1 2 3\nFace 5  1 3 4\nFace 0  1 4 2\n");
  // The strings of the corners override those of their vertices; vertices 1 and 3 get several wedges.
  check_read_m("corners",
               "Vertex 1  0 0 0 {normal=(0 0 1) uv=(0 0)}\nVertex 2  1 0 0 {normal=(0 0 1) f}\n"
               "Vertex 3  1 1 0 {normal=(0 0 1) uv=(1 1)}\nVertex 4  0 1 0 {rgb=(.5 .25 1)}\n" +
                   faces +
                   "Corner 1 1 {uv=(.5 .5)}\nCorner 3 2 {uv=(1 1)}\nCorner 4 2 {normal=(1 0 0) g sph=2.5}\n"
                   "Corner 1 1 {uv=(.25 .5)}\nCorner 2 1 {f}\n");  // The first line for corner 1 1 is replaced.
  // Each wid identifies a wedge, in another order than that of the vertices.
  const string wid_vertices =
      "Vertex 1  0 0 0 {uv=(0 0)}\nVertex 2  1 0 0 {wid=9 uv=(1 0)}\n"
      "Vertex 3  1 1 0 {uv=(1 1) wid=4}\nVertex 4  0 1 0 {wid=2 uv=(0 1)}\n";
  check_read_m("wids",
               wid_vertices + "Vertex 5  7 7 7 {wid=1}\n" + faces + "Corner 1 1 {wid=5}\nCorner 1 2 {wid=3}\n");
  check_read_m("wids_negative", wid_vertices + faces + "Corner 1 1 {wid=-5}\nCorner 1 2 {wid=3}\n");
  // The wid keys are ignored if they are missing for a corner, or shared by different vertices or attributes.
  check_read_m("wids_missing", wid_vertices + faces + "Corner 1 1 {wid=5}\n");
  check_read_m("wids_shared", wid_vertices + faces + "Corner 1 1 {wid=5}\nCorner 1 2 {wid=9}\n");
  check_read_m("wids_differ", wid_vertices + faces + "Corner 1 1 {wid=5}\nCorner 1 2 {wid=5 uv=(.5 0)}\n");
  check_read_m("edges", vertices + faces + "Edge 3 1 {sharp}\nEdge 4 3 {w=(1 2)}\nEdge 2 1\nEdge 1 3 {w=(3 4)}\n");
  check_read_m("materials", vertices + "Face 1  1 2 3 {matid=1 mat=\"a b\"}\nFace 2  1 3 4 {matid=0 rgb=(1 0 .5)}\n");
  for (const int nf : {1000, 1001, 70'000}) {
    string text = "Vertex 1  0 0 0\nVertex 2  1 0 0\n";
    for_int(i, nf) {
      text += sform("Vertex %d  %d 1 0\nFace %d  1 %d %d {rgb=(%.3f %.3f 0) mat=\"m\"}\n", i + 3, i, i + 1, i + 2,
                    i + 3, float(i % 300) / 299.f, float(i - i % 300) / 9e4f);
    }
    check_read_m(sform("materials%d", nf), text);
  }
  {  // All the wedge attributes are keys, with their full precision, unlike in the canonical mesh.
    std::istringstream iss("Vertex 1  0 0 0 {rgb=(.1 .2 .3)}\n");
    const PlyMesh ply = PlyMesh::read_m(iss);
    assertx(ply._colors.empty() && ply._wedge_keys.num() == 1 && ply._wedge_keys[0].name == "rgb");
    assertx(ply._wedge_keys[0].values == V(.1f, .2f, .3f).view());
  }
  {  // The lines may have any order.  The invalid references and keys are ignored with warnings.
    std::istringstream iss("Corner 3 1 {uv=(1 1)}\nEdge 1 2 {sharp}\n" + faces + vertices +
                           "Corner 9 1 {uv=(0 0)}\nCorner 1 9 {uv=(0 0)}\nEdge 1 9 {sharp}\n"
                           "Vertex 5  1 1 1 {s=\"a b\" t=1}\nVertex 6  1 1 1 {t=(1 2)}\nother line\n");
    const PlyMesh ply = PlyMesh::read_m(iss);
    showf("%s", to_text(ply).c_str());
  }
}

}  // namespace

int main() {
  Timer::set_show_times(-2);
  test_adjacency();
  test_genus_string();
  test_vertex_lists();
  test_remove_illegal_elements();
  test_canonicalize();
  test_read_m();
}
