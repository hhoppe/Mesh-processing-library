// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/PlyMesh.h"

#include <cmath>    // std::isnan()
#include <sstream>  // std::istringstream, std::ostringstream

#include "libHh/GMesh.h"
#include "libHh/PMesh.h"
using namespace hh;

namespace {

// Returns true if the two arrays have the same values, where NaN equals NaN.
bool same_floats(CArrayView<float> a1, CArrayView<float> a2) {
  if (a1.num() != a2.num()) return false;
  for_int(i, a1.num()) {
    if (std::isnan(a1[i]) ? !std::isnan(a2[i]) : a1[i] != a2[i]) return false;
  }
  return true;
}

bool same_keys(CArrayView<PlyMesh::Key> keys1, CArrayView<PlyMesh::Key> keys2) {
  if (keys1.num() != keys2.num()) return false;
  for_int(i, keys1.num()) {
    const PlyMesh::Key& k1 = keys1[i];
    const PlyMesh::Key& k2 = keys2[i];
    if (k1.name != k2.name || k1.dim != k2.dim || !same_floats(k1.values, k2.values)) return false;
  }
  return true;
}

bool same_meshes(const PlyMesh& m1, const PlyMesh& m2) {
  if (!same_keys(m1._wedge_keys, m2._wedge_keys) || !same_keys(m1._edge_keys, m2._edge_keys) ||
      !same_keys(m1._face_keys, m2._face_keys))
    return false;
  return m1._edge_vertices == m2._edge_vertices && m1._face_colors == m2._face_colors && m1._points == m2._points &&
         m1._normals == m2._normals && m1._colors == m2._colors && m1._uvs == m2._uvs &&
         m1._face_vertices == m2._face_vertices && m1._face_start == m2._face_start &&
         m1._corner_uvs == m2._corner_uvs && m1._wedge_vertex == m2._wedge_vertex &&
         m1._face_matids == m2._face_matids && m1._vertex_labels == m2._vertex_labels &&
         m1._face_labels == m2._face_labels && m1._materials == m2._materials && m1._comments == m2._comments;
}

void show_summary(const PlyMesh& ply) {
  showf(
      "points=%d normals=%d colors=%d uvs=%d faces=%d corner_uvs=%d wedge_vertex=%d face_matids=%d materials=%d"
      " wedge_keys=%d comments=%d mesh_vertices=%d\n",
      ply._points.num(), ply._normals.num(), ply._colors.num(), ply._uvs.num(), ply.num_faces(), ply._corner_uvs.num(),
      ply._wedge_vertex.num(), ply._face_matids.num(), ply._materials.num(), ply._wedge_keys.num(),
      ply._comments.num(), ply.num_mesh_vertices());
}

PlyMesh round_trip(const PlyMesh& ply, bool binary) {
  std::ostringstream oss;
  my_setenv("PLY_BINARY", binary ? "1" : "0");
  ply.write_ply(oss);
  std::istringstream iss(oss.str());
  PlyMesh ply2 = PlyMesh::read_ply(iss);
  assertx(iss.peek() == std::char_traits<char>::eof());  // The reader consumed exactly the PLY data.
  return ply2;
}

void test_round_trip() {
  // Two triangles and a quad over 5 wedges of 4 vertices (vertex 1 has 2 wedges), with all the optional data.
  PlyMesh ply;
  ply._points = {Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(0.f, 1.f, 1e-7f),
                 Point(0.1f, 0.2f, 0.3f)};
  ply._normals = {Vector(0.f, 0.f, 1.f), Vector(0.f, 0.f, 1.f), Vector(0.f, 1.f, 0.f), Vector(0.6f, 0.8f, 0.f),
                  Vector(0.f, 0.f, -1.f)};
  ply._colors = {Pixel(255, 0, 0), Pixel(0, 255, 0), Pixel(0, 0, 255), Pixel(1, 2, 3), Pixel(250, 128, 7)};
  ply._uvs = {Uv(0.f, 0.f), Uv(1.f, 0.f), Uv(0.5f, 0.25f), Uv(1.f / 3.f, 2.f / 3.f), Uv(0.f, 1.f)};
  ply._face_vertices = {0, 1, 3, 2, 4, 3, 0, 3, 4, 1};
  ply._face_start = {0, 3, 6, 10};
  ply._wedge_vertex = {0, 1, 1, 2, 3};
  ply._face_matids = {0, 2, 1};
  ply._vertex_labels = {0, 2, 3, 6};
  ply._face_labels = {1, 4, 8};
  ply._materials = {"matid=0", "matid=1 rgb=(0.5 0.25 0.125)", ""};
  ply._wedge_keys.push(PlyMesh::Key{"Ouv", 2, {0.f, 0.f, 0.5f, 0.125f, NAN, NAN, 1.f, 1.f, 0.25f, 0.75f}});
  ply._wedge_keys.push(PlyMesh::Key{"global", 0, {1.f, 0.f, 0.f, 1.f, 0.f}});
  ply._comments = {"Created by PlyMesh_test", ""};
  show_summary(ply);
  for (const bool binary : {true, false}) {
    const PlyMesh ply2 = round_trip(ply, binary);
    showf("binary=%d same=%d\n", binary, same_meshes(ply, ply2));
  }
  {  // Corner uvs and a color alpha, without the trailing elements.
    PlyMesh ply3;
    ply3._points = ply._points;
    ply3._face_vertices = ply._face_vertices;
    ply3._face_start = ply._face_start;
    for_int(i, ply3._face_vertices.num()) ply3._corner_uvs.push(Uv(float(i), 0.5f));
    ply3._colors = ply._colors;
    ply3._colors[2][3] = 100;
    for (const bool binary : {true, false}) {
      const PlyMesh ply4 = round_trip(ply3, binary);
      showf("corner_uvs binary=%d same=%d\n", binary, same_meshes(ply3, ply4));
    }
  }
  {  // The conversion of corner uvs to those of wedges: two triangles whose common edge (0, 2) has a seam at vertex 2.
    PlyMesh ply5;
    ply5._points = {Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 1.f, 0.f), Point(0.f, 1.f, 0.f)};
    ply5._face_vertices = {0, 1, 2, 0, 2, 3};
    ply5._face_start = {0, 3, 6};
    ply5._corner_uvs = {Uv(0.f, 0.f), Uv(1.f, 0.f), Uv(1.f, 1.f), Uv(0.f, 0.f), Uv(.5f, .5f), Uv(0.f, 1.f)};
    const Array<Uv> corner_uvs(ply5._corner_uvs);
    ply5.fold_corner_uvs();
    ply5.check_wedges();
    assertx(ply5._corner_uvs.empty() && ply5._wedge_keys.empty());
    assertx(ply5._points.num() == 5 && ply5._uvs.num() == 5);  // Only vertex 2 has two wedges.
    assertx(ply5._wedge_vertex == V(0, 1, 2, 3, 2).view());
    assertx(ply5._face_vertices == V(0, 1, 2, 0, 4, 3).view());
    for_int(k, 6) assertx(ply5._uvs[ply5._face_vertices[k]] == corner_uvs[k]);
  }
  {
    std::ostringstream oss;
    my_setenv("PLY_BINARY", "0");
    ply.write_ply(oss);
    showf("%s", oss.str().c_str());
    // Read the PLY file as a GMesh, whose vertex 1 (with two wedges) gets corner strings.
    std::istringstream iss(oss.str());
    GMesh gmesh;
    gmesh.read(iss);
    std::ostringstream oss2;
    gmesh.write(oss2);
    showf("%s", oss2.str().c_str());
  }
}

void test_tristrips() {
  const string str =
      "ply\nformat ascii 1.0\nelement vertex 5\nproperty float x\nproperty float y\nproperty float z\n"
      "element tristrips 1\nproperty list int int vertex_indices\nend_header\n"
      "0 0 0\n1 0 0\n0 1 0\n1 1 0\n2 1 0\n"
      "8 0 1 2 3 -1 2 3 4\n";
  std::istringstream iss(str);
  const PlyMesh ply = PlyMesh::read_ply(iss);
  for_int(f, ply.num_faces()) {
    showf("tristrips face %d:", f);
    for (const int v : ply.face(f)) showf(" %d", v);
    showf("\n");
  }
}

void test_wmesh() {
  // A square of two triangles whose diagonal is a uv seam: vertex 0 and vertex 2 each have two wedges.
  WMesh wmesh;
  PMeshInfo pminfo;
  pminfo._has_uv = true;
  wmesh._materials.set(0, "matid=0");
  wmesh._materials.set(1, "matid=1");
  for (const Point& p : {Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 1.f, 0.f), Point(0.f, 1.f, 0.f)})
    wmesh._vertices.push(PmVertex{PmVertexAttrib{p}});
  const auto add_wedge = [&](int v, Uv uv) {
    wmesh._wedges.push(PmWedge{v, PmWedgeAttrib{Vector(0.f, 0.f, 1.f), A3dColor(0.f, 0.f, 0.f), uv}});
  };
  add_wedge(0, Uv(0.f, 0.f));
  add_wedge(1, Uv(1.f, 0.f));
  add_wedge(2, Uv(1.f, 1.f));
  add_wedge(3, Uv(0.f, 1.f));
  add_wedge(0, Uv(0.5f, 0.f));
  add_wedge(2, Uv(0.5f, 1.f));
  wmesh._faces.push(PmFace{V(0, 1, 2), PmFaceAttrib{0}});
  wmesh._faces.push(PmFace{V(4, 5, 3), PmFaceAttrib{1}});
  wmesh.ok();
  std::ostringstream oss;
  my_setenv("PLY_BINARY", "1");
  wmesh.write_ply(oss, pminfo);
  std::istringstream iss(oss.str());
  const PlyMesh ply = PlyMesh::read_ply(iss);
  show_summary(ply);
  showf("wedge_vertex:");
  for (const int v : ply._wedge_vertex) showf(" %d", v);
  showf("\nface_matids: %d %d  materials: '%s' '%s'\n", ply._face_matids[0], ply._face_matids[1],
        ply._materials[0].c_str(), ply._materials[1].c_str());
  bool same_attribs = true;
  for_int(w, wmesh._wedges.num()) {
    const PmWedge& wedge = wmesh._wedges[w];
    same_attribs = same_attribs && ply._points[w] == wmesh._vertices[wedge.vertex].attrib.point &&
                   ply._normals[w] == wedge.attrib.normal && ply._uvs[w] == wedge.attrib.uv &&
                   ply._wedge_vertex[w] == wedge.vertex;
  }
  SHOW(same_attribs);
}

void test_gmesh_to_ply() {
  // A square of two triangles whose vertex 1 has two wedges (a normal discontinuity), with a flag key, partial keys,
  // and face strings with matid keys.  (The dropping of other keys is reported by a Warning(), whose line number would
  // make this output fragile.)
  const string str =
      "Vertex 1  0 0 0 {global}\n"
      "Vertex 2  1 0 0 {normal=(0 0 1) sph=(1 0 0)}\n"
      "Vertex 4  1 1 0 {normal=(0 0 1)}\n"
      "Vertex 5  0 1 0 {normal=(0 0 1) Ouv=(0.25 0.5)}\n"
      "Face 1  1 2 4 {matid=3 rgb=(1 0 0)}\n"
      "Face 2  1 4 5 {matid=1}\n"
      "Corner 1 1 {normal=(0 0 1)}\n"
      "Corner 1 2 {normal=(0 1 0)}\n";
  std::istringstream iss(str);
  GMesh gmesh;
  gmesh.read(iss);
  const PlyMesh ply = gmesh.to_ply();
  std::ostringstream oss;
  my_setenv("PLY_BINARY", "0");
  ply.write_ply(oss);
  showf("%s", oss.str().c_str());
  std::istringstream iss2(oss.str());
  GMesh gmesh2;
  gmesh2.read(iss2);
  std::ostringstream oss2;
  gmesh2.write(oss2);
  showf("%s", oss2.str().c_str());
}

void test_edge_face_keys() {
  // Two triangles with two listed edges, per-edge keys (a flag and a 2-float vector), a per-face key, and face colors.
  PlyMesh ply;
  ply._points = {Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 1.f, 0.f), Point(0.f, 1.f, 0.f)};
  ply._face_vertices = {0, 1, 2, 0, 2, 3};
  ply._face_start = {0, 3, 6};
  ply._edge_vertices = {V(0, 2), V(1, 2)};
  ply._edge_keys.push(PlyMesh::Key{"sharp", 0, {1.f, 0.f}});
  ply._edge_keys.push(PlyMesh::Key{"filletr", 2, {NAN, NAN, 0.5f, 0.25f}});
  ply._face_keys.push(PlyMesh::Key{"oldfid", 1, {7.f, NAN}});
  ply._face_colors = {Pixel(255, 0, 0), Pixel(1, 2, 3)};
  ply._face_matids = Array<int>{0, 1};
  ply._materials = {"matid=0", "matid=1 mat=\"x y\""};
  for (const bool binary : {true, false}) {
    const PlyMesh ply2 = round_trip(ply, binary);
    showf("edge_face_keys binary=%d same=%d\n", binary, same_meshes(ply, ply2));
  }
  std::ostringstream oss;
  my_setenv("PLY_BINARY", "0");
  ply.write_ply(oss);
  showf("%s", oss.str().c_str());
  for_int(f, ply.num_faces()) showf("face_string(%d)='%s'\n", f, ply.face_string(f).c_str());
  for_int(i, ply._edge_vertices.num()) showf("edge_string(%d)='%s'\n", i, ply.edge_string(i).c_str());
  {  // Float face colors with alpha, as written by other programs.
    const string str =
        "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n"
        "element face 1\nproperty list uchar int vertex_indices\nproperty float red\nproperty float green\n"
        "property float blue\nproperty float alpha\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2 1 0.5 0 0.25\n";
    std::istringstream iss(str);
    const PlyMesh ply3 = PlyMesh::read_ply(iss);
    const Pixel& pixel = ply3._face_colors[0];
    showf("float face color: %d %d %d %d  face_string='%s'\n", pixel[0], pixel[1], pixel[2], pixel[3],
          ply3.face_string(0).c_str());
  }
}

// Returns the mesh read from the PLY file written for gmesh.
GMesh gmesh_round_trip(const GMesh& gmesh, bool binary) {
  std::ostringstream oss;
  my_setenv("PLY_BINARY", binary ? "1" : "0");
  gmesh.to_ply().write_ply(oss);
  std::istringstream iss(oss.str());
  GMesh gmesh2;
  gmesh2.read(iss);
  return gmesh2;
}

// Returns the ascii PLY header written for gmesh, without its comments.
string ply_header(const GMesh& gmesh) {
  std::ostringstream oss;
  my_setenv("PLY_BINARY", "0");
  gmesh.to_ply().write_ply(oss);
  std::istringstream iss(oss.str());
  string result;
  for (const string& line : read_ply_header(iss))
    if (!line.starts_with("comment")) result += line + "\n";
  return result;
}

// Returns the attributes of the string ("key" or "key=value"), sorted.
Array<string> sorted_attributes(const char* str) {
  Array<string> attributes;
  if (str) {
    for_cstring_key_value_ptr(str, [&](const char* kb, int kl, const char* vb, int vl) {
      attributes.push(string(kb, vl ? vb + vl - kb : kl));
      return false;
    });
  }
  sort(attributes);
  return attributes;
}

// Returns the number of faces and edges whose strings differ (up to the order of their attributes) between the two
// meshes, which have the same vertices.
int num_string_differences(const GMesh& gmesh1, const GMesh& gmesh2) {
  int num = 0;
  for (Face f1 : gmesh1.faces()) {
    const Face f2 = gmesh2.id_face(gmesh1.face_id(f1));
    if (sorted_attributes(gmesh1.get_string(f1)) != sorted_attributes(gmesh2.get_string(f2))) num++;
  }
  for (Edge e1 : gmesh1.edges()) {
    const Edge e2 = gmesh2.edge(gmesh2.id_vertex(gmesh1.vertex_id(gmesh1.vertex1(e1))),
                                gmesh2.id_vertex(gmesh1.vertex_id(gmesh1.vertex2(e1))));
    if (sorted_attributes(gmesh1.get_string(e1)) != sorted_attributes(gmesh2.get_string(e2))) num++;
    if (gmesh1.flags(e1).flag(GMesh::eflag_sharp) != gmesh2.flags(e2).flag(GMesh::eflag_sharp)) num++;
  }
  return num;
}

// Returns a mesh of separate triangles with the given face strings.
GMesh separate_triangles(CArrayView<string> face_strings) {
  GMesh gmesh;
  for_int(i, face_strings.num()) {
    Vec3<Vertex> va;
    for_int(k, 3) {
      va[k] = gmesh.create_vertex();
      gmesh.set_point(va[k], Point(float(i), float(k == 1), float(k == 2)));
    }
    gmesh.set_string(gmesh.create_face(va), face_strings[i].c_str());
  }
  return gmesh;
}

void test_gmesh_strings() {
  {  // Material mode, with edge strings: a flag only, a 2-float vector only, and both.
    const string str =
        "Vertex 1  0 0 0\nVertex 2  1 0 0\nVertex 3  1 1 0\nVertex 4  0 1 0\nVertex 5  2 0 0\n"
        "Face 1  1 2 3 {matid=0 mat=\"a b\"}\nFace 2  1 3 4 {matid=1 oldfid=7}\nFace 3  2 5 3\n"
        "Edge 1 3 {sharp}\nEdge 2 3 {filletr=(0.5 0.25)}\nEdge 3 4 {sharp filletr=(1 2)}\n";
    std::istringstream iss(str);
    GMesh gmesh;
    gmesh.read(iss);
    showf("%s", ply_header(gmesh).c_str());
    for (const bool binary : {true, false}) {
      const GMesh gmesh2 = gmesh_round_trip(gmesh, binary);
      showf("material mode binary=%d differences=%d\n", binary, num_string_differences(gmesh, gmesh2));
      if (binary) {
        std::ostringstream oss;
        gmesh2.write(oss);
        showf("%s", oss.str().c_str());
      }
    }
  }
  // Split mode: more than 1000 distinct face strings, on separate triangles.
  const auto face_strings = [](const auto& face_string) -> Array<string> {
    Array<string> strings;
    for_int(i, 1200) strings.push(face_string(i));
    return strings;
  };
  {  // With an rgb on every face (written as standard face colors, hence with values k / 255).
    const GMesh gmesh = separate_triangles(face_strings([](int i) {
      return sform("matid=%d mat=\"m%d\" oldfid=%d rgb=(%.3f %.3f %.3f)%s", i % 3, i % 3, i + 1, (i % 256) / 255.f,
                   (i * 7 % 256) / 255.f, (i * 13 % 256) / 255.f, i % 5 ? "" : " hole");
    }));
    showf("%s", ply_header(gmesh).c_str());
    for (const bool binary : {true, false}) {
      const GMesh gmesh2 = gmesh_round_trip(gmesh, binary);
      showf("split mode binary=%d differences=%d\n", binary, num_string_differences(gmesh, gmesh2));
      if (binary) showf("face 1: '%s'\n", gmesh2.get_string(gmesh2.id_face(1)));
    }
  }
  {  // With an rgb on some faces (written as an element face_rgb).
    const GMesh gmesh = separate_triangles(face_strings([](int i) {
      return sform("oldfid=%d%s", i + 1, i % 2 ? "" : sform(" rgb=(%g 0.5 1)", (i % 4) * 0.25f).c_str());
    }));
    showf("%s", ply_header(gmesh).c_str());
    for (const bool binary : {true, false}) {
      const GMesh gmesh2 = gmesh_round_trip(gmesh, binary);
      showf("split mode partial rgb binary=%d differences=%d\n", binary, num_string_differences(gmesh, gmesh2));
    }
  }
}

using EElement = PlyMesh::EElement;

// Show the attributes of the element: the storage and the values of the numeric ones, as "-" where absent.
void show_attributes(const PlyMesh& ply, EElement element) {
  const bool is_wedge = element == EElement::wedge, is_face = element == EElement::face;
  const Array<PlyMesh::Key>& keys = is_wedge ? ply._wedge_keys : is_face ? ply._face_keys : ply._edge_keys;
  showf(" %s attributes:%s\n",
        is_wedge  ? "wedge"
        : is_face ? "face"
                  : "edge",
        ply.attribute_names(element).empty() ? " none" : "");
  for (const string& name : ply.attribute_names(element)) {
    const std::optional<PlyMesh::Key> key = ply.get_attribute(element, name);
    if (!key) {
      showf("  %s: only in the material strings\n", name.c_str());
      continue;
    }
    assertx(key->name == name);
    const bool in_keys = ranges::any_of(keys, [&](const PlyMesh::Key& key2) { return key2.name == name; });
    string str;
    for_int(i, key->values.num() / max(key->dim, 1)) {
      string value;
      key->append_to(value, i);
      assertx((value != "") == key->has_value(i));
      str += value == "" ? " -" : " " + value;
    }
    showf("  %s: dim=%d in %s:%s\n", name.c_str(), key->dim, in_keys ? "keys" : "array", str.c_str());
  }
  if (is_face)
    for (const string& material : ply._materials) showf("  material '%s'\n", material.c_str());
}

// Returns two triangles over 4 wedges, with two listed edges.
PlyMesh create_mesh_with_attributes() {
  PlyMesh ply;
  ply._points = {Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 1.f, 0.f), Point(0.f, 1.f, 0.f)};
  ply._normals = {Vector(0.f, 0.f, 1.f), Vector(0.f, 1.f, 0.f), Vector(1.f, 0.f, 0.f), Vector(0.f, 0.f, -1.f)};
  ply._colors = {Pixel(255, 0, 128), Pixel(1, 2, 3), Pixel(0, 0, 0), Pixel(255, 255, 255)};
  ply._uvs = {Uv(0.f, 0.f), Uv(1.f, 0.f), Uv(1.f, 1.f), Uv(0.f, 1.f)};
  ply._wedge_keys.push(PlyMesh::Key{"sph", 2, {1.f, 0.f, NAN, NAN, NAN, 0.5f, 0.25f, 0.125f}});
  ply._wedge_keys.push(PlyMesh::Key{"cusp", 0, {0.f, 1.f, 0.f, 0.f}});
  ply._wedge_keys.push(PlyMesh::Key{"nowhere", 1, {NAN, NAN, NAN, NAN}});
  ply._face_vertices = {0, 1, 2, 0, 2, 3};
  ply._face_start = {0, 3, 6};
  ply._face_matids = Array<int>{0, 1};
  ply._materials = {"matid=0 mat=\"a b\"", "matid=1 hole", "matid=2 unused=5"};
  ply._edge_vertices = {V(0, 2), V(1, 2)};
  ply._edge_keys.push(PlyMesh::Key{"sharp", 0, {1.f, 0.f}});
  return ply;
}

void test_named_attributes() {
  const EElement wedge = EElement::wedge, face = EElement::face, edge = EElement::edge;
  const PlyMesh ply0 = create_mesh_with_attributes();
  showf("named attributes: initial\n");
  for (const EElement element : {wedge, face, edge}) show_attributes(ply0, element);
  assertx(!ply0.get_attribute(wedge, "absent") && !ply0.get_attribute(face, "hole"));
  {
    PlyMesh ply = create_mesh_with_attributes();
    showf("remove\n");
    for (const char* name : {"normal", "rgb", "sph", "absent"}) ply.remove_attribute(wedge, name);
    ply._corner_uvs.init(ply._face_vertices.num(), Uv(0.f, 0.f));
    ply.remove_attribute(wedge, "uv");
    assertx(ply._normals.empty() && ply._colors.empty() && ply._uvs.empty() && ply._corner_uvs.empty());
    ply.remove_attribute(face, "matid");
    ply.remove_attribute(face, "hole");
    ply.remove_attribute(edge, "sharp");
    for (const EElement element : {wedge, face, edge}) show_attributes(ply, element);
  }
  {
    PlyMesh ply = create_mesh_with_attributes();
    showf("set: an array becomes a key if a value is absent or if the dimension differs\n");
    ply.set_attribute(wedge, PlyMesh::Key{"normal", 3, {0.f, 0.f, 1.f, NAN, NAN, NAN, 0.f, 1.f, 0.f, 1.f, 0.f, 0.f}});
    ply.set_attribute(wedge, PlyMesh::Key{"uv", 1, {1.f, 2.f, 3.f, 4.f}});
    ply.set_attribute(wedge, PlyMesh::Key{"cusp", 0, {0.f, 0.f, 0.f, 0.f}});  // No instance has a value.
    // The colors are clamped to [0, 1] and quantized to 8 bits.
    ply.set_attribute(wedge, PlyMesh::Key{"rgb", 3, {-1.f, 2.f, 0.5f, 0.f, 1.f, 0.2f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f}});
    assertx(ply._normals.empty() && ply._uvs.empty() && ply._colors[0] == Pixel(0, 255, 128));
    show_attributes(ply, wedge);
    showf("set: a key becomes an array again\n");
    ply.set_attribute(wedge, *ply0.get_attribute(wedge, "normal"));
    ply.set_attribute(wedge, *ply0.get_attribute(wedge, "uv"));
    ply.set_attribute(wedge, *ply0.get_attribute(wedge, "rgb"));
    ply.set_attribute(wedge, *ply0.get_attribute(wedge, "cusp"));
    assertx(ply._normals == ply0._normals && ply._uvs == ply0._uvs && ply._colors == ply0._colors);
    show_attributes(ply, wedge);
  }
  {
    PlyMesh ply = create_mesh_with_attributes();
    showf("set: faces, replacing the attribute within the material strings\n");
    ply._materials[0] += " rgb=(1 1 1)";
    ply.set_attribute(face, PlyMesh::Key{"rgb", 3, {1.f, 0.f, 0.f, 0.f, 0.f, 1.f}});
    ply.set_attribute(face, PlyMesh::Key{"hole", 0, {1.f, 0.f}});
    assertx(ply._face_colors.num() == 2);
    show_attributes(ply, face);
    ply.set_attribute(face, PlyMesh::Key{"rgb", 3, {NAN, NAN, NAN, 0.f, 0.f, 1.f}});
    assertx(ply._face_colors.empty());
    show_attributes(ply, face);
  }
  {
    PlyMesh ply = create_mesh_with_attributes();
    showf("copy\n");
    for (const auto& [old_name, new_name] :
         {std::pair{"normal", "normal2"}, std::pair{"rgb", "rgb2"}, std::pair{"sph", "uv"},
          std::pair{"absent", "cusp"}, std::pair{"sph", "sph"}})
      ply.copy_attribute(wedge, old_name, new_name);
    show_attributes(ply, wedge);
    ply.copy_attribute(wedge, "normal2", "normal");
    ply.copy_attribute(wedge, "rgb2", "rgb");  // The 3 decimals suffice to recover the 8-bit colors.
    assertx(ply._normals == ply0._normals && ply._colors == ply0._colors);
    ply.copy_attribute(face, "mat", "mat2");  // Non-numeric, and absent in the second face.
    ply.copy_attribute(face, "hole", "matid");
    ply.copy_attribute(edge, "sharp", "crease");
    for (const EElement element : {face, edge}) show_attributes(ply, element);
  }
  {
    PlyMesh ply = create_mesh_with_attributes();
    showf("assign\n");
    ply.assign_attribute(wedge, "flag", "");
    ply.assign_attribute(wedge, "sph", "2.5");
    ply.assign_attribute(wedge, "uv", "(0.5 0.25)");
    assertx(ply._uvs.num() == 4);
    ply.assign_attribute(edge, "sharp", "");
    ply.assign_attribute(face, "mat", "\"c d\"");
    ply.assign_attribute(face, "size", "3");
    for (const EElement element : {wedge, face, edge}) show_attributes(ply, element);
    showf("assign: faces with keys\n");
    ply._face_keys.push(PlyMesh::Key{"oldfid", 1, {7.f, NAN}});
    ply.assign_attribute(face, "size", "(4 5)");
    ply.assign_attribute(face, "mat", "\"e f\"");
    show_attributes(ply, face);
    showf("assign: faces without materials\n");
    ply._materials.init(0), ply._face_matids.init(0), ply._face_keys.init(0);
    ply.assign_attribute(face, "mat", "\"g h\"");
    show_attributes(ply, face);
  }
  {  // The results of these functions are valid contents of a file.
    PlyMesh ply = create_mesh_with_attributes();
    ply.remove_attribute(wedge, "nowhere");
    ply.copy_attribute(wedge, "rgb", "rgb2");
    ply.assign_attribute(edge, "width", "0.5");
    for (const bool binary : {true, false})
      showf("named attributes binary=%d same=%d\n", binary, same_meshes(ply, round_trip(ply, binary)));
  }
}

}  // namespace

int main() {
  test_round_trip();
  test_tristrips();
  test_wmesh();
  test_gmesh_to_ply();
  test_edge_face_keys();
  test_gmesh_strings();
  test_named_attributes();
}
