// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include <algorithm>  // std::stable_sort()
#include <cctype>     // std::isupper()

#include "libHh/Args.h"
#include "libHh/Bbox.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"  // inscribed_radius()
#include "libHh/HashPoint.h"
#include "libHh/Homogeneous.h"
#include "libHh/MeshOp.h"  // matid_color()
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/PlyMeshOp.h"
#include "libHh/Polygon.h"
#include "libHh/Set.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"
#include "progs/Filtermesh/mikktspace.h"
using namespace hh;

// Filterply applies some operations of Filtermesh directly to a PLY, OBJ, or .m file, without building a GMesh.
// Its output is that of "Filtermesh ... -toply" (apart from the header comments), except for the differences
// documented in libHh/PLY.md.

namespace {

using EElement = PlyMesh::EElement;

PlyMesh g_ply;
bool nooutput = false;
bool tomesh = false;
bool bndmerge = false;
// True if the PLY vertices are wedges identified by the element "wedge_vertex" (or by the "wid" keys of a .m file)
// whose numbering is kept, as GMesh::to_ply() keeps it through the "wid" keys of GMesh::from_ply(); else the
// wedges of each mesh vertex are regrouped by their attributes when writing.
bool keep_wedges = false;
int max_vertex_label = -1;  // The largest vertex label used so far, above which new vertices get their labels.
int max_face_label = -1;    // The largest face label used so far.

// Returns the number of instances of the element (wedges, faces, or edges).
[[nodiscard]] int num_instances(const PlyMesh& ply, EElement element) {
  return element == EElement::wedge  ? ply._points.num()
         : element == EElement::face ? ply.num_faces()
                                     : ply._edge_vertices.num();
}

// ** Adjacency.

unique_ptr<PlyAdjacency> g_adjacency;  // The adjacency of g_ply, if built and still valid.

const PlyAdjacency& adjacency() {
  if (!g_adjacency) {
    remove_illegal_elements(g_ply);
    g_adjacency = make_unique<PlyAdjacency>(g_ply);
  }
  return *g_adjacency;
}

void invalidate_adjacency() { g_adjacency = nullptr; }

// Returns the number of fans of faces (connected across edges) around each vertex.
[[nodiscard]] Array<int> count_vertex_fans(const PlyAdjacency& adj) {
  const PlyMesh& ply = adj.ply();
  Array<int> num_fans(ply.num_mesh_vertices(), 0);
  Array<bool> visited(adj.num_corners(), false);
  for_int(k0, adj.num_corners()) {
    if (visited[k0]) continue;
    num_fans[adj.vertex(k0)]++;
    visited[k0] = true;
    for (int k = adj.clw_corner(k0); k >= 0 && !visited[k]; k = adj.clw_corner(k)) visited[k] = true;
    for (int k = adj.ccw_corner(k0); k >= 0 && !visited[k]; k = adj.ccw_corner(k)) visited[k] = true;
  }
  return num_fans;
}

// Returns the fan index of each of the given corners, which are all those of some vertex, and sets num_fans.
[[nodiscard]] Array<int> vertex_fans(const PlyAdjacency& adj, CArrayView<int> corners, int& num_fans) {
  Array<int> fan(corners.num(), -1);
  num_fans = 0;
  const auto fan_of = [&](int k) -> int& { return fan[index(corners, k)]; };
  for_int(i0, corners.num()) {
    if (fan[i0] >= 0) continue;
    fan[i0] = num_fans;
    for (int k = adj.clw_corner(corners[i0]); k >= 0 && fan_of(k) < 0; k = adj.clw_corner(k)) fan_of(k) = num_fans;
    for (int k = adj.ccw_corner(corners[i0]); k >= 0 && fan_of(k) < 0; k = adj.ccw_corner(k)) fan_of(k) = num_fans;
    num_fans++;
  }
  return fan;
}

// Returns true if the face f is nice as in Mesh::is_nice(Face): it does not have several neighbors that are all
// the same face.  The faces with removed[f] are ignored.
[[nodiscard]] bool is_nice_face(const PlyAdjacency& adj, int f, CArrayView<bool> removed) {
  const PlyMesh& ply = adj.ply();
  int n = 0, first = -1;
  bool all_same = true;
  for_intL(k, ply._face_start[f], ply._face_start[f + 1]) {
    if (adj.opp(k) < 0) continue;
    const int f2 = adj.face(adj.opp(k));
    if (removed[f2]) continue;
    if (n++ == 0) {
      first = f2;
    } else if (f2 != first) {
      all_same = false;
    }
  }
  return n <= 1 || !all_same;
}

// ** Operations.

// Parse the elements "vfec" of the key operations of Filtermesh, where "v" and "c" both mean the wedges.
[[nodiscard]] Array<EElement> parse_elements(const string& elems) {
  if (elems.find_first_not_of("vfec") != string::npos) assertnever("Filterply: elements '" + elems + "' not in vfec");
  Array<EElement> elements;
  if (elems.contains('v') || elems.contains('c')) elements.push(EElement::wedge);
  if (elems.contains('f')) elements.push(EElement::face);
  if (elems.contains('e')) elements.push(EElement::edge);
  return elements;
}

void do_removekey(Args& args) {
  const string key = args.get_string();
  if (key == "wid") {
    keep_wedges = false;
    return;
  }
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge})
    g_ply.remove_attribute(element, key);
}

// Set the positions from the wedge attribute key, which must have the same value on all the wedges of each vertex.
void set_positions_from(const string& key_name) {
  const std::optional<PlyMesh::Key> key = g_ply.get_attribute(EElement::wedge, key_name);
  if (!key || key->dim < 1 || key->dim > 3) assertnever("Filterply: no attribute '" + key_name + "' of 1 to 3 values");
  const int nw = g_ply._points.num();
  for_int(w, nw) {
    if (!key->has_value(w)) assertnever("Filterply: a wedge lacks the attribute '" + key_name + "'");
    Point p{};
    for_int(c, key->dim) p[c] = key->values[w * key->dim + c];
    g_ply._points[w] = p;
  }
  const VertexLists vertex_wedges = VertexLists::wedges(g_ply);
  for_int(v, vertex_wedges.num()) {
    for (const int w : vertex_wedges[v])
      if (g_ply._points[w] != g_ply._points[vertex_wedges[v][0]])
        assertnever("Filterply: the wedges of a vertex have different values of '" + key_name + "'");
  }
  g_ply.remove_attribute(EElement::wedge, key_name);
}

void do_renamekey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string old_key = args.get_string(), new_key = args.get_string();
  for (const EElement element : elements) {
    if (element == EElement::wedge && old_key == "P") {
      PlyMesh::Key key{new_key, 3, Array<float>(g_ply._points.num() * 3)};
      for_int(w, g_ply._points.num()) key.values.segment<3>(w * 3) = g_ply._points[w];
      g_ply.set_attribute(element, std::move(key));
    } else if (element == EElement::wedge && new_key == "P") {
      set_positions_from(old_key);
    } else {
      if (new_key != "") g_ply.copy_attribute(element, old_key, new_key);
      if (new_key != old_key) g_ply.remove_attribute(element, old_key);
    }
  }
}

void do_copykey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string old_key = args.get_string(), new_key = args.get_string();
  for (const EElement element : elements) g_ply.copy_attribute(element, old_key, new_key);
}

// Ensure that the element "edge" lists every edge of the mesh (without attributes if it was absent).
void list_all_edges() {
  const PlyAdjacency& adj = adjacency();
  Set<uint64_t> listed;
  for (const Vec2<int>& edge : g_ply._edge_vertices) {
    const int v0 = g_ply.mesh_vertex(edge[0]), v1 = g_ply.mesh_vertex(edge[1]);
    listed.add(pack_int_pair(min(v0, v1), max(v0, v1)));
  }
  const int ne0 = g_ply._edge_vertices.num();
  for_int(k, adj.num_corners()) {
    if (adj.opp(k) >= 0 && adj.opp(k) < k) continue;
    const int v0 = adj.vertex(k), v1 = adj.dest_vertex(k);
    if (!listed.add(pack_int_pair(min(v0, v1), max(v0, v1)))) continue;
    g_ply._edge_vertices.push(V(g_ply._face_vertices[k], g_ply._face_vertices[adj.next(k)]));
  }
  const int added = g_ply._edge_vertices.num() - ne0;
  for (PlyMesh::Key& key : g_ply._edge_keys) {
    const int stride = max(key.dim, 1);
    for_int(i, added * stride) key.values.push(key.dim ? NAN : 0.f);
  }
}

void do_assignkey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string key = args.get_string(), value = args.get_string();
  for (const EElement element : elements) {
    if (element == EElement::edge) list_all_edges();
    g_ply.assign_attribute(element, key, value);
  }
}

void do_removeinfo() {
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge})
    for (const string& name : g_ply.attribute_names(element)) g_ply.remove_attribute(element, name);
  g_ply._materials.init(0);
  g_ply._face_matids.init(0);
  g_ply._edge_vertices.init(0);
  g_ply._edge_keys.init(0);
  keep_wedges = false;
}

void do_rmfaces(Args& args) {
  const string key = args.get_string();
  const int nf = g_ply.num_faces();
  Array<bool> remove(nf, false);
  const std::optional<PlyMesh::Key> face_key = g_ply.get_attribute(EElement::face, key);
  if (face_key) for_int(f, nf) remove[f] = face_key->has_value(f);
  const Array<bool> material_has_key =
      transformed(g_ply._materials, [&](const string& s) { return GMesh::string_has_key(s.c_str(), key.c_str()); });
  for_int(f, nf) {
    const int matid = g_ply.face_matid(f);
    if (matid < material_has_key.num() && material_has_key[matid]) remove[f] = true;
  }
  const int num_removed = narrow_cast<int>(ranges::count(remove, true));
  showdf("Removing %d out of %d faces\n", num_removed, nf);
  if (!num_removed) return;
  g_ply.remove_faces(remove);
  invalidate_adjacency();
}

void do_renumber() {
  g_ply._vertex_labels.init(0);
  g_ply._face_labels.init(0);
  max_vertex_label = g_ply.num_mesh_vertices() - 1;
  max_face_label = g_ply.num_faces() - 1;
}

void print_bbox() {
  const Bbox bbox{g_ply._points};
  showdf("Bbox %g %g %g  %g %g %g\n", bbox[0, 0], bbox[0, 1], bbox[0, 2], bbox[1, 0], bbox[1, 1], bbox[1, 2]);
}

void do_bbox() {
  print_bbox();
  nooutput = true;
}

void do_flip() {
  for_int(f, g_ply.num_faces()) {
    const int k0 = g_ply._face_start[f], k1 = g_ply._face_start[f + 1];
    std::reverse(g_ply._face_vertices.data() + k0, g_ply._face_vertices.data() + k1);
  }
  invalidate_adjacency();
}

// Split each mesh vertex into one vertex per group of its corners, as Filtermesh does: a group is a maximal run of
// corners around the vertex (across edges that are not sharp) that have the same wedge, or, if the wedges are not
// kept, wedges with the same attributes.  Each group gets its own wedge (a copy if the wedge spans several
// groups), which becomes its own vertex.  The first new vertex of each old vertex keeps its label, and the others
// get new ones.  The isolated vertices are removed, and the edge attributes are kept only between vertices that
// are not split.
void do_splitcorners() {
  const PlyAdjacency& adj = adjacency();
  g_ply.ensure_wedge_vertex();
  g_ply.ensure_vertex_labels();
  const VertexLists vertex_corners = VertexLists::corners(g_ply);
  const int nv = vertex_corners.num();
  Set<uint64_t> sharp_edges;
  if (const std::optional<PlyMesh::Key> sharp = g_ply.get_attribute(EElement::edge, "sharp")) {
    for_int(i, g_ply._edge_vertices.num()) {
      if (!sharp->has_value(i)) continue;
      const int v0 = g_ply._wedge_vertex[g_ply._edge_vertices[i][0]],
                v1 = g_ply._wedge_vertex[g_ply._edge_vertices[i][1]];
      sharp_edges.add(pack_int_pair(min(v0, v1), max(v0, v1)));
    }
  }
  const auto same_wedge = [&](int w1, int w2) {
    return w1 == w2 || (!keep_wedges && g_ply.same_wedge_attributes(w1, w2));
  };
  Array<bool> is_split(nv, false);
  Array<int> claimed(g_ply._points.num(), -1);  // The group that claimed each wedge, as a corner index.
  for_int(v, nv) {
    const CArrayView<int> corners = vertex_corners[v];
    // Label the groups of corners by a union-find over the corner positions.
    Array<int> parent(range(corners.num()));
    const auto find = [&](int i) {
      while (parent[i] != i) i = parent[i] = parent[parent[i]];
      return i;
    };
    const auto position = [&](int k) {
      return narrow_cast<int>(std::find(corners.begin(), corners.end(), k) - corners.begin());
    };
    for_int(i, corners.num()) {
      const int k = corners[i], k2 = adj.clw_corner(k);
      if (k2 < 0 || !same_wedge(g_ply._face_vertices[k], g_ply._face_vertices[k2])) continue;
      const int v1 = adj.dest_vertex(k);
      if (sharp_edges.contains(pack_int_pair(min(v, v1), max(v, v1)))) continue;
      parent[find(position(k2))] = find(i);
    }
    // The wedge of each group: that of its first corner, or a copy if another group already claimed it.
    Array<int> group_wedge(corners.num(), -1);
    int num_groups = 0;
    for_int(i, corners.num()) {
      const int g = find(i);
      int& gw = group_wedge[g];
      if (gw < 0) {
        num_groups++;
        const int w = g_ply._face_vertices[corners[g]];
        if (claimed[w] < 0) {
          claimed[w] = corners[g];
          gw = w;
        } else {
          gw = g_ply.append_wedge_copy(w, v);
          claimed.push(corners[g]);
        }
      }
      g_ply._face_vertices[corners[i]] = gw;
    }
    is_split[v] = num_groups > 1;
  }
  // Drop the wedges used by no face.
  {
    const int nw = g_ply._points.num();
    Array<bool> used(nw, false);
    for (const int w : g_ply._face_vertices) used[w] = true;
    Array<int> kept;
    for_int(w, nw) if (used[w]) kept.push(w);
    Array<bool> remove_edge(g_ply._edge_vertices.num(), false);
    for_int(i, remove_edge.num()) {
      remove_edge[i] = is_split[g_ply._wedge_vertex[g_ply._edge_vertices[i][0]]] ||
                       is_split[g_ply._wedge_vertex[g_ply._edge_vertices[i][1]]];
    }
    g_ply.remove_edges(remove_edge);
    g_ply.select_wedges(kept);
  }
  // Each wedge becomes its own vertex.
  const int nw = g_ply._points.num();
  Array<bool> seen(nv, false);
  Array<int> vertex_labels(nw);
  for_int(w, nw) {
    const int v = g_ply._wedge_vertex[w];
    vertex_labels[w] = seen[v] ? ++max_vertex_label : g_ply._vertex_labels[v];
    seen[v] = true;
  }
  g_ply._vertex_labels = std::move(vertex_labels);
  g_ply._wedge_vertex.init(0);
  keep_wedges = false;
  invalidate_adjacency();
}

void do_transf(Args& args) {
  const Frame frame = FrameIO::parse_frame(args.get_string());
  showdf("Applying transform; normals (if any) may be wrong\n");
  for (Point& p : g_ply._points) p = p * frame;
}

void do_normaltransf(Args& args) {
  Frame frame = FrameIO::parse_frame(args.get_string());
  assertw(is_zero(frame.p()));  // No translation.
  frame.p() = Point(0.f, 0.f, 0.f);
  if (g_ply._normals.num()) {
    for (Vector& n : g_ply._normals) n = n * frame;
  } else if (std::optional<PlyMesh::Key> key = g_ply.get_attribute(EElement::wedge, "normal"); key && key->dim == 3) {
    for_int(w, g_ply._points.num()) {
      if (!key->has_value(w)) continue;
      Vec3<float>& n = key->values.segment<3>(w * 3);
      n = Vector(n) * frame;
    }
    g_ply.set_attribute(EElement::wedge, std::move(*key));
  }
}

void do_uvtopos() {
  const bool keep_uv = getenv_bool("KEEPUV");
  PlyMesh::Key key{"uvpos", 3, Array<float>(g_ply._points.num() * 3)};
  const std::optional<PlyMesh::Key> uv = g_ply.get_attribute(EElement::wedge, "uv");
  if (!uv || uv->dim != 2) assertnever("Filterply: -uvtopos requires the attribute uv");
  for_int(w, g_ply._points.num()) {
    key.values.segment<2>(w * 3) = uv->values.segment<2>(w * 2);
    key.values[w * 3 + 2] = 0.f;
  }
  g_ply.set_attribute(EElement::wedge, std::move(key));
  set_positions_from("uvpos");
  if (!keep_uv) g_ply.remove_attribute(EElement::wedge, "uv");
}

void do_checkcorners(Args& args) {
  const string key_name = args.get_string();
  const std::optional<PlyMesh::Key> key = g_ply.get_attribute(EElement::wedge, key_name);
  const int nv = g_ply.num_mesh_vertices();
  const VertexLists vertex_wedges = VertexLists::wedges(g_ply);
  Array<int> num_corners(nv, 0), num_corners_with_key(nv, 0);
  for (const int w : g_ply._face_vertices) {
    const int v = g_ply.mesh_vertex(w);
    num_corners[v]++;
    if (key && key->has_value(w)) num_corners_with_key[v]++;
  }
  const auto same_value = [&](int w1, int w2) {
    const int stride = max(key->dim, 1);
    return std::memcmp(&key->values[w1 * stride], &key->values[w2 * stride], stride * sizeof(float)) == 0;
  };
  int nv_none = 0, nv_just_v = 0, nv_all_c = 0, nv_some_c = 0;
  for_int(v, nv) {
    const CArrayView<int> wedges = vertex_wedges[v];
    // As in GMesh::from_ply(), the key is in the vertex string if it has the same value on all the wedges.
    const bool uniform = !key || ranges::all_of(wedges, [&](int w) { return same_value(w, wedges[0]); });
    if (uniform) {
      if (key && key->has_value(wedges[0])) {
        nv_just_v++;
      } else {
        nv_none++;
      }
    } else if (!num_corners_with_key[v]) {
      nv_none++;
    } else if (num_corners_with_key[v] < num_corners[v]) {
      nv_some_c++;
    } else {
      nv_all_c++;
    }
  }
  const int nv_both_v_and_c = 0;
  showdf("Key=%-8s nv_none=%d nv_just_v=%d nv_all_c=%d  nv_both_v_and_c=%d nv_some_c=%d\n",  //
         key_name.c_str(), nv_none, nv_just_v, nv_all_c, nv_both_v_and_c, nv_some_c);
  assertw(!nv_some_c);
}

// Read the rest of a mesh in the format OBJ or .m, after any initial lines starting with '#'.  Sets has_wids as
// PlyMesh::read_m() does.
[[nodiscard]] PlyMesh read_obj_or_m(std::istream& is, bool& has_wids) {
  has_wids = false;
  // The lines of a .m file start with an uppercase letter, unlike those of an OBJ file.
  if (std::isupper(is.peek())) return PlyMesh::read_m(is, &has_wids);
  return PlyMesh::read_obj(is);  // It dies on another format.
}

// Append the mesh other to g_ply, giving its vertices and faces new labels.
void merge_mesh(PlyMesh& other) {
  g_ply.ensure_wedge_vertex();
  other.ensure_wedge_vertex();
  g_ply.ensure_vertex_labels();
  g_ply.ensure_face_labels();
  const int nw0 = g_ply._points.num(), nv0 = g_ply.num_mesh_vertices(), nf0 = g_ply.num_faces();
  const int nw1 = other._points.num(), nv1 = other.num_mesh_vertices(), nf1 = other.num_faces();
  // The attributes, concatenated with absent values where a mesh lacks them.
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge}) {
    Array<string> names = g_ply.attribute_names(element);
    names.push_array(other.attribute_names(element));
    const int n0 = num_instances(g_ply, element), n1 = num_instances(other, element);
    Array<PlyMesh::Key> keys;
    for (const string& name : names) {
      if (ranges::any_of(keys, [&](const PlyMesh::Key& key) { return key.name == name; })) continue;
      std::optional<PlyMesh::Key> key0 = g_ply.get_attribute(element, name);
      std::optional<PlyMesh::Key> key1 = other.get_attribute(element, name);
      if (!key0 && !key1) continue;  // Only within the material strings.
      const int dim = key0 ? key0->dim : key1->dim;
      if (key0 && key1 && key0->dim != key1->dim) assertnever("Filterply: attribute '" + name + "' differs in dim");
      const int stride = max(dim, 1);
      const float absent = dim ? NAN : 0.f;
      PlyMesh::Key key{name, dim, {}};
      if (key0) {
        key.values = std::move(key0->values);
      } else {
        key.values.init(n0 * stride, absent);
      }
      if (key1) {
        key.values.push_array(key1->values);
      } else {
        for_int(i, n1 * stride) key.values.push(absent);
      }
      keys.push(std::move(key));
    }
    for (const PlyMesh::Key& key : keys) g_ply.remove_attribute(element, key.name);
    if (element == EElement::wedge) {
      g_ply._points.push_array(other._points);
      for (const int v : other._wedge_vertex) g_ply._wedge_vertex.push(nv0 + v);
      for_int(v, nv1) g_ply._vertex_labels.push(++max_vertex_label);
    } else if (element == EElement::face) {
      for (const int w : other._face_vertices) g_ply._face_vertices.push(nw0 + w);
      for (const int k : other._face_start.slice(1, nf1 + 1)) g_ply._face_start.push(g_ply._face_start[nf0] + k);
      if (g_ply._materials.empty() && nf0) g_ply._materials.push("");
      const int nm0 = g_ply._materials.num();
      if (g_ply._face_matids.empty()) g_ply._face_matids.init(nf0, 0);
      for_int(f, nf1) g_ply._face_matids.push(nm0 + other.face_matid(f));
      g_ply._materials.push_array(other._materials);
      if (other._materials.empty() && nf1) g_ply._materials.push("");
      for_int(f, nf1) g_ply._face_labels.push(++max_face_label);
    } else {
      for (const Vec2<int>& edge : other._edge_vertices) g_ply._edge_vertices.push(V(nw0 + edge[0], nw0 + edge[1]));
    }
    for (PlyMesh::Key& key : keys) g_ply.set_attribute(element, std::move(key));
  }
  dummy_use(nw1);
  keep_wedges = false;
  invalidate_adjacency();
}

void do_merge(Args& args) {
  HH_TIMER("_merge");
  while (!args.empty() && args.peek_string()[0] != '-') {
    const string filename = args.get_filename();
    PlyMesh other;
    {
      RFile fi(filename);
      if (fi().peek() == 'p') {
        other = PlyMesh::read_ply(fi());
      } else {
        for (string line; fi().peek() == '#';) assertx(my_getline(fi(), line, false));
        bool unused_has_wids;  // The wedges are regrouped after the merge.
        other = read_obj_or_m(fi(), unused_has_wids);
      }
    }
    other.fold_corner_uvs();
    remove_illegal_elements(other);
    const PlyAdjacency adj(other);
    showdf("%s:\n", filename.c_str());
    showdf("  %s\n", ply_genus_string(adj).c_str());
    merge_mesh(other);
  }
}

void do_genus() { showdf("%s\n", ply_genus_string(adjacency()).c_str()); }

void do_nice() {
  const PlyAdjacency& adj = adjacency();
  assertx(ranges::all_of(count_vertex_fans(adj), [](int num_fans) { return num_fans <= 1; }));
  const Array<bool> removed(g_ply.num_faces(), false);
  for_int(f, g_ply.num_faces()) assertx(is_nice_face(adj, f, removed));
}

void do_fixvertices() {
  const PlyAdjacency& adj = adjacency();
  g_ply.ensure_vertex_labels();
  HH_STAT(Svnrings);
  const Array<int> vertex_num_fans = count_vertex_fans(adj);
  const bool all_nice = ranges::all_of(vertex_num_fans, [](int n) { return n <= 1; });
  const VertexLists vertex_corners = all_nice ? VertexLists() : VertexLists::corners(g_ply);
  for_int(v, all_nice ? 0 : vertex_corners.num()) {
    if (vertex_num_fans[v] <= 1) continue;
    const CArrayView<int> corners = vertex_corners[v];
    int num_fans;
    const Array<int> fan = vertex_fans(adj, corners, num_fans);
    Svnrings.enter(num_fans);
    // The fan of the first corner keeps the vertex; each other fan gets a new vertex, with copies of its wedges.
    const int fan0 = fan[0];
    Array<int> new_vertex(num_fans, -1);
    Map<uint64_t, int> new_wedge;  // The new wedge of each (fan, old wedge), as pack_int_pair(fan, w).
    for_int(i, corners.num()) {
      if (fan[i] == fan0) continue;
      int& vnew = new_vertex[fan[i]];
      if (vnew < 0) {
        vnew = g_ply._vertex_labels.num();
        g_ply._vertex_labels.push(++max_vertex_label);
      }
      const int k = corners[i], w = g_ply._face_vertices[k];
      bool is_new;
      int& neww = new_wedge.enter(pack_int_pair(fan[i], w), -1, is_new);
      if (is_new) neww = g_ply.append_wedge_copy(w, vnew);
      g_ply._face_vertices[k] = neww;
    }
  }
  showdf("Fixed %d vertices\n", Svnrings.inum());
  if (Svnrings.inum()) {
    // In Filtermesh, the "wid" keys of the corners of a split vertex then span two vertices, so its
    // GMesh::to_ply() regroups the wedges.
    keep_wedges = false;
    invalidate_adjacency();
  }
}

void do_fixfaces() {
  const PlyAdjacency& adj = adjacency();
  const int nf = g_ply.num_faces();
  const Array<bool> none(nf, false);
  Array<bool> candidate(nf);
  parallel_for(range(nf), [&](const int f) { candidate[f] = !is_nice_face(adj, f, none); });
  Array<bool> removed(nf, false);
  int num_fixed = 0;
  for_int(f, nf) {
    if (!candidate[f] || is_nice_face(adj, f, removed)) continue;  // The other face may be gone now.
    removed[f] = true;
    num_fixed++;
  }
  showdf("Fixed %d faces\n", num_fixed);
  if (!num_fixed) return;
  g_ply.remove_faces(removed);
  invalidate_adjacency();
}

// Remove the faces of the given components, the vertices left without faces by that removal, and then (with a
// message) the other isolated vertices, as Filtermesh's remove_component() and remove_isolated_vertices().
void remove_components(CArrayView<int> label, CArrayView<bool> remove_component) {
  const int nf = g_ply.num_faces(), nv = g_ply.num_mesh_vertices();
  const Array<bool> remove_face = Array<bool>::create(nf, [&](int f) { return remove_component[label[f]]; });
  Array<bool> touched(nv, false), has_face(nv, false);
  for_int(f, nf) {
    for (const int w : g_ply.face(f)) (remove_face[f] ? touched : has_face)[g_ply.mesh_vertex(w)] = true;
  }
  g_ply.remove_faces(remove_face);
  const Array<bool> remove1 = Array<bool>::create(nv, [&](int v) { return touched[v] && !has_face[v]; });
  const Array<bool> remove2 = Array<bool>::create(nv, [&](int v) { return !touched[v] && !has_face[v]; });
  const int num_isolated = narrow_cast<int>(ranges::count(remove2, true));
  const Array<bool> remove = Array<bool>::create(nv, [&](int v) { return remove1[v] || remove2[v]; });
  g_ply.remove_vertices(remove);
  if (num_isolated) showdf("Removed %d isolated vertices\n", num_isolated);
  if (contains(remove_face, true) || contains(remove, true)) invalidate_adjacency();
}

void do_rmcomp(Args& args) {
  HH_TIMER("_rmcomp");
  const int maxnumf = args.get_int();
  int num_components;
  const Array<int> label = face_components(adjacency(), num_components);
  Array<int> size(num_components, 0);
  for (const int c : label) size[c]++;
  Array<bool> remove(num_components, false);
  HH_STAT(Sfacesrem);
  for_int(c, num_components) {
    if (size[c] >= maxnumf) continue;
    Sfacesrem.enter(size[c]);
    remove[c] = true;
  }
  showdf("Removed %d out of %d mesh components\n", Sfacesrem.inum(), num_components);
  remove_components(label, remove);
}

void do_rmcompn(Args& args) {
  HH_TIMER("_rmcompn");
  const int ncomp = args.get_int();
  int num_components;
  const Array<int> label = face_components(adjacency(), num_components);
  Array<int> size(num_components, 0);
  for (const int c : label) size[c]++;
  // The components by increasing size, and then by first face (their labels are in order of first face).
  Array<int> order(range(num_components));
  std::stable_sort(order.begin(), order.end(), [&](int c1, int c2) { return size[c1] < size[c2]; });
  Array<bool> remove(num_components, false);
  HH_STAT(Sfacesrem);
  for_int(i, max(num_components - ncomp, 0)) {
    Sfacesrem.enter(size[order[i]]);
    remove[order[i]] = true;
  }
  showdf("Removed %d out of %d mesh components\n", Sfacesrem.inum(), num_components);
  remove_components(label, remove);
}

void do_gmerge() {
  HH_TIMER("_gmerge");
  g_ply.ensure_wedge_vertex();
  g_ply.ensure_vertex_labels();
  if (bndmerge) (void)adjacency();  // Built first, since it may remove illegal faces.
  const int nv = g_ply.num_mesh_vertices(), nf = g_ply.num_faces();
  Array<bool> boundary(nv, !bndmerge);
  if (bndmerge) {
    const PlyAdjacency& adj = adjacency();
    for_int(k, adj.num_corners()) {
      if (adj.opp(k) >= 0) continue;
      boundary[adj.vertex(k)] = boundary[adj.dest_vertex(k)] = true;
    }
  }
  const VertexLists vertex_wedges = VertexLists::wedges(g_ply);
  // As Filtermesh's geometric_merge(): the positions are compared after mapping the bounding box to a small cube.
  const Frame xform = Bbox{g_ply._points}.get_frame_to_small_cube();
  Array<int> new_vertex(nv), rep;  // The new vertex of each vertex, and the old vertex representing each new one.
  {
    HashPoint hp;
    Array<int> group_vertex;  // The new vertex of each group of HashPoint.
    for_int(v, nv) {
      const Point& p = g_ply._points[vertex_wedges[v][0]];
      const int i = boundary[v] ? hp.enter(p * xform) : -1;
      if (i == -1 || i == group_vertex.num()) {
        new_vertex[v] = rep.num();
        rep.push(v);
        if (i >= 0) group_vertex.push(new_vertex[v]);
      } else {
        new_vertex[v] = group_vertex[i];
        HH_SSTAT(Smerged, dist(p, g_ply._points[vertex_wedges[rep[new_vertex[v]]][0]]));
      }
    }
    showdf("gmerge: will keep %d/%d vertices\n", rep.num(), nv);
  }
  for_int(w, g_ply._points.num()) {
    const int vnew = new_vertex[g_ply._wedge_vertex[w]];
    g_ply._wedge_vertex[w] = vnew;
    g_ply._points[w] = g_ply._points[vertex_wedges[rep[vnew]][0]];
  }
  g_ply._vertex_labels = transformed(rep, [&](int v) { return g_ply._vertex_labels[v]; });
  // The faces with the same cycle of new vertices as an earlier face, or the reverse cycle of any face, are removed.
  const auto cycle = [&](int f, bool reversed) {
    Array<int> vertices = transformed(g_ply.face(f), [&](int w) { return g_ply._wedge_vertex[w]; });
    if (reversed) std::reverse(vertices.begin(), vertices.end());
    const int n = vertices.num();
    int mini = 0;
    for_int(i, n) if (g_ply._vertex_labels[vertices[i]] < g_ply._vertex_labels[vertices[mini]]) mini = i;
    return Array<int>::create(n, [&](int i) { return vertices[(mini + i) % n]; });
  };
  struct hash_cycle {
    size_t operator()(const Array<int>& ar) const {
      size_t h = 0;
      for (const int v : ar) h = h * 13 + v;
      return h;
    }
  };
  Set<Array<int>, hash_cycle> cycles;
  Array<bool> remove(nf, false);
  for_int(f, nf) {
    if (g_ply.face(f).num() < 3) continue;
    if (!cycles.add(cycle(f, false))) {
      Warning("Eliminating duplicate face");
      remove[f] = true;
    }
  }
  for_int(f, nf) {
    if (remove[f] || g_ply.face(f).num() < 3) continue;
    if (cycles.contains(cycle(f, true))) {
      Warning("Eliminating reverse-duplicate face");
      remove[f] = true;
    }
  }
  showdf("gmerge: will keep %d/%d faces\n", nf - narrow_cast<int>(ranges::count(remove, true)), nf);
  // Drop the corners whose vertex repeats the previous one (or the first one), and the faces left with fewer than 3.
  {
    Array<int> face_vertices, face_start{0};
    for_int(f, nf) {
      const int start = face_vertices.num();
      for_intL(k, g_ply._face_start[f], g_ply._face_start[f + 1]) {
        const int w = g_ply._face_vertices[k], v = g_ply._wedge_vertex[w];
        if (face_vertices.num() > start &&
            (g_ply._wedge_vertex[face_vertices.last()] == v || g_ply._wedge_vertex[face_vertices[start]] == v))
          continue;
        face_vertices.push(w);
      }
      if (face_vertices.num() - start < 3) remove[f] = true;
      face_start.push(face_vertices.num());
    }
    g_ply._face_vertices = std::move(face_vertices);
    g_ply._face_start = std::move(face_start);
  }
  g_ply.remove_faces(remove);
  // As in Filtermesh, the faces of the merged mesh are renumbered.
  g_ply._face_labels.init(0);
  max_face_label = g_ply.num_faces() - 1;
  invalidate_adjacency();
}

float checkflat = 0.f;

// Triangulate each face with more than 3 vertices, as Filtermesh does: if checkflat is positive and the face is
// flat within checkflat (relative to the square root of its area), by splitting it along the diagonal from its
// first to its third vertex (repeatedly); otherwise, by a center split, which adds a vertex at the centroid, with
// the normal of the polygon and the mean rgb and uv if all the corners have them.  The new faces are appended,
// with new labels.
void do_triangulate() {
  g_ply.ensure_wedge_vertex();
  g_ply.ensure_vertex_labels();
  g_ply.ensure_face_labels();
  const int nf = g_ply.num_faces();
  HH_STAT(Sfverts);
  for_int(f, nf) if (g_ply.face(f).num() > 3) Sfverts.enter(g_ply.face(f).num());
  showdf("Found %d faces to triangulate\n", Sfverts.inum());
  if (!Sfverts.inum()) {
    Sfverts.set_print(false);
    return;
  }
  // The undirected edges between mesh vertices, to detect an existing diagonal.
  Set<uint64_t> edges;
  const auto add_edge = [&](int w0, int w1) {
    const int v0 = g_ply._wedge_vertex[w0], v1 = g_ply._wedge_vertex[w1];
    return edges.add(pack_int_pair(min(v0, v1), max(v0, v1)));
  };
  const auto has_edge = [&](int w0, int w1) {
    const int v0 = g_ply._wedge_vertex[w0], v1 = g_ply._wedge_vertex[w1];
    return edges.contains(pack_int_pair(min(v0, v1), max(v0, v1)));
  };
  for_int(f, nf) {
    const CArrayView<int> face = g_ply.face(f);
    for_int(i, face.num())(void) add_edge(face[i], face[(i + 1) % face.num()]);
  }
  // The attributes "normal", "rgb", and "uv" of the wedges, which a center split interpolates.
  std::optional<PlyMesh::Key> interpolated[3];
  const char* const interpolated_names[3] = {"normal", "rgb", "uv"};
  for_int(i, 3) interpolated[i] = g_ply.get_attribute(EElement::wedge, interpolated_names[i]);
  Array<bool> remove(nf, false);
  Array<int> new_face_vertices, new_face_start{0}, new_face_source;
  const auto output_face = [&](CArrayView<int> wedges, int f) {
    new_face_vertices.push_array(wedges);
    new_face_start.push(new_face_vertices.num());
    new_face_source.push(f);
  };
  const auto center_split = [&](CArrayView<int> wedges, int f) {
    // In Filtermesh, the corners of the new vertex have no "wid" key, so its GMesh::to_ply() regroups the wedges.
    keep_wedges = false;
    Polygon poly;
    for (const int w : wedges) poly.push(g_ply._points[w]);
    const int vnew = g_ply._vertex_labels.num();
    g_ply._vertex_labels.push(++max_vertex_label);
    const int wnew = g_ply.append_wedge_copy(wedges[0], vnew);
    g_ply._points[wnew] = mean(poly);
    for_int(i, 3) {
      if (!interpolated[i]) continue;
      PlyMesh::Key& key = *interpolated[i];
      const int dim = key.dim;
      const bool have_all = ranges::all_of(wedges, [&](int w) { return key.has_value(w); });
      Array<float> value(dim, have_all ? 0.f : NAN);
      if (have_all) {
        if (i == 0) {
          const Vector normal = poly.get_normal();
          for_int(c, dim) value[c] = normal[c];
        } else {
          for (const int w : wedges) value += key.values.segment(w * dim, dim);
          value /= float(wedges.num());
        }
      }
      key.values.push_array(value);
    }
    for_int(i, wedges.num()) output_face(V(wedges[i], wedges[(i + 1) % wedges.num()], wnew), f);
  };
  for_int(f, nf) {
    if (g_ply.face(f).num() <= 3) continue;
    remove[f] = true;
    Array<int> wedges(g_ply.face(f));
    for (;;) {
      bool is_flat = false;
      if (checkflat) {
        Polygon poly;
        for (const int w : wedges) poly.push(g_ply._points[w]);
        const Vector nor = poly.get_normal();
        const float d = poly.get_planec(nor);
        float tol = poly.get_tolerance(nor, d);
        if (tol) tol /= sqrt(poly.get_area());
        is_flat = tol < checkflat;
      }
      if (!is_flat) {
        center_split(wedges, f);
        break;
      }
      Warning("face flat enough, so triangulated without centersplit");
      if (has_edge(wedges[0], wedges[2])) {
        Warning("Edge already exists, so give up and do centersplit");
        center_split(wedges, f);
        break;
      }
      (void)add_edge(wedges[0], wedges[2]);
      output_face(V(wedges[0], wedges[1], wedges[2]), f);
      Array<int> rest{wedges[2]};
      for_intL(i, 3, wedges.num()) rest.push(wedges[i]);
      rest.push(wedges[0]);
      wedges = std::move(rest);
      if (wedges.num() == 3) {
        output_face(wedges, f);
        break;
      }
    }
  }
  for_int(i, 3) {
    if (!interpolated[i]) continue;
    g_ply.remove_attribute(EElement::wedge, interpolated_names[i]);
    g_ply.set_attribute(EElement::wedge, std::move(*interpolated[i]));
  }
  // Append the new faces, with the attributes of their source faces, and remove the split faces.
  const int num_new = new_face_source.num();
  for_int(i, num_new) {
    const int f = new_face_source[i];
    for_intL(k, new_face_start[i], new_face_start[i + 1]) g_ply._face_vertices.push(new_face_vertices[k]);
    g_ply._face_start.push(g_ply._face_vertices.num());
    if (g_ply._face_matids.num()) {
      const int matid = g_ply._face_matids[f];  // (A copy, since push() may reallocate the array.)
      g_ply._face_matids.push(matid);
    }
    g_ply._face_labels.push(++max_face_label);
    if (g_ply._face_colors.num()) g_ply._face_colors.push(Pixel(g_ply._face_colors[f]));
    for (PlyMesh::Key& key : g_ply._face_keys) {
      const int stride = max(key.dim, 1);
      for_int(c, stride) key.values.push(float(key.values[f * stride + c]));
    }
  }
  for_int(i, num_new) remove.push(false);
  g_ply.remove_faces(remove);
  invalidate_adjacency();
}

// Assign to each face an rgb color based on the key "matid" of its material string.
void do_colormatid() {
  const int nf = g_ply.num_faces(), nm = g_ply._materials.num();
  string str;
  const Array<std::optional<Vec3<float>>> colors = transformed(g_ply._materials, [&](const string& material) {
    const char* s = GMesh::string_key(str, material.c_str(), "matid");
    return s ? std::optional(matid_color(to_int(s))) : std::nullopt;
  });
  const auto has_color = [&](int f) { return g_ply.face_matid(f) < nm && colors[g_ply.face_matid(f)]; };
  if (const int num_missing = narrow_cast<int>(ranges::count_if(range(nf), [&](int f) { return !has_color(f); })))
    showdf("Found %d faces without any matid\n", num_missing);
  if (std::optional<PlyMesh::Key> key = g_ply.get_attribute(EElement::face, "rgb"); key && key->dim == 3) {
    for_int(f, nf) if (has_color(f)) key->values.segment<3>(f * 3) = *colors[g_ply.face_matid(f)];
    g_ply.set_attribute(EElement::face, std::move(*key));
  } else {
    for_int(matid, nm) {
      if (!colors[matid]) continue;
      g_ply._materials[matid] = GMesh::string_update(g_ply._materials[matid], "rgb", csform_vec(str, *colors[matid]));
    }
  }
}

// Set a wedge attribute from its values per corner.
void set_corner_attribute(PlyMesh::Key key) {
  // In Filtermesh, if some wedge is split, the "wid" keys become inconsistent, so GMesh::to_ply() regroups the wedges.
  if (g_ply.set_corner_attribute(std::move(key))) keep_wedges = false;
}

// Assign a normal to each wedge that lacks one, as Filtermesh does (see Vnors): the faces around a vertex are
// divided into fans at the sharp edges and, if the wedges are kept, at the boundaries of the wedges; the normal of
// a fan is the average of its face normals, weighted by their angles at the vertex.  (If only some corners of a
// vertex have normals, Filtermesh assigns a zero normal to the others if there are several fans.)
void do_assign_normals() {
  HH_TIMER("_assign_normals");
  const PlyAdjacency& adj = adjacency();
  g_ply.ensure_wedge_vertex();
  const int nw = g_ply._points.num(), nc = adj.num_corners();
  const VertexLists vertex_corners = VertexLists::corners(g_ply);
  Set<uint64_t> sharp_edges;
  if (const std::optional<PlyMesh::Key> sharp = g_ply.get_attribute(EElement::edge, "sharp")) {
    for_int(i, g_ply._edge_vertices.num()) {
      if (!sharp->has_value(i)) continue;
      const Vec2<int> vertices = transformed(g_ply._edge_vertices[i], [&](int w) { return g_ply._wedge_vertex[w]; });
      sharp_edges.add(pack_int_pair(min(vertices), max(vertices)));
    }
  }
  const std::optional<PlyMesh::Key> cusp = g_ply.get_attribute(EElement::wedge, "cusp");
  std::optional<PlyMesh::Key> previous = g_ply.get_attribute(EElement::wedge, "normal");
  if (previous && previous->dim != 3) assertnever("Filterply: the attribute 'normal' does not have 3 components");
  if (!previous) previous = PlyMesh::Key{"normal", 3, Array<float>(nw * 3, NAN)};
  const auto wedge = [&](int k) { return g_ply._face_vertices[k]; };
  const auto point = [&](int k) -> const Point& { return g_ply._points[wedge(k)]; };
  // The edge from the vertex of corner k to that of the previous corner is that to the next face counterclockwise.
  const auto is_sharp = [&](int k) {
    const int k2 = adj.ccw_corner(k);
    if (k2 < 0) return true;
    if (keep_wedges && wedge(k) != wedge(k2)) return true;
    if (sharp_edges.empty()) return false;
    const int v = adj.vertex(k), v2 = adj.vertex(adj.prev(k));
    return sharp_edges.contains(pack_int_pair(min(v, v2), max(v, v2)));
  };
  Array<Vector> face_normals(g_ply.num_faces());
  parallel_for({.cycles_per_elem = 200}, range(face_normals.num()), [&](const int f) {
    Polygon poly;
    for (const int w : g_ply.face(f)) poly.push(g_ply._points[w]);
    face_normals[f] = poly.get_normal();
  });
  PlyMesh::Key key{"normal", 3, Array<float>(nc * 3)};
  const auto process_vertex = [&](int v) {
    const CArrayView<int> corners = vertex_corners[v];
    if (corners.empty()) return;
    bool all_present = true, any_present = false;
    for (const int k : corners) {
      const bool present = previous->has_value(wedge(k));
      all_present = all_present && present, any_present = any_present || present;
      if (present) key.values.segment<3>(k * 3) = previous->values.segment<3>(wedge(k) * 3);
    }
    if (all_present) return;
    if (any_present) Warning("Missing corner normal, using estimated normal");
    bool is_cusp = false;  // At a cusp, every edge is sharp, unless there are several sharp edges.
    if (cusp && cusp->has_value(wedge(corners[0]))) {
      int num_sharp = 0;
      for (const int k : corners) num_sharp += (is_sharp(k) ? 1 : 0) + (adj.clw_corner(k) < 0 ? 1 : 0);
      is_cusp = num_sharp < 2;
    }
    InlinedArray<int, 16> visited, fan;
    for (const int k0 : corners) {
      if (contains(visited, k0)) continue;
      // Find the most clockwise corner of the fan, or k0 if the fan is closed.
      int first = k0;
      while (!is_cusp) {
        const int k = adj.clw_corner(first);
        if (k < 0 || is_sharp(k)) break;
        first = k;
        if (first == k0) break;
      }
      fan.init(0);
      Vector normal{};
      for (int k = first;;) {
        fan.push(k);
        const Vector& face_normal = face_normals[adj.face(k)];
        if (!is_zero(face_normal)) {  // A degenerate face contributes nothing.
          normal += face_normal * angle_between_unit_vectors(ok_normalized(point(adj.next(k)) - point(k)),
                                                             ok_normalized(point(adj.prev(k)) - point(k)));
        }
        if (is_cusp || is_sharp(k)) break;
        k = adj.ccw_corner(k);
        if (k == first) break;
      }
      assertw(normal.normalize());
      for (const int k : fan) {
        visited.push(k);
        if (!previous->has_value(wedge(k))) key.values.segment<3>(k * 3) = normal;
      }
    }
  };
  parallel_for({.cycles_per_elem = 2000}, range(vertex_corners.num()), process_vertex);
  Array<bool> is_used(nw, false);
  for (const int w : g_ply._face_vertices) is_used[w] = true;
  for_int(w, nw) {
    if (is_used[w] || previous->has_value(w)) continue;
    Warning("Isolated vertex has undefined normal");
    fill(previous->values.segment(w * 3, 3), 0.f);
  }
  g_ply.set_attribute(EElement::wedge, std::move(*previous));
  set_corner_attribute(std::move(key));
}

// The data accessed by the MikkTSpace library.
struct TangentSpaceData {
  const PlyMesh::Key& normal;  // Per wedge.
  const PlyMesh::Key& uv;      // Per wedge.
  PlyMesh::Key tangent;        // Per face corner.
  Array<float> signs;          // Per face corner.
};

TangentSpaceData& tangent_space_data(const SMikkTSpaceContext* context) {
  return *static_cast<TangentSpaceData*>(context->m_pUserData);
}

// Compute the attribute "tangent" of the wedges, and the attribute "bitangent_sign=-1" of the faces for which it
// is negative (or, if TANGENT_4D, the sign as the fourth component of the tangent), as Filtermesh does.
void do_assign_tangents() {  // See http://mikktspace.com/.
  HH_TIMER("_assign_tangents");
  const int nf = g_ply.num_faces();
  if (!ranges::all_of(range(nf), [&](int f) { return g_ply.face(f).num() == 3; }))
    assertnever("Filterply: -assign_tangents requires a triangle mesh (see -triangulate)");
  const std::optional<PlyMesh::Key> normal = g_ply.get_attribute(EElement::wedge, "normal");
  const std::optional<PlyMesh::Key> uv = g_ply.get_attribute(EElement::wedge, "uv");
  const auto is_complete = [&](const std::optional<PlyMesh::Key>& key, int dim) {
    return key && key->dim == dim && ranges::all_of(g_ply._face_vertices, [&](int w) { return key->has_value(w); });
  };
  if (!is_complete(normal, 3) || !is_complete(uv, 2))
    assertnever("Filterply: -assign_tangents requires 'normal' (see -assign_normals) and 'uv' at all corners");
  const int dim = getenv_bool("TANGENT_4D") ? 4 : 3;
  TangentSpaceData data{*normal, *uv, PlyMesh::Key{"tangent", dim, Array<float>(nf * 3 * dim)}, Array<float>(nf * 3)};
  SMikkTSpaceInterface interface{};
  interface.m_getNumFaces = [](const SMikkTSpaceContext*) { return g_ply.num_faces(); };
  interface.m_getNumVerticesOfFace = [](const SMikkTSpaceContext*, int) { return 3; };
  interface.m_getPosition = [](const SMikkTSpaceContext*, float position[], int f, int j) {
    ArrayView(position, 3).assign(g_ply._points[g_ply.face(f)[j]]);
  };
  interface.m_getNormal = [](const SMikkTSpaceContext* context, float result[], int f, int j) {
    ArrayView(result, 3).assign(tangent_space_data(context).normal.values.segment(g_ply.face(f)[j] * 3, 3));
  };
  interface.m_getTexCoord = [](const SMikkTSpaceContext* context, float result[], int f, int j) {
    ArrayView(result, 2).assign(tangent_space_data(context).uv.values.segment(g_ply.face(f)[j] * 2, 2));
  };
  interface.m_setTSpaceBasic = [](const SMikkTSpaceContext* context, const float tangent[], float sign, int f, int j) {
    TangentSpaceData& result = tangent_space_data(context);
    const int k = f * 3 + j;
    for_int(c, 3) result.tangent.values[k * result.tangent.dim + c] = tangent[c];
    if (result.tangent.dim == 4) result.tangent.values[k * 4 + 3] = sign;
    result.signs[k] = sign;
  };
  const SMikkTSpaceContext context{&interface, &data};
  assertx(genTangSpaceDefault(&context));
  if (dim == 3) {
    // The signs differ within a face only if it has zero area (on the surface or in the uv domain).
    PlyMesh::Key key{"bitangent_sign", 1, Array<float>(nf, NAN)};
    for_int(f, nf) if (data.signs[f * 3] < 0.f) key.values[f] = -1.f;
    g_ply.set_attribute(EElement::face, std::move(key));
  }
  set_corner_attribute(std::move(data.tangent));
}

void do_info() {
  const PlyAdjacency& adj = adjacency();
  const int nf = g_ply.num_faces();
  showdf("%s\n", ply_genus_string(adj).c_str());
  showdf("Wedges (PLY vertices): %d\n", g_ply._points.num());
  const VertexLists vertex_wedges = VertexLists::wedges(g_ply);
  const auto point = [&](int v) -> const Point& { return g_ply._points[vertex_wedges[v][0]]; };
  const auto polygon = [&](int f) {
    Polygon poly;
    for (const int w : g_ply.face(f)) poly.push(g_ply._points[w]);
    return poly;
  };
  {
    HH_STAT(Scompf);
    int num_components;
    const Array<int> label = face_components(adj, num_components);
    Array<int> size(num_components, 0);
    for (const int c : label) size[c]++;
    for (const int s : size) Scompf.enter(s);
  }
  {
    HH_STAT(Sfacearea);
    for_int(f, nf) {
      const Polygon poly = polygon(f);
      Sfacearea.enter(poly.num() == 3 ? sqrt(area2(poly[0], poly[1], poly[2])) : poly.get_area());
    }
    showdf("Area is %g\n", Sfacearea.sum());
  }
  {
    HH_STAT(Selen);
    for_int(k, adj.num_corners()) if (adj.opp(k) < 0 || k < adj.opp(k))
        Selen.enter(dist(point(adj.vertex(k)), point(adj.dest_vertex(k))));
  }
  {
    HH_STAT(Sfvertices);
    for_int(f, nf) Sfvertices.enter(g_ply.face(f).num());
  }
  {
    HH_STAT(Sbvalence);
    HH_STAT(Sivalence);
    HH_STAT(Svalence);
    const int nv = g_ply.num_mesh_vertices();
    Array<int> degree(nv, 0);
    Array<bool> is_boundary(nv, false);
    for_int(k, adj.num_corners()) {
      const int v = adj.vertex(k);
      degree[v] += adj.opp(k) < 0 ? 2 : 1;
      if (adj.opp(k) < 0 || adj.ccw_corner(k) < 0) is_boundary[v] = true;
    }
    const Array<int> num_fans = count_vertex_fans(adj);
    for_int(v, nv) {
      Svalence.enter(degree[v]);
      if (num_fans[v] != 1) continue;
      (is_boundary[v] ? Sbvalence : Sivalence).enter(degree[v]);
    }
  }
  {
    double vol = 0.;
    bool have_all_triangles = true;
    Point centroid(0.f, 0.f, 0.f);
    if (const int nv = g_ply.num_mesh_vertices()) {
      Homogeneous h;
      for_int(v, nv) h += point(v);
      centroid = to_Point(normalized(h));
    }
    for_int(f, nf) {
      const Polygon poly = polygon(f);
      if (poly.num() != 3) {
        have_all_triangles = false;
        continue;
      }
      vol += dot(cross(poly[0] - centroid, poly[1] - centroid), poly[2] - centroid);
    }
    vol /= 6.f;  // Divide by factorial(ndimensions).
    if (have_all_triangles) {
      showdf("Volume is %g\n", vol);
    } else {
      showdf("Non-triangular faces; volume not computed.\n");
    }
  }
  {
    HH_STAT(Sfinscribedr);
    for_int(f, nf) {
      const Polygon poly = polygon(f);
      if (poly.num() == 3) Sfinscribedr.enter(inscribed_radius(poly[0], poly[1], poly[2]));
    }
  }
  print_bbox();
  // The attributes, with their storage.
  for (const auto& [element, element_name, instances_name] :
       {std::tuple{EElement::wedge, "wedge", "wedges"}, std::tuple{EElement::face, "face", "faces"},
        std::tuple{EElement::edge, "edge", "edges"}}) {
    const int n = num_instances(g_ply, element);
    for (const string& name : g_ply.attribute_names(element)) {
      const std::optional<PlyMesh::Key> key = g_ply.get_attribute(element, name);
      string description;
      if (!key) {
        description = "in the material strings";
      } else {
        const int count = narrow_cast<int>(ranges::count_if(range(n), [&](int i) { return key->has_value(i); }));
        // Even if not yet in a dedicated array, as for a .m file, it will be written as standard properties.
        const bool dedicated =
            count == n && (element == EElement::wedge  ? ((name == "normal" || name == "rgb") && key->dim == 3) ||
                                                             (name == "uv" && key->dim == 2)
                           : element == EElement::face ? name == "rgb" && key->dim == 3
                                                       : false);
        description = sform(
            "%s, on %d of %d %s (%s)", key->dim ? sform("dim %d", key->dim).c_str() : "flag", count, n, instances_name,
            dedicated ? "standard properties" : ("element " + string(element_name) + "_" + name).c_str());
      }
      showdf("Attribute %s %s: %s\n", element_name, name.c_str(), description.c_str());
    }
  }
}

void do_stat() {
  do_info();
  nooutput = true;
}

void do_cornermerge() {
  assertnever("Filterply: -cornermerge would have no effect on a PLY file; '-removekey wid' regroups the wedges");
}

void do_toascii() { my_setenv("PLY_BINARY", "0"); }

void do_tobinary() { my_setenv("PLY_BINARY", "1"); }

// Returns true if some argument abbreviates one of the options (as accepted by ParseArgs).
[[nodiscard]] bool has_option(int argc, const char** argv, std::initializer_list<std::string_view> options) {
  for_intL(i, 1, argc) {
    const std::string_view arg = argv[i];
    if (arg.size() < 2 || arg[0] != '-') continue;
    for (const std::string_view option : options)
      if (option.starts_with(arg)) return true;
  }
  return false;
}

[[noreturn]] void do_header() { assertnever("The option -header must be the only one"); }  // (See main().)

}  // namespace

int main(int argc, const char** argv) {
  // The PLY output must not be preceded by diagnostics.
  if (!has_option(argc, argv, {"-nooutput", "-tomesh", "-stat", "-bbox", "-header", "-?", "--help", "--version"}))
    keep_diagnostics_out_of_stdout();
  ParseArgs args(argc, argv);
  HH_ARGSC("A PLY, OBJ, or .m mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSD(toascii, ": write ASCII PLY (as PLY_BINARY=0)");
  HH_ARGSD(tobinary, ": write binary PLY (as PLY_BINARY=1)");
  HH_ARGSF(tomesh, ": write a .m mesh at the end, rather than PLY");
  HH_ARGSF(nooutput, ": do not write the mesh at the end");
  HH_ARGSC("", ":");
  HH_ARGSD(removekey, "key : remove key on all elements (wid: regroup wedges)");
  HH_ARGSD(cornermerge, ": (rejected; use -removekey wid)");
  HH_ARGSD(renamekey, "elems oldkey newkey : elems=string{vfec}");
  HH_ARGSD(copykey, "elems oldkey newkey : elems=string{vfec}");
  HH_ARGSD(assignkey, "elems key value : elems=string{vfec}");
  HH_ARGSD(removeinfo, ": remove all attributes");
  HH_ARGSD(rmfaces, "key : remove the faces having the key");
  HH_ARGSD(renumber, ": renumber vertices and faces");
  HH_ARGSD(colormatid, ": assign face rgb based on matid");
  HH_ARGSD(assign_normals, ": assign the missing normals of the wedges");
  HH_ARGSD(assign_tangents, ": compute tangent vectors, given normal and uv");
  HH_ARGSD(checkcorners, "key : count key values at vertices and wedges");
  HH_ARGSC("", ":");
  HH_ARGSD(bbox, ": print bounding box (and do not write the mesh)");
  HH_ARGSD(genus, ": print mesh genus");
  HH_ARGSD(header, ": write only the PLY header (no other option)");
  HH_ARGSD(info, ": print statistics about mesh and its attributes");
  HH_ARGSD(stat, ": equivalent to '-info -noo'");
  HH_ARGSD(nice, ": assert mesh is nice");
  HH_ARGSC("", ":");
  HH_ARGSD(transf, "'frame' : affine transform by frame");
  HH_ARGSD(normaltransf, "'frame' : transform the normals by frame");
  HH_ARGSD(uvtopos, ": replace vertex positions by uv");
  HH_ARGSD(flip, ": flip orientation of faces");
  HH_ARGSP(checkflat, "tol : if > 0, triang faces dif. (rec. 1e-5)");
  HH_ARGSD(triangulate, ": triangulate large faces (centersplit)");
  HH_ARGSD(splitcorners, ": make each wedge its own vertex");
  HH_ARGSD(merge, "mesh1 mesh2 ... : merge other meshes (PLY, OBJ, or .m)");
  HH_ARGSD(fixvertices, ": disconnect non-nice vertices");
  HH_ARGSD(fixfaces, ": remove contradictory faces");
  HH_ARGSD(rmcomp, "nfaces : remove components with < nfaces faces");
  HH_ARGSD(rmcompn, "ncomp : remove components until <= ncomp");
  HH_ARGSF(bndmerge, ": only allow gmerge at boundary vertices");
  HH_ARGSD(gmerge, ": merge vertices at the same position");
  {
    const string arg0 = args.num() ? args.peek_string() : "";
    if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
    const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
    RFile fi(filename);
    if (args.num() == 1 && args.peek_string() == "-header") {
      // Do not read the mesh.
      const Array<string> header_lines = read_ply_header(fi());  // It dies on another format.
      for (const string& line : header_lines.head(header_lines.num() - 1)) std::cout << line << "\n";
      return 0;
    }
    const bool is_ply = fi().peek() == 'p';
    if (is_ply) {
      const Array<string> header_lines = read_ply_header(fi());
      for (const string& comment : ply_header_comments(header_lines)) showff("|%s\n", comment.c_str());
      showff("%s", args.header().c_str());
      Timer::start_program_timer("Filterply");
      HH_TIMER("_readply");
      g_ply = PlyMesh::read_ply_body(fi(), header_lines);
      keep_wedges = g_ply._wedge_vertex.num() > 0;
    } else {
      for (string line; fi().peek() == '#' && my_getline(fi(), line, false);)
        if (line.size() > 1) showff("|%s\n", line.substr(line[1] == ' ' ? 2 : 1).c_str());
      showff("%s", args.header().c_str());
      Timer::start_program_timer("Filterply");
      HH_TIMER("_readmesh");
      g_ply = read_obj_or_m(fi(), keep_wedges);
    }
    g_ply._comments.init(0);
    g_ply.check_wedges();
    if (!is_ply) order_wedges(g_ply, keep_wedges);
    if (g_ply._corner_uvs.num()) {
      g_ply.fold_corner_uvs();
      keep_wedges = false;
      order_wedges(g_ply, keep_wedges);
    }
    max_vertex_label = g_ply.max_vertex_label();
    max_face_label = g_ply.max_face_label();
    args.parse();
  }
  if (!nooutput) canonicalize(g_ply, keep_wedges, g_adjacency.get());
  hh_clean_up();
  if (!nooutput) {
    if (tomesh) {
      GMesh gmesh = GMesh::from_ply(g_ply);
      if (!keep_wedges) {
        for (Vertex v : gmesh.vertices()) gmesh.update_string(v, "wid", nullptr);
        for (Face f : gmesh.faces())
          for (Corner c : gmesh.corners(f)) gmesh.update_string(c, "wid", nullptr);
      }
      gmesh.write(std::cout);
    } else {
      g_ply._comments.init(0);
      g_ply.add_comment_lines(diagnostics_transcript());
      HH_TIMER("_writeply");
      g_ply.write_ply(std::cout);
    }
  }
  return 0;
}
