// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/PlyMeshOp.h"

#include <algorithm>  // ranges::stable_sort()

#include "libHh/GMesh.h"
#include "libHh/Map.h"
#include "libHh/Parallel.h"
#include "libHh/Set.h"
#include "libHh/Timer.h"

namespace hh {

using EElement = PlyMesh::EElement;

// ** VertexLists

namespace {

// Returns the lists of n elements by vertex, given the vertex of each element.
template <typename Func> void gather_lists(int nv, int n, Func vertex, Array<int>& start, Array<int>& elements) {
  start.init(nv + 1, 0);
  for_int(i, n) start[vertex(i) + 1]++;
  for_int(v, nv) start[v + 1] += start[v];
  elements.init(n);
  Array<int> next(start.head(nv));
  for_int(i, n) elements[next[vertex(i)]++] = i;
}

}  // namespace

VertexLists VertexLists::wedges(const PlyMesh& ply) {
  VertexLists lists;
  const auto vertex = [&](int w) { return ply.mesh_vertex(w); };
  gather_lists(ply.num_mesh_vertices(), ply._points.num(), vertex, lists._start, lists._elements);
  return lists;
}

VertexLists VertexLists::corners(const PlyMesh& ply) {
  VertexLists lists;
  const auto vertex = [&](int k) { return ply.mesh_vertex(ply._face_vertices[k]); };
  gather_lists(ply.num_mesh_vertices(), ply._face_vertices.num(), vertex, lists._start, lists._elements);
  return lists;
}

// ** Illegal elements

namespace {

// Remove the illegal faces; see remove_illegal_elements().
void remove_illegal_faces(PlyMesh& ply) {
  const int nf = ply.num_faces(), nc = ply._face_vertices.num();
  const auto vertex = [&](int k) { return ply.mesh_vertex(ply._face_vertices[k]); };
  Array<bool> illegal(nf, false);
  Array<int> dest(nc);  // For each corner, the vertex of the next corner, or -1 in a degenerate face.
  for_int(f, nf) {
    const int k0 = ply._face_start[f], n = ply._face_start[f + 1] - k0;
    if (n < 3) illegal[f] = true;
    for_int(i, n) for_intL(j, i + 1, n) if (vertex(k0 + i) == vertex(k0 + j)) illegal[f] = true;
    for_int(i, n) dest[k0 + i] = illegal[f] ? -1 : vertex(k0 + (i + 1 < n ? i + 1 : 0));
  }
  // The half-edges that share their directed edge with another half-edge.
  Array<uint8_t> duplicated(nc, 0);
  {
    const VertexLists corners = VertexLists::corners(ply);
    parallel_for(range(corners.num()), [&](const int v) {
      InlinedArray<int, 16> ks;
      for (const int k : corners[v])
        if (dest[k] >= 0) ks.push(k);
      sort(ks, {}, [&](int k) { return dest[k]; });
      for_intL(i, 1, ks.num()) if (dest[ks[i]] == dest[ks[i - 1]]) duplicated[ks[i]] = duplicated[ks[i - 1]] = 1;
    });
  }
  // Only the faces with such half-edges can conflict, and only with each other, so they are processed in order.
  if (contains(duplicated, 1)) {
    Set<uint64_t> taken;
    for_int(f, nf) {
      const auto corners = range(ply._face_start[f], ply._face_start[f + 1]);
      if (!ranges::any_of(corners, [&](int k) { return duplicated[k]; })) continue;
      const auto key = [&](int k) { return pack_int_pair(vertex(k), dest[k]); };
      if (ranges::any_of(corners, [&](int k) { return taken.contains(key(k)); })) {
        illegal[f] = true;
      } else {
        for (const int k : corners) taken.enter(key(k));
      }
    }
  }
  if (const int num_illegal = narrow_cast<int>(ranges::count(illegal, true))) {
    Warning("ply: skipping illegal faces");
    showdf("(ply: skipped %d illegal faces)\n", num_illegal);
    ply.remove_faces(illegal);
  }
}

// Remove the listed edges that are not in the faces.
void remove_absent_edges(PlyMesh& ply) {
  if (ply._edge_vertices.empty()) return;
  const auto undirected_edge = [&](int w0, int w1) {
    const int v0 = ply.mesh_vertex(w0), v1 = ply.mesh_vertex(w1);
    return pack_int_pair(min(v0, v1), max(v0, v1));
  };
  Set<uint64_t> absent;
  for (const auto& [w0, w1] : ply._edge_vertices) absent.add(undirected_edge(w0, w1));
  for_int(f, ply.num_faces()) {
    const CArrayView<int> wedges = ply.face(f);
    for_int(i, wedges.num()) absent.remove(undirected_edge(wedges[i], wedges[(i + 1) % wedges.num()]));
  }
  const Array<bool> remove = transformed(
      ply._edge_vertices, [&](const Vec2<int>& e) { return absent.contains(undirected_edge(e[0], e[1])); });
  int num_missing = 0;
  for_int(i, remove.num()) if (remove[i] && ply.edge_string(i) != "") num_missing++;
  if (num_missing) {
    Warning("ply: skipping edge strings of edges not in the mesh");
    showdf("(ply: skipped the strings of %d edges not in the mesh)\n", num_missing);
  }
  ply.remove_edges(remove);
}

}  // namespace

void remove_illegal_elements(PlyMesh& ply) {
  HH_DTIMER("__remove_illegal");
  remove_illegal_faces(ply);
  remove_absent_edges(ply);
}

// ** PlyAdjacency

PlyAdjacency::PlyAdjacency(const PlyMesh& ply) : _ply(ply) {
  HH_DTIMER("__adjacency");
  const int nf = ply.num_faces(), nc = ply._face_vertices.num();
  if (!ranges::all_of(range(nf), [&](int f) { return ply.face(f).num() == 3; })) {
    _corner_face.init(nc);
    for_int(f, nf) for_intL(k, ply._face_start[f], ply._face_start[f + 1]) _corner_face[k] = f;
  }
  const VertexLists corners = VertexLists::corners(ply);
  _opp.init(nc);
  parallel_for(range(nc), [&](const int k) {
    const int v = vertex(k);
    _opp[k] = -1;
    for (const int k2 : corners[dest_vertex(k)]) {
      if (dest_vertex(k2) != v) continue;
      _opp[k] = k2;
      break;
    }
  });
}

// ** Topology

namespace {

// Returns the number of edges, as in Mesh: each half-edge pairs with its opposite one, if any.
int num_edges(const PlyAdjacency& adj) {
  const int nc = adj.num_corners();
  const int num_boundary = narrow_cast<int>(ranges::count_if(range(nc), [&](int k) { return adj.opp(k) < 0; }));
  return (nc + num_boundary) / 2;
}

// Returns the number of boundary loops, following each boundary within the fans of faces of its vertices.
int num_boundaries(const PlyAdjacency& adj) {
  Array<bool> visited(adj.num_corners(), false);
  int num = 0;
  for_int(k0, adj.num_corners()) {
    if (adj.opp(k0) >= 0 || visited[k0]) continue;
    num++;
    for (int k = k0; !visited[k];) {
      visited[k] = true;
      int c = adj.next(k);  // The corner of the destination vertex, whose half-edges are tried in turn.
      for (int i = 0; adj.opp(c) >= 0; i++) {
        assertx(i <= adj.num_corners());
        c = adj.next(adj.opp(c));
      }
      k = c;
    }
  }
  return num;
}

}  // namespace

Array<int> face_components(const PlyAdjacency& adj, int& num_components) {
  const PlyMesh& ply = adj.ply();
  const int nf = ply.num_faces();
  Array<int> label(nf, -1);
  num_components = 0;
  Array<int> stack;
  for_int(f0, nf) {
    if (label[f0] >= 0) continue;
    label[f0] = num_components;
    stack.push(f0);
    while (!stack.empty()) {
      const int f = stack.pop();
      for_intL(k, ply._face_start[f], ply._face_start[f + 1]) {
        if (adj.opp(k) < 0) continue;
        const int f2 = adj.face(adj.opp(k));
        if (label[f2] < 0) label[f2] = num_components, stack.push(f2);
      }
    }
    num_components++;
  }
  return label;
}

string ply_genus_string(const PlyAdjacency& adj) {
  const PlyMesh& ply = adj.ply();
  const int nv = ply.num_mesh_vertices(), nf = ply.num_faces(), ne = num_edges(adj);
  int nc;
  (void)face_components(adj, nc);
  const int nb = num_boundaries(adj);
  Array<bool> has_face(nv, false);
  for (const int w : ply._face_vertices) has_face[ply.mesh_vertex(w)] = true;
  const int num_isolated = narrow_cast<int>(ranges::count(has_face, false));
  const int ec = nv - num_isolated - ne + nf;  // Euler characteristic, ignoring any isolated vertices.
  const float genus = (nc * 2 - ec - nb) / 2.f;
  int nse = 0;
  if (const std::optional<PlyMesh::Key> sharp = ply.get_attribute(EElement::edge, "sharp")) {
    Set<uint64_t> edges;
    for_int(i, ply._edge_vertices.num()) {
      if (!sharp->has_value(i)) continue;
      const int v0 = ply.mesh_vertex(ply._edge_vertices[i][0]), v1 = ply.mesh_vertex(ply._edge_vertices[i][1]);
      if (edges.add(pack_int_pair(min(v0, v1), max(v0, v1)))) nse++;
    }
  }
  int ncv = 0;
  if (const std::optional<PlyMesh::Key> cusp = ply.get_attribute(EElement::wedge, "cusp")) {
    const VertexLists vertex_wedges = VertexLists::wedges(ply);
    for_int(v, nv) if (ranges::all_of(vertex_wedges[v], [&](int w) { return cusp->has_value(w); })) ncv++;
  }
  return sform("Genus: c=%d b=%d  v=%d f=%d e=%d  genus=%g%s",  //
               nc, nb, nv, nf, ne, genus, (nse + ncv) ? sform("  sharpe=%d cuspv=%d", nse, ncv).c_str() : "");
}

// ** Conversion to the form of GMesh::to_ply()

void order_wedges(PlyMesh& ply, bool keep_wedges, const PlyAdjacency* adjacency) {
  ply.ensure_wedge_vertex();
  const int nw = ply._points.num(), nv = ply.num_mesh_vertices(), nc = ply._face_vertices.num();
  Array<bool> used(nw, false);
  for (const int w : ply._face_vertices) used[w] = true;
  Array<bool> isolated(nv, true);
  for_int(w, nw) if (used[w]) isolated[ply._wedge_vertex[w]] = false;
  const VertexLists vertex_wedges = VertexLists::wedges(ply);
  if (keep_wedges) {
    Array<int> kept;
    for_int(w, nw) if (used[w]) kept.push(w);
    for_int(v, nv) if (isolated[v]) kept.push(int(vertex_wedges[v][0]));
    ply.select_wedges(kept);
    return;
  }
  // The adjacency, without removing the illegal faces (which only an operation needing the adjacency removes).
  std::optional<PlyAdjacency> local_adjacency;
  if (!adjacency) local_adjacency.emplace(ply);
  const PlyAdjacency& adj = adjacency ? *adjacency : *local_adjacency;
  const auto same_corners = [&](int k1, int k2) {
    const int w1 = ply._face_vertices[k1], w2 = ply._face_vertices[k2];
    return w1 == w2 || ply.same_wedge_attributes(w1, w2);
  };
  // The runs, in order of creation: the old wedge of each, and the run of each corner.
  Array<int> run_wedge, corner_run(nc, -1);
  for_int(k0, nc) {
    if (corner_run[k0] >= 0) continue;  // Already in the run of an earlier corner.
    const int r = run_wedge.num();
    run_wedge.push(ply._face_vertices[k0]);
    corner_run[k0] = r;
    for (const bool clw : {true, false}) {
      for (int k1 = k0;;) {
        const int k2 = clw ? adj.clw_corner(k1) : adj.ccw_corner(k1);
        if (k2 < 0 || corner_run[k2] >= 0) break;  // At a boundary, back at k0, or at an earlier run.
        if (!same_corners(k2, k0)) break;
        // The corners of the other endpoint of the crossed edge, in the faces of k1 and k2.
        const int o1 = clw ? adj.next(k1) : adj.prev(k1), o2 = clw ? adj.opp(k1) : adj.next(k2);
        if (!same_corners(o1, o2)) break;
        corner_run[k2] = r;
        k1 = k2;
      }
    }
  }
  for_int(v, nv) if (isolated[v]) run_wedge.push(vertex_wedges[v][0]);
  // Stable counting sort of the runs by vertex.
  Array<int> start(nv + 1, 0);
  for (const int w : run_wedge) start[ply._wedge_vertex[w] + 1]++;
  for_int(v, nv) start[v + 1] += start[v];
  Array<int> new_of_run(run_wedge.num()), source(run_wedge.num());
  for_int(r, run_wedge.num()) {
    const int i = start[ply._wedge_vertex[run_wedge[r]]]++;
    new_of_run[r] = i;
    source[i] = run_wedge[r];
  }
  const Array<int> corner_wedge = transformed(corner_run, [&](int r) { return new_of_run[r]; });
  ply.replace_wedges(source, corner_wedge);
}

namespace {

// Drop the keys that no instance has, sort the others by name, and move the keys "normal", "rgb", and "uv" into
// their dedicated arrays if every instance has them.
void normalize_keys(PlyMesh& ply, EElement element) {
  Array<PlyMesh::Key>& keys = element == EElement::wedge  ? ply._wedge_keys
                              : element == EElement::face ? ply._face_keys
                                                          : ply._edge_keys;
  Array<PlyMesh::Key> old_keys;
  swap(old_keys, keys);
  for (PlyMesh::Key& key : old_keys) ply.set_attribute(element, std::move(key));
  ranges::stable_sort(keys, {}, &PlyMesh::Key::name);
}

// Returns true if there are more than n distinct face strings.
bool has_many_face_strings(const PlyMesh& ply, int n) {
  Set<string> distinct;
  const bool only_materials = ply._face_keys.empty() && ply._face_colors.empty();
  Array<bool> visited(ply._materials.num(), false);  // If only_materials, whether a material was already considered.
  for_int(f, ply.num_faces()) {
    if (const int matid = ply.face_matid(f); only_materials && matid < visited.num()) {
      if (visited[matid]) continue;
      visited[matid] = true;
    }
    distinct.add(ply.face_string(f));
    if (distinct.num() > n) return true;
  }
  return false;
}

// Represent the face attributes as GMesh::to_ply() does: if there are at most 1000 distinct face strings, they are
// the materials; else the numeric keys are separate, in _face_keys and _face_colors.  Then number the materials by
// their "matid" keys if these are consistent, else in order of first use.
void normalize_faces(PlyMesh& ply) {
  const int nf = ply.num_faces();
  constexpr int k_max_whole_materials = 1000;
  const bool has_keys = ply._face_keys.num() || ply._face_colors.num();
  if (has_keys || ply._materials.num() > k_max_whole_materials) {
    if (has_many_face_strings(ply, k_max_whole_materials)) {
      ply.split_materials();
    } else if (has_keys) {
      Array<string> materials = Array<string>::create(nf, [&](int f) { return ply.face_string(f); });
      ply._face_keys.init(0);
      ply._face_colors.init(0);
      ply._materials = std::move(materials);
      ply._face_matids = Array<int>(range(nf));
    }
  }
  const auto material_of = [&](int f) -> const string& {
    static const string empty;
    const int matid = ply.face_matid(f);
    return matid < ply._materials.num() ? ply._materials[matid] : empty;
  };
  // Use the matid keys as material indices if they are consistent.
  const int nm = ply._materials.num();
  Array<int> key_matid(nm, -1);
  for_int(m, nm) {
    string str;
    const char* s = GMesh::string_key(str, ply._materials[m].c_str(), "matid");
    if (s) {
      const int matid = to_int(s);
      if (matid >= 0 && matid < 65536) key_matid[m] = matid;
    }
  }
  bool use_matids = nf > 0;
  Map<int, string> string_of_matid;
  for_int(f, nf) {
    const int matid = ply.face_matid(f) < nm ? key_matid[ply.face_matid(f)] : -1;
    if (matid < 0) {
      use_matids = false;
      break;
    }
    bool is_new;
    if (string_of_matid.enter(matid, material_of(f), is_new) != material_of(f)) {
      use_matids = false;
      break;
    }
  }
  Array<string> materials;
  Array<int> face_matids(nf);
  Map<string, int> matid_of_string;
  for_int(f, nf) {
    const string& s = material_of(f);
    int matid;
    if (use_matids) {
      matid = key_matid[ply.face_matid(f)];
    } else {
      bool is_new;
      matid = matid_of_string.enter(s, matid_of_string.num(), is_new);
      if (matid >= 65536) assertnever("ply: more than 65536 distinct face materials");
    }
    if (matid >= materials.num()) materials.resize(matid + 1);
    materials[matid] = s;
    face_matids[f] = matid;
  }
  if (ranges::all_of(face_matids, [](int matid) { return matid == 0; })) face_matids.init(0);
  if (materials.num() == 1 && materials[0] == "") materials.init(0);
  ply._materials = std::move(materials);
  ply._face_matids = std::move(face_matids);
}

// List the edges by increasing pairs of mesh vertices (each given by its first wedge), dropping those without
// attributes and, for repeated edges, all but the last one.
void normalize_edges(PlyMesh& ply) {
  const int ne = ply._edge_vertices.num();
  if (!ne) {
    ply._edge_keys.init(0);
    return;
  }
  Map<uint64_t, int> last_edge;
  Array<bool> remove(ne, true);
  for_int(i, ne) {
    const int v0 = ply.mesh_vertex(ply._edge_vertices[i][0]), v1 = ply.mesh_vertex(ply._edge_vertices[i][1]);
    if (v0 == v1 || ply.edge_string(i) == "") continue;
    bool is_new;
    int& last = last_edge.enter(pack_int_pair(min(v0, v1), max(v0, v1)), i, is_new);
    if (!is_new) remove[last] = true;
    last = i;
    remove[i] = false;
  }
  ply.remove_edges(remove);
  const int nv = ply.num_mesh_vertices();
  Array<int> first_wedge(nv, -1);
  for_int(w, ply._points.num()) {
    int& fw = first_wedge[ply.mesh_vertex(w)];
    if (fw < 0) fw = w;
  }
  Array<int> order(range(ply._edge_vertices.num()));
  const auto pair = [&](int i) {
    const int v0 = ply.mesh_vertex(ply._edge_vertices[i][0]), v1 = ply.mesh_vertex(ply._edge_vertices[i][1]);
    return std::pair{min(v0, v1), max(v0, v1)};
  };
  ranges::stable_sort(order, {}, pair);
  const Array<Vec2<int>> edge_vertices = transformed(order, [&](int i) {
    const auto [v0, v1] = pair(i);
    return V(first_wedge[v0], first_wedge[v1]);
  });
  for (PlyMesh::Key& key : ply._edge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int i : order) values.push_array(key.values.segment(i * stride, stride));
    key.values = std::move(values);
  }
  ply._edge_vertices = edge_vertices;
  normalize_keys(ply, EElement::edge);
}

}  // namespace

void canonicalize(PlyMesh& ply, bool keep_wedges, const PlyAdjacency* adjacency) {
  HH_TIMER("_canonicalize");
  order_wedges(ply, keep_wedges, adjacency);
  normalize_keys(ply, EElement::wedge);
  for (Pixel& pixel : ply._colors) pixel[3] = 255;
  {
    bool identity = true;
    for_int(w, ply._points.num()) identity = identity && ply._wedge_vertex[w] == w;
    if (identity) ply._wedge_vertex.init(0);
  }
  const auto consecutive = [](CArrayView<int> labels) {
    return ranges::all_of(range(labels.num()), [&](int i) { return labels[i] == i; });
  };
  if (consecutive(ply._vertex_labels)) ply._vertex_labels.init(0);
  if (consecutive(ply._face_labels)) ply._face_labels.init(0);
  normalize_faces(ply);
  normalize_keys(ply, EElement::face);
  normalize_edges(ply);
}

}  // namespace hh
