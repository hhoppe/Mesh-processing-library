// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include <algorithm>  // std::stable_sort()
#include <bit>        // std::bit_cast()

#include "libHh/Args.h"
#include "libHh/Bbox.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"  // inscribed_radius()
#include "libHh/HashPoint.h"
#include "libHh/Homogeneous.h"
#include "libHh/Ply.h"
#include "libHh/Polygon.h"
#include "libHh/Set.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"
using namespace hh;

// Filterply applies some operations of Filtermesh directly to a PLY file, without building a GMesh.  Its output is
// that of "Filtermesh ... -toply" (apart from the header comments), except for the differences documented in
// libHh/PLY.md.

namespace {

using EElement = PlyMesh::EElement;

PlyMesh mesh;
bool nooutput = false;
bool tomesh = false;
bool bndmerge = false;
// True if the PLY vertices are wedges identified by the element "wedge_vertex" whose numbering is kept, as
// GMesh::to_ply() keeps it through the "wid" keys of GMesh::from_ply(); else the wedges of each mesh vertex are
// regrouped by their attributes when writing.
bool keep_wedges = false;
int max_vertex_id = 0;  // The largest vertex id used so far (as in Mesh), above which new vertices get their ids.
int max_face_id = 0;    // The largest face id used so far.

// ** Indices of the mesh vertices and ids.

[[nodiscard]] int wedge_vertex(const PlyMesh& ply, int w) { return ply.wedge_vertex.num() ? ply.wedge_vertex[w] : w; }

void ensure_wedge_vertex(PlyMesh& ply) {
  if (ply.wedge_vertex.empty()) ply.wedge_vertex = Array<int>(range(ply.points.num()));
}

void ensure_vertex_ids(PlyMesh& ply) {
  if (ply.vertex_ids.empty()) ply.vertex_ids = Array<int>(range(1, ply.num_mesh_vertices() + 1));
}

void ensure_face_ids(PlyMesh& ply) {
  if (ply.face_ids.empty()) ply.face_ids = Array<int>(range(1, ply.num_faces() + 1));
}

[[nodiscard]] int max_id(CArrayView<int> ids, int num) { return ids.num() ? max(ids) : num; }

// Returns the number of instances of the element (wedges, faces, or edges).
[[nodiscard]] int num_instances(const PlyMesh& ply, EElement element) {
  return element == EElement::wedge  ? ply.points.num()
         : element == EElement::face ? ply.num_faces()
                                     : ply.edge_vertices.num();
}

// Returns the array of func(i) for i in [0, n).
template <typename Func>
[[nodiscard]] Array<std::decay_t<std::invoke_result_t<Func, int>>> tabulate(int n, Func func) {
  Array<std::decay_t<std::invoke_result_t<Func, int>>> result(n);
  for_int(i, n) result[i] = func(i);
  return result;
}

// The wedges of each mesh vertex: those of vertex v are wedges[start[v] .. start[v + 1]), in increasing order.
struct VertexWedges {
  Array<int> start, wedges;
  explicit VertexWedges(const PlyMesh& ply) {
    const int nv = ply.num_mesh_vertices(), nw = ply.points.num();
    start.init(nv + 1, 0);
    for_int(w, nw) start[wedge_vertex(ply, w) + 1]++;
    for_int(v, nv) start[v + 1] += start[v];
    wedges.init(nw);
    Array<int> next(start.head(nv));
    for_int(w, nw) wedges[next[wedge_vertex(ply, w)]++] = w;
  }
  [[nodiscard]] CArrayView<int> operator[](int v) const { return wedges.slice(start[v], start[v + 1]); }
};

// ** Removal of elements.

// Remove the faces f for which remove[f] is true; the other faces keep their order and ids.
void remove_faces(PlyMesh& ply, CArrayView<bool> remove) {
  const int nf = ply.num_faces();
  assertx(remove.num() == nf);
  if (!contains(remove, true)) return;
  ensure_face_ids(ply);
  Array<int> face_vertices, face_start{0};
  Array<Uv> corner_uvs;
  Array<int> kept;
  for_int(f, nf) {
    if (remove[f]) continue;
    kept.push(f);
    for_intL(k, ply.face_start[f], ply.face_start[f + 1]) {
      face_vertices.push(ply.face_vertices[k]);
      if (ply.corner_uvs.num()) corner_uvs.push(ply.corner_uvs[k]);
    }
    face_start.push(face_vertices.num());
  }
  ply.face_vertices = std::move(face_vertices);
  ply.face_start = std::move(face_start);
  ply.corner_uvs = std::move(corner_uvs);
  const auto gather = [&](auto& array) {
    if (array.num()) array = transformed(kept, [&](int f) { return array[f]; });
  };
  gather(ply.face_matids);
  gather(ply.face_ids);
  gather(ply.face_colors);
  for (PlyMesh::Key& key : ply.face_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int f : kept) values.push_array(key.values.segment(f * stride, stride));
    key.values = std::move(values);
  }
}

// Remove the edges i (of the element "edge") for which remove[i] is true.
void remove_edges(PlyMesh& ply, CArrayView<bool> remove) {
  if (!contains(remove, true)) return;
  Array<int> kept;
  for_int(i, remove.num()) if (!remove[i]) kept.push(i);
  ply.edge_vertices = transformed(kept, [&](int i) { return ply.edge_vertices[i]; });
  for (PlyMesh::Key& key : ply.edge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int i : kept) values.push_array(key.values.segment(i * stride, stride));
    key.values = std::move(values);
  }
}

// Make each new wedge i a copy of the old wedge source[i], and make each face corner k refer to the new wedge
// corner_wedge[k].  Each edge is attached to the first new wedge of its mesh vertex, and removed if that vertex has no
// new wedge.  The mesh vertices keep their indices.
void rebuild_wedges_of_corners(PlyMesh& ply, CArrayView<int> source, CArrayView<int> corner_wedge) {
  ensure_wedge_vertex(ply);
  const int nv = ply.num_mesh_vertices();
  Array<Vec2<int>> edge_vertices = transformed(ply.edge_vertices, [&](const Vec2<int>& edge) {
    return V(ply.wedge_vertex[edge[0]], ply.wedge_vertex[edge[1]]);
  });
  const auto gather = [&](auto& array) {
    if (array.num()) array = transformed(source, [&](int w) { return array[w]; });
  };
  gather(ply.points);
  gather(ply.normals);
  gather(ply.colors);
  gather(ply.uvs);
  gather(ply.wedge_vertex);
  for (PlyMesh::Key& key : ply.wedge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values(source.num() * stride);
    for_int(i, source.num()) for_int(c, stride) values[i * stride + c] = key.values[source[i] * stride + c];
    key.values = std::move(values);
  }
  for_int(k, ply.face_vertices.num()) {
    ply.face_vertices[k] = corner_wedge[k];
    assertx(corner_wedge[k] >= 0);
  }
  Array<int> first_wedge(nv, -1);
  for_int(w, ply.points.num()) {
    int& fw = first_wedge[ply.wedge_vertex[w]];
    if (fw < 0) fw = w;
  }
  Array<bool> remove_edge(edge_vertices.num(), false);
  for_int(i, edge_vertices.num()) {
    for_int(j, 2) ply.edge_vertices[i][j] = first_wedge[edge_vertices[i][j]];
    remove_edge[i] = ply.edge_vertices[i][0] < 0 || ply.edge_vertices[i][1] < 0;
  }
  remove_edges(ply, remove_edge);
}

// As rebuild_wedges_of_corners(), remapping the face corners through new_of_old (in which the wedges used by faces
// must have new indices).
void rebuild_wedges(PlyMesh& ply, CArrayView<int> source, CArrayView<int> new_of_old) {
  const Array<int> corner_wedge = transformed(ply.face_vertices, [&](int w) { return new_of_old[w]; });
  rebuild_wedges_of_corners(ply, source, corner_wedge);
}

// Remove the mesh vertices v for which remove[v] is true, with all their wedges (which no face may use); the other
// vertices keep their order and ids.
void remove_vertices(PlyMesh& ply, CArrayView<bool> remove) {
  if (!contains(remove, true)) return;
  ensure_wedge_vertex(ply);
  ensure_vertex_ids(ply);
  const int nw = ply.points.num(), nv = ply.num_mesh_vertices();
  Array<int> source, new_of_old(nw, -1);
  for_int(w, nw) {
    if (remove[ply.wedge_vertex[w]]) continue;
    new_of_old[w] = source.num();
    source.push(w);
  }
  rebuild_wedges(ply, source, new_of_old);
  Array<int> new_vertex(nv, -1), vertex_ids;
  for_int(v, nv) {
    if (remove[v]) continue;
    new_vertex[v] = vertex_ids.num();
    vertex_ids.push(ply.vertex_ids[v]);
  }
  for (int& v : ply.wedge_vertex) v = new_vertex[v];
  ply.vertex_ids = std::move(vertex_ids);
}

// Append a copy of wedge w as a wedge of the mesh vertex v; returns its index.
int append_wedge_copy(PlyMesh& ply, int w, int v) {
  ensure_wedge_vertex(ply);
  const int neww = ply.points.num();
  ply.points.push(Point(ply.points[w]));
  if (ply.normals.num()) ply.normals.push(Vector(ply.normals[w]));
  if (ply.colors.num()) ply.colors.push(Pixel(ply.colors[w]));
  if (ply.uvs.num()) ply.uvs.push(Uv(ply.uvs[w]));
  ply.wedge_vertex.push(v);
  for (PlyMesh::Key& key : ply.wedge_keys) {
    const int stride = max(key.dim, 1);
    for_int(c, stride) key.values.push(float(key.values[w * stride + c]));
  }
  return neww;
}

// Returns true if the wedges w1 and w2 have the same attributes (comparing the bits of the values, as GMesh::to_ply()
// compares its records).
[[nodiscard]] bool same_attributes(const PlyMesh& ply, int w1, int w2) {
  const auto same = [](const auto& a, const auto& b) {
    for_int(c, a.num()) if (std::bit_cast<uint32_t>(a[c]) != std::bit_cast<uint32_t>(b[c])) return false;
    return true;
  };
  if (ply.normals.num() && !same(ply.normals[w1], ply.normals[w2])) return false;
  if (ply.colors.num()) {
    for_int(c, 3) if (ply.colors[w1][c] != ply.colors[w2][c]) return false;
  }
  if (ply.uvs.num() && !same(ply.uvs[w1], ply.uvs[w2])) return false;
  for (const PlyMesh::Key& key : ply.wedge_keys) {
    const int stride = max(key.dim, 1);
    if (std::memcmp(&key.values[w1 * stride], &key.values[w2 * stride], stride * sizeof(float)) != 0) return false;
  }
  return true;
}

// ** Adjacency.

// The adjacency of the faces through their mesh vertices.  The half-edge of corner k goes from its vertex to the
// vertex of the next corner of its face.
struct Adjacency {
  int nv{0};
  Array<int> corner_vertex;  // The mesh vertex of each corner (indexed like PlyMesh::face_vertices).
  Array<int> corner_face;    // The face of each corner.
  Array<int> next;           // The next corner in its face.
  Array<int> prev;           // The previous corner in its face.
  Array<int> opp;            // The corner of the opposite half-edge, or -1 if the half-edge is on a boundary.
  Array<int> out_start;      // The corners of vertex v are out_corners[out_start[v] .. out_start[v + 1]).
  Array<int> out_corners;
  [[nodiscard]] CArrayView<int> corners(int v) const { return out_corners.slice(out_start[v], out_start[v + 1]); }
  [[nodiscard]] int dest(int k) const { return corner_vertex[next[k]]; }
  // Returns the corner of the same vertex in the next face counterclockwise, or -1 at a boundary.
  [[nodiscard]] int rotate(int k) const { return opp[k] >= 0 ? next[opp[k]] : -1; }
  // Returns the corner of the same vertex in the previous face, or -1 at a boundary.
  [[nodiscard]] int unrotate(int k) const { return opp[prev[k]]; }
  [[nodiscard]] int num_half_edges() const { return corner_vertex.num(); }
};

// Packs the directed edge (v0, v1).
[[nodiscard]] uint64_t edge_key(int v0, int v1) { return (uint64_t(uint32_t(v0)) << 32) | uint32_t(v1); }

// Remove the faces that GMesh::from_ply() would skip (with the same warning): in order, each face with fewer than 3
// vertices, a repeated mesh vertex, or a directed edge already used by an earlier kept face.
void remove_illegal_faces(PlyMesh& ply) {
  const int nf = ply.num_faces(), nv = ply.num_mesh_vertices();
  const auto vertex = [&](int k) { return wedge_vertex(ply, ply.face_vertices[k]); };
  Array<bool> illegal(nf, false);
  for_int(f, nf) {
    const int k0 = ply.face_start[f], n = ply.face_start[f + 1] - k0;
    if (n < 3) {
      illegal[f] = true;
      continue;
    }
    for_int(i, n) for_intL(j, i + 1, n) if (vertex(k0 + i) == vertex(k0 + j)) illegal[f] = true;
  }
  // The half-edges of the faces that are not degenerate, grouped by their origin vertex.
  Array<int> start(nv + 1, 0);
  for_int(f, nf) {
    if (illegal[f]) continue;
    for_intL(k, ply.face_start[f], ply.face_start[f + 1]) start[vertex(k) + 1]++;
  }
  for_int(v, nv) start[v + 1] += start[v];
  Array<int> half_edges(start.last()), fill(start.head(nv));
  Array<int> next_corner(ply.face_vertices.num());
  for_int(f, nf) {
    const int k0 = ply.face_start[f], k1 = ply.face_start[f + 1];
    for_intL(k, k0, k1) next_corner[k] = k + 1 < k1 ? k + 1 : k0;
    if (illegal[f]) continue;
    for_intL(k, k0, k1) half_edges[fill[vertex(k)]++] = k;
  }
  // The faces with a directed edge shared with another face.
  Array<int> corner_face(ply.face_vertices.num());
  for_int(f, nf) for_intL(k, ply.face_start[f], ply.face_start[f + 1]) corner_face[k] = f;
  // The half-edges (by corner) that share their directed edge with another half-edge.
  Array<uint8_t> duplicated(ply.face_vertices.num(), 0);
  parallel_for(range(nv), [&](const int v) {
    ArrayView<int> hes = half_edges.slice(start[v], start[v + 1]);
    if (hes.num() < 2) return;
    std::sort(hes.begin(), hes.end(),
              [&](int k1, int k2) { return vertex(next_corner[k1]) < vertex(next_corner[k2]); });
    for_intL(i, 1, hes.num()) {
      if (vertex(next_corner[hes[i]]) == vertex(next_corner[hes[i - 1]]))
        duplicated[hes[i]] = duplicated[hes[i - 1]] = 1;
    }
  });
  Array<bool> suspect(nf, false);
  bool any_suspect = false;
  for_int(k, duplicated.num()) {
    if (!duplicated[k]) continue;
    suspect[corner_face[k]] = true;
    any_suspect = true;
  }
  if (any_suspect) {
    // Only the suspect faces can conflict, and only with each other, so they are processed in order.
    Set<uint64_t> taken;
    for_int(f, nf) {
      if (!suspect[f]) continue;
      const int k0 = ply.face_start[f], k1 = ply.face_start[f + 1];
      const auto key = [&](int k) { return edge_key(vertex(k), vertex(next_corner[k])); };
      if (ranges::any_of(range(k0, k1), [&](int k) { return taken.contains(key(k)); })) {
        illegal[f] = true;
      } else {
        for_intL(k, k0, k1) taken.enter(key(k));
      }
    }
  }
  if (const int num_illegal = narrow_cast<int>(ranges::count(illegal, true))) {
    Warning("ply: skipping illegal faces");
    showdf("(ply: skipped %d illegal faces)\n", num_illegal);
    remove_faces(ply, illegal);
  }
}

// Build the adjacency of the faces, after removing the illegal faces, and the edges (with attributes) that are not
// in the mesh, unless !remove_illegal (where a repeated directed edge gets an arbitrary one of its opposites).
[[nodiscard]] Adjacency build_adjacency(PlyMesh& ply, bool remove_illegal = true) {
  HH_TIMER("__adjacency");
  if (remove_illegal) remove_illegal_faces(ply);
  Adjacency adj;
  const int nf = ply.num_faces(), nc = ply.face_vertices.num();
  adj.nv = ply.num_mesh_vertices();
  adj.corner_vertex = transformed(ply.face_vertices, [&](int w) { return wedge_vertex(ply, w); });
  adj.corner_face.init(nc);
  adj.next.init(nc);
  adj.prev.init(nc);
  for_int(f, nf) {
    const int k0 = ply.face_start[f], k1 = ply.face_start[f + 1];
    for_intL(k, k0, k1) {
      adj.corner_face[k] = f;
      adj.next[k] = k + 1 < k1 ? k + 1 : k0;
      adj.prev[k] = k > k0 ? k - 1 : k1 - 1;
    }
  }
  adj.out_start.init(adj.nv + 1, 0);
  for (const int v : adj.corner_vertex) adj.out_start[v + 1]++;
  for_int(v, adj.nv) adj.out_start[v + 1] += adj.out_start[v];
  adj.out_corners.init(nc);
  {
    Array<int> fill(adj.out_start.head(adj.nv));
    for_int(k, nc) adj.out_corners[fill[adj.corner_vertex[k]]++] = k;
  }
  const auto find_half_edge = [&](int v0, int v1) {
    for (const int k : adj.corners(v0))
      if (adj.dest(k) == v1) return k;
    return -1;
  };
  adj.opp.init(nc);
  parallel_for(range(nc), [&](const int k) { adj.opp[k] = find_half_edge(adj.dest(k), adj.corner_vertex[k]); });
  if (!remove_illegal) return adj;
  // Remove the listed edges that are not in the mesh, as GMesh::from_ply() ignores them.
  Array<bool> remove(ply.edge_vertices.num(), false);
  int num_missing = 0;
  for_int(i, ply.edge_vertices.num()) {
    const int v0 = wedge_vertex(ply, ply.edge_vertices[i][0]), v1 = wedge_vertex(ply, ply.edge_vertices[i][1]);
    if (v0 != v1 && (find_half_edge(v0, v1) >= 0 || find_half_edge(v1, v0) >= 0)) continue;
    remove[i] = true;
    if (ply.edge_string(i) != "") num_missing++;
  }
  if (num_missing) {
    Warning("ply: skipping edge strings of edges not in the mesh");
    showdf("(ply: skipped the strings of %d edges not in the mesh)\n", num_missing);
  }
  remove_edges(ply, remove);
  return adj;
}

unique_ptr<Adjacency> g_adjacency;  // The adjacency of mesh, if built and still valid.

const Adjacency& adjacency() {
  if (!g_adjacency) g_adjacency = make_unique<Adjacency>(build_adjacency(mesh));
  return *g_adjacency;
}

void invalidate_adjacency() { g_adjacency = nullptr; }

// Returns the number of edges, as in Mesh: each half-edge pairs with its opposite one, if any.
[[nodiscard]] int num_edges(const Adjacency& adj) {
  const int num_boundary = narrow_cast<int>(ranges::count(adj.opp, -1));
  return (adj.num_half_edges() + num_boundary) / 2;
}

// Returns the label of the edge-connected component of each face, and sets num_components.
[[nodiscard]] Array<int> face_components(const PlyMesh& ply, const Adjacency& adj, int& num_components) {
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
      for_intL(k, ply.face_start[f], ply.face_start[f + 1]) {
        if (adj.opp[k] < 0) continue;
        const int f2 = adj.corner_face[adj.opp[k]];
        if (label[f2] < 0) label[f2] = num_components, stack.push(f2);
      }
    }
    num_components++;
  }
  return label;
}

// Returns the number of boundary loops, following each boundary within the fans of faces of its vertices.
[[nodiscard]] int num_boundaries(const Adjacency& adj) {
  Array<bool> visited(adj.num_half_edges(), false);
  int num = 0;
  for_int(k0, adj.num_half_edges()) {
    if (adj.opp[k0] >= 0 || visited[k0]) continue;
    num++;
    for (int k = k0; !visited[k];) {
      visited[k] = true;
      int c = adj.next[k];  // The corner of the destination vertex, whose half-edges are tried in turn.
      for (int i = 0; adj.opp[c] >= 0; i++) {
        assertx(i <= adj.num_half_edges());
        c = adj.next[adj.opp[c]];
      }
      k = c;
    }
  }
  return num;
}

// Returns the fan index of each corner of vertex v (in the order of adj.corners(v)), and sets num_fans.
[[nodiscard]] Array<int> vertex_fans(const Adjacency& adj, int v, int& num_fans) {
  const CArrayView<int> corners = adj.corners(v);
  Array<int> fan(corners.num(), -1);
  num_fans = 0;
  const auto index = [&](int k) {
    return narrow_cast<int>(std::find(corners.begin(), corners.end(), k) - corners.begin());
  };
  for_int(i0, corners.num()) {
    if (fan[i0] >= 0) continue;
    Array<int> stack{i0};
    fan[i0] = num_fans;
    while (!stack.empty()) {
      const int k = corners[stack.pop()];
      for (const int k2 : {adj.rotate(k), adj.unrotate(k)}) {
        if (k2 < 0) continue;
        const int i2 = index(k2);
        if (fan[i2] < 0) fan[i2] = num_fans, stack.push(i2);
      }
    }
    num_fans++;
  }
  return fan;
}

// Returns true if the face f is nice as in Mesh::is_nice(Face): it does not have several neighbors that are all the
// same face.  The faces with removed[f] are ignored.
[[nodiscard]] bool is_nice_face(const PlyMesh& ply, const Adjacency& adj, int f, CArrayView<bool> removed) {
  int n = 0, first = -1;
  bool all_same = true;
  for_intL(k, ply.face_start[f], ply.face_start[f + 1]) {
    if (adj.opp[k] < 0) continue;
    const int f2 = adj.corner_face[adj.opp[k]];
    if (removed[f2]) continue;
    if (n++ == 0) {
      first = f2;
    } else if (f2 != first) {
      all_same = false;
    }
  }
  return n <= 1 || !all_same;
}

// Returns a string like Filtermesh's mesh_genus_string().
[[nodiscard]] string genus_string(const PlyMesh& ply, const Adjacency& adj) {
  const int nv = adj.nv, nf = ply.num_faces(), ne = num_edges(adj);
  int nc;
  (void)face_components(ply, adj, nc);
  const int nb = num_boundaries(adj);
  const int ec = nv - ne + nf;  // Euler characteristic.
  const float genus = (nc * 2 - ec - nb) / 2.f;
  int nse = 0;
  if (const std::optional<PlyMesh::Key> sharp = ply.get_attribute(EElement::edge, "sharp")) {
    Set<uint64_t> edges;
    for_int(i, ply.edge_vertices.num()) {
      if (!sharp->has_value(i)) continue;
      const int v0 = wedge_vertex(ply, ply.edge_vertices[i][0]), v1 = wedge_vertex(ply, ply.edge_vertices[i][1]);
      if (edges.add(edge_key(min(v0, v1), max(v0, v1)))) nse++;
    }
  }
  int ncv = 0;
  if (const std::optional<PlyMesh::Key> cusp = ply.get_attribute(EElement::wedge, "cusp")) {
    const VertexWedges vertex_wedges(ply);
    for_int(v, nv) if (ranges::all_of(vertex_wedges[v], [&](int w) { return cusp->has_value(w); })) ncv++;
  }
  return sform("Genus: c=%d b=%d  v=%d f=%d e=%d  genus=%g%s",  //
               nc, nb, nv, nf, ne, genus, (nse + ncv) ? sform("  sharpe=%d cuspv=%d", nse, ncv).c_str() : "");
}

// ** Output, as GMesh::to_ply() would write the mesh that GMesh::from_ply() reads.

// Give each face corner with a "texcoord" value its own copy of its wedge, with that uv.
void fold_corner_uvs() {
  if (mesh.corner_uvs.empty()) return;
  ensure_wedge_vertex(mesh);
  const int nw = mesh.points.num(), nc = mesh.face_vertices.num();
  PlyMesh::Key uv{"uv", 2, Array<float>(2 * (nw + nc), std::numeric_limits<float>::quiet_NaN())};
  if (mesh.uvs.num()) for_int(w, nw) for_int(c, 2) uv.values[w * 2 + c] = mesh.uvs[w][c];
  for_int(k, nc) {
    const int w = mesh.face_vertices[k];
    const int neww = append_wedge_copy(mesh, w, mesh.wedge_vertex[w]);
    for_int(c, 2) uv.values[neww * 2 + c] = mesh.corner_uvs[k][c];
    mesh.face_vertices[k] = neww;
  }
  mesh.corner_uvs.init(0);
  mesh.uvs.init(0);
  mesh.set_attribute(EElement::wedge, std::move(uv));
  keep_wedges = false;
}

// Order and merge the wedges as GMesh::to_ply() does.  If keep_wedges, it keeps the wedges used by faces in their
// order, followed by one wedge for each isolated vertex.  Otherwise, each new wedge is a maximal run of corners around
// a mesh vertex that are contiguous across edges whose two endpoints each have the same attributes in the two adjacent
// faces, created at the first corner of its run in the face order, and the new wedges are ordered by vertex and then
// by creation.  In both cases, the other wedges are dropped.
void order_wedges() {
  ensure_wedge_vertex(mesh);
  const int nw = mesh.points.num(), nv = mesh.num_mesh_vertices(), nc = mesh.face_vertices.num();
  Array<bool> used(nw, false);
  for (const int w : mesh.face_vertices) used[w] = true;
  Array<bool> isolated(nv, true);
  for_int(w, nw) if (used[w]) isolated[mesh.wedge_vertex[w]] = false;
  const VertexWedges vertex_wedges(mesh);
  if (keep_wedges) {
    Array<int> source, new_of_old(nw, -1);
    for_int(w, nw) {
      if (!used[w]) continue;
      new_of_old[w] = source.num();
      source.push(w);
    }
    for_int(v, nv) {
      if (!isolated[v]) continue;
      const int w = vertex_wedges[v][0];
      new_of_old[w] = source.num();
      source.push(w);
    }
    rebuild_wedges(mesh, source, new_of_old);
    return;
  }
  // The adjacency, without removing the illegal faces (which only an operation needing the adjacency removes).
  Adjacency local_adjacency;
  if (!g_adjacency) local_adjacency = build_adjacency(mesh, false);
  const Adjacency& adj = g_adjacency ? *g_adjacency : local_adjacency;
  const auto same_corners = [&](int k1, int k2) {
    const int w1 = mesh.face_vertices[k1], w2 = mesh.face_vertices[k2];
    return w1 == w2 || same_attributes(mesh, w1, w2);
  };
  // The runs, in order of creation: the old wedge of each, and the run of each corner.
  Array<int> run_wedge, corner_run(nc, -1);
  for_int(k0, nc) {
    if (corner_run[k0] >= 0) continue;  // Already in the run of an earlier corner.
    const int r = run_wedge.num();
    run_wedge.push(mesh.face_vertices[k0]);
    corner_run[k0] = r;
    for (const bool forward : {true, false}) {
      for (int k1 = k0;;) {
        const int k2 = forward ? adj.rotate(k1) : adj.unrotate(k1);
        if (k2 < 0 || corner_run[k2] >= 0) break;  // At a boundary, back at k0, or at an earlier run.
        if (!same_corners(k2, k0)) break;
        // The corners of the other endpoint of the crossed edge, in the faces of k1 and k2.
        const int o1 = forward ? adj.next[k1] : adj.prev[k1], o2 = forward ? adj.opp[k1] : adj.next[k2];
        if (!same_corners(o1, o2)) break;
        corner_run[k2] = r;
        k1 = k2;
      }
    }
  }
  for_int(v, nv) if (isolated[v]) run_wedge.push(vertex_wedges[v][0]);
  // Stable counting sort of the runs by vertex.
  Array<int> start(nv + 1, 0);
  for (const int w : run_wedge) start[mesh.wedge_vertex[w] + 1]++;
  for_int(v, nv) start[v + 1] += start[v];
  Array<int> new_of_run(run_wedge.num()), source(run_wedge.num());
  for_int(r, run_wedge.num()) {
    const int i = start[mesh.wedge_vertex[run_wedge[r]]]++;
    new_of_run[r] = i;
    source[i] = run_wedge[r];
  }
  const Array<int> corner_wedge = transformed(corner_run, [&](int r) { return new_of_run[r]; });
  rebuild_wedges_of_corners(mesh, source, corner_wedge);
}

// Drop the keys that no instance has, sort the others by name, and move the keys "normal", "rgb", and "uv" into
// their dedicated arrays if every instance has them.
void normalize_keys(EElement element) {
  Array<PlyMesh::Key>& keys = element == EElement::wedge  ? mesh.wedge_keys
                              : element == EElement::face ? mesh.face_keys
                                                          : mesh.edge_keys;
  Array<PlyMesh::Key> old_keys;
  swap(old_keys, keys);
  for (PlyMesh::Key& key : old_keys) mesh.set_attribute(element, std::move(key));
  std::stable_sort(keys.begin(), keys.end(), [](const auto& k1, const auto& k2) { return k1.name < k2.name; });
}

// Represent the face attributes as GMesh::to_ply() does: if there are at most 1000 distinct face strings, they are
// the materials; else the numeric keys are separate (as already in face_keys and face_colors).  Then number the
// materials by their "matid" keys if these are consistent, else in order of first use.
void normalize_faces() {
  const int nf = mesh.num_faces();
  constexpr int k_max_whole_materials = 1000;
  if (mesh.face_keys.num() || mesh.face_colors.num()) {
    Set<string> distinct;
    bool split_mode = false;
    for_int(f, nf) {
      distinct.add(mesh.face_string(f));
      if (distinct.num() > k_max_whole_materials) {
        split_mode = true;
        break;
      }
    }
    if (!split_mode) {
      Array<string> materials = tabulate(nf, [&](int f) { return mesh.face_string(f); });
      mesh.face_keys.init(0);
      mesh.face_colors.init(0);
      mesh.materials = std::move(materials);
      mesh.face_matids = Array<int>(range(nf));
    }
  }
  const auto material_of = [&](int f) -> const string& {
    static const string empty;
    const int matid = mesh.face_matid(f);
    return matid < mesh.materials.num() ? mesh.materials[matid] : empty;
  };
  // Use the matid keys as material indices if they are consistent.
  const int nm = mesh.materials.num();
  Array<int> key_matid(nm, -1);
  for_int(m, nm) {
    string str;
    const char* s = GMesh::string_key(str, mesh.materials[m].c_str(), "matid");
    if (s) {
      const int matid = to_int(s);
      if (matid >= 0 && matid < 65536) key_matid[m] = matid;
    }
  }
  bool use_matids = nf > 0;
  Map<int, string> string_of_matid;
  for_int(f, nf) {
    const int matid = mesh.face_matid(f) < nm ? key_matid[mesh.face_matid(f)] : -1;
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
      matid = key_matid[mesh.face_matid(f)];
    } else {
      bool is_new;
      matid = matid_of_string.enter(s, matid_of_string.num(), is_new);
      if (matid >= 65536) assertnever("Filterply: more than 65536 distinct face materials");
    }
    if (matid >= materials.num()) materials.resize(matid + 1);
    materials[matid] = s;
    face_matids[f] = matid;
  }
  if (ranges::all_of(face_matids, [](int matid) { return matid == 0; })) face_matids.init(0);
  if (materials.num() == 1 && materials[0] == "") materials.init(0);
  mesh.materials = std::move(materials);
  mesh.face_matids = std::move(face_matids);
}

// List the edges by increasing pairs of mesh vertices (each given by its first wedge), dropping those without
// attributes and, for repeated edges, all but the last one.
void normalize_edges() {
  const int ne = mesh.edge_vertices.num();
  if (!ne) {
    mesh.edge_keys.init(0);
    return;
  }
  Map<uint64_t, int> last_edge;
  Array<bool> remove(ne, true);
  for_int(i, ne) {
    const int v0 = wedge_vertex(mesh, mesh.edge_vertices[i][0]), v1 = wedge_vertex(mesh, mesh.edge_vertices[i][1]);
    if (v0 == v1 || mesh.edge_string(i) == "") continue;
    bool is_new;
    int& last = last_edge.enter(edge_key(min(v0, v1), max(v0, v1)), i, is_new);
    if (!is_new) remove[last] = true;
    last = i;
    remove[i] = false;
  }
  remove_edges(mesh, remove);
  const int nv = mesh.num_mesh_vertices();
  Array<int> first_wedge(nv, -1);
  for_int(w, mesh.points.num()) {
    int& fw = first_wedge[wedge_vertex(mesh, w)];
    if (fw < 0) fw = w;
  }
  Array<int> order(range(mesh.edge_vertices.num()));
  const auto pair = [&](int i) {
    const int v0 = wedge_vertex(mesh, mesh.edge_vertices[i][0]), v1 = wedge_vertex(mesh, mesh.edge_vertices[i][1]);
    return std::pair{min(v0, v1), max(v0, v1)};
  };
  std::stable_sort(order.begin(), order.end(), [&](int i1, int i2) { return pair(i1) < pair(i2); });
  const Array<Vec2<int>> edge_vertices = transformed(order, [&](int i) {
    const auto [v0, v1] = pair(i);
    return V(first_wedge[v0], first_wedge[v1]);
  });
  for (PlyMesh::Key& key : mesh.edge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int i : order) values.push_array(key.values.segment(i * stride, stride));
    key.values = std::move(values);
  }
  mesh.edge_vertices = edge_vertices;
  normalize_keys(EElement::edge);
}

// Transform the mesh into the form that GMesh::to_ply() would produce from GMesh::from_ply(mesh).
void finalize() {
  HH_TIMER("_finalize");
  fold_corner_uvs();
  order_wedges();
  normalize_keys(EElement::wedge);
  for (Pixel& pixel : mesh.colors) pixel[3] = 255;
  {
    bool identity = true;
    for_int(w, mesh.points.num()) identity = identity && mesh.wedge_vertex[w] == w;
    if (identity) mesh.wedge_vertex.init(0);
  }
  const auto consecutive = [](CArrayView<int> ids) {
    return ranges::all_of(range(ids.num()), [&](int i) { return ids[i] == i + 1; });
  };
  if (consecutive(mesh.vertex_ids)) mesh.vertex_ids.init(0);
  if (consecutive(mesh.face_ids)) mesh.face_ids.init(0);
  normalize_faces();
  normalize_keys(EElement::face);
  normalize_edges();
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
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge}) mesh.remove_attribute(element, key);
}

// Set the positions from the wedge attribute key, which must have the same value on all the wedges of each vertex.
void set_positions_from(const string& key_name) {
  const std::optional<PlyMesh::Key> key = mesh.get_attribute(EElement::wedge, key_name);
  if (!key || key->dim < 1 || key->dim > 3) assertnever("Filterply: no attribute '" + key_name + "' of 1 to 3 values");
  const int nw = mesh.points.num();
  for_int(w, nw) {
    if (!key->has_value(w)) assertnever("Filterply: a wedge lacks the attribute '" + key_name + "'");
    Point p{};
    for_int(c, key->dim) p[c] = key->values[w * key->dim + c];
    mesh.points[w] = p;
  }
  const VertexWedges vertex_wedges(mesh);
  for_int(v, vertex_wedges.start.num() - 1) {
    for (const int w : vertex_wedges[v])
      if (mesh.points[w] != mesh.points[vertex_wedges[v][0]])
        assertnever("Filterply: the wedges of a vertex have different values of '" + key_name + "'");
  }
  mesh.remove_attribute(EElement::wedge, key_name);
}

void do_renamekey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string old_key = args.get_string(), new_key = args.get_string();
  for (const EElement element : elements) {
    if (element == EElement::wedge && old_key == "P") {
      PlyMesh::Key key{new_key, 3, Array<float>(mesh.points.num() * 3)};
      for_int(w, mesh.points.num()) for_int(c, 3) key.values[w * 3 + c] = mesh.points[w][c];
      mesh.set_attribute(element, std::move(key));
    } else if (element == EElement::wedge && new_key == "P") {
      set_positions_from(old_key);
    } else {
      if (new_key != "") mesh.copy_attribute(element, old_key, new_key);
      if (new_key != old_key) mesh.remove_attribute(element, old_key);
    }
  }
}

void do_copykey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string old_key = args.get_string(), new_key = args.get_string();
  for (const EElement element : elements) mesh.copy_attribute(element, old_key, new_key);
}

// Ensure that the element "edge" lists every edge of the mesh (without attributes if it was absent).
void list_all_edges() {
  const Adjacency& adj = adjacency();
  Set<uint64_t> listed;
  for (const Vec2<int>& edge : mesh.edge_vertices) {
    const int v0 = wedge_vertex(mesh, edge[0]), v1 = wedge_vertex(mesh, edge[1]);
    listed.add(edge_key(min(v0, v1), max(v0, v1)));
  }
  const int ne0 = mesh.edge_vertices.num();
  for_int(k, adj.num_half_edges()) {
    if (adj.opp[k] >= 0 && adj.opp[k] < k) continue;
    const int v0 = adj.corner_vertex[k], v1 = adj.dest(k);
    if (!listed.add(edge_key(min(v0, v1), max(v0, v1)))) continue;
    mesh.edge_vertices.push(V(mesh.face_vertices[k], mesh.face_vertices[adj.next[k]]));
  }
  const int added = mesh.edge_vertices.num() - ne0;
  for (PlyMesh::Key& key : mesh.edge_keys) {
    const int stride = max(key.dim, 1);
    for_int(i, added * stride) key.values.push(key.dim ? std::numeric_limits<float>::quiet_NaN() : 0.f);
  }
}

void do_assignkey(Args& args) {
  const Array<EElement> elements = parse_elements(args.get_string());
  const string key = args.get_string(), value = args.get_string();
  for (const EElement element : elements) {
    if (element == EElement::edge) list_all_edges();
    mesh.assign_attribute(element, key, value);
  }
}

void do_removeinfo() {
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge})
    for (const string& name : mesh.attribute_names(element)) mesh.remove_attribute(element, name);
  mesh.corner_uvs.init(0);
  mesh.materials.init(0);
  mesh.face_matids.init(0);
  mesh.edge_vertices.init(0);
  mesh.edge_keys.init(0);
  keep_wedges = false;
}

void do_rmfaces(Args& args) {
  const string key = args.get_string();
  const int nf = mesh.num_faces();
  Array<bool> remove(nf, false);
  const std::optional<PlyMesh::Key> face_key = mesh.get_attribute(EElement::face, key);
  if (face_key) for_int(f, nf) remove[f] = face_key->has_value(f);
  const Array<bool> material_has_key =
      transformed(mesh.materials, [&](const string& s) { return GMesh::string_has_key(s.c_str(), key.c_str()); });
  for_int(f, nf) {
    const int matid = mesh.face_matid(f);
    if (matid < material_has_key.num() && material_has_key[matid]) remove[f] = true;
  }
  const int num_removed = narrow_cast<int>(ranges::count(remove, true));
  showdf("Removing %d out of %d faces\n", num_removed, nf);
  if (!num_removed) return;
  remove_faces(mesh, remove);
  invalidate_adjacency();
}

void do_renumber() {
  mesh.vertex_ids.init(0);
  mesh.face_ids.init(0);
  max_vertex_id = mesh.num_mesh_vertices();
  max_face_id = mesh.num_faces();
}

void print_bbox() {
  const Bbox bbox{mesh.points};
  showdf("Bbox %g %g %g  %g %g %g\n", bbox[0, 0], bbox[0, 1], bbox[0, 2], bbox[1, 0], bbox[1, 1], bbox[1, 2]);
}

void do_bbox() {
  print_bbox();
  nooutput = true;
}

void do_flip() {
  for_int(f, mesh.num_faces()) {
    const int k0 = mesh.face_start[f], k1 = mesh.face_start[f + 1];
    std::reverse(mesh.face_vertices.data() + k0, mesh.face_vertices.data() + k1);
    if (mesh.corner_uvs.num()) std::reverse(mesh.corner_uvs.data() + k0, mesh.corner_uvs.data() + k1);
  }
  invalidate_adjacency();
}

// Split each mesh vertex into one vertex per group of its corners, as Filtermesh does: a group is a maximal run of
// corners around the vertex (across edges that are not sharp) that have the same wedge, or, if the wedges are not
// kept, wedges with the same attributes.  Each group gets its own wedge (a copy if the wedge spans several groups),
// which becomes its own vertex.  The first new vertex of each old vertex keeps its id, and the others get new ids.
// The isolated vertices are removed, and the edge attributes are kept only between vertices that are not split.
void do_splitcorners() {
  const Adjacency& adj = adjacency();
  ensure_wedge_vertex(mesh);
  ensure_vertex_ids(mesh);
  const int nv = adj.nv;
  Set<uint64_t> sharp_edges;
  if (const std::optional<PlyMesh::Key> sharp = mesh.get_attribute(EElement::edge, "sharp")) {
    for_int(i, mesh.edge_vertices.num()) {
      if (!sharp->has_value(i)) continue;
      const int v0 = mesh.wedge_vertex[mesh.edge_vertices[i][0]], v1 = mesh.wedge_vertex[mesh.edge_vertices[i][1]];
      sharp_edges.add(edge_key(min(v0, v1), max(v0, v1)));
    }
  }
  const auto same_wedge = [&](int w1, int w2) { return w1 == w2 || (!keep_wedges && same_attributes(mesh, w1, w2)); };
  Array<bool> is_split(nv, false);
  Array<int> claimed(mesh.points.num(), -1);  // The group that claimed each wedge, as a corner index.
  for_int(v, nv) {
    const CArrayView<int> corners = adj.corners(v);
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
      const int k = corners[i], k2 = adj.rotate(k);
      if (k2 < 0 || !same_wedge(mesh.face_vertices[k], mesh.face_vertices[k2])) continue;
      const int v1 = adj.dest(k);
      if (sharp_edges.contains(edge_key(min(v, v1), max(v, v1)))) continue;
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
        const int w = mesh.face_vertices[corners[g]];
        if (claimed[w] < 0) {
          claimed[w] = corners[g];
          gw = w;
        } else {
          gw = append_wedge_copy(mesh, w, v);
          claimed.push(corners[g]);
        }
      }
      mesh.face_vertices[corners[i]] = gw;
    }
    is_split[v] = num_groups > 1;
  }
  // Drop the wedges used by no face.
  {
    const int nw = mesh.points.num();
    Array<bool> used(nw, false);
    for (const int w : mesh.face_vertices) used[w] = true;
    Array<int> source, new_of_old(nw, -1);
    for_int(w, nw) {
      if (!used[w]) continue;
      new_of_old[w] = source.num();
      source.push(w);
    }
    Array<bool> remove_edge(mesh.edge_vertices.num(), false);
    for_int(i, remove_edge.num()) {
      remove_edge[i] = is_split[mesh.wedge_vertex[mesh.edge_vertices[i][0]]] ||
                       is_split[mesh.wedge_vertex[mesh.edge_vertices[i][1]]];
    }
    remove_edges(mesh, remove_edge);
    rebuild_wedges(mesh, source, new_of_old);
  }
  // Each wedge becomes its own vertex.
  const int nw = mesh.points.num();
  Array<bool> seen(nv, false);
  Array<int> vertex_ids(nw);
  for_int(w, nw) {
    const int v = mesh.wedge_vertex[w];
    vertex_ids[w] = seen[v] ? ++max_vertex_id : mesh.vertex_ids[v];
    seen[v] = true;
  }
  mesh.vertex_ids = std::move(vertex_ids);
  mesh.wedge_vertex.init(0);
  keep_wedges = false;
  invalidate_adjacency();
}

void do_transf(Args& args) {
  const Frame frame = FrameIO::parse_frame(args.get_string());
  showdf("Applying transform; normals (if any) may be wrong\n");
  for (Point& p : mesh.points) p = p * frame;
}

void do_normaltransf(Args& args) {
  Frame frame = FrameIO::parse_frame(args.get_string());
  assertw(is_zero(frame.p()));  // No translation.
  frame.p() = Point(0.f, 0.f, 0.f);
  if (mesh.normals.num()) {
    for (Vector& n : mesh.normals) n = n * frame;
  } else if (std::optional<PlyMesh::Key> key = mesh.get_attribute(EElement::wedge, "normal"); key && key->dim == 3) {
    for_int(w, mesh.points.num()) {
      if (!key->has_value(w)) continue;
      const Vector n = Vector(key->values[w * 3 + 0], key->values[w * 3 + 1], key->values[w * 3 + 2]) * frame;
      for_int(c, 3) key->values[w * 3 + c] = n[c];
    }
    mesh.set_attribute(EElement::wedge, std::move(*key));
  }
}

void do_uvtopos() {
  const bool keep_uv = getenv_bool("KEEPUV");
  PlyMesh::Key key{"uvpos", 3, Array<float>(mesh.points.num() * 3)};
  const std::optional<PlyMesh::Key> uv = mesh.get_attribute(EElement::wedge, "uv");
  if (!uv || uv->dim != 2) assertnever("Filterply: -uvtopos requires the attribute uv");
  for_int(w, mesh.points.num()) {
    for_int(c, 2) key.values[w * 3 + c] = uv->values[w * 2 + c];
    key.values[w * 3 + 2] = 0.f;
  }
  mesh.set_attribute(EElement::wedge, std::move(key));
  set_positions_from("uvpos");
  if (!keep_uv) mesh.remove_attribute(EElement::wedge, "uv");
}

void do_checkcorners(Args& args) {
  const string key_name = args.get_string();
  const std::optional<PlyMesh::Key> key = mesh.get_attribute(EElement::wedge, key_name);
  const int nv = mesh.num_mesh_vertices();
  const VertexWedges vertex_wedges(mesh);
  Array<int> num_corners(nv, 0), num_corners_with_key(nv, 0);
  for (const int w : mesh.face_vertices) {
    const int v = wedge_vertex(mesh, w);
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

// Append the mesh other to mesh, giving its vertices and faces new ids.
void merge_mesh(PlyMesh& other) {
  ensure_wedge_vertex(mesh);
  ensure_wedge_vertex(other);
  ensure_vertex_ids(mesh);
  ensure_face_ids(mesh);
  const int nw0 = mesh.points.num(), nv0 = mesh.num_mesh_vertices(), nf0 = mesh.num_faces();
  const int nw1 = other.points.num(), nv1 = other.num_mesh_vertices(), nf1 = other.num_faces();
  // The attributes, concatenated with absent values where a mesh lacks them.
  for (const EElement element : {EElement::wedge, EElement::face, EElement::edge}) {
    Array<string> names = mesh.attribute_names(element);
    names.push_array(other.attribute_names(element));
    const int n0 = num_instances(mesh, element), n1 = num_instances(other, element);
    Array<PlyMesh::Key> keys;
    for (const string& name : names) {
      if (ranges::any_of(keys, [&](const PlyMesh::Key& key) { return key.name == name; })) continue;
      std::optional<PlyMesh::Key> key0 = mesh.get_attribute(element, name);
      std::optional<PlyMesh::Key> key1 = other.get_attribute(element, name);
      if (!key0 && !key1) continue;  // Only within the material strings.
      const int dim = key0 ? key0->dim : key1->dim;
      if (key0 && key1 && key0->dim != key1->dim) assertnever("Filterply: attribute '" + name + "' differs in dim");
      const int stride = max(dim, 1);
      const float absent = dim ? std::numeric_limits<float>::quiet_NaN() : 0.f;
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
    for (const PlyMesh::Key& key : keys) mesh.remove_attribute(element, key.name);
    if (element == EElement::wedge) {
      mesh.points.push_array(other.points);
      for (const int v : other.wedge_vertex) mesh.wedge_vertex.push(nv0 + v);
      for_int(v, nv1) mesh.vertex_ids.push(++max_vertex_id);
    } else if (element == EElement::face) {
      for (const int w : other.face_vertices) mesh.face_vertices.push(nw0 + w);
      for (const int k : other.face_start.slice(1, nf1 + 1)) mesh.face_start.push(mesh.face_start[nf0] + k);
      if (mesh.materials.empty() && nf0) mesh.materials.push("");
      const int nm0 = mesh.materials.num();
      if (mesh.face_matids.empty()) mesh.face_matids.init(nf0, 0);
      for_int(f, nf1) mesh.face_matids.push(nm0 + other.face_matid(f));
      mesh.materials.push_array(other.materials);
      if (other.materials.empty() && nf1) mesh.materials.push("");
      for_int(f, nf1) mesh.face_ids.push(++max_face_id);
      if (mesh.corner_uvs.num() || other.corner_uvs.num())
        assertnever("Filterply: -merge does not support the face property texcoord");
    } else {
      for (const Vec2<int>& edge : other.edge_vertices) mesh.edge_vertices.push(V(nw0 + edge[0], nw0 + edge[1]));
    }
    for (PlyMesh::Key& key : keys) mesh.set_attribute(element, std::move(key));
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
      if (fi().peek() != 'p') assertnever("Filterply: the file '" + filename + "' is not a PLY file");
      other = read_ply(fi());
    }
    const Adjacency adj = build_adjacency(other);
    showdf("%s:\n", filename.c_str());
    showdf("  %s\n", genus_string(other, adj).c_str());
    merge_mesh(other);
  }
}

void do_genus() { showdf("%s\n", genus_string(mesh, adjacency()).c_str()); }

void do_nice() {
  const Adjacency& adj = adjacency();
  for_int(v, adj.nv) {
    int num_fans;
    (void)vertex_fans(adj, v, num_fans);
    assertx(num_fans <= 1);
  }
  const Array<bool> removed(mesh.num_faces(), false);
  for_int(f, mesh.num_faces()) assertx(is_nice_face(mesh, adj, f, removed));
}

void do_fixvertices() {
  const Adjacency& adj = adjacency();
  ensure_vertex_ids(mesh);
  HH_STAT(Svnrings);
  const int nv = adj.nv;
  for_int(v, nv) {
    int num_fans;
    const Array<int> fan = vertex_fans(adj, v, num_fans);
    if (num_fans <= 1) continue;
    Svnrings.enter(num_fans);
    // The fan of the first corner keeps the vertex; each other fan gets a new vertex, with copies of its wedges.
    const CArrayView<int> corners = adj.corners(v);
    const int fan0 = fan[0];
    Array<int> new_vertex(num_fans, -1);
    Map<uint64_t, int> new_wedge;  // The new wedge of each (fan, old wedge), as edge_key(fan, w).
    for_int(i, corners.num()) {
      if (fan[i] == fan0) continue;
      int& vnew = new_vertex[fan[i]];
      if (vnew < 0) {
        vnew = mesh.vertex_ids.num();
        mesh.vertex_ids.push(++max_vertex_id);
      }
      const int k = corners[i], w = mesh.face_vertices[k];
      bool is_new;
      int& neww = new_wedge.enter(edge_key(fan[i], w), -1, is_new);
      if (is_new) neww = append_wedge_copy(mesh, w, vnew);
      mesh.face_vertices[k] = neww;
    }
  }
  showdf("Fixed %d vertices\n", Svnrings.inum());
  if (Svnrings.inum()) {
    // In Filtermesh, the "wid" keys of the corners of a split vertex then span two vertices, so its GMesh::to_ply()
    // regroups the wedges.
    keep_wedges = false;
    invalidate_adjacency();
  }
}

void do_fixfaces() {
  const Adjacency& adj = adjacency();
  const int nf = mesh.num_faces();
  const Array<bool> none(nf, false);
  Array<bool> candidate(nf);
  parallel_for(range(nf), [&](const int f) { candidate[f] = !is_nice_face(mesh, adj, f, none); });
  Array<bool> removed(nf, false);
  int num_fixed = 0;
  for_int(f, nf) {
    if (!candidate[f] || is_nice_face(mesh, adj, f, removed)) continue;  // The other face may be gone now.
    removed[f] = true;
    num_fixed++;
  }
  showdf("Fixed %d faces\n", num_fixed);
  if (!num_fixed) return;
  remove_faces(mesh, removed);
  invalidate_adjacency();
}

// Remove the faces of the given components, the vertices left without faces by that removal, and then (with a
// message) the other isolated vertices, as Filtermesh's remove_component() and remove_isolated_vertices().
void remove_components(CArrayView<int> label, CArrayView<bool> remove_component) {
  const int nf = mesh.num_faces(), nv = mesh.num_mesh_vertices();
  const Array<bool> remove_face = tabulate(nf, [&](int f) { return remove_component[label[f]]; });
  Array<bool> touched(nv, false), has_face(nv, false);
  for_int(f, nf) {
    for (const int w : mesh.face(f)) (remove_face[f] ? touched : has_face)[wedge_vertex(mesh, w)] = true;
  }
  remove_faces(mesh, remove_face);
  const Array<bool> remove1 = tabulate(nv, [&](int v) { return touched[v] && !has_face[v]; });
  const Array<bool> remove2 = tabulate(nv, [&](int v) { return !touched[v] && !has_face[v]; });
  const int num_isolated = narrow_cast<int>(ranges::count(remove2, true));
  const Array<bool> remove = tabulate(nv, [&](int v) { return remove1[v] || remove2[v]; });
  remove_vertices(mesh, remove);
  if (num_isolated) showdf("Removed %d isolated vertices\n", num_isolated);
  if (contains(remove_face, true) || contains(remove, true)) invalidate_adjacency();
}

void do_rmcomp(Args& args) {
  HH_TIMER("_rmcomp");
  const int maxnumf = args.get_int();
  int num_components;
  const Array<int> label = face_components(mesh, adjacency(), num_components);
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
  const Array<int> label = face_components(mesh, adjacency(), num_components);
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
  ensure_wedge_vertex(mesh);
  ensure_vertex_ids(mesh);
  if (bndmerge) (void)adjacency();  // Built first, since it may remove illegal faces.
  const int nv = mesh.num_mesh_vertices(), nf = mesh.num_faces();
  Array<bool> boundary(nv, !bndmerge);
  if (bndmerge) {
    const Adjacency& adj = adjacency();
    for_int(k, adj.num_half_edges()) {
      if (adj.opp[k] >= 0) continue;
      boundary[adj.corner_vertex[k]] = boundary[adj.dest(k)] = true;
    }
  }
  const VertexWedges vertex_wedges(mesh);
  // As Filtermesh's geometric_merge(): the positions are compared after mapping the bounding box to a small cube.
  const Frame xform = Bbox{mesh.points}.get_frame_to_small_cube();
  Array<int> new_vertex(nv), rep;  // The new vertex of each vertex, and the old vertex representing each new one.
  {
    HashPoint hp;
    Array<int> group_vertex;  // The new vertex of each group of HashPoint.
    for_int(v, nv) {
      const Point& p = mesh.points[vertex_wedges[v][0]];
      const int i = boundary[v] ? hp.enter(p * xform) : -1;
      if (i == -1 || i == group_vertex.num()) {
        new_vertex[v] = rep.num();
        rep.push(v);
        if (i >= 0) group_vertex.push(new_vertex[v]);
      } else {
        new_vertex[v] = group_vertex[i];
        HH_SSTAT(Smerged, dist(p, mesh.points[vertex_wedges[rep[new_vertex[v]]][0]]));
      }
    }
    showdf("gmerge: will keep %d/%d vertices\n", rep.num(), nv);
  }
  for_int(w, mesh.points.num()) {
    const int vnew = new_vertex[mesh.wedge_vertex[w]];
    mesh.wedge_vertex[w] = vnew;
    mesh.points[w] = mesh.points[vertex_wedges[rep[vnew]][0]];
  }
  mesh.vertex_ids = transformed(rep, [&](int v) { return mesh.vertex_ids[v]; });
  // The faces with the same cycle of new vertices as an earlier face, or the reverse cycle of any face, are removed.
  const auto cycle = [&](int f, bool reversed) {
    Array<int> vertices = transformed(mesh.face(f), [&](int w) { return mesh.wedge_vertex[w]; });
    if (reversed) std::reverse(vertices.begin(), vertices.end());
    const int n = vertices.num();
    int mini = 0;
    for_int(i, n) if (mesh.vertex_ids[vertices[i]] < mesh.vertex_ids[vertices[mini]]) mini = i;
    return tabulate(n, [&](int i) { return vertices[(mini + i) % n]; });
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
    if (mesh.face(f).num() < 3) continue;
    if (!cycles.add(cycle(f, false))) {
      Warning("Eliminating duplicate face");
      remove[f] = true;
    }
  }
  for_int(f, nf) {
    if (remove[f] || mesh.face(f).num() < 3) continue;
    if (cycles.contains(cycle(f, true))) {
      Warning("Eliminating reverse-duplicate face");
      remove[f] = true;
    }
  }
  showdf("gmerge: will keep %d/%d faces\n", nf - narrow_cast<int>(ranges::count(remove, true)), nf);
  // Drop the corners whose vertex repeats the previous one (or the first one), and the faces left with fewer than 3.
  {
    Array<int> face_vertices, face_start{0};
    Array<Uv> corner_uvs;
    for_int(f, nf) {
      const int start = face_vertices.num();
      for_intL(k, mesh.face_start[f], mesh.face_start[f + 1]) {
        const int w = mesh.face_vertices[k], v = mesh.wedge_vertex[w];
        if (face_vertices.num() > start &&
            (mesh.wedge_vertex[face_vertices.last()] == v || mesh.wedge_vertex[face_vertices[start]] == v))
          continue;
        face_vertices.push(w);
        if (mesh.corner_uvs.num()) corner_uvs.push(mesh.corner_uvs[k]);
      }
      if (face_vertices.num() - start < 3) remove[f] = true;
      face_start.push(face_vertices.num());
    }
    mesh.face_vertices = std::move(face_vertices);
    mesh.face_start = std::move(face_start);
    mesh.corner_uvs = std::move(corner_uvs);
  }
  remove_faces(mesh, remove);
  // As in Filtermesh, the faces of the merged mesh get consecutive ids.
  mesh.face_ids.init(0);
  max_face_id = mesh.num_faces();
  invalidate_adjacency();
}

float checkflat = 0.f;

// Triangulate each face with more than 3 vertices, as Filtermesh does: if checkflat is positive and the face is flat
// within checkflat (relative to the square root of its area), by splitting it along the diagonal from its first to
// its third vertex (repeatedly); otherwise, by a center split, which adds a vertex at the centroid, with the normal
// of the polygon and the mean rgb and uv if all the corners have them.  The new faces are appended, with new ids.
void do_triangulate() {
  fold_corner_uvs();
  ensure_wedge_vertex(mesh);
  ensure_vertex_ids(mesh);
  ensure_face_ids(mesh);
  const int nf = mesh.num_faces();
  HH_STAT(Sfverts);
  for_int(f, nf) if (mesh.face(f).num() > 3) Sfverts.enter(mesh.face(f).num());
  showdf("Found %d faces to triangulate\n", Sfverts.inum());
  if (!Sfverts.inum()) {
    Sfverts.set_print(false);
    return;
  }
  // The undirected edges between mesh vertices, to detect an existing diagonal.
  Set<uint64_t> edges;
  const auto add_edge = [&](int w0, int w1) {
    const int v0 = mesh.wedge_vertex[w0], v1 = mesh.wedge_vertex[w1];
    return edges.add(edge_key(min(v0, v1), max(v0, v1)));
  };
  const auto has_edge = [&](int w0, int w1) {
    const int v0 = mesh.wedge_vertex[w0], v1 = mesh.wedge_vertex[w1];
    return edges.contains(edge_key(min(v0, v1), max(v0, v1)));
  };
  for_int(f, nf) {
    const CArrayView<int> face = mesh.face(f);
    for_int(i, face.num())(void) add_edge(face[i], face[(i + 1) % face.num()]);
  }
  // The attributes "normal", "rgb", and "uv" of the wedges, which a center split interpolates.
  std::optional<PlyMesh::Key> interpolated[3];
  const char* const interpolated_names[3] = {"normal", "rgb", "uv"};
  for_int(i, 3) interpolated[i] = mesh.get_attribute(EElement::wedge, interpolated_names[i]);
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
    for (const int w : wedges) poly.push(mesh.points[w]);
    const int vnew = mesh.vertex_ids.num();
    mesh.vertex_ids.push(++max_vertex_id);
    const int wnew = append_wedge_copy(mesh, wedges[0], vnew);
    mesh.points[wnew] = mean(poly);
    for_int(i, 3) {
      if (!interpolated[i]) continue;
      PlyMesh::Key& key = *interpolated[i];
      const int dim = key.dim;
      const bool have_all = ranges::all_of(wedges, [&](int w) { return key.has_value(w); });
      Array<float> value(dim, have_all ? 0.f : std::numeric_limits<float>::quiet_NaN());
      if (have_all) {
        if (i == 0) {
          const Vector normal = poly.get_normal();
          for_int(c, dim) value[c] = normal[c];
        } else {
          for (const int w : wedges) for_int(c, dim) value[c] += key.values[w * dim + c];
          for_int(c, dim) value[c] /= float(wedges.num());
        }
      }
      key.values.push_array(value);
    }
    for_int(i, wedges.num()) output_face(V(wedges[i], wedges[(i + 1) % wedges.num()], wnew), f);
  };
  for_int(f, nf) {
    if (mesh.face(f).num() <= 3) continue;
    remove[f] = true;
    Array<int> wedges(mesh.face(f));
    for (;;) {
      bool is_flat = false;
      if (checkflat) {
        Polygon poly;
        for (const int w : wedges) poly.push(mesh.points[w]);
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
    mesh.remove_attribute(EElement::wedge, interpolated_names[i]);
    mesh.set_attribute(EElement::wedge, std::move(*interpolated[i]));
  }
  // Append the new faces, with the attributes of their source faces, and remove the split faces.
  const int num_new = new_face_source.num();
  for_int(i, num_new) {
    const int f = new_face_source[i];
    for_intL(k, new_face_start[i], new_face_start[i + 1]) mesh.face_vertices.push(new_face_vertices[k]);
    mesh.face_start.push(mesh.face_vertices.num());
    if (mesh.face_matids.num()) {
      const int matid = mesh.face_matids[f];  // (A copy, since push() may reallocate the array.)
      mesh.face_matids.push(matid);
    }
    mesh.face_ids.push(++max_face_id);
    if (mesh.face_colors.num()) mesh.face_colors.push(Pixel(mesh.face_colors[f]));
    for (PlyMesh::Key& key : mesh.face_keys) {
      const int stride = max(key.dim, 1);
      for_int(c, stride) key.values.push(float(key.values[f * stride + c]));
    }
  }
  for_int(i, num_new) remove.push(false);
  remove_faces(mesh, remove);
  invalidate_adjacency();
}

void do_info() {
  const Adjacency& adj = adjacency();
  const int nf = mesh.num_faces();
  showdf("%s\n", genus_string(mesh, adj).c_str());
  showdf("Wedges (PLY vertices): %d\n", mesh.points.num());
  const VertexWedges vertex_wedges(mesh);
  const auto point = [&](int v) -> const Point& { return mesh.points[vertex_wedges[v][0]]; };
  const auto polygon = [&](int f) {
    Polygon poly;
    for (const int w : mesh.face(f)) poly.push(mesh.points[w]);
    return poly;
  };
  {
    HH_STAT(Scompf);
    int num_components;
    const Array<int> label = face_components(mesh, adj, num_components);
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
    for_int(k, adj.num_half_edges()) if (adj.opp[k] < 0 || k < adj.opp[k])
        Selen.enter(dist(point(adj.corner_vertex[k]), point(adj.dest(k))));
  }
  {
    HH_STAT(Sfvertices);
    for_int(f, nf) Sfvertices.enter(mesh.face(f).num());
  }
  {
    HH_STAT(Sbvalence);
    HH_STAT(Sivalence);
    HH_STAT(Svalence);
    for_int(v, adj.nv) {
      int degree = 0;
      bool is_boundary = false;
      for (const int k : adj.corners(v)) {
        degree += adj.opp[k] < 0 ? 2 : 1;
        is_boundary = is_boundary || adj.opp[k] < 0 || adj.unrotate(k) < 0;
      }
      Svalence.enter(degree);
      int num_fans;
      (void)vertex_fans(adj, v, num_fans);
      if (num_fans != 1 || !degree) continue;
      (is_boundary ? Sbvalence : Sivalence).enter(degree);
    }
  }
  {
    double vol = 0.;
    bool have_all_triangles = true;
    Point centroid(0.f, 0.f, 0.f);
    if (adj.nv) {
      Homogeneous h;
      for_int(v, adj.nv) h += point(v);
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
    const int n = num_instances(mesh, element);
    for (const string& name : mesh.attribute_names(element)) {
      const std::optional<PlyMesh::Key> key = mesh.get_attribute(element, name);
      string description;
      if (!key) {
        description = "in the material strings";
      } else {
        const int count = narrow_cast<int>(ranges::count_if(range(n), [&](int i) { return key->has_value(i); }));
        const bool dedicated = element == EElement::wedge
                                   ? (name == "normal" && mesh.normals.num()) ||
                                         (name == "rgb" && mesh.colors.num()) || (name == "uv" && mesh.uvs.num())
                               : element == EElement::face ? name == "rgb" && mesh.face_colors.num()
                                                           : false;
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

// Check the wedges as GMesh::from_ply() does: each mesh vertex has wedges, all at the same position.
void check_wedges() {
  const VertexWedges vertex_wedges(mesh);
  for_int(v, vertex_wedges.start.num() - 1) {
    const CArrayView<int> wedges = vertex_wedges[v];
    if (wedges.empty()) assertnever(sform("ply: vertex %d has no wedges", v));
    for (const int w : wedges)
      if (mesh.points[w] != mesh.points[wedges[0]])
        assertnever(sform("ply: the wedges %d and %d of vertex %d have different positions", wedges[0], w, v));
  }
}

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

}  // namespace

int main(int argc, const char** argv) {
  // The PLY output must not be preceded by diagnostics.
  if (!has_option(argc, argv, {"-nooutput", "-tomesh", "-stat", "-bbox"})) keep_diagnostics_out_of_stdout();
  ParseArgs args(argc, argv);
  HH_ARGSC("A PLY mesh is read from stdin or first arg.  Subsequent options are:");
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
  HH_ARGSD(checkcorners, "key : count key values at vertices and wedges");
  HH_ARGSC("", ":");
  HH_ARGSD(bbox, ": print bounding box (and do not write the mesh)");
  HH_ARGSD(genus, ": print mesh genus");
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
  HH_ARGSD(merge, "mesh1.ply ... : merge other meshes");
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
    if (fi().peek() != 'p') assertnever("Filterply: the input is not a PLY file (Filtermesh reads other formats)");
    const Array<string> header_lines = read_ply_header(fi());
    for (const string& comment : ply_header_comments(header_lines)) showff("|%s\n", comment.c_str());
    showff("%s", args.header().c_str());
    {
      HH_TIMER("_readply");
      mesh = read_ply_body(fi(), header_lines);
    }
    mesh.comments.init(0);
    check_wedges();
    keep_wedges = mesh.wedge_vertex.num() > 0;
    max_vertex_id = max_id(mesh.vertex_ids, mesh.num_mesh_vertices());
    max_face_id = max_id(mesh.face_ids, mesh.num_faces());
    HH_TIMER("Filterply_postread");
    args.parse();
  }
  hh_clean_up();
  if (!nooutput) {
    finalize();
    if (tomesh) {
      GMesh gmesh = GMesh::from_ply(mesh);
      if (!keep_wedges) {
        for (Vertex v : gmesh.vertices()) gmesh.update_string(v, "wid", nullptr);
        for (Face f : gmesh.faces())
          for (Corner c : gmesh.corners(f)) gmesh.update_string(c, "wid", nullptr);
      }
      gmesh.write(std::cout);
    } else {
      mesh.comments.init(0);
      mesh.add_comment_lines(diagnostics_transcript());
      HH_TIMER("_writeply");
      write_ply(std::cout, mesh);
    }
  }
  return 0;
}
