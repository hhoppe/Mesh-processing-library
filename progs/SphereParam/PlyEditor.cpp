// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "PlyEditor.h"

#include <cstring>  // std::memcmp(), std::memcpy()

#include "libHh/PlyMeshOp.h"

namespace hh {

PlyEditor::PlyEditor(PlyMesh ply) : _ply(std::move(ply)) {
  _ply.fold_corner_uvs();
  _ply.check_wedges();
  _ply.ensure_wedge_vertex();
  _ply.ensure_vertex_labels();
  _ply.ensure_face_labels();
  _max_vertex_label = _ply.max_vertex_label();
  _max_face_label = _ply.max_face_label();
  remove_illegal_elements(_ply);
  _opp = PlyAdjacency(_ply).release_opp();
  const int nf = _ply.num_faces(), nv = _ply.num_mesh_vertices();
  for_int(f, nf) if (_ply.face(f).num() != 3) assertnever("PlyEditor: the mesh has a face that is not a triangle");
  _face_removed.init(nf, false);
  _vertex_corner.init(nv, -1);
  Array<int> num_corners(nv, 0);
  for_int(k, _opp.num()) {
    const int v = vertex(k);
    if (num_corners[v]++ == 0) _vertex_corner[v] = k;
  }
  for_int(v, nv) {
    if (!num_corners[v]) assertnever("PlyEditor: the mesh has an isolated vertex");
    if (corners(v).num() != num_corners[v]) assertnever("PlyEditor: the mesh is not manifold at a vertex");
  }
}

InlinedArray<int, 10> PlyEditor::corners(int v) const {
  InlinedArray<int, 10> result;
  int k0 = _vertex_corner[v];
  assertx(k0 >= 0);
  for (;;) {
    int k = k0;
    do {
      result.push(k);
      k = _opp[k] >= 0 ? next(_opp[k]) : -1;
    } while (k >= 0 && k != k0);
    if (k >= 0 || _opp[prev(k0)] < 0) return result;  // All around an interior vertex, or across a boundary fan.
    // Start again from the most counterclockwise corner.
    while (_opp[prev(k0)] >= 0) k0 = _opp[prev(k0)];
    result.init(0);
  }
}

InlinedArray<int, 10> PlyEditor::neighbors(int v) const {
  const InlinedArray<int, 10> ks = corners(v);
  InlinedArray<int, 10> result;
  for (const int k : ks) result.push(dest_vertex(k));
  if (_opp[prev(ks[0])] < 0) result.push(vertex(prev(ks[0])));  // At a boundary.
  return result;
}

int PlyEditor::add_interpolated_wedge(int w1, int w2, float frac1, int v) {
  const int w = _ply.append_wedge_copy(w1, v);
  _ply._points[w] = interp(_ply._points[w1], _ply._points[w2], frac1);
  if (_ply._normals.num()) _ply._normals[w] = normalized(interp(_ply._normals[w1], _ply._normals[w2], frac1));
  if (_ply._colors.num()) {
    for_int(c, 4) {
      const float value1 = _ply._colors[w1][c], value2 = _ply._colors[w2][c];
      _ply._colors[w][c] = uint8_t(interp(value1, value2, frac1) + .5f);
    }
  }
  if (_ply._uvs.num()) _ply._uvs[w] = interp(_ply._uvs[w1], _ply._uvs[w2], frac1);
  for (PlyMesh::Key& key : _ply._wedge_keys) {
    const bool interpolate = key.dim > 0 && (key.name == "normal" || key.name == "rgb" || key.name == "uv") &&
                             key.has_value(w1) && key.has_value(w2);
    float sum2 = 0.f;
    for_int(c, max(key.dim, 1)) {
      float& value = key.values[w * max(key.dim, 1) + c];
      if (interpolate) {
        value = interp(key.values[w1 * key.dim + c], key.values[w2 * key.dim + c], frac1);
        sum2 += square(value);
      } else {
        value = key.dim ? NAN : 0.f;  // An absent value.
      }
    }
    if (interpolate && key.name == "normal") for_int(c, key.dim) key.values[w * key.dim + c] /= sqrt(assertx(sum2));
  }
  return w;
}

int PlyEditor::add_face(int source_face, const Vec3<int>& wedges) {
  const int f = num_faces();
  _face_removed.push(false);
  _ply._face_vertices.push_array(wedges);
  _ply._face_start.push(_ply._face_vertices.num());
  _ply._face_labels.push(++_max_face_label);
  if (_ply._face_matids.num()) _ply._face_matids.push(int(_ply._face_matids[source_face]));
  if (_ply._face_colors.num()) _ply._face_colors.push(Pixel(_ply._face_colors[source_face]));
  for (PlyMesh::Key& key : _ply._face_keys) {
    const int stride = max(key.dim, 1);
    for_int(c, stride) key.values.push(float(key.values[source_face * stride + c]));
  }
  for_int(j, 3) _opp.push(-1);
  return f;
}

int PlyEditor::split_edge(int k, float frac1) {
  assertx(_opp[k] >= 0);  // Splitting a boundary edge is not implemented.
  // The edge goes from vertex v1 to v2; the faces are (v1, v2, vs1) with corners k, k1, k2, and (v2, v1, vs2) with
  // corners m, m1, m2.
  const int k1 = next(k), k2 = prev(k), m = _opp[k], m1 = next(m), m2 = prev(m);
  const auto wedge = [&](int corner) { return _ply._face_vertices[corner]; };
  const int v1 = vertex(k), v2 = vertex(m), vs1 = vertex(k2), vs2 = vertex(m2);
  const int wv1f1 = wedge(k), wv2f1 = wedge(k1), wv2f2 = wedge(m), wv1f2 = wedge(m1);
  const int vn = num_vertices();
  _ply._vertex_labels.push(++_max_vertex_label);
  const int wn1 = add_interpolated_wedge(wv1f1, wv2f1, frac1, vn);
  const int wn2 = wv1f1 == wv1f2 && wv2f1 == wv2f2 ? wn1 : add_interpolated_wedge(wv1f2, wv2f2, frac1, vn);
  const int f1 = face(k), f2 = face(m);
  _face_removed[f1] = _face_removed[f2] = true;
  const int a = 3 * add_face(f1, V(wn1, wv2f1, wedge(k2)));  // (vn, v2, vs1)
  const int b = 3 * add_face(f1, V(wn1, wedge(k2), wv1f1));  // (vn, vs1, v1)
  const int c = 3 * add_face(f2, V(wn2, wv1f2, wedge(m2)));  // (vn, v1, vs2)
  const int d = 3 * add_face(f2, V(wn2, wedge(m2), wv2f2));  // (vn, vs2, v2)
  link(a + 1, _opp[k1]);
  link(b + 1, _opp[k2]);
  link(c + 1, _opp[m1]);
  link(d + 1, _opp[m2]);
  link(a + 0, d + 2);
  link(b + 0, a + 2);
  link(c + 0, b + 2);
  link(d + 0, c + 2);
  _vertex_corner.push(a);
  _vertex_corner[v1] = c + 1;
  _vertex_corner[v2] = a + 1;
  _vertex_corner[vs1] = b + 1;
  _vertex_corner[vs2] = d + 1;
  return vn;
}

bool PlyEditor::legal_edge_collapse(int k) const {
  const int v = vertex(k), v2 = dest_vertex(k);
  if (is_boundary_vertex(v) || is_boundary_vertex(v2)) return false;  // Not implemented.
  const int vs1 = vertex(prev(k)), vs2 = vertex(prev(_opp[k]));
  const InlinedArray<int, 10> neighbors1 = neighbors(v);
  return ranges::none_of(neighbors(v2),
                         [&](int vv) { return vv != v && vv != vs1 && vv != vs2 && contains(neighbors1, vv); });
}

void PlyEditor::collapse_edge(int k) {
  assertx(legal_edge_collapse(k));
  const int k1 = next(k), k2 = prev(k), m = _opp[k], m1 = next(m), m2 = prev(m);
  const int v = vertex(k), v2 = vertex(m), vs1 = vertex(k2), vs2 = vertex(m2);
  const InlinedArray<int, 10> corners1 = corners(v), corners2 = corners(v2);
  const int wv = _ply._face_vertices[k];
  // The wedges of v2 in the remaining faces are replaced by copies at vertex v.  (Few edges are collapsed, and
  // canonicalize() later merges the wedges with the same attributes.)
  Array<int> old_wedges1, old_wedges2, new_wedges;
  for (const int kk : corners1) old_wedges1.push(_ply._face_vertices[kk]);
  for (const int kk : corners2) old_wedges2.push(_ply._face_vertices[kk]);
  for (const int kk : corners2) {
    if (face(kk) == face(k) || face(kk) == face(m)) continue;
    const int w = _ply.append_wedge_copy(_ply._face_vertices[kk], v);
    _ply._face_vertices[kk] = w;
    new_wedges.push(w);
  }
  const Point newp = interp(_ply._points[wv], _ply._points[_ply._face_vertices[m]]);
  for (const Array<int>* wedges : {&old_wedges1, &new_wedges})
    for (const int w : *wedges) _ply._points[w] = newp;
  const auto adjust_attribute = [&](void* data, size_t size) {  // Attribute with the given size per wedge.
    const auto value = [&](int w) { return static_cast<char*>(data) + w * size; };
    const auto is_unique = [&](CArrayView<int> wedges) {
      return ranges::all_of(wedges, [&](int w) { return !std::memcmp(value(w), value(wedges[0]), size); });
    };
    if (is_unique(old_wedges1) && is_unique(old_wedges2))
      for (const int w : new_wedges) std::memcpy(value(w), value(wv), size);
  };
  if (_ply._normals.num()) adjust_attribute(_ply._normals.data(), sizeof(Vector));
  if (_ply._colors.num()) adjust_attribute(_ply._colors.data(), sizeof(Pixel));
  if (_ply._uvs.num()) adjust_attribute(_ply._uvs.data(), sizeof(Uv));
  for (PlyMesh::Key& key : _ply._wedge_keys) adjust_attribute(key.values.data(), max(key.dim, 1) * sizeof(float));
  // Remove the two faces, joining the half-edges across their other two edges.
  const int o1 = _opp[k1], o2 = _opp[k2], p1 = _opp[m1], p2 = _opp[m2];
  _face_removed[face(k)] = _face_removed[face(m)] = true;
  link(o1, o2);
  link(p1, p2);
  _vertex_corner[v] = o2;
  _vertex_corner[vs1] = o1;
  _vertex_corner[vs2] = p1;
  _vertex_corner[v2] = -1;
}

int PlyEditor::unshare_wedge(int k) {
  const int w = _ply.append_wedge_copy(_ply._face_vertices[k], vertex(k));
  _ply._face_vertices[k] = w;
  return w;
}

PlyMesh PlyEditor::finish() {
  if (_ply._edge_vertices.num()) {
    const Array<bool> remove = transformed(_ply._edge_vertices, [&](const Vec2<int>& edge) {
      const int v0 = _ply._wedge_vertex[edge[0]], v1 = _ply._wedge_vertex[edge[1]];
      if (is_removed_vertex(v0) || is_removed_vertex(v1)) return true;
      return !contains(neighbors(v0), v1);
    });
    _ply.remove_edges(remove);
  }
  _ply.remove_faces(_face_removed);
  _ply.remove_vertices(transformed(_vertex_corner, [](int k) { return k < 0; }));
  return std::move(_ply);
}

}  // namespace hh
