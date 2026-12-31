// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/MeshToPm/WorkMesh.h"

#include "libHh/LineWriter.h"
#include "libHh/Parallel.h"
#include "libHh/RangeOp.h"
#include "libHh/StringOp.h"

namespace hh {

int WorkMesh::num_live_faces() const {
  int n = 0;
  for_int(f, _faces.num()) n += face_alive(f);
  return n;
}

int WorkMesh::num_live_vertices() const {
  int n = 0;
  for_int(v, _vertices.num()) n += vertex_alive(v);
  return n;
}

Bbox<float, 3> WorkMesh::bbox() const {
  Bbox<float, 3> bbox;
  for_int(v, _vertices.num()) if (vertex_alive(v)) bbox.union_with(_vertices[v].attrib.point);
  return bbox;
}

int WorkMesh::degree(int v) const {
  return narrow_cast<int>(ranges::distance(ccw_faces(v, _someface[v]))) + is_boundary_vertex(v);
}

int WorkMesh::face_across(int f, int a, int b) const {
  if (f < 0) return -1;
  for_int(j, 3) {
    const int v = vertex(f, j);
    if (v != a && v != b) {
      const int fn = opp_face(f, j);
      return fn < 0 ? -1 : fn;
    }
  }
  assertnever("");
}

bool WorkMesh::vertex_has_multiple_wedges(int v) const {
  const int w0 = get_wvf(v, _someface[v]);
  return ranges::any_of(ccw_corners(v, _someface[v]), [&](MCorner c) { return corner_wedge(c) != w0; });
}

WorkMesh::WorkMesh(AWMesh&& awmesh, const PMeshInfo& pminfo) : AWMesh(std::move(awmesh)) {
  assertx(_opp.num() == 3 * _faces.num());
  WMesh::ok();
  if (k_debug) AWMesh::ok();
  const int nv = _vertices.num(), nf = _faces.num();
  if (!nf) assertnever("The mesh has no faces");
  assertx(nf <= std::numeric_limits<int>::max() / 3);  // So that any corner index 3 * f + j fits in an int.
  _vertex_original_label.init(nv);
  for_int(v, nv) _vertex_original_label[v] = v;
  _face_original_label.init(nf);
  for_int(f, nf) _face_original_label[f] = f;
  _vflags.init(nv, uchar{0});
  _has_rgb = pminfo._has_rgb;
  _has_uv = pminfo._has_uv;
  build_vertex_adjacency();
  // Normalize the normals of the wedges, as the reading paths do.  A zero normal would make every collapse of its
  // wedge illegal (see evaluate_ecol()).
  Array<bool> used(_wedges.num(), false);
  for_int(f, nf) for (const int w : _faces[f].wedges) used[w] = true;
  for_int(w, _wedges.num()) {
    if (used[w] && !_wedges[w].attrib.normal.normalize()) assertnever("WorkMesh: a wedge has a zero normal");
  }
  if (k_debug) ok();
}

void WorkMesh::build_vertex_adjacency() {
  WorkMesh& mesh = *this;
  const int nv = mesh._vertices.num(), nf = mesh._faces.num();
  assertx(mesh._opp.num() == 3 * nf && mesh._vflags.num() == nv);
  // For each vertex, the number of its faces and the first of them.
  Array<int> nfaces_of_vertex(nv, 0);
  mesh._someface.init(nv, -1);
  for_int(f, nf) for_int(j, 3) {
    const int v = mesh.vertex(f, j);
    if (!nfaces_of_vertex[v]++) mesh._someface[v] = f;
  }
  int num_unreferenced = 0;
  for_int(v, nv) {
    if (mesh._someface[v] < 0) {
      mesh._vflags[v] |= WorkMesh::k_vflag_removed;
      num_unreferenced++;
    }
  }
  if (num_unreferenced) {
    Warning("Ignoring vertices referenced by no face");
    showdf("(%d unreferenced vertices)\n", num_unreferenced);
  }
  // The boundary flags, which WorkMesh::ccw_faces() and ccw_vertices() require.
  parallel_for(range(nv), [&](const int v) {
    if (mesh._someface[v] >= 0 && mesh.AWMesh::is_boundary(v, mesh._someface[v]))
      mesh._vflags[v] |= WorkMesh::k_vflag_boundary;
  });
  // Verify that the faces of each vertex form a single fan.
  Array<bool> not_nice(nv, false);
  parallel_for(range(nv), [&](const int v) {
    if (mesh._someface[v] < 0) return;
    const int nfaces = narrow_cast<int>(ranges::distance(mesh.ccw_faces(v, mesh._someface[v])));
    not_nice[v] = nfaces != nfaces_of_vertex[v];
  });
  constexpr int k_max_reports = 5;
  int num_not_nice = 0;
  for_int(v, nv) {
    if (!not_nice[v]) continue;
    if (num_not_nice++ < k_max_reports)
      showdf("Vertex %d (0-based): its %d faces do not form a single fan\n", mesh._vertex_original_label[v],
             nfaces_of_vertex[v]);
  }
  if (num_not_nice)
    assertnever(
        sform("The mesh has %d vertices that are not nice ('Filtermesh -fixvertices' can repair this)", num_not_nice));
}

namespace {

void write_wedge_attributes(LineWriter& w, const WorkMesh& mesh, int wedge) {
  const PmWedgeAttrib& wa = mesh._wedges[wedge].attrib;
  w << "wid=" << (wedge + 1) << " normal=(" << wa.normal[0] << ' ' << wa.normal[1] << ' ' << wa.normal[2] << ')';
  if (mesh._has_rgb) w << " rgb=(" << wa.rgb[0] << ' ' << wa.rgb[1] << ' ' << wa.rgb[2] << ')';
  if (mesh._has_uv) w << " uv=(" << wa.uv[0] << ' ' << wa.uv[1] << ')';
}

}  // namespace

void WorkMesh::write(std::ostream& os) const {
  const WorkMesh& mesh = *this;
  const auto vertex_id = [&](int v) { return mesh._vertex_original_label[v] + 1; };  // The ids are 1-based.
  const auto face_id = [&](int f) { return mesh._face_original_label[f] + 1; };
  LineWriter w;
  for_int(v, mesh._vertices.num()) {
    if (!mesh.vertex_alive(v)) continue;
    const Point& p = mesh._vertices[v].attrib.point;
    w << "Vertex " << vertex_id(v) << ' ';
    for_int(c, 3) w << ' ' << p[c];
    const bool unique_wedge = !mesh.vertex_has_multiple_wedges(v);
    const bool global = mesh._vflags[v] & WorkMesh::k_vflag_global;
    if (unique_wedge || global) {
      w << " {";
      if (unique_wedge) write_wedge_attributes(w, mesh, mesh.get_wvf(v, mesh._someface[v]));
      if (global) w << (unique_wedge ? " global" : "global");
      w << '}';
    }
    w.write_line(os);
  }
  for_int(f, mesh._faces.num()) {
    if (!mesh.face_alive(f)) continue;
    w << "Face " << face_id(f) << ' ';
    for_int(j, 3) w << ' ' << vertex_id(mesh.vertex(f, j));
    const string& material = mesh._materials.get(mesh._faces[f].attrib.matid);
    if (material != "") w << " {" << material << '}';
    w.write_line(os);
  }
  for_int(v, mesh._vertices.num()) {
    if (!mesh.vertex_alive(v) || !mesh.vertex_has_multiple_wedges(v)) continue;
    for (const int f : mesh.ccw_faces(v, mesh._someface[v])) {
      w << "Corner " << vertex_id(v) << ' ' << face_id(f) << " {";
      write_wedge_attributes(w, mesh, mesh.get_wvf(v, f));
      w << '}';
      w.write_line(os);
    }
  }
  assertx(os.flush());
}

void WorkMesh::write_ply(std::ostream& os) const { compact_awmesh().write_ply(os, full_mesh_info()); }

GMesh WorkMesh::extract_gmesh() const { return compact_awmesh().extract_gmesh(full_mesh_info()); }

AWMesh WorkMesh::compact_awmesh() const {
  const WorkMesh& mesh = *this;
  AWMesh awmesh;
  awmesh._materials = mesh._materials;
  Array<int> live_vertices;
  for_int(v, mesh._vertices.num()) if (mesh.vertex_alive(v)) live_vertices.push(v);
  sort(live_vertices,
       [&](int v1, int v2) { return mesh._vertex_original_label[v1] < mesh._vertex_original_label[v2]; });
  const int nv = live_vertices.num();
  Array<int> new_vertex(mesh._vertices.num(), -1);
  awmesh._vertices.init(nv);
  for_int(i, nv) {
    new_vertex[live_vertices[i]] = i;
    awmesh._vertices[i] = mesh._vertices[live_vertices[i]];
  }
  Array<int> new_wedge(mesh._wedges.num(), -1);
  awmesh._wedges.init(nv);
  for_int(i, nv) {
    const int v = live_vertices[i];
    bool first = true;
    for (const int f : mesh.ccw_faces(v, mesh._someface[v])) {
      const int w = mesh.get_wvf(v, f);
      if (new_wedge[w] >= 0) continue;
      new_wedge[w] = first ? i : awmesh._wedges.add(1);
      first = false;
      awmesh._wedges[new_wedge[w]] = PmWedge{i, mesh._wedges[w].attrib};
    }
  }
  Array<int> new_face(mesh._faces.num(), -1);
  for_int(f, mesh._faces.num()) {
    if (!mesh.face_alive(f)) continue;
    new_face[f] = awmesh._faces.add(1);
    PmFace& face = awmesh._faces.last();
    for_int(j, 3) face.wedges[j] = new_wedge[mesh._faces[f].wedges[j]];
    face.attrib = mesh._faces[f].attrib;
  }
  awmesh._opp.init(3 * awmesh._faces.num(), k_undefined);
  for_int(f, mesh._faces.num()) {
    if (new_face[f] < 0) continue;
    for_int(j, 3) {
      const int c = mesh._opp[3 * f + j];
      if (c < 0) continue;
      const auto [fn, jn] = MCorner::from_index(c);
      awmesh._opp[3 * new_face[f] + j] = 3 * new_face[fn] + jn;
    }
  }
  return awmesh;
}

PMeshInfo WorkMesh::full_mesh_info() const {
  const WorkMesh& mesh = *this;
  PMeshInfo pminfo;
  pminfo._read_version = 2;
  pminfo._has_rgb = mesh._has_rgb;
  pminfo._has_uv = mesh._has_uv;
  pminfo._full_nvertices = mesh.num_live_vertices();
  pminfo._full_nfaces = mesh.num_live_faces();
  Array<bool> used(mesh._wedges.num(), false);
  for_int(f, mesh._faces.num()) if (mesh.face_alive(f)) for (const int w : mesh._faces[f].wedges) used[w] = true;
  pminfo._full_nwedges = sum<int>(used);
  pminfo._full_bbox = mesh.bbox();
  return pminfo;
}

void WorkMesh::ok() const {
  const int nv = _vertices.num(), nf = _faces.num();
  assertx(_opp.num() == 3 * nf && _someface.num() == nv && _vflags.num() == nv);
  assertx(_vertex_original_label.num() == nv && _face_original_label.num() == nf);
  for_int(f, nf) {
    if (!face_alive(f)) continue;
    assertx(_materials.ok(_faces[f].attrib.matid));
    for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      assertx(_wedges.ok(w) && vertex_alive(_wedges[w].vertex));
      const int c = 3 * f + j;
      if (_opp[c] == k_undefined) continue;
      assertx(_opp.ok(_opp[c]) && _opp[_opp[c]] == c);
      const auto [fn, jn] = MCorner::from_index(_opp[c]);
      assertx(face_alive(fn));
      assertx(vertex(fn, mod3(jn + 1)) == vertex(f, mod3(j + 2)) &&
              vertex(fn, mod3(jn + 2)) == vertex(f, mod3(j + 1)));
    }
  }
  for_int(v, nv) {
    if (!vertex_alive(v)) continue;
    const int f = _someface[v];
    assertx(_faces.ok(f) && face_alive(f));
    assertx(vertex(f, 0) == v || vertex(f, 1) == v || vertex(f, 2) == v);
  }
}

}  // namespace hh
