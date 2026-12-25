// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/PMesh.h"

#include "libHh/Array.h"
#include "libHh/BinaryIO.h"  // read_binary_std() and write_binary_std()
#include "libHh/GMesh.h"     // in extract_gmesh()
#include "libHh/LineWriter.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/RangeOp.h"  // fill()
#include "libHh/Set.h"
#include "libHh/Vector4.h"

namespace hh {

constexpr int k_undefined = AWMesh::k_undefined;

// *** Performance

// Analysis of memory requirement:
//
//  PmVertex:   3*4     *1v/v   == 12 bytes/vertex
//  PmWedge:    9*4     *1w/v   == 36 bytes/vertex (** Assume: 1 wedge/vertex)
//  PmFace:     4*4     *2f/v   == 32 bytes/vertex
//  PmFaceN:    3*4     *2f/v   == 24 bytes/vertex
//
//  WMesh:      80 bytes/vertex
//
//  AWMesh:     104 bytes/vertex
//
//  PmSVertex:  11*4    *1v/v   == 44 bytes/vertex
//  PmSFace:    4*4     *2f/v   == 32 bytes/vertex
//
//  SMesh:      76 bytes/vertex
//
//  Vsplit:     12+2*12+16+2*4 (+4 padding) == 64, +1*32 for ar_wad  *1vsp/v == 96+ bytes/vertex
//   (+ the overhead of allocating ar_wad)
//
//   if compacted: 8+2*12+1*32 + fl_matid's + extra wads == 64+ bytes/vertex
//
//  PMesh:      96+ bytes/vertex
//
// Optimize:
// - if redoing it all again, would require ii == 2 always, and remove the vad_small field.
// - place all ar_wad in a separate array.  let PMeshIter keep pointer into it.
// - do the same for fl_matid and fr_matid
//
// Using shorts for flclw and all indices, separate matid array, and no
//  vad_small, we get 38n + 58m bytes for PMesh  (versus 56n + 92m bytes when the structs lacked rgb and residuals)

// So practically speaking (1999-05-21):
//  D3D mesh : 44n bytes
//  PM  mesh : 40n + 60m bytes

// *** Misc

namespace {

inline void attrib_ok(PmWedgeAttrib& a) {
  const float len2 = mag2(a.normal);
  // Normal could be all-zero from MeshSimplify,
  //  either because it was zero in original model,
  //  or (less likely) if it became zero in simplification.
  // ABOVE IS NO LONGER TRUE:
  //  Now, MeshSimplify is such that normals are always non-zero.
  // First had the thresh at 1e-4f but numerical imprecision creeped in for large models like the banklamp.
  // const float thresh = 1e-4f;
  const float thresh = 1e-2f;
  if (!assertw(abs(len2) > 1e-6f)) return;
  assertx(abs(len2 - 1.f) < thresh);
}

inline int face_prediction(int fa, int fb, int ii) {
  ASSERTX(fa >= 0 || fb >= 0);
  return ii == 0 ? (fb >= 0 ? fb : fa) : (fa >= 0 ? fa : fb);
}

}  // namespace

// *** Attrib

void interp(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttrib& a2, float frac1) {
  a.point = interp(a1.point, a2.point, frac1);
}

void interp(PmWedgeAttrib& a, const PmWedgeAttrib& a1, const PmWedgeAttrib& a2, float frac1) {
  a.normal = ok_normalized(interp(a1.normal, a2.normal, frac1));
  a.rgb = interp(a1.rgb, a2.rgb, frac1);
  a.uv = interp(a1.uv, a2.uv, frac1);
}

void interp(PmSVertexAttrib& a, const PmSVertexAttrib& a1, const PmSVertexAttrib& a2, float frac1) {
  interp(a.v, a1.v, a2.v, frac1);
  interp(a.w, a1.w, a2.w, frac1);
}

void add(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttribD& ad) { a.point = a1.point + ad.dpoint; }

void sub(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttribD& ad) { a.point = a1.point - ad.dpoint; }

void diff(PmVertexAttribD& ad, const PmVertexAttrib& a1, const PmVertexAttrib& a2) { ad.dpoint = a1.point - a2.point; }

void add(PmWedgeAttrib& a, const PmWedgeAttrib& a1, const PmWedgeAttribD& ad) {
  a.normal = a1.normal + ad.dnormal;
  a.rgb = a1.rgb + ad.drgb;
  a.uv = a1.uv + ad.duv;
}

void add_zero(PmWedgeAttrib& a, const PmWedgeAttribD& ad) {
  a.normal = ad.dnormal;
  a.rgb = ad.drgb;
  a.uv = ad.duv;
}

void sub_noreflect(PmWedgeAttrib& a, const PmWedgeAttrib& abase, const PmWedgeAttribD& ad) {
  a.normal = abase.normal - ad.dnormal;
  a.rgb = abase.rgb - ad.drgb;
  a.uv = abase.uv - ad.duv;
}

void sub_reflect(PmWedgeAttrib& a, const PmWedgeAttrib& abase, const PmWedgeAttribD& ad) {
  // Note: may have abase == a -> not really const.
  const Vector& n = abase.normal;
  const Vector& d = ad.dnormal;
  // dr == -d + 2 * dot(d, n) * n
  // an = n + dr.
  a.normal = -d + (2.f * dot(d, n) + 1.f) * n;
  a.rgb = abase.rgb - ad.drgb;
  a.uv = abase.uv - ad.duv;
}

void diff(PmWedgeAttribD& ad, const PmWedgeAttrib& a1, const PmWedgeAttrib& a2) {
  ad.dnormal = a1.normal - a2.normal;
  float a1rgb0 = a1.rgb[0], a1rgb1 = a1.rgb[1], a1rgb2 = a1.rgb[2];
  float a2rgb0 = a2.rgb[0], a2rgb1 = a2.rgb[1], a2rgb2 = a2.rgb[2];
  // Handle BIGFLOAT for use in Filterprog.
  if (a1rgb0 == BIGFLOAT) a1rgb0 = 0.f;
  if (a1rgb1 == BIGFLOAT) a1rgb1 = 0.f;
  if (a1rgb2 == BIGFLOAT) a1rgb2 = 0.f;
  if (a2rgb0 == BIGFLOAT) a2rgb0 = 0.f;
  if (a2rgb1 == BIGFLOAT) a2rgb1 = 0.f;
  if (a2rgb2 == BIGFLOAT) a2rgb2 = 0.f;
  ad.drgb[0] = a1rgb0 - a2rgb0;
  ad.drgb[1] = a1rgb1 - a2rgb1;
  ad.drgb[2] = a1rgb2 - a2rgb2;
  float a1uv0 = a1.uv[0], a1uv1 = a1.uv[1];
  float a2uv0 = a2.uv[0], a2uv1 = a2.uv[1];
  if (a1uv0 == BIGFLOAT) a1uv0 = 0.f;
  if (a1uv1 == BIGFLOAT) a1uv1 = 0.f;
  if (a2uv0 == BIGFLOAT) a2uv0 = 0.f;
  if (a2uv1 == BIGFLOAT) a2uv1 = 0.f;
  ad.duv[0] = a1uv0 - a2uv0;
  ad.duv[1] = a1uv1 - a2uv1;
}

std::partial_ordering compare(const PmVertexAttrib& a1, const PmVertexAttrib& a2) {
  return compare(a1.point, a2.point);
}

std::weak_ordering compare(const PmVertexAttrib& a1, const PmVertexAttrib& a2, float tol) {
  return compare(a1.point, a2.point, tol);
}

std::partial_ordering compare(const PmWedgeAttrib& a1, const PmWedgeAttrib& a2) {
  if (auto c = compare(a1.normal, a2.normal); c != 0) return c;
  if (auto c = compare(a1.rgb, a2.rgb); c != 0) return c;
  return compare(a1.uv, a2.uv);
}

std::weak_ordering compare(const PmWedgeAttrib& a1, const PmWedgeAttrib& a2, float tol) {
  if (auto c = compare(a1.normal, a2.normal, tol); c != 0) return c;
  if (auto c = compare(a1.rgb, a2.rgb, tol); c != 0) return c;
  return compare(a1.uv, a2.uv, tol);
}

// *** WMesh

void WMesh::read(std::istream& is, const PMeshInfo& pminfo) {
  assertx(_vertices.empty());
  _materials.read(is);
  int nvertices, nwedges, nfaces;
  {
    string line;
    assertx(my_getline(is, line));
    const char* s = line.c_str();
    s = assertx(after_prefix(s, "nvertices=")), nvertices = int_from_chars(s);
    s = assertx(after_prefix(s, " nwedges=")), nwedges = int_from_chars(s);
    s = assertx(after_prefix(s, " nfaces=")), nfaces = int_from_chars(s);
    assert_no_more_chars(s, line);
  }
  _vertices.init(nvertices);
  _wedges.init(nwedges);
  _faces.init(nfaces);
  for_int(v, nvertices) assertx(read_binary_std(is, _vertices[v].attrib.point));
  // PM base_mesh has property that _wedges[w].vertex == w for w < _vertices.num().
  // This could be exploited. optimize.
  const int nrgb = pminfo._read_version < 2 ? 2 : pminfo._has_rgb * 3 + pminfo._has_uv * 2;
  Array<float> buf(3 + nrgb);
  for_int(w, nwedges) {
    assertx(read_binary_std(is, ArView(_wedges[w].vertex)));
    assertx(_vertices.ok(_wedges[w].vertex));
    assertx(read_binary_std(is, buf));
    Vector& nor = _wedges[w].attrib.normal;
    A3dColor& rgb = _wedges[w].attrib.rgb;
    Uv& uv = _wedges[w].attrib.uv;
    const float* p = buf.data();
    for_int(c, 3) nor[c] = *p++;
    if (pminfo._has_rgb) {
      for_int(c, 3) rgb[c] = *p++;
    } else {
      fill(rgb, 0.f);
    }
    if (pminfo._has_uv) {
      for_int(c, 2) uv[c] = *p++;
    } else {
      fill(uv, 0.f);
      if (pminfo._read_version < 2) p += 2;
    }
    ASSERTX(p == buf.end());
  }
  for_int(f, nfaces) {
    assertx(read_binary_std(is, _faces[f].wedges));
    for_int(j, 3) assertx(_wedges.ok(_faces[f].wedges[j]));
    ushort lmatid;
    assertx(read_binary_std(is, ArView(lmatid)));
    int& matid = _faces[f].attrib.matid;
    matid = lmatid;
    assertx(_materials.ok(matid));
  }
}

void WMesh::write(std::ostream& os, const PMeshInfo& pminfo) const {
  _materials.write(os);
  os << "nvertices=" << _vertices.num() << " nwedges=" << _wedges.num() << " nfaces=" << _faces.num() << '\n';
  for_int(v, _vertices.num()) write_binary_std(os, _vertices[v].attrib.point);
  for_int(w, _wedges.num()) {
    write_binary_std(os, V(_wedges[w].vertex));
    if (1) write_binary_std(os, _wedges[w].attrib.normal);
    if (pminfo._has_rgb) write_binary_std(os, _wedges[w].attrib.rgb);
    if (pminfo._has_uv) write_binary_std(os, _wedges[w].attrib.uv);
  }
  for_int(f, _faces.num()) {
    write_binary_std(os, _faces[f].wedges);
    const int matid = _faces[f].attrib.matid & ~AWMesh::k_Face_visited_mask;
    const ushort lmatid = narrow_cast<ushort>(matid);
    write_binary_std(os, V(lmatid));
  }
  assertx(os);
}

namespace {

inline Pixel pack_color(const A3dColor& col) { return Vector4(col[0], col[1], col[2], 1.f).pixel(); }

}  // namespace

void WMesh::write_ply(std::ostream& os, const PMeshInfo& pminfo) const {
  // Each PLY vertex is a wedge; the trailing element "wedge_vertex" identifies its vertex unless that is the identity.
  PlyMesh ply;
  const int nw = _wedges.num();
  ply._points.init(nw);
  ply._normals.init(nw);
  if (pminfo._has_rgb) ply._colors.init(nw);
  if (pminfo._has_uv) ply._uvs.init(nw);
  bool identity = nw == _vertices.num();
  for_int(w, nw) {
    const int v = _wedges[w].vertex;
    identity = identity && v == w;
    ply._points[w] = _vertices[v].attrib.point;
    ply._normals[w] = _wedges[w].attrib.normal;
    if (pminfo._has_rgb) ply._colors[w] = pack_color(_wedges[w].attrib.rgb);
    if (pminfo._has_uv) ply._uvs[w] = _wedges[w].attrib.uv;
  }
  if (!identity) ply._wedge_vertex = transformed(_wedges, [](const PmWedge& wedge) { return wedge.vertex; });
  ply._face_vertices.reserve(_faces.num() * 3);
  ply._face_start.init(1, 0);
  bool all_matid0 = true;
  for (const PmFace& face : _faces) {
    for (const int w : face.wedges) ply._face_vertices.push(w);
    ply._face_start.push(ply._face_vertices.num());
    all_matid0 = all_matid0 && (face.attrib.matid & ~AWMesh::k_Face_visited_mask) == 0;
  }
  if (!all_matid0) {
    ply._face_matids =
        transformed(_faces, [](const PmFace& face) { return face.attrib.matid & ~AWMesh::k_Face_visited_mask; });
  }
  for_int(matid, _materials.num()) ply._materials.push(_materials.get(matid));
  ply.add_comment_lines(diagnostics_transcript());
  hh::write_ply(os, ply);
}

GMesh WMesh::extract_gmesh(const PMeshInfo& pminfo) const {
  GMesh gmesh;
  const int k_no_ref = -1, k_multiple_refs = -2;
  Array<int> wedgeref(_vertices.num(), k_no_ref);
  for_int(w, _wedges.num()) {
    const int v = _wedges[w].vertex;
    wedgeref[v] = wedgeref[v] == k_no_ref ? w : k_multiple_refs;
  }
  string str;
  for_int(v, _vertices.num()) {
    Vertex gv = gmesh.create_vertex();
    ASSERTX(gmesh.vertex_id(gv) == v + 1);
    gmesh.set_point(gv, _vertices[v].attrib.point);
    const int wr = wedgeref[v];
    assertx(wr != k_no_ref);
    if (wr != k_multiple_refs) {
      gmesh.update_string(gv, "wid", csform(str, "%d", wr + 1));
      const Vector& nor = _wedges[wr].attrib.normal;
      gmesh.update_string(gv, "normal", csform_vec(str, nor));
      const A3dColor& rgb = _wedges[wr].attrib.rgb;
      if (pminfo._has_rgb) gmesh.update_string(gv, "rgb", csform_vec(str, rgb));
      const Uv& uv = _wedges[wr].attrib.uv;
      if (pminfo._has_uv) gmesh.update_string(gv, "uv", csform_vec(str, uv));
    }
  }
  Array<Vertex> gva;
  for_int(f, _faces.num()) {
    gva.init(0);
    for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      const int v = _wedges[w].vertex;
      gva.push(gmesh.id_vertex(v + 1));
    }
    Face gf = gmesh.create_face(gva);
    const int matid = _faces[f].attrib.matid & ~AWMesh::k_Face_visited_mask;
    gmesh.set_string(gf, _materials.get(matid).c_str());
    for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      const int v = _wedges[w].vertex;
      if (wedgeref[v] != k_multiple_refs) continue;
      Corner gc = gmesh.corner(gva[j], gf);
      gmesh.update_string(gc, "wid", csform(str, "%d", w + 1));
      const Vector& nor = _wedges[w].attrib.normal;
      gmesh.update_string(gc, "normal", csform_vec(str, nor));
      const A3dColor& rgb = _wedges[w].attrib.rgb;
      if (pminfo._has_rgb) gmesh.update_string(gc, "rgb", csform_vec(str, rgb));
      const Uv& uv = _wedges[w].attrib.uv;
      if (pminfo._has_uv) gmesh.update_string(gc, "uv", csform_vec(str, uv));
    }
  }
  return gmesh;
}

void WMesh::ok() const {
  for_int(w, _wedges.num()) {
    const int v = _wedges[w].vertex;
    assertx(_vertices.ok(v));
  }
  for_int(f, _faces.num()) {
    Set<int> setw;
    for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      assertx(_wedges.ok(w));
      assertx(setw.add(w));
    }
    const int matid = _faces[f].attrib.matid & ~AWMesh::k_Face_visited_mask;
    assertx(_materials.ok(matid));
  }
}

Array<int> WMesh::WMesh::gather_someface() const {
  Array<int> someface(_vertices.num());
  for_int(f, _faces.num()) for (const int v : face_vertices(f)) someface[v] = f;
  return someface;
}

// *** Vsplit

void Vsplit::read(std::istream& is, const PMeshInfo& pminfo) {
  assertx(read_binary_std(is, ArView(flclw)));
  assertx(read_binary_std(is, ArView(vlr_offset1)));
  assertx(read_binary_std(is, ArView(code)));
  if (code & (FLN_MASK | FRN_MASK)) {
    assertx(read_binary_std(is, ArView(fl_matid)));
    assertx(read_binary_std(is, ArView(fr_matid)));
  } else {
    fl_matid = 0;
    fr_matid = 0;
  }
  const int max_nwa = 6;
  const int max_buf_size = 6 + max_nwa * (3 + 3 + 2) + 2;
  const int nwa = expected_wad_num(pminfo);
  ASSERTX(nwa <= max_nwa);
  const int nrgb = pminfo._has_rgb * 3 + pminfo._has_uv * 2;
  const int wadlength = 3 + nrgb;
  Vec<float, max_buf_size> buf;
  const int bufn = 6 + nwa * wadlength + 2 * pminfo._has_resid;
  assertx(bufn <= buf.num());
  assertx(read_binary_std(is, buf.head(bufn)));
  Vector& v_large = vad_large.dpoint;
  for_int(c, 3) v_large[c] = buf[0 + c];
  Vector& v_small = vad_small.dpoint;
  for_int(c, 3) v_small[c] = buf[3 + c];
  ar_wad.init(nwa);
  for_int(i, nwa) {
    const int bufw = 6 + i * wadlength;
    Vector& nor = ar_wad[i].dnormal;
    A3dColor& rgb = ar_wad[i].drgb;
    Uv& uv = ar_wad[i].duv;
    const float* p = &buf[bufw];
    for_int(c, 3) nor[c] = *p++;
    if (pminfo._has_rgb) {
      for_int(c, 3) rgb[c] = *p++;
    } else {
      fill(rgb, 0.f);
    }
    if (pminfo._has_uv) {
      for_int(c, 2) uv[c] = *p++;
    } else {
      fill(uv, 0.f);
    }
  }
  if (pminfo._has_resid) {
    const float* p = &buf[6 + nwa * wadlength + 0];
    resid_uni = *p++;
    resid_dir = *p++;
  } else {
    resid_uni = 0.f;
    resid_dir = 0.f;
  }
}

void Vsplit::write(std::ostream& os, const PMeshInfo& pminfo) const {
  write_binary_std(os, V(flclw));
  write_binary_std(os, V(vlr_offset1));
  write_binary_std(os, V(code));
  if (code & (FLN_MASK | FRN_MASK)) {
    write_binary_std(os, V(fl_matid));
    write_binary_std(os, V(fr_matid));
  }
  write_binary_std(os, vad_large.dpoint);
  write_binary_std(os, vad_small.dpoint);
  for (const PmWedgeAttribD& wad : ar_wad) {
    if (1) write_binary_std(os, wad.dnormal);
    if (pminfo._has_rgb) write_binary_std(os, wad.drgb);
    if (pminfo._has_uv) write_binary_std(os, wad.duv);
  }
  if (pminfo._has_resid) {
    write_binary_std(os, V(resid_uni));
    write_binary_std(os, V(resid_dir));
  }
}

void Vsplit::ok() const {
  // assertx(ar_wad.num() == expected_wad_num(now_missing_pminfo));
}

int Vsplit::expected_wad_num(const PMeshInfo& pminfo) const {
  if (pminfo._has_wad2) return 2;
  // Optimize: construct a static const lookup table on (S_MASK | T_MASK).
  int nwa = 0;
  if (1) {
    const bool nt = !(code & T_LSAME);
    const bool ns = !(code & S_LSAME);
    nwa += nt && ns ? 2 : 1;
  }
  if (vlr_offset1 > 1) {
    const bool nt = !(code & T_RSAME);
    const bool ns = !(code & S_RSAME);
    if (nt && ns) {
      if (!(code & T_CSAME)) nwa++;
      if (!(code & S_CSAME)) nwa++;
    } else {
      const int ii = (code & II_MASK) >> II_SHIFT;
      switch (ii) {
        case 2:
          if (!(code & T_CSAME)) nwa++;
          break;
        case 0:
          if (!(code & S_CSAME)) nwa++;
          break;
        case 1:
          if (!(code & T_CSAME) || !(code & S_CSAME)) nwa++;
          break;
        default: assertnever("");
      }
    }
  }
  if (code & L_NEW) nwa++;
  if (code & R_NEW) nwa++;
  return nwa;
}

// *** AWMesh

int AWMesh::most_clw_face(int v, int f) const {
  int ff = f, lastf;
  do {
    lastf = ff;
    ff = _fnei[ff].faces[mod3(get_jvf(v, ff) + 2)];
  } while (ff != k_undefined && ff != f);
  return (ff == k_undefined) ? lastf : k_undefined;
}

int AWMesh::most_ccw_face(int v, int f) const {
  int ff = f, lastf;
  do {
    lastf = ff;
    ff = _fnei[ff].faces[mod3(get_jvf(v, ff) + 1)];
  } while (ff != k_undefined && ff != f);
  return (ff == k_undefined) ? lastf : k_undefined;
}

bool AWMesh::is_boundary(int v, int f) const { return most_ccw_face(v, f) != k_undefined; }

void AWMesh::read(std::istream& is, const PMeshInfo& pminfo) {
  WMesh::read(is, pminfo);
  build_face_adjacency();
}

void AWMesh::write(std::ostream& os, const PMeshInfo& pminfo) const { WMesh::write(os, pminfo); }

void AWMesh::apply_vsplit(const Vsplit& vspl, const PMeshInfo& pminfo, Ancestry* ancestry) {
  // SHOW("**vsplit");
  // Sanity checks
  ASSERTX(_faces.ok(vspl.flclw));
  const bool isl = true;
  const bool isr = vspl.vlr_offset1 > 1;
  // Allocate space for new faces now, since ar_pwedges points into _faces array.
  _faces.add(isr ? 2 : 1), _fnei.add(isr ? 2 : 1);  // Here, !remember _fnei.
  // Get vertices, faces, and wedges in neighborhood.
  int vs;
  const unsigned code = vspl.code;
  const int ii = (code & Vsplit::II_MASK) >> Vsplit::II_SHIFT;
  const int vs_index = (code & Vsplit::VSINDEX_MASK) >> Vsplit::VSINDEX_SHIFT;
  int flccw, flclw;                // Either (not both) may be k_undefined.
  int frccw, frclw;                // Either (or both) may be k_undefined.
  int wlccw, wlclw, wrccw, wrclw;  // Equals k_undefined if faces do not exist.
  int jlccw, jlclw, jrccw, jrclw;  // Only defined if faces exist.
  dummy_init(jlccw, jlclw, jrccw, jrclw);
  if (k_debug) jlccw = jlclw = jrccw = jrclw = std::numeric_limits<int>::max();
  InlinedArray<int*, 10> ar_pwedges;
  if (vspl.vlr_offset1 == 0) {
    // Extremely rare case when flclw does not exist.
    flclw = k_undefined;
    wlclw = k_undefined;
    flccw = vspl.flclw;
    jlccw = vs_index;
    wlccw = _faces[flccw].wedges[jlccw];
    vs = _wedges[wlccw].vertex;
    frccw = k_undefined;
    frclw = k_undefined;
    wrccw = k_undefined;
    wrclw = k_undefined;
  } else {
    flclw = vspl.flclw;
    jlclw = vs_index;
    int* pwlclw = &_faces[flclw].wedges[jlclw];
    wlclw = *pwlclw;
    vs = _wedges[wlclw].vertex;
    flccw = _fnei[flclw].faces[mod3(jlclw + 1)];
    if (flccw == k_undefined) {
      wlccw = k_undefined;
    } else {
      jlccw = get_jvf(vs, flccw);
      wlccw = _faces[flccw].wedges[jlccw];
    }
    if (!isr) {
      frccw = k_undefined;
      frclw = k_undefined;
      wrccw = k_undefined;
      wrclw = k_undefined;
      ar_pwedges.push(pwlclw);
      // Rotate around and record all wedges CLW from wlclw.
      int j0 = jlclw;
      int f = flclw;
      for (;;) {
        f = _fnei[f].faces[mod3(j0 + 2)];
        if (f < 0) break;
        ASSERTX(f != flclw && f != flccw);
        j0 = get_jvf(vs, f);
        ar_pwedges.push(&_faces[f].wedges[j0]);
      }
    } else {
      ar_pwedges.init(vspl.vlr_offset1 - 1);
      ar_pwedges[0] = pwlclw;
      // Rotate around the first x - 1 faces.
      int j0 = jlclw;
      int f = flclw;
      for_int(count, vspl.vlr_offset1 - 2) {
        f = _fnei[f].faces[mod3(j0 + 2)];
        ASSERTX(f >= 0 && f != flclw && f != flccw);
        j0 = get_jvf(vs, f);
        ar_pwedges[count + 1] = &_faces[f].wedges[j0];
      }
      frccw = f;
      // On the last face, find adjacent faces.
      jrccw = j0;
      wrccw = _faces[frccw].wedges[jrccw];
      frclw = _fnei[frccw].faces[mod3(j0 + 2)];
      if (frclw == k_undefined) {
        wrclw = k_undefined;
      } else {
        jrclw = get_jvf(vs, frclw);
        wrclw = _faces[frclw].wedges[jrclw];
      }
    }
  }
  ASSERTX(flccw < 0 || jlccw == get_jvf(vs, flccw));
  ASSERTX(flclw < 0 || jlclw == get_jvf(vs, flclw));
  ASSERTX(frccw < 0 || jrccw == get_jvf(vs, frccw));
  ASSERTX(frclw < 0 || jrclw == get_jvf(vs, frclw));
  // Add a new vertex.
  const int vt = _vertices.add(1);
  // Check equivalence of wedges across (vs, vl) and (vs, vr).
#if defined(HH_DEBUG)
  {
    const bool thru_l = isl && (code & Vsplit::S_LSAME) && (code & Vsplit::T_LSAME);
    const bool thru_r = isr && (code & Vsplit::S_RSAME) && (code & Vsplit::T_RSAME);
    const bool both_f_l = isl && flccw >= 0 && flclw >= 0;
    const bool both_f_r = isr && frccw >= 0 && frclw >= 0;
    const bool all_same = both_f_l && both_f_r && wlccw == wlclw && wrccw == wrclw && wlccw == wrccw;
    if (both_f_l) assertx((wlccw == wlclw) == thru_l || (!thru_l && all_same && thru_r));
    if (both_f_r) assertx((wrccw == wrclw) == thru_r || (!thru_r && all_same && thru_l));
    // This indicates constraints between S_MASK, T_MASK, and
    //  equivalence of corners in M^i.
    // Could predict S_MASK from ii,
    //  but in practice Huffman coding of
    //   (II_MASK | S_MASK | T_MASK | L_MASK | R_MASK) symbol
    //  should take care of that.
    if (!isr) {
      assertx((code & Vsplit::S_RSAME) && (code & Vsplit::T_RSAME));
      assertx(!(code & Vsplit::S_CSAME) && !(code & Vsplit::T_CSAME));
    }
  }
#endif
  // Save current number of wedges if ancestry.
  int onumwedges;
  dummy_init(onumwedges);  // Defined if ancestry.
  if (k_debug) onumwedges = std::numeric_limits<int>::max();
  if (ancestry) onumwedges = _wedges.num();
  // First un-share wedges around vt (may be gap on top).  May modify wlclw and wrccw!
  int wnl = k_undefined, wnr = k_undefined;
  int iil = 0, iir = ar_pwedges.num() - 1;
  if (isl && wlclw == wlccw) {  // First go clw.
    if (1) {
      wnl = _wedges.add(1);
      _wedges[wnl].vertex = vt;
      _wedges[wnl].attrib = _wedges[wlccw].attrib;
    }
    wlclw = wnl;  // Has been changed.
    ASSERTX(*ar_pwedges[iil] == wlccw);
    for (;;) {
      *ar_pwedges[iil] = wnl;
      iil++;
      if (iil > iir) {
        wrccw = wnl;  // Has been changed.
        break;
      }
      if (*ar_pwedges[iil] != wlccw) break;
    }
  }
  if (isr && wrccw == wrclw) {  // Now go ccw from the other side.
    if (wrclw == wlccw && wnl >= 0) {
      wnr = wnl;
    } else {
      wnr = _wedges.add(1);
      _wedges[wnr].vertex = vt;
      _wedges[wnr].attrib = _wedges[wrclw].attrib;
    }
    wrccw = wnr;  // Has been changed.
    ASSERTX(*ar_pwedges[iir] == wrclw);
    for (;;) {
      *ar_pwedges[iir] = wnr;
      --iir;
      if (iir < iil) {
        if (iir < 0) wlclw = wnr;  // Has been changed.
        break;
      }
      if (*ar_pwedges[iir] != wrclw) break;
    }
  }
  // Add other new wedges and record wedge ancestries.
  int wvtfl, wvtfr;
  if (!isr) {
    wvtfr = k_undefined;
    switch (code & Vsplit::T_MASK) {
      case Vsplit::T_LSAME | Vsplit::T_RSAME: wvtfl = wlclw; break;
      case Vsplit::T_RSAME:
        wvtfl = _wedges.add(1);
        _wedges[wvtfl].vertex = vt;
        break;
      default: assertnever("");
    }
    ASSERTX(wvtfl >= 0);
  } else {
    switch (code & Vsplit::T_MASK) {
      case Vsplit::T_LSAME | Vsplit::T_RSAME | Vsplit::T_CSAME:
        wvtfl = wlclw;
        wvtfr = wrccw;
        ASSERTX(wvtfl == wvtfr);
        break;
      case Vsplit::T_LSAME | Vsplit::T_RSAME:
        wvtfl = wlclw;
        wvtfr = wrccw;
        ASSERTX(wvtfl != wvtfr);
        break;
      case Vsplit::T_LSAME | Vsplit::T_CSAME:
        wvtfl = wlclw;
        wvtfr = wvtfl;
        break;
      case Vsplit::T_RSAME | Vsplit::T_CSAME:
        wvtfl = wrccw;
        wvtfr = wvtfl;
        break;
      case Vsplit::T_LSAME:
        wvtfl = wlclw;
        wvtfr = _wedges.add(1);
        _wedges[wvtfr].vertex = vt;
        break;
      case Vsplit::T_RSAME:
        wvtfl = _wedges.add(1);
        _wedges[wvtfl].vertex = vt;
        wvtfr = wrccw;
        break;
      case Vsplit::T_CSAME:
        wvtfl = _wedges.add(1);
        _wedges[wvtfl].vertex = vt;
        wvtfr = wvtfl;
        break;
      case 0:
        wvtfl = _wedges.add(1);
        _wedges[wvtfl].vertex = vt;
        wvtfr = _wedges.add(1);
        _wedges[wvtfr].vertex = vt;
        break;
      default: assertnever("");
    }
    ASSERTX(wvtfl >= 0 && wvtfr >= 0);
  }
  int wvsfl, wvsfr;
  if (!isr) {
    wvsfr = k_undefined;
    switch (code & Vsplit::S_MASK) {
      case Vsplit::S_LSAME | Vsplit::S_RSAME: wvsfl = wlccw; break;
      case Vsplit::S_RSAME:
        wvsfl = _wedges.add(1);
        _wedges[wvsfl].vertex = vs;
        break;
      default: assertnever("");
    }
    ASSERTX(wvsfl >= 0);
  } else {
    switch (code & Vsplit::S_MASK) {
      case Vsplit::S_LSAME | Vsplit::S_RSAME | Vsplit::S_CSAME:
        wvsfl = wlccw;
        wvsfr = wrclw;
        ASSERTX(wvsfl == wvsfr);
        break;
      case Vsplit::S_LSAME | Vsplit::S_RSAME:
        wvsfl = wlccw;
        wvsfr = wrclw;
        ASSERTX(wvsfl != wvsfr);
        break;
      case Vsplit::S_LSAME | Vsplit::S_CSAME:
        wvsfl = wlccw;
        wvsfr = wvsfl;
        break;
      case Vsplit::S_RSAME | Vsplit::S_CSAME:
        wvsfl = wrclw;
        wvsfr = wvsfl;
        break;
      case Vsplit::S_LSAME:
        wvsfl = wlccw;
        wvsfr = _wedges.add(1);
        _wedges[wvsfr].vertex = vs;
        break;
      case Vsplit::S_RSAME:
        wvsfl = _wedges.add(1);
        _wedges[wvsfl].vertex = vs;
        wvsfr = wrclw;
        break;
      case Vsplit::S_CSAME:
        wvsfl = _wedges.add(1);
        _wedges[wvsfl].vertex = vs;
        wvsfr = wvsfl;
        break;
      case 0:
        wvsfl = _wedges.add(1);
        _wedges[wvsfl].vertex = vs;
        wvsfr = _wedges.add(1);
        _wedges[wvsfr].vertex = vs;
        break;
      default: assertnever("");
    }
    ASSERTX(wvsfl >= 0 && wvsfr >= 0);
  }
  int wvlfl, wvrfr;
  if (isl) {
    switch (code & Vsplit::L_MASK) {
      case Vsplit::L_ABOVE: wvlfl = _faces[flclw].wedges[mod3(jlclw + 2)]; break;
      case Vsplit::L_BELOW: wvlfl = _faces[flccw].wedges[mod3(jlccw + 1)]; break;
      case Vsplit::L_NEW: {
        wvlfl = _wedges.add(1);
        const int vl =
            _wedges[(flclw >= 0 ? _faces[flclw].wedges[mod3(jlclw + 2)] : _faces[flccw].wedges[mod3(jlccw + 1)])]
                .vertex;
        _wedges[wvlfl].vertex = vl;
        break;
      }
      default: assertnever("");
    }
  }
  if (!isr) {
    wvrfr = k_undefined;
  } else {
    switch (code & Vsplit::R_MASK) {
      case Vsplit::R_ABOVE: wvrfr = _faces[frccw].wedges[mod3(jrccw + 1)]; break;
      case Vsplit::R_BELOW: wvrfr = _faces[frclw].wedges[mod3(jrclw + 2)]; break;
      case Vsplit::R_NEW: {
        wvrfr = _wedges.add(1);
        const int vr = _wedges[_faces[frccw].wedges[mod3(jrccw + 1)]].vertex;
        _wedges[wvrfr].vertex = vr;
        break;
      }
      default: assertnever("");
    }
  }
  // Add 1 or 2 faces, and update adjacency information.
  int fl, fr;
  if (isr) {
    fr = _faces.num() - 1;
    fl = fr - 1;
  } else {
    fr = k_undefined;
    fl = _faces.num() - 1;
  }
  if (isl) {
    _faces[fl].wedges[0] = wvsfl;
    _faces[fl].wedges[1] = wvtfl;
    _faces[fl].wedges[2] = wvlfl;
    if (flccw >= 0) _fnei[flccw].faces[mod3(jlccw + 2)] = fl;
    if (flclw >= 0) _fnei[flclw].faces[mod3(jlclw + 1)] = fl;
    // Could use L_MASK instead of ii for prediction.
    _faces[fl].attrib.matid =
        (((code & Vsplit::FLN_MASK) ? vspl.fl_matid : _faces[face_prediction(flclw, flccw, ii)].attrib.matid) |
         _cur_frame_mask);
    ASSERTX(_materials.ok(_faces[fl].attrib.matid & ~k_Face_visited_mask));
    _fnei[fl].faces[0] = flclw;
    _fnei[fl].faces[1] = flccw;
    _fnei[fl].faces[2] = fr;
  }
  if (isr) {
    _faces[fr].wedges[0] = wvsfr;
    _faces[fr].wedges[1] = wvrfr;
    _faces[fr].wedges[2] = wvtfr;
    if (frccw >= 0) _fnei[frccw].faces[mod3(jrccw + 2)] = fr;
    if (frclw >= 0) _fnei[frclw].faces[mod3(jrclw + 1)] = fr;
    _faces[fr].attrib.matid =
        (((code & Vsplit::FRN_MASK) ? vspl.fr_matid : _faces[face_prediction(frccw, frclw, ii)].attrib.matid) |
         _cur_frame_mask);
    ASSERTX(_materials.ok(_faces[fr].attrib.matid & ~k_Face_visited_mask));
    _fnei[fr].faces[0] = frccw;
    _fnei[fr].faces[1] = fl;
    _fnei[fr].faces[2] = frclw;
  }
  // Update wedge vertices.
  for (; iil <= iir; iil++) {
    const int w = *ar_pwedges[iil];
    ASSERTX(_wedges.ok(w));
    _wedges[w].vertex = vt;
  }
  ASSERTX(!isl || _wedges[_faces[fl].wedges[0]].vertex == vs);
  ASSERTX(!isr || _wedges[_faces[fr].wedges[0]].vertex == vs);
  ASSERTX(!isl || _wedges[_faces[fl].wedges[1]].vertex == vt);
  ASSERTX(!isr || _wedges[_faces[fr].wedges[2]].vertex == vt);
  // Update vertex attributes.
  {
    PmVertexAttrib& va_s = _vertices[vs].attrib;
    PmVertexAttrib& va_t = _vertices[vt].attrib;
    switch (ii) {
      case 2:
        add(va_t, va_s, vspl.vad_large);
        add(va_s, va_s, vspl.vad_small);
        break;
      case 0:
        add(va_t, va_s, vspl.vad_small);
        add(va_s, va_s, vspl.vad_large);
        break;
      case 1: {
        PmVertexAttrib va_m;
        add(va_m, va_s, vspl.vad_small);
        add(va_t, va_m, vspl.vad_large);
        sub(va_s, va_m, vspl.vad_large);
        break;
      }
      default: assertnever("");
    }
  }
  // Update wedge attributes.
  PmWedgeAttrib awvtfr, awvsfr;
  dummy_init(awvtfr, awvsfr);
  int lnum = 0;
  if (pminfo._has_wad2) {
    assertx(vspl.ar_wad.num() == 2);
    const int ns = !(code & Vsplit::S_LSAME);
    if (ns) _wedges[wvsfl].attrib = _wedges[wvtfl].attrib;
    add(_wedges[wvtfl].attrib, _wedges[wvsfl].attrib, vspl.ar_wad[0]);
    add(_wedges[wvsfl].attrib, _wedges[wvsfl].attrib, vspl.ar_wad[1]);
    assertx(!ancestry);
    goto GOTO_VSPLIT_WAD2;
  }
  if (isr) {
    awvtfr = _wedges[wvtfr].attrib;  // A backup for isr.
    awvsfr = _wedges[wvsfr].attrib;  // A backup for isr.
  }
  if (isl) {
    const bool nt = !(code & Vsplit::T_LSAME);
    const bool ns = !(code & Vsplit::S_LSAME);
    if (nt && ns) {
      add_zero(_wedges[wvtfl].attrib, vspl.ar_wad[lnum++]);
      add_zero(_wedges[wvsfl].attrib, vspl.ar_wad[lnum++]);
    } else {
      switch (ii) {
        case 2:
          if (ns) _wedges[wvsfl].attrib = _wedges[wvtfl].attrib;
          // Remove !ns?: test below?
          add(_wedges[wvtfl].attrib, _wedges[!ns ? wvsfl : wvtfl].attrib, vspl.ar_wad[lnum++]);
          break;
        case 0:
          if (nt) _wedges[wvtfl].attrib = _wedges[wvsfl].attrib;
          add(_wedges[wvsfl].attrib, _wedges[!nt ? wvtfl : wvsfl].attrib, vspl.ar_wad[lnum++]);
          break;
        case 1: {
          const PmWedgeAttribD& wad = vspl.ar_wad[lnum];
          if (!ns) {
            const PmWedgeAttrib& wabase = _wedges[wvsfl].attrib;
            add(_wedges[wvtfl].attrib, wabase, wad);
            sub_reflect(_wedges[wvsfl].attrib, wabase, wad);
          } else {
            const PmWedgeAttrib& wabase = _wedges[wvtfl].attrib;
            sub_reflect(_wedges[wvsfl].attrib, wabase, wad);
            add(_wedges[wvtfl].attrib, wabase, wad);
          }
          lnum++;
          break;
        }
        default: assertnever("");
      }
    }
  }
  if (isr) {
    const bool nt = !(code & Vsplit::T_RSAME);
    const bool ns = !(code & Vsplit::S_RSAME);
    const bool ut = !(code & Vsplit::T_CSAME);
    const bool us = !(code & Vsplit::S_CSAME);
    if (nt && ns) {
      if (ut) add_zero(_wedges[wvtfr].attrib, vspl.ar_wad[lnum++]);
      if (us) add_zero(_wedges[wvsfr].attrib, vspl.ar_wad[lnum++]);
    } else {
      switch (ii) {
        case 2:
          if (us && ns) _wedges[wvsfr].attrib = awvtfr;
          if (ut) add(_wedges[wvtfr].attrib, (!ns ? awvsfr : awvtfr), vspl.ar_wad[lnum++]);
          break;
        case 0:
          if (ut && nt) _wedges[wvtfr].attrib = awvsfr;
          if (us) add(_wedges[wvsfr].attrib, (!nt ? awvtfr : awvsfr), vspl.ar_wad[lnum++]);
          break;
        case 1: {
          if (!ns) {
            const PmWedgeAttrib& wabase = awvsfr;
            if (ut) add(_wedges[wvtfr].attrib, wabase, vspl.ar_wad[lnum]);
            if (us) sub_reflect(_wedges[wvsfr].attrib, wabase, vspl.ar_wad[lnum]);
          } else {
            const PmWedgeAttrib& wabase = awvtfr;
            if (us) sub_reflect(_wedges[wvsfr].attrib, wabase, vspl.ar_wad[lnum]);
            if (ut) add(_wedges[wvtfr].attrib, wabase, vspl.ar_wad[lnum]);
          }
          if (ut || us) lnum++;
          break;
        }
        default: assertnever("");
      }
    }
  }
  if (code & Vsplit::L_NEW) add_zero(_wedges[wvlfl].attrib, vspl.ar_wad[lnum++]);
  if (code & Vsplit::R_NEW) add_zero(_wedges[wvrfr].attrib, vspl.ar_wad[lnum++]);
  ASSERTX(lnum == vspl.ar_wad.num());
  ASSERTX(!isl || (attrib_ok(_wedges[wvtfl].attrib), true));
  ASSERTX(!isl || (attrib_ok(_wedges[wvsfl].attrib), true));
  ASSERTX(!isl || (attrib_ok(_wedges[wvlfl].attrib), true));
  ASSERTX(!isr || (attrib_ok(_wedges[wvtfr].attrib), true));
  ASSERTX(!isr || (attrib_ok(_wedges[wvsfr].attrib), true));
  ASSERTX(!isr || (attrib_ok(_wedges[wvrfr].attrib), true));
  // Deal with ancestry.
  if (ancestry) apply_vsplit_ancestry(ancestry, vs, isr, onumwedges, code, wvlfl, wvrfr, wvsfl, wvsfr, wvtfl, wvtfr);
  // Final check.
#if defined(HH_DEBUG)
  {
    const int wvsflo = flccw == k_undefined ? k_undefined : get_wvf(vs, flccw);
    const int wvsfro = frclw == k_undefined ? k_undefined : get_wvf(vs, frclw);
    assertx((code & Vsplit::S_MASK) ==
            ((wvsfl == wvsflo ? Vsplit::S_LSAME : 0u) | (wvsfr == wvsfro ? Vsplit::S_RSAME : 0u) |
             (wvsfl == wvsfr ? Vsplit::S_CSAME : 0u)));
    const int wvtflo = flclw == k_undefined ? k_undefined : get_wvf(vt, flclw);
    const int wvtfro = frccw == k_undefined ? k_undefined : get_wvf(vt, frccw);
    assertx((code & Vsplit::T_MASK) ==
            ((wvtfl == wvtflo ? Vsplit::T_LSAME : 0u) | (wvtfr == wvtfro ? Vsplit::T_RSAME : 0u) |
             (wvtfl == wvtfr ? Vsplit::T_CSAME : 0u)));
  }
#endif
GOTO_VSPLIT_WAD2:
  void();  // An empty statement.

  // ok();
}

void AWMesh::apply_vsplit_private(const Vsplit& vspl, const PMeshInfo& pminfo, Ancestry* ancestry) {
  apply_vsplit(vspl, pminfo, ancestry);
}

void AWMesh::apply_vsplit_ancestry(Ancestry* ancestry, int vs, bool isr, int onumwedges, int code, int wvlfl,
                                   int wvrfr, int wvsfl, int wvsfr, int wvtfl, int wvtfr) {
  const bool isl = true;
  // Vertex ancestry.
  {
    Array<PmVertexAttrib>& vancestry = ancestry->_vancestry;
    const int vi = vancestry.add(1);
    // ASSERTX(vi == vt);
    vancestry[vi] = vancestry[vs];
  }
  // Wedge ancestry.
  Array<PmWedgeAttrib>& wancestry = ancestry->_wancestry;
  wancestry.resize(_wedges.num());
  // If ambiguities in inside wedges, set no ancestor.
  if (0) {
  } else if (isr && wvtfl != wvtfr && wvsfl == wvsfr && wvsfl >= onumwedges && wvtfl < onumwedges &&
             wvtfr < onumwedges) {
    wancestry[wvsfl] = _wedges[wvsfl].attrib;
  } else if (isr && wvsfl != wvsfr && wvtfl == wvtfr && wvtfl >= onumwedges && wvsfl < onumwedges &&
             wvsfr < onumwedges) {
    wancestry[wvtfl] = _wedges[wvtfl].attrib;
  } else {
    if (isl) {
      const int nwvsfl = wvsfl >= onumwedges;
      const int nwvtfl = wvtfl >= onumwedges;
      if (nwvsfl) wancestry[wvsfl] = nwvtfl ? _wedges[wvsfl].attrib : wancestry[wvtfl];
      if (nwvtfl) wancestry[wvtfl] = nwvsfl ? _wedges[wvtfl].attrib : wancestry[wvsfl];
    }
    if (isr) {
      const int nwvsfr = wvsfr >= onumwedges;
      const int nwvtfr = wvtfr >= onumwedges;
      if (nwvsfr) wancestry[wvsfr] = nwvtfr ? _wedges[wvsfr].attrib : wancestry[wvtfr];
      if (nwvtfr) wancestry[wvtfr] = nwvsfr ? _wedges[wvtfr].attrib : wancestry[wvsfr];
    }
  }
  if (code & Vsplit::L_NEW) wancestry[wvlfl] = _wedges[wvlfl].attrib;
  if (code & Vsplit::R_NEW) wancestry[wvrfr] = _wedges[wvrfr].attrib;
}

void AWMesh::undo_vsplit(const Vsplit& vspl, const PMeshInfo& pminfo) {
  if (0) SHOW("**ecol");
  ASSERTX(_faces.ok(vspl.flclw));
  const unsigned code = vspl.code;
  const int ii = (code & Vsplit::II_MASK) >> Vsplit::II_SHIFT;
  ASSERTX(ii >= 0 && ii <= 2);
  const bool isl = true;
  bool isr;
  int fl, fr;
  if (vspl.vlr_offset1 > 1) {
    isr = true;
    fl = _faces.num() - 2;
    fr = _faces.num() - 1;
    ASSERTX(fl >= 0 && fr >= 0);
  } else {
    isr = false;
    fl = _faces.num() - 1;
    fr = k_undefined;
    ASSERTX(fl >= 0);
  }
  // Get wedges in neighborhood.
  int wvsfl, wvtfl;
  int wvsfr, wvtfr;
  wvsfl = _faces[fl].wedges[0];
  wvtfl = _faces[fl].wedges[1];
  if (!isr) {
    wvsfr = k_undefined;
    wvtfr = k_undefined;
  } else {
    wvsfr = _faces[fr].wedges[0];
    wvtfr = _faces[fr].wedges[2];
  }
  ASSERTX(!isl || (wvsfl >= 0 && wvtfl >= 0));
  ASSERTX(!isr || (wvsfr >= 0 && wvtfr >= 0));
  const int vs = _wedges[wvsfl].vertex;
  const int vt = _vertices.num() - 1;
  ASSERTX(!isl || _wedges[wvsfl].vertex == vs);
  ASSERTX(!isr || _wedges[wvsfr].vertex == vs);
  ASSERTX(!isl || _wedges[wvtfl].vertex == vt);
  ASSERTX(!isr || _wedges[wvtfr].vertex == vt);
  // Get adjacent faces and wedges on left and right.  Really needed?
  int flccw, flclw;  // Either (not both) may be k_undefined.
  int frccw, frclw;  // Either (or both) may be k_undefined.
  // Also find the index of vs within those adjacent faces.
  int jlccw, jlclw, jrccw, jrclw;  // Only defined if faces exist.
  dummy_init(jlccw, jlclw, jrccw, jrclw);
  int wlccw, wlclw, wrccw, wrclw;  // Equals k_undefined if faces do not exist.
  if (isl) {
    flccw = _fnei[fl].faces[1];
    flclw = _fnei[fl].faces[0];
    if (flccw == k_undefined) {
      wlccw = k_undefined;
    } else {
      jlccw = get_jvf(vs, flccw);
      wlccw = _faces[flccw].wedges[jlccw];
    }
    ASSERTX((flclw == k_undefined) == (vspl.vlr_offset1 == 0));
    if (flclw == k_undefined) {
      wlclw = k_undefined;
    } else {
      jlclw = get_jvf(vt, flclw);
      wlclw = _faces[flclw].wedges[jlclw];
    }
  }
  if (!isr) {
    frccw = k_undefined;
    frclw = k_undefined;
    wrccw = k_undefined;
    wrclw = k_undefined;
  } else {
    frccw = _fnei[fr].faces[0];
    frclw = _fnei[fr].faces[2];
    if (frccw == k_undefined) {
      wrccw = k_undefined;
    } else {
      jrccw = get_jvf(vt, frccw);
      wrccw = _faces[frccw].wedges[jrccw];
    }
    if (frclw == k_undefined) {
      wrclw = k_undefined;
    } else {
      jrclw = get_jvf(vs, frclw);
      wrclw = _faces[frclw].wedges[jrclw];
    }
  }
  const bool thru_l = wlccw == wvsfl && wlclw == wvtfl;
  const bool thru_r = wrclw == wvsfr && wrccw == wvtfr;
#if defined(HH_DEBUG)
  {
    const int vs_index = (code & Vsplit::VSINDEX_MASK) >> Vsplit::VSINDEX_SHIFT;
    assertx(vspl.flclw == (vspl.vlr_offset1 == 0 ? flccw : flclw));
    if (vspl.vlr_offset1 == 0)
      assertx(_wedges[_faces[flccw].wedges[vs_index]].vertex == vs);
    else
      assertx(_wedges[_faces[flclw].wedges[vs_index]].vertex == vt);
    assertx(fr == _fnei[fl].faces[2]);
    if (fr >= 0) assertx(_fnei[fr].faces[1] == fl);

    if (!isr) assertx((code & Vsplit::S_RSAME) && !(code & Vsplit::T_CSAME));
    if (!isr) assertx((code & Vsplit::T_RSAME) && !(code & Vsplit::T_CSAME));
    if (isl) {
      assertx((wlccw == wvsfl) == !!(code & Vsplit::S_LSAME));
      assertx((wlclw == wvtfl) == !!(code & Vsplit::T_LSAME));
    }
    if (isr) {
      assertx((wrclw == wvsfr) == !!(code & Vsplit::S_RSAME));
      assertx((wrccw == wvtfr) == !!(code & Vsplit::T_RSAME));
    }
    assertx((wvsfl == wvsfr) == !!(code & Vsplit::S_CSAME));
    assertx((wvtfl == wvtfr) == !!(code & Vsplit::T_CSAME));
  }
#endif
  // Update adjacency information.
  if (flccw >= 0) _fnei[flccw].faces[mod3(jlccw + 2)] = flclw;
  if (flclw >= 0) _fnei[flclw].faces[mod3(jlclw + 1)] = flccw;
  if (frccw >= 0) _fnei[frccw].faces[mod3(jrccw + 2)] = frclw;
  if (frclw >= 0) _fnei[frclw].faces[mod3(jrclw + 1)] = frccw;
  // Propagate wedges id's across collapsed faces if can go through.
  int ffl = flclw, ffr = frccw;
  int jjl = jlclw, jjr = jrccw;
  int* pwwl;
  dummy_init(pwwl);
  if (ffl >= 0)
    pwwl = &_faces[ffl].wedges[jjl];
  else if (k_debug)
    pwwl = reinterpret_cast<int*>(intptr_t{k_undefined});
  if (thru_l) {  // First go clw.
    ASSERTX(ffl >= 0 && wlccw >= 0 && *pwwl == wlclw);
    for (;;) {
      *pwwl = wlccw;
      if (ffl == ffr) {
        ffl = ffr = k_undefined;  // All wedges seen.
        break;
      }
      ffl = _fnei[ffl].faces[mod3(jjl + 2)];
      if (ffl < 0) break;
      jjl = get_jvf(vt, ffl);
      pwwl = &_faces[ffl].wedges[jjl];
      if (*pwwl != wlclw) break;
    }
  }
  if (ffr >= 0 && thru_r) {  // Now go ccw from the other side.
    int* pw = &_faces[ffr].wedges[jjr];
    ASSERTX(*pw == wrccw);
    ASSERTX(wrclw >= 0);
    for (;;) {
      *pw = wrclw;
      if (ffr == ffl) {
        ffl = ffr = k_undefined;  // All wedges seen.
        break;
      }
      ffr = _fnei[ffr].faces[mod3(jjr + 1)];
      if (ffr < 0) break;
      jjr = get_jvf(vt, ffr);
      pw = &_faces[ffr].wedges[jjr];
      if (*pw != wrccw) break;
    }
  }
  // Identify those wedges that will need to be updated to vs.
  //  (wmodif may contain some duplicates)
  InlinedArray<int, 10> ar_wmodif;
  if (ffl >= 0) {
    for (;;) {
      const int w = *pwwl;
      ar_wmodif.push(w);
      if (ffl == ffr) {
        ffl = ffr = k_undefined;
        break;
      }
      ffl = _fnei[ffl].faces[mod3(jjl + 2)];
      if (ffl < 0) break;
      jjl = get_jvf(vt, ffl);
      pwwl = &_faces[ffl].wedges[jjl];
    }
  }
  ASSERTX(ffl < 0 && ffr < 0);
  // Update wedge vertices to vs.
  for (const int w : ar_wmodif) _wedges[w].vertex = vs;
  // Update vertex attributes.
  {
    PmVertexAttrib& va_s = _vertices[vs].attrib;
    const PmVertexAttrib& va_t = _vertices[vt].attrib;
    switch (ii) {
      case 2: sub(va_s, va_s, vspl.vad_small); break;
      case 0: sub(va_s, va_t, vspl.vad_small); break;
      case 1:
        if (0) {
          PmVertexAttrib va_m;
          interp(va_m, va_s, va_t, 0.5f);
          sub(va_s, va_m, vspl.vad_small);
        } else {
          // Slightly faster.
          sub(va_s, va_t, vspl.vad_large);
          sub(va_s, va_s, vspl.vad_small);
        }
        break;
      default: assertnever("");
    }
  }
  // Update wedge attributes.
  PmWedgeAttrib awvtfr, awvsfr;
  dummy_init(awvtfr, awvsfr);
  bool problem = false;
  if (pminfo._has_wad2) {
    assertx(vspl.ar_wad.num() == 2);
    sub_noreflect(_wedges[wvsfl].attrib, _wedges[wvsfl].attrib, vspl.ar_wad[1]);
    _wedges[wvtfl].attrib = _wedges[wvsfl].attrib;
    goto GOTO_UNDO_WAD2;
  }
  // They are currently predicted exactly.
  if (isr) {
    awvtfr = _wedges[wvtfr].attrib;
    awvsfr = _wedges[wvsfr].attrib;
  }
  if (isl) {
    const bool nt = !(code & Vsplit::T_LSAME);
    const bool ns = !(code & Vsplit::S_LSAME);
    if (nt && ns) {
      problem = true;
    } else {
      switch (ii) {
        case 2:
          if (!thru_l) _wedges[wvtfl].attrib = _wedges[wvsfl].attrib;
          break;
        case 0: _wedges[wvsfl].attrib = _wedges[wvtfl].attrib; break;
        case 1: {
          PmWedgeAttrib wa;
          if (0) {
            interp(wa, _wedges[wvsfl].attrib, _wedges[wvtfl].attrib, 0.5f);
          } else {
            // Faster because it avoids normalization of interp().
            const int lnum = 0;
            const PmWedgeAttribD& wad = vspl.ar_wad[lnum];
            sub_noreflect(wa, _wedges[wvtfl].attrib, wad);
          }
          _wedges[wvsfl].attrib = wa;
          if (!thru_l) _wedges[wvtfl].attrib = wa;
          break;
        }
        default: assertnever("");
      }
    }
  }
  if (isr) {
    const bool nt = !(code & Vsplit::T_RSAME);
    const bool ns = !(code & Vsplit::S_RSAME);
    const bool ut = !(code & Vsplit::T_CSAME);
    const bool us = !(code & Vsplit::S_CSAME);
    if (problem || us || ut) {
      switch (ii) {
        case 2:
          // If thru_r, then wvtfr & wrccw no longer exist.
          // This may be duplicating some work already done for isl.
          if (!nt && !thru_r) _wedges[wvtfr].attrib = awvsfr;
          break;
        case 0:
          // This may be duplicating some work already done for isl.
          if (!ns) _wedges[wvsfr].attrib = awvtfr;
          break;
        case 1: {
          PmWedgeAttrib wa;
          interp(wa, awvsfr, awvtfr, 0.5f);
          if (!ns) _wedges[wvsfr].attrib = wa;
          if (!nt && !thru_r) _wedges[wvtfr].attrib = wa;
          break;
        }
        default: assertnever("");
      }
    }
  }
  ASSERTX(wlccw < 0 || (attrib_ok(_wedges[wlccw].attrib), true));
  ASSERTX(wlclw < 0 || (attrib_ok(_wedges[wlclw].attrib), true));
  ASSERTX(wrccw < 0 || (attrib_ok(_wedges[wrccw].attrib), true));
  ASSERTX(wrclw < 0 || (attrib_ok(_wedges[wrclw].attrib), true));
GOTO_UNDO_WAD2:
  // Remove faces.
  _faces.resize(fl), _fnei.resize(fl);  // Remove 1 or 2; !remember _fnei.
  // Remove vertex.
  _vertices.sub(1);  // Remove 1 vertex (vt).
  // Remove wedges.
  // Optimize: construct a static const lookup table on (S_MASK | T_MASK).
  const bool was_wnl = isl && (code & Vsplit::T_LSAME) && (code & Vsplit::S_LSAME);
  const bool was_wnr =
      isr && (code & Vsplit::T_RSAME) && (code & Vsplit::S_RSAME) && !(was_wnl && (code & Vsplit::T_CSAME));
  const bool was_wntl = isl && (!(code & Vsplit::T_LSAME) && (!(code & Vsplit::T_CSAME) || !(code & Vsplit::T_RSAME)));
  const bool was_wntr = isr && (!(code & Vsplit::T_CSAME) && !(code & Vsplit::T_RSAME));
  const bool was_wnsl = isl && (!(code & Vsplit::S_LSAME) && (!(code & Vsplit::S_CSAME) || !(code & Vsplit::S_RSAME)));
  const bool was_wnsr = isr && (!(code & Vsplit::S_CSAME) && !(code & Vsplit::S_RSAME));
  const bool was_wnol = isl && (code & Vsplit::L_NEW);
  const bool was_wnor = isr && (code & Vsplit::R_NEW);
  const int nwr = (int(was_wnl) + int(was_wnr) + int(was_wntl) + int(was_wntr) + int(was_wnsl) + int(was_wnsr) +
                   int(was_wnol) + int(was_wnor));
#if defined(HH_DEBUG)
  {
    // Here, nwr == 0 is possible when ws == LSAME | CSAME and wt == CSAME | RSAME.
    assertx(nwr >= 0 && nwr <= 6);
    // Verify count with _wedges array.
    int cur = _wedges.num();
    if (was_wnor) --cur;  // "wvrfr"
    if (was_wnol) --cur;  // "wvlfl"
    if (was_wnsr) assertx(--cur == wvsfr);
    if (was_wnsl) assertx(--cur == wvsfl);
    if (was_wntr) assertx(--cur == wvtfr);
    if (was_wntl) assertx(--cur == wvtfl);
    if (was_wnr) assertx(--cur == wrccw);
    if (was_wnl) assertx(--cur == wlclw);
  }
#endif
  _wedges.sub(nwr);
  // Final check.
  // ok();
}

void AWMesh::ok() const {
  WMesh::ok();
  assertx(_fnei.num() == _faces.num());
  for_int(f, _faces.num()) {
    Set<int> setfnei;
    for_int(j, 3) {
      const int ff = _fnei[f].faces[j];
      if (ff == k_undefined) continue;
      assertx(_faces.ok(ff));
      assertx(setfnei.add(ff));  // No valence_2 vertices.
      const int v1 = _wedges[_faces[f].wedges[mod3(j + 1)]].vertex;
      const int v2 = _wedges[_faces[f].wedges[mod3(j + 2)]].vertex;
      assertx(v1 != v2);
      const int ov1 = get_jvf(v1, ff);
      const int ov2 = get_jvf(v2, ff);
      assertx(_fnei[ff].faces[mod3(ov1 + 1)] == f);
      assertx(mod3(ov1 - ov2 + 3) == 1);
    }
  }
  // Check that wedges are consecutive around each vertex.
  {
    int count = 0;
    // Vertex -> most clw face (or beginning of wedge (or any face)).
    Array<int> mvf(_vertices.num(), k_undefined);
    for_int(f, _faces.num()) for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      const int v = _wedges[w].vertex;
      const int fclw = _fnei[f].faces[mod3(j + 2)];
      const bool is_beg_wedge = fclw >= 0 && get_wvf(v, fclw) != w;
      if (is_beg_wedge || mvf[v] == k_undefined) mvf[v] = f;
    }
    for_int(f, _faces.num()) for_int(j, 3) {
      const int w = _faces[f].wedges[j];
      const int v = _wedges[w].vertex;
      const int fclw = _fnei[f].faces[mod3(j + 2)];
      const bool is_most_clw = fclw == k_undefined;
      if (is_most_clw) mvf[v] = f;
    }
    for_int(v, _vertices.num()) {
      const int f0 = mvf[v];
      int wp = k_undefined;
      Set<int> setw;
      for (int f = f0;;) {
        const int j = get_jvf(v, f);
        const int w = _faces[f].wedges[j];
        if (w != wp) {
          assertx(setw.add(w));
          wp = w;
        }
        count++;
        f = _fnei[f].faces[mod3(j + 1)];  // Go ccw.
        if (f == k_undefined || f == f0) break;
      }
    }
    assertx(count == _faces.num() * 3);
  }
}

void AWMesh::split_edge(int f, int j, float frac1) {
  assertx(_wedges.num() == _vertices.num());  // Simpler case for now.
  const int w1 = _faces[f].wedges[j];
  const int w2 = _faces[f].wedges[mod3(j + 1)];
  const int v1 = _wedges[w1].vertex;
  const int v2 = _wedges[w2].vertex;
  const int f2 = _fnei[f].faces[mod3(j + 2)];
  assertx(f2 >= 0);                // Mesh is assumed to have no boundaries.
  const int j2 = get_jvf(v2, f2);  // Index of v2 within f2; mod3(j2 + 1) is index of v1 within f2.
  const int ws1 = _faces[f].wedges[mod3(j + 2)];
  const int ws2 = _faces[f2].wedges[mod3(j2 + 2)];
  const int vnew = _vertices.add(1);
  const int wnew = _wedges.add(1);
  const int fnew1 = _faces.add(1);
  const int fnew2 = _faces.add(1);
  _fnei.add(2);
  interp(_vertices[vnew].attrib, _vertices[v1].attrib, _vertices[v2].attrib, frac1);
  _wedges[wnew].vertex = vnew;
  interp(_wedges[wnew].attrib, _wedges[w1].attrib, _wedges[w2].attrib, frac1);
  _faces[fnew1].wedges = V(wnew, w2, ws1);
  _faces[fnew1].attrib = _faces[f].attrib;
  _faces[fnew2].wedges = V(w2, wnew, ws2);
  _faces[fnew2].attrib = _faces[f2].attrib;
  _faces[f].wedges[mod3(j + 1)] = wnew;
  _faces[f2].wedges[j2] = wnew;
  const auto fnei1 = _fnei[f].faces;
  const auto fnei2 = _fnei[f2].faces;
  const auto replace = [](auto& vec, auto oldval, auto newval) { vec[index(vec, oldval)] = newval; };
  replace(_fnei[fnei1[j]].faces, f, fnew1);
  replace(_fnei[fnei2[mod3(j2 + 1)]].faces, f2, fnew2);
  _fnei[f].faces[j] = fnew1;
  _fnei[f2].faces[mod3(j2 + 1)] = fnew2;
  _fnei[fnew1].faces = V(fnei1[j], f, fnew2);
  _fnei[fnew2].faces = V(f2, fnei2[mod3(j2 + 1)], fnew1);
}

void AWMesh::build_face_adjacency(CArrayView<int> vertex_ids, CArrayView<int> face_ids) {
  const int nv = _vertices.num(), nf = _faces.num();
  const int nc = assert_narrow_cast<int>(int64_t{nf} * 3);  // Number of corners; die if it overflows.
  const auto vertex = [&](int f, int j) { return _wedges[_faces[f].wedges[j]].vertex; };
  // The half-edge of corner c = 3 * f + j goes from the vertex of corner mod3(j + 1) to that of corner mod3(j + 2).
  const auto hedge_start = [&](int c) { return vertex(c / 3, mod3(c % 3 + 1)); };
  const auto hedge_end = [&](int c) { return vertex(c / 3, mod3(c % 3 + 2)); };
  // Counting sort of the half-edges by their start vertex.
  Array<int> hstart(nv + 1, 0);
  for_int(f, nf) for_int(j, 3) hstart[vertex(f, j) + 1]++;
  for_int(v, nv) hstart[v + 1] += hstart[v];
  Array<int> hlist(nc);
  {
    Array<int> fill(hstart.head(nv));
    for_int(c, nc) hlist[fill[hedge_start(c)]++] = c;
  }
  constexpr int k_bad_edge = -3;  // Temporary value of _fnei for a non-manifold or inconsistently oriented edge.
  static_assert(k_bad_edge != k_undefined);
  _fnei.init(nf);
  parallel_for({.cycles_per_elem = 300}, range(nf), [&](const int f) {
    for_int(j, 3) {
      const int c = 3 * f + j, a = hedge_start(c), b = hedge_end(c);
      int nsame = 0;
      for_intL(i, hstart[a], hstart[a + 1]) nsame += hedge_end(hlist[i]) == b;
      int fn = k_undefined, nopp = 0;
      for_intL(i, hstart[b], hstart[b + 1]) {
        const int c2 = hlist[i];
        if (hedge_end(c2) == a) fn = c2 / 3, nopp++;
      }
      _fnei[f].faces[j] = nsame != 1 || nopp > 1 ? k_bad_edge : fn;
    }
  });
  // Report the bad edges deterministically, in the order of the faces.
  const auto vertex_id = [&](int v) { return vertex_ids.num() ? vertex_ids[v] : v; };
  const auto face_id = [&](int f) { return face_ids.num() ? face_ids[f] : f; };
  const auto faces_with_hedge = [&](int a, int b) {  // The faces with the half-edge (a, b).
    string s;
    for_intL(i, hstart[a], hstart[a + 1]) if (hedge_end(hlist[i]) == b) s += sform(" %d", face_id(hlist[i] / 3));
    return s;
  };
  constexpr int k_max_reports = 5;
  int num_bad_edges = 0;
  for_int(f, nf) for_int(j, 3) {
    if (_fnei[f].faces[j] != k_bad_edge) continue;
    const int c = 3 * f + j, a = hedge_start(c), b = hedge_end(c);
    if (num_bad_edges++ < k_max_reports)
      showdf("Edge (%d, %d) is in faces%s, and (%d, %d) in faces%s\n", vertex_id(a), vertex_id(b),
             faces_with_hedge(a, b).c_str(), vertex_id(b), vertex_id(a), faces_with_hedge(b, a).c_str());
  }
  if (num_bad_edges)
    assertnever(
        sform("The mesh has %d half-edges that are non-manifold or inconsistently oriented"
              " (reading the mesh with 'Filtermesh -fixvertices -fixfaces' drops such faces and repairs the rest)",
              num_bad_edges));
}

// *** PMesh

PMesh::PMesh() {
  _info._tot_nvsplits = 0;
  _info._full_nvertices = 0;
  _info._full_nwedges = 0;
  _info._full_nfaces = 0;
  _info._full_bbox[0] = Point(BIGFLOAT, BIGFLOAT, BIGFLOAT);
  _info._full_bbox[1] = Point(BIGFLOAT, BIGFLOAT, BIGFLOAT);
}

PMesh::PMesh(AWMesh&& awmesh, const PMeshInfo& pminfo) : _base_mesh(std::move(awmesh)), _info(pminfo) {
  _info._tot_nvsplits = 0;
  _info._full_nvertices = _base_mesh._vertices.num();
  _info._full_nwedges = _base_mesh._wedges.num();
  _info._full_nfaces = _base_mesh._faces.num();
  _info._full_bbox = Bbox{_base_mesh._vertices | views::transform([](auto& v) { return v.attrib.point; })};
}

void PMesh::read(std::istream& is) {
  PMeshRStream pmrs(is, this);
  pmrs.read_base_mesh();
  for (;;)
    if (!pmrs.next_vsplit()) break;
  // Consume the trailer, so that other data may follow the progressive mesh in the stream.
  assertx(is.get() == k_magic_first_byte);
  string line;
  assertx(my_getline(is, line) && line == "End of PM");
}

void PMesh::write(std::ostream& os) const {
  write_header_and_base_mesh(os, _info, _base_mesh);
  for_int(i, _vsplits.num()) _vsplits[i].write(os, _info);
  write_trailer(os);
}

void PMesh::write_header_and_base_mesh(std::ostream& os, const PMeshInfo& info, const AWMesh& base_mesh) {
  os << "PM\n";
  os << "version=2\n";
  os << sform("nvsplits=%d nvertices=%d nwedges=%d nfaces=%d\n",  //
              info._tot_nvsplits, info._full_nvertices, info._full_nwedges, info._full_nfaces);
  const auto& bbox = info._full_bbox;
  {
    LineWriter line;
    line << "bbox";
    for_int(i, 2) for_int(c, 3) line << (i == 1 && c == 0 ? "  " : " ") << bbox[i][c];
    line.write_line(os);
  }
  os << sform("has_rgb=%d\n", info._has_rgb);
  os << sform("has_uv=%d\n", info._has_uv);
  os << sform("has_resid=%d\n", info._has_resid);
  if (info._has_wad2) os << sform("has_wad2=%d\n", info._has_wad2);
  os << "PM base mesh:\n";
  base_mesh.write(os, info);
}

void PMesh::write_trailer(std::ostream& os) {
  os << char(k_magic_first_byte);
  os << "End of PM\n";
  assertx(os.flush());
}

PMeshInfo PMesh::read_header(std::istream& is) {
  PMeshInfo pminfo;
  for (string line;;) {
    assertx(my_getline(is, line));
    if (line == "" || line[0] == '#') continue;
    assertx(line == "PM");
    break;
  }
  // Default for version 1 compatibility.
  pminfo._read_version = 1;
  // Default for version 0 compatibility.
  pminfo._has_rgb = false;
  pminfo._has_uv = true;
  pminfo._has_resid = false;
  pminfo._has_wad2 = false;

  pminfo._tot_nvsplits = 0;
  pminfo._full_nvertices = 0;
  pminfo._full_nwedges = 0;
  pminfo._full_nfaces = 0;
  pminfo._full_bbox[0] = Point(BIGFLOAT, BIGFLOAT, BIGFLOAT);
  pminfo._full_bbox[1] = Point(BIGFLOAT, BIGFLOAT, BIGFLOAT);
  for (string line;;) {
    assertx(my_getline(is, line));
    const char* sline = line.c_str();
    if (const char* s = after_prefix(sline, "version=")) {
      pminfo._read_version = to_int(s);
      continue;
    }
    if (const char* s = after_prefix(sline, "nvsplits=")) {
      pminfo._tot_nvsplits = int_from_chars(s);
      s = assertx(after_prefix(s, " nvertices=")), pminfo._full_nvertices = int_from_chars(s);
      s = assertx(after_prefix(s, " nwedges=")), pminfo._full_nwedges = int_from_chars(s);
      s = assertx(after_prefix(s, " nfaces=")), pminfo._full_nfaces = int_from_chars(s);
      assert_no_more_chars(s, line);
      continue;
    }
    if (const char* s = after_prefix(sline, "bbox ")) {
      for_int(i, 2) for_int(j, 3) pminfo._full_bbox[i, j] = float_from_chars(s);
      assert_no_more_chars(s, line);
      continue;
    }
    if (const char* s = after_prefix(sline, "has_rgb=")) {
      pminfo._has_rgb = narrow_cast<bool>(to_int(s));
      continue;
    }
    if (const char* s = after_prefix(sline, "has_uv=")) {
      pminfo._has_uv = narrow_cast<bool>(to_int(s));
      continue;
    }
    if (const char* s = after_prefix(sline, "has_resid=")) {
      pminfo._has_resid = narrow_cast<bool>(to_int(s));
      continue;
    }
    if (const char* s = after_prefix(sline, "has_wad2=")) {
      pminfo._has_wad2 = narrow_cast<bool>(to_int(s));
      continue;
    }
    if (!strcmp(sline, "PM base mesh:")) break;
    Warning("PMesh header string unknown");
    showf("PMesh header string not recognized '%s'\n", sline);
  }
  // assertw(pminfo._tot_nvsplits);
  assertw(pminfo._full_nvertices);
  assertw(pminfo._full_nwedges);
  assertw(pminfo._full_nfaces);
  assertw(pminfo._full_bbox[0][0] != BIGFLOAT);
  return pminfo;
}

void PMesh::truncate_beyond(PMeshIter& pmi) {
  PMeshRStream& pmrs = pmi._pmrs;
  _vsplits.resize(pmrs._vspliti);
  _info._tot_nvsplits = _vsplits.num();
  _info._full_nvertices = pmi._vertices.num();
  _info._full_nwedges = pmi._wedges.num();
  _info._full_nfaces = pmi._faces.num();
  pmrs._info = _info;
  // Really, should update all PMeshRStreams which are open on the PMesh.
}

void PMesh::truncate_prior(PMeshIter& pmi) {
  PMeshRStream& pmrs = pmi._pmrs;
  _base_mesh = pmi;
  _vsplits.erase(0, pmrs._vspliti);
  _info._tot_nvsplits = _vsplits.num();
  pmrs._info = _info;
  pmrs._vspliti = 0;
  // Really, should update all PMeshRStreams which are open on the PMesh.
}

// *** PMeshRStream

PMeshRStream::PMeshRStream(const PMesh& pm) : _is(nullptr), _pm(const_cast<PMesh*>(&pm)) { _info = _pm->_info; }

PMeshRStream::PMeshRStream(std::istream& is, PMesh* ppm_construct) : _is(&is), _pm(ppm_construct) {
  _info = PMesh::read_header(*_is);
  if (_pm) _pm->_info = _info;
}

// Should not check for PMesh trailer here since not all records may have been read.
PMeshRStream::~PMeshRStream() = default;

void PMeshRStream::read_base_mesh(AWMesh* bmesh) {
  assertx(_vspliti == -1);
  _vspliti = 0;
  if (!_is) {
    assertx(_pm);
    if (bmesh) *bmesh = _pm->_base_mesh;
  } else {
    if (!_pm && !bmesh) Warning("strange, why are we doing this?");
    auto tbmesh = make_optional_if<AWMesh>(!_pm && !bmesh);
    AWMesh& rbmesh = _pm ? _pm->_base_mesh : bmesh ? *bmesh : *tbmesh;
    rbmesh.read(*_is, _info);
    if (_pm && bmesh) *bmesh = _pm->_base_mesh;
  }
}

const AWMesh& PMeshRStream::base_mesh() {
  if (_vspliti == -1) {
    if (!_pm) {
      read_base_mesh(&_lbase_mesh);
    } else {
      read_base_mesh(nullptr);
    }
  }
  return _pm ? _pm->_base_mesh : _lbase_mesh;
}

const Vsplit* PMeshRStream::peek_next_vsplit() {
  assertx(_vspliti >= 0);
  if (_pm) {
    if (_vspliti < _pm->_vsplits.num()) return &_pm->_vsplits[_vspliti];
    if (!_is) return nullptr;  // End of array.
  } else if (_vspl_ready) {
    // Have a buffer record.
    return &_tmp_vspl;
  }
  assertx(*_is);
  if (PMesh::at_trailer(*_is)) return nullptr;
  Vsplit* pvspl;
  if (_pm) {
    Array<Vsplit>& vsplits = _pm->_vsplits;
    if (vsplits.empty()) vsplits.reserve(_pm->_info._tot_nvsplits);  // Note: initializes all ar_wad members.
    vsplits.access(_vspliti);
    pvspl = &vsplits[_vspliti];
  } else {
    pvspl = &_tmp_vspl;
    _vspl_ready = true;
  }
  pvspl->read(*_is, _info);
  return pvspl;
}

const Vsplit* PMeshRStream::next_vsplit() {
  assertx(_vspliti >= 0);
  if (_pm) {
    Array<Vsplit>& vsplits = _pm->_vsplits;
    if (_vspliti < vsplits.num()) {
      _vspliti++;
      return &vsplits[_vspliti - 1];
    }
    if (!_is) return nullptr;  // End of array.
  } else if (_vspl_ready) {
    // Use up the buffer record.
    _vspl_ready = false;
    return &_tmp_vspl;
  }
  assertx(*_is);
  if (PMesh::at_trailer(*_is)) return nullptr;
  Vsplit* pvspl;
  if (_pm) {
    Array<Vsplit>& vsplits = _pm->_vsplits;
    if (vsplits.empty()) vsplits.reserve(_pm->_info._tot_nvsplits);
    _vspliti++;
    vsplits.resize(_vspliti);
    pvspl = &vsplits.last();
  } else {
    pvspl = &_tmp_vspl;
  }
  pvspl->read(*_is, _info);
  return pvspl;
}

// (Reading ahead stops at the trailer, so _vsplits never exceeds its reserved capacity _tot_nvsplits.)
const Vsplit* PMeshRStream::vsplit_ahead(int k) {
  assertx(_pm && _vspliti >= 0 && k >= 0);
  const int i = _vspliti + k;
  Array<Vsplit>& vsplits = _pm->_vsplits;
  while (vsplits.num() <= i) {
    if (!_is || PMesh::at_trailer(*_is)) return nullptr;
    if (vsplits.empty()) vsplits.reserve(_pm->_info._tot_nvsplits);
    vsplits.add(1);
    vsplits.last().read(*_is, _info);
  }
  return &vsplits[i];
}

const Vsplit* PMeshRStream::prev_vsplit() {
  assertx(_vspliti >= 0);
  assertx(is_reversible());       // Die if !_pm.
  if (!_vspliti) return nullptr;  // End of array.
  --_vspliti;
  return &_pm->_vsplits[_vspliti];
}

// *** PMeshIter

PMeshIter::PMeshIter(PMeshRStream& pmrs) : _pmrs(pmrs) { _pmrs.read_base_mesh(this); }

// Applying or undoing a vsplit visits mesh elements scattered in memory (with a 10M-face mesh, it is limited by the
// latency of the memory accesses), so prefetch those of the upcoming vsplits in stages.  Several vsplits ahead,
// prefetch face flclw and its neighbors entry; a few vsplits ahead (when these are likely cached), prefetch its wedges
// and its adjacent faces; and nearer still, prefetch their wedges and the vertex vs.  (The stream must be archived in
// a PMesh to look ahead.)
void PMeshIter::prefetch_vsplits(bool forward) {
  constexpr int d1 = 8, d2 = 4, d3 = 2;
  if (!_pmrs._pm) return;
  // The vsplit k after the next one to be applied (forward) or undone (!forward).
  const auto vsplit_at = [&](int k) -> const Vsplit* {
    if (forward) return _pmrs.vsplit_ahead(k);
    const int i = _pmrs._vspliti - 1 - k;
    return i >= 0 ? &_pmrs._pm->_vsplits[i] : nullptr;
  };
  if (const Vsplit* vspl = vsplit_at(d1); vspl && vspl->flclw < _faces.num()) {
    HH_PREFETCH(&_faces[vspl->flclw]);
    HH_PREFETCH(&_fnei[vspl->flclw]);
  }
  if (const Vsplit* vspl = vsplit_at(d2); vspl && vspl->flclw < _faces.num()) {
    const int f = vspl->flclw;
    for (const int w : _faces[f].wedges) HH_PREFETCH(&_wedges[w]);
    for (const int fn : _fnei[f].faces) {
      if (fn < 0) continue;
      HH_PREFETCH(&_faces[fn]);
      HH_PREFETCH(&_fnei[fn]);
    }
  }
  if (const Vsplit* vspl = vsplit_at(d3); vspl && vspl->flclw < _faces.num()) {
    const int f = vspl->flclw;
    for (const int fn : _fnei[f].faces) {
      if (fn < 0) continue;
      for (const int w : _faces[fn].wedges) HH_PREFETCH(&_wedges[w]);
    }
    const int vs_index = (vspl->code & Vsplit::VSINDEX_MASK) >> Vsplit::VSINDEX_SHIFT;
    HH_PREFETCH(&_vertices[_wedges[_faces[f].wedges[vs_index]].vertex]);
  }
}

bool PMeshIter::next_ancestry(Ancestry* ancestry) {
  prefetch_vsplits(true);
  const Vsplit* vspl = _pmrs.next_vsplit();
  if (!vspl) return false;
  apply_vsplit(*vspl, rstream()._info, ancestry);
  return true;
}

bool PMeshIter::prev() {
  prefetch_vsplits(false);
  const Vsplit* vspl = _pmrs.prev_vsplit();
  if (!vspl) return false;
  undo_vsplit(*vspl, rstream()._info);
  return true;
}

bool PMeshIter::goto_nvertices_ancestry(int nvertices, Ancestry* ancestry) {
  // If have PM and about to go to full mesh, reserve.
  if (_pmrs._pm) {
    const PMesh& pm = *_pmrs._pm;
    if (nvertices >= pm._info._full_nvertices) {
      _vertices.reserve(pm._info._full_nvertices);
      _wedges.reserve(pm._info._full_nwedges);
      _faces.reserve(pm._info._full_nfaces);
    }
  }
  for (;;) {
    const int cn = _vertices.num();
    if (cn < nvertices) {
      if (!next_ancestry(ancestry)) return false;
    } else if (cn > nvertices) {
      assertx(!ancestry);
      if (!prev()) return false;
    } else {
      break;
    }
  }
  return true;
}

bool PMeshIter::goto_nfaces_ancestry(int nfaces, Ancestry* ancestry) {
  // If have PM and about to go to full mesh, reserve.
  if (_pmrs._pm) {
    const PMesh& pm = *_pmrs._pm;
    if (nfaces >= pm._info._full_nfaces) {
      _vertices.reserve(pm._info._full_nvertices);
      _wedges.reserve(pm._info._full_nwedges);
      _faces.reserve(pm._info._full_nfaces);
    }
  }
  if (_faces.num() < nfaces) {
    while (_faces.num() < nfaces - 1) {
      if (!next_ancestry(ancestry)) return false;
    }
    if (_faces.num() == nfaces - 1) {
      // Avoid over-shooting since may not be reversible, so peek at next vsplit and apply it if it adds only 1 face.
      const Vsplit* pvspl = _pmrs.peek_next_vsplit();
      if (pvspl && !pvspl->adds_two_faces()) {
        assertx(next_ancestry(ancestry));
        assertx(_faces.num() == nfaces);
      }
    }
  } else if (_faces.num() > nfaces) {
    assertx(!ancestry);
    while (_faces.num() > nfaces) {
      if (!prev()) return false;
    }
    // Favor (nfaces - 1) over (nfaces + 1).
  }
  return true;
}

// *** Geomorph

bool Geomorph::construct(PMeshIter& pmi, EWant want, int num) {
  // Note that this construction is not identical to that in Filterprog.cpp, at least for wedges,
  //  since Filterprog.cpp records for each final wedge its original wid
  //  in M^c, or 0 if the wedge was introduced subsequently.
  // However, a newly added wedge introduced in M^j, j > c, can have further descendants in M^k, k > j,
  //  with different attributes, and these perhaps should be morphed (between their original values in
  //  j and their final values in k).
  // They are morphed here but not in Filterprog.cpp.
  // 1997-05-16: this is the reason why we didn't let the Ancestry class contain ancestry relations (and record the
  // attributes of M^c): we would be missing the original attributes of an orphan wedge introduced in M^j that was
  // subsequently changed.  The only solution is to carry the attributes explicitly as is currently done,
  // or to allocate a separate array to record the attributes of orphan wedges when they are first created,
  // which does not seem so nice.
  bool ret = true;
  assertx(_vertices.empty() && _vgattribs.empty() && _wgattribs.empty());
  // Initialize ancestry to current attributes (identity).
  // Optimize: could reserve final size for arrays.
  Ancestry ancestry;
  ancestry._vancestry.init(pmi._vertices.num());
  for_int(v, ancestry._vancestry.num()) ancestry._vancestry[v] = pmi._vertices[v].attrib;
  ancestry._wancestry.init(pmi._wedges.num());
  for_int(w, ancestry._wancestry.num()) ancestry._wancestry[w] = pmi._wedges[w].attrib;
  // Perform vsplits.
  switch (want) {
    case EWant::vsplits:
      for_int(i, num) {
        if (!pmi.next_ancestry(&ancestry)) {
          ret = false;
          break;
        }
      }
      break;
    case EWant::nfaces:
      assertx(num >= pmi._faces.num());
      if (!pmi.goto_nfaces_ancestry(num, &ancestry)) ret = false;
      break;
    case EWant::nvertices:
      assertx(num >= pmi._vertices.num());
      if (!pmi.goto_nvertices_ancestry(num, &ancestry)) ret = false;
      break;
    default: assertnever("");
  }
  // Grab the final mesh.
  implicit_cast<WMesh&>(*this) = pmi;  // Copy pmi::AWMesh to this->WMesh.
  ASSERTX(_vertices.num() == ancestry._vancestry.num());
  ASSERTX(_wedges.num() == ancestry._wancestry.num());
  // Fill attribute arrays _vattribs and _wattribs.
  {
    int nv = 0;
    for_int(v, ancestry._vancestry.num()) {
      if (std::is_neq(compare(ancestry._vancestry[v], _vertices[v].attrib))) nv++;
    }
    _vgattribs.init(nv);
    nv = 0;
    for_int(v, ancestry._vancestry.num()) {
      if (std::is_eq(compare(ancestry._vancestry[v], _vertices[v].attrib))) continue;
      _vgattribs[nv].vertex = v;
      _vgattribs[nv].attribs[0] = ancestry._vancestry[v];
      _vgattribs[nv].attribs[1] = _vertices[v].attrib;
      nv++;
    }
    assertx(nv == _vgattribs.num());
  }
  {
    int nw = 0;
    for_int(w, ancestry._wancestry.num()) {
      if (std::is_neq(compare(ancestry._wancestry[w], _wedges[w].attrib))) nw++;
    }
    _wgattribs.init(nw);
    nw = 0;
    for_int(w, ancestry._wancestry.num()) {
      if (std::is_eq(compare(ancestry._wancestry[w], _wedges[w].attrib))) continue;
      _wgattribs[nw].wedge = w;
      _wgattribs[nw].attribs[0] = ancestry._wancestry[w];
      _wgattribs[nw].attribs[1] = _wedges[w].attrib;
      nw++;
    }
    assertx(nw == _wgattribs.num());
  }
  return ret;
}

bool Geomorph::construct_next(PMeshIter& pmi, int nvsplits) { return construct(pmi, EWant::vsplits, nvsplits); }

bool Geomorph::construct_goto_nvertices(PMeshIter& pmi, int nvertices) {
  return construct(pmi, EWant::nvertices, nvertices);
}

bool Geomorph::construct_goto_nfaces(PMeshIter& pmi, int nfaces) { return construct(pmi, EWant::nfaces, nfaces); }

void Geomorph::evaluate(float alpha) {
  assertx(alpha >= 0.f && alpha < 1.f);
  const float frac1 = 1.f - alpha;
  for (const PmVertexAttribG& ag : _vgattribs)
    interp(_vertices[ag.vertex].attrib, ag.attribs[0], ag.attribs[1], frac1);
  for (const PmWedgeAttribG& ag : _wgattribs) interp(_wedges[ag.wedge].attrib, ag.attribs[0], ag.attribs[1], frac1);
}

// *** SMesh

SMesh::SMesh(const WMesh& wmesh)
    : _materials(wmesh._materials), _vertices(wmesh._wedges.num()), _faces(wmesh._faces.num()) {
  for_int(v, _vertices.num()) {
    const int ov = wmesh._wedges[v].vertex;
    _vertices[v].attrib.v = wmesh._vertices[ov].attrib;
    _vertices[v].attrib.w = wmesh._wedges[v].attrib;
  }
  for_int(f, _faces.num()) {
    for_int(j, 3) _faces[f].vertices[j] = wmesh._faces[f].wedges[j];
    _faces[f].attrib = wmesh._faces[f].attrib;
  }
}

GMesh SMesh::extract_gmesh(int has_rgb, int has_uv) const {
  GMesh gmesh;
  string str;
  for_int(v, _vertices.num()) {
    Vertex gv = gmesh.create_vertex();
    ASSERTX(gmesh.vertex_id(gv) == v + 1);
    gmesh.set_point(gv, _vertices[v].attrib.v.point);
    gmesh.update_string(gv, "normal", csform_vec(str, _vertices[v].attrib.w.normal));
    if (has_rgb) gmesh.update_string(gv, "rgb", csform_vec(str, _vertices[v].attrib.w.rgb));
    if (has_uv) gmesh.update_string(gv, "uv", csform_vec(str, _vertices[v].attrib.w.uv));
  }
  Array<Vertex> gva;
  for_int(f, _faces.num()) {
    gva.init(0);
    for_int(j, 3) {
      const int v = _faces[f].vertices[j];
      gva.push(gmesh.id_vertex(v + 1));
    }
    Face gf = gmesh.create_face(gva);
    const int matid = _faces[f].attrib.matid & ~AWMesh::k_Face_visited_mask;
    gmesh.set_string(gf, _materials.get(matid).c_str());
  }
  return gmesh;
}

// *** SGeomorph

SGeomorph::SGeomorph(const Geomorph& geomorph) : SMesh(geomorph) {
  Array<int> mvmodif(geomorph._vertices.num(), k_undefined);
  Array<int> mwmodif(geomorph._wedges.num(), k_undefined);
  for_int(ovi, geomorph._vgattribs.num()) mvmodif[geomorph._vgattribs[ovi].vertex] = ovi;
  for_int(owi, geomorph._wgattribs.num()) mwmodif[geomorph._wgattribs[owi].wedge] = owi;
  for_int(ow, geomorph._wedges.num()) {
    const int ov = geomorph._wedges[ow].vertex;
    const int ovi = mvmodif[ov];
    const int owi = mwmodif[ow];
    if (ovi == k_undefined && owi == k_undefined) continue;
    const int gnum = _vgattribs.add(1);
    _vgattribs[gnum].vertex = ow;
    for_int(a, 2) {
      _vgattribs[gnum].attribs[a].v =
          (ovi != k_undefined ? geomorph._vgattribs[ovi].attribs[a] : geomorph._vertices[ov].attrib);
      _vgattribs[gnum].attribs[a].w =
          (owi != k_undefined ? geomorph._wgattribs[owi].attribs[a] : geomorph._wedges[ow].attrib);
    }
  }
  _vgattribs.shrink_to_fit();
}

void SGeomorph::evaluate(float alpha) {
  assertx(alpha >= 0.f && alpha < 1.f);
  const float frac1 = 1.f - alpha;
  for (const PmSVertexAttribG& ag : _vgattribs)
    interp(_vertices[ag.vertex].attrib, ag.attribs[0], ag.attribs[1], frac1);
}

GMesh SGeomorph::extract_gmesh(int has_rgb, int has_uv) const {
  GMesh gmesh = SMesh::extract_gmesh(has_rgb, has_uv);
  Array<int> mvvg(_vertices.num(), -1);
  for_int(vg, _vgattribs.num()) mvvg[_vgattribs[vg].vertex] = vg;
  string str;
  for_int(v, _vertices.num()) {
    Vertex gv = gmesh.id_vertex(v + 1);
    const int vg = mvvg[v];
    if (vg >= 0) assertx(_vgattribs[vg].vertex == v);
    const PmSVertexAttrib& va0 = vg < 0 ? _vertices[v].attrib : _vgattribs[vg].attribs[0];
    const Point& opos = va0.v.point;
    gmesh.update_string(gv, "Opos", csform_vec(str, opos));
    const Vector& onor = va0.w.normal;
    gmesh.update_string(gv, "Onormal", csform_vec(str, onor));
    if (has_rgb) {
      const A3dColor& col = va0.w.rgb;
      gmesh.update_string(gv, "Orgb", csform_vec(str, col));
    }
    if (has_uv) {
      const Uv& uv = va0.w.uv;
      gmesh.update_string(gv, "Ouv", csform_vec(str, uv));
    }
  }
  return gmesh;
}

}  // namespace hh
