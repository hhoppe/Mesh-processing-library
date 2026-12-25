// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/SrMesh.h"

#include <sstream>  // std::stringstream

#include "libHh/GMesh.h"
#include "libHh/PMesh.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Timer.h"
using namespace hh;

namespace {

constexpr int k_large_matid = 40'000;  // It exceeds the range of a short.
constexpr int k_grid_size = 4;         // The base mesh is a grid of 4 x 4 vertices, over the square [0, 3] x [0, 3].

// Return a grid of triangles with two materials.
AWMesh create_base_mesh() {
  WMesh mesh;
  mesh._materials.set(0, "matid=0");
  mesh._materials.set(k_large_matid, sform("matid=%d", k_large_matid));
  const int n = k_grid_size;
  for_int(y, n) for_int(x, n) {
    mesh._vertices.push(PmVertex{{Point(float(x), float(y), 0.f)}});
    mesh._wedges.push(PmWedge{y * n + x, {Vector(0.f, 0.f, 1.f), A3dColor(0.f, 0.f, 0.f), Uv(0.f, 0.f)}});
  }
  for_int(y, n - 1) for_int(x, n - 1) {
    const int v = y * n + x, matid = x == 0 ? k_large_matid : 0;
    mesh._faces.push(PmFace{V(v, v + 1, v + n + 1), {matid}});
    mesh._faces.push(PmFace{V(v, v + n + 1, v + n), {matid}});
  }
  return AWMesh(std::move(mesh));
}

const Point& wedge_point(const AWMesh& mesh, int w) { return mesh._vertices[mesh._wedges[w].vertex].attrib.point; }

// Return true if the normal of each face is within 60 degrees of the Z axis.
bool is_height_field(const AWMesh& mesh) {
  return ranges::all_of(mesh._faces, [&](const PmFace& face) {
    const auto& [w0, w1, w2] = face.wedges;
    return ok_normalized(cross(wedge_point(mesh, w0), wedge_point(mesh, w1), wedge_point(mesh, w2)))[2] > 0.5f;
  });
}

// Return a random vertex split of the mesh, in the form required by SrMesh: the vertex vs keeps its position
// (ii == 2), and each vertex has a single wedge.
Vsplit create_vsplit(const AWMesh& mesh, Random& random, float residual) {
  for (;;) {
    const int f0 = random.get_unsigned(mesh._faces.num()), j0 = random.get_unsigned(3);
    const int ws = mesh._faces[f0].wedges[j0], vs = mesh._wedges[ws].vertex;
    const Array<int> faces(mesh.ccw_faces(vs, f0));  // From the most clockwise one if vs is on a boundary.
    const int n = faces.num();
    const bool boundary = mesh.is_boundary(vs, f0);
    // The new vertex vt takes the faces[first .. first + count - 1] (modulo n).
    const int first = random.get_unsigned(n), count = 1 + random.get_unsigned(n);
    if (count == n || (boundary && first + count > n)) continue;  // Vertex vs must keep some face.
    const bool has_flccw = !boundary || first + count < n, has_frclw = !boundary || first > 0;
    const bool two_faces = has_frclw || random.unif() < 0.5f;
    Vsplit vspl{};
    vspl.flclw = faces[(first + count - 1) % n];
    vspl.vlr_offset1 = short(two_faces ? count + 1 : 1);
    unsigned code = mesh.get_jvf(vs, vspl.flclw) << Vsplit::VSINDEX_SHIFT;
    code |= 2u << Vsplit::II_SHIFT;
    code |= Vsplit::T_LSAME | Vsplit::T_RSAME;
    if (has_flccw) code |= Vsplit::S_LSAME;
    if (has_frclw || !two_faces) code |= Vsplit::S_RSAME;
    if (two_faces) code |= Vsplit::S_CSAME | Vsplit::T_CSAME;
    vspl.code = narrow_cast<ushort>(code);
    // Move vt toward the center of its faces, with a small random displacement.
    const auto random_vector = [&] {
      Vector vec;
      for_int(c, 3) vec[c] = (random.unif() - 0.5f) * 0.1f;
      return vec;
    };
    Vector sum(0.f, 0.f, 0.f);
    for_int(i, count) {
      for (const int w : mesh._faces[faces[(first + i) % n]].wedges)
        sum += wedge_point(mesh, w) - wedge_point(mesh, ws);
    }
    vspl.vad_large.dpoint = sum / float(count * 3) + random_vector();
    vspl.vad_small.dpoint = Vector(0.f, 0.f, 0.f);
    const Vector& normal = mesh._wedges[ws].attrib.normal;
    const Vector dnormal = normalized(normal + random_vector()) - normal;
    vspl.ar_wad.push(PmWedgeAttribD{dnormal, A3dColor(0.f, 0.f, 0.f), Uv(0.f, 0.f)});
    vspl.resid_uni = residual;
    vspl.resid_dir = residual;
    return vspl;
  }
}

// Create a progressive mesh by applying random vertex splits, with decreasing residual errors.
void create_pmesh(PMesh& pmesh, int num_vsplits) {
  Random random(1);
  AWMesh mesh = create_base_mesh();
  pmesh._base_mesh = mesh;
  pmesh._info = PMeshInfo{};
  pmesh._info._has_resid = true;
  int num_single = 0;
  while (pmesh._vsplits.num() < num_vsplits) {
    const float residual = 0.2f * float(num_vsplits - pmesh._vsplits.num()) / float(num_vsplits);
    const Vsplit vspl = create_vsplit(mesh, random, residual);
    assertx(vspl.expected_wad_num(pmesh._info) == 1);
    AWMesh new_mesh = mesh;
    new_mesh.apply_vsplit_private(vspl, pmesh._info);
    if (!is_height_field(new_mesh)) continue;
    mesh = std::move(new_mesh);
    num_single += vspl.vlr_offset1 == 1;
    pmesh._vsplits.push(vspl);
  }
  mesh.ok();
  assertx(mesh._wedges.num() == mesh._vertices.num());
  pmesh._info._tot_nvsplits = num_vsplits;
  pmesh._info._full_nvertices = mesh._vertices.num();
  pmesh._info._full_nwedges = mesh._wedges.num();
  pmesh._info._full_nfaces = mesh._faces.num();
  pmesh._info._full_bbox = Bbox{mesh._vertices | views::transform([](auto& v) { return v.attrib.point; })};
  SHOW(num_single, mesh._vertices.num(), mesh._faces.num());
}

// Return a description of the faces (the points, normals, and materials) that is independent of all orderings.
Array<string> describe(const GMesh& mesh) {
  Array<string> descriptions;
  for (Face f : mesh.faces()) {
    Array<string> corners;
    for (Vertex v : mesh.vertices(f)) {
      const Point& p = mesh.point(v);
      Vector normal;
      assertx(parse_key_vec(mesh.get_string(v), "normal", normal));
      corners.push(sform("(%.9g %.9g %.9g  %.4f %.4f %.4f)", p[0], p[1], p[2], normal[0], normal[1], normal[2]));
    }
    ranges::rotate(corners, ranges::min_element(corners));  // The orientation is preserved.
    descriptions.push(corners[0] + corners[1] + corners[2] + assertx(mesh.get_string(f)));
  }
  sort(descriptions);
  return descriptions;
}

// Return a view from the eye point, looking down (or up) along the Z axis, with a field of view of slope 0.5.
SrViewParams create_view(const Point& eye, bool down, float screen_thresh) {
  SrViewParams view;
  const Vector dir(0.f, 0.f, down ? -1.f : 1.f), left(0.f, 1.f, 0.f);
  view.set_frame(Frame(dir, left, cross(dir, left), eye));
  view.set_zooms(twice(0.5f));
  view.set_screen_thresh(screen_thresh);
  return view;
}

// Adapt the mesh to the view until it no longer changes.
void adapt(SrMesh& srmesh, const SrViewParams& view) {
  srmesh.set_view_params(view);
  for_int(i, 1000) {
    srmesh.adapt_refinement();
    srmesh.ok();
    if (!srmesh.is_still_adapting() && !srmesh.is_still_morphing()) return;
  }
  assertnever("The adaptation does not terminate");
}

void test_srmesh() {
  PMesh pmesh;
  create_pmesh(pmesh, 100);
  // The reference results.
  PMeshRStream pmrs(pmesh);
  PMeshIter pmi(pmrs);
  const Array<string> coarse = describe(pmi.extract_gmesh());
  while (pmi.next()) {
  }
  const Array<string> fine = describe(pmi.extract_gmesh());

  SrMesh srmesh;
  PMeshRStream pmrs2(pmesh);
  srmesh.read_pm(pmrs2);
  const auto is_coarse = [&] { return describe(srmesh.extract_gmesh()) == coarse; };
  const auto is_fine = [&] { return describe(srmesh.extract_gmesh()) == fine; };
  srmesh.ok();
  assertx(is_coarse());
  assertx(srmesh.num_active_vertices() == pmesh._base_mesh._vertices.num());
  assertx(srmesh.get_bbox() == pmesh._info._full_bbox);
  for_int(i, 2) {
    srmesh.fully_refine();
    srmesh.ok();
    assertx(is_fine());
    assertx(srmesh.num_active_vertices() == pmesh._info._full_nvertices);
    srmesh.fully_coarsen();
    srmesh.ok();
    assertx(is_coarse());
  }

  // Write and read the SRM format.
  std::stringstream ss;
  srmesh.write_srm(ss);
  const string srm = ss.str();
  {
    SrMesh srmesh2;
    srmesh2.read_srm(ss);
    srmesh2.ok();
    assertx(describe(srmesh2.extract_gmesh()) == coarse);
    srmesh2.fully_refine();
    assertx(describe(srmesh2.extract_gmesh()) == fine);
    srmesh2.fully_coarsen();
    std::stringstream ss2;
    srmesh2.write_srm(ss2);
    assertx(ss2.str() == srm);
  }

  // View-dependent refinement.
  const Point above(1.5f, 1.5f, 10.f), below(1.5f, 1.5f, -10.f);
  const SrViewParams view_all = create_view(above, true, 0.f);
  const SrViewParams view_coarse = create_view(above, true, 1.f);
  const int num_coarse = coarse.num(), num_fine = fine.num();
  adapt(srmesh, view_all);
  assertx(is_fine());
  int prev_num = num_fine;
  for (const float screen_thresh : {0.01f, 0.02f, 0.03f}) {  // The number of faces decreases with the tolerance.
    adapt(srmesh, create_view(above, true, screen_thresh));
    const int num = srmesh.num_active_faces();
    assertx(num > num_coarse && num < prev_num);
    prev_num = num;
  }
  adapt(srmesh, view_coarse);
  assertx(is_coarse());
  adapt(srmesh, view_all);
  adapt(srmesh, create_view(above, false, 0.f));  // The mesh is behind the viewer.
  assertx(is_coarse());
  adapt(srmesh, view_all);
  adapt(srmesh, create_view(below, false, 0.f));  // All the faces are backfacing.
  assertx(is_coarse());
  adapt(srmesh, create_view(above + Vector(5.f, 0.f, 0.f), true, 0.f));  // Only the half x > 1.5 is visible.
  assertx(srmesh.num_active_faces() > num_coarse && srmesh.num_active_faces() < num_fine);
  adapt(srmesh, view_coarse);

  // Geomorphs over time.
  srmesh.set_refine_morph_time(4);
  srmesh.set_coarsen_morph_time(4);
  srmesh.set_view_params(view_all);
  srmesh.adapt_refinement();
  assertx(srmesh.num_vertices_refine_morphing() > 0 && !is_fine());
  adapt(srmesh, view_all);
  assertx(is_fine());
  srmesh.set_view_params(view_coarse);
  srmesh.adapt_refinement();
  assertx(srmesh.num_vertices_coarsen_morphing() > 0 && !is_coarse());
  adapt(srmesh, view_coarse);
  assertx(is_coarse());
  srmesh.set_refine_morph_time(0);
  srmesh.set_coarsen_morph_time(0);

  // A geomorph between two views: each vertex has a position in the coarse mesh ("Opos") and one in the fine mesh.
  SrGeomorphInfo geoinfo;
  srmesh.set_view_params(view_all);
  srmesh.construct_geomorph(geoinfo);
  const GMesh gmesh = srmesh.extract_gmesh(geoinfo);
  assertx(describe(gmesh) == fine);
  int num_moving = 0;
  for (Vertex v : gmesh.vertices()) {
    Point old_point;
    assertx(parse_key_vec(gmesh.get_string(v), "Opos", old_point));
    assertx(ranges::any_of(pmesh._base_mesh._vertices, [&](const auto& v2) { return v2.attrib.point == old_point; }));
    num_moving += gmesh.point(v) != old_point;
  }
  assertx(num_moving > 0 && num_moving <= pmesh._vsplits.num());
}

}  // namespace

int main() {
  my_setenv("SHOW_STATS", "-2");
  Timer::set_show_times(-1);
  test_srmesh();
}
