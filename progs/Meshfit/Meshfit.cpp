// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include <cstring>  // strcmp() etc.

#include "libHh/A3dStream.h"
#include "libHh/Args.h"
#include "libHh/Array.h"
#include "libHh/ArrayOp.h"  // median()
#include "libHh/Bbox.h"
#include "libHh/BinarySearch.h"
#include "libHh/Facedistance.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"  // dihedral_angle_cos()
#include "libHh/Lls.h"
#include "libHh/Map.h"
#include "libHh/MathOp.h"
#include "libHh/MeshOp.h"
#include "libHh/MeshSearch.h"
#include "libHh/NonlinearOptimization.h"
#include "libHh/Parallel.h"
#include "libHh/Ply.h"
#include "libHh/PointSpatial.h"
#include "libHh/PointsInput.h"
#include "libHh/Polygon.h"
#include "libHh/Principal.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Set.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"
#include "libHh/TriangleBvh.h"
#include "libHh/Vector4.h"
#include "progs/MeshToPm/MeshSimplifier.h"
using namespace hh;

namespace {

// To improve use in geometry image fitting:
//  - possibly switch from acos(dot()) to angvec(), for dih energy etc.
//  - add springs on both diagonals on quads?

// Notes:
//  Could check dihedral(starbar) instead of dihedral(star) using GetEdgeRing() ->vertices

auto gather_vertex_ring(const GMesh& mesh, Vertex v) {
  Array<const Point*> wa;
  Vertex w = mesh.most_clw_vertex(v), wf = w;
  for (;;) {
    wa.push(&mesh.point(w));
    w = mesh.ccw_vertex(v, w);
    if (!w || w == wf) break;
  }
  if (w) wa.push(&mesh.point(w));
  return wa;
}

auto gather_edge_ring(const GMesh& mesh, Edge e) {
  Array<const Point*> wa;
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  // Current Mesh implementation boundary Edge direction.
  if (mesh.is_boundary(e)) assertx(mesh.most_clw_vertex(v2) != v1);
  Vertex cv = v2;  // Current vertex for rotation.
  if (!mesh.is_boundary(e) && mesh.is_boundary(v1)) cv = v1;
  Vertex ov = mesh.opp_vertex(cv, e);  // Other vertex of rotation (v1 or v2).
  Vertex w = mesh.most_clw_vertex(cv);
  if (w == ov) w = mesh.clw_vertex(cv, w), assertx(!mesh.is_boundary(cv));
  Vertex wf = assertx(w);
  for (;;) {
    wa.push(&mesh.point(w));
    Vertex w2 = mesh.ccw_vertex(cv, w);
    if (w2 == ov) {
      ov = cv;
      cv = w2;
      w2 = mesh.ccw_vertex(cv, w);
    }
    w = w2;
    if (!w || w == wf) break;
  }
  if (w == wf) wa.push(&mesh.point(w));
  assertx(wa.num() >= (wa[0] == wa.last() ? 4 : 2));
  return wa;
}

float min_local_dihedral(CArrayView<const Point*> wa, const Point& newp) {
  const int nw = wa.num();
  assertx(nw > 1);
  const bool open = wa[0] != wa[nw - 1];
  float mindic = 2.f;
  for_intL(i, 1, nw - open) {
    int i1 = i + 1;
    if (i1 == nw) i1 = 1;
    const float dic = dihedral_angle_cos(newp, *wa[i], *wa[i - 1], *wa[i1]);
    mindic = min(mindic, dic);
  }
  return mindic;
}

float min_dihedral_about_vertex(const GMesh& mesh, Vertex v) {
  const Array<const Point*> wa = gather_vertex_ring(mesh, v);
  return min_local_dihedral(wa, mesh.point(v));
}

class DataPts {
 public:
  void enter(const Point& p) {
    co.push(p);
    cmf.push(nullptr);
    clp.add(1);
  }
  void clear() {
    co.clear();
    nor.clear();
    cmf.clear();
    clp.clear();
  }
  void ok() const;
  Array<Point> co;
  Array<Vector> nor;  // Empty, or the normal of each point, whose magnitude may express a confidence.
  Array<Face> cmf;
  Array<Point> clp;  // Here, clp[i] is only defined if cmf[i].
};

// The points projecting onto a face (typically fewer than a dozen), without heap allocation for up to 8 points.
using SetInt = InlinedSet<int, 8>;
HH_SACABLE(SetInt);
HH_SAC_ALLOCATE_CD_FUNC(Mesh::MFace, SetInt, f_setpts);

GMesh mesh;
DataPts pt;

float spring = 0.f;
float spbf = 1.f;
// The vertex springs, split vertex springs, and normal springs below are only used in fgfit.
// A vertex spring, on mag2(v - average(neighbors of v)), penalizes bending rather than size; on the boundary, the
// neighbors are the two adjacent boundary vertices.
float vspring = 0.f;
// The split vertex springs divide the vector h = v - average(neighbors of v) of a vertex spring into its component
// along the vertex normal n, which measures bending, and its tangential remainder, which measures the
// parameterization: bspring * dot(n, h)^2 + tspring * (mag2(h) - dot(n, h)^2).  With bspring == tspring, this is a
// vertex spring of that weight.  A smaller tspring lets the vertices slide along the surface to fit sharper detail,
// but if it is too small (bspring / 16 on two surface reconstructions, Dec 2026), the surface folds.
float bspring = 0.f;
float tspring = 0.f;
float outlierlayer = 5.f;  // In -postfit, remove the points beyond this many local layer thicknesses (0: none).
// A normal spring, on each edge of a face, penalizes the component of the edge along the sum s of the normals of the
// points projecting onto the face: mag(s) * dot(normalized(s), edge)^2.  It is a spring along the data normal only.
float nspring = 0.f;
float dihfac = 0.f;
float dihpower = 3.f;
int restrictfproject = 0;  // 0 = never, 1 = first_iter, 2 = always.
float fliter = 1.f;
float crep = 1e-5f;
float crbf = 3.f;
bool boundaryfixed = false;
bool nooutput = false;
bool toply = false;
int verb = 1;
float feswaasym = .01f;
// Number of edges whose operations stoc tries concurrently.  The operations are cheaper than in Subdivfit, so larger
// batches better amortize their parallel scheduling.
int batch = 128;
// After an operation, extent of the edges near the vertices it moved that return to ecand.  Over 10 seeds of the
// mannequin and distcap reconstructions, -batch 128 -affect 2 changed the final energy by +0.2% (t = 0.9) and -1.5%
// (t = -3.7) relative to the former sequential algorithm, in 33% less time.
int affect = 2;

WSA3dStream oa3d{std::cout};
const int sdebug = getenv_int("MESHFIT_DEBUG");  // 0, 1, or 2.

// The optimization operates in the original coordinates.  The frame to the unit cube is used for spatial queries, and
// its scale defines the units of the parameters crep and do_outlierdelete(): they are relative to the object size.
Frame xform;  // Original mesh + pts -> mesh + pts in the unit cube.
float xform_scale = 0.f;
Bbox<float, 3> gbbox;  // Bounding box of the original mesh + pts.

enum EOperation { OP_ecol, OP_espl, OP_eswa, OP_NUM };
const Vec<string, OP_NUM> op_name = {"ecol", "espl", "eswa"};
enum EResult { R_success, R_energy, R_dih, R_illegal, R_NUM };
const Vec<string, R_NUM> op_result_name = {"success", "positive_energy", "bad_dihedral", "illegal_move"};

struct S_op_stat {
  Vec<int, OP_NUM> na, ns;
  Vec<int, R_NUM> nor;
  int notswaps;
} op_stat;

constexpr float k_gim_diagonal_factor = 1.0f;  // Was 1.1f.
constexpr bool k_simp96 = true;                // Improvements.
constexpr float k_mincos = -1.f / 3.f;         // Equals cos(109.471 degrees), the tetrahedral angle.
constexpr auto k_spring_sched = V(1e-2f, 1e-3f, 1e-4f, 1e-8f);
constexpr int k_max_gfit_iter = 30;
// For -fgfit 0, the L-BFGS optimization stops when the energy decreases by less than this fraction over the last
// k_fgfit_window iterations.  On 20 surface reconstructions (Nov 2026), it stopped after 33 to 146 evaluations (57 on
// average), and the final energies of -reconstruct matched those obtained after a converged fgfit, within the noise
// of the stochastic simplification; tolerances of 3e-3 and 1e-3 were no better.  In contrast, a fixed budget of 50
// evaluations was too few for some meshes.
constexpr double k_fgfit_min_relative_decrease = 1e-2;
constexpr int k_fgfit_window = 10;
constexpr int k_max_fgfit_neval = 300;

// The optimizer begins with a line search whose initial step has unit length, measured over its entire vector of
// coordinates of all n vertices.  If the gradient is roughly uniform, the average displacement of a vertex is
// therefore proportional to 1 / sqrt(n).  For roughly uniform triangles on a surface of given area, the average edge
// length is also proportional to 1 / sqrt(n).  Consequently, this first step displaces the vertices by a fixed
// fraction of the average edge length, irrespective of n.  This edge length argument seems to obviate the need to
// explicitly account for mesh density in the scale factor below.
// (For k_fgfit_scale == 1, that fraction is about 0.8 on the mannequin, for both n == 7836 and n == 689.)
// The optimizer has no parameter for this step length, so we instead scale the coordinates that it sees: the step
// becomes 1 / k_fgfit_scale of the size of the object.
// A larger factor reduces the energy of short runs on coarse meshes, and avoids line search failures caused by points
// left projecting onto the wrong faces.  Values from 10 to 10'000 are within a few percent of each other.
constexpr double k_fgfit_scale = 10.;
std::optional<WFile> wf_record;
float gdiam;
Bary dummy_bary;
bool have_quads = false;

Set<Edge> ecand;  // Set of candidate edges in stoc.

// *** DataPts

float project_point(const Point& p, Face f, Bary& ret_bary, Point& ret_clp);

void DataPts::ok() const {
  HH_DTIMER("__pt_ok");
  for_int(i, co.num()) {
    Face f = assertx(cmf[i]);
    mesh.valid(f);
    assertx(f_setpts(f).contains(i));
    Point tclp;
    project_point(co[i], f, dummy_bary, tclp);
    assertx(dist2(tclp, clp[i]) * square(xform_scale) < 1e-10f);
  }
}

// *** utility

void compute_xform() {
  gbbox = Bbox{concatenate(pt.co, mesh.vertices() | views::transform([&](Vertex v) { return mesh.point(v); }))};
  gdiam = gbbox.max_side();
  xform = gbbox.get_frame_to_small_cube();
  xform_scale = xform[0, 0];
  if (verb >= 2) showdf("Spatial xform: %s", FrameIO::create_string(ObjectFrame{xform, 1}).c_str());
}

int get_nbv() {
  int nbv = 0;
  for (Vertex v : mesh.vertices())
    if (mesh.is_boundary(v)) nbv++;
  return nbv;
}

float spring_energy(Vertex v1, Vertex v2) {
  return dist2(mesh.point(v1), mesh.point(v2)) * (mesh.is_boundary(mesh.edge(v1, v2)) ? spring * spbf : spring);
}

float spring_energy(Edge e) {
  return dist2(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e))) *
         (mesh.is_boundary(e) ? spring * spbf : spring);
}

Vertex edge_face_opp_vertex(Edge e, Face f) {
  if (mesh.is_triangle(f)) return mesh.opp_vertex(e, f);
  assertx(k_gim_diagonal_factor == 1.f);
  Vertex v1 = mesh.vertex1(e);
  Vertex v2 = mesh.vertex2(e);
  if (f == mesh.face2(e)) std::swap(v1, v2);
  assertx(mesh.ccw_vertex(f, v1) == v2);
  Vertex v2o = mesh.ccw_vertex(f, v2);
  Vertex v1o = mesh.clw_vertex(f, v1);
  // Ideally, test should be based on vertex ordering within face
  //  to break tie correctly if diagonal distances are exactly equal.
  return dist2(mesh.point(v1), mesh.point(v2o)) < dist2(mesh.point(v2), mesh.point(v1o)) ? v2o : v1o;
}

float edge_dihedral_energy(const Point& p1, const Point& p2, const Point& ps1, const Point& ps2) {
  const float angcos = dihedral_angle_cos(p1, p2, ps1, ps2);
  // Here, ang is the unsigned angle away from planarity (range 0 .. TAU / 2).
  const float ang = angcos < -1.f ? TAU / 2 : std::acos(angcos);
  HH_SSTAT(Sang, ang);
  return pow(ang, dihpower) * dihfac;
}

float edge_dihedral_energy(Edge e) {
  if (mesh.is_boundary(e)) return 0.f;
  Vertex vs1 = edge_face_opp_vertex(e, mesh.face1(e));
  Vertex vs2 = edge_face_opp_vertex(e, mesh.face2(e));
  return edge_dihedral_energy(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e)), mesh.point(vs1),
                              mesh.point(vs2));
}

double get_edis() {
  double edis = 0.;
  for_int(i, pt.co.num()) edis += dist2(pt.co[i], pt.clp[i]);
  return edis;
}

// Calls func(w) for each neighbor w of v that enters its vertex spring.
template <typename Func> void for_vspring_neighbors(Vertex v, Func func) {
  if (mesh.is_boundary(v)) {
    func(assertx(mesh.most_clw_vertex(v)));
    func(assertx(mesh.most_ccw_vertex(v)));
  } else {
    for (Vertex w : mesh.vertices(v)) func(w);
  }
}

// Returns v - average(neighbors of v), and the weight 1 / (number of neighbors).
std::pair<Vector, float> vspring_vector(Vertex v) {
  Vector sum(0.f, 0.f, 0.f);
  int num = 0;
  for_vspring_neighbors(v, [&](Vertex w) {
    sum += mesh.point(w) - mesh.point(v);
    num++;
  });
  const float fac = 1.f / num;
  return {sum * -fac, fac};
}

// Optional per-vertex factors on the vertex springs, from the key "vspring_factor" of the input mesh's vertex strings
// (EXPERIMENTAL, Dec 2026: adaptive regularization); vertices without the key have factor 1.
Map<Vertex, float> g_vspring_factor;

float vspring_factor(Vertex v) {
  const float* p = g_vspring_factor.find_ptr(v);
  return p ? *p : 1.f;
}

double get_evspr() {
  if (vspring == 0.f) return 0.;
  double sum = 0.;
  for (Vertex v : mesh.vertices()) sum += vspring_factor(v) * mag2(vspring_vector(v).first);
  return sum * vspring;
}

// During fgfit, the face data normals are frozen at their initial values, so that the energy of the normal springs
// is a smooth (quadratic) function of the vertex positions; otherwise it jumps whenever a point projects onto another
// face, which makes the line searches fail.
Map<Face, Vector> g_frozen_face_nor;

// Returns the sum of the normals of the points projecting onto face f (with vertices va), omitting those of points
// whose normal opposes the face normal, which typically come from the other side of a thin structure.
Vector face_data_normal(Face f, CArrayView<Vertex> va) {
  if (!g_frozen_face_nor.empty()) {
    const Vector* pnor = g_frozen_face_nor.find_ptr(f);
    return pnor ? *pnor : Vector(0.f, 0.f, 0.f);
  }
  Vector sum(0.f, 0.f, 0.f);
  const Vector fnor = cross(mesh.point(va[0]), mesh.point(va[1]), mesh.point(va[2]));
  for (const int pi : f_setpts(f))
    if (dot(pt.nor[pi], fnor) > 0.f) sum += pt.nor[pi];
  return sum;
}

// Calls func(v1, v2, d, w, nor) for each edge (v1, v2) of each face with a data normal nor (unit length), where d is
// the component along nor of the edge vector v2 - v1 and w is its weight, so that its energy is w * d^2.
template <typename Func> void for_nspring_edges(Func func) {
  InlinedArray<Vertex, 4> va;
  for (Face f : mesh.faces()) {
    if (g_frozen_face_nor.empty() ? f_setpts(f).empty() : !g_frozen_face_nor.contains(f)) continue;
    va.clear();
    for (Vertex v : mesh.vertices(f)) va.push(v);
    Vector nor = face_data_normal(f, va);
    const float w = mag(nor);
    if (!w) continue;
    nor /= w;
    for_int(i, va.num()) {
      Vertex v1 = va[i], v2 = va[(i + 1) % va.num()];
      func(v1, v2, dot(nor, mesh.point(v2) - mesh.point(v1)), w * nspring, nor);
    }
  }
}

double get_enspr() {
  if (nspring == 0.f) return 0.;
  double sum = 0.;
  for_nspring_edges([&](Vertex, Vertex, float d, float w, const Vector&) { sum += w * square(d); });
  return sum;
}

double get_eespr() {
  if (spring == 0.f) return 0.;
  double sum = 0.;
  for (Edge e : mesh.edges()) sum += spring_energy(e);
  return sum;
}

// During fgfit, the vertex normals of the split vertex springs are frozen at their initial values, so that their
// energy is a quadratic function of the vertex positions.  Outside of fgfit, they are those of the current mesh.
Map<Vertex, Vector> g_frozen_vertex_nor;

// Returns the normal of v for the split vertex springs: the normalized sum of its area-weighted face normals.
[[nodiscard]] Vector split_spring_normal(Vertex v) {
  if (!g_frozen_vertex_nor.empty()) return g_frozen_vertex_nor.get(v);
  Vector sum(0.f, 0.f, 0.f);
  for (Face f : mesh.faces(v)) {
    const Vec3<Point> triangle = mesh.triangle_points(f);
    sum += cross(triangle[0], triangle[1], triangle[2]);
  }
  sum.normalize();  // A degenerate neighborhood keeps a zero normal, which makes its spring purely tangential.
  return sum;
}

// The energy of the split vertex springs, tspring * mag2(h) + (bspring - tspring) * dot(n, h)^2.
[[nodiscard]] double get_estspr() {
  if (!bspring && !tspring) return 0.;
  double sum = 0.;
  for (Vertex v : mesh.vertices()) {
    const Vector h = vspring_vector(v).first;
    sum += tspring * mag2(h) + (bspring - tspring) * square(dot(split_spring_normal(v), h));
  }
  return sum;
}

// The energy of the edge springs and of the other springs (which are only used in fgfit).
double get_espr() { return get_eespr() + get_evspr() + get_estspr() + get_enspr(); }

double get_edih() {
  if (dihfac == 0.f) return 0.f;
  double edih = 0.;
  for (Edge e : mesh.edges()) edih += edge_dihedral_energy(e);
  return edih;
}

// The representation energy per vertex, whose parameter crep is relative to the object size.
double wcrep() { return double(crep) / square(double(xform_scale)); }

double get_erep() { return wcrep() * (mesh.num_vertices() + get_nbv() * (crbf - 1)); }

double show_energies(const string& s) {
  const double edis = get_edis(), espr = get_espr(), edih = get_edih();
  const double etot = edis + espr + edih;
  if (s != "") showdf("%s F=%-12g S=%-12g D=%-12g T=%-12g\n", s.c_str(), edis, espr, edih, etot);
  return etot;
}

void analyze_mesh(const string& s) {
  const double edis = get_edis(), espr = get_espr(), edih = get_edih();
  const double erep = get_erep();
  const double etot = edis + espr + edih + erep;
  showdf("%-12s: mesh v=%d f=%d e=%d (nbv=%d)\n",  //
         s.c_str(), mesh.num_vertices(), mesh.num_faces(), mesh.num_edges(), get_nbv());
  showdf("  F=%g S=%g D=%g R=%g T=%g\n", edis, espr, edih, erep, etot);
  const float drms = float(sqrt(edis / pt.co.num()));
  float dmax2 = 0.f;
  for_int(i, pt.co.num()) dmax2 = max(dmax2, dist2(pt.co[i], pt.clp[i]));
  const float dmax = my_sqrt(dmax2);
  showdf("  distances: rms=%g (%.3f%%)  max=%g (%.3f%% of bbox)\n",  //
         drms, drms / gdiam * 100, dmax, dmax / gdiam * 100);
}

void push_face_points(Face f, Array<int>& ar_pts) {
  // Note: appends to existing ar_pts array.
  for (const int pi : f_setpts(f)) ar_pts.push(pi);
}

void point_change_face(int i, Face newf) {
  Face oldf = pt.cmf[i];
  if (newf == oldf) return;
  if (oldf) assertx(f_setpts(oldf).remove(i));
  pt.cmf[i] = newf;
  if (newf) f_setpts(newf).enter(i);
}

// Make the face's points project nowhere and remove them from pt.
void remove_face(Face f) {
  const SetInt& set = f_setpts(f);
  while (!set.empty()) point_change_face(*set.begin(), nullptr);
}

void mark_mesh() {
  for (Edge e : mesh.edges()) mesh.set_string(e, mesh.flags(e).flag(GMesh::eflag_sharp) ? "sharp" : nullptr);
}

// *** projection

// Note: for tri  face, bary[0] + bary[1] + bary[2] == 1.f
//       for quad face, bary[3](undefined) == 1.f - bary[0] - bary[1] - bary[2]

float project_point(const Point& p, Face f, Bary& ret_bary, Point& ret_clp) {
  if (!have_quads) {
    const Vec3<Point> triangle = mesh.triangle_points(f);
    const auto proj = project_point_triangle(p, triangle);
    ret_bary = proj.bary, ret_clp = proj.clp;
    return proj.d2;
  }
  Polygon poly;
  mesh.polygon(f, poly);
  if (poly.num() == 3) {
    const auto proj = project_point_triangle(p, poly[0], poly[1], poly[2]);
    ret_bary = proj.bary, ret_clp = proj.clp;
    return proj.d2;
  } else {
    assertx(poly.num() == 4);
    const bool other_diag = dist2(poly[0], poly[2]) > dist2(poly[1], poly[3]) * square(k_gim_diagonal_factor);
    if (other_diag) {
      const Point pp = poly[0];
      poly[0] = poly[1];
      poly[1] = poly[2];
      poly[2] = poly[3];
      poly[3] = pp;
    }
    auto [d0, bary0, clp0] = project_point_triangle(p, poly[0], poly[1], poly[2]);
    const auto [d1, bary1, clp1] = project_point_triangle(p, poly[0], poly[2], poly[3]);
    if (d1 < d0) {
      d0 = d1;
      clp0 = clp1;
      bary0[0] = bary1[0];
      bary0[1] = 0.f;
      bary0[2] = bary1[1];
      const float bary3 = bary1[2];
      assertx(abs(sum<float>(bary0) + bary3 - 1.f) < 1e-6f);
    } else {
      assertx(abs(sum<float>(bary0) - 1.f) < 1e-6f);
    }
    ret_bary = bary0;
    ret_clp = clp0;
    if (other_diag) {
      const float bary3 = 1.f - sum<float>(bary0);
      ret_bary = V(bary3, bary0[0], bary0[1]);
    }
    return d0;
  }
}

float project_point_neighborhood_helper(const Point& p, Face& cf, Bary& ret_bary, Point& ret_clp) {
  if (1 && !have_quads) {
    const float d2 = project_point_neighborhood(mesh, p, cf, ret_bary, ret_clp, false);
    return d2;
  }
  // For now, slow method to re-project on all neighboring faces.
  Set<Face> setfvis;
  setfvis.enter(cf);
  float mind2 = project_point(p, cf, ret_bary, ret_clp);
  for (;;) {
    Face cf0 = cf;
    for (Vertex vv : mesh.vertices(cf)) {
      for (Face f : mesh.faces(vv)) {
        if (!setfvis.add(f)) continue;
        Bary bary;
        Point clp;
        const float d2 = project_point(p, f, bary, clp);
        if (d2 < mind2) {
          mind2 = d2;
          ret_bary = bary;
          ret_clp = clp;
          cf = f;
        }
      }
    }
    if (cf == cf0) break;
  }
  return mind2;
}

// Project all points using a spatial search over the whole mesh.
// The projections of the points are computed in parallel, and then the points are moved among the face point sets.
void project_points_spatially() {
  Array<Face> ar_face(pt.co.num());
  if (!have_quads) {
    // Without allow_local_project, the search ignores any hint face.
    const MeshSearch mesh_search(mesh, {});
    parallel_for({.cycles_per_elem = 2'000}, range(pt.co.num()), [&](const int i) {
      const auto result = mesh_search.search(pt.co[i], nullptr);
      ar_face[i] = result.f;
      pt.clp[i] = result.clp;
    });
  } else {
    // Each quad contributes its two triangles, both associated with the quad face.
    Array<TriangleBvh::Triangle> triangles;
    Polygon poly(4);
    for (Face f : mesh.faces()) {
      if (mesh.is_triangle(f)) {
        triangles.push({mesh.triangle_points(f), f});
      } else {
        mesh.polygon(f, poly);
        assertx(poly.num() == 4);
        if (dist2(poly[0], poly[2]) > dist2(poly[1], poly[3]) * square(k_gim_diagonal_factor))
          rotate(poly, poly.begin() + 1);
        triangles.push({V(poly[0], poly[1], poly[2]), f});
        triangles.push({V(poly[0], poly[2], poly[3]), f});
      }
    }
    const TriangleBvh bvh(triangles);
    parallel_for({.cycles_per_elem = 2'000}, range(pt.co.num()), [&](const int i) {
      ar_face[i] = bvh.search(pt.co[i]).face;
      Bary bary;
      project_point(pt.co[i], ar_face[i], bary, pt.clp[i]);
    });
  }
  for_int(i, pt.co.num()) point_change_face(i, ar_face[i]);
}

// Update the projections of all points, each using a local search from its current closest face.
// The projections of the points are computed in parallel, and then the points are moved among the face point sets.
void reproject_from_cmf() {
  // A debugging aid: the global search makes the energy independent of earlier projections, at several times the cost.
  // For a mesh with quads, its spatial structure assumes that the mesh stays within the unit bbox, which fgfit may
  // violate.
  static const bool force_global_project = getenv_bool("FORCE_GLOBAL_PROJECT");
  if (force_global_project) {
    Warning("Using FORCE_GLOBAL_PROJECT");
    project_points_spatially();
    return;
  }
  Array<Face> ar_face(pt.co.num());
  parallel_for({.cycles_per_elem = 1'000}, range(pt.co.num()), [&](const int i) {
    Face cf = assertx(pt.cmf[i]);
    Bary bary;
    if (restrictfproject) {
      project_point(pt.co[i], cf, bary, pt.clp[i]);
    } else {
      project_point_neighborhood_helper(pt.co[i], cf, bary, pt.clp[i]);
    }
    ar_face[i] = cf;
  });
  for_int(i, pt.co.num()) point_change_face(i, ar_face[i]);
}

void initial_projection() {
  {
    HH_TIMER("_initialproj");
    project_points_spatially();
  }
  assertw(!sdebug);
  if (sdebug) pt.ok();
  analyze_mesh("INITIAL");
}

// *** commands

string g_header;  // Printed by show_header(), after the comments of the first input.

void show_header() {
  if (g_header != "") showff("%s", g_header.c_str()), g_header = "";
}

bool g_normals_removed = false;  // Whether remove_mesh_normals() has run (so the mesh may no longer be as read).

// Remove any normals of the mesh, which would become stale as the vertices move.  They are kept until the first
// operation on the mesh or the first output of it (perhaps_initialize() or do_record()), so that the mesh is
// available as read until then.  (Before the mesh is read, e.g. for an early '-record', there is nothing to remove.)
void remove_mesh_normals() {
  if (g_normals_removed || mesh.empty()) return;
  g_normals_removed = true;
  int num_normals = 0;
  for (Vertex v : mesh.vertices()) {
    if (GMesh::string_has_key(mesh.get_string(v), "normal")) {
      mesh.update_string(v, "normal", nullptr);
      num_normals++;
    }
    for (Corner c : mesh.corners(v)) {
      if (GMesh::string_has_key(mesh.get_string(c), "normal")) {
        mesh.update_string(c, "normal", nullptr);
        num_normals++;
      }
    }
  }
  if (num_normals) showdf("Removed %d vertex or corner normals from the input mesh\n", num_normals);
}

void do_mfilename(Args& args) {
  HH_TIMER("_mfilename");
  assertx(mesh.empty());
  RFile fi(args.get_filename());
  GMeshInput input(fi());
  show_header();
  input.read(mesh);
  for (Vertex v : mesh.vertices()) {
    string str;
    if (const char* s = GMesh::string_key(str, mesh.get_string(v), "vspring_factor"))
      g_vspring_factor.enter(v, to_float(s));
  }
  if (!g_vspring_factor.empty()) showdf("Read %d vertex-spring factors (vspring_factor)\n", g_vspring_factor.num());
  for (Face f : mesh.faces()) {
    const int nv = mesh.num_vertices(f);
    assertx(nv <= 4);
    if (nv == 4) have_quads = true;
  }
  if (have_quads) Warning("Input mesh has quads; mesh assumed to be geometry image");
}

void do_filename(Args& args) {
  HH_TIMER("_filename");
  assertx(!pt.co.num());
  RFile fi(args.get_filename());
  PointsInput input(fi());
  input.echo_provenance();  // Record the provenance of the points (e.g., lost in a mesh reconstructed from them).
  const PointSet point_set = input.read();
  for_int(i, point_set.points.num()) {
    pt.enter(point_set.points[i]);
    pt.nor.push(point_set.normals.num() ? point_set.normals[i] : Vector(0.f, 0.f, 0.f));
  }
  // Keep the normals only if some point has one.
  const int num_normals = int(std::ranges::count_if(pt.nor, [](const Vector& n) { return !is_zero(n); }));
  if (!num_normals) pt.nor.clear();
  if (num_normals && num_normals < pt.co.num()) Warning("Some points lack normals");
  showdf("(%d points read%s)\n", pt.co.num(), pt.nor.num() ? " with normals" : "");
}

void perhaps_initialize() {
  assertx(pt.co.num() && !mesh.empty());
  assertw(spring > 0 || vspring > 0 || bspring > 0);  // Just warn the user.
  if (nspring) assertx(pt.nor.num());                 // The normal springs require point normals.
  remove_mesh_normals();
  if (pt.cmf[0]) return;  // Already initialized.
  compute_xform();
  initial_projection();
}

void do_outlierdelete(Args& args) {
  const float vdist = args.get_float();
  perhaps_initialize();
  Array<int> ar_pi;
  for_int(i, pt.co.num()) {
    assertx(pt.cmf[i]);
    if (dist(pt.co[i], pt.clp[i]) * xform_scale <= vdist) ar_pi.push(i);
    point_change_face(i, nullptr);
  }
  const Array<Point> ar_pt{ar_pi | views::transform([](int i) { return pt.co[i]; })};
  Array<Vector> ar_nor;
  if (pt.nor.num()) ar_nor = Array<Vector>{ar_pi | views::transform([](int i) { return pt.nor[i]; })};
  showdf("Removing %d outlier points (dist>%g): #pts reduced from %d to %d\n",  //
         pt.co.num() - ar_pt.num(), vdist, pt.co.num(), ar_pt.num());
  pt.clear();
  for (const Point& p : ar_pt) pt.enter(p);
  pt.nor = std::move(ar_nor);
  initial_projection();
}

// Remove the points that lie outside the local layer of points where they project onto the mesh.  For each point,
// the k points nearest its closest point on the mesh, among those whose normals are within 60 degrees of the face
// normal there, define a layer by their principal components.  The point is removed if its offset along the layer
// normal exceeds thickness_factor times the layer thickness (the standard deviation along that normal), i.e., if it
// lies outside a tubular neighborhood of the layer.  Such points, e.g. from the back side of a thin plate that the
// initial mesh does not reconstruct, would otherwise pull the surface into folds.
void remove_layer_outliers(float thickness_factor) {
  perhaps_initialize();
  HH_TIMER("_outlierlayer");
  constexpr int k = 32, max_candidates = 96;
  constexpr float cos_max_angle = .5f;
  const int npts = pt.co.num();
  const Array<Point> pts_cube{pt.co | views::transform([](const Point& p) { return p * xform; })};
  const PointSpatial spatial(pts_cube, {});
  Array<bool> remove(npts, false);
  parallel_for({.cycles_per_elem = 30'000}, range(npts), [&](const int i) {
    InlinedArray<Vertex, 4> va;
    for (Vertex v : mesh.vertices(assertx(pt.cmf[i]))) va.push(v);
    Vector fnor = cross(mesh.point(va[0]), mesh.point(va[1]), mesh.point(va[2]));
    if (!fnor.normalize()) return;
    Array<Point> layer;
    auto ss = spatial.search(pt.clp[i] * xform);
    for (const auto [j, d2] : ss | truncate(max_candidates)) {
      dummy_use(d2);
      if (pt.nor.num() && dot(pt.nor[j], fnor) < cos_max_angle * mag(pt.nor[j])) continue;
      layer.push(pt.co[j]);
      if (layer.num() == k) break;
    }
    if (layer.num() < 4) return;
    Frame frame;
    Vec3<float> eimag;
    principal_components(layer, frame, eimag);
    Vector layer_normal = frame.v(2);
    if (!layer_normal.normalize()) return;
    if (abs(dot(pt.co[i] - frame.p(), layer_normal)) > thickness_factor * eimag[2]) remove[i] = true;
  });
  Array<int> ar_pi;
  for_int(i, npts) {
    if (!remove[i]) ar_pi.push(i);
    point_change_face(i, nullptr);
  }
  const Array<Point> ar_pt{ar_pi | views::transform([](int i) { return pt.co[i]; })};
  Array<Vector> ar_nor;
  if (pt.nor.num()) ar_nor = Array<Vector>{ar_pi | views::transform([](int i) { return pt.nor[i]; })};
  showdf("Removing %d points outside the local layers (offset > %g thicknesses): #pts reduced from %d to %d\n",
         npts - ar_pt.num(), thickness_factor, npts, ar_pt.num());
  pt.clear();
  for (const Point& p : ar_pt) pt.enter(p);
  pt.nor = std::move(ar_nor);
  initial_projection();
}

// Write the mesh and then the stream of its changes to a file.
void do_record(Args& args) {
  remove_mesh_normals();
  wf_record.emplace(args.get_filename());
  std::ostream& os = (*wf_record)();
  mesh.write(os);
  mesh.record_changes(&os);
}

void record_comment(std::string_view s) {
  if (!wf_record) return;
  std::ostream& os = (*wf_record)();
  os << "# " << s << "\n";
  os.flush();
}

void global_fit() {
  Map<Vertex, int> mvi;
  Array<Vertex> gva;
  gva.reserve(mesh.num_vertices());
  for (Vertex v : mesh.vertices()) {
    mvi.enter(v, gva.num());
    gva.push(v);
  }
  int m = pt.co.num(), n = mesh.num_vertices();
  if (spring) m += mesh.num_edges();
  if (verb >= 2) showf("GlobalFit: about to solve a %dx%d Lls system\n", m, n);
  SparseLls lls(m, n, 3);
  lls.set_max_iter(200);
  // The default tolerance assumes coordinates of magnitude 1, because x is float.
  float coord_magnitude = 1.f / xform_scale;
  for_int(i, 2) for_int(c, 3) coord_magnitude = max(coord_magnitude, abs(gbbox[i][c]));
  lls.set_tolerance(square(SparseLls::k_default_row_error * coord_magnitude) * m);
  // Add point constraints.
  for_int(i, pt.co.num()) {
    Face cmf = assertx(pt.cmf[i]);
    const Vec3<Vertex> va = mesh.triangle_vertices(cmf);
    const Vec3<Point> triangle = mesh.triangle_points(cmf);
    const Bary bary = project_point_triangle(pt.co[i], triangle).bary;
    for_int(j, 3) lls.enter_a_rc(i, mvi.get(va[j]), bary[j]);
    lls.enter_b_r(i, pt.co[i]);
  }
  // Add spring constraints.
  if (spring) {
    const float sqrtit = sqrt(spring), sqrtbt = sqrt(spring * spbf);
    Vector vzero(0.f, 0.f, 0.f);
    int ri = pt.co.num();
    for (Edge e : mesh.edges()) {
      const float sqrt_tension = mesh.is_boundary(e) ? sqrtbt : sqrtit;
      lls.enter_a_rc(ri, mvi.get(mesh.vertex1(e)), sqrt_tension);
      lls.enter_a_rc(ri, mvi.get(mesh.vertex2(e)), -sqrt_tension);
      lls.enter_b_r(ri, vzero);
      ri++;
    }
    assertx(ri == lls.num_rows());
  }
  // Suggest the current solution.
  for_int(i, n) lls.enter_xest_r(i, mesh.point(gva[i]));
  // Solve.
  assertx(lls.solve());
  // Update the solution.
  for_int(i, n) {
    Point p;
    lls.get_x_r(i, p);
    mesh.set_point(gva[i], p);
  }
  record_comment("frame gfit");
}

void do_gfit(Args& args) {
  perhaps_initialize();
  HH_TIMER("_gfit");
  const int niter = args.get_int();
  assertw(!dihfac);
  if (verb >= 2) showdf("\n");
  if (verb >= 1) showdf("Beginning gfit, %d iterations, spr=%g\n", niter, spring);
  // Constant simplicial complex.
  double etot = show_energies(verb >= 2 ? "init   " : "");
  int i;
  for (i = 0; !niter || i < niter;) {
    if (!niter && i >= k_max_gfit_iter) break;
    i++;
    HH_STIMER("__gfit_iter");
    {
      HH_STIMER("__glls");
      global_fit();
    }
    {
      HH_STIMER("__gproject");
      reproject_from_cmf();
    }
    if (sdebug) {
      pt.ok();
      mesh.ok();
    }
    const double oetot = etot;
    etot = show_energies(verb >= 3 ? sform("it%2d/%-2d", i, niter) : "");
    const double echange = etot - oetot;
    assertw(echange < 0);
    if (!niter && echange * square(double(xform_scale)) > -1e-4) break;
  }
  if (verb >= 2) {
    showdf("Finished gfit, did %d iterations\n", i);
    show_energies("end    ");
    analyze_mesh("after_gfit");
  }
}

// *** fgfit

// Calls func(i0, i1) in parallel for the blocks [i0, i1) of size block_size that partition [0, n).
template <typename Func> void for_blocks(int n, int block_size, uint64_t cycles_per_elem, const Func& func) {
  const int num_blocks = (n + block_size - 1) / block_size;
  parallel_for({.cycles_per_elem = cycles_per_elem * block_size}, range(num_blocks),
               [&](const int b) { func(b * block_size, min(n, (b + 1) * block_size)); });
}

// Returns the sum over those blocks of func(i0, i1), accumulated in the order of the blocks, so that it does not
// depend on the number of threads.
template <typename Func>
[[nodiscard]] double sum_blocks(int n, int block_size, uint64_t cycles_per_elem, const Func& func) {
  Array<double> sums((n + block_size - 1) / block_size);
  for_blocks(n, block_size, cycles_per_elem, [&](int i0, int i1) { sums[i0 / block_size] = func(i0, i1); });
  double sum = 0.;
  for (const double s : sums) sum += s;
  return sum;
}

// The energy of fgfit on a triangle mesh, and its gradient.  The connectivity is constant during fgfit, so the
// vertices, faces, and their adjacencies are copied into flat arrays, over which the energy and gradient are evaluated
// in parallel (rather than by traversing the GMesh), and the mesh is updated only at the end.  As in
// reproject_from_cmf(), each point is reprojected by a walk from its closest face over the faces adjacent to the
// vertices of that face.  All sums are accumulated in a fixed order, so the results do not depend on the number of
// threads.
class FlatFgfit : noncopyable {
 public:
  explicit FlatFgfit(int niter);
  [[nodiscard]] ArrayView<double> x() { return _x; }      // Unknown vertex coordinates, as seen by the optimizer.
  [[nodiscard]] double eval(ArrayView<double> ret_grad);  // Evaluate the energy at x() and its gradient.
  void set_mesh_points() const;                           // Copy the positions of the unknown vertices into the mesh.
  void finish() const;                                    // Also update the closest faces of the points.

 private:
  // Rows of integers stored contiguously.
  struct Rows {
    Rows() { start.push(0); }
    Array<int> start;  // Row i is data[start[i] .. start[i + 1]).
    Array<int> data;
    void end_row() { start.push(data.num()); }
    [[nodiscard]] CArrayView<int> operator[](int i) const { return data.slice(start[i], start[i + 1]); }
  };
  struct FaceBox {
    Vector4 low, high;  // Bounding box, with zero fourth coordinates.
  };
  struct Contribution {
    int vi;
    Vector grad;
  };
  // The gradient contributions of the points are computed in chunks of points, and are placed in buckets by block of
  // vertices, so that each block of vertices can then accumulate its contributions in parallel and in a fixed order.
  static constexpr int k_point_chunks = 128, k_vertex_blocks = 128;
  static constexpr int k_block_size = 4096;          // For the sums over vertices and faces.
  const double _scale{k_fgfit_scale * xform_scale};  // Maps original coordinates to those seen by the optimizer.
  const int _niter;
  int _iter{0};
  Array<Vertex> _iv;             // Mesh vertex of each vertex index.
  Array<Face> _if;               // Mesh face of each face index.
  Array<int> _ix;                // For each vertex, its index in the unknowns, or -1 if it is fixed.
  Array<Point> _pos;             // Vertex positions.
  Array<Vec3<int>> _fv;          // Vertices of each face.
  Rows _vf;                      // Faces adjacent to each vertex.
  Rows _ring;                    // For the edge springs: neighbors of each vertex,
  Array<float> _ring_spring;     //  and the spring constant of each.
  bool _have_vsprings;           // Whether there are vertex springs or split vertex springs.
  Rows _vnei;                    // Neighbors of each vertex in its vertex spring (see for_vspring_neighbors()),
  Rows _vnei_t;                  //  and the vertices whose vertex springs include each vertex.
  Array<float> _vnei_fac;        // 1 / number of neighbors in the vertex spring.
  Array<float> _vspring_factor;  // See vspring_factor().
  Array<Vector> _vnor;           // For the split vertex springs, the frozen vertex normals.
  Array<Vector> _fnor;           // For the normal springs, the unit frozen data normal of each face (or zero),
  Array<float> _fnor_weight;     //  and its weight.
  // The points are reordered by their initial closest face, for memory locality.
  Array<int> _point_index;     // Index in pt of each point.
  Array<Point> _co;            // Position of each point.
  Array<int> _cf;              // Closest face of each point.
  Array<Bary> _bary;           // Barycentric coordinates of the closest point of each point.
  Array<Point> _clp;           // Closest point of each point.
  Array<FaceBox> _fbox;        // Bounding box of each face.
  Array<Vector> _vgrad;        // Gradient of the energy of the vertex spring of each vertex with respect to it.
  Array<Vec3<Vector>> _fgrad;  // Gradient of the normal-spring energy of each face with respect to its vertices.
  Array<Vec3<double>> _gacc;   // Accumulated gradient of each vertex.
  Array<Array<Contribution>> _buckets;  // Indexed by point chunk * k_vertex_blocks + vertex block.
  Array<double> _x;

  [[nodiscard]] Vec3<Point> triangle(int fi) const {
    const Vec3<int>& va = _fv[fi];
    return V(_pos[va[0]], _pos[va[1]], _pos[va[2]]);
  }
  void project(const Point& p, int& fi, Bary& ret_bary, Point& ret_clp) const;
  void reproject();
  [[nodiscard]] static Rows transpose(const Rows& rows, int n);
};

FlatFgfit::FlatFgfit(int niter) : _niter(niter) {
  assertx(!have_quads && !dihfac);
  int max_vid = 0, max_fid = 0;
  for (Vertex v : mesh.vertices()) max_vid = max(max_vid, mesh.vertex_id(v));
  for (Face f : mesh.faces()) max_fid = max(max_fid, mesh.face_id(f));
  Array<int> vi_of_id(max_vid + 1), fi_of_id(max_fid + 1);
  for (Vertex v : mesh.vertices()) vi_of_id[mesh.vertex_id(v)] = _iv.num(), _iv.push(v);
  for (Face f : mesh.faces()) fi_of_id[mesh.face_id(f)] = _if.num(), _if.push(f);
  const auto vi = [&](Vertex v) { return vi_of_id[mesh.vertex_id(v)]; };
  const auto fi = [&](Face f) { return fi_of_id[mesh.face_id(f)]; };
  const int nv = _iv.num(), nf = _if.num();
  int nx = 0;
  for (Vertex v : _iv) {
    _pos.push(mesh.point(v));
    _ix.push(boundaryfixed && mesh.is_boundary(v) ? -1 : nx++);
    for (Face f : mesh.faces(v)) _vf.data.push(fi(f));
    _vf.end_row();
    if (spring) {
      for (Vertex w : mesh.vertices(v)) {
        _ring.data.push(vi(w));
        _ring_spring.push(mesh.is_boundary(mesh.edge(v, w)) ? spring * spbf : spring);
      }
      _ring.end_row();
    }
  }
  for (Face f : _if) {
    const Vec3<Vertex> va = mesh.triangle_vertices(f);
    _fv.push(V(vi(va[0]), vi(va[1]), vi(va[2])));
  }
  _have_vsprings = vspring || bspring || tspring;
  if (_have_vsprings) {
    for (Vertex v : _iv) {
      for_vspring_neighbors(v, [&](Vertex w) { _vnei.data.push(vi(w)); });
      _vnei.end_row();
      _vnei_fac.push(1.f / _vnei[_vnei_fac.num()].num());
      _vspring_factor.push(vspring_factor(v));
      if (bspring || tspring) _vnor.push(g_frozen_vertex_nor.get(v));
    }
    _vnei_t = transpose(_vnei, nv);
    _vgrad.init(nv);
  }
  if (nspring) {
    for (Face f : _if) {
      const Vector* pnor = g_frozen_face_nor.find_ptr(f);
      Vector nor = pnor ? *pnor : Vector(0.f, 0.f, 0.f);
      const float weight = mag(nor);
      if (weight) nor /= weight;
      _fnor.push(nor);
      _fnor_weight.push(weight);
    }
    _fgrad.init(nf);
  }
  const int np = pt.co.num();
  {
    Array<int> next(nf + 1, 0);  // Counting sort of the points by face.
    for_int(i, np) next[fi(pt.cmf[i]) + 1]++;
    for_int(f, nf) next[f + 1] += next[f];
    _point_index.init(np);
    for_int(i, np) _point_index[next[fi(pt.cmf[i])]++] = i;
  }
  _co.init(np), _cf.init(np), _bary.init(np), _clp.init(np);
  parallel_for({.cycles_per_elem = 300}, range(np), [&](const int i) {
    const int pi = _point_index[i];
    _co[i] = pt.co[pi];
    _cf[i] = fi(pt.cmf[pi]);
    const auto proj = project_point_triangle(_co[i], triangle(_cf[i]));
    _bary[i] = proj.bary, _clp[i] = proj.clp;
  });
  _gacc.init(nv);
  _buckets.init(k_point_chunks * k_vertex_blocks);
  _x.init(nx * 3);
  for_int(v, nv) if (_ix[v] >= 0) for_int(c, 3) _x[_ix[v] * 3 + c] = double(_pos[v][c]) * _scale;
  if (verb >= 2) show_energies("init   ");
}

FlatFgfit::Rows FlatFgfit::transpose(const Rows& rows, int n) {
  Rows result;
  result.start.init(n + 1, 0);
  for (const int j : rows.data) result.start[j + 1]++;
  for_int(j, n) result.start[j + 1] += result.start[j];
  result.data.init(rows.data.num());
  Array<int> next(result.start);
  for_int(i, rows.start.num() - 1) for (const int j : rows[i]) result.data[next[j]++] = i;
  return result;
}

// Update the closest face fi of the point p by walking over the faces adjacent to the vertices of fi, until fi no
// longer changes.  As in project_point_neighborhood(), this finds a local minimum of the distance.  A face is skipped
// if its bounding box is no closer than the closest point so far.
void FlatFgfit::project(const Point& p, int& fi, Bary& ret_bary, Point& ret_clp) const {
  auto best = project_point_triangle(p, triangle(fi));
  const Vector4 p4(p[0], p[1], p[2], 0.f);
  for (;;) {
    const int fi0 = fi;
    for (const int vi : _fv[fi0]) {
      for (const int fi2 : _vf[vi]) {
        if (fi2 == fi) continue;
        const FaceBox& box = _fbox[fi2];
        const Vector4 offset = max(max(box.low - p4, p4 - box.high), Vector4(0.f));  // Offset of p outside the box.
        if (mag2(offset) >= best.d2) continue;
        const auto proj = project_point_triangle(p, triangle(fi2));
        if (proj.d2 < best.d2) best = proj, fi = fi2;
      }
    }
    if (fi == fi0) break;
  }
  ret_bary = best.bary, ret_clp = best.clp;
}

void FlatFgfit::reproject() {
  const int np = _co.num();
  if (restrictfproject) {
    parallel_for({.cycles_per_elem = 300}, range(np), [&](const int i) {
      const auto proj = project_point_triangle(_co[i], triangle(_cf[i]));
      _bary[i] = proj.bary, _clp[i] = proj.clp;
    });
    return;
  }
  _fbox.init(_fv.num());
  for_blocks(_fv.num(), k_block_size, 30, [&](int f0, int f1) {
    for_intL(fi, f0, f1) {
      const Vec3<Point> points = triangle(fi);
      Vec3<Vector4> p4;
      for_int(k, 3) p4[k] = Vector4(points[k][0], points[k][1], points[k][2], 0.f);
      _fbox[fi] = {min(min(p4[0], p4[1]), p4[2]), max(max(p4[0], p4[1]), p4[2])};
    }
  });
  parallel_for({.cycles_per_elem = 1'000}, range(np),
               [&](const int i) { project(_co[i], _cf[i], _bary[i], _clp[i]); });
}

double FlatFgfit::eval(ArrayView<double> ret_grad) {
  HH_STIMER("__feval");
  // Only for the first iteration (because the mesh varies wildly), restrict each point to project onto the same
  // initial face.  This prevents bad folds as the mesh snaps back to place in the second iteration.
  if (restrictfproject == 1 && _iter >= 2) restrictfproject = 0;
  const int nv = _pos.num(), np = _co.num();
  {
    Array<uchar> moved(nv);
    for_blocks(nv, k_block_size, 10, [&](int v0, int v1) {
      for_intL(v, v0, v1) {
        moved[v] = false;
        if (_ix[v] < 0) continue;
        Point p;
        for_int(c, 3) p[c] = float(_x[_ix[v] * 3 + c] / _scale);
        if (p != _pos[v]) _pos[v] = p, moved[v] = true;
      }
    });
    if (std::ranges::any_of(moved, [](uchar b) { return b != 0; })) {
      HH_STIMER("__fgproject");
      reproject();
    }
  }
  // The distance energy, and the gradient contributions of the points.
  const int chunk_size = (np + k_point_chunks - 1) / k_point_chunks;
  const int vblock_size = (nv + k_vertex_blocks - 1) / k_vertex_blocks;
  Vec<double, k_point_chunks> chunk_edis;
  parallel_for({.cycles_per_elem = uint64_t(chunk_size) * 50}, range(k_point_chunks), [&](const int ic) {
    for_int(ib, k_vertex_blocks) _buckets[ic * k_vertex_blocks + ib].init(0);
    double sum = 0.;
    for_intL(i, ic * chunk_size, min(np, (ic + 1) * chunk_size)) {
      const Vector vtop = _co[i] - _clp[i];
      sum += mag2(vtop);
      for_int(k, 3) {
        const int vi = _fv[_cf[i]][k];
        _buckets[ic * k_vertex_blocks + vi / vblock_size].push({vi, vtop * (-2.f * _bary[i][k])});
      }
    }
    chunk_edis[ic] = sum;
  });
  double edis = 0.;
  for (const double e : chunk_edis) edis += e;
  // The energies of the vertex springs and split vertex springs, and their gradients _vgrad with respect to h.
  double evspr = 0.;
  if (_have_vsprings) {
    evspr = sum_blocks(nv, k_block_size, 50, [&](int v0, int v1) {
      double sum = 0.;
      for_intL(v, v0, v1) {
        Vector s(0.f, 0.f, 0.f);
        for (const int w : _vnei[v]) s += _pos[w] - _pos[v];
        const Vector h = s * -_vnei_fac[v];  // As in vspring_vector().
        const float w = vspring * _vspring_factor[v];
        Vector grad = h * (2.f * w);
        sum += w * mag2(h);
        if (_vnor.num()) {
          const Vector& nor = _vnor[v];
          const float dn = dot(nor, h);
          grad += (h * tspring + nor * ((bspring - tspring) * dn)) * 2.f;
          sum += tspring * mag2(h) + (bspring - tspring) * square(dn);
        }
        _vgrad[v] = grad;
      }
      return sum;
    });
  }
  // The energies of the normal springs, and their gradients with respect to the face vertices.
  double enspr = 0.;
  if (nspring) {
    enspr = sum_blocks(_fv.num(), k_block_size, 50, [&](int f0, int f1) {
      double sum = 0.;
      for_intL(fi, f0, f1) {
        Vec3<Vector>& fgrad = _fgrad[fi];
        fill(fgrad, Vector(0.f, 0.f, 0.f));
        const float w = _fnor_weight[fi] * nspring;
        if (!w) continue;
        const Vector& nor = _fnor[fi];
        for_int(k, 3) {
          const int k2 = mod3(k + 1);
          const float d = dot(nor, _pos[_fv[fi][k2]] - _pos[_fv[fi][k]]);
          sum += w * square(d);
          const Vector grad = nor * (2.f * w * d);
          fgrad[k2] += grad;
          fgrad[k] -= grad;
        }
      }
      return sum;
    });
  }
  // Accumulate the gradient of each vertex, and the energy of the edge springs (each counted from both vertices).
  Vec<double, k_vertex_blocks> block_eespr;
  parallel_for({.cycles_per_elem = uint64_t(vblock_size) * 100}, range(k_vertex_blocks), [&](const int ib) {
    const int v0 = min(nv, ib * vblock_size), v1 = min(nv, (ib + 1) * vblock_size);
    for_intL(v, v0, v1) fill(_gacc[v], 0.);
    for_int(ic, k_point_chunks) for (const Contribution& contribution : _buckets[ic * k_vertex_blocks + ib])
        for_int(c, 3) _gacc[contribution.vi][c] += contribution.grad[c];
    double sum = 0.;
    for_intL(v, v0, v1) {
      Vec3<double>& gacc = _gacc[v];
      const auto add = [&](const Vector& grad) { for_int(c, 3) gacc[c] += grad[c]; };
      if (spring) {
        const int start = _ring.start[v];
        for_int(j, _ring[v].num()) {
          const float sp = _ring_spring[start + j];
          const Vector d = _pos[v] - _pos[_ring.data[start + j]];
          sum += .5 * sp * mag2(d);
          add(d * (2.f * sp));
        }
      }
      if (_have_vsprings) {
        // The energy of the vertex spring of u depends on v if v is u or one of its neighbors.
        add(_vgrad[v]);
        for (const int u : _vnei_t[v]) add(_vgrad[u] * -_vnei_fac[u]);
      }
      if (nspring)
        for (const int fi : _vf[v]) add(_fgrad[fi][_fv[fi][0] == v ? 0 : _fv[fi][1] == v ? 1 : 2]);
      if (_ix[v] >= 0) for_int(c, 3) ret_grad[_ix[v] * 3 + c] = gacc[c] * _scale;
    }
    block_eespr[ib] = sum;
  });
  double eespr = 0.;
  for (const double e : block_eespr) eespr += e;
  const double espr = eespr + evspr + enspr, etot = edis + espr;
  if (verb >= 3)
    showdf("%s F=%-12g S=%-12g D=%-12g T=%-12g\n", sform("it%2d/%-2d", _iter, _niter).c_str(), edis, espr, 0., etot);
  _iter++;
  return etot * square(_scale);
}

void FlatFgfit::set_mesh_points() const { for_int(v, _iv.num()) if (_ix[v] >= 0) mesh.set_point(_iv[v], _pos[v]); }

void FlatFgfit::finish() const {
  set_mesh_points();
  const int np = _co.num();
  Array<int> rank(np);  // Inverse of _point_index, so that the points are updated in their original order.
  for_int(i, np) rank[_point_index[i]] = i;
  for_int(pi, np) {
    point_change_face(pi, _if[_cf[rank[pi]]]);
    pt.clp[pi] = _clp[rank[pi]];
  }
}

// Test using:
// Meshfit -mf demos/results/mannequin.opt.ply -fi demos/data/mannequin.points.ply -spr 1e-2 -verb 3 -fgfit 60 >~/tmp/mannequin.fgfit.m && g3d_cmp demos/results/mannequin.opt.ply ~/tmp/mannequin.fgfit.m -key DmDe
void do_fgfit(Args& args) {
  // Improve fit for constant simplicial complex.
  perhaps_initialize();
  HH_TIMER("_fgfit");
  const int niter = args.get_int();
  assertx(pt.co.num() && !mesh.empty());
  if (verb >= 2) showdf("\n");
  if (verb >= 1)
    showdf("Beginning fgfit, %d iterations, spr=%g vspr=%g bspr=%g tspr=%g nspr=%g dihfac=%g\n", niter, spring,
           vspring, bspring, tspring, nspring, dihfac);
  // The energy of fgfit and its gradient, for a mesh with quads (FlatFgfit handles a triangle mesh); see
  // k_fgfit_scale.
  struct EvalGrad {
    // Maps original coordinates to those seen by the optimizer.
    const double _scale{k_fgfit_scale * xform_scale};
    Map<Vertex, int> _mvi;  // Maps vertex -> index in _x.
    Array<Vertex> _iv;      // Maps index -> mesh vertex.
    Array<double> _x;       // Linearized unknown vertex coordinates.
    int _iter{0};
    int _niter;
    double _etot{0.};
    EvalGrad() {
      for (Vertex v : mesh.vertices()) {
        if (boundaryfixed && mesh.is_boundary(v)) continue;
        _mvi.enter(v, _iv.num());
        _iv.push(v);
      }
      _x.init(_iv.num() * 3);
      _etot = show_energies(verb >= 2 ? "init   " : "");
      pack_vertices();
    }
    void pack_vertices() {
      for_int(j, _iv.num()) {
        const Point& p = mesh.point(_iv[j]);
        for_int(c, 3) _x[j * 3 + c] = double(p[c]) * _scale;
      }
    }
    void unpack_vertices() const {
      bool vertices_moved = false;
      for_int(j, _iv.num()) {
        Point p;
        for_int(c, 3) p[c] = float(_x[j * 3 + c] / _scale);
        if (p != mesh.point(_iv[j])) {
          vertices_moved = true;
          mesh.set_point(_iv[j], p);
        }
      }
      if (vertices_moved) {
        HH_STIMER("__fgproject");
        reproject_from_cmf();
      }
    }
    double feval(ArrayView<double> ret_grad) {  // Evaluate the function and its gradient.
      assertx(ret_grad.num() == _iv.num() * 3);
      HH_STIMER("__feval");
      // Only for the first iteration (because the mesh varies wildly),
      //  restrict each point to project onto same initial face.
      // This prevents bad folds as the mesh snaps back to place in the second iteration.
      if (restrictfproject == 1 && _iter >= 2) restrictfproject = 0;
      unpack_vertices();
      if (sdebug) {
        pt.ok();
        mesh.ok();
      }
      const double prev_etot = _etot;
      _etot = show_energies(verb >= 3 ? sform("it%2d/%-2d", _iter, _niter) : "");
      const double echange = _etot - prev_etot;
      dummy_use(echange);
      if (0) assertw(echange < 0.);
      // Compute gradient.
      fill(ret_grad, 0.);
      // D edis.  The contributions of the points are computed in parallel, and then accumulated in order.
      struct Contribution {
        Vec4<int> vi;  // Index in _x of each face vertex, or -1.
        Vec4<Vector> vd;
        int num;
      };
      Array<Contribution> contributions(pt.co.num());
      parallel_for({.cycles_per_elem = 300}, range(pt.co.num()), [&](const int i) {
        Contribution& contribution = contributions[i];
        Bary bary;
        Point clp;
        project_point(pt.co[i], pt.cmf[i], bary, clp);
        const Vector vtop = pt.co[i] - clp;
        int k = 0;
        for (Vertex v : mesh.vertices(pt.cmf[i])) {
          assertx(k < 4);
          const float baryk = k < 3 ? bary[k] : 1.f - sum<float>(bary);
          const int* pvi = _mvi.find_ptr(v);
          contribution.vi[k] = pvi ? *pvi : -1;
          contribution.vd[k] = vtop * (-2.f * baryk);
          k++;
        }
        contribution.num = k;
      });
      for (const Contribution& contribution : contributions) {
        for_int(k, contribution.num) {
          const int vi = contribution.vi[k];
          if (vi < 0) continue;
          for_int(c, 3) ret_grad[vi * 3 + c] += contribution.vd[k][c];
        }
      }
      const auto add_grad = [&](Vertex v, const Vector& vd) {
        if (const int* pvi = _mvi.find_ptr(v)) for_int(c, 3) ret_grad[*pvi * 3 + c] += vd[c];
      };
      // D eespr.
      if (spring) {
        for (Edge e : mesh.edges()) {
          Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
          const float sp = mesh.is_boundary(e) ? spring * spbf : spring;
          const Vector vd = (mesh.point(v2) - mesh.point(v1)) * (2.f * sp);
          add_grad(v2, vd);
          add_grad(v1, -vd);
        }
      }
      // D evspr.  The energy of each vertex v is vspring * mag2(h), where h = v - average(neighbors of v), so it
      // also depends on those neighbors.
      if (vspring) {
        for (Vertex v : mesh.vertices()) {
          const auto [h, fac] = vspring_vector(v);
          const Vector vd = h * (2.f * vspring * vspring_factor(v));
          add_grad(v, vd);
          const Vector vd_neighbor = vd * -fac;
          for_vspring_neighbors(v, [&](Vertex w) { add_grad(w, vd_neighbor); });
        }
      }
      // D estspr.  As for evspr, with the gradient 2 * (tspring * h + (bspring - tspring) * dot(n, h) * n) with
      // respect to h, where the vertex normals n are frozen.
      if (bspring || tspring) {
        for (Vertex v : mesh.vertices()) {
          const auto [h, fac] = vspring_vector(v);
          const Vector nor = split_spring_normal(v);
          const Vector vd = (h * tspring + nor * ((bspring - tspring) * dot(nor, h))) * 2.f;
          add_grad(v, vd);
          const Vector vd_neighbor = vd * -fac;
          for_vspring_neighbors(v, [&](Vertex w) { add_grad(w, vd_neighbor); });
        }
      }
      // D enspr.  The face data normals are treated as constant.
      if (nspring) {
        for_nspring_edges([&](Vertex v1, Vertex v2, float d, float w, const Vector& nor) {
          const Vector vd = nor * (2.f * w * d);
          add_grad(v2, vd);
          add_grad(v1, -vd);
        });
      }
      assertx(!dihfac);
      _iter++;
      for_int(i, ret_grad.num()) ret_grad[i] *= _scale;
      return _etot * square(_scale);
    }
  };
  if (nspring) {
    // The points already project onto faces (from perhaps_initialize()), so face_data_normal() computes the current
    // face data normals here.  Outside of fgfit, g_frozen_face_nor is empty, and the normal-spring energy reported by
    // analyze_mesh() is computed from the current projections.
    Map<Face, Vector> frozen;
    InlinedArray<Vertex, 4> va;
    for (Face f : mesh.faces()) {
      if (f_setpts(f).empty()) continue;
      va.clear();
      for (Vertex v : mesh.vertices(f)) va.push(v);
      frozen.enter(f, face_data_normal(f, va));
    }
    g_frozen_face_nor = std::move(frozen);
  }
  if (bspring || tspring) {
    assertx(!have_quads);
    Map<Vertex, Vector> frozen;
    for (Vertex v : mesh.vertices()) frozen.enter(v, split_spring_normal(v));
    g_frozen_vertex_nor = std::move(frozen);
  }
  if (getenv_string("NLOPT_DEBUG") == "") my_setenv("NLOPT_DEBUG", "1");
  std::ostream* os = nullptr;
  // Minimize the function func_eval of the unknowns x; set_mesh_points() updates the mesh at each accepted iterate.
  const auto optimize = [&](ArrayView<double> x, const auto& func_eval, const auto& set_mesh_points) {
    NonlinearOptimization opt(x, func_eval);
    opt.set_progress("fgfit");
    assertx(niter >= 0);
    if (niter) {
      opt.set_max_neval(niter + 1);
    } else {
      opt.set_max_neval(k_max_fgfit_neval);
      opt.set_min_relative_decrease(k_fgfit_min_relative_decrease, k_fgfit_window);
    }
    // Record only the accepted iterates, not the trial points of the line searches.
    os = mesh.record_changes(nullptr);
    if (os)
      opt.set_iteration_callback([&] {
        mesh.record_changes(os);
        set_mesh_points();
        record_comment("frame fgfit");
        mesh.record_changes(nullptr);
      });
    assertw(opt.solve());
  };
  if (!have_quads) {
    FlatFgfit flat_fgfit(niter);
    optimize(
        flat_fgfit.x(), [&](ArrayView<double> ret_grad) { return flat_fgfit.eval(ret_grad); },
        [&] { flat_fgfit.set_mesh_points(); });
    flat_fgfit.finish();
  } else {
    EvalGrad eval_grad;
    eval_grad._niter = niter;
    optimize(
        eval_grad._x, [&](ArrayView<double> ret_grad) { return eval_grad.feval(ret_grad); },
        [&] {
          for (Vertex v : eval_grad._iv) mesh.set_point(v, mesh.point(v));
        });
    // (It is unnecessary to call eval_grad.unpack_vertices(), because _x was the last state evaluated by feval().)
  }
  g_frozen_face_nor.clear();
  g_frozen_vertex_nor.clear();
  mesh.record_changes(os);
  if (verb >= 2) show_energies("end    ");
  if (verb >= 2) analyze_mesh("after_fgfit");
}

// *** lfit

// *** UPointLls
// Solve a linear least squares problem involving a single point,
// in which the problem decomposes into 3 independent univariate LLS problems.
// The system is U * x = b,
// the design matrix U is a column vector with m rows
// (the m constraints coming from either the springs or the projected points).
// The unknown x is simply a scalar (actually, one scalar for each dimension).
// The vector b is also a column vector with m rows.
// To solve it using (Ut U) x=Ut b, note that Ut U is simply the norm of U,
// and Ut b is simply the dot product of U and b.
// To do this efficiently, Ut U and Ut b can be accumulated for all 3
// coordinates simultaneously, while traversing U and b row-by-row.
// Because x minimizes the rss (||U x - b||^2), its value there relates to its value at the initial p as
// rss(x) = rss(p) - ||U||^2 * (x - p)^2.
// This avoids the cancellation in the equivalent ||b||^2 - x^2 * ||U||^2, whose roundoff error can exceed the
// reduction in rss.
class UPointLls {
 public:
  explicit UPointLls(Point& p) : _p(p) {}
  void enter_spring(const Point& pother, float sqrt_tension);
  // Constraint between point pdata and the point on triangle (p, p1, p2)
  // with barycentric coordinates (1-param1-param2, param1, param2).
  void enter_projection(const Point& pdata, const Point& p1, const Point& p2, float param1, float param2);
  void solve(double* prss0, double* prss1);  // Updates point p!
 private:
  Point& _p;
  Vec3<double> _vUtU{0., 0., 0.};
  Vec3<double> _vUtb{0., 0., 0.};
  double _rss0{0.};
};

inline void UPointLls::enter_spring(const Point& pother, float sqrt_tension) {
  for_int(c, 3) {
    const double u = sqrt_tension;
    const double b = double(pother[c]) * sqrt_tension;
    _vUtU[c] += u * u;
    _vUtb[c] += u * b;
    _rss0 += square(u * _p[c] - b);
  }
}

inline void UPointLls::enter_projection(const Point& pdata, const Point& p1, const Point& p2, float param1,
                                        float param2) {
  const double u = 1.f - param1 - param2;
  const double pa1 = param1, pa2 = param2;
  for_int(c, 3) {
    const double b = pdata[c] - pa1 * p1[c] - pa2 * p2[c];
    _vUtU[c] += u * u;
    _vUtb[c] += u * b;
    _rss0 += square(u * _p[c] - b);
  }
}

void UPointLls::solve(double* prss0, double* prss1) {
  double rss1 = _rss0;
  for_int(c, 3) {
    const double newv = assertw(_vUtU[c]) ? _vUtb[c] / _vUtU[c] : _p[c];
    rss1 -= _vUtU[c] * square(newv - _p[c]);
    _p[c] = float(newv);
  }
  if (prss0) *prss0 = _rss0;
  if (prss1) *prss1 = max(rss1, 0.);
}

void reproject_locally(CArrayView<int> ar_pts, CArrayView<Face> ar_faces) {
  const int nf = ar_faces.num();
  const auto vertex_point = [&](Vertex v) { return mesh.point(v); };
  const auto face_bbox = [&](Face f) { return Bbox{mesh.vertices(f) | views::transform(vertex_point)}; };
  const Array<Bbox<float, 3>> ar_bbox{ar_faces | views::transform(face_bbox)};
  InlinedArray<float, 32> ar_d2;
  for (const int pi : ar_pts) {
    const Point& p = pt.co[pi];
    ar_d2.init(nf);
    for_int(i, nf) ar_d2[i] = square(lb_dist_point_bbox(p, ar_bbox[i]));
    float mind2 = BIGFLOAT;
    Face minf = nullptr;
    for (;;) {
      const int tmini = arg_min(ar_d2);
      const float tmind2 = ar_d2[tmini];
      if (tmind2 == BIGFLOAT) break;  // OK, no more triangles to consider.
      if (tmind2 >= mind2) break;
      ar_d2[tmini] = BIGFLOAT;
      Face f = ar_faces[tmini];
      const Vec3<Point> triangle = mesh.triangle_points(f);
      const auto [d2, _, clp] = project_point_triangle(p, triangle);
      if (d2 < mind2) {
        mind2 = d2;
        minf = f;
        pt.clp[pi] = clp;
      }
    }
    assertx(minf);
    point_change_face(pi, minf);
  }
}

// Fit a set of points to a ring of vertices while optimizing the center vertex.
// Does niter iterations of projection + refit.
// Afterwards, should call reproject_locally() or equivalent to do final reprojection and update pt projections.
//  * Given:
// ar_pts: the set of point indices that project locally
// wa: array of vertex positions (wa[0] == wa[nw - 1] if closed loop)
// niter: number of iterations to do
// newp: the initial position to use for center vertex
//  * Returns:
// newp: the final fitted position
// rss0: energy after first projection (true)
// rss1: energy after final refit, before final reprojection (over-estimate).
void local_fit(CArrayView<int> ar_pts, CArrayView<const Point*> wa, int niter, Point& newp, double& prss0,
               double& prss1) {
  const int nw = wa.num();
  assertx(nw > 1 && niter > 0);  // At least one face.
  const bool closed = wa[0] == wa[nw - 1];
  const float sqrtit = sqrt(spring), sqrtbt = sqrt(spring * spbf);
  double rss1;
  dummy_init(rss1);
  InlinedArray<Bbox<float, 3>, 32> ar_bbox;
  InlinedArray<float, 32> ar_d2;
  for_int(ni, niter) {
    ar_bbox.init(nw - 1);
    for_int(i, nw - 1) ar_bbox[i] = Bbox{V(newp, *wa[i], *wa[i + 1])};
    UPointLls ulls(newp);
    for (const int pi : ar_pts) {
      // HH_SSTAT(SLFconsid, nw - 1);
      const Point& p = pt.co[pi];
      ar_d2.init(nw - 1);
      for_int(i, nw - 1) {
        // ar_d2[i] = square(lb_dist_point_triangle(p, newp, *wa[i], *wa[i + 1]));
        ar_d2[i] = square(lb_dist_point_bbox(p, ar_bbox[i]));
      }
      int nproj = 0;
      float mind2 = BIGFLOAT;
      int mini = -1;
      Bary minbary;
      dummy_init(minbary);
      for (;;) {
        const int tmini = arg_min(ar_d2);
        const float tmind2 = ar_d2[tmini];
        if (tmind2 == BIGFLOAT) break;  // OK, no more triangles to consider.
        if (tmind2 >= mind2) break;
        ar_d2[tmini] = BIGFLOAT;
        const auto [d2, bary, _] = project_point_triangle(p, newp, *wa[tmini], *wa[tmini + 1]);
        nproj++;
        if (d2 < mind2) {
          mind2 = d2;
          mini = tmini;
          minbary = bary;
        }
      }
      dummy_use(nproj);
      // HH_SSTAT(SLFproj, nproj);
      // Found closest face mini and corresponding minbary
      assertx(mini >= 0);
      ulls.enter_projection(p, *wa[mini], *wa[mini + 1], minbary[1], minbary[2]);
    }
    if (spring) {
      for_int(i, nw - closed) {
        const bool is_be = !closed && (i == 0 || i == nw - 1);
        ulls.enter_spring(*wa[i], is_be ? sqrtbt : sqrtit);
      }
    }
    double rss0;
    ulls.solve(&rss0, &rss1);
    if (!ni) prss0 = rss0;
  }
  prss1 = rss1;
}

void fit_ring(Vertex v, int niter) {
  assertx(niter > 0);
  Array<int> ar_pts;
  Array<Face> ar_faces;
  const Array<const Point*> wa = gather_vertex_ring(mesh, v);
  for (Face f : mesh.faces(v)) {
    ar_faces.push(f);
    for (const int pi : f_setpts(f)) ar_pts.push(pi);
  }
  Point newp = mesh.point(v);
  const float minb = min_local_dihedral(wa, newp);
  double rss0, rss1;
  local_fit(ar_pts, wa, niter, newp, rss0, rss1);
  const float mina = min_local_dihedral(wa, newp);
  if (mina < k_mincos && mina < minb) return;  // Change disallowed.
  mesh.set_point(v, newp);
  reproject_locally(ar_pts, ar_faces);
}

void cleanup_neighborhood(Vertex v, int nri) {
  if (nri) {
    for (Vertex w : mesh.vertices(v)) fit_ring(w, nri);
    fit_ring(v, nri);
  }
}

void do_lfit(Args& args) {
  perhaps_initialize();
  HH_STIMER("_lfit");
  const int ni = args.get_int();
  const int nli = args.get_int();
  if (verb >= 2) showdf("\n");
  if (verb >= 1) showdf("Beginning lfit, %d iters (nli=%d), spr=%g\n", ni, nli, spring);
  for_int(i, ni) {
    for (Vertex v : mesh.vertices()) fit_ring(v, nli);
  }
  if (verb >= 2) showdf("Finished lfit\n");
  if (verb >= 2) analyze_mesh("after_lfit");
}

void do_four1split() {
  // Currently loses edge flags and face strings.
  perhaps_initialize();
  HH_TIMER("_four1split");
  const Array<Face> arf(mesh.faces());
  Map<Edge, Vertex> menewv;  // Maps old Edge -> Vertex.
  // Create new vertices and compute their positions.
  for (Edge e : Array(mesh.edges())) {
    Vertex v = mesh.create_vertex();
    menewv.enter(e, v);
    mesh.set_point(v, interp(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e))));
  }
  // Subdivide faces and update projections.
  Array<Vertex> va;
  Vec3<Vertex> vs;
  for (Face f : arf) {
    mesh.get_vertices(f, va);
    assertx(va.num() == 3);
    for_int(i, 3) vs[i] = menewv.get(mesh.edge(va[i], va[mod3(i + 1)]));
    Array<int> ar_pts;
    push_face_points(f, ar_pts);
    Array<Face> ar_faces;
    for_int(i, 3) {
      Face ff = mesh.create_face(va[i], vs[i], vs[mod3(i + 2)]);
      ar_faces.push(ff);
    }
    {
      Face ff = mesh.create_face(vs);
      ar_faces.push(ff);
    }
    reproject_locally(ar_pts, ar_faces);
    assertx(f_setpts(f).empty());
  }
  for (Face f : arf) mesh.destroy_face(f);
  if (sdebug) pt.ok(), assertx(mesh.is_nice());
}

void do_outmesh(Args& args) {
  perhaps_initialize();
  WFile fi(args.get_filename());
  mark_mesh();
  mesh.write(fi());
}

void do_pclp() {
  nooutput = true;
  perhaps_initialize();
  A3dElem el;
  for_int(i, pt.co.num()) {
    el.init(A3dElem::EType::polyline);
    const Point& pco = pt.co[i];
    const Point& pclp = pt.clp[i];
    el.push(A3dVertex(pco, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::red())));
    el.push(A3dVertex(pclp, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::red())));
    oa3d.write(el);
  }
  oa3d.flush();
}

bool get_vertex_uv(Vertex v, Uv& ret_uv) { return parse_key_vec(mesh.get_string(v), "uv", ret_uv); }

// *** stoc

bool edge_sharp(Edge e) { return mesh.is_boundary(e) || mesh.flags(e).flag(GMesh::eflag_sharp); }

int vertex_num_sharp_edges(Vertex v) {
  int nsharpe = 0;
  for (Edge e : mesh.edges(v))
    if (edge_sharp(e)) nsharpe++;
  return nsharpe;
}

// The ids of the vertices and faces whose state an attempted operation reads, and of those that its commit modifies.
// For a face, the state is the set of points projecting onto it (f_setpts) and their projections (pt.cmf, pt.clp).
struct Footprint {
  Array<int> read_vertices, read_faces;  // These may contain duplicates.
  Array<int> write_vertices, write_faces;
};

// Applies a successful operation to the mesh and to the projections of the points.
using Commit = std::function<void()>;

// Record in fp the state modified by the commit of an operation that moves the vertices `moved` (and that may create
// vertices and faces, which no other attempt can have read): the positions of these vertices, and the points of their
// faces, which get reprojected.
void declare_writes(Footprint& fp, CArrayView<Vertex> moved) {
  for (Vertex v : moved) {
    fp.write_vertices.push(mesh.vertex_id(v));
    for (Face f : mesh.faces(v)) fp.write_faces.push(mesh.face_id(f));
  }
}

// The vertices moved by cleanup_neighborhood(v, nri) in addition to v: its neighbors.
void push_ring(const Vertex v, Array<Vertex>& moved) {
  moved.push(v);
  for (Vertex w : mesh.vertices(v)) moved.push(w);
}

EResult try_ecol(Edge e, int ni, int nri, float& edrss, Commit& commit, Footprint& fp) {
  HH_STIMER("__try_ecol");
  if (!mesh.nice_edge_collapse(e)) return R_illegal;  // Not a legal move.
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  // Also see additional restrictions on minii below, based on eflag_sharp.
  if (!k_simp96) {
    // Ignore sharp edges.
  } else if (!edge_sharp(e)) {
    if (vertex_num_sharp_edges(v1) >= 1 && vertex_num_sharp_edges(v2) >= 1) {
      if (verb >= 2) Warning("Edge collapse would offend sharp edges (a)");
      return R_illegal;
    }
  } else {
    if (vertex_num_sharp_edges(v1) >= 3 && vertex_num_sharp_edges(v2) >= 3) {
      if (verb >= 2) Warning("Edge collapse would offend sharp edges (b)");
      return R_illegal;
    }
    for (Face f : mesh.faces(e)) {
      Vertex vs = mesh.opp_vertex(e, f);
      if (edge_sharp(mesh.edge(v1, vs)) && edge_sharp(mesh.edge(v2, vs))) {
        if (verb >= 2) Warning("Edge collapse would offend sharp edges (c)");
        return R_illegal;
      }
    }
  }
  const Array<const Point*> wa = gather_edge_ring(mesh, e);
  const int nbvb = mesh.is_boundary(v1) + mesh.is_boundary(v2);
  const float minb = min(min_dihedral_about_vertex(mesh, v1), min_dihedral_about_vertex(mesh, v2));
  double rssf = 0.;
  Array<int> ar_pts;
  Array<Face> ar_faces;
  for (Face f : mesh.faces(v1)) {
    push_face_points(f, ar_pts);
    if (f == f1 || f == f2) continue;
    ar_faces.push(f);
  }
  for (Face f : mesh.faces(v2)) {
    if (f == f1 || f == f2) continue;
    push_face_points(f, ar_pts);
    ar_faces.push(f);
  }
  for (const int pi : ar_pts) rssf += dist2(pt.co[pi], pt.clp[pi]);
  for (Vertex v : mesh.vertices(v1)) rssf += spring_energy(v1, v);
  for (Vertex v : mesh.vertices(v2))
    if (v != v1) rssf += spring_energy(v2, v);
  // Find the best starting location by exploring one iteration.
  double minrss1 = BIGFLOAT;
  int minii = -1;
  Point minp;
  for_int(ii, 3) {
    if (k_simp96) {
      // Added these tests to prevent boundary/crease migration inwards and to prevent corner migration.
      if (!edge_sharp(e)) {
        if (vertex_num_sharp_edges(v1) >= 1 && ii < 2) continue;
        if (vertex_num_sharp_edges(v2) >= 1 && ii > 0) continue;
      } else {
        if (vertex_num_sharp_edges(v1) >= 3 && ii < 2) continue;
        if (vertex_num_sharp_edges(v2) >= 3 && ii > 0) continue;
      }
    }
    Point newp = interp(mesh.point(v1), mesh.point(v2), ii * .5f);
    if (k_simp96) {
      const float mina = min_local_dihedral(wa, newp);
      if (mina < k_mincos && mina < minb) continue;  // Change disallowed.
    }
    double rss0, rss1;
    local_fit(ar_pts, wa, 1, newp, rss0, rss1);
    {
      const float mina = min_local_dihedral(wa, newp);
      if (mina < k_mincos && mina < minb) continue;  // Change disallowed.
    }
    if (rss1 < minrss1) {
      minrss1 = rss1;
      minii = ii;
      minp = newp;
    }
  }
  if (minii < 0) return R_dih;  // No dihedrally admissible configuration.
  // Then, explore ni iterations from that chosen starting point.
  const float w1 = minii * .5f;
  if (ni) {
    double rss0;
    local_fit(ar_pts, wa, ni, minp, rss0, minrss1);
    const float mina = min_local_dihedral(wa, minp);
    if (mina < k_mincos && mina < minb) return R_dih;  // Change disallowed.
  }
  const double drss = minrss1 - rssf - (nbvb == 2 ? crbf : 1) * wcrep();
  edrss = float(drss);
  if (verb >= 4) SHOW("ecol:", rssf, minrss1, drss);
  if (drss >= 0.) return R_energy;  // The energy function does not decrease.
  // ALL SYSTEMS GO.
  {
    Array<Vertex> moved;
    push_ring(v1, moved);
    push_ring(v2, moved);
    declare_writes(fp, moved);
  }
  commit = [e, v1, v2, f1, f2, minii, w1, minp, ar_pts, ar_faces, nri] {
    HH_SSTAT(Sminii, minii == 1);
    HH_STIMER("__doecol");
    if (k_simp96) {
      string str;
      Uv uv1, uv2;
      if (get_vertex_uv(v1, uv1) && get_vertex_uv(v2, uv2)) {
        const Uv uvn = interp(uv1, uv2, w1);
        mesh.update_string(v1, "uv", csform_vec(str, uvn));
      }
    }
    for (Vertex v : mesh.vertices(e))
      for (Edge ee : mesh.edges(v)) ecand.remove(ee);
    remove_face(f1);
    if (f2) remove_face(f2);
    mesh.collapse_edge(e);  // Here, v1 is kept.
    // Add about 12 to 16 edges.
    for (Edge ee : mesh.edges(v1)) ecand.add(ee);
    for (Face f : mesh.faces(v1)) ecand.add(mesh.opp_edge(v1, f));
    if (sdebug >= 2) assertx(mesh.is_nice());
    mesh.set_point(v1, minp);
    reproject_locally(ar_pts, ar_faces);
    cleanup_neighborhood(v1, nri);
  };
  return R_success;
}

EResult try_espl(Edge e, int ni, int nri, float& edrss, Commit& commit, Footprint& fp) {
  HH_STIMER("__try_espl");
  // Always legal.
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Vertex vo1 = mesh.side_vertex1(e), vo2 = mesh.side_vertex2(e);
  Array<const Point*> wa{&mesh.point(v2), &mesh.point(vo1), &mesh.point(v1)};
  if (vo2) wa.push_array(V(&mesh.point(vo2), &mesh.point(v2)));
  const float minb = vo2 ? edge_dihedral_angle_cos(mesh, e) : 2.f;
  double rssf = spring_energy(e);
  Array<int> ar_pts;
  for (Face f : mesh.faces(e)) push_face_points(f, ar_pts);
  for (const int pi : ar_pts) rssf += dist2(pt.co[pi], pt.clp[pi]);
  Point newp = interp(*wa[0], *wa[2]);
  double rss0, rss1;
  local_fit(ar_pts, wa, (ni ? ni : 1), newp, rss0, rss1);
  const float mina = min_local_dihedral(wa, newp);
  if (mina < k_mincos && mina < minb) return R_dih;  // Change disallowed.
  const double drss = rss1 - rssf + (vo2 ? 1.f : crbf) * wcrep();
  edrss = float(drss);
  if (verb >= 4) SHOW("espl:", rssf, rss1, drss);
  if (drss >= 0.) return R_energy;  // The energy function does not decrease.
  // ALL SYSTEMS GO.
  {
    Array<Vertex> moved{v1, v2, vo1};  // The new vertex has no id yet; its neighbors are moved.
    if (vo2) moved.push(vo2);
    declare_writes(fp, moved);
  }
  commit = [e, newp, nri, ar_pts] {
    HH_STIMER("__doespl");
    for (Face f : mesh.faces(e)) {
      for (Edge ee : mesh.edges(f))  // One duplication.
        ecand.remove(ee);
      remove_face(f);  // Because split_edge() destroys the face.
    }
    Vertex v = mesh.split_edge(e);
    mesh.set_point(v, newp);
    // Add 8 edges (5 if boundary).
    for (Face f : mesh.faces(v))
      for (Edge ee : mesh.edges(f))  // Four duplications.
        ecand.add(ee);
    reproject_locally(ar_pts, Array<Face>(mesh.faces(v)));
    fit_ring(v, 2);
    cleanup_neighborhood(v, nri);
  };
  return R_success;
}

// Note: correspondences on Edge e such as vertex1(e) == v1 may fail here!
// Try swapping edge (v1, v2) into edge (vo1, vo2), allowing vertex vo1 to move.
// To do this, gather points in current ring of vo1 plus points on f2.
EResult check_half_eswa(Edge e, Vertex vo1, Vertex v1, Vertex vo2, Vertex v2, Face f2, Face f1, int ni, int nri,
                        float& edrss, Commit& commit, Footprint& fp) {
  Array<const Point*> wa;
  {
    assertx(mesh.ccw_vertex(vo1, v1) == v2);
    Vertex w = mesh.most_clw_vertex(vo1), wf = w;
    for (;;) {
      wa.push(&mesh.point(w));
      if (w == v1) wa.push(&mesh.point(vo2));
      w = mesh.ccw_vertex(vo1, w);
      if (!w || w == wf) break;
    }
    if (w) wa.push(&mesh.point(w));
  }
  Array<int> ar_pts;
  Array<Face> ar_faces;
  for (Face f : mesh.faces(vo1)) {
    if (f == f1) continue;
    assertx(f != f2);
    ar_faces.push(f);
    push_face_points(f, ar_pts);
  }
  push_face_points(f1, ar_pts);
  push_face_points(f2, ar_pts);
  double rssf = 0.;
  for (const int pi : ar_pts) rssf += dist2(pt.co[pi], pt.clp[pi]);
  for (Vertex v : mesh.vertices(vo1)) rssf += spring_energy(vo1, v);
  rssf += spring_energy(e);
  Point newp = mesh.point(vo1);
  const float minb = min(min_dihedral_about_vertex(mesh, vo1), edge_dihedral_angle_cos(mesh, e));
  double rss0, rss1;
  local_fit(ar_pts, wa, (ni ? ni : 1), newp, rss0, rss1);
  const float mina = min_local_dihedral(wa, newp);
  if (mina < k_mincos && mina < minb) return R_dih;  // Change disallowed.
  const double drss = rss1 - rssf + wcrep() * feswaasym;
  edrss = float(drss);
  if (verb >= 4) SHOW("eswa:", rssf, rss1, drss);
  if (drss > 0) return R_energy;
  const char* finfo1 = mesh.get_string(f1);
  const char* finfo2 = mesh.get_string(f2);
  if (!k_simp96) {
    // Ignore face strings.
  } else if (!finfo1 && !finfo2) {
    // OK, no face info to worry about.
  } else if (finfo1 && finfo2 && !strcmp(finfo1, finfo2)) {
    // OK, they match.
  } else {
    if (verb >= 2) Warning("Edge swap would lose face info");
    return R_illegal;
  }
  // ALL SYSTEMS GO.
  {
    Array<Vertex> moved{vo2, v1, v2};
    push_ring(vo1, moved);
    declare_writes(fp, moved);
  }
  commit = [e, vo1, v1, vo2, v2, f1, f2, newp, ar_pts, ar_faces, nri] mutable {
    HH_STIMER("__doeswa");
    ecand.remove(e);
    remove_face(f1);
    remove_face(f2);
    Edge enew = assertx(mesh.swap_edge(e));
    mesh.set_point(vo1, newp);
    // Add about 9 edges.
    ecand.add(mesh.edge(vo2, v1));
    ecand.add(mesh.edge(vo2, v2));
    for (Edge ee : mesh.edges(vo1)) ecand.add(ee);
    for (Face f : mesh.faces(enew)) ar_faces.push(f);
    reproject_locally(ar_pts, ar_faces);
    if (nri) {
      fit_ring(vo2, nri);
      fit_ring(v1, nri);
      fit_ring(v2, nri);
      fit_ring(vo1, nri);
      cleanup_neighborhood(vo1, nri);
      fit_ring(vo2, nri);
      fit_ring(v1, nri);
      fit_ring(v2, nri);
      fit_ring(vo1, nri);
    }
  };
  return R_success;
}

EResult try_eswa(Edge e, int ni, int nri, bool swap_first, float& edrss, Commit& commit, Footprint& fp) {
  HH_STIMER("__try_eswa");
  if (!mesh.legal_edge_swap(e)) return R_illegal;  // Not a legal move.
  if (k_simp96 && edge_sharp(e)) {
    if (verb >= 2) Warning("Not swapping sharp edges");
    return R_illegal;
  }
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  Vertex vo1 = mesh.side_vertex1(e), vo2 = mesh.side_vertex2(e);
  // Compare angles immediately before and after the swap.
  const float minb = edge_dihedral_angle_cos(mesh, e);
  const float mina = dihedral_angle_cos(mesh.point(vo1), mesh.point(vo2), mesh.point(v1), mesh.point(v2));
  if (mina < k_mincos && mina < minb) return R_dih;
  // Will try both cases, in the (random) order selected by swap_first.
  EResult result;
  if (swap_first) {
    result = check_half_eswa(e, vo1, v1, vo2, v2, f2, f1, ni, nri, edrss, commit, fp);
    if (result == R_success) return result;
    result = check_half_eswa(e, vo2, v2, vo1, v1, f1, f2, ni, nri, edrss, commit, fp);
  } else {
    result = check_half_eswa(e, vo2, v2, vo1, v1, f1, f2, ni, nri, edrss, commit, fp);
    if (result == R_success) return result;
    result = check_half_eswa(e, vo1, v1, vo2, v2, f2, f1, ni, nri, edrss, commit, fp);
  }
  return result;
}

// The outcome of trying the operations on an edge, in order, until one succeeds.  It only reads the mesh and the
// projections of the points; any successful operation is applied by commit.
struct EdgeAttempt {
  Vec2<int> vertex_ids;  // The ids of the vertices of the edge.
  EOperation op{OP_ecol};
  EResult result{R_illegal};
  float edrss{0.f};
  Array<std::pair<EOperation, EResult>> tried;  // Each operation tried, with its result.
  Commit commit;
  Footprint footprint;
};

EdgeAttempt evaluate_edge(Edge e, bool swap_first) {
  EdgeAttempt attempt;
  attempt.vertex_ids = V(mesh.vertex_id(mesh.vertex1(e)), mesh.vertex_id(mesh.vertex2(e)));
  Footprint& fp = attempt.footprint;
  // The operations read the positions within the 2-ring of the edge vertices, and the points of the faces adjacent
  // to their 1-ring.
  for (Vertex v : mesh.vertices(e))
    for (Vertex vv : mesh.vertices(v)) {
      for (Vertex vvv : mesh.vertices(vv)) fp.read_vertices.push(mesh.vertex_id(vvv));
      for (Face f : mesh.faces(vv)) fp.read_faces.push(mesh.face_id(f));
    }
  const auto try_op = [&](EOperation op) {
    if (attempt.result == R_success) return;
    attempt.op = op;
    Commit& commit = attempt.commit;
    attempt.result =
        (op == OP_ecol   ? try_ecol(e, int(4.f * fliter + .5f), int(2.f * fliter + .5f), attempt.edrss, commit, fp)
         : op == OP_espl ? try_espl(e, int(3.f * fliter + .5f), int(4.f * fliter + .5f), attempt.edrss, commit, fp)
         : op == OP_eswa
             ? try_eswa(e, int(3.f * fliter + .5f), int(2.f * fliter + .5f), swap_first, attempt.edrss, commit, fp)
             : (assertnever(""), R_success));
    attempt.tried.push({op, attempt.result});
  };
  try_op(OP_ecol);
  if (fliter) try_op(OP_espl);  // Do not try edge splits under zippysimplify.
  try_op(OP_eswa);
  return attempt;
}

// Whether an attempt read any state that has since been modified.
bool conflicts(const Footprint& fp, const Set<int>& written_vertices, const Set<int>& written_faces) {
  for (const int id : fp.read_vertices)
    if (written_vertices.contains(id)) return true;
  for (const int id : fp.read_faces)
    if (written_faces.contains(id)) return true;
  return false;
}

// After a committed operation, return to ecand some edges near the vertices that it moved (in addition to the edges
// near the operation that its commit returns): none if affect == 0, the edges of these vertices if affect == 1, the
// edges of their faces if affect == 2, and the edges of the faces within (affect - 2) rings of these vertices if
// affect >= 3.  (See also Subdivfit.)
void add_affected_edges(const Footprint& fp) {
  if (!affect) return;
  Array<Vertex> verts;  // The moved vertices that remain, and then those within (affect - 2) rings of them.
  Set<Vertex> visited;
  for (const int id : fp.write_vertices) {
    Vertex v = mesh.id_retrieve_vertex(id);
    if (v && visited.add(v)) verts.push(v);
  }
  int i0 = 0;
  for_int(ring, affect - 2) {
    const int i1 = verts.num();
    for (; i0 < i1; i0++)
      for (Vertex vv : mesh.vertices(verts[i0]))
        if (visited.add(vv)) verts.push(vv);
  }
  for (Vertex v : verts) {
    if (affect == 1) {
      for (Edge e : mesh.edges(v)) ecand.add(e);
    } else {
      for (Face f : mesh.faces(v))
        for (Edge e : mesh.edges(f)) ecand.add(e);
    }
  }
}

void do_stoc() {
  perhaps_initialize();
  HH_STIMER("_stoc");
  assertx(!dihfac);
  if (verb >= 2) showdf("\n");
  if (verb >= 1) showdf("Beginning stoc, spring=%g, fliter=%g\n", spring, fliter);
  fill(op_stat.na, 0);
  fill(op_stat.ns, 0);
  fill(op_stat.nor, 0);
  op_stat.notswaps = 0;
  int ni = 0, nbad = 0, ndiscarded = 0, lecol = 0, lespl = 0, leswa = 0;
  for (Edge e : mesh.edges()) ecand.enter(e);
  // As in Subdivfit, the edges are drawn from ecand in batches.  The attempts of a batch are evaluated in parallel on
  // the state at the start of the batch, and are then processed in sequence.  Processing an attempt either commits
  // its successful operation or accepts its failure, but only if the evaluation remains valid, i.e., if the attempt
  // read no state modified by an operation committed earlier in the batch; otherwise, the attempt is discarded and
  // its edge returns to ecand.  The processing order is the order drawn, except that the successful attempts are
  // reordered among their positions by decreasing energy reduction.  Unlike the number of threads, the batch size
  // affects the result.
  assertx(batch >= 1);
  while (!ecand.empty()) {
    Array<Edge> edges;
    Array<bool> swap_first;  // The random order of the two halves of an edge swap.
    while (edges.num() < batch && !ecand.empty()) {
      Edge e = ecand.remove_random(Random::G);
      ASSERTX((mesh.valid(e), true));
      edges.push(e);
      swap_first.push(Random::G.get_unsigned(2) != 0);
    }
    Array<EdgeAttempt> attempts(edges.num());
    const int num_threads = min(get_max_threads(), edges.num());
    {
      std::atomic<int> next_index{0};
      parallel_for_chunk(range(num_threads), num_threads, [&](int, auto) {
        for (int i_edge; (i_edge = next_index++) < edges.num();)
          attempts[i_edge] = evaluate_edge(edges[i_edge], swap_first[i_edge]);
      });
    }
    Array<int> order(attempts.num());
    for_int(i_edge, attempts.num()) order[i_edge] = i_edge;
    {
      Array<int> successes;
      for_int(i_edge, attempts.num()) {
        if (attempts[i_edge].result == R_success) successes.push(i_edge);
      }
      Array<int> sorted_successes(successes);
      sort(sorted_successes,
           [&](int i1, int i2) { return std::pair{attempts[i1].edrss, i1} < std::pair{attempts[i2].edrss, i2}; });
      for_int(j, successes.num()) order[successes[j]] = sorted_successes[j];
    }
    Set<int> written_vertices, written_faces;
    for (const int i_edge : order) {
      EdgeAttempt& attempt = attempts[i_edge];
      if (conflicts(attempt.footprint, written_vertices, written_faces)) {
        ndiscarded++;
        Vertex v1 = mesh.id_retrieve_vertex(attempt.vertex_ids[0]);
        Vertex v2 = mesh.id_retrieve_vertex(attempt.vertex_ids[1]);
        if (v1 && v2)
          if (Edge e = mesh.query_edge(v1, v2)) ecand.add(e);
        continue;
      }
      ni++;
      for (const auto& [op, result] : attempt.tried) {
        op_stat.na[op]++;
        if (result == R_success) op_stat.ns[op]++;
        op_stat.nor[result]++;
      }
      const EOperation op = attempt.op;
      if (verb >= 2 && ni % 100 == 0) {
        showdf("it %5d, ecol=%2d  espl=%2d  eswa=%2d   [%5d/%-5d]\n",  //
               ni, op_stat.ns[OP_ecol] - lecol, op_stat.ns[OP_espl] - lespl, op_stat.ns[OP_eswa] - leswa, ecand.num(),
               mesh.num_edges());
        lecol = op_stat.ns[OP_ecol];
        lespl = op_stat.ns[OP_espl];
        leswa = op_stat.ns[OP_eswa];
      }
      if (attempt.result != R_success) {
        nbad++;
        continue;
      }
      attempt.commit();
      add_affected_edges(attempt.footprint);
      for (const int id : attempt.footprint.write_vertices) written_vertices.add(id);
      for (const int id : attempt.footprint.write_faces) written_faces.add(id);
      if (verb >= 3)
        showf("it %5d, %s (after %3d) [%5d/%-5d] edrss=%e\n",  //
              ni, op_name[op].c_str(), nbad, ecand.num(), mesh.num_edges(), attempt.edrss);
      nbad = 0;
    }
  }
  if (verb >= 2) showdf("it %d, last search: %d wasted attempts\n", ni, nbad);
  if (verb >= 2 && ndiscarded) showdf("Discarded %d conflicting attempts\n", ndiscarded);
  const int nat = narrow_cast<int>(sum(op_stat.na));
  const int nst = narrow_cast<int>(sum(op_stat.ns));
  if (verb >= 2) {
    showdf("%s(ecol=%d/%d, espl=%d/%d eswa=%d/%d tot=%d/%d)\n", "Endstoc: ",  //
           op_stat.ns[OP_ecol], op_stat.na[OP_ecol], op_stat.ns[OP_espl], op_stat.na[OP_espl], op_stat.ns[OP_eswa],
           op_stat.na[OP_eswa], nst, nat);
    showdf("         (otswaps=%d)\n", op_stat.notswaps);
    showdf("Result of %d attempted operations:\n", nat);
    for_int(i, op_stat.nor.num()) showdf("  %5d %s\n", op_stat.nor[i], op_result_name[i].c_str());
    analyze_mesh("after_stoc");
  }
}

// *** other commands

void apply_schedule() {
  while (spring > k_spring_sched[0]) {
    do_lfit(Args{"2", "3"}.use());  // -lfit 2 3
    do_stoc();                      // -stoc
    do_lfit(Args{"2", "3"}.use());  // -lfit 2 3
    spring *= .1f;                  // -spring f
  }
  for (const float spr : k_spring_sched) {
    spring = spr;                   // -spring f
    do_lfit(Args{"2", "3"}.use());  // -lfit 2 3
    do_stoc();                      // -stoc
    do_lfit(Args{"2", "3"}.use());  // -lfit 2 3
  }
}

// Refit a given mesh, e.g., a surface reconstruction, with one fgfit pass.  (A second pass, which refreezes the face
// data normals from the first pass's projections, was more accurate on simulated scans with exact point normals, but
// on real scans (Dec 2026) it sharpened the scan seams into creases.)
void do_postfit() {
  if (outlierlayer) remove_layer_outliers(outlierlayer);
  do_fgfit(Args{"0"}.use());  // -fgfit 0
}

// Returns the vertex-spring weight suited to refitting the mesh (e.g., a simplified PoissonRecon surface) to the
// oriented points with -postfit, and reports the statistics from which it derives.  The weight follows the formula
//   vspring = .297 (sigma_v / s)^2 (kappa_c * s)^-1.78,
// where s is the median distance from a point to its nearest neighbor.  Both other statistics are measured against
// a coarse version of the mesh, simplified (as by "MeshToPm -fit 0 -norfac 8") to about 7 points per vertex, whose
// shape is little affected by the noise:
// - kappa_c * s, its curvature (the median over vertices of the mean normal change per edge length);
// - sigma_v / s, the noise at the scale of a vertex of the mesh: at random points, the signed distance to the coarse
//   mesh averaged over the max(1, round(n_p)) nearest points on the same side (n_p is the number of points per vertex
//   of the mesh), minus its average over the 256 nearest, which removes the coarse mesh's own deviation from the
//   shape.  The median (1.4826 times the median absolute value) ignores the heavy tail of bad regions such as
//   misregistered seams.
// Averaging over a vertex's points measures the noise that the vertex sees, including noise that is correlated among
// neighboring points.  The constant was fitted to the visually best refits (by SSIM over six views) of simulated
// scans with estimated normals (100k points, sensor noise 0.1 and misregistration 0.15 or 0.3 point spacings, and
// coarser meshes with up to 7 points per vertex).  With stronger noise that erases fine detail, the best weight is
// higher (up to 3 times), since then only smoothing helps.  The calibration depends on the coarse mesh: one simplified
// for its geometry only ("-norfac 0") follows the noise more closely and predicts the best weight about half as
// accurately (mean |log2| error .48 versus .29 over the calibration scans), and so may a change of the defaults of
// MeshSimplifier.
[[nodiscard]] float estimate_vspring(const GMesh& gmesh, CArrayView<Point> points, CArrayView<Vector> normals) {
  HH_TIMER("_estimate");
  const int npts = points.num();
  assertx(npts >= 2 && normals.num() == npts);
  const Array<Vector> unit_normals{normals | views::transform([](const Vector& n) { return ok_normalized(n); })};
  // PointSpatial requires the unit cube.
  const Bbox bbox{concatenate(points, gmesh.vertices() | views::transform([&](Vertex v) { return gmesh.point(v); }))};
  const Frame frame = bbox.get_frame_to_small_cube();
  const float frame_scale = frame[0, 0];
  const Array<Point> points_cube{points | views::transform([&](const Point& p) { return p * frame; })};
  const PointSpatial spatial(points_cube, {});

  // The point spacing s.
  float spacing;
  {
    HH_TIMER("__spacing");
    Array<float> nearest_distance(npts);
    parallel_for({.cycles_per_elem = 2'000}, range(npts), [&](const int i) {
      auto search = spatial.search(points_cube[i]);
      int count = 0;
      for (const auto [j, d2] : search | truncate(2)) {  // The first result is the point itself (or a duplicate).
        dummy_use(j);
        if (++count == 2) nearest_distance[i] = sqrt(d2) / frame_scale;
      }
    });
    spacing = float(median(nearest_distance));
    assertx(spacing > 0.f);
  }
  const float points_per_vertex = float(npts) / float(gmesh.num_vertices());
  const int kv = max(1, int(std::nearbyint(points_per_vertex)));  // Rounding half to even, as Python's round().

  // The coarse mesh.
  GMesh coarse;
  {
    HH_TIMER("__coarse");
    const int target = max(int(npts / 3.5), 1);
    MeshSimplifier simplifier{WorkMesh(gmesh)};  // The mesh still has its stored normals.
    if (gmesh.num_faces() > target) simplifier.simplify({.nfaces = target, .norfac = 8.f, .verb = 0});
    coarse = simplifier.mesh().extract_gmesh();
  }

  // The curvature kappa_c of the coarse mesh.
  float kappa_s;
  {
    HH_TIMER("__curvature");
    const Array<Vertex> vertices{coarse.vertices()};
    Map<Vertex, int> vertex_index;
    for_int(i, vertices.num()) vertex_index.enter(vertices[i], i);
    const auto face_normal = [&](Face f) {
      const Vec3<Point> tri = coarse.triangle_points(f);
      return ok_normalized(cross(tri[0], tri[1], tri[2]));
    };
    // The vertex normals, as the sums of the face normals weighted by the face angles at the vertex.
    Array<Vector> vertex_normals(vertices.num());
    parallel_for({.cycles_per_elem = 500}, range(vertices.num()), [&](const int i) {
      const Point& p = coarse.point(vertices[i]);
      Vector sum{};
      for (Corner c : coarse.corners(vertices[i])) {
        const Vector u = ok_normalized(coarse.point(coarse.corner_vertex(coarse.ccw_face_corner(c))) - p);
        const Vector w = ok_normalized(coarse.point(coarse.corner_vertex(coarse.clw_face_corner(c))) - p);
        sum += face_normal(coarse.corner_face(c)) * std::atan2(mag(cross(u, w)), dot(u, w));
      }
      vertex_normals[i] = ok_normalized(sum);
    });
    // For each vertex, the mean over the edges of its faces (so an interior edge counts twice and a boundary edge
    // once) of the change of the vertex normal per edge length.
    Array<float> vertex_curvature(vertices.num());
    parallel_for({.cycles_per_elem = 500}, range(vertices.num()), [&](const int i) {
      const Point& p = coarse.point(vertices[i]);
      double sum = 0.;
      int count = 0;
      const auto add = [&](Vertex w) {
        const float len = dist(p, coarse.point(w));
        sum += dist(vertex_normals[i], vertex_normals[vertex_index.get(w)]) / max(len, 1e-30f);
        count++;
      };
      for (Corner c : coarse.corners(vertices[i])) {
        add(coarse.corner_vertex(coarse.ccw_face_corner(c)));
        add(coarse.corner_vertex(coarse.clw_face_corner(c)));
      }
      vertex_curvature[i] = float(sum / max(count, 1));
    });
    kappa_s = float(median(vertex_curvature)) * spacing;
    assertx(kappa_s > 0.f);
  }

  // The vertex-scale noise sigma_v.
  float sigma_v;
  {
    HH_TIMER("__vnoise");
    constexpr int k_num_queries = 50'000, k_big = 256;
    const int num_queries = min(k_num_queries, npts), max_candidates = min(3 * k_big, npts);
    Array<int> queries{range(npts)};  // A random subset, by a partial Fisher-Yates shuffle.
    Random random(1);
    for_int(i, num_queries) std::swap(queries[i], queries[i + int(random.get_unsigned(unsigned(npts - i)))]);
    queries.resize(num_queries);
    // For each query, the (up to k_big) nearest points on the same side, among the max_candidates nearest.
    Array<Array<int>> neighbors(num_queries);
    Array<bool> needed(npts, false);
    parallel_for({.cycles_per_elem = 50'000}, range(num_queries), [&](const int iq) {
      const int q = queries[iq];
      Array<int>& ar = neighbors[iq];
      ar.reserve(k_big);
      auto search = spatial.search(points_cube[q]);
      for (const auto [j, d2] : search | truncate(max_candidates)) {  // Including the point itself.
        dummy_use(d2);
        if (dot(unit_normals[j], unit_normals[q]) > .5f) {
          ar.push(j);
          if (ar.num() == k_big) break;
        }
      }
    });
    for (const auto& ar : neighbors)
      for (const int j : ar) needed[j] = true;
    // The signed distance of each needed point to the coarse mesh (positive on the side of the face normals).
    const Array<int> needed_points{range(npts) | views::filter([&](int i) { return needed[i]; })};
    Array<float> signed_distance(npts, 0.f);
    const MeshSearch mesh_search(coarse, {});
    parallel_for({.cycles_per_elem = 3'000}, range(needed_points.num()), [&](const int k) {
      const int i = needed_points[k];
      const auto [f, bary, clp, d2] = mesh_search.search(points[i], nullptr);
      dummy_use(bary);
      const Vec3<Point> tri = coarse.triangle_points(f);
      signed_distance[i] = dot(points[i] - clp, cross(tri[0], tri[1], tri[2])) < 0.f ? -sqrt(d2) : sqrt(d2);
    });
    Array<float> values(num_queries);
    parallel_for({.cycles_per_elem = 1'000}, range(num_queries), [&](const int iq) {
      const Array<int>& ar = neighbors[iq];
      double sum_small = 0., sum_big = 0.;
      for_int(k, ar.num()) {
        if (k < kv) sum_small += signed_distance[ar[k]];
        sum_big += signed_distance[ar[k]];
      }
      values[iq] = float(abs(sum_small / max(min(kv, ar.num()), 1) - sum_big / max(ar.num(), 1)));
    });
    sigma_v = 1.4826f * float(median(values));
  }

  const float estimate = .297f * square(sigma_v / spacing) * std::pow(kappa_s, -1.78f);
  showdf("Estimate of -vspring:\n");
  showdf(" points: %d\n", npts);
  showdf(" mesh vertices: %d\n", gmesh.num_vertices());
  showdf(" points per vertex n_p: %.4g\n", points_per_vertex);
  showdf(" point spacing s (median nearest-neighbor distance): %.4g\n", spacing);
  showdf(" coarse mesh faces: %d\n", coarse.num_faces());
  showdf(" relative coarse-mesh curvature kappa_c*s: %.4g\n", kappa_s);
  showdf(" relative vertex-scale noise sigma_v/s: %.4g\n", sigma_v / spacing);
  return estimate;
}

// Print "-vspring v", the weight that estimate_vspring() derives from the points and the mesh as read, and exit.
void do_estimatevspring() {
  if (!pt.co.num() || mesh.empty()) assertnever("-estimatevspring requires the points (-fi) and the mesh (-mf)");
  if (g_normals_removed || pt.cmf[0]) assertnever("-estimatevspring must precede every operation");
  if (!pt.nor.num()) assertnever("-estimatevspring requires point normals; give -vspring instead");
  if (have_quads) assertnever("-estimatevspring requires a triangle mesh");
  const float estimate = estimate_vspring(mesh, pt.co, pt.nor);
  std::cout << sform("-vspring %.4g\n", estimate);
  std::cout.flush();
  hh_clean_up();
  std::cerr.flush();
  exit_immediately(0);  // Skip the remaining arguments and the destruction of the meshes.
}

void do_reconstruct() {
  HH_TIMER("reconstruct");
  if (!spring) spring = k_spring_sched[0];
  perhaps_initialize();
  // A subsequent "-gfit 30" no longer measurably improved the final energy, because its alternating projections
  //  hardly let the vertices slide along the surface.
  do_fgfit(Args{"0"}.use());  // -fgfit 0
  apply_schedule();
}

void do_simplify() {
  HH_TIMER("simplify");
  if (!spring) spring = k_spring_sched[0];
  perhaps_initialize();
  apply_schedule();
}

void do_quicksimplify() {
  HH_TIMER("quicksimplify");
  const float gfliter = fliter;
  constexpr auto k_spring_sched2 = V(1e-2f, 1e-4f);
  spring = k_spring_sched2[0];
  perhaps_initialize();
  for_int(i, k_spring_sched2.num()) {
    spring = k_spring_sched2[i];    // -spring f
    do_lfit(Args{"1", "3"}.use());  // -lfit 1 3
    fliter = gfliter * (i + 1 < k_spring_sched2.num() ? .50f : .25f);
    do_stoc();
    do_lfit(Args{"1", "3"}.use());  // -lfit 1 3
  }
}

void do_zippysimplify() {
  HH_TIMER("zippysimplify");
  // Note: the schedule {1e-2f, 1e-4f} seems preferable because it biases triangulations of planar regions to
  //  avoid long skinny triangles, as opposed to ending with no spring energy at all.
  // Removing springs completely causes problems.
  constexpr auto k_spring_sched2 = V(1e-2f, 1e-4f);
  // constexpr auto k_spring_sched2 = V(0.f);         // Try no springs.
  // constexpr auto k_spring_sched2 = V(1e-2f, 0.f);  // Try no springs at end.
  spring = k_spring_sched2[0];
  perhaps_initialize();
  for (const float spr : k_spring_sched2) {
    spring = spr;  // -spring f
    fliter = 0;
    do_stoc();
  }
}

}  // namespace

int main(int argc, const char** argv) {
  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-toply");
  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-estimatevspring");
  ParseArgs args(argc, argv);
  HH_ARGSD(mfilename, "file.{m,ply} : initial mesh (can be '-')");
  HH_ARGSD(filename, "file.{pts,ply} : point data (can be '-')");
  HH_ARGSP(crep, "v : set representation energy");
  HH_ARGSD(reconstruct, ": apply surface reconstruction schedule");
  HH_ARGSD(simplify, ": apply mesh simplification schedule");
  HH_ARGSD(quicksimplify, ": fast simplification");
  HH_ARGSD(zippysimplify, ": faster simplification");
  HH_ARGSC("", ":");
  HH_ARGSP(spring, "tension : set spring constant");
  HH_ARGSP(vspring, "tension : set vertex spring constant (fgfit only)");
  HH_ARGSP(bspring, "w : bending part of vertex spring (fgfit only)");
  HH_ARGSP(tspring, "w : tangential part of vertex spring (fgfit only)");
  HH_ARGSP(nspring, "tension : set normal spring constant (fgfit only)");
  HH_ARGSP(dihfac, "val : set edge dihedral energy factor");
  HH_ARGSP(dihpower, "pow : set edge dihedral energy exponent");
  HH_ARGSP(restrictfproject, "int : 0=never, 1=first_iter, 2=always");
  HH_ARGSC("", ":");
  HH_ARGSD(outlierdelete, "dist : remove points farther than dist from initial mesh");
  HH_ARGSD(gfit, "niter : do global fit (0=until convergence)");
  HH_ARGSD(fgfit, "neval : do L-BFGS global fit (0=until convergence)");
  HH_ARGSD(postfit, ": refit a mesh: -fgfit 0");
  HH_ARGSP(outlierlayer, "f : in postfit, drop points > f layer thicknesses");
  HH_ARGSD(estimatevspring, ": print the -vspring for postfit, and exit");
  HH_ARGSD(stoc, ": do local stochastic mesh operations");
  HH_ARGSP(batch, "n : edges tried concurrently (affects result)");
  HH_ARGSP(affect, "i : edges retried after a change (0=none..4)");
  HH_ARGSD(lfit, "ni nli : do ni iters, each nli local fits");
  HH_ARGSD(four1split, ": do global four-to-one split");
  HH_ARGSD(outmesh, "file.m : output current mesh to file");
  HH_ARGSC("", ":");
  HH_ARGSD(pclp, ": print projections onto mesh (lines)");
  HH_ARGSD(record, "file.m : send orig + changes to file");
  HH_ARGSF(nooutput, ": don't print final mesh on stdout");
  args.f("-toply[", toply, ": output ply (vertex per wedge) at end");
  HH_ARGSP(verb, "i : verbosity level (1=avg, 2=more, 3=lots, 4=huge)");
  HH_ARGSC("", ":");
  HH_ARGSF(boundaryfixed, ": fix the boundary for fgfit");
  HH_ARGSP(crbf, "ratio : set repr. energy boundary factor");
  HH_ARGSP(spbf, "ratio : set spring constant boundary factor");
  HH_ARGSP(fliter, "factor : modify # local iters done in stoc");
  HH_ARGSP(feswaasym, "f : set drss threshold (fraction of crep)");
  {
    HH_TIMER("Meshfit");
    g_header = args.header();
    args.parse();
    show_header();
    perhaps_initialize();
    analyze_mesh("FINAL");
  }
  hh_clean_up();
  if (!nooutput) {
    mark_mesh();
    if (toply) {
      write_ply(std::cout, mesh.to_ply());
    } else {
      mesh.write(std::cout);
    }
  }
  mesh.record_changes(nullptr);
  wf_record.reset();
  return 0;
}
