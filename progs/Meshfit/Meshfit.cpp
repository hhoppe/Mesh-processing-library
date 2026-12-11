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
#include "libHh/PointsInput.h"
#include "libHh/Polygon.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Set.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"
#include "libHh/TriangleFaceSpatial.h"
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
// The vertex springs and normal springs below are only used in fgfit.
// A vertex spring, on mag2(v - average(neighbors of v)), penalizes bending rather than size; on the boundary, the
// neighbors are the two adjacent boundary vertices.
float vspring = 0.f;
// During fgfit, the vertex spring of each vertex can be multiplied by a weight that grows (up to a cap) in three
// independent situations, each enabled by setting its cap > 1; the weight is the largest of the boosts:
// - vsprsparse: few points project onto the faces of the vertex's 2-ring (fewer than vsprsparsefrac times the
//   average number), counting only points whose normal (if any) does not oppose the face normal;
// - vsprincoherent: the normals of those points disagree (their coherence, see compute_vspring_weights(), is below
//   .95), as for grazing scans of narrow creases or points from two facing surfaces;
// - vsprcrumple: the mesh is crumpled at the vertex (its normal deviates by more than 10 degrees from the average of
//   its neighbors' normals); as this measures the current fit, it acts from a second fgfit on.
float vsprsparse = 0.f;
float vsprsparsefrac = .5f;
float vsprincoherent = 0.f;
float vsprcrumple = 0.f;
// With datanorangle > 0, fgfit ignores each point whose normal deviates by more than datanorangle degrees from the
// normal of the face onto which it projects at the start, such as a point of a facing surface across a narrow crease.
float datanorangle = 0.f;
// With datarobust k > 0, fgfit gives each point the weight 1 if its distance d to the mesh is at most k sigma and
// (k sigma / d)^2 otherwise, where sigma = 1.4826 median(d) at the start, so that outliers (e.g., mixed pixels at
// depth discontinuities of range scans) pull less; the pull of a point beyond k sigma decreases with its distance.
float datarobust = 0.f;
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

// During fgfit with datanorangle or datarobust, the weights of the points in the data energy, fixed at the start so
// that the energy stays smooth.
std::optional<Array<float>> g_point_weight;

float point_weight(int i) { return g_point_weight ? (*g_point_weight)[i] : 1.f; }

double get_edis() {
  double edis = 0.;
  for_int(i, pt.co.num()) edis += point_weight(i) * dist2(pt.co[i], pt.clp[i]);
  return edis;
}

// Computes the weights of the points for datanorangle and datarobust.
Array<float> compute_point_weights() {
  Array<float> weights(pt.co.num(), 1.f);
  if (datarobust > 0.f) {
    Array<float> dists(pt.co.num());
    for_int(i, pt.co.num()) dists[i] = dist(pt.co[i], pt.clp[i]);
    const float threshold = datarobust * 1.4826f * median(dists);
    int num_downweighted = 0;
    for_int(i, pt.co.num()) {
      if (dists[i] > threshold) {
        weights[i] = square(threshold / dists[i]);
        num_downweighted++;
      }
    }
    if (verb >= 1)
      showdf("datarobust: threshold %g; downweighting %d of %d points\n", threshold, num_downweighted, pt.co.num());
  }
  if (datanorangle == 0.f) return weights;
  assertx(pt.nor.num());
  const float min_cos = std::cos(rad_from_deg(datanorangle));
  int num_ignored = 0;
  for_int(i, pt.co.num()) {
    const Vec3<Point> tri = mesh.triangle_points(pt.cmf[i]);
    Vector fnor = cross(tri[0], tri[1], tri[2]);
    if (fnor.normalize() && dot(fnor, pt.nor[i]) < min_cos) {  // (A degenerate face has no normal.)
      weights[i] = 0.f;
      num_ignored++;
    }
  }
  if (verb >= 1) showdf("datanorangle: ignoring %d of %d points\n", num_ignored, pt.co.num());
  return weights;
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

// During fgfit with vsprsparse, vsprincoherent, or vsprcrumple, the per-vertex weights of the vertex springs, fixed
// at the start (like the face data normals below) so that the energy stays a smooth function of the vertex positions.
std::optional<Map<Vertex, float>> g_vspring_weight;

float vspring_weight(Vertex v) { return g_vspring_weight ? g_vspring_weight->get(v) : 1.f; }

// Computes the weights of the vertex springs from the points currently projecting onto the faces and from the mesh.
Map<Vertex, float> compute_vspring_weights() {
  // For each vertex, the number of points projecting onto the faces of its 2-ring, and the coherence of their
  // normals: mag(sum of the normals) / count, which is 1 if all the normals are equal and decreases as they disagree
  // (e.g., about .7 for normals spread over a 90-degree cone); it is 1 when there are no points or normals.
  Map<Vertex, int> counts;
  Map<Vertex, float> coherences;
  Set<Face> ring2;
  for (Vertex v : mesh.vertices()) {
    ring2.clear();
    for (Vertex w : mesh.vertices(v))
      for (Face f : mesh.faces(w)) ring2.add(f);
    int count = 0;
    Vector sum_nor(0.f, 0.f, 0.f);
    for (Face f : ring2) {
      const Vec3<Point> tri = mesh.triangle_points(f);
      const Vector fnor = cross(tri[0], tri[1], tri[2]);
      for (const int pi : f_setpts(f)) {
        // As in face_data_normal(), a point whose normal opposes the face normal (typically from the other side of
        // a thin structure) does not count as support.
        if (!pt.nor.num() || dot(pt.nor[pi], fnor) > 0.f) count++;
        if (pt.nor.num()) sum_nor += pt.nor[pi];
      }
    }
    counts.enter(v, count);
    coherences.enter(v, pt.nor.num() && count ? mag(sum_nor) / count : 1.f);
  }
  const double mean_count = mean<double>(counts.values());
  // For each vertex, its unit normal (the sum of the face normals weighted by area), or zero if that sum is zero,
  // which happens when the vertex is folded: the sum is twice the vector area of the polygon of its neighbors.
  Map<Vertex, Vector> vnors;
  if (vsprcrumple > 1.f) {
    for (Vertex v : mesh.vertices()) {
      Vector sum(0.f, 0.f, 0.f);
      for (Face f : mesh.faces(v)) {
        const Vec3<Point> tri = mesh.triangle_points(f);
        sum += cross(tri[0], tri[1], tri[2]);
      }
      vnors.enter(v, ok_normalized(sum));
    }
  }
  constexpr float k_coherent = .95f, k_incoherent = .6f;
  const float cos_smooth = std::cos(rad_from_deg(10.f)), cos_crumpled = std::cos(rad_from_deg(30.f));
  Map<Vertex, float> weights;
  int num_boosted = 0;
  for (Vertex v : mesh.vertices()) {
    // Each boost ramps from 0 (no boost) to 1 (the full cap).
    const float sparse = max(0.f, 1.f - float(counts.get(v) / (vsprsparsefrac * mean_count)));
    const float incoherent = std::clamp((k_coherent - coherences.get(v)) / (k_coherent - k_incoherent), 0.f, 1.f);
    float extra = 0.f;  // The weight minus 1.
    if (vsprsparse > 1.f) extra = max(extra, (vsprsparse - 1.f) * square(sparse));
    if (vsprincoherent > 1.f) extra = max(extra, (vsprincoherent - 1.f) * square(incoherent));
    if (vsprcrumple > 1.f) {
      Vector sum_nbr_nor(0.f, 0.f, 0.f);
      for (Vertex w : mesh.vertices(v)) sum_nbr_nor += vnors.get(w);
      // A folded vertex (zero normal), or one whose neighbors' normals cancel, is fully crumpled.
      const float cos_nbr = sum_nbr_nor.normalize() ? dot(vnors.get(v), sum_nbr_nor) : -1.f;
      const float crumpled = std::clamp((cos_smooth - cos_nbr) / (cos_smooth - cos_crumpled), 0.f, 1.f);
      extra = max(extra, (vsprcrumple - 1.f) * square(crumpled));
    }
    weights.enter(v, 1.f + extra);
    if (extra > 0.f) num_boosted++;
  }
  if (verb >= 1)
    showdf("vspring weights: mean 2-ring support %.1f points; %d of %d vertices boosted\n", mean_count, num_boosted,
           mesh.num_vertices());
  return weights;
}

double get_evspr() {
  if (vspring == 0.f) return 0.;
  double sum = 0.;
  for (Vertex v : mesh.vertices()) sum += vspring_weight(v) * mag2(vspring_vector(v).first);
  return sum * vspring;
}

// During fgfit, the face data normals are frozen at their initial values, so that the energy of the normal springs
// is a smooth (quadratic) function of the vertex positions; otherwise it jumps whenever a point projects onto another
// face, which makes the line searches fail.
std::optional<Map<Face, Vector>> g_frozen_face_nor;

// Returns the sum of the normals of the points projecting onto face f (with vertices va), omitting those of points
// whose normal opposes the face normal, which typically come from the other side of a thin structure.
Vector face_data_normal(Face f, CArrayView<Vertex> va) {
  if (g_frozen_face_nor) {
    const Vector* pnor = g_frozen_face_nor->find_ptr(f);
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
    if (g_frozen_face_nor ? !g_frozen_face_nor->contains(f) : f_setpts(f).empty()) continue;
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

// The energy of the edge springs and of the vertex and normal springs (the latter two only used in fgfit).
double get_espr() { return get_eespr() + get_evspr() + get_enspr(); }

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
    // Without allow_local_project, the search ignores any hint face.  The points may lie outside the bbox of the mesh.
    const Bbox mesh_bbox{mesh.vertices() | views::transform([&](Vertex v) { return mesh.point(v); })};
    const MeshSearch mesh_search(mesh, {.bbox = bbox_union(gbbox, mesh_bbox)});
    parallel_for({.cycles_per_elem = 2'000}, range(pt.co.num()), [&](const int i) {
      const auto result = mesh_search.search(pt.co[i], nullptr);
      ar_face[i] = result.f;
      pt.clp[i] = result.clp;
    });
  } else {
    Array<TriangleFace> trianglefaces;
    Polygon poly(4);
    for (Face f : mesh.faces()) {
      if (mesh.is_triangle(f)) {
        Vec3<Point> triangle = mesh.triangle_points(f);
        for_int(i, 3) triangle[i] *= xform;
        trianglefaces.push({triangle, f});
      } else {
        mesh.polygon(f, poly);
        assertx(poly.num() == 4);
        if (dist2(poly[0], poly[2]) > dist2(poly[1], poly[3]) * square(k_gim_diagonal_factor))
          rotate(poly, poly.begin() + 1);
        for_int(i, 4) poly[i] *= xform;
        trianglefaces.push({V(poly[0], poly[1], poly[2]), f});
        trianglefaces.push({V(poly[0], poly[2], poly[3]), f});
      }
    }
    // const int gridn = nv < 10'000 ? 15 : nv < 30'000 ? 25 : 35
    const int gridn = clamp(int(sqrt(mesh.num_faces() * .05f)), 15, 200);
    TriangleFaceSpatial spatial(trianglefaces, gridn);  // Not MeshSearch because of triangulated mesh quads.
    parallel_for({.cycles_per_elem = 2'000}, range(pt.co.num()), [&](const int i) {
      SpatialSearch<TriangleFace*> ss(&spatial, pt.co[i] * xform);
      const TriangleFace* triangleface = (*ss.begin()).id;
      ar_face[i] = triangleface->face;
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

void do_mfilename(Args& args) {
  HH_TIMER("_mfilename");
  assertx(mesh.empty());
  RFile fi(args.get_filename());
  GMeshInput input(fi());
  show_header();
  input.read(mesh);
  // Remove any normals, which would become stale as the vertices move.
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
  const PointSet point_set = PointsInput(fi()).read();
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
  assertw(spring > 0 || vspring > 0);  // Just warn the user.
  if (nspring) assertx(pt.nor.num());  // The normal springs require point normals.
  if (pt.cmf[0]) return;               // Already initialized.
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

// Write the mesh and then the stream of its changes to a file.
void do_record(Args& args) {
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

// Test using:
// Meshfit -mf demos/results/mannequin.opt.m -fi demos/data/mannequin.pts -spr 1e-2 -verb 3 -fgfit 60 >~/tmp/mannequin.fgfit.m && g3d_cmp demos/results/mannequin.opt.m ~/tmp/mannequin.fgfit.m -key DmDe
void do_fgfit(Args& args) {
  // Improve fit for constant simplicial complex.
  perhaps_initialize();
  HH_TIMER("_fgfit");
  const int niter = args.get_int();
  assertx(pt.co.num() && !mesh.empty());
  if (verb >= 2) showdf("\n");
  if (verb >= 1)
    showdf("Beginning fgfit, %d iterations, spr=%g vspr=%g nspr=%g dihfac=%g\n", niter, spring, vspring, nspring,
           dihfac);
  // Evaluation objective for nonlinear optimization; see k_fgfit_scale.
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
        const float weight = point_weight(i);
        if (!weight) {
          contribution.num = 0;
          return;
        }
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
          contribution.vd[k] = vtop * (-2.f * weight * baryk);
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
          const Vector vd = h * (2.f * vspring * vspring_weight(v));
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
    // face data normals here.  Outside of fgfit, g_frozen_face_nor is unset, and the normal-spring energy reported by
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
  if (vspring && (vsprsparse > 1.f || vsprincoherent > 1.f || vsprcrumple > 1.f))
    g_vspring_weight = compute_vspring_weights();
  if (datanorangle > 0.f || datarobust > 0.f) g_point_weight = compute_point_weights();
  EvalGrad eval_grad;
  eval_grad._niter = niter;
  if (getenv_string("NLOPT_DEBUG") == "") my_setenv("NLOPT_DEBUG", "1");
  const auto func_eval = [&](ArrayView<double> ret_grad) { return eval_grad.feval(ret_grad); };
  NonlinearOptimization opt(eval_grad._x, func_eval);
  assertx(niter >= 0);
  if (niter) {
    opt.set_max_neval(niter + 1);
  } else {
    opt.set_max_neval(k_max_fgfit_neval);
    opt.set_min_relative_decrease(k_fgfit_min_relative_decrease, k_fgfit_window);
  }
  // Record only the accepted iterates, not the trial points of the line searches.
  std::ostream* const os = mesh.record_changes(nullptr);
  if (os)
    opt.set_iteration_callback([&] {
      mesh.record_changes(os);
      for (Vertex v : eval_grad._iv) mesh.set_point(v, mesh.point(v));
      record_comment("frame fgfit");
      mesh.record_changes(nullptr);
    });
  assertw(opt.solve());
  g_frozen_face_nor.reset();
  g_vspring_weight.reset();
  g_point_weight.reset();
  mesh.record_changes(os);
  if (0) eval_grad.unpack_vertices();  // Unnecessary because _x was the last state evaluated using EvalGrad::feval().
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
  ParseArgs args(argc, argv);
  HH_ARGSD(mfilename, "file.m : initial mesh (can be '-')");
  HH_ARGSD(filename, "file.pts : point data (can be '-')");
  HH_ARGSP(crep, "v : set representation energy");
  HH_ARGSD(reconstruct, ": apply surface reconstruction schedule");
  HH_ARGSD(simplify, ": apply mesh simplification schedule");
  HH_ARGSD(quicksimplify, ": fast simplification");
  HH_ARGSD(zippysimplify, ": faster simplification");
  HH_ARGSC("", ":");
  HH_ARGSP(spring, "tension : set spring constant");
  HH_ARGSP(vspring, "tension : set vertex spring constant (fgfit only)");
  HH_ARGSP(vsprsparse, "cap : boost vspring up to cap where data is sparse");
  HH_ARGSP(vsprsparsefrac, "f : sparse means below f * mean 2-ring count");
  HH_ARGSP(vsprincoherent, "cap : boost vspring where data normals disagree");
  HH_ARGSP(vsprcrumple, "cap : boost vspring where the mesh is crumpled");
  HH_ARGSP(datanorangle, "deg : in fgfit, ignore points with normal off face's");
  HH_ARGSP(datarobust, "k : in fgfit, Huber-weight points beyond k sigma");
  HH_ARGSP(nspring, "tension : set normal spring constant (fgfit only)");
  HH_ARGSP(dihfac, "val : set edge dihedral energy factor");
  HH_ARGSP(dihpower, "pow : set edge dihedral energy exponent");
  HH_ARGSP(restrictfproject, "int : 0=never, 1=first_iter, 2=always");
  HH_ARGSC("", ":");
  HH_ARGSD(outlierdelete, "dist : remove points farther than dist from initial mesh");
  HH_ARGSD(gfit, "niter : do global fit (0=until convergence)");
  HH_ARGSD(fgfit, "neval : do L-BFGS global fit (0=until convergence)");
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
