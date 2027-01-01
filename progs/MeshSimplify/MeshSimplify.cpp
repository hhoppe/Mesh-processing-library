// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/A3dStream.h"  // A3dColor
#include "libHh/Args.h"
#include "libHh/Array.h"
#include "libHh/Bbox.h"
#include "libHh/BinaryIO.h"
#include "libHh/BinarySearch.h"
#include "libHh/BoundingSphere.h"
#include "libHh/ConsoleProgress.h"
#include "libHh/Facedistance.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"  // dihedral_angle_cos()
#include "libHh/LineWriter.h"
#include "libHh/LinearFunc.h"
#include "libHh/LinearProgram.h"  // maximize_over_halfspaces()
#include "libHh/Map.h"
#include "libHh/MathOp.h"
#include "libHh/Matrix.h"
#include "libHh/MeshOp.h"  // Vnors
#include "libHh/Parallel.h"
#include "libHh/Polygon.h"
#include "libHh/PriorityQueue.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Set.h"
#include "libHh/Timer.h"
#include "libHh/Vec.h"
#include "progs/MeshSimplify/BaseQem.h"
using namespace hh;

namespace {

// If disabled, use "-minqem" instead of point sampling.  (usually defined).
#define ENABLE_FACEPTS

// If disabled, avoid meshes with color to avoid fptcolor.  (usually not defined) (but needed for demos mandrill).
#define ENABLE_FPTCOLOR

// If disabled, use "-minqem" or "-norfac 0" to avoid ftpnor.  (usually defined).
#define ENABLE_FPTNOR

// If disabled, use "-minqem" or "-neptfac 0" to avoid edge points.  (usually defined).
#define ENABLE_EDGEPTS

// If disabled, do not use "-qemcache" (cache quadric error metric on faces).  (usually defined).
#define ENABLE_QEMCACHE

// If disabled, uses single-precision QEM floats. (usually defined).
#define QEM_DOUBLE

//  (usually undefined).
// #define ENABLE_TVC

// ***

#if 1
#define SSTATV2(Svar, v) dummy_use(v)
#else
// Allocating a Stat with is_static=true is not thread-safe, i.e. within a parallel_for().
#define SSTATV2(Svar, v)                             \
  do {                                               \
    static Stat HH_ID(Svar)(#Svar, verb >= 2, true); \
    if (verb >= 2) HH_ID(Svar).enter(v);             \
  } while (false)
#endif

// *** MISC

// Analysis of memory requirement:
//
//  #fpts == 3* #vertices (if random face sampling + vertices)
//  #epts == ?1.5 * #vertices (based on cessna etc...)
//
//  GMesh: 360 bytes/vertex (as for all the sizes below, with 32-bit pointers; now 672 bytes, see Mesh.cpp)
//
//  Sacs:
//   f_setpts: (4+5+3.0/2*2)*4 *2f/v == 96 bytes/vertex
//   e_setpts: (4+0+1.5/3*2)*4 *3e/v == 60 bytes/vertex
//   f_matid:  (1)*4           *2f/v == 8 bytes/vertex
//   c_wedge_id: (1)*4         *6c/v == 24 bytes/vertex
//
//  Array<WedgeInfo> : 8*4     *1w/v == 32 bytes/vertex
//
//  pqecost: 5*4              *3e/v == 60 bytes/vertex
//
//  fptinfo: (13)*4          *3.0p/v == 156 bytes/vertex
//  eptinfo: (5)*4           *1.5p/v == 30 bytes/vertex
//
//  Total so far: 826 bytes/vertex
//
//  ?qem: (10)*4               *1q/v ==   40 bytes/vertex
//
// Practical result: simplification of gcanyon_sq513:
//  (with no random face sampling and no epts)
//  get size=14108 rss=12000  (tested using su -c "squeeze -m 15")
//  uses about 192 MiB  -> 765 bytes/vertex

// Notes:
// - springs seem somewhat useful; they cannot be removed entirely.
//    (e.g. in key.np10000.crep1e-5.spr0.m , the ring starts folding inwards, and there are several bad folds)

// With -vsgeom and !qemgh98 and qemlocal, omit introducing any Qem struct, and let qemcache default back to false?
// Instead, develop a new WMeshSimplify program.

// Gather a ring of vertices around vertex v.
auto gather_vertex_ring(const GMesh& mesh, Vertex v) {
  InlinedArray<Vertex, 16> va;  // Without heap allocation for vertex degrees below 16.
  for (Vertex w = mesh.most_clw_vertex(v);;) {
    va.push(w);
    w = mesh.ccw_vertex(v, w);
    if (w == va[0]) {
      va.push(w);
      break;
    }
    if (!w) break;
  }
  return va;
}

// Returns the smallest dihedral value in the would-be mesh neighborhood around newp.
float min_local_dihedral(const GMesh& mesh, CArrayView<Vertex> va, const Point& newp) {
  const int nw = va.num();
  assertx(nw > 1);
  const bool open = va[0] != va.last();
  float min_dih = 10.f;
  // Remember: !open -> va[0] is repeated at end of va!.
  for_intL(i, 1, nw - open) {
    const int im1 = i - 1;
    int ip1 = i + 1;
    if (ip1 == nw) ip1 = 1;
    float dih;
    if (0) {
      dih = signed_dihedral_angle(newp, mesh.point(va[i]), mesh.point(va[ip1]), mesh.point(va[im1]));
      if (1) dih = dih < -8.f ? -2.f : std::cos(dih);
    } else {
      dih = dihedral_angle_cos(newp, mesh.point(va[i]), mesh.point(va[ip1]), mesh.point(va[im1]));
    }
    min_dih = min(min_dih, dih);
  }
  return min_dih;
}

// Returns the smallest dihedral value in the mesh neighborhood around vertex v.
float min_dihedral_about_vertex(const GMesh& mesh, Vertex v) {
  const auto va = gather_vertex_ring(mesh, v);
  return min_local_dihedral(mesh, va, mesh.point(v));
}

struct fptinfo {
  Point p;
  Face cmf;
  float dist2;
#if defined(ENABLE_FPTNOR)
  [[nodiscard]] auto& ptnor(this auto&& self) { return self._ptnor; }
  [[nodiscard]] auto& nordist2(this auto&& self) { return self._nordist2; }

 private:
  Vector _ptnor;    // k_undefined if undefined.
  float _nordist2;  // Always 0.f if ptnor undefined.
 public:
#else
  [[nodiscard]] Vector& ptnor() const { assertnever(""); }
  [[nodiscard]] float& nordist2() const { assertnever(""); }
#endif
#if defined(ENABLE_FPTCOLOR)
  [[nodiscard]] auto& ptcol(this auto&& self) { return self._ptcol; }
  [[nodiscard]] auto& coldist2(this auto&& self) { return self._coldist2; }

 private:
  A3dColor _ptcol;  // k_undefined if undefined.
  float _coldist2;  // Always 0.f if ptcol undefined.
 public:
#else
  [[nodiscard]] A3dColor& ptcol() const {
    assertnever_ret("");
    static A3dColor t;
    return t;
  }
  [[nodiscard]] float& coldist2() const {
    assertnever_ret("");
    static float t;
    return t;
  }
#endif
};
Array<fptinfo> fpts;  // Set $X$ of points sampled on faces.

struct eptinfo {
  Point p;
  Edge cme;  // Equals nullptr if retired.
  float dist2;
};
Array<eptinfo> epts;  // Set $X_{disc}$ sampled on sharp edges.

// Hash a point by its index in fpts or epts rather than by its address, so that the iteration order of a set of
// points (and therefore the floating-point sums in the fitting) does not vary from run to run.
struct hash_fpt {
  size_t operator()(const fptinfo* pfpt) const { return size_t(pfpt - fpts.data()); }
};
struct hash_ept {
  size_t operator()(const eptinfo* pept) const { return size_t(pept - epts.data()); }
};
using SetFpts = Set<fptinfo*, hash_fpt>;
using SetEpts = Set<eptinfo*, hash_ept>;

struct struct_f_setpts {
  ~struct_f_setpts() { ASSERTX(setpts.empty()); }
  SetFpts setpts;
};
#if defined(ENABLE_FACEPTS)
HH_SACABLE(struct_f_setpts);
HH_SAC_ALLOCATE_CD_FUNC(Mesh::MFace, struct_f_setpts, func_f_setpts);
inline SetFpts& f_setpts(Face f) { return func_f_setpts(f).setpts; }
#else
SetFpts& f_setpts(Face) {
  static SetFpts t;
  return t;
}
#endif

struct struct_e_setpts {
  ~struct_e_setpts() { ASSERTX(setpts.empty()); }
  SetEpts setpts;
};
#if defined(ENABLE_EDGEPTS)
HH_SACABLE(struct_e_setpts);
HH_SAC_ALLOCATE_CD_FUNC(Mesh::MEdge, struct_e_setpts, func_e_setpts);
inline SetEpts& e_setpts(Edge e) { return func_e_setpts(e).setpts; }
#else
SetEpts& e_setpts(Edge) {
  static SetEpts t;
  return t;
}
#endif

// ***

#if defined(QEM_DOUBLE)
using QemPrecision = double;
#else
using QemPrecision = float;
#endif
using AnyQem = BaseQem<QemPrecision>;
constexpr int k_qemsmax = 9;

using UniquePtrAnyQem = unique_ptr<AnyQem>;
#if defined(ENABLE_QEMCACHE)
HH_SACABLE(UniquePtrAnyQem);
HH_SAC_ALLOCATE_CD_FUNC(Mesh::MFace, UniquePtrAnyQem, f_qem_p);
#else
UniquePtrAnyQem& f_qem_p(Face) {
  assertnever_ret("");
  static UniquePtrAnyQem t;
  return t;
}
#endif
AnyQem& f_qem(Face f) { return *f_qem_p(f); }

// ***

Array<string> material_strings;

// Encodes the discrete material identifier of each face.
// Used in determining if discrete face attributes give rise to a sharp edge.
HH_SAC_ALLOCATE_FUNC(Mesh::MFace, int, f_matid);

struct WedgeInfo {
  A3dColor col;
  Vector nor;
  Uv uv;
};

Array<WedgeInfo> gwinfo;  // Indexed by c_wedge_id; gwinfo[0] is not used!

Array<unique_ptr<AnyQem>> gwq;  // Is empty() if !minqem || qemlocal; indexed by c_wedge_id.

HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, int, c_wedge_id);  // Wedge id's of mesh corners.

inline WedgeInfo& c_winfo(Corner c) { return gwinfo[c_wedge_id(c)]; }

struct P2WedgeInfo {
  Vec2<const WedgeInfo*> wi;
};

HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, int, v_desn);  // Number of descendants.
HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, int, v_desh);  // Height of descendant tree.

HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, BoundingSphere, v_bsphere);

HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, bool, v_global);  // The vertex is a feature.

HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, Point, v_sph);  // Spherical parameterization.

// Information relating to the mesh neighborhood following a speculative edge collapse.
// Note that this information is independent of orientation of edge (v1, v2).
struct NewMeshNei : noncopyable {
  ~NewMeshNei() {
    for (AnyQem* qemp : ar_wq) delete qemp;
  }
  // The inline capacities cover most neighborhoods; the new vertex ring has on average about 9 faces.
  InlinedArray<Vertex, 24> va;                // CCW, va[0] repeated if closed (== #faces + 1).
  InlinedArray<int, 4> ar_vdisc;              // Sharp edges, indices into va[].
  InlinedArray<Vec3<Corner>, 24> ar_corners;  // 3 corners for each face (third is center).

  InlinedArray<P2WedgeInfo, 24> ar_p2wi;  // The winfo of outside ar_corners.

  InlinedArray<int, 24> ar_nwid;    // For each new corner, new fake wedge id.
  InlinedArray<int, 4> ar_rwid_v1;  // For each nwid, would-be real wid on v1.
  InlinedArray<int, 4> ar_rwid_v2;  // For each nwid, would-be real wid on v2.

  Array<fptinfo*> ar_fpts;  // Face points projecting onto neighborhood.

  Array<eptinfo*> ar_epts;       // Edge points (excluding eptretire).
  Array<eptinfo*> ar_eptretire;  // Edge points to retire.
  Array<int> ar_eptv;            // For ar_epts[], index in va of sharp edge.

  InlinedArray<AnyQem*, 4> ar_wq;  // qem for each nwid (new'ed); not unique_ptr<AnyQem> because
  //  QemOfDim<T>::compute_minp*() recasts arg type from BaseQem<T>::compute_minp*().
};

// Parameterization of face points on would-be neighborhood.
struct Param {
  Array<int> ar_mini;   // Closest face, index into ar_corners.
  Array<Bary> ar_bary;  // Coordinates on face (using ar_corners).
};

constexpr float k_bad_dih = 1e28f;

class EdgeCostQueue : public UpdatablePriorityQueue<Edge> {
  using base = UpdatablePriorityQueue<Edge>;

 public:
  void clear() {
    _tot = 0.;
    _ntot = 0;
    base::clear();
  }
  void enter(Edge e, float pri) {
    if (pri < k_bad_dih) {
      _tot += pri;
      _ntot++;
    }
    base::enter(e, pri);
  }
  Edge remove_min() {
    const float opri = min_priority();
    if (opri < k_bad_dih) {
      _tot -= opri;
      --_ntot;
    }
    return base::remove_min();
  }
  void enter_unsorted(Edge e, float pri) {
    if (pri < k_bad_dih) {
      _tot += pri;
      _ntot++;
    }
    base::enter_unsorted(e, pri);
  }
  float remove(Edge e) {
    const float opri = base::remove(e);
    if (opri >= 0.f && opri < k_bad_dih) {
      _tot -= opri;
      --_ntot;
    }
    return opri;
  }
  float update(Edge e, float pri) {
    const float opri = base::update(e, pri);
    if (opri < 0.f) return opri;
    if (opri < k_bad_dih) {
      _tot -= opri;
      --_ntot;
    }
    if (pri < k_bad_dih) {
      _tot += pri;
      _ntot++;
    }
    return opri;
  }
  [[nodiscard]] double total_priority() const { return _tot; }
  [[nodiscard]] int total_num() const { return _ntot; }

 private:
  double _tot{0.};
  int _ntot{0};
};

int numpts = -1;              // Number of random sample pts (in addition to verts).
int nfaces = 0;               // Simplify to this # of faces.
int nvertices = 0;            // Simplify to this # of vertices.
bool nooutput = false;        // Do not write final mesh out.
int verb = 1;                 // Verbosity level.
int affectpq = 2;             // After ecol, quantity of cost updates.
bool miniiall = false;        // Always consider all 3 optimization starting points.
bool minii1 = false;          // Consider only minii == 1 starting point.
bool nominii1 = false;        // Consider only minii == {0, 2} starting points.
bool minii2 = false;          // Constrain minii == 2 in output file.
bool no_simp_bnd = false;     // Never involve boundary vertices.
bool keepuvcorners = false;   // For geometry image corners.
bool keepglobalv = false;     // Keep vertices that are tagged global.
bool sphericalparam = false;  // Maintain valid spherical param (using vertex "sph" keys).
bool attrib_project = false;  // Project vunified to update wedge attribs.
int strict_sharp = 0;         // Disallow discontinuity curve topological type changes {0, 1, 2}.
float colfac = .05f;          // Color rms (0..sqrt(3)) to dist/diam rms.
float norfac = .02f;          // Normal error (0..2) to dist/diam rms.
float desdfac = 0.f;          // Penalize diff max #desc to balance tree.
float desnfac = 0.f;          // Penalize sum #desc to balance tree.
float bspherefac = 0.f;       // Penalize hierarchical bounding spheres.
float edgepathfac = 0.f;      // Penalize edge path error.
float trishapepow = 1.f;      // Exponent on aspect ratio.
float trishapefac = 0.f;      // Penalize aspect ratio of triangles.
float trishapeafac = 0.f;     // Penalize aspect ratio times area.
float bndfac = 0.f;           // Encourage boundary edge removal.
bool tvcpqa = false;          // Use tvcfac*priority_queue_average_cost.
float tvcfac = 0.f;           // Encourage transparent vertex caching.
bool tvcowid = false;         // Compare tvc wedges in original mesh.
float neptfac = -1.f;         // Scale number of sharp edge samples.
float nbptfac = 10.f;         // Factor on neptfac for the boundary edges (only with minqem).
float gspring = 0.f;          // Force spring constant to this setting.
float gmindih = -1.f / 3.f;   // Minimum dihedral angle (== tetrahedron angle).
bool rnor001 = false;         // Compute residuals wrt Vector(0.f, 0.f, 1.f).
bool relerror = false;        // Measure relative instead of new error (OLD).
bool maxerr = false;          // Use maximum error of point samples.
bool terrain = false;         // Max error wrt grid.
string ter_grid;              // Terrain grid file.
bool gridushorts = false;     // Terrain grid contains ushort instead of float.
Vec2<int> grid_dims{0, 0};    // Dimensions of grid if original mesh is grid.
float gridzscale = 1.f;       // Scaling of grid height values.
bool minqem = false;          // Use quadric error metric.
bool minaps = false;          // Use appearance-space simplification (APS).
float aps_bnd_fac = 3.f;      // Increase perceptual importance of boundaries.
bool minrandom = false;       // Random sequence.
bool qemgh98 = false;         // Use QEM from G&H98 paper (vs. my own).
bool qemlocal = true;         // Memoryless QEM.
bool qemvolume = true;        // Linearly constrained to preserve volume (only for a fitted position: !no_fit_geom).
bool qemweight = true;        // Scale QEM with face_area / edge_len^2.
bool qemcache = true;         // Cache qem at faces (for qemlocal); faster execution but uses more memory..
bool no_fit_geom = false;     // Do not optimize geometry (e.g. mandrill).
int fit_colors = -1;          // Optimize colors (0: no (but still used in metric), 1: yes, -1: unless writing a PM).
int fit_normals = -1;         // Optimize normals (0: no (but still used in metric), 1: yes, -1: unless writing a PM).
bool g_fit_colors = false;    // Value of fit_colors resolved for the current pass (see resolve_fit_flags()).
bool g_fit_normals = false;   // Value of fit_normals resolved for the current pass.
bool jittervertices = false;  // When sampling vertex points, jitter.
bool innerhull = false;       // Construct inner hull instead of outer.
bool hull = false;            // Build progressive hull.
bool minvolume = false;       // Minimize volume (no point samples).
bool minarea = false;         // Minimize area (no point samples).
bool minedgelength = false;   // Pick shortest edge.
bool minvdist = false;        // Minimize dist(vunified, previous_mesh).
float mresid = 0.f;           // Stop simplification if residual exceeded.
int maxvalence = 32;          // Maximum vertex valence as result of ecol.
bool poszfacenormal = false;  // Prevent edge collapses that would create face normals with negative z.
bool dihallow = false;        // Penalize but allow bad dihedral angles.
int invertexorder = 0;        // Remove vertices in reverse order (2=fix_edges).
bool wedge_materials = true;  // Material boundaries imply wedge boundaries; introduced for DirectX 1996-07-25.
string original_indices;      // Write the PM's original 0-based vertex indices in order to a file.
// With strict_sharp 2, the minimum number of boundary vertices of each chart (material id), e.g., 4 to keep the
// charts from becoming single triangles.
int min_chart_bnd_vertices = 0;

// Failed attempt at signed_dihedral_angle():
//  constexpr float gmindih = -rad_from_deg(109.471);

constexpr float k_jitter_bary_max = 0.5f;

constexpr float k_tol = 1e-6f;           // Scalar attribute equality tolerance.
constexpr float k_bad_cost = BIGFLOAT;   // Illegal cost (very high).
constexpr float k_undefined = BIGFLOAT;  // Undefined scalar attributes.

GMesh mesh;                       // Current mesh.
Bbox<float, 3> gbbox;             // Bbox of original mesh.
float gdiam;                      // Diameter of original mesh.
float gcolc;                      // Constant in front of color error term.
float gnorc;                      // Constant in front of normal error term.
double gcostnorm;                 // Factor converting costs to dimensionless (see perhaps_initialize()).
int g_necols;                     // Number of edge collapses.
std::optional<WFile> wfile_prog;  // Pm stream output (may be nullptr).
bool have_ccolors = false;        // Have color scalar attributes.
constexpr bool have_cnormals = true;
float offset_cost;  // Offset zero in pqe cost.
const bool sdebug = getenv_bool("MESHSIMPLIFY_DEBUG");
Frame grid_frame;        // Position of grid in world.
float inv_grid_frame00;  // 1.f / grid_frame[0, 0].
float inv_grid_frame11;  // 1.f / grid_frame[1, 1].
bool has_wad2 = false;
float sqrt_neptfac;
int qems;  // Size of QEM as supported in make_qem().
Array<int> ar_vt_indices;

EdgeCostQueue pqecost;  // Conservative estimate of cost of ecol.

Matrix<float> g_gridf;   // If terrain, grid of height values.
Matrix<ushort> g_gridu;  // If -gridushorts.

// ***

#if defined(ENABLE_TVC)
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, int, c_tvc_owid);  // Original wedge id of mesh corner.
#else
int& c_tvc_owid(Corner c) {
  dummy_use(c);
  assertnever_ret("");
  static int t;
  return t;
}
#endif

constexpr int tvc_fudge = 0;  // Since not real FIFO simulation.
constexpr int tvc_realcachesize = 16;
constexpr int tvc_cachesize = tvc_realcachesize - tvc_fudge;
// Index 0 is most recently added; empty entries have {wid = -1, v = 0}.
struct CacheEntry {
  CacheEntry() = default;
  explicit CacheEntry(Corner c) {
    assertx(c);
    wid = c_wedge_id(c);
    v = mesh.corner_vertex(c);
    owid = c_tvc_owid(c);
  }
  int wid;
  Vertex v;
  int owid;
};
Array<CacheEntry> tvc_cache{tvc_cachesize};
constexpr float tvc_max_improvement = 6.f;
constexpr int tvc_maxcare = 0;  // Could be 3.
int tvc_ncachemiss = 0;

// ***

// Result of a possible edge collapse.
enum EResult { R_success, R_dih, R_illegal, R_NUM };

// Forward definition.
void get_tvc_cost_edir(Edge e, float& tvccost, bool& edir);

// *** Functions

// Returns true if two faces have the same discrete attributes.  This is currently based on the equality of the
// Face strings.
bool same_discrete(Face f1, Face f2) { return f_matid(f1) == f_matid(f2); }

// Returns true if there is a discrete attribute discontinuity across edge e.
bool edge_discrete_bnd(Edge e) {
  ASSERTX(!mesh.is_boundary(e));
  return !same_discrete(mesh.face1(e), mesh.face2(e));
}

// Returns true if two corners have the same scalar attributes.
bool same_scalar(Corner c1, Corner c2) { return c_wedge_id(c1) == c_wedge_id(c2); }

// Returns true if there is a scalar attribute discontinuity at edge e near vertex v.
bool hedge_scalar_bnd(Vertex v, Edge e) {
  ASSERTX(!mesh.is_boundary(e));
  return !same_scalar(mesh.ccw_corner(v, e), mesh.clw_corner(v, e));
}

// Returns true if there is a scalar attribute discontinuity across edge e.
bool edge_scalar_bnd(Edge e) {
  ASSERTX(!mesh.is_boundary(e));
  if (0) return hedge_scalar_bnd(mesh.vertex1(e), e) || hedge_scalar_bnd(mesh.vertex2(e), e);
  Mesh::HEdge he = e->_herep, he2 = he->_sym;
  return !same_scalar(he, he2->_prev) || !same_scalar(he->_prev, he2);
}

// Returns true if edge e is sharp.
bool edge_sharp(Edge e) { return mesh.is_boundary(e) || edge_discrete_bnd(e) || edge_scalar_bnd(e); }

// Returns the number of sharp edges incident on vertex v.
int vertex_num_sharpe(Vertex v) {
  int nsharpe = 0;
  for (Edge e : mesh.edges(v))
    if (edge_sharp(e)) nsharpe++;
  return nsharpe;
}

// Returns true if vertex v has more than one wedge.
bool vertex_has_hedge_scalar_bnd(Vertex v) {
  return ranges::any_of(mesh.edges(v), [&](Edge e) { return mesh.is_boundary(e) || hedge_scalar_bnd(v, e); });
}

inline void get_grid_point(const Point& p, Vec2<int>& pyx, float& pz) {
  pyx[0] = int((p[1] - grid_frame.p()[1]) * inv_grid_frame11 + .5f);
  pyx[1] = int((p[0] - grid_frame.p()[0]) * inv_grid_frame00 + .5f);
  pz = p[2];
}

inline float get_grid_value(const Vec2<int>& yx) { return gridzscale * (!gridushorts ? g_gridf[yx] : g_gridu[yx]); }

// Given dihedral values before and after edge collapse, is it illegal?
bool bad_dihedral(float dihb, float diha) { return diha < gmindih && diha < dihb; }

constexpr bool use_traditional_dih = true;  // Preferable sometimes, e.g. shark.
struct Dihedral {
  float dihb{0.f};
  Array<Vector> ar_dirs;
};

Dihedral enter_dihedral(Edge e, const NewMeshNei& nn) {
  Dihedral dih;
  if (use_traditional_dih) {
    dih.dihb = min(min_dihedral_about_vertex(mesh, mesh.vertex1(e)), min_dihedral_about_vertex(mesh, mesh.vertex2(e)));
  } else {
    for_int(i, nn.ar_corners.num()) {
      dih.ar_dirs.push(cross(mesh.point(mesh.corner_vertex(nn.ar_corners[i][0])),
                             mesh.point(mesh.corner_vertex(nn.ar_corners[i][1])),
                             mesh.point(mesh.corner_vertex(nn.ar_corners[i][2]))));
    }
  }
  return dih;
}

float dihedral_penalty(const Dihedral& dih, const NewMeshNei& nn, const Point& newp) {
  bool bad = false;
  if (use_traditional_dih) {
    const float diha = min_local_dihedral(mesh, nn.va, newp);
    assertx(std::isfinite(diha));
    bad = bad_dihedral(dih.dihb, diha);
  } else {
    CArrayView<Vector> dirs = dih.ar_dirs;
    assertx(dirs.num() == nn.ar_corners.num());
    for_int(i, nn.ar_corners.num()) {
      const Vector dir = cross(mesh.point(mesh.corner_vertex(nn.ar_corners[i][0])),
                               mesh.point(mesh.corner_vertex(nn.ar_corners[i][1])), newp);
      if (dot(dir, dih.ar_dirs[i]) <= 0.f) {
        bad = true;
        break;
      }
    }
  }
  if (!bad) {
    // Also reject a new face of essentially zero area (e.g., newp nearly collinear with or coincident with ring
    // vertices), unless the face it replaces was already degenerate.  The dihedral test does not detect such a
    // sliver, because the rounding-dominated normal of its tiny cross product still normalizes successfully,
    // whereas the face normal and quadric later computed from other base vertices can be exactly zero.
    // The test compares twice the area of the face against the square of its longest edge, so that it is
    // invariant to the size of the face; a threshold on absolute area is far too permissive for the small faces
    // that arise late in the simplification.  Normalizing instead by the two edges at one vertex would threshold
    // the sine of the angle there, which is asymmetric: a needle whose apex angle is tiny has angles near a right
    // angle at its other two vertices, so the test would depend on which vertex happened to be first.
    // This measure is the inscribed radius of the face in units of its longest edge, to within a factor of 2 to 3,
    // so it is the scale-free form of what inscribed_radius() returns.  The radius ratio R / r of aspect_ratio()
    // also diverges on such a face, but at a rate that depends on its shape: as the inverse square of this measure
    // for a flat sliver, yet only as its inverse for a needle, whose circumradius stays near half its longest
    // edge.  It is computed in double, like the quadric in Qem::set_distance_hh99(), so that an exactly degenerate
    // face gives exactly zero; in float, its rounding noise can exceed the threshold.
    // However, the vertex coordinates are themselves rounded to float, so vertices that are collinear in exact
    // arithmetic (e.g., on the planar grid of demos/create_progressive_mesh_gaudipark.sh) still give a residual
    // measure.  Each coordinate is within half an ulp, i.e. eps / 2 * max_coord, so the distance of a vertex from
    // the line through the other two is perturbed by at most about 3 * sqrt(3) / 2 * eps * max_coord, and the
    // measure by that distance divided by the longest edge.  The threshold is raised to 8 * eps * max_coord / edge
    // when that bound exceeds it, which happens for small faces far from the origin.  (On gaudipark, faces with
    // measure 1.5e-6 to 3e-6 passed the fixed threshold, and the hh99 solve failed on one of them.)
    const auto is_sliver = [](const Point& p0, const Point& p1, const Point& p2) {
      const Vec3<double> d0 = convert<double>(p0);
      const Vec3<double> v1 = convert<double>(p1) - d0, v2 = convert<double>(p2) - d0;
      const double max_edge2 = max({mag2(v1), mag2(v2), mag2(v2 - v1)});
      if (!max_edge2) return true;
      const float max_coord = max({max_abs_element(p0), max_abs_element(p1), max_abs_element(p2)});
      const double rounding_measure = 8. * std::numeric_limits<float>::epsilon() * max_coord / sqrt(max_edge2);
      return mag2(cross(v1, v2)) < square(max(1e-6, rounding_measure) * max_edge2);
    };
    bad = ranges::any_of(nn.ar_corners, [&](const Vec3<Corner>& corners) {
      const Point& p0 = mesh.point(mesh.corner_vertex(corners[0]));
      const Point& p1 = mesh.point(mesh.corner_vertex(corners[1]));
      return is_sliver(p0, p1, newp) && !is_sliver(p0, p1, mesh.point(mesh.corner_vertex(corners[2])));
    });
  }
  const float penalty = dihallow ? k_bad_dih : BIGFLOAT;
  return bad ? penalty : 0.f;
}

// Given a corner, find its new wedge_id in nn.
int find_nwid(const NewMeshNei& nn, Corner c) {
  assertx(c);
  for_int(i, nn.ar_corners.num()) {
    if (nn.ar_corners[i][2] == c) return nn.ar_nwid[i];
  }
  assertnever("");
}

// Given a corner, find its new wedge_id in nn.
int retrieve_nwid(const NewMeshNei& nn, Corner c) {
  assertx(c);
  for_int(i, nn.ar_corners.num()) {
    if (nn.ar_corners[i][2] == c) return nn.ar_nwid[i];
  }
  return -1;
}

unique_ptr<AnyQem> make_qem() {
  switch (qems) {
    case 3: return make_unique<QemOfDim<QemPrecision, 3>>();
    case 6: return make_unique<QemOfDim<QemPrecision, 6>>();
    case 9: return make_unique<QemOfDim<QemPrecision, 9>>();
    default: assertnever("");
  }
}

void create_qem_vector(const Point& po, const WedgeInfo& wi, ArrayView<float> pp) {
  int i = 0;
  for_int(c, 3) pp[i++] = po[c];
  if (colfac) {
    const float cfac = gdiam * colfac;
    for_int(c, 3) pp[i++] = wi.col[c] * cfac;
  }
  if (norfac) {
    const float nfac = gdiam * norfac;
    for_int(c, 3) pp[i++] = wi.nor[c] * nfac;
  }
  assertx(i == qems);
}

void extract_qem_vector(const float* pp, Point& po, WedgeInfo& wi) {
  const float* p = pp;
  for_int(c, 3) po[c] = *p++;
  if (colfac) {
    const float cfac = gdiam * colfac;
    for_int(c, 3) wi.col[c] = *p++ / cfac;
  }
  if (norfac) {
    const float nfac = gdiam * norfac;
    for_int(c, 3) wi.nor[c] = *p++ / nfac;
  }
  assertx(p - pp == qems);
}

void corner_qem_vector(Corner c, ArrayView<float> pp) {
  create_qem_vector(mesh.point(mesh.corner_vertex(c)), c_winfo(c), pp);
}

// Without frac_diam, using qemweight, the rssa numbers can become so small that translating them by
// offset_cost makes them lose all precision.
constexpr float frac_diam = 1e-3f;

void get_face_qem(Face f, AnyQem& qem) {
  Vec3<Vertex> va = mesh.triangle_vertices(f);
  SGrid<float, 3, k_qemsmax> pa;
  for_int(i, 3) corner_qem_vector(mesh.corner(va[i], f), pa[i]);
  if (qemgh98) {
    qem.set_distance_gh98(pa[0].data(), pa[1].data(), pa[2].data());
  } else {
    qem.set_distance_hh99(pa[0].data(), pa[1].data(), pa[2].data());
  }
  if (qemweight) {
    float face_area = mag(cross(mesh.point(va[0]), mesh.point(va[1]), mesh.point(va[2])));
    // Remember that QEM itself is squared on scale.  If we weight faces by area, then cost is O(scale^4).
    face_area *= 1.f / square(frac_diam * gdiam);
    qem.scale(face_area);
  }
}

void get_sharp_edge_qem(Edge e, AnyQem& qem) {
  Vector nor{};  // Average normal of adjacent 1 or 2 faces.
  for (Face f : mesh.faces(e)) {
    const Vec3<Point> triangle = mesh.triangle_points(f);
    Vector fnor = get_normal_dir(triangle);
    assertw(fnor.normalize());
    nor += fnor;
  }
  {
    const Vector evec = mesh.point(mesh.vertex2(e)) - mesh.point(mesh.vertex1(e));
    nor = cross(nor, evec);
  }
  assertw(nor.normalize());  // is_zero(nor) is OK below.
  // Length squared does not seem like the right thing to do here.  Instead, should perhaps normalize geometry to
  // unit cube and use simply edge length.  Note: scaling nor by length is equivalent to scaling qem by length^2.
  if (qemweight) nor *= (mesh.length(e) / (frac_diam * gdiam));
  // Weight qem on sharp edges by a factor of neptfac.
  nor *= sqrt_neptfac;
  // The normals and colors influence the fitted position of a vertex within the surface.  At a boundary, this
  // influence is opposed only by the quadrics computed here, i.e., by the planes that contain the boundary edges
  // and are orthogonal to the surface, so with a factor of 1, holes grow and small fragments vanish.
  if (mesh.is_boundary(e)) nor *= sqrt(nbptfac);
  const float d = -dot(mesh.point(mesh.vertex1(e)), nor);
  Vec<float, k_qemsmax> enor;
  enor.head<3>() = nor;
  for_intL(i, 3, qems) enor[i] = 0.f;
  qem.set_d2_from_plane(enor.data(), d);
}

void init_qem() {
  HH_TIMER("_init_qem");
  assertx(minqem);
  if (qemlocal) {
    if (qemcache) {
      parallel_for(mesh.faces(), [&](Face f) {
        f_qem_p(f) = make_qem();
        get_face_qem(f, f_qem(f));
      });
    }
  } else {
    assertx(gwq.empty());
    gwq.init(gwinfo.num());
    for_int(i, gwq.num()) {
      gwq[i] = make_qem();
      gwq[i]->set_zero();
    }
    {
      auto up_qem = make_qem();
      AnyQem& qem = *up_qem;
      for (Face f : mesh.faces()) {
        get_face_qem(f, qem);
        for (Corner c : mesh.corners(f)) gwq[c_wedge_id(c)]->add(qem);
      }
    }
    // Add perpendicular constraints along sharp edges.
    if (neptfac) {
      if (sizeof(QemPrecision) == sizeof(float)) assertw(neptfac <= 30.f);
      auto up_qem = make_qem();
      AnyQem& qem = *up_qem;
      for (Edge e : mesh.edges()) {
        if (!edge_sharp(e)) continue;
        get_sharp_edge_qem(e, qem);
        if (!mesh.is_boundary(e)) qem.scale(0.5f);  // Since now added to wedges on both sides.
        for (Vertex v : mesh.vertices(e)) {
          for (Face f : mesh.faces(e)) {
            Corner c = mesh.corner(v, f);
            gwq[c_wedge_id(c)]->add(qem);
          }
        }
      }
    }
    if (1) {  // Verify QEM's are initially zero.
      HH_TIMER("_qem_verify0");
      for (Vertex v : mesh.vertices()) {
        for (Corner c : mesh.corners(v)) {
          Vec<float, k_qemsmax> p;
          corner_qem_vector(c, p);
          const float qv = gwq[c_wedge_id(c)]->evaluate(p.data());
          SSTATV2(Sinitqvc, qv);
        }
      }
    }
  }
}

void gather_nn_qem(Edge e, NewMeshNei& nn) {
  assertx(minqem);
  Vertex v2 = mesh.vertex2(e);
  const int nw = nn.ar_rwid_v1.num();
  assertx(nw);
  nn.ar_wq.init(nw);
  for_int(i, nw) {
    nn.ar_wq[i] = make_qem().release();  // (Qem not zero'ed) (deleted in ~NewMeshNei()).
  }
  if (qemlocal) {
    for_int(i, nw) nn.ar_wq[i]->set_zero();
    auto up_ql = make_qem();
    AnyQem& ql = *up_ql;
    // First consider all faces besides f1 and f2.
    for_int(fi, nn.ar_corners.num()) {
      const int nwid = nn.ar_nwid[fi];
      Corner c = nn.ar_corners[fi][2];
      Face f = mesh.corner_face(c);
      if (qemcache) {
        nn.ar_wq[nwid]->add(f_qem(f));
      } else {
        get_face_qem(f, ql);
        nn.ar_wq[nwid]->add(ql);
      }
    }
    // Now consider f1 and f2.  Try all neighboring corners with same wedge id to see if any survive.
    for (Face f : mesh.faces(e)) {
      const int nwid = [&] {
        for (Vertex v : mesh.vertices(e)) {
          Corner ci = mesh.corner(v, f);
          assertx(retrieve_nwid(nn, ci) < 0);
          const int wid = c_wedge_id(ci);
          for (Corner c = ci;;) {  // Try ccw.
            c = mesh.ccw_corner(c);
            assertx(c != ci);
            if (!c || c_wedge_id(c) != wid) break;
            const int nwid2 = retrieve_nwid(nn, c);
            if (nwid2 >= 0) return nwid2;
          }
          for (Corner c = ci;;) {  // Try clw.
            c = mesh.clw_corner(c);
            assertx(c != ci);
            if (!c || c_wedge_id(c) != wid) break;
            const int nwid2 = retrieve_nwid(nn, c);
            if (nwid2 >= 0) return nwid2;
          }
        }
        return -1;
      }();
      if (nwid < 0) {
        if (verb >= 2) Warning("Qem: lose a wedge");
        continue;
      }
      if (qemcache) {
        nn.ar_wq[nwid]->add(f_qem(f));
      } else {
        get_face_qem(f, ql);
        nn.ar_wq[nwid]->add(ql);
      }
    }
    if (neptfac) {
      for (Vertex v : mesh.vertices(e)) {
        for (Edge ee : mesh.edges(v)) {
          if (v == v2 && ee == e) continue;
          if (!edge_sharp(ee)) continue;
          get_sharp_edge_qem(ee, ql);
          // Assign this quadric to any one wedge; does not matter.
          nn.ar_wq[0]->add(ql);
        }
      }
    }
  } else {
    for_int(i, nw) {
      const int rwid1 = nn.ar_rwid_v1[i];
      const int rwid2 = nn.ar_rwid_v2[i];
      nn.ar_wq[i]->copy(*gwq[rwid1]);
      if (rwid2 != rwid1) nn.ar_wq[i]->add(*gwq[rwid2]);
    }
  }
}

// Given that would-be vertex v1 would have 2 incident sharp edges, and one of them is (v1, nn.va[vi]),
// returns the index of the other sharp edge.
int other_creasevi(const NewMeshNei& nn, int vi) {
  assertx(nn.ar_vdisc.num() == 2);
  return vi == nn.ar_vdisc[0] ? nn.ar_vdisc[1] : vi == nn.ar_vdisc[1] ? nn.ar_vdisc[0] : (assertnever(""), 0);
}

// Interpolate two arrays of floating point values, taking into account that either one could contain
// k_undefined values.
template <int n> Vec<float, n> interp_floats(const Vec<float, n>& ar1, const Vec<float, n>& ar2, int ii) {
  assertx(ii >= 0 && ii <= 2);
  if ((ar1[0] == k_undefined && ii > 0) || (ar2[0] == k_undefined && ii < 2)) {
    return ntimes<n>(k_undefined);
  } else {
    return interp(ar1, ar2, ii * .5f);
  }
}

// Interpolate two wedge scalar attributes.  ii == 0: v2, ii == 2: v1, ii == 1: midp.
WedgeInfo interp_wi(const WedgeInfo& wi1, const WedgeInfo& wi2, int ii) {
  WedgeInfo wio{interp_floats(wi1.col, wi2.col, ii), interp_floats(wi1.nor, wi2.nor, ii),
                interp_floats(wi1.uv, wi2.uv, ii)};
  // Interpolated normal may be zero.  Will test for this later.
  if (wio.nor[0] != k_undefined && ii == 1) {
    // Nearly opposite normals have no meaningful midpoint, and the PM reflection encoding could not recover them.
    if (mag2(wio.nor) < square(.02f))
      wio.nor = Vector(0.f, 0.f, 0.f);  // The subsequent zero-normal test in try_ecol() will disallow this ii.
    else
      wio.nor.normalize();  // Endpoint copies are already unit length.
  }
  return wio;
}

// Are two wedge attributes different?
std::weak_ordering compare_wi(const WedgeInfo& wi1, const WedgeInfo& wi2) {
  if (auto c = compare(wi1.col, wi2.col, k_tol); c != 0) return c;
  if (auto c = compare(wi1.nor, wi2.nor, k_tol); c != 0) return c;
  return compare(wi1.uv, wi2.uv, k_tol);
}

const char* generate_corner_string(Corner c, string& str) {
  const int wid = c_wedge_id(c);
  const WedgeInfo& wi = gwinfo[wid];
  LineWriter w;
  w << "wid=" << wid;
  const auto consider = [&](std::string_view key, const auto& vec) {
    if (vec[0] == k_undefined) return;
    w << ' ' << key << "=(";
    for_int(i, vec.num()) {
      if (i) w << ' ';
      w << vec[i];
    }
    w << ')';
  };
  consider("normal", wi.nor);
  consider("rgb", wi.col);
  consider("uv", wi.uv);
  str = w.view();
  return str.c_str();
}

// Create vertex and corner strings representing wedge info on vertex v.
void create_vertex_corner_strings(Vertex v, string& str) {
  const int common_wid = [&] {
    int g_wid = -1;
    for (Corner c : mesh.corners(v)) {
      const int wid = c_wedge_id(c);
      if (g_wid < 0)
        g_wid = wid;
      else if (wid != g_wid)
        return -1;
    }
    assertx(g_wid >= 0);
    return g_wid;
  }();
  if (common_wid >= 0) {
    const int wid = common_wid;
    mesh.update_string(v, "wid", csform(str, "%d", wid));
    const WedgeInfo& wi = gwinfo[wid];
    const Vector& nor = wi.nor;
    if (nor[0] != k_undefined) mesh.update_string(v, "normal", csform_vec(str, nor));
    const A3dColor& col = wi.col;
    if (col[0] != k_undefined) mesh.update_string(v, "rgb", csform_vec(str, col));
    const Uv& uv = wi.uv;
    if (uv[0] != k_undefined) mesh.update_string(v, "uv", csform_vec(str, uv));
  } else {
    for (Corner c : mesh.corners(v)) {
      if (0) {
        const int wid = c_wedge_id(c);
        const WedgeInfo& wi = gwinfo[wid];
        mesh.update_string(c, "wid", csform(str, "%d", wid));
        const Vector& nor = wi.nor;
        if (nor[0] != k_undefined) mesh.update_string(c, "normal", csform_vec(str, nor));
        const A3dColor& col = wi.col;
        if (col[0] != k_undefined) mesh.update_string(c, "rgb", csform_vec(str, col));
        const Uv& uv = wi.uv;
        if (uv[0] != k_undefined) mesh.update_string(c, "uv", csform_vec(str, uv));
      } else {
        mesh.set_string(c, generate_corner_string(c, str));
      }
    }
  }
}

void create_face_string(Face f) { mesh.set_string(f, material_strings[f_matid(f)].c_str()); }

void clear_face_string(Face f) { mesh.set_string(f, nullptr); }

// Clear all mesh strings except on faces.
void clear_mesh_strings() {
  parallel_for(mesh.vertices(), [&](Vertex v) { mesh.set_string(v, nullptr); });
  parallel_for(mesh.edges(), [&](Edge e) { mesh.update_string(e, "sharp", nullptr); });
  // Encoded by f_matid and material_strings.
  parallel_for(mesh.faces(), [&](Face f) {
    clear_face_string(f);
    for (Corner c : mesh.corners(f)) mesh.set_string(c, nullptr);
  });
}

// Write current mesh.
void write_mesh(std::ostream& os) {
  string str;
  for (Vertex v : mesh.vertices()) create_vertex_corner_strings(v, str);
  for (Vertex v : mesh.vertices())
    if (v_global(v)) mesh.update_string(v, "global", "");
  for (Face f : mesh.faces()) create_face_string(f);
  if (sphericalparam) {
    for (Vertex v : mesh.vertices()) {
      const Point& sph = v_sph(v);
      assertx(is_unit(sph));
      mesh.update_string(v, "sph", csform_vec(str, sph));
    }
    if (1) {  // Sanity check.
      for (Face f : mesh.faces()) {
        Vec3<Vertex> va = mesh.triangle_vertices(f);
        Vec3<Point> triangle;
        for_int(i, 3) triangle[i] = v_sph(va[i]);
        assertx(!spherical_triangle_is_flipped(triangle[0], triangle[1], triangle[2], 1e-3f));  // Allow for rounding.
      }
    }
  }
  mesh.write(os);
  assertx(os);
  clear_mesh_strings();
}

// Parse wedge attributes at corner c, using computed normals in vnors if corner doesn't have an explicit normal.
WedgeInfo construct_wi(Corner c, const Vnors& vnors) {
  WedgeInfo wi;
  Vector& nor = wi.nor;
  nor = vnors.get_nor(mesh.corner_face(c));
  // Normalize normals if necessary.
  assertx(nor[0] != k_undefined);  // Normals are always present.
  if (0 && abs(mag2(nor) - 1.f) > 1e-4f) {
    Warning("Renormalizing original normal");
    assertw(nor.normalize());
  }
  // Always renormalize normal.
  if (!nor.normalize()) {
    Warning("Normal is zero, setting arbitrarily to (1.f, 0.f, 0.f)");
    nor = Vector(1.f, 0.f, 0.f);
  }
  // Disabled next line 2001-08-23.
  if (0 && rnor001) nor = Vector(0.f, 0.f, 1.f);
  A3dColor& col = wi.col;
  fill(col, k_undefined);
  mesh.parse_corner_key_vec(c, "rgb", col);
  Uv& uv = wi.uv;
  fill(uv, k_undefined);
  mesh.parse_corner_key_vec(c, "uv", uv);
  return wi;
}

void parse_mesh_material_identifiers() {
  // If matid keys present in input file, use them, else add new ones after the maximum found.
  // This is useful if the output of simplification is re-simplified.
  Array ar_faces(mesh.faces());
  // Gather the distinct face strings in their order of first occurrence (rather than in the iteration order of a
  // hash set merged from per-thread sets), so that the new matids are independent of the number of threads.
  Array<string> unique_strings;
  {
    const int num_threads = get_max_threads();
    Array<Array<string>> chunk_unique_strings(num_threads);
    parallel_for_chunk(ar_faces, num_threads, [&](const int chunk_index, auto subrange) {
      Set<string> set_strings;
      Array<string>& unique_strings2 = chunk_unique_strings[chunk_index];
      for (Face f : subrange) {
        assertx(mesh.is_triangle(f));
        if (!mesh.get_string(f)) mesh.set_string(f, "");
        if (set_strings.add(mesh.get_string(f))) unique_strings2.push(mesh.get_string(f));
      }
    });
    Set<string> set_strings;
    for (const Array<string>& unique_strings2 : chunk_unique_strings)
      for (const string& face_str : unique_strings2)
        if (set_strings.add(face_str)) unique_strings.push(face_str);
  }
  Map<string, int> matid_of_string;
  for (const string& face_str : unique_strings) {
    string str;
    if (const char* smat = GMesh::string_key(str, face_str.c_str(), "matid")) {
      const int matid = to_int(smat);
      assertx(matid >= 0);
      material_strings.access(matid);
      assertx(material_strings[matid] == "");  // No duplicate matid.
      material_strings[matid] = face_str;
      matid_of_string.enter(face_str, matid);
    }
  }
  const int nexistingmatidempty = material_strings.num() - matid_of_string.num();
  const int nfirst = matid_of_string.num();
  for (const string& face_str : unique_strings) {
    if (GMesh::string_has_key(face_str.c_str(), "matid")) continue;  // Already handled above.
    const int matid = material_strings.add(1);
    string str;
    material_strings[matid] = GMesh::string_update(face_str, "matid", csform(str, "%d", matid));
    matid_of_string.enter(face_str, matid);
  }
  showdf("Materials=%d: %d with matid (%d unused), %d without matid\n",  //
         material_strings.num(), nfirst, nexistingmatidempty, material_strings.num() - nfirst);
  showff("nmaterials=%d\n", material_strings.num());
  for_int(i, material_strings.num()) showff("%s\n", material_strings[i].c_str());
  parallel_for(ar_faces, [&](Face f) { f_matid(f) = matid_of_string.get(mesh.get_string(f)); });
}

void parse_mesh_wedge_identifiers() {
  // If wid keys present in input file, use them, else add new ones after the maximum found.
  // This is useful if output of simplification is re-simplified.
  const int num_threads = get_max_threads();
  Array<int> chunk_max_vid(num_threads, 1), chunk_nwidfound(num_threads, 0), chunk_maxwidfound(num_threads, 0);
  parallel_for_chunk(mesh.vertices(), num_threads, [&](const int chunk_index, auto subrange) {
    string str;
    int& max_vid = chunk_max_vid[chunk_index];
    int& nwidfound = chunk_nwidfound[chunk_index];
    int& maxwidfound = chunk_maxwidfound[chunk_index];
    for (Vertex v : subrange) {
      max_vid = max(max_vid, mesh.vertex_id(v));
      for (Corner c : mesh.corners(v)) {
        const char* swid = mesh.corner_key(str, c, "wid");
        if (!swid) continue;
        nwidfound++;
        const int wid = to_int(swid);
        assertx(wid > 0);
        if (wid > maxwidfound) maxwidfound = wid;
      }
    }
  });
  const int max_vid = max(chunk_max_vid), nwidfound = sum<int>(chunk_nwidfound), maxwidfound = max(chunk_maxwidfound);
  showff("Found %d/%d existing wid's\n", nwidfound, maxwidfound);
  assertx(!nwidfound || nwidfound == mesh.num_faces() * 3);
  // Initial gwinfo based on wid; more entries are added later if !nwidfound and vertices have multiple wedges.
  gwinfo.init(1 + (nwidfound ? maxwidfound : max_vid));  // Skip gwinfo[0] (wid start at 1).
  // Without existing wids, the additional wedges of a vertex need new wids beyond the vertex ids.  For
  // construction determinism, each chunk gathers its new wedges into its own array and marks their corners with
  // negative placeholders, and the chunk arrays are then appended to gwinfo in order.  The resulting numbering is
  // deterministic and identical to that of a sequential traversal, for any number of threads.
  Array<Array<WedgeInfo>> chunk_new_wi(num_threads);
  parallel_for_chunk(mesh.vertices(), num_threads, [&](const int chunk_index, auto subrange) {
    string str;
    Array<WedgeInfo>& new_wi = chunk_new_wi[chunk_index];
    for (Vertex v : subrange) {
      // Vnors will get normals from vertex and corner strings if present.
      // Remove normals which are explicitly zero.
      for (;;) {
        Vector nor;
        if (!parse_key_vec(mesh.get_string(v), "normal", nor)) break;
        if (!is_zero(nor)) break;
        Warning("Removing explicit zero normal from vertex");
        mesh.update_string(v, "normal", nullptr);
        break;
      }
      for (Corner c : mesh.corners(v)) {
        Vector nor;
        if (!parse_key_vec(mesh.get_string(c), "normal", nor)) continue;
        if (!is_zero(nor)) continue;
        Warning("Removing explicit zero normal from corner");
        mesh.update_string(c, "normal", nullptr);
      }
      const Vnors vnors(mesh, v);
      Set<Corner> setcvis;
      for (Corner crep : mesh.corners(v)) {
        if (!setcvis.add(crep)) continue;
        const WedgeInfo wi = construct_wi(crep, vnors);
        int wid;
        if (nwidfound) {
          wid = assertx(to_int(mesh.corner_key(str, crep, "wid")));
          gwinfo[wid] = wi;
        } else if (setcvis.num() == 1) {
          wid = mesh.vertex_id(v);
          gwinfo[wid] = wi;
        } else {
          wid = -1 - new_wi.num();  // Placeholder, replaced by the final wid in the second loop below.
          new_wi.push(wi);
        }
        c_wedge_id(crep) = wid;
        const int matid = f_matid(mesh.corner_face(crep));
        for_int(dir, 2) {  // Two directions (CCW, CLW).
          Corner c = crep;
          for (;;) {
            c = dir ? mesh.clw_corner(c) : mesh.ccw_corner(c);
            if (!c || c == crep) break;
            const WedgeInfo wi2 = construct_wi(c, vnors);
            // Existing wids define the wedges, e.g. so that re-simplifying the base mesh of a progressive mesh (in
            // pm_simplify) preserves its wedges even if wedge_materials differs from the value that created them.
            const bool diff = nwidfound ? wid != assertx(to_int(mesh.corner_key(str, c, "wid")))
                                        : (wedge_materials && f_matid(mesh.corner_face(c)) != matid) ||
                                              std::is_neq(compare_wi(wi, wi2));
            if (nwidfound && sdebug && !diff) assertx(std::is_eq(compare_wi(wi, wi2)));
            if (diff) break;
            // assertx(setcvis.add(c));
            if (!setcvis.add(c)) {
              // Very rare case when attributes are very close:
              //  illustration: 0 1 2 2 2 with k_tol == 1;
              //  first set: (0, 1), second set (2, 2, 2, error:1).
              break;
            }
            c_wedge_id(c) = wid;
          }
          if (c == crep) {
            assertx(dir == 0);
            break;
          }
        }
      }
    }
  });
  Array<int> chunk_first_new_wid(num_threads);
  for_int(i, num_threads) {
    chunk_first_new_wid[i] = gwinfo.num();
    gwinfo.push_array(std::move(chunk_new_wi[i]));
  }
  // Replace the placeholders by the final wids, and count the corners with colors.  This second loop must have the
  // same chunks as the first one (same range and num_threads), and its reads of gwinfo in c_winfo() must not
  // overlap with the resizing of gwinfo above.
  Array<int> chunk_nccolors(num_threads, 0);
  parallel_for_chunk(mesh.vertices(), num_threads, [&](const int chunk_index, auto subrange) {
    const int first_new_wid = chunk_first_new_wid[chunk_index];
    int& nccolors = chunk_nccolors[chunk_index];
    for (Vertex v : subrange) {
      for (Corner c : mesh.corners(v)) {
        int& wid = c_wedge_id(c);
        if (wid < 0) wid = first_new_wid + (-1 - wid);
        if (c_winfo(c).col[0] != k_undefined) nccolors++;
      }
    }
  });
  const int nccolors = sum<int>(chunk_nccolors);
  if (nccolors) {
    have_ccolors = true;
    assertx(nccolors == mesh.num_faces() * 3);
  }
}

// Parse the original mesh.
void parse_mesh() {
  // Notes:
  //  Sharp edges are based on either:
  //  - mesh boundaries
  //  - discrete attribute boundaries (material differences)
  //  - scalar attribute boundaries (wedge_id differences)
  //  where:
  //  - material boundary is currently based on face strings.
  //  - scalar attributes: either normals, color, or uv differences
  assertx(mesh.num_faces());
  assertx(mesh.is_nice());
  // Encode material identifiers (f_matid(f)).
  parse_mesh_material_identifiers();
  // Encode wedge id's (c_wedge_id(c)).
  parse_mesh_wedge_identifiers();
  // Clear edge flags now that normals have been computed.
  for (Edge e : mesh.edges()) mesh.flags(e) = 0;
  for (Vertex v : mesh.vertices()) {
    v_global(v) = false;
    if (GMesh::string_has_key(mesh.get_string(v), "global")) v_global(v) = true;
  }
  if (sphericalparam) {
    for (Vertex v : mesh.vertices()) {
      Point& sph = v_sph(v);
      assertx(parse_key_vec(mesh.get_string(v), "sph", sph));
      assertx(is_unit(sph));
    }
    for (Face f : mesh.faces()) {
      const Vec3<Vertex> va = mesh.triangle_vertices(f);
      Vec3<Point> triangle;
      for_int(i, 3) triangle[i] = v_sph(va[i]);
      assertx(!spherical_triangle_is_flipped(triangle[0], triangle[1], triangle[2], 1e-3f));  // Allow for rounding.
    }
  }
  // Clear out strings.
  clear_mesh_strings();
  if (sdebug) {
    for (Vertex v : mesh.vertices()) {
      for (Corner c : mesh.corners(v)) {
        const int wid = c_wedge_id(c);
        assertx(gwinfo.ok(wid));
      }
    }
  }
  // Initialize descendant information.
  for (Vertex v : mesh.vertices()) {
    v_desn(v) = 1;  // Each vertex has one descendant (itself).
    v_desh(v) = 1;  // Height of tree.
  }
  // Construct bounding spheres.
  if (bspherefac) {
    for (Vertex v : mesh.vertices()) {
      const Bbox bbox{concatenate(V(v), mesh.vertices(v)) |
                      views::transform([&](Vertex vv) { return mesh.point(vv); })};
      const Point point = interp(bbox[0], bbox[1]);
      float max_d2 = dist2(mesh.point(v), point);
      for (Vertex vv : mesh.vertices(v)) {
        const float d2 = dist2(mesh.point(vv), point);
        if (d2 > max_d2) max_d2 = d2;
      }
      v_bsphere(v).point = point;
      v_bsphere(v).radius = sqrt(max_d2);
    }
  }
}

// Begin recording ecol records onto PM stream.
void do_progressive(Args& args) {
  const string filename = args.get_filename();
  // A second stream would split the ecol records and leave the PM header inconsistent with them.
  if (wfile_prog) assertnever("A second '-prog' is not allowed");
  if (filename != "") wfile_prog.emplace(filename);
}

void do_vsgeom() {
  no_fit_geom = true;
  minii2 = true;
}

void do_gridx(Args& args) { grid_dims[1] = args.get_int(); }

void do_gridy(Args& args) { grid_dims[0] = args.get_int(); }

// Update the face onto which a face point projects.
void point_change_face(fptinfo* pfpt, Face newf) {
  Face oldf = pfpt->cmf;
  if (newf == oldf) return;
  if (oldf) assertx(f_setpts(oldf).remove(pfpt));
  pfpt->cmf = newf;
  if (newf) f_setpts(newf).enter(pfpt);
}

// Update the edge onto which an edge point projects.
void point_change_edge(eptinfo* pept, Edge newe) {
  Edge olde = pept->cme;
  if (newe == olde) return;
  if (olde) assertx(e_setpts(olde).remove(pept));
  pept->cme = newe;
  if (newe) e_setpts(newe).enter(pept);
}

// Sample a face point of face f, possibly sampling color.  Must later do point_change_face()!
void add_face_point(Face f, Bary bary, bool define_scalars) {
  fpts.add(1);
  fptinfo& fpt = fpts.last();
  fpt.cmf = f;
  const Vec3<Point> triangle = mesh.triangle_points(f);
  fpt.p = interp(triangle, bary);
  fpt.dist2 = 0.f;
  if (have_ccolors) {
    if (define_scalars) {
      Vec3<Corner> ca = mesh.triangle_corners(f);
      fpt.ptcol() = interp(c_winfo(ca[0]).col, c_winfo(ca[1]).col, c_winfo(ca[2]).col, bary);
    } else {
      fpt.ptcol() = A3dColor(k_undefined, k_undefined, k_undefined);
    }
    fpt.coldist2() = 0.f;
  }
  if (have_cnormals && norfac) {
    if (define_scalars) {
      Vec3<Corner> ca = mesh.triangle_corners(f);
      fpt.ptnor() = interp(c_winfo(ca[0]).nor, c_winfo(ca[1]).nor, c_winfo(ca[2]).nor, bary);
      assertw(fpt.ptnor().normalize());
    } else {
      fpt.ptnor() = Vector(k_undefined, k_undefined, k_undefined);
    }
    fpt.nordist2() = 0.f;
  }
}

// Sample an edge point on edge e.  Must later do point_change_edge()!
void add_edge_point(Edge e, float bary) {
  epts.add(1);
  eptinfo& ept = epts.last();
  ept.cme = e;
  ept.p = interp(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e)), bary);
  ept.dist2 = 0.f;
}

// Write out the complexity of the current mesh and statistics on fit errors.
void analyze_mesh(const char* s) {
  const int nv = mesh.num_vertices(), nf = mesh.num_faces(), ne = mesh.num_edges();
  std::atomic<int> nshae = 0, nbnde = 0, ndise = 0, nscae = 0;
  parallel_for(mesh.edges(), [&](Edge e) {
    if (edge_sharp(e)) nshae++;
    if (mesh.is_boundary(e)) {
      nbnde++;
    } else {
      if (edge_discrete_bnd(e)) ndise++;
      if (edge_scalar_bnd(e)) nscae++;
    }
  });
  showff("%-12s: v=%d f=%d e=%d (sha=%d: bnd=%d dis=%d sca=%d)\n",  //
         s, nv, nf, ne, int(nshae), int(nbnde), int(ndise), int(nscae));
  if (minqem || minaps) return;
  {
    float efdis = 0.f;
    for (const fptinfo& fpt : fpts) efdis += fpt.dist2;
    const float fdrms = my_sqrt(efdis / max(fpts.num(), 1));
    float dmax2 = 0.f;
    for (const fptinfo& fpt : fpts) dmax2 = max(dmax2, fpt.dist2);
    const float fdmax = my_sqrt(dmax2);
    showff(" fdist(%d): rms=%g (%.3f%%)  max=%g (%.3f%% of bbox)\n",  //
           fpts.num(), fdrms, fdrms / gdiam * 100, fdmax, fdmax / gdiam * 100);
  }
  {
    float eedis = 0.f;
    for (const eptinfo& ept : epts) eedis += ept.dist2;
    const float edrms = my_sqrt(eedis / max(epts.num(), 1));
    float dmax2 = 0.f;
    for (const eptinfo& ept : epts) dmax2 = max(dmax2, ept.dist2);
    const float edmax = my_sqrt(dmax2);
    showff(" edist(%d): rms=%g (%.3f%%)  max=%g (%.3f%% of bbox)\n",  //
           epts.num(), edrms, edrms / gdiam * 100, edmax, edmax / gdiam * 100);
  }
  if (have_ccolors) {
    // Compute color errors (Euclidean distance in RGB unit cube).
    int nptcol = 0;
    float efdis = 0.f, dmax2 = 0.f;
    for (const fptinfo& fpt : fpts) {
      if (fpt.ptcol()[0] == k_undefined) continue;
      nptcol++;
      efdis += fpt.coldist2();
      dmax2 = max(dmax2, fpt.coldist2());
    }
    const float fdrms = my_sqrt(efdis / max(nptcol, 1));
    const float fdmax = my_sqrt(dmax2);
    showff(" fcoldist(%d): rms=%g max=%g\n", nptcol, fdrms, fdmax);
  }
  if (have_cnormals && norfac) {
    // Compute normal errors (Euclidean distance).
    int nptnor = 0;
    float efdis = 0.f, dmax2 = 0.f;
    for (const fptinfo& fpt : fpts) {
      if (fpt.ptnor()[0] == k_undefined) continue;
      nptnor++;
      efdis += fpt.nordist2();
      dmax2 = max(dmax2, fpt.nordist2());
    }
    const float fdrms = my_sqrt(efdis / max(nptnor, 1));
    const float fdmax = my_sqrt(dmax2);
    showff(" fnordist(%d): rms=%g max=%g\n", nptnor, fdrms, fdmax);
  }
}

// Sample the original mesh to obtain the set of face points and edge points.
void sample_pts() {
  if (terrain || minarea || minvolume || minedgelength || minvdist || minqem || minaps || minrandom) {
    assertx(fpts.empty());
    assertx(!numpts);
    showff("No points sampled.\n");
    return;
  }
  HH_TIMER("_sample_pts");
#if !defined(ENABLE_FACEPTS)
  assertnever("ENABLE_FACEPTS was not set during compile");
#endif
  float mesh_area;
  {
    double sum_area = 0.;
    for (Face f : mesh.faces()) sum_area += mesh.area(f);
    mesh_area = float(sum_area);
  }
  if (numpts == -1) {
    numpts = mesh.num_faces();
    showff("Setting number of random points to %d\n", numpts);
  }
  {  // Reserve space to prevent over-allocation.
    assertx(fpts.empty());
    fpts.init(numpts + mesh.num_vertices());
    fpts.init(0);
  }
  // Random sampling.
  if (numpts) {
    Array<Face> fface;     // Face of this index (nf).
    Array<double> fcarea;  // Cumulative area (nf + 1); double, so that each face has its exact probability.
    fface.reserve(mesh.num_faces());
    fcarea.reserve(mesh.num_faces() + 1);
    {
      double sumarea = 0.;
      for (Face f : mesh.faces()) {
        const float area = mesh.area(f);
        fface.push(f);
        fcarea.push(sumarea);
        sumarea += area;
      }
      fcarea /= sumarea;
      fcarea.push(1.);
    }
    for_int(i, numpts) {
      const int fi = discrete_binary_search(fcarea, 0, fface.num(), Random::G.dunif());
      Face f = fface[fi];
      float a = Random::G.unif(), b = Random::G.unif();
      if (a + b > 1.f) {
        a = 1.f - a;
        b = 1.f - b;
      }
      const Bary bary(a, b, 1.f - a - b);
      add_face_point(f, bary, true);
    }
    showff("Created %d random points\n", numpts);
  }
  // Vertex sampling.
  {
    Array<Vertex> va;
    Array<Face> fa;  // For jittering.
    for (Vertex v : mesh.vertices()) {
      const bool define_scalars = !vertex_has_hedge_scalar_bnd(v);
      Face f;
      if (jittervertices) {
        fa.init(0);
        for (Face ff : mesh.faces(v)) fa.push(ff);
        f = fa[Random::G.get_unsigned(fa.num())];
      } else {
        f = assertx(mesh.most_clw_face(v));
      }
      mesh.get_vertices(f, va);
      assertx(va.num() == 3);
      Bary bary(0.f, 0.f, 0.f);
      for_int(i, 3) {
        if (va[i] != v) continue;
        bary[i] = 1.f;
        if (jittervertices) {
          float a = Random::G.unif(), b = Random::G.unif();
          if (a + b > 1.f) {
            a = 1.f - a;
            b = 1.f - b;
          }
          a *= k_jitter_bary_max;
          b *= k_jitter_bary_max;
          bary[i] = 1.f - a - b;
          bary[mod3(i + 1)] = a;
          bary[mod3(i + 2)] = b;
        }
      }
      assertx(abs(sum<float>(bary) - 1.f) < 1e-6f);
      add_face_point(f, bary, define_scalars);
    }
    showff("Created %d points at vertices\n", mesh.num_vertices());
  }
  // Assign points to sets.
  for_int(i, fpts.num()) {
    fptinfo& fpt = fpts[i];
    Face f = fpt.cmf;
    fpt.cmf = nullptr;
    point_change_face(&fpt, f);
  }
  // Edge sampling.
  if (neptfac) {
    const bool edge_regular_sampling = true;
    const bool edge_random_sampling = false;
    float mesh_elen;
    Array<Edge> eedge;    // Edge of this index.
    Array<double> eclen;  // Cumulative length; double, so that each edge has its exact probability.
    {
      double sumlen = 0.;
      for (Edge e : mesh.edges()) {
        if (!edge_sharp(e)) continue;
        const float len = mesh.length(e);
        eedge.push(e);
        eclen.push(sumlen);
        sumlen += len;
      }
      mesh_elen = float(sumlen);
      eclen /= sumlen;
      eclen.push(1.);
    }
    {  // For a square patch, perimeter_ratio is 4.
      const float perimeter_ratio = mesh_elen / my_sqrt(mesh_area);
      showff("perimeter_ratio=%g\n", perimeter_ratio);
    }
    const float sampling_density = (numpts + mesh.num_vertices()) / mesh_area;
    const int np = int(my_sqrt(sampling_density) * mesh_elen * neptfac + .5f);
    showff("mesh_area=%g mesh_elen=%g enp=%d\n", mesh_area, mesh_elen, np);
    if (!np) {
      // Expected for a mesh without sharp edges, or with -neptfac 0; otherwise its sharp edges are too short.
      if (mesh_elen && neptfac) Warning("No points sampled on sharp edges");
    } else if (edge_regular_sampling) {
#if !defined(ENABLE_EDGEPTS)
      assertnever("ENABLE_EDGEPTS was not set during compile");
#endif
      // Duplicate points at vertices, but that doesn't matter.
      const float adjustment = 1.f;
      const float factor = 1.f / mesh_elen * np * adjustment;
      for (Edge e : mesh.edges()) {
        if (!edge_sharp(e)) continue;
        const int level = int(mesh.length(e) * factor + 1.f);
        for_int(i, level + 1) {
          const float a = i / float(level);
          add_edge_point(e, a);
        }
      }
    } else if (edge_random_sampling) {
      for_int(i, np) {
        const int ei = discrete_binary_search(eclen, 0, eedge.num(), Random::G.dunif());
        Edge e = eedge[ei];
        add_edge_point(e, Random::G.unif());
      }
    } else {
      assertnever("");
    }
    showff("Created %d points on sharp edges\n", epts.num());
    // Assign points to sets.
    for_int(i, epts.num()) {
      eptinfo& ept = epts[i];
      Edge e = ept.cme;
      ept.cme = nullptr;
      point_change_edge(&ept, e);
    }
  }
}

void do_tvcreinit() {
  for (Face f : mesh.faces())
    for (Corner c : mesh.corners(f)) c_tvc_owid(c) = c_wedge_id(c);
  // Note: in the current Mesh implementation, Mesh::collapse_edge() preserves attributes of Corners,
  // so c_tvc_owid(c) is propagated correctly through simplification.
  for_int(i, tvc_cache.num()) tvc_cache[i].owid = tvc_cache[i].wid;
}

// Resolve fit_colors and fit_normals for the next pass.  By default, the attributes are fitted unless the edge
// collapses are written to a PM stream, whose vsplit records would then carry the attribute deltas of both
// vertices (wad2).
void resolve_fit_flags() {
  for (const int flag : {fit_colors, fit_normals})
    if (flag < -1 || flag > 1) assertnever("'-fit_colors' and '-fit_normals' must be -1, 0, or 1");
  const auto resolve = [](int flag) { return flag == -1 ? !wfile_prog : flag == 1; };
  g_fit_colors = resolve(fit_colors) && have_ccolors && gcolc;
  g_fit_normals = resolve(fit_normals) && have_cnormals && gnorc;
  has_wad2 = g_fit_colors || g_fit_normals || attrib_project;
}

// Initialize global state.
void perhaps_initialize() {
  if (gdiam) return;
  if (neptfac < 0.f) neptfac = minqem ? 1.f : 4.f;
  sqrt_neptfac = sqrt(neptfac);
  if (terrain) {
    // do_vsgeom();
    numpts = 0;
    norfac = 0.f;
    rnor001 = true;
  }
  if (minarea || minvolume || minedgelength || minvdist || minqem || minaps || minrandom) numpts = 0;
  {
    HH_TIMER("_parsemesh");
    parse_mesh();
  }
  {
    gbbox = Bbox{mesh.vertices() | views::transform([&](Vertex v) { return mesh.point(v); })};
    gdiam = assertx(gbbox.max_side());
    gdiam = getenv_float("GDIAM", gdiam, true);
    gcolc = square(gdiam * colfac);
    if (!have_ccolors) {
      colfac = 0.f;
      gcolc = 0.f;
    }
    gnorc = square(gdiam * norfac);
    if (!have_cnormals) {
      norfac = 0.f;
      gnorc = 0.f;
    }
    // Costs are squared distances, except under -minvolume where they are volumes.  Multiplying them by gcostnorm
    // makes them dimensionless, so that every constant in the cost domain (offset_cost, smallcost, the tvcfac and
    // dihedral-penalty scales, and the tolerance on recomputed costs) is independent of the scale of the model.
    gcostnorm = 1. / (minvolume ? pow(double(gdiam), 3.) : square(double(gdiam)));
    offset_cost = 1e-10f;  // Dimensionless; was square(gdiam * 1e-5f), and earlier square(gdiam * 1e-2f).
    // For DEBUG, offset_cost could cause rssa/cost to lose precision.
    if (0) offset_cost = 0.f;
  }
  resolve_fit_flags();
  showff("PM: bounding box %g %g %g  %g %g %g\n",  //
         gbbox[0, 0], gbbox[0, 1], gbbox[0, 2], gbbox[1, 0], gbbox[1, 1], gbbox[1, 2]);
  showdf("parameters: diam=%g fitcol=%d colfac=%g fitnor=%d norfac=%g\n",  //
         gdiam, g_fit_colors, colfac, g_fit_normals, norfac);
  sample_pts();
  analyze_mesh("INITIAL");
  assertx(pqecost.empty());
  bool boundaries_first;
  dummy_init(boundaries_first);
  assertx(is_zero(grid_dims) || product(grid_dims));
  for (;;) {
    if (ter_grid != "" || product(grid_dims)) break;
    int max_vid = 0;
    for (Vertex v : mesh.vertices()) max_vid = max(max_vid, mesh.vertex_id(v));
    if (max_vid != mesh.num_vertices()) break;
    Point p11 = gbbox[0];
    {
      int gridx = 1;
      for (; gridx <= mesh.num_vertices(); gridx++) {
        const Point& p = mesh.point(mesh.id_vertex(gridx));
        if (p[1] != p11[1]) break;
      }
      --gridx;
      if (!gridx) break;
      grid_dims = V(mesh.num_vertices() / gridx, gridx);
    }
    if (min(grid_dims) < 4 || product(grid_dims) != mesh.num_vertices()) {
      grid_dims = twice(0);
      break;
    }
    {
      Point pn1 = mesh.point(mesh.id_vertex(grid_dims[1]));
      Point p1n, pnn;
      if (mesh.point(mesh.id_vertex(2 * grid_dims[1] + 2))[0] == p11[0]) {
        boundaries_first = true;
        p1n = mesh.point(mesh.id_vertex(grid_dims[1] + 1));
        pnn = mesh.point(mesh.id_vertex(2 * grid_dims[1]));
      } else {
        boundaries_first = false;
        p1n = mesh.point(mesh.id_vertex((grid_dims[0] - 1) * grid_dims[1] + 1));
        pnn = mesh.point(mesh.id_vertex((grid_dims[0] - 1) * grid_dims[1] + grid_dims[1]));
      }
      if (p11[0] != p1n[0] || pn1[0] != pnn[0] || p11[1] != pn1[1] || p1n[1] != pnn[1]) {
        grid_dims = twice(0);
        break;
      }
      assertx(p11[0] == gbbox[0, 0]);
      assertx(p11[1] == gbbox[0, 1]);
      assertx(pn1[0] == gbbox[1, 0]);
      assertx(pn1[1] == gbbox[0, 1]);
      assertx(p1n[0] == gbbox[0, 0]);
      assertx(p1n[1] == gbbox[1, 1]);
      assertx(pnn[0] == gbbox[1, 0]);
      assertx(pnn[1] == gbbox[1, 1]);
    }
    showdf("Original mesh is likely grid of %dx%d\n", grid_dims[1], grid_dims[0]);
    showdf("Grid boundaries_first=%d\n", boundaries_first);
    // Assertions.
    {  // Verify that diagonals run the right way.
      // Look for vertex at grid[1, 1].
      Vertex v = mesh.id_vertex(boundaries_first ? 2 * grid_dims[1] + 2 * (grid_dims[0] - 2) + 1 : grid_dims[1] + 2);
      assertx(mesh.edge(mesh.id_vertex(1), v));
    }
    break;
  }
  if (terrain) {
    assertx(no_fit_geom);
    assertx(minii2);
    if (ter_grid != "") {
      RFile fi(ter_grid);
      if (!gridushorts) {
        if (!product(grid_dims)) {
          float fx;
          assertx(read_binary_std(fi(), ArView(fx)));
          grid_dims[1] = int(fx);
          float fy;
          assertx(read_binary_std(fi(), ArView(fy)));
          grid_dims[0] = int(fy);
        }
        showdf("Reading terrain grid (%dx%d)\n", grid_dims[1], grid_dims[0]);
        assertx(min(grid_dims) >= 4);
        g_gridf.init(grid_dims);
        for_int(y, grid_dims[0]) assertx(read_binary_std(fi(), g_gridf[y]));
        HH_RSTAT(Sgrid, g_gridf);
      } else {
        assertx(product(grid_dims));
        showdf("Reading terrain grid (%dx%d)\n", grid_dims[1], grid_dims[0]);
        assertx(min(grid_dims) >= 4);
        g_gridu.init(grid_dims);
        static_assert(sizeof(ushort) == 2);
        for_int(y, grid_dims[0]) assertx(read_binary_std(fi(), g_gridu[y]));
      }
    } else {
      assertx(product(grid_dims));
      g_gridf.init(grid_dims);
      int i = 1;
      if (boundaries_first) {
        for_int(x, grid_dims[1]) g_gridf[0, x] = mesh.point(mesh.id_vertex(i++))[2];
        for_int(x, grid_dims[1]) g_gridf[grid_dims[0] - 1, x] = mesh.point(mesh.id_vertex(i++))[2];
        for_intL(y, 1, grid_dims[0] - 1) g_gridf[y, 0] = mesh.point(mesh.id_vertex(i++))[2];
        for_intL(y, 1, grid_dims[0] - 1) g_gridf[y, grid_dims[1] - 1] = mesh.point(mesh.id_vertex(i++))[2];
        for_intL(y, 1, grid_dims[0] - 1) {
          for_intL(x, 1, grid_dims[1] - 1) g_gridf[y, x] = mesh.point(mesh.id_vertex(i++))[2];
        }
      } else {
        for_int(y, grid_dims[0]) for_int(x, grid_dims[1]) g_gridf[y, x] = mesh.point(mesh.id_vertex(i++))[2];
      }
      assertx(i == mesh.num_vertices() + 1);
    }
  }
  if (product(grid_dims) && (g_gridf.ysize() || g_gridu.ysize())) {
    grid_frame = Frame(Vector((gbbox[1, 0] - gbbox[0, 0]) / (grid_dims[1] - 1.f), 0.f, 0.f),
                       Vector(0.f, (gbbox[1, 1] - gbbox[0, 1]) / (grid_dims[0] - 1.f), 0.f), Vector(0.f, 0.f, 1.f),
                       Point(gbbox[0, 0], gbbox[0, 1], 0.f));
    inv_grid_frame00 = 1.f / grid_frame[0, 0];
    inv_grid_frame11 = 1.f / grid_frame[1, 1];
    if (1) {
      for (Vertex v : mesh.vertices()) {
        Vec2<int> npyx;
        float npz;
        get_grid_point(mesh.point(v), npyx, npz);
        const float gv = get_grid_value(npyx);
        if (square(npz - gv) > square(1e-6f)) {
          if (0) showf("(%d, %d, %f) grid=%f\n", npyx[1], npyx[0], npz, gv);
          HH_SSTAT(Skinkerr, npz - gv);
          Warning("Grid floats do not agree; could be due to removekinks on cropped image");
        }
      }
    }
  }
  qems = 0;
  if (minqem) {
    qems += 3;  // Geometry.
    if (norfac) qems += 3;
    if (colfac) qems += 3;
    showdf("Qems=%d\n", qems);
  }
  if (minqem) init_qem();
  if (tvcfac) {
    for_int(i, tvc_cache.num()) {
      tvc_cache[i].wid = -1;
      tvc_cache[i].v = nullptr;
      tvc_cache[i].owid = -1;
    }
    do_tvcreinit();
  }
  if (original_indices != "") ar_vt_indices.reserve(mesh.num_vertices());
}

// End of program.
void wrap_up() {
  showff("PM: necols=%d\n", g_necols);
  analyze_mesh("FINAL");
  for (fptinfo& fpt : fpts) {
    ASSERTX((mesh.valid(fpt.cmf), true));
    point_change_face(&fpt, nullptr);
  }
  int nretired = 0;
  for (eptinfo& ept : epts) {
    if (!ept.cme) {
      nretired++;
      continue;
    }
    ASSERTX((mesh.valid(ept.cme), true));
    point_change_edge(&ept, nullptr);
  }
  if (epts.num()) showff("number of retired edge points: %d/%d\n", nretired, epts.num());
}

// Compute a local spring constant for the would-be neighborhood nn.
float compute_spring(const NewMeshNei& nn) {
  // #corners == #faces
  const int nf = nn.ar_corners.num();
  int np;
  if (0) {
    // Old way: poor: biases simplification at boundary.
    np = nn.ar_fpts.num() + nn.ar_epts.num();
  } else {
    np = nn.ar_fpts.num();
  }
  // Spring as a function of #points and #faces?
  // From looking at many examples of Meshfit, had roughly #f / #p == 7--40 before spring was set below 1e-2f .
  // Let frac = np / nf.
  //  spring = frac < 4 ? 1e-2f : frac < 8 ? 1e-4f : 1e-8f;
  float spring = np < nf * 4 ? 1e-2f : np < nf * 8 ? 1e-4f : 1e-8f;
  // Variable spring constants tends to produce patches of large faces, which gives poor behavior for selective
  // refinement.  So now 1997-08-27 we use constant springs.
  // if (1) spring = 1e-8f;
  // No, that doesn't give good results for meshes >sq100. We go back to higher spring constants.
  if (gspring != -1) spring = gspring;
  if (spring > 0.f) SSTATV2(Slogspring, log10f(spring));
  return spring;
}

// *** ULls
// Solve a linear least squares problem involving a single variable in which the problem decomposes into nd
//  independent univariate LLS problems.
// The system is Ux=b, where the design matrix U is a column vector with m rows
//  (the m constraints coming from either the springs or the projected points).
// The unknown x is simply a scalar (actually, one scalar for each dimension).
// The vector b is also a column vector with m rows.
// To solve it using (UtU)x=Utb, note that UtU is simply the norm of U, and Utb is simply the dot product of U and
// b.  To do this efficiently, UtU and Utb can be accumulated for all nd coordinates simultaneously,
//  while traversing U and b row-by-row.
// Because x minimizes the rss (||Ux-b||^2), its value there relates to its value at the initial p as
//  rss(x) = rss(p) - ||U||^2 * (x-p)^2.
// This avoids the cancellation in the equivalent ||b||^2 - x^2*||U||^2, whose roundoff error can exceed the
//  reduction in rss, particularly for a mesh far from the origin.
class ULls : noncopyable {
 public:
  ULls(float* sol, int nd);
  // Constraint between point pdata and the point on triangle (p1, p2, p) with barycentric
  //  coordinates (param1, param2, 1-param1-param2).
  void enter_fprojection(const Vec3<float>& pdata, const Vec3<float>& p1, const Vec3<float>& p2, float param1,
                         float param2);
  // Constraint between point pdata and the point on edge (p, p1) with barycentric coordinates (1-param1, param1).
  void enter_eprojection(const Point& pdata, const Point& p1, float param1);
  void enter_spring(const Point& pother, float sqrt_spring);
  void solve(double& rss1);  // Updates point pp!
 private:
  float* _sol;
  int _nd;
  Array<double> _vUtU, _vUtb;
  double _rss0{0.};
};

ULls::ULls(float* sol, int nd) : _sol(sol), _nd(nd), _vUtU(nd), _vUtb(nd) { for_int(c, _nd) _vUtU[c] = _vUtb[c] = 0.; }

inline void ULls::enter_fprojection(const Vec3<float>& pdata, const Vec3<float>& p1, const Vec3<float>& p2,
                                    float param1, float param2) {
  const double pa1 = param1, pa2 = param2, u = 1. - pa1 - pa2;
  for_int(c, _nd) {
    const double b = pdata[c] - pa1 * p1[c] - pa2 * p2[c];
    _vUtU[c] += u * u;
    _vUtb[c] += u * b;
    _rss0 += square(u * _sol[c] - b);
  }
}

inline void ULls::enter_eprojection(const Point& pdata, const Point& p1, float param1) {
  const double pa1 = param1, u = 1. - pa1;
  for_int(c, _nd) {
    const double b = pdata[c] - pa1 * p1[c];
    _vUtU[c] += u * u;
    _vUtb[c] += u * b;
    _rss0 += square(u * _sol[c] - b);
  }
}

inline void ULls::enter_spring(const Point& pother, float sqrt_spring) {
  for_int(c, _nd) {
    const double u = sqrt_spring;
    const double b = double(pother[c]) * sqrt_spring;
    _vUtU[c] += u * u;
    _vUtb[c] += u * b;
    _rss0 += square(u * _sol[c] - b);
  }
}

void ULls::solve(double& prss1) {
  double rss1 = _rss0;
  for_int(c, _nd) {
    // _vUtU[c] is zero if every sample has zero weight on the variable (e.g., all samples project onto the outer
    // ring of the neighborhood and there is no spring).  The energy is then independent of the variable, so keep
    // its value.
    const double newv = _vUtU[c] ? _vUtb[c] / _vUtU[c] : _sol[c];
    rss1 -= _vUtU[c] * square(newv - _sol[c]);
    _sol[c] = float(newv);
  }
  prss1 = max(rss1, 0.);
}

// ***

void gather_nn_1(Edge e, NewMeshNei& nn) {
  // Modified version of gather_edge_ring().
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);  // Note that f2 could be nullptr.
  // Current Mesh implementation boundary Edge direction.
  if (mesh.is_boundary(e)) assertx(mesh.most_ccw_vertex(v2) == v1);
  Vertex cv = (mesh.is_boundary(e) ? v2 :  // Current vertex for rotation.
                   !mesh.is_boundary(v1) ? v2
               : !mesh.is_boundary(v2)   ? v1
                                         : (assertnever_ret(""), implicit_cast<Vertex>(nullptr)));
  Vertex ov = mesh.opp_vertex(cv, e);  // Other vertex of rotation (v1 or v2).
  Vertex w = assertx(mesh.most_clw_vertex(cv));
  if (!mesh.is_boundary(cv)) {
    // Find starting point such that all edges ee are visited!
    while (w == ov || mesh.clw_vertex(cv, w) == ov) w = assertx(mesh.clw_vertex(cv, w));
  }
  for (;;) {
    // Add vertex, face, and corner to ring.
    nn.va.push(w);
    {
      Vertex v = w;
      Face f = mesh.ccw_face(cv, mesh.edge(cv, v));
      if (f && (f == f1 || f == f2)) f = mesh.ccw_face(ov, mesh.edge(ov, v));
      if (f) {
        assertx(f != f1 && f != f2);
        // nn.ar_faces += f;
        Corner c0 = mesh.corner(v, f);
        Corner c1 = mesh.ccw_face_corner(c0);
        Corner c2 = mesh.clw_face_corner(c0);  // The inside corner.
        nn.ar_corners.push(Vec3<Corner>(c0, c1, c2));
        P2WedgeInfo p2wi;
        p2wi.wi[0] = &c_winfo(c0);
        p2wi.wi[1] = &c_winfo(c1);
        nn.ar_p2wi.push(p2wi);
      }
    }
    Vertex w2 = mesh.ccw_vertex(cv, w);
    if (w2 == ov) {
      ov = cv;
      cv = w2;
      w2 = mesh.ccw_vertex(cv, w);
    }
    w = w2;
    if (w == nn.va[0]) {
      nn.va.push(w);
      break;
    }
    if (!w) break;
  }
  if (sdebug) {
    assertx((!mesh.is_boundary(v1) && !mesh.is_boundary(v2)) == (nn.va[0] == nn.va.last()));
    assertx(nn.ar_corners.num() == nn.va.num() - 1);
    const int nfexpect =
        mesh.degree(v1) - mesh.is_boundary(v1) + mesh.degree(v2) - mesh.is_boundary(v2) - 2 * (1 + (f2 != nullptr));
    if (nfexpect != nn.ar_corners.num())
      assertnever(SSHOW(mesh.degree(v1), mesh.is_boundary(v1), mesh.degree(v2), mesh.is_boundary(v2), f2 != nullptr,
                        nn.ar_corners.num()));
  }
}

bool gather_nn_valid(Edge e) {
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);  // Notet that f2 could be nullptr.
  Vertex vs = v1, vt = v2;
  Face fl = f1;
  Corner cvsfl = mesh.corner(vs, fl), cvtfl = mesh.ccw_face_corner(cvsfl);
  Corner cvsflo = mesh.ccw_corner(cvsfl);
  Corner cvtflo = mesh.clw_corner(cvtfl);
  Corner cvsfr = !f2 ? nullptr : mesh.clw_corner(cvsfl);
  Corner cvtfr = !f2 ? nullptr : mesh.ccw_corner(cvtfl);
  Corner cvsfro = !f2 ? nullptr : mesh.clw_corner(cvsfr);
  Corner cvtfro = !f2 ? nullptr : mesh.ccw_corner(cvtfr);
  const bool thru_sl = cvsflo && c_wedge_id(cvsfl) == c_wedge_id(cvsflo);
  const bool thru_sr = cvsfro && c_wedge_id(cvsfr) == c_wedge_id(cvsfro);
  const bool thru_tl = cvtflo && c_wedge_id(cvtfl) == c_wedge_id(cvtflo);
  const bool thru_tr = cvtfro && c_wedge_id(cvtfr) == c_wedge_id(cvtfro);
  const bool vs_has_wedge_bnd = vertex_has_hedge_scalar_bnd(vs);
  const bool vt_has_wedge_bnd = vertex_has_hedge_scalar_bnd(vt);
  if (thru_sl && thru_sr && c_wedge_id(cvsfl) == c_wedge_id(cvsfr) && vs_has_wedge_bnd && vt_has_wedge_bnd) {
    if (verb >= 2) Warning("Edge collapse would fragment wedge around vs");
    return false;
  }
  if (thru_tl && thru_tr && c_wedge_id(cvtfl) == c_wedge_id(cvtfr) && vt_has_wedge_bnd && vs_has_wedge_bnd) {
    if (verb >= 2) Warning("Edge collapse would fragment wedge around vt");
    return false;
  }
  if ((thru_sl && thru_sr && c_wedge_id(cvsfl) == c_wedge_id(cvsfr) && c_wedge_id(cvtfl) != c_wedge_id(cvtfr)) ||
      (thru_tl && thru_tr && c_wedge_id(cvtfl) == c_wedge_id(cvtfr) && c_wedge_id(cvsfl) != c_wedge_id(cvsfr))) {
    // Problem is that there are two different attributes that resulting wedge could take on -> problem in encoding.
    if (verb >= 2) Warning("Edge collapse would squash dart");
    return false;
  }
  // These are older more specific checks.
  if (thru_sl && thru_sr && c_wedge_id(cvsfl) != c_wedge_id(cvsfr) && thru_tl && thru_tr &&
      c_wedge_id(cvtfl) == c_wedge_id(cvtfr)) {
    if (verb >= 2) Warning("Edge collapse would squash sharp half-edge at vs");
    assertnever("");
  }
  if (thru_tl && thru_tr && c_wedge_id(cvtfl) != c_wedge_id(cvtfr) && thru_sl && thru_sr &&
      c_wedge_id(cvsfl) == c_wedge_id(cvsfr)) {
    if (verb >= 2) Warning("Edge collapse would squash sharp half-edge at vt");
    assertnever("");
  }
  return true;
}

bool gather_nn_2(Edge e, NewMeshNei& nn) {
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  const int nf = nn.ar_corners.num();
  const bool closed = nn.va[0] == nn.va.last();
  assertx(nn.ar_nwid.empty());
  for_int(i, nf) nn.ar_nwid.push(-1);
  for_int(irep, nf) {
    if (nn.ar_nwid[irep] >= 0) continue;
    Corner crep = nn.ar_corners[irep][2];
    const int wid = nn.ar_rwid_v1.num();
    nn.ar_nwid[irep] = wid;
    int rwid_v1 = c_wedge_id(crep);
    int rwid_v2 = c_wedge_id(crep);
    for_int(dir, 2) {  // Two directions (CCW, CLW).
      int i = irep;
      Corner pc = crep;  // Previous corner.
      for (;;) {
        if (!dir) {
          if (++i >= nf) {
            if (closed) {
              i = 0;
            } else {
              Corner c = mesh.ccw_corner(pc);
              if (c && c_wedge_id(c) == c_wedge_id(pc)) {
                assertx(mesh.corner_face(c) == mesh.face1(e) || mesh.corner_face(c) == mesh.face2(e));
                Corner c2 = mesh.clw_face_corner(c);
                Vertex vo = mesh.corner_vertex(c2);
                if (vo == v1)
                  rwid_v1 = c_wedge_id(c2);
                else if (vo == v2)
                  rwid_v2 = c_wedge_id(c2);
                else
                  assertnever("");
              }
              break;
            }
          }
        } else if (dir && --i < 0) {
          if (closed) {
            i = nf - 1;
          } else {
            Corner c = mesh.clw_corner(pc);
            if (c && c_wedge_id(c) == c_wedge_id(pc)) {
              assertx(mesh.corner_face(c) == mesh.face1(e) || mesh.corner_face(c) == mesh.face2(e));
              Corner c2 = mesh.ccw_face_corner(c);
              Vertex vo = mesh.corner_vertex(c2);
              if (vo == v1)
                rwid_v1 = c_wedge_id(c2);
              else if (vo == v2)
                rwid_v2 = c_wedge_id(c2);
              else
                assertnever("");
            }
            break;
          }
        }
        const int cnwid = nn.ar_nwid[i];
        // if (cnwid >= 0) break;
        Corner c = nn.ar_corners[i][2];
        Corner c1 = !dir ? mesh.clw_corner(c) : mesh.ccw_corner(c);
        Corner pc1 = !dir ? mesh.ccw_corner(pc) : mesh.clw_corner(pc);
        assertx(c1 && pc1);
        assertx((c1 == pc) == (pc1 == c));
        if (c1 == pc) {  // Two faces adjacent on same vertex.
          const bool same = c_wedge_id(c) == c_wedge_id(pc);
          if (cnwid >= 0 && same != (wid == cnwid)) {
            // Equivalence of wid's across edges above v2 (or below v1) would be violated.
            assertnever("Edge collapse would cause problem1");
          }
          // if (cnwid >= 0) break;
          if (!same) break;
          if (cnwid >= 0) {  // 2009-04-15
            assertx(cnwid == wid);
            break;
          }
        } else {  // Two faces across from {f1|f2}.
          // if (cnwid >= 0) break;
          if (!dir) assertx(mesh.ccw_face_corner(c1) == pc1);
          if (dir) assertx(mesh.clw_face_corner(c1) == pc1);
          const bool same = c_wedge_id(pc) == c_wedge_id(pc1) && c_wedge_id(c) == c_wedge_id(c1);
          if (!same) {
            if (1 && c_wedge_id(pc) == c_wedge_id(pc1)) {  // 2009-04-15
              assertx(mesh.corner_face(c1) == mesh.face1(e) || mesh.corner_face(c1) == mesh.face2(e));
              Vertex vo = mesh.corner_vertex(c1);
              if (vo == v1)
                rwid_v1 = c_wedge_id(c1);
              else if (vo == v2)
                rwid_v2 = c_wedge_id(c1);
              else
                assertnever("");
            }
            break;
          }
          if (cnwid >= 0) {  // 2009-04-15
            assertx(cnwid == wid);
            break;
          }
        }
        nn.ar_nwid[i] = wid;
        if (mesh.corner_vertex(c) == v1) rwid_v1 = c_wedge_id(c);
        if (mesh.corner_vertex(c) == v2) rwid_v2 = c_wedge_id(c);
        pc = c;
      }
    }
    for (const int r : nn.ar_rwid_v1) {
      // This check is necessary due to new code for rwid_v1 above, else Filterprog would crash on grotto.
      // if (!assertw(r != rwid_v1 && r != rwid_v2)) return false;
      if (!(r != rwid_v1 && r != rwid_v2)) return false;
    }
    for (const int r : nn.ar_rwid_v2) {
      // Same here.
      // if (!assertw(r != rwid_v1 && r != rwid_v2)) return false;
      if (!(r != rwid_v1 && r != rwid_v2)) return false;
    }
    nn.ar_rwid_v1.push(rwid_v1);
    nn.ar_rwid_v2.push(rwid_v2);
  }
  if (has_wad2 && wfile_prog) {
    assertx(nn.ar_rwid_v1.num() == 1);
    assertx(nn.ar_rwid_v2.num() == 1);
  }
  if (sdebug) for_int(i, nn.ar_corners.num()) assertx(nn.ar_rwid_v1.ok(nn.ar_nwid[i]));
  return true;
}

// To consider the edge collapse of e, gather information about the neighborhood that would result.
bool gather_nn(Edge e, NewMeshNei& nn) {
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);  // Note that f2 could be nullptr.
  // Gather va, ar_corners.
  gather_nn_1(e, nn);
  // Test validity with respect to wedges.
  if (!gather_nn_valid(e)) return false;
  // Gather ar_nwid, ar_rwid.
  if (!gather_nn_2(e, nn)) return false;
  if (minqem) return true;            // 2024-05-30
  Vec2<bool> eoretire{false, false};  // Here, (v1, vo{1,2}) is no longer sharp.
  bool eretire{false};                // Here, (v1, v2) was sharp and there is no adjacent crease.
  // Gather eoretire, eretire.
  {
    const int nc = nn.ar_corners.num();
    const bool closed = nn.va[0] == nn.va.last();
    Vertex vo1 = mesh.side_vertex1(e), vo2 = mesh.side_vertex2(e);
    for_int(i, nc - !closed) {
      // Consider edge between this corner and next one.
      const int j = i < nc - 1 ? i + 1 : 0;
      Corner c0 = nn.ar_corners[i][1];
      Corner cc0 = nn.ar_corners[i][2];
      Vertex vc0 = mesh.corner_vertex(cc0);
      Corner c1 = nn.ar_corners[j][0];
      Corner cc1 = nn.ar_corners[j][2];
      Vertex vc1 = mesh.corner_vertex(cc1);
      assertx(mesh.corner_vertex(c0) == mesh.corner_vertex(c1));
      assertx(mesh.corner_face(cc0) != mesh.corner_face(cc1));
      Vertex vo = mesh.corner_vertex(c0);
      const bool expect_sharp = edge_sharp(mesh.edge(vc0, vo)) || (vc1 != vc0 && edge_sharp(mesh.edge(vc1, vo)));
      if (!expect_sharp) continue;  // No problem.
      const bool will_be_sharp = (!same_discrete(mesh.corner_face(cc0), mesh.corner_face(cc1)) ||
                                  !same_scalar(c0, c1) || nn.ar_nwid[i] != nn.ar_nwid[j]);
      if (will_be_sharp) continue;  // No problem.
      // Problem: edge will in fact retire.
      if (vo == vo1) {
        eoretire[0] = true;
      } else if (vo == vo2) {
        eoretire[1] = true;
      } else {
        // If allowed this, then it would be difficult to encode in vsplit records of PM representation.
        // 1996-04-17 is this still true?
        if (verb >= 2) Warning("Edge collapse would retire external edge");
        return false;
      }
    }
    if (eoretire[0] || eoretire[1]) SSTATV2(Seoretire, (eoretire[0] ? 1 : 0) + (eoretire[1] ? 1 : 0));
  }
  {
    // Retire edge e iff neither v1 nor v2 is a crease vertex
    //  (where a crease vertex has exactly 1 non-retiring sharp edge).
    if (edge_sharp(e)) {
      const int dnse = 2 + (eoretire[0] ? 1 : 0) + (eoretire[1] ? 1 : 0);  // Desired # sharp edges.
      const int v1nse = vertex_num_sharpe(v1), v2nse = vertex_num_sharpe(v2);
      if (v1nse != dnse && v2nse != dnse) eretire = true;
    }
    if (eretire) SSTATV2(Seretire, eretire);
  }
  // Gather ar_vdisc, ar_epts, ar_eptv, ar_eptretire.
  {
    Vertex vo1 = mesh.side_vertex1(e), vo2 = mesh.side_vertex2(e);
    int vcreasei = -1;  // Crease continuation; 1 of possibly 2 edges.
    Vertex cv = (mesh.is_boundary(e)     ? v2
                 : !mesh.is_boundary(v1) ? v2
                 : !mesh.is_boundary(v2) ? v1
                                         : (assertnever_ret(""), implicit_cast<Vertex>(nullptr)));
    Vertex ov = mesh.opp_vertex(cv, e);  // Other vertex of rotation (v1 or v2).
    Vertex w = assertx(mesh.most_clw_vertex(cv));
    if (!mesh.is_boundary(cv)) {
      // Find starting point such that all edges ee are visited!.
      while (w == ov || mesh.clw_vertex(cv, w) == ov) w = assertx(mesh.clw_vertex(cv, w));
    }
    Vertex wf = w;
    int nva = 0;
    for (;;) {
      nva++;
      for_int(i, 2) {  // Run this at most 2 times (usually once).
        Edge ee = mesh.edge(cv, w);
        assertx(ee != e);
        if (!edge_sharp(ee)) {
          assertx(e_setpts(ee).empty());
        } else {
          if ((w == vo1 && eoretire[0]) || (w == vo2 && eoretire[1])) {
            for (eptinfo* pept : e_setpts(ee)) nn.ar_eptretire.push(pept);
          } else {
            const int vi = nva - 1;
            for (eptinfo* pept : e_setpts(ee)) {
              nn.ar_epts.push(pept);
              nn.ar_eptv.push(vi);
            }
            if (!contains(nn.ar_vdisc, vi)) nn.ar_vdisc.push(vi);
            const int dnse = 2 + eoretire[0] + eoretire[1];
            if (edge_sharp(e) && vertex_num_sharpe(cv) == dnse) vcreasei = vi;  // Could be set twice (ok).
          }
        }
        Vertex w2 = mesh.ccw_vertex(cv, w);
        if (w2 == ov) {
          assertx(!i);
          ov = cv;
          cv = w2;
          continue;
        }
        w = w2;
        break;
      }
      if (w == wf || !w) break;
    }
    if (!edge_sharp(e)) {
      assertx(e_setpts(e).empty());
    } else if (eretire) {
      for (eptinfo* pept : e_setpts(e)) nn.ar_eptretire.push(pept);
    } else {
      assertx(vcreasei >= 0);
      for (eptinfo* pept : e_setpts(e)) {
        nn.ar_epts.push(pept);
        nn.ar_eptv.push(vcreasei);
      }
    }
  }
  // Gather ar_fpts.
  for (Face f : mesh.faces(v1)) {
    for (fptinfo* pfpt : f_setpts(f)) nn.ar_fpts.push(pfpt);
    if (f == f1 || f == f2) continue;
  }
  for (Face f : mesh.faces(v2)) {
    if (f == f1 || f == f2) continue;
    for (fptinfo* pfpt : f_setpts(f)) nn.ar_fpts.push(pfpt);
  }
  return true;
}

// Given that optimization starts at position ii between v1 and v2, update scalar wedge attributes around
// the new would-be vertex.
void update_initial_wi(Edge e, const NewMeshNei& nn, int ii, Array<WedgeInfo>& ar_wi) {
  {
    ar_wi.init(0);
    for_int(i, nn.ar_rwid_v1.num()) {
      // It doesn't matter here if ar_rwid_v2 would be chosen since it is interpolated as need be below.
      const int rwid = nn.ar_rwid_v1[i];
      ar_wi.push(gwinfo[rwid]);
    }
  }
  // In the case that half_edges (vs, vt) and (vs, vl) are sharp (and possibly half_edge (vs, vr) is sharp) and
  // vertex vt is smooth, then problem occurs since resulting wedge could be assigned two different attribute
  // values.  This should have been prevented earlier.

  constexpr int not_used = std::numeric_limits<int>::max();

  Corner cv1f1 = mesh.corner(mesh.vertex1(e), mesh.face1(e));
  Corner cv2f1 = mesh.ccw_face_corner(cv1f1);
  Corner cv1f1o = mesh.ccw_corner(cv1f1);
  Corner cv2f1o = mesh.clw_corner(cv2f1);
  const int nwidv1f1o = !cv1f1o ? not_used : find_nwid(nn, cv1f1o);
  const int nwidv2f1o = !cv2f1o ? not_used : find_nwid(nn, cv2f1o);
  const bool cv1f1smooth = cv1f1o && c_wedge_id(cv1f1o) == c_wedge_id(cv1f1);
  const bool cv2f1smooth = cv2f1o && c_wedge_id(cv2f1o) == c_wedge_id(cv2f1);

  Corner cv1f2 = !mesh.face2(e) ? nullptr : mesh.corner(mesh.vertex1(e), mesh.face2(e));
  Corner cv2f2 = !cv1f2 ? nullptr : mesh.clw_face_corner(cv1f2);
  Corner cv1f2o = !cv1f2 ? nullptr : mesh.clw_corner(cv1f2);
  Corner cv2f2o = !cv1f2 ? nullptr : mesh.ccw_corner(cv2f2);
  const int nwidv1f2o = !cv1f2o ? not_used : find_nwid(nn, cv1f2o);
  const int nwidv2f2o = !cv2f2o ? not_used : find_nwid(nn, cv2f2o);
  const bool cv1f2smooth = cv1f2o && c_wedge_id(cv1f2o) == c_wedge_id(cv1f2);
  const bool cv2f2smooth = cv2f2o && c_wedge_id(cv2f2o) == c_wedge_id(cv2f2);

  assertx(!((cv2f1smooth && cv2f2smooth && nwidv2f1o == nwidv2f2o && c_wedge_id(cv1f1) != c_wedge_id(cv1f2)) ||
            (cv1f1smooth && cv1f2smooth && nwidv1f1o == nwidv1f2o && c_wedge_id(cv2f1) != c_wedge_id(cv2f2))));

  if (cv1f1smooth && cv2f1smooth) assertx(nwidv1f1o == nwidv2f1o);
  if (cv1f1smooth)
    ar_wi[nwidv1f1o] = interp_wi(c_winfo(cv1f1), c_winfo(cv2f1), ii);
  else if (cv2f1smooth)
    ar_wi[nwidv2f1o] = interp_wi(c_winfo(cv1f1), c_winfo(cv2f1), ii);

  if (cv1f2smooth && cv2f2smooth) assertx(nwidv1f2o == nwidv2f2o);
  if (cv1f2smooth)
    ar_wi[nwidv1f2o] = interp_wi(c_winfo(cv1f2), c_winfo(cv2f2), ii);
  else if (cv2f2smooth)
    ar_wi[nwidv2f2o] = interp_wi(c_winfo(cv1f2), c_winfo(cv2f2), ii);
}

// Commit the optimized scalar wedge attributes to the new mesh.
void replace_wi(const NewMeshNei& nn, CArrayView<WedgeInfo> ar_wi, CArrayView<int> ar_rwid) {
  assertx(ar_wi.num() == ar_rwid.num());  // Optional.
  for_int(i, nn.ar_corners.num()) {
    const int rwid = ar_rwid[nn.ar_nwid[i]];
    c_wedge_id(nn.ar_corners[i][2]) = rwid;
  }
  for_int(i, ar_wi.num()) {
    const int rwid = ar_rwid[i];
    gwinfo[rwid] = ar_wi[i];
  }
}

// Project the points onto the faces described by nn and newp, and store the results as param.
void project_fpts(const NewMeshNei& nn, const Point& newp, Param& param) {
  const int nf = nn.ar_corners.num();
  assertx(nf);  // At least one face.
  const int np = nn.ar_fpts.num();
  assertw(np);
  Array<Bbox<float, 3>> ar_bbox(nf);
  for_int(i, nf) ar_bbox[i] = Bbox{V(newp, mesh.point(nn.va[i]), mesh.point(nn.va[i + 1]))};
  param.ar_mini.init(np);
  param.ar_bary.init(np);
  Array<float> ar_d2(nf);
  int nproj = 0;
  for_int(pi, np) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    const Point& p = fpt.p;
    // About 1.9 cycles/instr.
    // For X3.m, had nf=7 np=50
    // -> expect 47*7*50*1.9 == ~31255 out of 81500 cycles (38% of local_fit)
    //  observed it is about 40% of cycles in local_fit.
    for_int(i, nf) {
      // 37-46 instructions per loop (+ delays) when '-O'.
      ar_d2[i] = square(lb_dist_point_bbox(p, ar_bbox[i]));
    }
    float min_d2 = BIGFLOAT;
    int min_i = -1;
    Bary min_bary;
    dummy_init(min_bary);
    for (;;) {
      // For X3.m, had nproj = 2.16 -> (2.16 + 1) * 50 * 7 * 9 * 1.9 == ~18900 (23%).
      const int tmin_i = arg_min(ar_d2);
      const float tmin_d2 = ar_d2[tmin_i];
      if (tmin_d2 >= min_d2) break;
      assertx(tmin_d2 != BIGFLOAT);
      ar_d2[tmin_i] = BIGFLOAT;
      nproj++;
      const auto [d2, bary, _] =
          project_point_triangle(p, mesh.point(nn.va[tmin_i]), mesh.point(nn.va[tmin_i + 1]), newp);
      if (d2 < min_d2) {
        min_d2 = d2;
        min_i = tmin_i;
        min_bary = bary;
      }
    }
    // Found closest face min_i and corresponding min_bary.
    assertx(min_i >= 0);
    param.ar_mini[pi] = min_i;
    param.ar_bary[pi] = min_bary;
  }
  if (np) SSTATV2(Snproj, float(nproj) / np);
}

// Optimize the position newp of v1 given fixed parameterizations of the face points (param).
// Returns the resulting geometric energy (before reprojection, hence an overestimate).
double fit_geom(const NewMeshNei& nn, const Param& param, float spring, Point& newp) {
  assertx(nn.ar_corners.num());
  SSTATV2(Sfit_nf, nn.ar_corners.num());
  SSTATV2(Sfit_nfp, nn.ar_fpts.num());
  SSTATV2(Sfit_nep, nn.ar_epts.num());
  ULls ulls(newp.data(), 3);
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    const int mini = param.ar_mini[pi];
    const Bary& bary = param.ar_bary[pi];
    // 50 * (21 + 42 * 3) == ~14000 (17%).
    ulls.enter_fprojection(fpt.p, mesh.point(nn.va[mini]), mesh.point(nn.va[mini + 1]), bary[0], bary[1]);
  }
  for_int(i, nn.ar_epts.num()) {
    const eptinfo& ept = *nn.ar_epts[i];
    const Point& p = ept.p;
    int mini = nn.ar_eptv[i];
    auto [min_d2, min_bary, _] = project_point_segment(p, mesh.point(nn.va[mini]), newp);
    if (nn.ar_vdisc.num() == 2) {
      const int ovi = other_creasevi(nn, mini);
      const auto [d2, bary, unused_clp] = project_point_segment(p, mesh.point(nn.va[ovi]), newp);
      if (d2 < min_d2) {
        min_d2 = d2;
        mini = ovi;
        min_bary = bary;
      }
    }
    ulls.enter_eprojection(p, mesh.point(nn.va[mini]), min_bary);
  }
  if (spring) {
    const float sqrt_spring = sqrt(spring);
    const bool closed = nn.va[0] == nn.va.last();
    for_int(i, nn.va.num() - closed) ulls.enter_spring(mesh.point(nn.va[i]), sqrt_spring);
  }
  double rss1;
  ulls.solve(rss1);
  return rss1;
}

// Evaluate the geometric energy with v1 position at newp.
double evaluate_geom(const NewMeshNei& nn, const Param& param, float spring, const Point& newp) {
  double rss1 = 0.;
  const int nw = nn.va.num();
  const bool closed = nn.va[0] == nn.va.last();
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    const int mini = param.ar_mini[pi];
    const Bary& bary = param.ar_bary[pi];
    rss1 += dist2(fpt.p, interp(mesh.point(nn.va[mini]), mesh.point(nn.va[mini + 1]), newp, bary));
  }
  for_int(i, nn.ar_epts.num()) {
    const eptinfo& ept = *nn.ar_epts[i];
    const int mini = nn.ar_eptv[i];
    float min_d2 = project_point_segment(ept.p, mesh.point(nn.va[mini]), newp).d2;
    if (nn.ar_vdisc.num() == 2) {
      const int ovi = other_creasevi(nn, mini);
      const float d2 = project_point_segment(ept.p, mesh.point(nn.va[ovi]), newp).d2;
      if (d2 < min_d2) min_d2 = d2;
    }
    rss1 += min_d2;
  }
  if (spring) for_int(i, nw - closed) rss1 += spring * dist2(mesh.point(nn.va[i]), newp);
  return rss1;
}

double evaluate_maxerr(const NewMeshNei& nn, const Param& param, const Point& newp) {
  float rss1 = 0.;
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    const int mini = param.ar_mini[pi];
    const Bary& bary = param.ar_bary[pi];
    rss1 = max(rss1, dist2(fpt.p, interp(mesh.point(nn.va[mini]), mesh.point(nn.va[mini + 1]), newp, bary)));
  }
  for_int(i, nn.ar_epts.num()) {
    const eptinfo& ept = *nn.ar_epts[i];
    const int mini = nn.ar_eptv[i];
    float min_d2 = project_point_segment(ept.p, mesh.point(nn.va[mini]), newp).d2;
    if (nn.ar_vdisc.num() == 2) {
      const int ovi = other_creasevi(nn, mini);
      const float d2 = project_point_segment(ept.p, mesh.point(nn.va[ovi]), newp).d2;
      if (d2 < min_d2) min_d2 = d2;
    }
    rss1 = max(rss1, min_d2);
  }
  return rss1;
}

double evaluate_terrain_resid(const NewMeshNei& nn, const Point& newp) {
  const float epsilon = .05f;  // Epsilon on integer grid coordinates.
  // Still safe for puget.16k with single precision.
  assertx(epsilon / float(max(grid_dims)) > 1e-6f);
  double max_d2;
  Vec2<int> npyx;
  float npz;
  get_grid_point(newp, npyx, npz);
  const bool lverb = false;
  // const bool lverb = mesh.num_faces() < 240 && mesh.num_faces() > 238;
  // const bool lverb = mesh.num_faces() < 8;
  // Consider the newp itself.
  {
    const float d2 = square(npz - get_grid_value(npyx));
    max_d2 = d2;
    if (lverb) showf(" centerpoint (%d, %d)=%g grid=%g\n", npyx[1], npyx[0], npz, get_grid_value(npyx));
    // Should be on gridpoint, so zero error.
    assertx(d2 < square(1e-5f));
  }
  // Consider the grid points strictly within the triangles, and verify that triangles are not flipped or degenerate.
  const int nf = nn.ar_corners.num();
  for_int(fi, nf) {
    int p0x, p0y;
    float p0z;
    p0x = npyx[1];
    p0y = npyx[0];
    p0z = npz;
    Vec2<int> p1yx;
    float p1z;
    get_grid_point(mesh.point(nn.va[fi + 0]), p1yx, p1z);
    Vec2<int> p2yx;
    float p2z;
    get_grid_point(mesh.point(nn.va[fi + 1]), p2yx, p2z);
    int p1y = p1yx[0], p1x = p1yx[1], p2y = p2yx[0], p2x = p2yx[1];
    if ((p1x - p0x) * (p2y - p0y) <= (p1y - p0y) * (p2x - p0x)) {
      // Warning("Face would flip or degenerate");
      return k_bad_cost;
    }
    ASSERTX(!((p0x == p1x && p1x == p2x) || (p0y == p1y && p1y == p2y)));
    if (p1y > p2y) {
      std::swap(p1x, p2x);
      std::swap(p1y, p2y);
      std::swap(p1z, p2z);
    }
    if (p0y > p2y) {
      std::swap(p0x, p2x);
      std::swap(p0y, p2y);
      std::swap(p0z, p2z);
    }
    if (p0y > p1y) {
      std::swap(p0x, p1x);
      std::swap(p0y, p1y);
      std::swap(p0z, p1z);
    }
    ASSERTX(p2y >= p1y && p1y >= p0y && p2y > p0y);
    if (lverb)
      showf(" triangle (%d, %d, %g) (%d, %d, %g) (%d, %d, %g)\n", p2x, p2y, p2z, p1x, p1y, p1z, p0x, p0y, p0z);
    if (p2y - p0y < 2) continue;  // No interior grid points.
    const float p20i = 1.f / (p2y - p0y);
    const float cxrinc = (p0x - p2x) * p20i;
    const float czrinc = (p0z - p2z) * p20i;
    // Upper triangle, plus middle horizontal segment!
    if (p2y > p1y + 0) {
      float xrinc = cxrinc;
      float zrinc = czrinc;
      const float p21i = 1.f / (p2y - p1y);
      float xlinc = (p1x - p2x) * p21i;
      float zlinc = (p1z - p2z) * p21i;
      if (xlinc > xrinc) {
        std::swap(xlinc, xrinc);
        std::swap(zlinc, zrinc);
      }
      const bool extra = (p1y > p0y);  // Include middle horizontal segment.
      for_intL(i, 1, p2y - p1y + extra) {
        const int y = p2y - i;
        const float xl = p2x + i * xlinc;
        const float xr = p2x + i * xrinc;
        const float zl = p2z + i * zlinc;
        const float zr = p2z + i * zrinc;
        ASSERTX(xr >= xl);
        if (lverb) showf("  upper %d: (%g, %g) z=[%g, %g]\n", y, xl, xr, zl, zr);
        const float slope = (zr - zl) / (xr - xl);
        for_intL(x, int(xl + 1.f + epsilon), int(xr - epsilon) + 1) {
          const float z = zl + (x - xl) * slope;
          const float d2 = square(z - get_grid_value(V(y, x)));
          if (lverb) showf("   (%d, %d)=%g grid=%g d2=%g\n", x, y, z, get_grid_value(V(y, x)), d2);
          if (d2 > max_d2) max_d2 = d2;
        }
      }
    }
    // Lower triangle.
    if (p1y > p0y + 1) {
      float xrinc = -cxrinc;
      float zrinc = -czrinc;
      const float p10i = 1.f / (p1y - p0y);
      float xlinc = (p1x - p0x) * p10i;
      float zlinc = (p1z - p0z) * p10i;
      if (xlinc > xrinc) {
        std::swap(xlinc, xrinc);
        std::swap(zlinc, zrinc);
      }
      for_intL(i, 1, p1y - p0y) {
        const int y = p0y + i;
        const float xl = p0x + i * xlinc;
        const float xr = p0x + i * xrinc;
        const float zl = p0z + i * zlinc;
        const float zr = p0z + i * zrinc;
        ASSERTX(xr >= xl);
        if (lverb) showf("  lower %d: (%g, %g) z=[%g, %g]\n", y, xl, xr, zl, zr);
        const float slope = (zr - zl) / (xr - xl);
        for_intL(x, int(xl + 1.f + epsilon), int(xr - epsilon) + 1) {
          const float z = zl + (x - xl) * slope;
          const float d2 = square(z - get_grid_value(V(y, x)));
          if (lverb) showf("   (%d, %d)=%g grid=%g d2=%g\n", x, y, z, get_grid_value(V(y, x)), d2);
          if (d2 > max_d2) max_d2 = d2;
        }
      }
    }
  }
  // Consider grid crossings strictly within edges of star(vertex).
  const bool closed = nn.va[0] == nn.va.last();
  for_int(ei, nn.va.num() - closed) {
    int p0x, p0y;
    float p0z;
    p0x = npyx[1];
    p0y = npyx[0];
    p0z = npz;
    Vec2<int> p1yx;
    float p1z;
    get_grid_point(mesh.point(nn.va[ei]), p1yx, p1z);
    int p1y = p1yx[0], p1x = p1yx[1];
    if (lverb) showf(" edge (%d, %d, %g) (%d, %d, %g)\n", p0x, p0y, p0z, p1x, p1y, p1z);
    // Vertical lines.
    if (p1x < p0x) {
      std::swap(p0x, p1x);
      std::swap(p0y, p1y);
      std::swap(p0z, p1z);
    }
    if (p1x > p0x + 1) {
      const float xdi = 1.f / (p1x - p0x);
      const float yinc = (p1y - p0y) * xdi;
      const float zinc = (p1z - p0z) * xdi;
      for_intL(i, 1, p1x - p0x) {
        int x = p0x + i;
        const float yf = p0y + i * yinc;
        const float z = p0z + i * zinc;
        const int y = int(yf);
        const float yr = yf - y;
        ASSERTX(y < grid_dims[0] - 1 || yr < epsilon);
        const float zg = (yr < epsilon ? get_grid_value(V(y, x))
                                       : ((1.f - yr) * get_grid_value(V(y, x)) + yr * get_grid_value(V(y + 1, x))));
        const float d2 = square(z - zg);
        if (d2 > max_d2) max_d2 = d2;
        if (lverb) showf("  vedge(%d, %g)=%g grid=%g d2=%g\n", x, yf, z, zg, d2);
      }
    }
    // Horizontal lines.
    if (p1y < p0y) {
      std::swap(p0x, p1x);
      std::swap(p0y, p1y);
      std::swap(p0z, p1z);
    }
    if (p1y > p0y + 1) {
      const float ydi = 1.f / (p1y - p0y);
      const float xinc = (p1x - p0x) * ydi;
      const float zinc = (p1z - p0z) * ydi;
      for_intL(i, 1, p1y - p0y) {
        const int y = p0y + i;
        const float xf = p0x + i * xinc;
        const float z = p0z + i * zinc;
        int x = int(xf);
        const float xr = xf - x;
        ASSERTX(x < grid_dims[1] - 1 || xr < epsilon);
        const float zg = (xr < epsilon ? get_grid_value(V(y, x))
                                       : ((1.f - xr) * get_grid_value(V(y, x)) + xr * get_grid_value(V(y, x + 1))));
        const float d2 = square(z - zg);
        if (d2 > max_d2) max_d2 = d2;
        if (lverb) showf("  hedge(%g, %d)=%g grid=%g d2=%g\n", xf, y, z, zg, d2);
      }
    }
    // Diagonal lines.
    int p0l = p0y - p0x;
    int p1l = p1y - p1x;
    if (p1l < p0l) {
      std::swap(p0x, p1x);
      std::swap(p0y, p1y);
      std::swap(p0z, p1z);
      std::swap(p0l, p1l);
    }
    if (p0l < p1l + 1) {
      const float ldi = 1.f / (p1l - p0l);
      const float xinc = (p1x - p0x) * ldi;
      const float yinc = (p1y - p0y) * ldi;
      const float zinc = (p1z - p0z) * ldi;
      for_intL(i, 1, p1l - p0l) {
        const float xf = p0x + i * xinc;
        const float yf = p0y + i * yinc;
        const float z = p0z + i * zinc;
        int x = int(xf);
        int y = int(yf);
        float xr = xf - x;
        const float yr = yf - y;
        if (yr > xr + .5f) {
          ASSERTX(yr > xr + 1.f - epsilon);  // Numerical imprecision.
          y++;
          // yr = 0.f;
        } else if (xr > yr + .5f) {
          ASSERTX(xr > yr + 1.f - epsilon);  // Numerical imprecision.
          x++;
          xr = 0.f;
        }
        ASSERTX((x < grid_dims[1] - 1 && y < grid_dims[0] - 1) || xr < epsilon);
        const float zg =
            (xr < epsilon ? get_grid_value(V(y, x))
                          : ((1.f - xr) * get_grid_value(V(y, x)) + xr * get_grid_value(V(y + 1, x + 1))));
        const float d2 = square(z - zg);
        if (d2 > max_d2) max_d2 = d2;
        if (lverb) showf("  dedge(%g, %g)=%g grid=%g d2=%g\n", xf, yf, z, zg, d2);
      }
    }
  }
  return max_d2;
}

// Optimize the scalar attributes of wedges around v1 given fixed parameterizations of the face points (param).
// Returns the resulting scalar energy.
double fit_color(const NewMeshNei& nn, const Param& param, ArrayView<WedgeInfo> ar_wi) {
  assertx(ar_wi.num() == nn.ar_rwid_v1.num());
  // SSTATV2(Srwid, ar_wi.num());
  InlinedArray<unique_ptr<ULls>, 4> ar_ulls;
  for_int(i, ar_wi.num()) {
    A3dColor& newcolor = ar_wi[i].col;
    ar_ulls.push(make_unique<ULls>(newcolor.data(), 3));
  }
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    if (fpt.ptcol()[0] == k_undefined) continue;
    const int mini = param.ar_mini[pi];
    const int nwid = nn.ar_nwid[mini];
    ASSERTX(nn.ar_rwid_v1.ok(nwid));
    const Bary& bary = param.ar_bary[pi];
    const P2WedgeInfo& p2wi = nn.ar_p2wi[mini];
    // Ignore gcolc factor for now.
    ar_ulls[nwid]->enter_fprojection(fpt.ptcol(), p2wi.wi[0]->col, p2wi.wi[1]->col, bary[0], bary[1]);
  }
  double rss1 = 0.;
  int cliprgb = 0;
  for_int(i, ar_wi.num()) {
    double rssp1 = 0.;
    // May have 0 points projecting -> ill-defined -> keeps same value..
    ar_ulls[i]->solve(rssp1);
    rss1 += rssp1;
    A3dColor& newcolor = ar_wi[i].col;
    for_int(c, 3) {
      if (newcolor[c] < 0.f) {
        newcolor[c] = 0.f;
        cliprgb++;
      } else if (newcolor[c] > 1.f) {
        newcolor[c] = 1.f;
        cliprgb++;
      }
    }
  }
  SSTATV2(Scliprgb, cliprgb);
  if (cliprgb) {  // Have some clipped rgb values.
    rss1 = 0.;
    for_int(pi, nn.ar_fpts.num()) {
      const fptinfo& fpt = *nn.ar_fpts[pi];
      if (fpt.ptcol()[0] == k_undefined) continue;
      const int mini = param.ar_mini[pi];
      const int nwid = nn.ar_nwid[mini];
      const Bary& bary = param.ar_bary[pi];
      const P2WedgeInfo& p2wi = nn.ar_p2wi[mini];
      // Ignore gcolc factor for now.
      rss1 += dist2(fpt.ptcol(), interp(p2wi.wi[0]->col, p2wi.wi[1]->col, ar_wi[nwid].col, bary));
    }
  }
  return rss1 * gcolc;
}

// Evaluate the scalar energy with wedge attributes around v1 set to ar_wi.
double evaluate_color(const NewMeshNei& nn, const Param& param, CArrayView<WedgeInfo> ar_wi) {
  assertx(ar_wi.num() == nn.ar_rwid_v1.num());
  double rss1 = 0.;
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    if (fpt.ptcol()[0] == k_undefined) continue;
    const int mini = param.ar_mini[pi];
    const int nwid = nn.ar_nwid[mini];
    const Bary& bary = param.ar_bary[pi];
    const P2WedgeInfo& p2wi = nn.ar_p2wi[mini];
    // Ignore gcolc factor for now.
    rss1 += dist2(fpt.ptcol(), interp(p2wi.wi[0]->col, p2wi.wi[1]->col, ar_wi[nwid].col, bary));
  }
  return rss1 * gcolc;
}

// Evaluate the scalar energy with wedge attributes around v1 set to ar_wi.
double evaluate_normal(const NewMeshNei& nn, const Param& param, CArrayView<WedgeInfo> ar_wi) {
  assertx(ar_wi.num() == nn.ar_rwid_v1.num());
  double rss1 = 0.;
  for_int(pi, nn.ar_fpts.num()) {
    const fptinfo& fpt = *nn.ar_fpts[pi];
    if (fpt.ptnor()[0] == k_undefined) continue;
    const int mini = param.ar_mini[pi];
    const int nwid = nn.ar_nwid[mini];
    const Bary& bary = param.ar_bary[pi];
    const P2WedgeInfo& p2wi = nn.ar_p2wi[mini];
    // Ignore gnorc factor for now.
    rss1 += dist2(fpt.ptnor(), ok_normalized(interp(p2wi.wi[0]->nor, p2wi.wi[1]->nor, ar_wi[nwid].nor, bary)));
  }
  return rss1 * gnorc;
}

void compute_residual(CArrayView<Vector> ar_resid, CArrayView<float> ar_normaldist2, const Vector& vnormal,
                      float& uni_error, float& dir_error) {
  if (ar_resid.empty()) {
    if (numpts) assertw(ar_resid.num());
    uni_error = 0.f;
    dir_error = 0.f;
    return;
  }
  const float accept_factor = 2.f;
  int npnormal = 0;  // Number of possible normal projections.
  int nnormal = 0;
  float bb_x = 0.f, bb_y = 0.f;
  for_int(i, ar_resid.num()) {
    float m2 = mag2(ar_resid[i]);
    float y, x;
    if (ar_normaldist2[i] != BIGFLOAT) npnormal++;
    if ((rnor001 && ar_normaldist2[i] != BIGFLOAT) || ar_normaldist2[i] < square(accept_factor) * m2) {
      nnormal++;
      m2 = ar_normaldist2[i];
      y = my_sqrt(m2);
      x = 0.f;
    } else {
      y = abs(dot(ar_resid[i], vnormal));
      x = my_sqrt(m2 - square(y));
    }
    if (x > bb_x) bb_x = x;
    if (y > bb_y) bb_y = y;
  }
  SSTATV2(Sres_npnor, float(npnormal) / ar_resid.num());
  SSTATV2(Sres_nnor, float(nnormal) / ar_resid.num());
  if (!bb_x) {
    uni_error = 0.f;
    dir_error = bb_y;
  } else {
    float ratio_bb = !bb_x ? 1000.f : !bb_y ? 0.f : bb_y / bb_x;
    if (ratio_bb <= 1.001f) ratio_bb = 1.001f;
    // (When ratio_bb <= 1.f, only the uniform error component matters.)
    const float vtan = 1.f / sqrt(square(ratio_bb) - 1.f);
    float max_u = 0.f;
    for_int(i, ar_resid.num()) {
      float m2 = mag2(ar_resid[i]);
      float y, x;
      if ((rnor001 && ar_normaldist2[i] != BIGFLOAT) || ar_normaldist2[i] < square(accept_factor) * m2) {
        m2 = ar_normaldist2[i];
        y = my_sqrt(m2);
        x = 0.f;
      } else {
        y = abs(dot(ar_resid[i], vnormal));
        x = my_sqrt(m2 - square(y));
      }
      if (!x) {
        if (y > max_u * ratio_bb) max_u = y / ratio_bb;
        // Yes, checked equivalence with below.
      } else {
        const float ratio_yx = y / x;
        if (ratio_yx <= vtan) {
          // Bounded by uniform component.
          const float m = my_sqrt(m2);
          if (m > max_u) max_u = m;
          // Yes, checked equivalence with below at ratio_yx == vtan.
        } else {
          // Bounded by directional component.
          const float desired_d = y + x / vtan;
          if (desired_d > max_u * ratio_bb) max_u = desired_d / ratio_bb;
        }
      }
    }
    uni_error = max_u;
    dir_error = max_u * ratio_bb;
    SSTATV2(Sres_ufrac, 1.f / ratio_bb);
  }
  SSTATV2(Sres_uni, uni_error);
  SSTATV2(Sres_dir, dir_error);
}

// After ecol is committed, reproject points onto new mesh neighborhood and update global structures.
void reproject_locally(const NewMeshNei& nn, float& uni_error, float& dir_error) {
  uni_error = 0.f;
  dir_error = 0.f;
  const bool handle_residuals = !!wfile_prog;
  Vector vnormal{};
  {
    // Compute average vertex normal (as will be done in SrMesh if the vertex doesn't have a unique normal).
    for_int(i, nn.ar_corners.num()) {
      Corner c = nn.ar_corners[i][2];
      const int wid = c_wedge_id(c);
      const Vector& nor = gwinfo[wid].nor;
      assertx(nor[0] != k_undefined);
      vnormal += nor;
    }
    assertw(vnormal.normalize());
  }
  if (rnor001) vnormal = Vector(0.f, 0.f, 1.f);
  Array<Vector> ar_resid;
  Array<float> ar_normaldist2;
  {
    const int totpoints = nn.ar_fpts.num() + nn.ar_epts.num();
    ar_resid.reserve(totpoints);
    ar_normaldist2.reserve(totpoints);
  }
  // Current problem with rnor001:
  //  Both the distance evaluation in fit_geom() and evaluate_geom() and the reprojection here do not use
  //  the (0, 0, 1) vector direction.
  //  That mis-reprojection is the reason that we sometimes see a uniform error component here.
  {
    const int nf = nn.ar_corners.num();
    Array<Bbox<float, 3>> ar_bbox(nf);
    for_int(i, nf) {
      Face f = mesh.corner_face(nn.ar_corners[i][2]);
      ar_bbox[i] = Bbox{mesh.vertices(f) | views::transform([&](Vertex v) { return mesh.point(v); })};
    }
    Array<float> ar_d2(nf);
    for (fptinfo* pfpt : nn.ar_fpts) {
      fptinfo& fpt = *pfpt;
      const Point& p = fpt.p;
      for_int(i, nf) ar_d2[i] = square(lb_dist_point_bbox(p, ar_bbox[i]));
      float min_d2 = BIGFLOAT;
      Face min_f = nullptr;
      Bary min_bary{};
      for (;;) {
        const int tmin_i = arg_min(ar_d2);
        const float tmin_d2 = ar_d2[tmin_i];
        if (tmin_d2 >= min_d2) break;
        assertx(tmin_d2 != BIGFLOAT);
        ar_d2[tmin_i] = BIGFLOAT;
        Face f = mesh.corner_face(nn.ar_corners[tmin_i][2]);
        const Vec3<Point> triangle = mesh.triangle_points(f);
        const auto [d2, bary, _] = project_point_triangle(p, triangle);
        if (d2 < min_d2) {
          min_d2 = d2;
          min_f = f;
          min_bary = bary;
        }
      }
      assertx(min_f);
      fpt.dist2 = min_d2;
      if (have_ccolors && fpt.ptcol()[0] != k_undefined) {
        Vec3<Corner> ca = mesh.triangle_corners(min_f);
        const auto interp_color = interp(c_winfo(ca[0]).col, c_winfo(ca[1]).col, c_winfo(ca[2]).col, min_bary);
        fpt.coldist2() = dist2(interp_color, Point(fpt.ptcol()));
      }
      if (have_cnormals && norfac && fpt.ptnor()[0] != k_undefined) {
        Vec3<Corner> ca = mesh.triangle_corners(min_f);
        const Vector interp_nor =
            ok_normalized(interp(c_winfo(ca[0]).nor, c_winfo(ca[1]).nor, c_winfo(ca[2]).nor, min_bary));
        fpt.nordist2() = mag2(interp_nor - fpt.ptnor());
      }
      point_change_face(&fpt, min_f);
      if (handle_residuals) {
        const Vec3<Point> triangle = mesh.triangle_points(min_f);
        ar_resid.push((p - interp(triangle, min_bary)));
        const Line line{p, vnormal};
        float d2 = BIGFLOAT;
        if (const auto pint = intersect_line_with_triangle(line, triangle); pint) {
          d2 = dist2(p, *pint);
        } else {
          for_int(i, nf) {
            Face f = mesh.corner_face(nn.ar_corners[i][2]);
            Vec3<Point> triangle2 = mesh.triangle_points(f);
            const float eps = 1e-3f;
            // We used to have eps=1e-5f, but this would result in Sres_npnor av=.95 for gcanyon_sq200
            // (it should be 1.0 except for the last edge collapse which changes terrain to a triangle).
            // With eps=1e-3f, Sres_npnor av=.9999 (excellent).
            // It must have been a numerical problem in intersect_line().
            triangle2 = widen_triangle(triangle2, eps);
            if (const auto pint2 = intersect_line_with_triangle(line, triangle2); pint2) {
              d2 = dist2(p, *pint2);
              break;
            }
          }
        }
        ar_normaldist2.push(d2);
      }
    }
  }
  {
    Vertex v1 = mesh.corner_vertex(nn.ar_corners[0][2]);
    const Point& newp = mesh.point(v1);
    for_int(i, nn.ar_epts.num()) {
      eptinfo& ept = *nn.ar_epts[i];
      const Point& p = ept.p;
      int mini = nn.ar_eptv[i];
      float min_d2 = project_point_segment(p, mesh.point(nn.va[mini]), newp).d2;
      if (nn.ar_vdisc.num() == 2) {
        const int ovi = other_creasevi(nn, mini);
        const float d2 = project_point_segment(p, mesh.point(nn.va[ovi]), newp).d2;
        if (d2 < min_d2) {
          min_d2 = d2;
          mini = ovi;
        }
      }
      Edge e = mesh.edge(v1, nn.va[mini]);
      ept.dist2 = min_d2;
      // ept.clp = interp(mesh.point(nn.va[mini]), newp, min_bary);
      // if (mesh.vertex2(e) != v1) min_bary = 1.f - min_bary;
      point_change_edge(&ept, e);
      if (handle_residuals) {
        const Point clp = project_point_segment(p, mesh.point(nn.va[mini]), newp).clp;
        ar_resid.push(p - clp);
        ar_normaldist2.push(BIGFLOAT);
      }
    }
  }
  if (handle_residuals) compute_residual(ar_resid, ar_normaldist2, vnormal, uni_error, dir_error);
}

// Returns success.
bool compute_hull_point(Edge e, const NewMeshNei& nn, Point& newpoint) {
  if (nn.va.num() == 2) {
    Warning("hull: ignoring boundary 'corner' vertex");
    return false;
  }
  // Set up a linear program in normalized coordinates, so that its tolerance tests below are scale-invariant:
  // p' = p * scale + translate, with the neighborhood centered at the origin within [-size / 2, size / 2].
  float scale;
  Vector translate;
  const float transf_border = 10.f;  // Allow vertex to go anywhere.
  // const float transf_border = .25f;  // Severely constrain the vertex.
  // const float transf_border = 1.f;
  const float transf_size = 1.f;
  {
    // The faces adjacent to the edge span the neighbors of both its vertices.
    const Bbox bbox{concatenate(mesh.vertices(mesh.vertex1(e)), mesh.vertices(mesh.vertex2(e))) |
                    views::transform([&](Vertex v) { return mesh.point(v); })};
    if (!bbox.max_side()) {
      Warning("Empty bbox");
      return false;
    }
    scale = transf_size / bbox.max_side();
    translate = (Point(0.f, 0.f, 0.f) - interp(bbox[0], bbox[1])) * scale;
  }
  // Gather constraints.
  Array<LinearFunc> ar_lf;
  {
    Vertex v2 = mesh.vertex2(e);
    Face f1 = mesh.face1(e), f2 = mesh.face2(e);
    Polygon poly;
    for (Vertex v : mesh.vertices(e)) {
      for (Face f : mesh.faces(v)) {
        if (v == v2 && (f == f1 || f == f2)) continue;
        mesh.polygon(f, poly);
        Vector normal = poly.get_normal_dir();
        // Normalize the normal, so that the constraint tolerances are distances.
        if (!normal.normalize()) {
          Warning("Ignoring degenerate face");
          continue;
        }
        if (innerhull) normal = -normal;
        const Point pold = poly[0];
        Point pnew = pold * scale + translate;
        if (1) {
          if (max_abs_element(pnew) >= transf_size * .5f + 1e-4f) assertnever("");
        }
        ar_lf.push(LinearFunc(normal, pnew));
      }
    }
  }
  if (1) {
    // See if (v1 + v2) / 2 satisfies the constraints.  (Useful in the case of complete planarity.)
    const Point pcand = interp(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e)));
    Point pcandnew = pcand * scale + translate;
    const bool ok = ranges::all_of(ar_lf, [&](const LinearFunc& lf) { return lf.eval(pcandnew) >= -1e-5f; });
    if (ok) {
      if (verb >= 2) Warning("Using midpoint as hull point");
      newpoint = pcand;
      return true;
    }
  }
  // Gather objective function.
  Vector link_normal;
  {
    Polygon poly;
    const bool closed = nn.va[0] == nn.va.last();
    if (!closed) Warning("compute_hull not designed for boundaries");
    for_int(i, nn.va.num() - closed) poly.push(mesh.point(nn.va[i]));
    link_normal = poly.get_normal_dir();
    // Normalize the objective direction.
    if (!link_normal.normalize()) {
      Warning("Zero volume gradient; skipping");
      return false;
    }
    if (innerhull) link_normal = -link_normal;
  }
  // Maximize the displacement against the link normal, subject to lf.eval(p) >= 0 for every constraint.
  const auto [status, pnew] = maximize_over_halfspaces(-link_normal, ar_lf);
  if (status == ELpStatus::infeasible) {
    if (verb >= 2) Warning("hull: no point satisfies the constraints");
    return false;
  }
  if (status == ELpStatus::unbounded) {
    if (verb >= 2) Warning("hull: objective function is unbounded");
    return false;
  }
  for_int(c, 3) {
    if (pnew[c] < -(transf_border + transf_size * .5f)) {
      if (verb >= 2) Warning("hull point outside border_min");
      return false;
    }
    if (pnew[c] > transf_border + transf_size * .5f) {
      if (verb >= 2) Warning("hull point outside border_max");
      return false;
    }
  }
  // Test the constraints only within the border, where float roundoff in their evaluation is small.
  for (const LinearFunc& lf : ar_lf) assertx(lf.eval(pnew) >= -1e-4f);
  newpoint = (pnew - translate) / scale;
  return true;
}

float compute_volume_before(Edge e) {
  float vol = 0.f;
  Vertex v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  for (Vertex v : mesh.vertices(e)) {
    for (Face f : mesh.faces(v)) {
      if (v == v2 && (f == f1 || f == f2)) continue;
      const Vec3<Point> triangle = mesh.triangle_points(f);
      vol += dot<float>(cross(triangle[0], triangle[1]), triangle[2]);
    }
  }
  return vol;
}

float compute_volume_after(const NewMeshNei& nn, const Point& newp) {
  float vol = 0.f;
  for_int(i, nn.va.num() - 1) vol += dot<float>(cross(mesh.point(nn.va[i]), mesh.point(nn.va[i + 1])), newp);
  return vol;
}

float compute_area_before(Edge e) {
  float area = 0.f;
  Vertex v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  for (Vertex v : mesh.vertices(e)) {
    for (Face f : mesh.faces(v)) {
      if (v == v2 && (f == f1 || f == f2)) continue;
      area += mesh.area(f);
    }
  }
  return area;
}

float compute_area_after(const NewMeshNei& nn, const Point& newp) {
  float area = 0.f;
  for_int(i, nn.va.num() - 1) area += my_sqrt(area2(mesh.point(nn.va[i]), mesh.point(nn.va[i + 1]), newp));
  return area;
}

bool is_grid_corner(Vertex v) {
  Vec2<int> pyx;
  float pz;
  get_grid_point(mesh.point(v), pyx, pz);
  return (pyx[0] == 0 || pyx[0] == grid_dims[0] - 1) && (pyx[1] == 0 || pyx[1] == grid_dims[1] - 1);
}

bool is_uv_corner(Corner c) {
  const Uv& uv = c_winfo(c).uv;
  const float eps = 1e-6f;
  return ((abs(uv[0] - 0.f) < eps || abs(uv[0] - 1.f) < eps) && (abs(uv[1] - 0.f) < eps || abs(uv[1] - 1.f) < eps));
}

int estimate_ii(Vertex v1, Vertex v2, const Point& newp) {
  const Point& p1 = mesh.point(v1);
  const Point& p2 = mesh.point(v2);
  const Vector vp = p2 - p1;
  const float vpm2 = mag2(vp);
  if (!vpm2) return 1;
  const float a = dot(newp - p1, vp) / vpm2;
  const float fudge = 0.2f;
  return a < fudge ? 2 : a > 1.f - fudge ? 0 : 1;
}

void project_vnew_nn(Edge e, const Point& newp, Face& pcf, Bary& pbary, Point& pclp) {
  Vertex v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);  // Note that f2 could be nullptr.
  float min_d2 = BIGFLOAT;
  pcf = f1;  // Dummy assignment for clang-tidy.
  for (Vertex v : mesh.vertices(e)) {
    for (Face f : mesh.faces(v)) {
      if (v == v2 && (f == f1 || f == f2)) continue;
      const Vec3<Point> triangle = mesh.triangle_points(f);
      const auto [d2, bary, clp] = project_point_triangle(newp, triangle);
      if (d2 < min_d2) {
        min_d2 = d2;
        pcf = f;
        pbary = bary;
        pclp = clp;
      }
    }
  }
}

template <int n>
Vec<float, n> interp_3way(const Vec<float, n>& ar1, const Vec<float, n>& ar2, const Vec<float, n>& ar3,
                          const Bary& bary) {
  if (ar1[0] == k_undefined) return ntimes<n>(k_undefined);
  return interp(ar1, ar2, ar3, bary);
}

void perform_attrib_project(Edge e, const Point& newp, ArrayView<WedgeInfo> ar_wi) {
  assertx(ar_wi.num() == 1);
  Face cf;
  Bary bary;
  Point clp;
  project_vnew_nn(e, newp, cf, bary, clp);
  Vec3<Vertex> va = mesh.triangle_vertices(cf);
  const WedgeInfo& wi1 = c_winfo(mesh.corner(va[0], cf));
  const WedgeInfo& wi2 = c_winfo(mesh.corner(va[1], cf));
  const WedgeInfo& wi3 = c_winfo(mesh.corner(va[2], cf));
  WedgeInfo& wi = ar_wi[0];
  wi.col = interp_3way(wi1.col, wi2.col, wi3.col, bary);
  wi.nor = interp_3way(wi1.nor, wi2.nor, wi3.nor, bary);
  wi.uv = interp_3way(wi1.uv, wi2.uv, wi3.uv, bary);
  // Interpolated normal may be zero.  Will test for this later.
  if (wi.nor[0] != k_undefined) wi.nor.normalize();
}

// Note that ar_ce may contain duplicate wid or owid !
Array<CacheEntry> tvc_get_e_cacheentry(Edge e, bool edir) {
  Corner csl = mesh.corner(mesh.vertex1(e), mesh.face1(e));
  Corner ctl = mesh.ccw_face_corner(csl);
  Corner cll = mesh.ccw_face_corner(ctl);
  ASSERTX(mesh.corner_vertex(cll) == mesh.side_vertex1(e));
  Corner csr = mesh.clw_corner(csl), ctr = nullptr, crr = nullptr;
  if (csr) {
    ctr = mesh.clw_face_corner(csr);
    crr = mesh.clw_face_corner(ctr);
    ASSERTX(mesh.corner_vertex(crr) == mesh.side_vertex2(e));
  }
  if (edir) {
    std::swap(cll, crr);
    std::swap(csl, ctr);
    std::swap(ctl, csr);
  }
  const bool add_duplicates = true;
  Array<CacheEntry> ar_ce;
  if (1) {
    // Current PM face vertex order.
    if (csl) ar_ce.push_array(V(CacheEntry(csl), CacheEntry(ctl), CacheEntry(cll)));
    if (csr) {
      if (add_duplicates || !csl || (!tvcowid && c_wedge_id(csr) != ar_ce[0].wid) ||
          (tvcowid && c_tvc_owid(csr) != ar_ce[0].owid))
        ar_ce.push(CacheEntry(csr));
      if (1) ar_ce.push(CacheEntry(crr));
      if (add_duplicates || !csl || (!tvcowid && c_wedge_id(ctr) != ar_ce[1].wid) ||
          (tvcowid && c_tvc_owid(ctr) != ar_ce[1].owid))
        ar_ce.push(CacheEntry(ctr));
    }
  } else {
    // Could be possibly better order for PM face order.
    assertnever("");
    // Process in order: cll, csl, ctl,  ctr, csr, crr.
  }
  if (!add_duplicates) {
    for_int(i, ar_ce.num()) {
      for_intL(j, i + 1, ar_ce.num()) {
        if (!tvcowid) ASSERTX(ar_ce[i].wid != ar_ce[j].wid);
        ASSERTX(ar_ce[i].owid != ar_ce[j].owid);
      }
    }
  }
  return ar_ce;
}

void tvc_print_cache() {
  std::cerr << "cache={\n";
  for (const CacheEntry& ce : tvc_cache)
    std::cerr << sform(" (wid=%d, v=%d, owid=%d)\n", ce.wid, (ce.v ? mesh.vertex_id(ce.v) : 0), ce.owid);
  std::cerr << "}\n";
}

void tvc_update_cache(Edge e) {
  // Insert wedges referred to by {fl, fr} into tvc_cache.
  // Final PM order:  { facel , facer , cached_vertices } , so insert them in reverse order.
  Array<CacheEntry> ar_ce;
  {
    float tvccost;
    bool edir;
    get_tvc_cost_edir(e, tvccost, edir);
    ar_ce = tvc_get_e_cacheentry(e, edir);
  }
  const bool print_cache = false;
  if (print_cache) SHOWL;
  for_int(ii, ar_ce.num()) {
    const CacheEntry& ce = ar_ce[ar_ce.num() - 1 - ii];
    // Insert ce into tvc_cache.
    CacheEntry cetmp = ce;
    bool found = false;
    for_int(j, tvc_cache.num()) {
      ranges::swap(tvc_cache[j], cetmp);
      if (cetmp.wid == (!tvcowid ? ce.wid : ce.owid)) {
        found = true;
        break;
      }
    }
    tvc_ncachemiss += !found;
    if (print_cache) tvc_print_cache();
  }
}

// For min_chart_bnd_vertices, the current number of boundary vertices of each chart (material id).
Map<int, int> chart_num_boundary_vertices;

// Returns the charts (material ids) whose boundary contains vertex v, i.e., all its adjacent charts if it is
// adjacent to two or more charts or if it lies on the mesh boundary.
Array<int> charts_with_boundary_vertex(Vertex v) {
  Array<int> charts;
  for (Face f : mesh.faces(v))
    if (!contains(charts, f_matid(f))) charts.push(f_matid(f));
  if (charts.num() < 2 && !mesh.is_boundary(v)) charts.init(0);
  return charts;
}

// Returns false if removing vertex v would leave some chart with fewer than min_chart_bnd_vertices.
bool can_remove_chart_boundary_vertex(Vertex v) {
  for (const int chart : charts_with_boundary_vertex(v))
    if (chart_num_boundary_vertices.get(chart) <= min_chart_bnd_vertices) return false;
  return true;
}

void initialize_chart_num_boundary_vertices() {
  chart_num_boundary_vertices.clear();
  for (Vertex v : mesh.vertices())
    for (const int chart : charts_with_boundary_vertex(v)) chart_num_boundary_vertices[chart]++;
}

bool try_ecol_legal(Edge e, Vertex v1, Vertex v2, int v1nse, int v2nse) {
  if (no_simp_bnd && (mesh.is_boundary(v1) || mesh.is_boundary(v2))) return false;
  if (maxvalence && mesh.degree(v1) + mesh.degree(v2) - (mesh.is_boundary(e) ? 3 : 4) > maxvalence) return false;
  if (strict_sharp) {
    // Also see additional restrictions on min_ii below.
    if (!edge_sharp(e)) {
      if (v1nse >= 1 && v2nse >= 1) {
        if (verb >= 2) Warning("Edge collapse would offend sharp edges (a)");
        return false;
      }
    } else {
      if (v1nse >= 3 && v2nse >= 3) {
        if (verb >= 2) Warning("Edge collapse would offend sharp edges (b)");
        return false;
      }
      for (Face f : mesh.faces(e)) {
        Vertex vs = mesh.opp_vertex(e, f);
        if (edge_sharp(mesh.edge(v1, vs)) && edge_sharp(mesh.edge(v2, vs))) {
          if (verb >= 2) Warning("Edge collapse would offend sharp edges (c)");
          return false;
        }
      }
      if ((v1nse == 1 && v2nse != 2) || (v2nse == 1 && v1nse != 2)) {
        if (verb >= 2) Warning("Edge collapse would cause dart to vanish");
        return false;
      }
    }
  }
  return true;
}

struct SegmentIntersection {
  Uv intersection;
  float t12;
  float t34;
};

template <typename Precision = double>
std::optional<SegmentIntersection> intersect_segments(const Uv& p1, const Uv& p2, const Uv& p3, const Uv& p4) {
  static_assert(std::is_floating_point_v<Precision>);
  const Precision dx12 = Precision{p2[0]} - p1[0];
  const Precision dy12 = Precision{p2[1]} - p1[1];
  const Precision dx34 = Precision{p4[0]} - p3[0];
  const Precision dy34 = Precision{p4[1]} - p3[1];
  const Precision denominator = dx12 * dy34 - dy12 * dx34;
  if (denominator == 0.0f) return {};  // The segments are parallel or collinear.

  const Precision dx13 = Precision{p3[0]} - p1[0];
  const Precision dy13 = Precision{p3[1]} - p1[1];
  const Precision t12 = (dx13 * dy34 - dy13 * dx34) / denominator;
  const Precision t34 = (dx13 * dy12 - dy13 * dx12) / denominator;
  if (t12 < 0.0f || t12 > 1.0f || t34 < 0.0f || t34 > 1.0f) return {};  // The intersection is outside the segments.

  const Uv intersection{float(p1[0] + t12 * dx12), float(p1[1] + t12 * dy12)};
  return SegmentIntersection{intersection, float(t12), float(t34)};
}

void check_ccw(Vertex v) {
  for (Face f : mesh.faces(v)) {
    const Vec3<Uv> pt = transformed(mesh.triangle_corners(f), [&](Corner c) { return c_winfo(c).uv; });
    assertw(signed_area(pt[0], pt[1], pt[2]) >= 0.f);
  }
}

// Returns the maximum displacement of any point on the mesh surface to its corresponding point with the same
// parametric coordinate after the collapse of the edge e at position ii (0 or 2), or -1.0 if the collapse is
// illegal.  This metric corresponds to "Appearance-preserving simplification" [Cohen et al 1998].
// The max displacement occurs either at the removed vertex v1 or at an edge-edge crossing in the parametric domain.
// TODO: Use 2D coordinates.
double evaluate_aps(Edge e, int ii) {
  assertx(ii == 0 || ii == 2);
  Vertex v1 = ii == 2 ? mesh.vertex2(e) : mesh.vertex1(e);  // The removed vertex is v1.
  Vertex v2 = ii == 2 ? mesh.vertex1(e) : mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  Corner cv1f1 = mesh.corner(v1, f1), cv1f2 = f2 ? mesh.corner(v1, f2) : nullptr;
  const int wid_v1f1 = c_wedge_id(cv1f1), wid_v1f2 = f2 ? c_wedge_id(cv1f2) : -1;

  // Obtain the squared displacement at the removed vertex v1, and verify parametric bijectivity.
  double max_mag2 = -1.;
  for (Corner c : mesh.corners(v1)) {
    Corner cs1 = mesh.ccw_face_corner(c), cs2 = mesh.clw_face_corner(c);
    Vertex vs1 = mesh.corner_vertex(cs1), vs2 = mesh.corner_vertex(cs2);
    if (vs1 == v2 || vs2 == v2) continue;  // Skip the face as it becomes degenerate after the edge collapse.
    Face f = mesh.corner_face(c);
    Face ft = c_wedge_id(c) == wid_v1f1 ? f1 : (assertx(f2 && c_wedge_id(c) == wid_v1f2), f2);
    assertx(f_matid(f) == f_matid(ft));  // (Necessary but not sufficient.)
    const Vec3<Uv> pt{c_winfo(mesh.corner(v2, ft)).uv, c_winfo(cs1).uv, c_winfo(cs2).uv};
    if (signed_area(pt[0], pt[1], pt[2]) <= 0.f) return -1.;  // Parametric foldover (non-bijectivity).
    const Uv& pt1 = c_winfo(c).uv;
    const float b0 = signed_area(pt1, pt[1], pt[2]);
    const float b1 = signed_area(pt1, pt[2], pt[0]);
    const float b2 = signed_area(pt1, pt[0], pt[1]);
    if (b0 >= 0.f && b1 >= 0.f && b2 >= 0.f) {
      const float reciprocal = 1.f / (b0 + b1 + b2);
      const Bary bary(b0 * reciprocal, b1 * reciprocal, b2 * reciprocal);
      const Point v1_correspondence = interp(mesh.point(v2), mesh.point(vs1), mesh.point(vs2), bary);
      max_mag2 = max(max_mag2, dist2<double>(v1_correspondence, mesh.point(v1)));
    }
  }
  if (max_mag2 == -1.) {
    if (verb >= 2) Warning("Not valid APS - Vertex is not inside any new face in the texture domain");
    return -1.;
  }

  // Also consider the displacements at all edge-edge crossings.
  const Array verts(mesh.vertices(v1) |
                    views::filter([&](Vertex v) { return v != v2 && !edge_sharp(mesh.edge(v1, v)); }));
  for (Vertex v : verts) {
    const Uv& p = c_winfo(mesh.corner(v, mesh.face(v, v1))).uv;
    const Uv& p1 = c_winfo(mesh.corner(v1, mesh.face(v, v1))).uv;
    const Point pv = mesh.point(v);
    for (Vertex vv : verts) {
      if (vv == v) continue;
      Corner cvv = mesh.ccw_corner(v1, mesh.edge(v1, vv));
      Face ft = c_wedge_id(cvv) == wid_v1f1 ? f1 : (assertx(c_wedge_id(cvv) == wid_v1f2), f2);
      const Uv& p2 = c_winfo(mesh.corner(v2, ft)).uv;
      const Uv& pp = c_winfo(mesh.corner(vv, mesh.face(vv, v1))).uv;
      if (const auto result = intersect_segments(p1, p, p2, pp)) {
        const auto [intersection, t12, t34] = *result;
        const Point pp1 = interp(pv, mesh.point(v1), t12), pp2 = interp(mesh.point(vv), mesh.point(v2), t34);
        max_mag2 = max(max_mag2, dist2<double>(pp1, pp2));
      }
    }
  }

  double max_mag = sqrt(max_mag2);
  if (mesh.is_boundary(v1)) max_mag *= aps_bnd_fac;
  return max_mag;
}

// Returns true if the face fc and its neighbors fnei have a legal configuration of material ids.
bool strict_mat_neighbors(Face fc, const Vec3<Face>& fnei) {
  assertx(fc);
  const int matfc = f_matid(fc);
  const int matf0 = fnei[0] ? f_matid(fnei[0]) : -1;
  const int matf1 = fnei[1] ? f_matid(fnei[1]) : -1;
  const int matf2 = fnei[2] ? f_matid(fnei[2]) : -1;
  // If all neighbors different, face is either single chart or part of one adjacent chart but at a corner,
  // so all is OK.
  if (matf0 != matf1 && matf0 != matf2 && matf1 != matf2) return true;
  // If all neighbors same, face is not along any boundary, and is OK.
  if (matf0 == matf1 && matf0 == matf2 && matf1 == matf2) {
    if (matf0 == -1) {
      // OK to have single chart surrounded by surface boundaries.
    } else {
      // We cannot have isolated triangle chart without 3 corners.
      assertx(matfc == matf0);
    }
    return true;
  }
  // Two neighbors are the same, and one is different.
  // then center face must have same material as the two same neighbors.
  if (matf0 == matf1) return matfc == matf0;
  if (matf0 == matf2) return matfc == matf0;
  if (matf1 == matf2) return matfc == matf1;
  assertnever("");
}

float trishape_quality(const Point& p0, const Point& p1, const Point& p2) {
  return pow(aspect_ratio(p0, p1, p2), trishapepow);
}

bool desire_edge_orientation_swap(Edge e, int min_ii) {
  bool bswap = false;
  Face f2 = mesh.face2(e);
  // Old test: encouraged min_ii == 2 if possible:
  // if (f2 && min_ii == 0) bswap = true;
  // New test: encourage short CLW rotation from vl to vr:
  if (f2) {
    Vertex vs = mesh.vertex1(e), vt = mesh.vertex2(e);
    Vertex vl = mesh.side_vertex1(e), vr = mesh.side_vertex2(e);
    int dir = -1;  // 0 == CCW, 1 == CLW.
    int jmin = std::numeric_limits<int>::max();
    Vec2<bool> ar_ok = {false, false};
    for_int(i, 2) {
      if (minii2) {
        if (min_ii == 0 && i == 1) continue;  // Force swap.
        if (min_ii == 2 && i == 0) continue;  // Disallow swap.
      }
      Vertex v = vl;
      int j = 0;
      for (;;) {
        j++;
        v = !i ? mesh.ccw_vertex(vs, v) : mesh.clw_vertex(vt, v);
        assertx(v != vl);
        if (!v || v == vr) break;
      }
      if (v != vr) continue;
      ar_ok[i] = true;
      if (j <= jmin) {
        jmin = j;
        dir = i;
      }
    }
    assertx(dir >= 0 && dir <= 1);
    assertx(jmin >= 1);
    if (dir == 0) bswap = true;
    if (tvcfac) {
      float tvccost;
      bool edir;
      get_tvc_cost_edir(e, tvccost, edir);
      assertx(ar_ok[edir ? 0 : 1]);
      bswap = edir;
      SSTATV2(Sswap, bswap);
    }
  }
  // bswap = false; if (f2 && min_ii == 0) bswap = true;
  return bswap;
}

void write_mvertex(std::ostream& os, Vertex v, const char* sinfo) {
  const Point& p = mesh.point(v);
  LineWriter w;
  w << "MVertex " << mesh.vertex_id(v) << ' ';
  for_int(c, 3) w << ' ' << p[c];
  if (sinfo) w << " {" << sinfo << '}';
  w.write_line(os);
}

void write_corner(std::ostream& os, Vertex v, Corner c, const char* sinfo) {
  LineWriter w;
  w << "Corner " << mesh.vertex_id(v) << ' ' << mesh.face_id(mesh.corner_face(c)) << " {" << sinfo << '}';
  w.write_line(os);
}

void write_corners(std::ostream& os, Vertex v, string& str) {
  if (0) {
    for (Corner c : mesh.corners(v)) write_corner(os, v, c, generate_corner_string(c, str));
  } else {
    int prev_wid = -1;
    const char* s = "";
    for (Corner c : mesh.corners(v)) {
      const int wid = c_wedge_id(c);
      if (wid != prev_wid) {
        s = generate_corner_string(c, str);
        prev_wid = wid;
      }
      write_corner(os, v, c, s);
    }
  }
}

#if defined(__clang__) && __clang_major__ >= 21
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wnrvo"  // Silence warnings on multiple return object constructions in try_ecol().
#endif

// The best configuration found by the search in try_ecol().
struct EcolConfig {
  double rssa{0.};
  Point p{};
  Array<WedgeInfo> ar_wi;  // Indexed by nn.ar_nwid.
  float dir_error{0.f};
  bool bswap{false};  // Result of desire_edge_orientation_swap(); set by parallel_optimize() for a prior.
};

struct EcolResult {
  EResult result;
  float cost{k_bad_cost};
  int min_ii{-1};
  Vertex vs{nullptr};
  EcolConfig config{};  // Set only if !commit and result == R_success.
};

// Consider the edge collapse of edge e.  If prior is given, it is the result of an evaluation (with !commit) of
// the same edge in the same neighborhood, whose best configuration is committed without searching again.
EcolResult try_ecol(Edge e, bool commit, const EcolResult* prior = nullptr) {
  if (prior) assertx(commit && prior->result == R_success);
  EcolResult ecol_result;
  if (commit)
    ASSERTX(mesh.nice_edge_collapse(e));
  else if (!mesh.nice_edge_collapse(e))
    return {R_illegal};
  Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);                    // Note that f2 could be nullptr.
  Vertex vo1 = mesh.side_vertex1(e), vo2 = mesh.side_vertex2(e);  // Note that vo2 could be nullptr.
  const int v1nse = vertex_num_sharpe(v1), v2nse = vertex_num_sharpe(v2);
  if (!try_ecol_legal(e, v1, v2, v1nse, v2nse)) return {R_illegal};
  NewMeshNei nn;
  if (!gather_nn(e, nn)) return {R_illegal};
  Dihedral dih;
  if (!terrain) dih = enter_dihedral(e, nn);
  BoundingSphere new_bsphere;
  dummy_init(new_bsphere);
  if (bspherefac) new_bsphere = bsphere_union(v_bsphere(v1), v_bsphere(v2));
  const float spring = compute_spring(nn);
  double rssf;
  if (!relerror) {
    rssf = 0.;
  } else if (minvolume) {
    rssf = compute_volume_before(e);
    if (hull && innerhull) rssf = -rssf;
  } else if (minarea) {
    rssf = compute_area_before(e);
  } else if (minedgelength) {
    rssf = 0.;
  } else if (minvdist || terrain || minqem || minaps || minrandom) {
    assertnever("never use relerror");
  } else {
    assertx(!maxerr);
    double rssfg = 0., rssfc = 0., rssfn = 0.;
    for (const fptinfo* pfpt : nn.ar_fpts) rssfg += pfpt->dist2;
    for (const eptinfo* pept : nn.ar_epts) rssfg += pept->dist2;
    if (spring) {
      for (Vertex v : mesh.vertices(e)) {
        for (Edge ee : mesh.edges(v)) {
          if (v == v2 && ee == e) continue;  // Count e exactly once.
          rssfg += spring * mesh.length2(ee);
        }
      }
    }
    if (have_ccolors && gcolc) {
      for (fptinfo* pfpt : nn.ar_fpts) rssfc += pfpt->coldist2();
      rssfc *= gcolc;
    }
    if (have_cnormals && gnorc) {
      for (fptinfo* pfpt : nn.ar_fpts) rssfn += pfpt->nordist2();
      rssfn *= gnorc;
    }
    rssf = rssfg + rssfc + rssfn;
  }
  {
    float rssfpenalty = 0.f;
    for (const eptinfo* pept : nn.ar_eptretire) {
      dummy_use(pept);
      // Do not create benefit! pept->dist2 could be > length2(e)!
      //  not: rssfg += pept->dist2;
      rssfpenalty += mesh.length2(e);  // Penalty for retirement.
    }
    if (desdfac) rssfpenalty += square(gdiam * desdfac) * abs(v_desh(v1) - v_desh(v2));
    if (desnfac) rssfpenalty += square(gdiam * desnfac) * (v_desn(v1) + v_desn(v2));
    rssf -= rssfpenalty;
  }
  rssf *= gcostnorm;  // Make the cost dimensionless.
  if (minqem) gather_nn_qem(e, nn);
  // Consider 3 optimizations with different starting locations.
  double min_rssa = BIGFLOAT;
  int min_ii = -1;
  Point min_p;
  Array<WedgeInfo> min_ar_wi;
  float min_dir_error;
  dummy_init(min_p, min_dir_error);
  const bool have_fakeii = (minqem && !no_fit_geom) || hull;
  for_int(fakeii, prior ? 0 : 3 + have_fakeii) {
    int ii = fakeii;
    bool strict_ii = false;
    if (fakeii == 3) {
      ii = 1;
      if (!edge_sharp(e)) {
        if (v1nse >= 1 && v2nse >= 1) {
        } else if (v1nse >= 1) {
          ii = 2;
          strict_ii = true;
        } else if (v2nse >= 1) {
          ii = 0;
          strict_ii = true;
        }
      } else {
        if (v1nse >= 3 && v2nse >= 3) {
        } else if (v1nse >= 3) {
          ii = 2;
          strict_ii = true;
        } else if (v2nse >= 3) {
          ii = 0;
          strict_ii = true;
        }
      }
    }
    if (have_fakeii && fakeii < 3 && minqem && qemvolume) continue;
    if (hull && fakeii < 3) continue;
    if (minii1 && ii != 1) continue;
    if (nominii1 && ii == 1) continue;
    // Added these tests to speed up search by not considering cases that lead to crease and corner migration.
    if (minii2) {
      if (ii == 1) continue;
      if (mesh.is_boundary(e)) {
        if (ii != 2) continue;
        if (terrain) {
          if (is_grid_corner(v2)) continue;
        } else {
          // 1998-01-05: introduced for SR_PREDICT_MATID; or should we use clw_edge? double check.
          // 2004-03-01: removed to allow simplification of planck400k to 2 triangles with 4 vertices tagged global.
          // 2004-07-13: reintroduced because otherwise ctfparam can crash.
          if (1 && mesh.is_boundary(mesh.ccw_edge(f1, e))) continue;
        }
      } else {
        if (mesh.is_boundary(v1) && ii != 2) continue;
        if (mesh.is_boundary(v2) && ii != 0) continue;
      }
    }
    if (keepglobalv && ii != 2 && v_global(v1)) {
      if (0) Warning("Keeping global vertex");
      continue;
    }
    if (keepglobalv && ii != 0 && v_global(v2)) {
      if (0) Warning("Keeping global vertex");
      continue;
    }
    if (invertexorder) {
      if (0) {
      } else if (mesh.vertex_id(v1) == mesh.num_vertices()) {
        if (ii != 0) continue;
      } else if (mesh.vertex_id(v2) == mesh.num_vertices()) {
        if (ii != 2) continue;
      } else {
        assertnever("");
      }
    }
    if (!edge_sharp(e)) {
      if (v1nse >= 1 && v2nse >= 1) {
        assertx(!strict_sharp);
        // Try all 3 ii's but penalize later.
      } else if (v1nse >= 1) {
        if (ii < 2 && !minii1) continue;
      } else if (v2nse >= 1) {
        if (ii > 0 && !minii1) continue;
      } else if (minqem) {
        // Do consider all 3 ii's and pick the best one.
      } else {
        if (ii != 1 && !miniiall && !nominii1 && !minii2) continue;
      }
    } else {
      if (v1nse >= 3 && v2nse >= 3) {
        assertx(!strict_sharp);
        // Try all 3 ii's but penalize later.
      } else if (v1nse >= 3) {
        if (ii < 2 && !minii1) continue;
      } else if (v2nse >= 3) {
        if (ii > 0 && !minii1) continue;
      } else {
        if (0 && !mesh.is_boundary(e) && ii != 1 && !miniiall && !nominii1 && !minii2) continue;
        // Try all 3 ii's in order to preserve discontinuity curve corners (not just boundary curve corners).
      }
    }
    if (strict_sharp >= 2) {  // Chart-compliant.
      // The new vertex must be one of the two edge vertices; use -nominii1, -minii2, or -vsgeom (which sets -minii2).
      assertx(ii != 1);  // 0 or 2.
      Vertex tv1 = v1, tv2 = v2;
      if (ii == 0) std::swap(tv1, tv2);
      // Here, tv1 is kept and tv2 is lost.
      const bool ok = [&] {
        if (min_chart_bnd_vertices && !can_remove_chart_boundary_vertex(tv2)) return false;  // From lambda.
        for (Face f : mesh.faces(e)) {
          Vertex vv = mesh.opp_vertex(e, f);  // Either side_vertex1 or side_vertex2.
          Face fc = mesh.opp_face(f, mesh.edge(tv2, vv));
          // If (v2, vv) is boundary, ecol should be disallowed.
          if (!fc) return false;  // From lambda.
          assertx(f_matid(fc) == f_matid(f));
          Vertex vvv = mesh.opp_vertex(mesh.edge(tv2, vv), fc);
          // Note: Face fc is (tv2, vv, vvv).
          const Vec3<Face> fnei = V(mesh.opp_face(fc, mesh.edge(tv2, vvv)), mesh.opp_face(fc, mesh.edge(vv, vvv)),
                                    mesh.opp_face(f, mesh.edge(tv1, vv)));
          if (!strict_mat_neighbors(fc, fnei)) return false;  // From lambda.
        }
        // Gather materials adjacent to v1.
        Set<int> v1mats;
        for (Face f : mesh.faces(tv1)) v1mats.add(f_matid(f));
        // Check whether any other vertex around v1 is on the same boundary as v1.
        for (Vertex v : mesh.vertices(tv2)) {
          if (v == tv1 || v == mesh.side_vertex1(e) || v == mesh.side_vertex2(e)) continue;
          Edge ee = mesh.edge(tv2, v);
          const int imat = f_matid(mesh.face1(ee));
          if (mesh.face2(ee) && f_matid(mesh.face2(ee)) == imat) {
            for (Face f : mesh.faces(v))
              if (f_matid(f) != imat && v1mats.contains(f_matid(f))) return false;  // From lambda.
          }
        }
        return true;  // From lambda.
      }();
      if (!ok) continue;
    }
    if (keepuvcorners) {
      if (is_uv_corner(mesh.corner(v1, f1)) && ii != 2) continue;
      if (is_uv_corner(mesh.corner(v2, f1)) && ii != 0) continue;
    }
    if (sphericalparam) {
      assertx(minii2);
      // See if new faces are all valid on sphere.
      const bool ok = [&] {
        Vertex tv1 = ii == 2 ? v1 : v2;
        for_int(i, nn.va.num() - 1) {
          if (spherical_triangle_is_flipped(v_sph(nn.va[i]), v_sph(nn.va[i + 1]), v_sph(tv1))) return false;
        }
        return true;
      }();
      if (!ok) continue;
    }
    Point newp = interp(mesh.point(v1), mesh.point(v2), ii * .5f);
    Array<WedgeInfo> ar_wi;  // Indexed by nn.ar_nwid.
    update_initial_wi(e, nn, ii, ar_wi);
    if (hull) {
      if (!compute_hull_point(e, nn, newp)) continue;
      // Estimate ii from v1, v2, newp.
      if (!strict_ii) ii = estimate_ii(v1, v2, newp);
      SSTATV2(Sestii, ii);
      update_initial_wi(e, nn, ii, ar_wi);
      if (attrib_project) perform_attrib_project(e, newp, ar_wi);
    }
    float dihpenalty = 0.f;
    if ((!terrain && fakeii < 3) || hull) {
      dihpenalty = dihedral_penalty(dih, nn, newp);
      if (dihpenalty == BIGFLOAT) continue;
    }
    if (poszfacenormal) {
      const bool ok = [&] {
        for_int(i, nn.va.num() - 1) {
          const Vec3<Point> triangle{mesh.point(nn.va[i]), mesh.point(nn.va[i + 1]), newp};
          if (get_normal_dir(triangle)[2] < 0.f) return false;
        }
        return true;
      }();
      if (!ok) continue;
    }
    float dir_error = 0.f;
    double rssa;
    if (minvolume) {
      rssa = compute_volume_after(nn, newp);
      if (hull && innerhull) rssa = -rssa;
    } else if (minarea) {
      rssa = compute_area_after(nn, newp);
      // Truncate this to ignore increases in area.
      // if (rssa < rssf) rssa = rssf;
    } else if (minedgelength) {
      rssa = mesh.length2(e);
    } else if (minvdist) {
      Warning("minvdist was found to be a bad idea");
      Face cf;
      Bary bary;
      Point clp;
      project_vnew_nn(e, newp, cf, bary, clp);
      rssa = dist2(newp, clp);
    } else if (terrain) {
      assertw(!gcolc && !gnorc && !spring);
      rssa = evaluate_terrain_resid(nn, newp);
      if (rssa == k_bad_cost) continue;
      dir_error = float(my_sqrt(rssa));
      if (mresid && dir_error > mresid) continue;
    } else if (minqem) {
      LinearFunc lfvol(Vector(0.f, 0.f, 0.f), Point(0.f, 0.f, 0.f));
      bool lfvol_ok = true;
      if (fakeii == 3 && qemvolume) {
        for (Vertex v : mesh.vertices(e)) {
          for (Face f : mesh.faces(v)) {
            if (v == v2 && (f == f1 || f == f2)) continue;
            const Vec3<Point> triangle = mesh.triangle_points(f);
            const Vector vc = get_normal_dir(triangle);
            const LinearFunc lf1(vc, triangle[0]);
            lfvol.add(lf1);
          }
        }
        {
          const float sum2 = mag2(lfvol.v);
          // The squared magnitude of area-weighted (i.e., unnormalized) normals is O(scale^4), so the constant is
          // the fourth root of the original relative threshold 1e-12.
          // (It was previously `square(gdiam * 1e-6f)`, which is incorrectly O(scale^2)).
          if (sum2 < square(square(gdiam * 1e-3f))) {
            lfvol_ok = false;
          } else {
            const float fac = 1.f / sqrt(sum2);
            lfvol.v *= fac;
            lfvol.offset *= fac;
          }
          SSTATV2(Slfvol_ok, lfvol_ok);
        }
      }
      const int nw = ar_wi.num();
      Matrix<float> minp(nw, k_qemsmax);
      for_int(i, nw) create_qem_vector(newp, ar_wi[i], minp[i]);
      if (fakeii == 3) {
        // If colfac && !fit_colors, or if norfac && !fit_normals, should compute minimum subject to those constraints.
        Vec<float, k_qemsmax + 1> constr;
        fill(constr, 0.f);
        constr.head<3>() = lfvol.v;
        constr[qems] = lfvol.offset;
        const bool use_constr = qemvolume && lfvol_ok;
        nn.ar_wq[0]->ar_compute_minp_regularized(nn.ar_wq, minp, use_constr ? constr.data() : nullptr);
        {
          WedgeInfo dummy_wi;
          extract_qem_vector(minp[0].data(), newp, dummy_wi);
          dihpenalty = dihedral_penalty(dih, nn, newp);
          if (dihpenalty == BIGFLOAT) continue;
          if (!strict_ii) ii = estimate_ii(v1, v2, newp);
          SSTATV2(Sestii, ii);
          update_initial_wi(e, nn, ii, ar_wi);
          if (attrib_project) perform_attrib_project(e, newp, ar_wi);
        }
        if (g_fit_colors || g_fit_normals) {
          for_int(i, nw) {
            Point dummy_p;
            WedgeInfo wi;
            extract_qem_vector(minp[i].data(), dummy_p, wi);  // Just want wi.
            assertx(dummy_p == newp);
            if (g_fit_colors) {
              for_int(c, 3) {
                float v = wi.col[c];
                if (v < 0.f) {
                  SSTATV2(Snewcs, v);
                  v = 0.f;
                }
                if (v > 1.f) {
                  SSTATV2(Snewcl, v);
                  v = 1.f;
                }
                ar_wi[i].col[c] = v;
              }
            }
            if (g_fit_normals) {
              wi.nor.normalize();  // Will be checked later.
              ar_wi[i].nor = wi.nor;
            }
          }
        }
        for_int(i, nw) create_qem_vector(newp, ar_wi[i], minp[i]);
      }  // End of "if (fakeii == 3)".
      {
        double v = 0.;
        for_int(i, nw) v += nn.ar_wq[i]->evaluate(minp[i].data());
        rssa = max(v, 0.);
      }
    } else if (minaps) {
      assertx(ii == 0 || ii == 2);  // ii == 2 means that the new vertex equals mesh.vertex1(e).
      rssa = evaluate_aps(e, ii);
      if (rssa == -1.) continue;
    } else if (minrandom) {
      rssa = Random::G.unif();
    } else {
      double rssag = 0., rssac = 0., rssan = 0., rssapenalty = 0.;
      if (!edge_sharp(e) && v1nse >= 1 && v2nse >= 1) {
        rssapenalty += mesh.length2(e) * nn.ar_epts.num();
      } else if (edge_sharp(e) && v1nse >= 3 && v2nse >= 3) {
        rssapenalty += mesh.length2(e) * nn.ar_epts.num();
      }
      Param param;
      project_fpts(nn, newp, param);
      const bool optimize_geom = !no_fit_geom && !hull && !(keepglobalv && (v_global(v1) || v_global(v2)));
      if (optimize_geom) {
        rssag = fit_geom(nn, param, spring, newp);
        dihpenalty = dihedral_penalty(dih, nn, newp);
        if (dihpenalty == BIGFLOAT) continue;
        if (attrib_project) perform_attrib_project(e, newp, ar_wi);
        if (g_fit_colors) project_fpts(nn, newp, param);
      } else {
        rssag = evaluate_geom(nn, param, spring, newp);
      }
      if (maxerr) rssag = evaluate_maxerr(nn, param, newp);
      if (have_ccolors && g_fit_colors) {
        rssac = fit_color(nn, param, ar_wi);
      } else if (have_ccolors && gcolc) {
        Warning("Not tested");
        rssac = evaluate_color(nn, param, ar_wi);
      }
      if (have_cnormals && gnorc) rssan = evaluate_normal(nn, param, ar_wi);
      rssa = rssag + rssac + rssan + rssapenalty;
    }
    if (bspherefac) {
      const float new_radius = dist(newp, new_bsphere.point) + new_bsphere.radius;
      rssa += square(bspherefac * new_radius);
    }
    if (edgepathfac) {
      assertx(ii == 0 || ii == 2);
      // If ii == 0, vertex kept is v2.
      // If ii == 2, vertex kept is v1.
      for (Vertex vv : mesh.vertices(ii == 0 ? v1 : v2)) {
        if (vv == v1 || vv == v2 || vv == vo1 || vv == vo2) continue;
        // Loop over vertices vv adjacent to v1|v2.
        const float area = sqrt(area2(mesh.point(v1), mesh.point(v2), mesh.point(vv)));
        rssa += edgepathfac * area;
      }
    }
    if (trishapefac) {
      for_int(i, nn.va.num() - 1) {
        const Point& p0 = mesh.point(nn.va[i]);
        const Point& p1 = mesh.point(nn.va[i + 1]);
        const Point& p2 = newp;
        rssa += trishapefac * trishape_quality(p0, p1, p2) * square(gdiam);
      }
    }
    if (trishapeafac) {
      for_int(i, nn.va.num() - 1) {
        const Point& p0 = mesh.point(nn.va[i]);
        const Point& p1 = mesh.point(nn.va[i + 1]);
        const Point& p2 = newp;
        const float triarea = sqrt(area2(p0, p1, p2));
        rssa += trishapeafac * trishape_quality(p0, p1, p2) * triarea;
      }
    }
    if (bndfac) {
      assertx(!rssf);
      if (mesh.is_boundary(e)) {
        rssa /= bndfac;
        if (dihpenalty) {
          rssa *= sqrt(bndfac);
          dihpenalty = 0.f;
        }
      } else {
        if (maxvalence && ((vo1 && mesh.degree(vo1) > maxvalence / 2) || (vo2 && mesh.degree(vo2) > maxvalence / 2)))
          rssa /= bndfac;
      }
    }
    rssa *= gcostnorm;  // Make the cost dimensionless; the dihedral penalty below is already scale-invariant.
    assertx(rssa < k_bad_dih * .1f);
    rssa += dihpenalty;
    assertx(std::isfinite(float(rssa)));
    if (ranges::any_of(ar_wi, [&](const WedgeInfo& wi) { return is_zero(wi.nor); })) {
      // Besides an exactly zero average, this includes the midpoint of nearly opposite normals zeroed in interp_wi().
      if (0) Warning("Edge collapse would introduce zero normal");
      continue;
    }
    if (rssa < min_rssa) {
      min_rssa = rssa;
      min_ii = ii;
      min_p = newp;
      min_ar_wi = ar_wi;
      min_dir_error = dir_error;
    }
  }
  if (prior) {
    min_rssa = prior->config.rssa;
    min_ii = prior->min_ii;
    min_p = prior->config.p;
    min_ar_wi = prior->config.ar_wi;
    min_dir_error = prior->config.dir_error;
  }
  if (min_ii < 0) return {R_dih};  // No dihedrally admissible configuration.
  const float raw_cost = float(min_rssa - rssf);
  ecol_result.cost = raw_cost + offset_cost;
  if (raw_cost < 0.f) SSTATV2(Snegcost, raw_cost);
  const float smallcost = 1e-20f;  // Dimensionless, like the cost itself.
  if (ecol_result.cost < smallcost) ecol_result.cost = smallcost;
  if (invertexorder == 2) {
    // Of the legal edge collapses, select the one whose opposite vertex has smallest id.
    Vertex vo = mesh.opp_vertex(mesh.id_vertex(mesh.num_vertices()), e);
    const int voi = mesh.vertex_id(vo);
    ecol_result.cost = float(voi);
  }
  ecol_result.min_ii = min_ii;  // May change below due to bswap.
  ecol_result.result = R_success;
  if (!commit) {
    ecol_result.config = {min_rssa, min_p, std::move(min_ar_wi), min_dir_error, false};
    return ecol_result;
  }

  // ALL SYSTEMS GO.
  if (verb >= 3) SHOW("ecol:", rssf, min_rssa, raw_cost);
  if (wfile_prog) g_necols++;
  const int new_desn = v_desn(v1) + v_desn(v2);
  const int new_desh = max(v_desh(v1), v_desh(v2)) + 1;
  if (desdfac || desnfac) {
    SSTATV2(Sdesn, new_desn);
    SSTATV2(Sdesh, new_desh);
    SSTATV2(Sdesd, abs(v_desn(v1) - v_desn(v2)));
  }
  if (!strict_sharp) {
    if (!edge_sharp(e)) {
      if (v1nse >= 1 && v2nse >= 1)
        if (verb >= 2) Warning("Edge collapse offends sharp edges (a)");
    } else {
      if (v1nse >= 3 && v2nse >= 3)
        if (verb >= 2) Warning("Edge collapse offends sharp edges (b)");
      for (Face f : mesh.faces(e)) {
        Vertex vs = mesh.opp_vertex(e, f);
        if (edge_sharp(mesh.edge(v1, vs)) && edge_sharp(mesh.edge(v2, vs)))
          if (verb >= 2) Warning("Edge collapse offends sharp edges (c)");
      }
      if ((v1nse == 1 && v2nse != 2) || (v2nse == 1 && v1nse != 2))
        if (verb >= 2) Warning("Edge collapse causes dart to vanish");
    }
  }
  // Consider swapping the orientation of the edge.
  const bool bswap = prior ? prior->config.bswap : desire_edge_orientation_swap(e, min_ii);
  Vertex vs = !bswap ? v1 : v2;
  Vertex vt = !bswap ? v2 : v1;
  Vertex vl = !bswap ? vo1 : vo2;
  Vertex vr = !bswap ? vo2 : vo1;
  Face fl = !bswap ? f1 : f2;
  Face fr = !bswap ? f2 : f1;
  SSTATV2(Sminii0, min_ii);
  if (bswap) min_ii = 2 - min_ii;
  if (minii2) assertx(min_ii == 2);
  SSTATV2(Sminii1, min_ii);
  ecol_result.min_ii = min_ii;
  ecol_result.vs = vs;
  CArrayView<int> ar_rwid = !bswap ? nn.ar_rwid_v1 : nn.ar_rwid_v2;
  // v1 = v2 = nullptr; vo1 = vo2 = nullptr; f1 = f2 = nullptr;  // Variables are now undefined.
  if (!minqem) {
    for (eptinfo* pept : nn.ar_epts) point_change_edge(pept, nullptr);
    for (eptinfo* pept : nn.ar_eptretire) {
      point_change_edge(pept, nullptr);
      pept->dist2 = 0.f;
    }
    for (Vertex v : mesh.vertices(e))
      for (Edge ee : mesh.edges(v)) assertx(e_setpts(ee).empty());
    for (fptinfo* pfpt : nn.ar_fpts) point_change_face(pfpt, nullptr);
    for (Face f : mesh.faces(e)) assertx(f_setpts(f).empty());
  }
  if (wfile_prog) {
    std::ostream& os = (*wfile_prog)();
    os << "# Beg REcol\n";
    // Adapted from write_mesh() and GMesh::write():
    string str;
    for_int(i, 2) {
      Face f = !i ? fl : fr;
      if (!f) {
        assertx(i == 1);
        continue;
      }
      Vertex vo = mesh.opp_vertex(e, f);
      Corner c = mesh.corner(vo, f);
      write_corner(os, vo, c, generate_corner_string(c, str));
    }
    for_int(i, 2) {
      Vertex v = !i ? vs : vt;
      write_mvertex(os, v, nullptr);
      write_corners(os, v, str);
    }
    for_int(i, 2) {
      Face f = !i ? fl : fr;
      if (!f) {
        assertx(i == 1);
        continue;
      }
      create_face_string(f);
      os << "Face " << mesh.face_id(f) << " ";
      for (Vertex v : mesh.vertices(f)) os << " " << mesh.vertex_id(v);
      const char* sinfo = mesh.get_string(f);
      if (sinfo) os << " {" << sinfo << "}";
      os << "\n";
      clear_face_string(f);
    }
    os << sform("REcol %d  %d %d  %d %d  %d %d  %d\n",  //
                mesh.vertex_id(vs), mesh.vertex_id(vs), mesh.vertex_id(vt), (vl ? mesh.vertex_id(vl) : 0),
                (vr ? mesh.vertex_id(vr) : 0), mesh.face_id(fl), (fr ? mesh.face_id(fr) : 0), min_ii);
  }
  if (minqem) {
    if (qemlocal) {
      if (qemcache) {
        // for (Face f : mesh.faces(e)) { delete f_qem_p(f); f_qem_p(f) = nullptr; }
        // Remaining affected faces are updated after edge collapse.
      }
    } else {
      for_int(i, ar_rwid.num()) {
        const int rwid = ar_rwid[i];
        assertx(rwid == (!bswap ? nn.ar_rwid_v1[i] : nn.ar_rwid_v2[i]));
        const int orwid = !bswap ? nn.ar_rwid_v2[i] : nn.ar_rwid_v1[i];
        if (orwid != rwid) gwq[orwid] = nullptr;
      }
      // Remaining affected gwq are updated after edge collapse.
    }
  }
  if (tvcfac) tvc_update_cache(e);
  // Record only the collapses written to the PM stream, which may start later (e.g., "-prog placeholder").
  if (original_indices != "" && wfile_prog) ar_vt_indices.push(mesh.vertex_id(vt));
  if (min_chart_bnd_vertices) {
    for (const int chart : charts_with_boundary_vertex(vt)) {
      assertx(chart_num_boundary_vertices[chart] > 0);
      chart_num_boundary_vertices[chart]--;
    }
  }
  // ***DO IT
  mesh.collapse_edge_vertex(e, vs);  // Here, vs is kept.
  mesh.set_point(vs, min_p);
  replace_wi(nn, min_ar_wi, ar_rwid);
  v_desn(vs) = new_desn;
  v_desh(vs) = new_desh;
  if (bspherefac) v_bsphere(vs) = new_bsphere;
  if (minqem) {
    if (qemlocal) {
      if (qemcache)
        for (Face f : mesh.faces(vs)) get_face_qem(f, f_qem(f));
    } else {
      for_int(i, ar_rwid.num()) gwq[ar_rwid[i]]->copy(*nn.ar_wq[i]);
    }
  }
  // Sanity checks.
  if (k_debug) {
    if (minaps) check_ccw(vs);
    {
      for_int(i, nn.ar_corners.num()) {
        Corner c = nn.ar_corners[i][2];
        assertx(mesh.corner_vertex(c) == vs);
        mesh.valid(c);
        assertx(nn.ar_corners[i][0] == mesh.ccw_face_corner(c));
        assertx(nn.ar_corners[i][1] == mesh.clw_face_corner(c));
        assertx(mesh.corner_vertex(nn.ar_corners[i][0]) == nn.va[i]);
        assertx(mesh.corner_vertex(nn.ar_corners[i][1]) == nn.va[i + 1]);
      }
      assertx(nn.ar_corners.num() == mesh.degree(vs) - mesh.is_boundary(vs));
    }
    {
      Set<Vertex> setv;
      const bool closed = nn.va[0] == nn.va.last();
      for_int(i, nn.va.num() - closed) {
        Vertex v = nn.va[i];
        assertx(setv.add(v));
        assertx(mesh.query_edge(vs, v));
      }
      assertx(nn.va.num() - closed == mesh.degree(vs));
    }
    if (!minqem) {  // 2025-09-26 Disabled otherwise due to "if (minqem) return true;" shortcut in gather_nn().
      const bool closed = nn.va[0] == nn.va.last();
      for_int(i, nn.va.num() - closed) {
        const bool found = contains(nn.ar_vdisc, i);
        Edge ee = mesh.edge(vs, nn.va[i]);
        assertx(found == edge_sharp(ee));
      }
    }
  }
  float uni_error, dir_error;
  if (terrain) {
    uni_error = 0.f;
    dir_error = min_dir_error;
  } else {
    reproject_locally(nn, uni_error, dir_error);
  }
  if (wfile_prog) {
    std::ostream& os = (*wfile_prog)();
    // Faces are gone.
    string str;
    write_mvertex(os, vs, mesh.get_string(vs));
    write_corners(os, vs, str);
    os << sform("# Residuals %g %g\n", uni_error, dir_error);
    os << sform("# End REcol\n");
    assertx(os);
  }
  if (k_debug) {
    for (fptinfo* pfpt : nn.ar_fpts) mesh.valid(assertx(pfpt->cmf));
    for (eptinfo* pept : nn.ar_epts) {
      if (!pept->cme) continue;
      mesh.valid(assertx(pept->cme));
    }
  }
  if (strict_sharp >= 2) {
    // Check that there are no degenerate faces.
    // A face is degenerate if it has all 3 vertices on chart boundary, or equivalently that two of its neighbors
    // have the same matid but that matid is different from its current matid.
    for (Face f : mesh.faces(vs)) {
      Vec3<Face> fn;
      int i = 0;
      if (0) {
        for (Face ff : mesh.faces(f)) fn[i++] = ff;
      } else {
        for (Vertex v : mesh.vertices(f)) fn[i++] = mesh.opp_face(v, f);  // Note that fn[i] can be nullptr.
      }
      // Can occur if at corner of terrain grid && !terrain.
      assertw(strict_mat_neighbors(f, fn));
    }
    for (Edge ee : mesh.edges(vs)) {
      const int imat = f_matid(mesh.face1(ee));
      if (!mesh.face2(ee) || f_matid(mesh.face2(ee)) != imat) continue;
      Vertex vv1 = mesh.vertex1(ee);
      Vertex vv2 = mesh.vertex2(ee);
      Set<int> v1mats;
      for (Face f : mesh.faces(vv1))
        if (f_matid(f) != imat) v1mats.add(f_matid(f));
      for (Face f : mesh.faces(vv2)) assertx(!v1mats.contains(f_matid(f)));
    }
  }
  return ecol_result;
}

float get_tvc_cost(Edge e, bool edir) {
  if (!edir) {
    if (!mesh.is_boundary(e) && mesh.is_boundary(mesh.vertex2(e))) return BIGFLOAT;  // Illegal in this direction.
  } else {
    if (mesh.is_boundary(e) || mesh.is_boundary(mesh.vertex1(e))) return BIGFLOAT;  // Illegal in this direction.
  }
  Array<CacheEntry> ar_ce = tvc_get_e_cacheentry(e, edir);
  int nincache = 0;
  // Simulate LRU cache (even though ideally it should be FIFO).
  // Final PM order:  {facel, facer, cached_vertices},
  // so access the face corners in reverse order, looking into cached_vertices, accounting for cache misses so far.
  for_int(ii, ar_ce.num()) {
    const CacheEntry& ce = ar_ce[ar_ce.num() - 1 - ii];
    const int wi = ce.wid, owi = ce.owid;
    int nfound = 0;
    for_int(j, tvc_cache.num() - (ii - nincache)) {
      const CacheEntry& ce2 = tvc_cache[j];
      if (!tvcowid)
        nfound += ce2.wid == wi;
      else
        nfound += ce2.owid == owi;
    }
    assertx(nfound <= 1);
    nincache += nfound;
  }
  SSTATV2(Snincache, nincache);
  if (tvc_maxcare) {
    // Heuristic: ignore the fact that more than maxcare are in cache.
    if (nincache >= tvc_maxcare) nincache = tvc_maxcare;
    SSTATV2(Snincache1, nincache);
  }
  assertx(nincache <= tvc_max_improvement);
  float cost;
  if (tvcpqa) {
    const float avg_cost = !pqecost.total_num() ? 0.f : float(pqecost.total_priority() / pqecost.total_num());
    cost = -nincache * avg_cost * tvcfac;
  } else {
    cost = -nincache * square(tvcfac);  // Costs are dimensionless, so this is already scale-invariant.
  }
  return cost;
}

#if defined(__clang__) && __clang_major__ >= 21
#pragma clang diagnostic pop
#endif

void get_tvc_cost_edir(Edge e, float& tvccost, bool& edir) {
  const float tvccost0 = get_tvc_cost(e, false);
  const float tvccost1 = get_tvc_cost(e, true);
  if (tvccost0 == tvccost1) {
    tvccost = tvccost0;
    edir = false;
    if (1) edir = ((mesh.vertex_id(mesh.vertex1(e)) + mesh.vertex_id(mesh.vertex2(e))) & 1) != 0;
  } else if (tvccost0 < tvccost1) {
    tvccost = tvccost0;
    edir = false;
  } else {
    tvccost = tvccost1;
    edir = true;
  }
}

// Status: edefault is the best edge in pqecost, with cost costdefault.
// See if there are any better candidate edges when taking into account tvc_cache.
// If there is a better candidate, return it as edefault.
void consider_tvc(Edge& edefault, float costdefault) {
  Edge ebest = nullptr;
  float costbest = costdefault;
  Set<Edge> sete;
  for (const CacheEntry& ce : tvc_cache) {
    const int wid = ce.wid, owid = ce.owid;
    assertx((wid < 0) == (owid < 0));
    if (wid < 0) continue;
    Vertex v = ce.v;
    assertx(mesh.valid(v), true);
    for (Corner c : mesh.corners(v)) {
      if ((!tvcowid && c_wedge_id(c) == wid) || (tvcowid && c_tvc_owid(c) == owid)) {
        Face f = mesh.corner_face(c);
        for (Edge e : mesh.edges(f)) sete.add(e);
      }
    }
  }
  SSTATV2(Stvcsete, sete.num());
  for (Edge e : sete) {
    const float cost = pqecost.retrieve(e);  // Note that cost could equal k_bad_cost.
    ASSERTX(cost >= 0.f);
    const float max_improvement =
        (tvc_max_improvement *
         (tvcpqa ? (!pqecost.total_num() ? 0.f : float(pqecost.total_priority() / pqecost.total_num()))
                 : square(tvcfac)));
    if (cost - max_improvement > costbest) continue;
    float tvc_cost;
    bool edir;
    get_tvc_cost_edir(e, tvc_cost, edir);
    const float adjusted_cost = cost + tvc_cost;
    if (adjusted_cost > costbest) continue;
    assertx(affectpq >= 3);
    costbest = adjusted_cost;
    ebest = e;
  }
  if (!ebest || ebest == edefault) return;
  edefault = ebest;
  costdefault = pqecost.retrieve(edefault);
  assertx(costdefault >= 0.f && costdefault != k_bad_cost);
}

float fractional_progress(int orig_nfaces, int orig_nvertices) {
  if (nfaces) return (orig_nfaces - float(mesh.num_faces())) / max(1.f, orig_nfaces - float(nfaces));
  return (orig_nvertices - float(mesh.num_vertices())) / max(1.f, orig_nvertices - float(nvertices));
}

// Simplify the mesh until it has <= nfaces or <= nvertices.  Returns the number of sweeps.
int parallel_optimize() {
  HH_STIMER("_parallel_opt");
  const int orig_nfaces = mesh.num_faces(), orig_nvertices = mesh.num_vertices();
  ConsoleProgress cprogress;
  int num_sweeps = 0;
  struct EdgeCost {
    Edge e;
    float cost{0.f};
    int min_ii{-1};
    Vec2<int> vids{0, 0};  // Vertex ids of the edge, which stay valid even after a collapse destroys the edge.
  };
  // Ties (e.g., in planar regions) are broken by vertex ids, so that the result is well defined.
  const auto by_increasing_cost = [&](const EdgeCost& ec1, const EdgeCost& ec2) {
    if (ec1.cost != ec2.cost) return ec1.cost < ec2.cost;
    const auto [v1a, v1b] = std::minmax(ec1.vids[0], ec1.vids[1]);
    const auto [v2a, v2b] = std::minmax(ec2.vids[0], ec2.vids[1]);
    return v1a != v2a ? v1a < v2a : v1b < v2b;
  };
  Array<EdgeCost> ar_edgecost;
  // A collapse changes the cost of every edge incident to a vertex adjacent to v1 or v2 (and destroys some of
  // these edges), so it marks those vertices, and an edge with a marked vertex is skipped for the rest of the
  // sweep.  An edge without a marked vertex keeps its cost in the next sweep, unless the cost depends on something
  // else: on the boundary-vertex counts of the charts (min_chart_bnd_vertices), or on the degrees of vo1 and vo2
  // (bndfac).
  int max_vid = 0;
  for (Vertex v : mesh.vertices()) max_vid = max(max_vid, mesh.vertex_id(v));
  Array<bool> vertex_changed(max_vid + 1, true);  // Initially, all costs must be evaluated.
  const auto is_changed = [&](const Vec2<int>& vids) { return vertex_changed[vids[0]] || vertex_changed[vids[1]]; };
  const bool can_reuse_costs = !min_chart_bnd_vertices && !bndfac;
  // With strict_sharp 2, the legality also depends on the materials around the neighbors of v1 and v2, so an edge
  // can become legal when neither v1 nor v2 is marked.  (This is a precaution; no tested result depends on it.)
  const bool can_reuse_illegal = strict_sharp < 2;
  for (;;) {
    if (verb == 1) cprogress.update(fractional_progress(orig_nfaces, orig_nvertices));
    if (mesh.num_faces() <= nfaces || mesh.num_vertices() <= nvertices) break;
    num_sweeps++;

    if (!can_reuse_costs) fill(vertex_changed, true);
    // Remove the edges with a marked vertex, because a collapse may have destroyed them.
    ar_edgecost.resize(ar_edgecost.num() - int(ranges::remove_if(ar_edgecost, is_changed, &EdgeCost::vids).size()));
    // Place first the edges whose costs are reused, then those to evaluate: the illegal ones if they cannot be
    // reused, and the current edges with a marked vertex.
    const auto can_reuse = [&](const EdgeCost& ec) { return can_reuse_illegal || ec.cost != k_bad_cost; };
    const int num_reused = ar_edgecost.num() - int(ranges::partition(ar_edgecost, can_reuse).size());
    for (Edge e : mesh.edges()) {
      const Vec2<int> vids(mesh.vertex_id(mesh.vertex1(e)), mesh.vertex_id(mesh.vertex2(e)));
      if (is_changed(vids)) ar_edgecost.push(EdgeCost{e, 0.f, -1, vids});
    }

    {
      HH_STIMER("__opt_cost");
      parallel_for(ar_edgecost.slice(num_reused), [&](EdgeCost& edge_cost) {
        const EcolResult ecol_result = try_ecol(edge_cost.e, false);
        edge_cost.cost = ecol_result.cost;
        edge_cost.min_ii = ecol_result.min_ii;
      });
    }
    // We prepare a sorted prefix of num_prefix edges with lowest costs to be considered by the commit loop below.
    // The remaining edges are sorted only if the loop fails to collapse an edge in this prefix.
    // The value num_prefix is typically a fraction of the number of edges.  If we have a target mesh complexity,
    // the value is capped to the number of edge collapses still needed to reach that target, so that the last
    // sweeps become shorter and we behave more like a (high-quality) greedy sequential algorithm.
    const float k_fraction_edges = 0.15f;
    const int num_needed = min((mesh.num_faces() - nfaces + 1) / 2, mesh.num_vertices() - nvertices);
    const int num_prefix = min({int(k_fraction_edges * ar_edgecost.num()), num_needed, ar_edgecost.num() - 1}) + 1;
    {
      HH_STIMER("__opt_sort");
      ranges::nth_element(ar_edgecost, ar_edgecost.begin() + num_prefix, by_increasing_cost);
      ranges::sort(ar_edgecost.slice(0, num_prefix), by_increasing_cost);
    }

    // Evaluate again the edges of the prefix, now retaining their best configurations (and edge orientations), so
    // that the serial commits need not repeat them.  The prefix is evaluated in chunks, each just before it is
    // reached, to skip the edges that have changed by then.
    constexpr int k_chunk_size = 1 << 12;
    Array<EcolResult> chunk_results;
    int chunk_start = 0;
    const auto evaluate_chunk = [&](int start) {
      HH_STIMER("__opt_prefix");
      chunk_start = start;
      chunk_results.init(min(k_chunk_size, num_prefix - start));
      parallel_for(range(chunk_results.num()), [&](int k) {
        const auto& [e, cost, min_ii, vids] = ar_edgecost[start + k];
        if (cost == k_bad_cost || is_changed(vids)) return;
        EcolResult& result = chunk_results[k];
        result = try_ecol(e, false);
        result.config.bswap = desire_edge_orientation_swap(e, result.min_ii);
      });
    };

    HH_STIMER("__opt_ecols");
    const bool vs_never_changes = minqem && minii2 && no_fit_geom;
    int num_edges_considered = 0, num_edges_collapsed = 0;
    fill(vertex_changed, false);
    // All the edges skipped so far are cheaper than the current one.  If a small fraction of the edges are skipped
    // and cheaper by orders of magnitude (as in a planar region, where the costs are nearly zero), end the sweep,
    // so that the next sweep first collapses what remains of these edges.
    const float k_fraction_skipped = 0.001f;
    const float k_max_cost_ratio = 1000.f;  // (The costs are compared without their offset.)
    const int skip_index = int(k_fraction_skipped * ar_edgecost.num());
    int num_skipped = 0;
    float max_cost = BIGFLOAT;
    for_int(index, ar_edgecost.num()) {
      if (num_edges_collapsed > 0 && index >= num_prefix) break;
      if (index == num_prefix) ranges::sort(ar_edgecost.slice(num_prefix), by_increasing_cost);
      const auto& [e, cost, min_ii, vids] = ar_edgecost[index];
      if (cost == k_bad_cost) break;
      if (mesh.num_faces() <= nfaces || mesh.num_vertices() <= nvertices) break;
      num_edges_considered++;
      if (num_edges_collapsed > 0 && cost > max_cost) break;
      // The edge may since have been destroyed by a collapse, so we must not access it.
      if (is_changed(vids)) {
        if (num_skipped++ == skip_index)
          max_cost = offset_cost + max(k_max_cost_ratio * (cost - offset_cost), offset_cost);
        continue;
      }
      if (k_debug) mesh.valid(e);
      if (index < num_prefix && index >= chunk_start + chunk_results.num()) evaluate_chunk(index);
      const EcolResult* prior = index < num_prefix ? &chunk_results[index - chunk_start] : nullptr;
      if (prior && prior->cost != cost) {
        // The cost depends on something outside the marked vertices (see above); the next sweep reevaluates it.
        assertx(!can_reuse_costs || !can_reuse_illegal);
        ar_edgecost[index].cost = k_bad_cost;
        continue;
      }
      const bool bswap = prior ? prior->config.bswap : desire_edge_orientation_swap(e, min_ii);
      Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
      Vertex vs = !bswap ? v1 : v2;
      // The chart boundary-vertex counts may have changed since the evaluation, due to other collapses in the charts.
      if (min_chart_bnd_vertices && !can_remove_chart_boundary_vertex(!bswap ? v2 : v1)) continue;
      // COMMIT.
      num_edges_collapsed++;
      for (Vertex v : V(v1, v2)) {
        if (vs_never_changes && v == vs) continue;
        for (Vertex vv : mesh.vertices(v)) vertex_changed[mesh.vertex_id(vv)] = true;
      }
      const EcolResult ecol_result = try_ecol(e, true, prior);
      // Note: Edge e is now undefined.
      assertx(ecol_result.result == R_success);
      assertw(ecol_result.vs == vs);
      assertw(ecol_result.cost == cost);  // Exact only without -ffast-math; see also -funsafe-math-optimizations.
      // assertw(abs(ecol_result.cost - cost) <= 1e-4f * cost);  // Else: relative, since cost scales as length^2.
    }
    if (verb >= 2)
      showdf("Sweep: %8d edges, %8d considered, %8d collapsed\n",  //
             ar_edgecost.num(), num_edges_considered, num_edges_collapsed);
    if (num_edges_collapsed == 0) break;
  }
  nfaces = 0, nvertices = 0;  // Default for next '-simplify'.
  return num_sweeps;
}

// Simplify the mesh until it has <= nfaces or <= nvertices.  Returns the number of sweeps, or 0 if sequential.
int optimize() {
  if (minii2 && minqem) assertx(no_fit_geom);
  if (min_chart_bnd_vertices) {
    assertx(strict_sharp >= 2);
    initialize_chart_num_boundary_vertices();
  }
  if (strict_sharp == 2) {
    for (Face f : mesh.faces()) {
      const Vec3<Face> fn = transformed(mesh.triangle_vertices(f), [&](Vertex v) { return mesh.opp_face(v, f); });
      // Note that some fn[i] can be nullptr.
      if (strict_mat_neighbors(f, fn)) continue;
      if (int(!fn[0]) + int(!fn[1]) + int(!fn[2]) >= 2) {
        // Can occur if at corner of terrain grid && !terrain.
        Warning("Valence 2 vertex on boundary will be degenerate");
      } else {
        assertnever("!strict_mat_neighbors prior to optimize()");
      }
    }
  }
  if (get_max_threads() > 1) {
    // With -minrandom, try_ecol() draws from the shared Random::G, which cannot be used concurrently.
    const bool can_use_parallelism = !invertexorder && !tvcfac && !minrandom;
    if (can_use_parallelism) {
      // It reevaluates all edges in each pass, so it ignores pqecost, and hence -affectpq and -rebuildpq.
      return parallel_optimize();
    }
  }
  ConsoleProgress cprogress;
  cprogress.update(0.f);
  if (pqecost.empty() && !invertexorder) {
    pqecost.reserve(mesh.num_edges());
    // showf("Entering %d edges into priority queue\n", mesh.num_edges());
    ConsoleProgress cprogress2;
    // Add some randomness to the way edges are selected.
    Array<Edge> ar(mesh.edges());
    shuffle(ar, Random::G);
    for (Edge e : ar) {
      if (verb >= 1) cprogress2.update(float(pqecost.num()) / mesh.num_edges());
      ASSERTX(!pqecost.contains(e));
      const EcolResult ecol_result = try_ecol(e, false);
      pqecost.enter_unsorted(e, ecol_result.cost);
      if (verb >= 3) showdf("adding edge with cost=%g\n", ecol_result.cost - offset_cost);
    }
    pqecost.heapify();
  }
  // showf("Begin simplification\n");
  const int orig_nfaces = mesh.num_faces(), orig_nvertices = mesh.num_vertices();
  int ntested = 0, nsuccess = 0, onf = mesh.num_faces(), neval = 0, nnotbest = 0;
  for (;;) {
    if (!invertexorder) assertx(pqecost.num() == mesh.num_edges());
    if (0 && ntested % 50 == 0 && pqecost.total_num()) {
      const double otot = pqecost.total_priority();
      const int ontot = pqecost.total_num();
      double tot = 0.;
      int ntot = 0;
      for (Edge e : mesh.edges()) {
        const float pri = pqecost.retrieve(e);
        assertx(pri >= 0.f);
        if (pri < k_bad_dih) {
          tot += pri;
          ntot++;
        }
      }
      SHOW(otot, ontot, tot, ntot);
      assertx(abs(tot / otot - 1.) < 1e-3);
    }
    if (verb >= 1) cprogress.update(fractional_progress(orig_nfaces, orig_nvertices));
    if (verb >= 4 && ntested % 1000 == 0) {
      showf("it %5d, pq%5d/%-5d nf=%d (%3d) eval=%-2d notbest=%-2d\n",  //
            ntested, pqecost.num(), mesh.num_edges(), mesh.num_faces(), mesh.num_faces() - onf, neval, nnotbest);
      onf = mesh.num_faces();
      neval = 0;
      nnotbest = 0;
    }
    if (mesh.num_faces() <= nfaces || mesh.num_vertices() <= nvertices) {
      cprogress.clear();
      showff("Stop. Number of faces reached.\n");
      break;
    }
    // Pull what we think is the best edge.
    if (invertexorder) {
      pqecost.clear();
      const int idtoremove = mesh.num_vertices();
      // If this fails, then we should have renumbered original mesh.
      Vertex vtoremove = assertx(mesh.id_retrieve_vertex(idtoremove));
      for (Edge e : mesh.edges(vtoremove)) {
        const EcolResult ecol_result = try_ecol(e, false);
        pqecost.enter(e, ecol_result.cost);
        neval++;
      }
    }
    const float expect_cost = pqecost.min_priority();
    if (expect_cost == k_bad_cost) {
      cprogress.clear();
      showff("Stop. No more good edge collapses.\n");
      {
        assertx(pqecost.total_num() == 0);
        assertw(abs(pqecost.total_priority()) < 1e-6);
      }
      break;
    }
    Edge e = pqecost.remove_min();
    mesh.valid(e);
    const float nexte_cost = pqecost.min_priority();
    const float a_factor = 1.0f;
    const float thresh_cost = expect_cost + (nexte_cost - expect_cost) * a_factor + 1e-20f;
    ntested++;
    {
      const auto [result, cost, unused_min_ii, unused_vs, unused_config] = try_ecol(e, false);
      if (verb >= 4)
        showdf("op, expect=%e got=%e thresh=%e %s\n",  //
               expect_cost, cost, thresh_cost,
               (result == R_success ? sform(" success (%.2f)", cost / thresh_cost).c_str() : ""));
      if (cost > thresh_cost || cost == k_bad_cost) {
        if (cost != k_bad_cost) {
          if (0) showf("** expect %e, got %e (next is %e)\n", expect_cost, cost, nexte_cost);
          SSTATV2(Snotbest, expect_cost - cost);
          nnotbest++;
        }
        if (invertexorder) assertnever("");
        pqecost.enter(e, cost);
        continue;
      }
      assertx(result == R_success);
      if (tvcfac) {
        pqecost.enter(e, cost);
        // Think things over in view of TVC; may modify e and cost!
        consider_tvc(e, cost);
        pqecost.remove(e);
      }
    }
    // READY TO COMMIT.
    if (!invertexorder) {
      for (Vertex v : mesh.vertices(e))
        for (Edge ee : mesh.edges(v))
          if (ee != e) assertx(pqecost.remove(ee) >= 0);
    }
    // COMMIT.
    Vertex v1 = mesh.vertex1(e), v2 = mesh.vertex2(e);
    const auto [result, unused_cost, unused_min_ii, vs, unused_config] = try_ecol(e, true);
    assertx(result == R_success);
    if (invertexorder) assertx(mesh.vertex_id(vs) <= mesh.num_vertices());
    // e = nullptr;  // Now undefined.
    nsuccess++;
    if (tvcfac) {
      Vertex vo = v1 == vs ? v2 : v1;
      for_int(i, tvc_cache.num()) {
        if (tvc_cache[i].v == vo) tvc_cache[i].v = vs;
        // The wedge tvc_cache[i].wid may no longer be present in mesh, but that's OK;
        //  it only slows things down a little bit in consider_tvc().
      }
    }
    // Enter replacement edges.
    Set<Edge> seterecompute;
    if (!invertexorder) {
      for (Edge ee : mesh.edges(vs)) {
        pqecost.enter(ee, k_bad_cost);
        seterecompute.enter(ee);
      }
      assertx(affectpq >= 2);  // affectpq == 1 no longer supported.
      for (Face f : mesh.faces(vs)) {
        Edge ee = mesh.opp_edge(vs, f);
        const float cost1 = pqecost.retrieve(ee);
        if ((affectpq >= 1 && cost1 == k_bad_cost) || affectpq >= 3) assertx(seterecompute.add(ee));
      }
      for (Vertex v : mesh.vertices(vs)) {
        for (Edge ee : mesh.edges(v)) {
          const float cost1 = pqecost.retrieve(ee);
          if ((affectpq >= 1 && cost1 == k_bad_cost) || affectpq >= 3) seterecompute.add(ee);
        }
      }
    }
    SSTATV2(Serecompute, seterecompute.num());
    for (Edge ee : seterecompute) {
      const EcolResult ecol_result = try_ecol(ee, false);
      pqecost.update(ee, ecol_result.cost);
      neval++;
    }
  }
  cprogress.clear();
  if (verb >= 2)
    showdf("it %5d, pq%5d/%-5d nf=%d (%3d) eval=%-2d notbest=%-2d\n",  //
           ntested, pqecost.num(), mesh.num_edges(), mesh.num_faces(), mesh.num_faces() - onf, neval, nnotbest);
  if (verb >= 2)
    showdf("Finished optimization.  |pq|=%d/%dtot  min=%g\n",  //
           pqecost.num(), mesh.num_edges(), (pqecost.empty() ? 0 : pqecost.min_priority()));
  if (verb >= 2)
    showdf("Operations successful: %d/%d  (%.1f%%)\n", nsuccess, ntested, float(nsuccess) / max(ntested, 1) * 100.f);
  if (tvcfac) showdf("Number of cache misses: %d\n", tvc_ncachemiss);
  nfaces = 0, nvertices = 0;  // Default for next '-simplify'.
  return 0;
}

// Simplify the mesh until it has <= nfaces or <= nvertices.
void do_simplify() {
  HH_TIMER("_simplify");
  perhaps_initialize();
  const bool prev_fit_colors = g_fit_colors, prev_fit_normals = g_fit_normals;
  resolve_fit_flags();  // A '-prog' may follow an earlier '-simplify'.
  // If the fitting changes, the edge costs queued by a preceding '-simplify' (in sequential optimize()) are stale.
  if (g_fit_colors != prev_fit_colors || g_fit_normals != prev_fit_normals) pqecost.clear();
  static bool pm_was_output = false;
  static bool pm_has_wad2 = false;
  if (wfile_prog && pm_was_output && has_wad2 != pm_has_wad2)
    assertnever("All the recorded collapses must agree on fitting colors or normals (wad2)");
  if (wfile_prog && !pm_was_output) {
    pm_was_output = true;
    pm_has_wad2 = has_wad2;
    if (has_wad2) showff("PM: has_wad2\n");  // Filterprog then encodes the wedge attributes of both vs and vt.
    int num_wedges;
    {
      Set<int> set_wid;
      for (Face f : mesh.faces())
        for (Corner c : mesh.corners(f)) set_wid.add(c_wedge_id(c));
      num_wedges = set_wid.num();
    }
    showdf("PM: nvertices=%d nwedges=%d nfaces=%d\n", mesh.num_vertices(), num_wedges, mesh.num_faces());
  }
  const int num_sweeps = optimize();
  showdf("Simplified mesh: nvertices=%d nfaces=%d%s\n", mesh.num_vertices(), mesh.num_faces(),
         num_sweeps ? sform(" (%d sweeps)", num_sweeps).c_str() : "");
  if (0) analyze_mesh("Simplified");
}

// Recompute the priority queue of edge costs,
//   E.g. for   -mresid 1e-6f -simp  -mresid 1e-4f -rebuildpq -prog x -simp
// The removed costs need not equal k_bad_cost, e.g. if the preceding '-simplify' stopped at '-nf'.
void do_rebuildpq() {
  if (pqecost.empty()) return;  // Note that it is not built if using parallel_optimize().
  assertx(pqecost.num() == mesh.num_edges());
  for (Edge e : mesh.edges()) assertx(pqecost.remove(e) >= 0.f);
  assertx(pqecost.empty());
}

void do_verb(Args& args) {
  verb = args.get_int();
  // if (verb < 2 && !Timer::show_times()) Timer::set_show_times(-1);
}

// Output the current mesh.
void do_outmesh(Args& args) {
  perhaps_initialize();
  WFile fi(args.get_filename());
  std::ostream& os = fi();
  write_mesh(os);
  assertx(os);
}

// Print the error residuals for the face point projections onto the mesh.
void do_fpclp(Args& args) {
  WFile fi(args.get_filename());
  WSA3dStream oa3d(fi());
  perhaps_initialize();
  A3dElem el;
  for (const fptinfo& fpt : fpts) {
    if (!assertw(fpt.cmf)) continue;
    const Vec3<Point> triangle = mesh.triangle_points(fpt.cmf);
    const Point clp = project_point_triangle(fpt.p, triangle).clp;
    el.init(A3dElem::EType::polyline);
    el.push(A3dVertex(fpt.p, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::red())));
    el.push(A3dVertex(clp, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::red())));
    oa3d.write_comment(sform("Face %d", mesh.face_id(fpt.cmf)));
    oa3d.write(el);
  }
  oa3d.flush();
}

// Print the error residuals for the edge point projections onto the mesh.
void do_epclp(Args& args) {
  WFile fi(args.get_filename());
  WSA3dStream oa3d(fi());
  perhaps_initialize();
  A3dElem el;
  for (const eptinfo& ept : epts) {
    if (!ept.cme) continue;
    const Point clp =
        project_point_segment(ept.p, mesh.point(mesh.vertex1(ept.cme)), mesh.point(mesh.vertex2(ept.cme))).clp;
    el.init(A3dElem::EType::polyline);
    el.push(A3dVertex(ept.p, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::green())));
    el.push(A3dVertex(clp, Vector(0.f, 0.f, 0.f), A3dVertexColor(Pixel::green())));
    oa3d.write_comment(
        sform("Edge %d %d", mesh.vertex_id(mesh.vertex1(ept.cme)), mesh.vertex_id(mesh.vertex2(ept.cme))));
    oa3d.write(el);
  }
  oa3d.flush();
}

void do_removesharp() {
  for (Edge e : mesh.edges()) {
    mesh.set_string(e, nullptr);
    mesh.flags(e) = 0;
  }
  for (Face f : mesh.faces())
    for (Corner c : mesh.corners(f)) mesh.set_string(c, nullptr);
}

void do_removeinfo() {
  for (Vertex v : mesh.vertices()) {
    mesh.set_string(v, nullptr);
    mesh.flags(v) = 0;
  }
  for (Face f : mesh.faces()) {
    mesh.set_string(f, nullptr);
    mesh.flags(f) = 0;
  }
  do_removesharp();
}

// Print the number of legal edge collapses (for testing, e.g. as a reference for MeshToPm).
void do_count_legal() {
  perhaps_initialize();
  int nlegal = 0;
  for (Edge e : mesh.edges())
    if (try_ecol(e, false).result == R_success) nlegal++;
  showf("legal edges: %d of %d\n", nlegal, mesh.num_edges());
}

// Write the cost of each edge collapse (for testing): the 0-based labels of its vertices, then the cost (BIGFLOAT
// if illegal).
void do_print_costs(Args& args) {
  perhaps_initialize();
  WFile fi(args.get_filename());
  string str;
  for (Edge e : mesh.edges()) {
    const int id1 = mesh.vertex_id(mesh.vertex1(e)), id2 = mesh.vertex_id(mesh.vertex2(e));
    const EcolResult r = try_ecol(e, false);
    fi() << csform(str, "%d %d %.9g\n", min(id1, id2) - 1, max(id1, id2) - 1,
                   r.result == R_success ? r.cost : BIGFLOAT);
  }
}

void write_original_indices() {
  const Array<int> base_mesh_indices{mesh.ordered_vertices() |
                                     views::transform([&](Vertex v) { return mesh.vertex_id(v); })};
  WFile fi(original_indices);
  fi() << sform("%d\n", base_mesh_indices.num() + ar_vt_indices.num());
  for (const int vi : concatenate(base_mesh_indices, reverse(ar_vt_indices))) fi() << sform("%d\n", vi - 1);
}

}  // namespace

int main(int argc, const char** argv) {
  // Suggested args:
  //  MeshSimplify mesh.m -numpts 40000 -nf 20000 -simp -prog mesh.prog -nf 500 -simp >mesh.base.m
  // where:
  //  40000 is the number of points to sample on the surface
  //  20000 is the maximum number of faces to keep in the PM representation
  //  500 is the number of faces of the base mesh in the PM representation.

  ParseArgs args(argc, argv);
  HH_ARGSC("A mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSP(numpts, "n : set number of random pts to sample");
  HH_ARGSP(nfaces, "n : number of faces desired");
  HH_ARGSP(nvertices, "n : number of vertices desired");
  HH_ARGSD(progressive, "file.prog : record reversible ecol/vsplit");
  HH_ARGSD(simplify, ": apply mesh simplification schedule");
  HH_ARGSC("", ":");
  HH_ARGSP(colfac, "f : weight of color (fraction of diam.)");
  HH_ARGSP(norfac, "f : weight of normals (fraction of diam.)");
  HH_ARGSP(desdfac, "f : weight on diff in height of descendants");
  HH_ARGSP(desnfac, "f : weight on sum of # descendants");
  HH_ARGSP(bspherefac, "f : weight on hier. bounding sphere radius");
  HH_ARGSP(edgepathfac, "f : weight on edge path error");
  HH_ARGSP(trishapepow, "f : exponent on aspect ratio");
  HH_ARGSP(trishapefac, "f : weight on tri aspect ratio");
  HH_ARGSP(trishapeafac, "f : weight on tri aspect ratio times area");
  HH_ARGSP(bndfac, "f : weight to encourage boundary simpl. (1e10)");
  HH_ARGSP(tvcfac, "f : weight on tvc coherence");
  HH_ARGSP(tvcpqa, "bool : tvcfac * pqecost_average_cost");
  HH_ARGSP(tvcowid, "bool : compare tvc wedges in original mesh");
  HH_ARGSD(tvcreinit, ": reinitialize owid and vertex cache");
  HH_ARGSF(dihallow, ": allow bad dihedral as last resort");
  HH_ARGSP(invertexorder, "i : remove vertices in rev. order, 2=fix edges");
  HH_ARGSC("", ":");
  HH_ARGSP(strict_sharp, "i : preserve topology of discont. curves");
  HH_ARGSP(min_chart_bnd_vertices, "n : with -strict 2, keep >= n bnd vertices per chart");
  HH_ARGSF(no_fit_geom, ": do not optimize over geometry");
  HH_ARGSP(fit_colors, "i : modify colors (-1: unless writing a PM)");
  HH_ARGSP(fit_normals, "i : modify normals (-1: unless writing a PM)");
  HH_ARGSF(nooutput, ": don't print final mesh on stdout");
  HH_ARGSC("", ":");
  HH_ARGSD(outmesh, "file.m : output current mesh to file");
  HH_ARGSD(fpclp, "file.pclp : print proj. onto mesh (lines)");
  HH_ARGSD(epclp, "file.eclp : print proj. onto mesh (lines)");
  HH_ARGSD(rebuildpq, ": reevaluate all edges (sequential simplify only)");
  HH_ARGSD(verb, "i : verbosity level (1=avg, 2=more, 3=lots)");
  HH_ARGSP(neptfac, "f : fac # samples on sharp edges (def 1or4)");
  HH_ARGSP(nbptfac, "f : factor on neptfac for boundary (-minqem)");
  HH_ARGSP(affectpq, "i : (2=avg, 3=all; sequential simplify only)");
  HH_ARGSD(vsgeom, ": for SR, '-minii2 -no_fit_geom'");
  HH_ARGSF(miniiall, ": search 3 new vertex pos");
  HH_ARGSF(minii1, ": force minii == 1 always");
  HH_ARGSF(nominii1, ": force minii != 1 always");
  HH_ARGSF(minii2, ": force minii == 2 in output always");
  HH_ARGSF(no_simp_bnd, ": do not involve boundary vertices");
  HH_ARGSF(keepuvcorners, ": do not simplify vertices at uv=(0, 0), (1, 0), ...");
  HH_ARGSP(keepglobalv, "bool : do not simplify vertices tagged global");
  HH_ARGSP(sphericalparam, "bool : keep valid spherical parameterization");
  HH_ARGSF(attrib_project, ": project vunified to update wedge attribs");
  HH_ARGSP(gspring, "spr : force spring setting (-1 adaptive)");
  HH_ARGSP(gmindih, "dihcos : set min acceptable dihedral angle");
  HH_ARGSF(rnor001, ": compute residuals wrt Vector(0.f, 0.f, 1.f)");
  HH_ARGSF(relerror, ": measure err'-err instead of err' (OLD)");
  HH_ARGSF(maxerr, ": use L^infty norm instead of L^2");
  HH_ARGSP(ter_grid, "file : use as terrain grid");
  HH_ARGSD(gridx, "int : size of grid (or look in ter_grid)");
  HH_ARGSD(gridy, "int : size of grid (or look in ter_grid)");
  HH_ARGSF(gridushorts, ": expect 'ushort' instead of 'float'");
  HH_ARGSP(gridzscale, "fac : scale grid height values");
  HH_ARGSF(terrain, ": measure max error wrt original grid");
  HH_ARGSF(jittervertices, ": jitter samples points off vertices");
  HH_ARGSP(innerhull, "bool : inner instead of outer hull");
  HH_ARGSF(hull, ": build progressive hull");
  HH_ARGSF(minvolume, ": minimize volume (no point samples)");
  HH_ARGSF(minarea, ": minimize area (no point samples)");
  HH_ARGSF(minedgelength, ": always pick shortest edge");
  HH_ARGSF(minvdist, ": minimize dist(vunified, previous_mesh)");
  HH_ARGSF(minqem, ": use quadric error metric");
  HH_ARGSF(minaps, ": use appearance-preserving simplification");
  HH_ARGSP(aps_bnd_fac, "factor : boost perceptual importance of boundary vertices");
  HH_ARGSF(minrandom, ": use random simplification");
  HH_ARGSP(qemgh98, "bool : use scalar QEM from G&H98 (vs. HH99)");
  HH_ARGSP(qemlocal, "bool : use memoryless QEM");
  HH_ARGSP(qemvolume, "bool : constrain to preserve vol (not with -vsgeom)");
  HH_ARGSP(qemweight, "bool : weight qem by area/length");
  HH_ARGSP(qemcache, "bool : cache Q on faces for qemlocal; faster but more mem.");
  HH_ARGSD(removesharp, ": delete attributes at edges and corners");
  HH_ARGSD(removeinfo, ": delete all attributes");
  HH_ARGSP(wedge_materials, "bool : material boundaries imply wedge bnds");
  HH_ARGSP(mresid, "maxresidual : then stop simplification");
  HH_ARGSP(maxvalence, "val : prevent ecols creating verts > valence");
  HH_ARGSF(poszfacenormal, ": prevent facenormal from having nor_z < 0");
  HH_ARGSP(original_indices, "file.txt : write the 0-based original vertex indices");
  HH_ARGSD(count_legal, ": print the number of legal edge collapses (<unlisted>)");
  HH_ARGSD(print_costs, "file : write the cost of each edge collapse (<unlisted>)");
  {
    Args targs{"1"};
    do_verb(targs);
  }
  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  GMeshInput input(fi());
  showff("%s", args.header().c_str());
  Timer timer("MeshSimplify", Timer::EMode::always);
  {
    HH_TIMER("_readmesh");
    input.read(mesh);
  }
  const int orig_nf = mesh.num_faces();
  args.parse();
  perhaps_initialize();
  wrap_up();
  timer.stop();
  showdf("Rate: %.0f faces/sec\n", (orig_nf - mesh.num_faces()) / max(timer.real(), 0.001));
  timer.start();
  timer.terminate();
  hh_clean_up();
  if (!nooutput) write_mesh(std::cout);
  if (original_indices != "") write_original_indices();
  wfile_prog.reset();
  gwinfo.clear();
  if (k_fast_exit) exit_immediately(0);  // Skip ~GMesh().
  return 0;
}
