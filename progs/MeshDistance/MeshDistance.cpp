// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/A3dStream.h"  // A3dColor
#include "libHh/Args.h"
#include "libHh/Bbox.h"
#include "libHh/BinarySearch.h"
#include "libHh/Facedistance.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/MathOp.h"
#include "libHh/MeshOp.h"  // Vnors
#include "libHh/MeshSearch.h"
#include "libHh/Parallel.h"
#include "libHh/Polygon.h"
#include "libHh/Pool.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Timer.h"
using namespace hh;

// (cd ~/git/mesh_processing/demos; FilterPM results/bunny.outer_hull.pm -nfaces 10000 -outmesh |
//  MeshDistance -mfile data/bunny.orig.m -mfile - -bothdir 1 -maxerror 1 -verb 2 -distance)
// #  B( 139260)  dL2=%0.0416      cL2=inf         nL2=0.08564
// # PSNR=67.6  nPSNR=27.4
// #  B( 139260)  dLi=%0.2659      cLi=inf         nLi=0.6792

namespace {

HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, A3dColor, c_color);
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, Vector, c_normal);
HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, Vector, v_normal);

int verbose = 1;
bool bothdir = true;
float nptfac = 1.f;
bool errmesh = false;
bool vertexpts = false;
bool unitcube0 = false;
bool unitdiag0 = true;
bool maxerror = false;
bool flat = false;  // For the subsequently named meshes, use face normals (as in flat shading) for the normal error.

Array<GMesh> meshes;  // Meshes to compare.
Frame xform;          // Space -> "small" unit cube around all meshes.
int numpts;
float g_side0;
float g_diag0;
float bbdiag;

struct MeshFile {
  string filename;
  bool flat;  // The value of `flat` when the mesh was named.
};
Array<MeshFile> mesh_files;  // The meshes named by -mfile, which are read by -distance.

void do_mfile(Args& args) {
  assertx(mesh_files.num() < 2);
  mesh_files.push({args.get_filename(), flat});
}

// Compute the vertex normals, and the colors and normals of the corners.
void compute_attributes(GMesh& mesh, bool use_flat) {
  parallel_for({.cycles_per_elem = 2000}, mesh.vertices(), [&](Vertex v) {
    const Vnors vnors(mesh, v);
    v_normal(v) = vnors.is_unique() ? vnors.unique_nor() : Vector(BIGFLOAT, BIGFLOAT, BIGFLOAT);
    for (Corner c : mesh.corners(v)) {
      {
        A3dColor& a = c_color(c);
        if (!mesh.parse_corner_key_vec(c, "rgb", a)) fill(a, BIGFLOAT);
      }
      {
        Vector& a = c_normal(c);
        Face f = mesh.corner_face(c);
        if (use_flat) {
          a = get_normal_dir(mesh.triangle_points(f));
          a.normalize();  // A degenerate face keeps a zero normal.
        } else {
          a = vnors.is_unique() ? vnors.unique_nor() : vnors.face_nor(f);
        }
      }
    }
  });
}

// Read the meshes named by -mfile, concurrently, and then compute their attributes (each in parallel).
void read_meshes() {
  HH_TIMER("_read_meshes");
  meshes.init(mesh_files.num());
  {
    const Pool::ThreadSafe pool_thread_safe;  // The meshes allocate their elements concurrently.
    parallel_for(range(meshes.num()), [&](const int i) { meshes[i].read(RFile(mesh_files[i].filename)()); });
  }
  for_int(i, meshes.num()) compute_attributes(meshes[i], mesh_files[i].flat);
}

struct PStats {
  Stat Sgd2;  // Geometric error.
  Stat Scd2;  // Color error.
  Stat Snd2;  // Normal error.
  void add(const PStats& pstats) {
    Sgd2.add(pstats.Sgd2);
    Scd2.add(pstats.Scd2);
    Snd2.add(pstats.Snd2);
  }
};

void project_point(GMesh& mesh_s, const Point& ps, const A3dColor& pscol, const Vector& psnor, const GMesh& mesh_d,
                   const MeshSearch& mesh_search, Vertex vv, string& str, PStats& pstats) {
  const auto [fd, baryd, unused_clp, d2] = mesh_search.search(ps, nullptr);
  assertx(fd);
  {
    pstats.Sgd2.enter(d2);
    if (errmesh && vv) {
      const float g_K = 1'000'000.f / bbdiag;
      float g_MK = 0.f;
      if (0) g_MK = 75.f / bbdiag;
      float val = g_K * std::log(d2 + 1.f);
      HH_SSTAT(Serrval, val);
      // showdf("val %f first cut %f d2 %f\n", val, bbdiag / 100, d2 * 100);
      // if (val < 1.f)
      if (val < bbdiag / 100.f) {
        mesh_s.update_string(vv, "rgb", csform_vec(str, V(1.f, max(0.f, 1.f - val), max(0.f, 1.f - val))));
      } else if (val < bbdiag / 50.f) {  // else if (val < 2.f)
        mesh_s.update_string(vv, "rgb", csform_vec(str, V(1.f, min(val - 1.f, 1.f), 0.f)));
      } else {
        // val = val - 2.f;
        if (0) val /= g_MK;
        mesh_s.update_string(vv, "rgb", csform_vec(str, V(max(0.f, 1.f - val), 0.f, 0.f)));
      }
    }
  }
  const Vec3<Corner> cad = mesh_d.triangle_corners(fd);
  pstats.Scd2.enter(dist2(pscol, interp(c_color(cad[0]), c_color(cad[1]), c_color(cad[2]), baryd)));
  pstats.Snd2.enter(dist2(psnor, interp(c_normal(cad[0]), c_normal(cad[1]), c_normal(cad[2]), baryd)));
}

void project_point(GMesh& mesh_s, Face fs, const Bary& barys, const GMesh& mesh_d, const MeshSearch& mesh_search,
                   string& str, PStats& pstats) {
  Vec3<Corner> cas = mesh_s.triangle_corners(fs);
  const Point ps = interp(mesh_s.point(mesh_s.corner_vertex(cas[0])), mesh_s.point(mesh_s.corner_vertex(cas[1])),
                          mesh_s.point(mesh_s.corner_vertex(cas[2])), barys);
  const A3dColor pscol = interp(c_color(cas[0]), c_color(cas[1]), c_color(cas[2]), barys);
  const Vector psnor = interp(c_normal(cas[0]), c_normal(cas[1]), c_normal(cas[2]), barys);
  project_point(mesh_s, ps, pscol, psnor, mesh_d, mesh_search, nullptr, str, pstats);
}

void print_it(const string& s, const PStats& pstats) {
  if (1) {
    const float vg = my_sqrt(pstats.Sgd2.avg());
    const string s_g = (unitcube0   ? sform("uL2=%%%#-10.4f", vg / g_side0 * 100.f)
                        : unitdiag0 ? sform("dL2=%%%#-10.4f", vg / g_diag0 * 100.f)
                                    : sform(" L2=%#-10.5f", vg));
    showdf("%s(%7d)  %s  cL2=%#-10.4g  nL2=%#-10.4g\n",  //
           s.c_str(), pstats.Sgd2.inum(), s_g.c_str(), my_sqrt(pstats.Scd2.avg()), my_sqrt(pstats.Snd2.avg()));
    {
      const float d = vg;
      const float peak = g_diag0;
      const float psnr = 20.f * std::log10(peak / d);
      const float npsnr = 20.f * std::log10(2.f / my_sqrt(pstats.Snd2.avg()));
      showdf("PSNR=%.1f  nPSNR=%.1f\n", psnr, npsnr);
    }
  }
  if (maxerror) {
    const float vg = my_sqrt(pstats.Sgd2.max());
    const string s_g = (unitcube0   ? sform("uLi=%%%#-10.4f", vg / g_side0 * 100.f)
                        : unitdiag0 ? sform("dLi=%%%#-10.4f", vg / g_diag0 * 100.f)
                                    : sform(" Li=%#-10.5f", vg));
    showdf("%s(%7d)  %s  cLi=%#-10.4g  nLi=%#-10.4g\n",  //
           s.c_str(), pstats.Sgd2.inum(), s_g.c_str(), my_sqrt(pstats.Scd2.max()), my_sqrt(pstats.Snd2.max()));
  }
}

void compute_mesh_distance(GMesh& mesh_s, const GMesh& mesh_d, PStats& pastats) {
  const bool use_parallelism = !errmesh;
  const Bbox bbox{mesh_d.vertices() | views::transform([&](Vertex v) { return mesh_d.point(v); })};
  bbdiag = mag(bbox[0] - bbox[1]);
  // showdf("size of the diag %f\n", bbdiag);
  const MeshSearch mesh_search(mesh_d, {});
  HH_TIMER("_sample_distances");
  if (numpts) {
    PStats pstats;
    // showdf("- random sampling of %d points\n", numpts);
    Array<Face> fface;     // Face of this index (nf).
    Array<double> fcarea;  // Cumulative area (nf + 1); double, so that each face has its exact probability.
    fface.reserve(mesh_s.num_faces());
    fcarea.reserve(mesh_s.num_faces() + 1);
    {
      double sum_area = 0.;
      for (Face f : mesh_s.faces()) {
        const float area = mesh_s.area(f);
        fface.push(f);
        fcarea.push(sum_area);
        sum_area += area;
      }
      for_int(face_index, fface.num()) fcarea[face_index] /= sum_area;
      fcarea.push(1.);
    }
    Array<Vec3<double>> randoms(numpts);
    for (Vec3<double>& random : randoms) for_int(c, 3) random[c] = Random::G.dunif();
    const int num_threads = use_parallelism ? get_max_threads() : 1;
    Array<PStats> ar_pstats(num_threads);
    parallel_for_chunk(randoms, num_threads, [&](int thread_index, auto subrange) {
      string str;
      // Visit the samples in the order of the faces, so that successive searches access nearby memory.
      ranges::sort(subrange, {}, [](const Vec3<double>& random) { return random[0]; });
      for (const Vec3<double>& random : subrange) {
        const int face_index = discrete_binary_search(fcarea, 0, fface.num(), random[0]);
        Face f = fface[face_index];
        float a = float(random[1]), b = float(random[2]);
        if (a + b > 1.f) a = 1.f - a, b = 1.f - b;
        const Bary bary(a, b, 1.f - a - b);
        project_point(mesh_s, f, bary, mesh_d, mesh_search, str, ar_pstats[thread_index]);
      }
    });
    for_int(thread_index, num_threads) pstats.add(ar_pstats[thread_index]);
    if (verbose >= 2) print_it(" r", pstats);
    pastats.add(pstats);
  }
  if (vertexpts) {
    PStats pstats;
    {
      const int num_threads = use_parallelism ? get_max_threads() : 1;
      Array<PStats> ar_pstats(num_threads);
      parallel_for_chunk(mesh_s.vertices(), num_threads, [&](int thread_index, auto subrange) {
        string str;
        for (Vertex v : subrange) {
          const A3dColor pscol(0.f, 0.f, 0.f);
          const Vector& psnor = v_normal(v);
          project_point(mesh_s, mesh_s.point(v), pscol, psnor, mesh_d, mesh_search, v, str, ar_pstats[thread_index]);
        }
      });
      for_int(thread_index, num_threads) pstats.add(ar_pstats[thread_index]);
    }
    if (verbose >= 2) print_it(" v", pstats);
    pastats.add(pstats);
  }
}

void do_distance() {
  assertx(mesh_files.num() == 2);
  read_meshes();
  HH_TIMER("_distance");
  if (vertexpts) assertx(!flat);  // A vertex has no face normal.
  int maxnfaces = 0;
  for_int(imesh, 2) {
    assertx(meshes[imesh].num_faces());
    maxnfaces = max(maxnfaces, meshes[imesh].num_faces());
  }
  const Bbox bbox0{meshes[0].vertices() | views::transform([&](Vertex v) { return meshes[0].point(v); })};
  const Bbox bbox1{meshes[1].vertices() | views::transform([&](Vertex v) { return meshes[1].point(v); })};
  const Bbox bbox = bbox_union(bbox0, bbox1);
  xform = bbox.get_frame_to_small_cube();
  g_side0 = bbox0.max_side();
  g_diag0 = dist(bbox0[0], bbox0[1]);
  numpts = int(maxnfaces * nptfac + .5f);
  PStats pbstats;
  for_int(idir, 2) {
    PStats pastats;
    if (!bothdir && idir == 1) continue;
    if (bothdir && verbose >= 2) showdf("Distance mesh%d -> mesh%d\n", idir, 1 - idir);
    compute_mesh_distance(meshes[idir], meshes[1 - idir], pastats);
    pbstats.add(pastats);
    if (!bothdir || verbose >= 2) print_it(sform(" %c", '0' + idir), pastats);
  }
  if (bothdir) print_it(" B", pbstats);
}

}  // namespace

int main(int argc, const char** argv) {
  ParseArgs args(argc, argv);
  HH_ARGSD(mfile, "filename : read a mesh file");
  HH_ARGSP(flat, "bool : use face normals of subsequent -mfile meshes");
  HH_ARGSP(bothdir, "bool : also compute dist(mesh2, mesh1)");
  HH_ARGSP(nptfac, "fac : random points samples");
  HH_ARGSP(vertexpts, "bool : also project vertices");
  HH_ARGSP(errmesh, "bool : output mesh with error");
  HH_ARGSP(verbose, "int : verbosity level");
  HH_ARGSP(unitcube0, "bool : normalize distance by mesh0 bbox side");
  HH_ARGSP(unitdiag0, "bool : normalize distance by mesh0 bbox diag");
  HH_ARGSP(maxerror, "bool : include Linf norm");
  HH_ARGSD(distance, ": compute inter-mesh distances");
  HH_ARGSC("");
  HH_ARGSC("Example command: MeshDistance -mf mesh1.m -mf mesh2.m -maxerror 1 -distance");
  HH_TIMER("MeshDistance");
  showff("%s", args.header().c_str());
  args.parse();
  hh_clean_up();
  if (errmesh) meshes[0].write(std::cout);
  if (k_fast_exit) exit_immediately(0);  // Skip ~GMesh().
  return 0;
}
