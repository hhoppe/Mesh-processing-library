// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/Args.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/PMesh.h"
#include "libHh/RangeOp.h"
#include "libHh/StringOp.h"
#include "libHh/Timer.h"
#include "progs/MeshToPm/MeshSimplifier.h"
#include "progs/MeshToPm/RoundTrip.h"
#include "progs/MeshToPm/WorkMesh.h"
using namespace hh;

namespace {

bool nooutput = false;  // Do not write the progressive mesh.
bool toply = false;
bool simplified = false;        // Whether a '-simplify' or '-presimplify' has been applied.
bool simplify_applied = false;  // Whether a '-simplify' has been applied (whose collapses '-toply' does not record).
int fit = -1;                   // Fit positions, colors, normals (0: no, 1: yes, -1: whenever the collapses allow).
bool roundtrip_check = false;   // Verify that the progressive mesh reproduces its full mesh.
string original_indices;        // File to which to write the original vertex ids of the progressive mesh.

MeshSimplifier::Options options;             // Simplification parameters; the targets apply to the next '-simplify'.
std::optional<MeshSimplifier> g_simplifier;  // Created once the mesh is read.
std::optional<RoundTripReference> roundtrip_reference;

// A fixed weight replaces the adaptive one (see AttributeWeights.h), so giving both would be ambiguous.
void check_weight_options() {
  if (options.absolute_colfac >= 0.f && options.colfac != 1.f)
    assertnever("'-colfac' and '-absolute_colfac' conflict");
  if (options.absolute_norfac >= 0.f && options.norfac != 1.f)
    assertnever("'-norfac' and '-absolute_norfac' conflict");
}

// Print the number of legal edge collapses (for testing).
void do_count_legal() {
  check_weight_options();
  const Array<MeshSimplifier::CollapseCost> costs = g_simplifier->collapse_costs(options);
  const int num_legal = narrow_cast<int>(
      ranges::count_if(costs, [](const MeshSimplifier::CollapseCost& cost) { return cost.cost < BIGFLOAT; }));
  showf("legal edges: %d of %d\n", num_legal, costs.num());
}

// Write the cost of each edge collapse (for testing): the original ids of its vertices, then the cost.
void do_print_costs(Args& args) {
  WFile fi(args.get_filename());
  check_weight_options();
  const WorkMesh& mesh = g_simplifier->mesh();
  string str;
  for (const MeshSimplifier::CollapseCost& cost : g_simplifier->collapse_costs(options)) {
    const int id1 = mesh._vertex_original_id[cost.vertices[0]], id2 = mesh._vertex_original_id[cost.vertices[1]];
    fi() << csform(str, "%d %d %.9g\n", min(id1, id2), max(id1, id2), cost.cost);
  }
}

// Returns the topology of the live mesh in the format of mesh_genus_string() (without sharp edges): the numbers of
// connected components, boundary loops, vertices, faces, and edges, and the genus.
string genus_string() {
  const WorkMesh& mesh = g_simplifier->mesh();
  const int num_vertices = mesh._vertices.num();
  // Union-find structures over the vertices: one for the components, and one for the boundary loops.
  Array<int> component(range(num_vertices)), loop(range(num_vertices));
  const auto find = [](Array<int>& parent, int v) {
    while (parent[v] != v) v = parent[v] = parent[parent[v]];
    return v;
  };
  const auto unite = [&](Array<int>& parent, int v1, int v2) { parent[find(parent, v1)] = find(parent, v2); };
  Array<bool> has_face(num_vertices, false), on_boundary(num_vertices, false);
  int nf = 0, num_boundary_edges = 0;
  for_int(f, mesh._faces.num()) {
    if (!mesh.face_alive(f)) continue;
    nf++;
    for_int(j, 3) {
      has_face[mesh.vertex(f, j)] = true;
      unite(component, mesh.vertex(f, j), mesh.vertex(f, mod3(j + 1)));
      if (mesh._fnei[f].faces[j] != AWMesh::k_undefined) continue;
      num_boundary_edges++;
      const int v1 = mesh.vertex(f, mod3(j + 1)), v2 = mesh.vertex(f, mod3(j + 2));
      unite(loop, v1, v2);
      on_boundary[v1] = on_boundary[v2] = true;
    }
  }
  int nv = 0, nc = 0, nb = 0;
  for_int(v, num_vertices) {
    if (!mesh.vertex_alive(v)) continue;
    nv++;
    if (has_face[v] && find(component, v) == v) nc++;  // (As mesh_stat_components(), counting faces.)
    if (on_boundary[v] && find(loop, v) == v) nb++;
  }
  assertx((3 * nf + num_boundary_edges) % 2 == 0);
  const int ne = (3 * nf + num_boundary_edges) / 2;
  const float genus = (nc * 2 - (nv - ne + nf) - nb) / 2.f;
  return sform("Genus: c=%d b=%d  v=%d f=%d e=%d  genus=%g", nc, nb, nv, nf, ne, genus);
}

void perhaps_start_recording() {
  if (g_simplifier->recording()) return;
  showdf("%s\n", genus_string().c_str());  // Of the finest mesh of the progressive mesh, as a header comment.
  g_simplifier->start_recording();
  if (roundtrip_check) roundtrip_reference = make_round_trip_reference(g_simplifier->mesh());
}

// Simplify the mesh until it reaches a target of options (which then revert to their defaults).
void simplify_mesh() {
  if (fit < -1 || fit > 1) assertnever("'-fit' must be -1, 0, or 1");
  // By default, fit unless recording a progressive mesh or using an incompatible option; an explicit '-fit 1' fails
  // in those cases.
  const bool recording = g_simplifier->recording();
  options.fit = fit == -1 ? !recording && !options.minaps && options.strict_sharp < 2 : fit == 1;
  if (options.fit) {
    if (recording) assertnever("'-fit' is not supported when recording a progressive mesh; use '-presimplify'");
    if (options.minaps) assertnever("'-fit' is incompatible with '-minaps'");
    if (options.strict_sharp >= 2) assertnever("'-fit' is incompatible with '-strict_sharp 2'");
  }
  check_weight_options();
  g_simplifier->simplify(options);
  options.nfaces = 0, options.nvertices = 0, options.maxqemdist = 0.f;  // Default for the next '-simplify'.
  simplified = true;
}

void do_roundtrip_check() {
  if (g_simplifier->recording() || simplify_applied)
    assertnever("'-roundtrip_check' must precede the first '-simplify'");
  roundtrip_check = true;
}

// Whether the edge collapses are recorded into a progressive mesh, which '-toply' alone does not need.
bool records_pm() { return !toply || roundtrip_check; }

// Simplify, recording the edge collapses into the progressive mesh (if needed).
void do_simplify() {
  HH_TIMER("_simplify");
  if (records_pm()) perhaps_start_recording();
  simplify_mesh();
  simplify_applied = true;
}

// Simplify without recording the edge collapses, so that the progressive mesh starts from the simplified mesh.
void do_presimplify() {
  HH_TIMER("_presimplify");
  if (g_simplifier->recording()) assertnever("'-presimplify' must precede '-simplify'");
  simplify_mesh();
}

void do_outmesh(Args& args) {
  WFile fi(args.get_filename());
  g_simplifier->mesh().write(fi());
}

// Write the current mesh as a *.ply file (binary unless PLY_BINARY=0), with one PLY vertex per wedge.
void do_outply(Args& args) {
  WFile fi(args.get_filename());
  g_simplifier->mesh().write_ply(fi());
  assertx(fi());
}

}  // namespace

int main(int argc, const char** argv) {
  // A final '-simplify' is implied unless the last argument is '-simplify' (or an abbreviation such as '-simp').
  // (This is determined before ParseArgs takes ownership of argv.)
  const CArrayView<const char*> argv_view(argv, argc);
  const string last_arg = argc > 1 ? argv_view.last() : "";
  const bool last_arg_is_simplify = last_arg.size() >= 5 && std::string_view("-simplify").starts_with(last_arg);
  // '-toply' may appear anywhere, yet it determines whether an earlier '-simplify' records the progressive mesh.
  toply = ranges::any_of(argv_view, [](std::string_view arg) { return arg == "-toply"; });
  if (toply) keep_diagnostics_out_of_stdout();
  bool toply_flag = false;  // (The flag is recognized by args, but toply is already set from argv.)
  ParseArgs args(argc, argv);
  HH_ARGSC("A mesh (.m or .ply, possibly .gz) is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSP_O(nfaces, "n : number of faces desired");
  HH_ARGSP_O(nvertices, "n : number of vertices desired");
  HH_ARGSP_O(maxqemdist, "f : max approx. rms distance (fraction of diagonal)");
  HH_ARGSD(simplify, ": simplify (until a limit above, or no legal collapse); implied at end");
  HH_ARGSD(presimplify, ": simplify without recording (before '-simplify')");
  HH_ARGSC("", ":");
  HH_ARGSP(fit, "i : fit pos., colors, normals (-1: unless recording)");
  HH_ARGSP_O(colfac, "f : weight of color (adapted to the mesh)");
  HH_ARGSP_O(norfac, "f : weight of normals (adapted to the mesh)");
  HH_ARGSP_O(facenorfac, "f : weight of face normals, for flat shading (1)");
  HH_ARGSP_O(bndfac, "f : weight to encourage boundary simpl. (1e10)");
  HH_ARGSP_O(neptfac, "f : weight of sharp and boundary edges");
  HH_ARGSP_O(trishapeafac, "f : weight on tri aspect ratio times area (10)");
  HH_ARGSP_O(maxvalence, "val : prevent ecols creating verts > valence");
  HH_ARGSF_O(dihallow, ": allow bad dihedral as last resort");
  HH_ARGSP_O(strict_sharp, "i : preserve topology of discont. curves");
  HH_ARGSP_O(min_chart_bnd_vertices, "n : with -strict 2, keep >= n bnd vertices per chart");
  HH_ARGSP_O(keepglobalv, "bool : do not simplify vertices tagged global");
  HH_ARGSF_O(minaps, ": use appearance-preserving simplification (needs uv)");
  HH_ARGSP_O(aps_bnd_fac, "factor : boost perceptual importance of bnd vertices");
  HH_ARGSC("", ":");
  HH_ARGSP(original_indices, "file.txt : output original vertex indices in creation order");
  HH_ARGSD(outmesh, "file.m : write the current mesh");
  HH_ARGSD(outply, "file.ply : write the current mesh (one ply vertex per wedge)");
  HH_ARGSF(nooutput, ": do not write the progressive mesh on stdout");
  args.f("-toply[", toply_flag, ": output final mesh as ply rather than the pm");
  HH_ARGSD(roundtrip_check, ": verify that the progressive mesh reproduces its full mesh");
  HH_ARGSD(count_legal, ": print the number of legal edge collapses (<unlisted>)");
  HH_ARGSD(print_costs, "file : write the cost of each edge collapse (<unlisted>)");
  HH_ARGSP_O(verb, "i : verbosity level (1=avg, 2=more)");
  HH_ARGSC("", ":");
  HH_ARGSC("Obsolete:");
  HH_ARGSP_O(absolute_colfac, "f : fixed color weight (frac. of box side; was .1)");
  HH_ARGSP_O(absolute_norfac, "f : fixed normal weight (frac. of box side; was .02)");
  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  GMeshInput input(fi());  // Just to read the header; we actually read into a WorkMesh below.
  showff("%s", args.header().c_str());
  Timer timer("MeshToPm", Timer::EMode::always);
  {
    WorkMesh mesh;
    {
      HH_TIMER("_readmesh");
      mesh.read(fi(), input.ply_header_lines());
    }
    showdf("Read mesh: nvertices=%d nwedges=%d nfaces=%d nmaterials=%d\n", mesh.num_live_vertices(),
           mesh.full_mesh_info()._full_nwedges, mesh.num_live_faces(), mesh._materials.num());
    g_simplifier.emplace(std::move(mesh));
  }
  args.parse();
  // An implicit final '-simplify' (which, for a progressive mesh, continues to the coarsest mesh); with '-toply', only
  // if the mesh was not already simplified or a target is pending, so that e.g. "-nfaces 10000 -presimplify -toply"
  // writes 10000 faces.
  const bool target_pending = options.nfaces || options.nvertices || options.maxqemdist;
  if (!last_arg_is_simplify && !nooutput && !(toply && simplified && !target_pending)) do_simplify();
  if (records_pm()) perhaps_start_recording();  // E.g., with '-nooutput' and only '-outmesh' snapshots.
  const Array<int> pm_ids = g_simplifier->pm_original_ids();
  if (original_indices != "") {
    WFile fi_indices(original_indices);
    fi_indices() << pm_ids.num() << '\n';
    for (const int id : pm_ids) fi_indices() << id << '\n';
  }
  if ((!nooutput && !toply) || roundtrip_reference) g_simplifier->finalize_pm();
  if (roundtrip_reference) {
    PMesh pmesh;
    g_simplifier->make_pmesh(pmesh);
    check_round_trip(pmesh, *roundtrip_reference, pm_ids);
  }
  timer.terminate();
  hh_clean_up();  // Write the diagnostics before the progressive mesh, so that nothing follows it on stdout.
  if (!nooutput) {
    if (toply) {
      g_simplifier->mesh().write_ply(std::cout);
    } else {
      g_simplifier->write_pm(std::cout);
    }
  }
  if (k_fast_exit) exit_immediately(0);
  return 0;
}
