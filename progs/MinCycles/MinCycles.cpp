// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/Args.h"
#include "libHh/FileIO.h"
#include "libHh/MeshOp.h"
#include "libHh/PlyMesh.h"
#include "libHh/Timer.h"
#include "progs/MinCycles/CloseMinCycles.h"
using namespace hh;

int main(int argc, const char** argv) {
  CloseMinCycles::Options options;
  bool nooutput = false;
  bool toply = false;
  int splitvalence = 0;
  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-toply");
  ParseArgs args(argc, argv);
  HH_ARGSC("A mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSC(HH_ARGS_INDENT "Criteria for stopping topological simplification:");
  HH_ARGSP_O(max_cycle_length, "len : when smallest cycle exceeds specified length");
  HH_ARGSP_O(max_cycle_frac, "f : same, as fraction of bounding box diagonal (.02)");
  HH_ARGSP_O(max_cycle_nedges, "n : when smallest cycle has > n edges");
  HH_ARGSP_O(num_cycles, "n : after removing this number of cycles");
  HH_ARGSP_O(genus, "g : when mesh genus <= g");
  HH_ARGSC(HH_ARGS_INDENT "Other topological simplification parameters:");
  HH_ARGSP_O(frac_cycle_length, "frac>=1. : allow cycles to have length greater than minimal");
  HH_ARGSP_O(mark_edges_sharp, "bool : mark loops of edges using 'sharp' key string");
  HH_ARGSP_O(mark_faces_filled, "bool : mark rings of new faces using 'filled' key string");
  HH_ARGSP_O(mark_min_num_edges, "n : only mark 'sharp'/'filled' if cycle has >= n edges");
  HH_ARGSP_O(frac_offset, "float : Interpenetrate closed cycles by a fraction of bbox");
  HH_ARGSP_O(fair_triangulate, "bool : close cycles with refined and faired triangles");
  HH_ARGSC("", ":");
  HH_ARGSP(splitvalence, "val : split vertices with valence >= val");
  HH_ARGSF(nooutput, ": do not write mesh at program end");
  args.f("-toply[", toply, ": output ply (vertex per wedge) at end");
  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  GMeshInput input(fi());
  showff("%s", args.header().c_str());
  Timer::start_program_timer("MinCycles");
  args.parse();
  GMesh mesh;
  {
    {
      HH_TIMER("_readmesh");
      input.read(mesh);
    }
    CloseMinCycles close_min_cycles(mesh, options);
    close_min_cycles.compute();
  }
  if (splitvalence) {
    const int max_valence = splitvalence;
    split_valence(mesh, max_valence);
  }
  showdf("%s\n", mesh_genus_string(mesh).c_str());
  hh_clean_up();
  if (!nooutput) {
    HH_TIMER("_writemesh");
    if (toply) {
      mesh.to_ply().write_ply(std::cout);
    } else {
      mesh.write(std::cout);
    }
  }
  if (k_fast_exit) exit_immediately(0);  // Skip ~GMesh().
  return 0;
}
