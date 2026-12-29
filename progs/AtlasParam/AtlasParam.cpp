// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/Args.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/PMesh.h"
#include "libHh/Timer.h"
#include "progs/AtlasParam/AtlasMapper.h"
#include "progs/AtlasParam/ChartPacker.h"
#include "progs/AtlasParam/SignalMetrics.h"
using namespace hh;
using ChartUv = AtlasMapper::ChartUv;

namespace {

// Returns the chart (material id) of each wedge.
Array<int> get_wedge_charts(const PMeshIter& pmi) {
  Array<int> wedge_charts(pmi._wedges.num(), -1);
  for_int(f, pmi._faces.num()) {
    for (const int w : pmi._faces[f].wedges) wedge_charts[w] = pmi._faces[f].attrib.matid;
  }
  return wedge_charts;
}

// Returns the total domain area of the faces of each chart.
Array<double> get_chart_areas(const PMeshIter& pmi, CArrayView<Uv> wedge_uvs) {
  Array<double> areas(pmi._materials.num(), 0.);
  for_int(f, pmi._faces.num()) {
    const Vec3<Uv> uvs = transformed(pmi._faces[f].wedges, [&](int w) { return wedge_uvs[w]; });
    areas[pmi._faces[f].attrib.matid] += double(cross(uvs[1] - uvs[0], uvs[2] - uvs[0])) / 2.;
  }
  return areas;
}

// Pack the charts into a square (each chart being rotated and translated), optionally let the charts grow within their
// packed rectangles, and return the transformed wedge uv coordinates, scaled to the unit square.
// Also returns the final packing efficiency, and the packing efficiency and wedge uv coordinates of the packed charts
// before any growth.
Array<Uv> pack_atlas(const PMeshIter& pmi, AtlasMapper& mapper, const ChartPackerOptions& options, bool grow,
                     double& packing_efficiency, double& ungrown_packing_efficiency, Array<Uv>& ungrown_wedge_uvs) {
  const int num_charts = pmi._materials.num();
  const Array<int> wedge_charts = get_wedge_charts(pmi);
  Array<Uv> wedge_uvs = mapper.wedge_uvs();
  Array<Array<Uv>> chart_points(num_charts);
  for_int(w, wedge_uvs.num()) {
    if (wedge_charts[w] >= 0) chart_points[wedge_charts[w]].push(wedge_uvs[w]);
  }
  const ChartPackingResult result = pack_charts(chart_points, get_chart_areas(pmi, wedge_uvs), options);
  showdf("Packed %d charts with efficiency %.4f (rectangles %.4f, intra-rectangle %.4f)\n",
         int(ranges::count_if(chart_points, [](const Array<Uv>& points) { return !points.empty(); })),
         result.efficiency, result.rectangle_efficiency, result.intra_rectangle_efficiency);
  packing_efficiency = ungrown_packing_efficiency = result.efficiency;
  const auto place_wedge_uvs = [&](Array<Uv>& uvs) {
    for_int(w, uvs.num()) {
      if (wedge_charts[w] >= 0) uvs[w] = result.placements[wedge_charts[w]](uvs[w]) / result.square_side;
    }
  };
  ungrown_wedge_uvs = wedge_uvs;
  place_wedge_uvs(ungrown_wedge_uvs);
  if (grow) {
    Array<AtlasMapper::ChartBox> boxes(num_charts);
    for_int(chart, num_charts) {
      const ChartPlacement& placement = result.placements[chart];
      boxes[chart] = {placement.angle, placement.translation, result.boxes[chart][0], result.boxes[chart][1]};
    }
    // Keep different portions of each chart boundary as far apart as the charts themselves.
    mapper.grow_charts_into_boxes(boxes, options.gutter_texels * result.square_side / float(options.texture_size));
    wedge_uvs = mapper.wedge_uvs();
    packing_efficiency = sum(get_chart_areas(pmi, wedge_uvs)) / square(double(result.square_side));
    showdf("After growing the charts into their rectangles, packing efficiency %.4f\n", packing_efficiency);
  }
  place_wedge_uvs(wedge_uvs);
  return wedge_uvs;
}

// For each key whose value is the same in all corner strings of a vertex, move it to the vertex string (as in
// "Filtermesh -slowcornermerge").  E.g., at a chart seam, the wedges differ in uv (and wid) but often not in normal.
void merge_identical_corner_keys(GMesh& gmesh) {
  string str;
  Array<char> key, val;
  for (Vertex v : gmesh.vertices()) {
    const Corner c0 = *gmesh.corners(v).begin();
    if (!gmesh.get_string(c0)) continue;
    const string s0 = gmesh.get_string(c0);
    for_cstring_key_value(s0.c_str(), key, val, [&] {
      for (Corner c : gmesh.corners(v)) {
        const char* s = GMesh::string_key(str, gmesh.get_string(c), key.data());
        if (!s || strcmp(s, val.data()) != 0) return;
      }
      gmesh.update_string(v, key.data(), val.data());
      for (Corner c : gmesh.corners(v)) gmesh.update_string(c, key.data(), nullptr);
    });
  }
}

// Write the fully refined mesh, with the uv coordinates stored in its wedges, as a PLY file with one vertex per wedge
// or as a .m file (with per-vertex or per-corner strings, along with the wedge ids "wid").
void write_parameterized_mesh(PMeshIter& pmi, CArrayView<Uv> wedge_uvs, bool as_ply, std::ostream& os) {
  for_int(w, pmi._wedges.num()) pmi._wedges[w].attrib.uv = wedge_uvs[w];
  PMeshInfo pminfo = pmi.rstream()._info;
  pminfo._has_uv = true;
  const AWMesh& awmesh = pmi;
  if (as_ply) {
    awmesh.write_ply(os, pminfo);  // Without the memory and time of a GMesh.
  } else {
    GMesh gmesh = awmesh.extract_gmesh(pminfo);
    merge_identical_corner_keys(gmesh);
    gmesh.write(os);
  }
  os.flush();
}

// For straight chart boundaries with natural corners: compute a free-boundary parameterization of the fully refined
// mesh, and return the uv coordinates of each mesh vertex in each of its charts.  The progressive mesh iterator is
// returned to the base mesh.
Array<Array<ChartUv>> compute_natural_boundary_uvs(PMeshIter& pmi, const AtlasMapper::Options& options) {
  HH_TIMER("_natural_corners");
  const int base_nvertices = pmi._vertices.num();
  AtlasMapper::Options free_options = options;
  free_options.verbose = 0;
  free_options.straight_boundaries = false;
  free_options.visualize = false;
  AtlasMapper free_mapper(pmi, free_options);
  free_mapper.compute();
  const Array<Uv> wedge_uvs = free_mapper.wedge_uvs();
  Array<Array<ChartUv>> vertex_chart_uvs(pmi._vertices.num());
  for_int(f, pmi._faces.num()) {
    const int chart = pmi._faces[f].attrib.matid;
    for (const int w : pmi._faces[f].wedges) {
      auto& chart_uvs = vertex_chart_uvs[pmi._wedges[w].vertex];
      if (!ranges::any_of(chart_uvs, [&](const ChartUv& chart_uv) { return chart_uv.chart == chart; }))
        chart_uvs.push({chart, wedge_uvs[w]});
    }
  }
  assertx(pmi.goto_nvertices(base_nvertices));
  return vertex_chart_uvs;
}

}  // namespace

int main(int argc, const char** argv) {
  AtlasMapper::Options options;
  ChartPackerOptions packer_options;
  int& texture_size = packer_options.texture_size;
  float& gutter = packer_options.gutter_texels;
  bool nopack = false;
  bool nogrow = false;
  string ungrown_mesh;
  string signal;
  string signal_mesh;
  string signal_image;
  string signal_frame;
  int signal_subdivisions = 3;
  bool natural_corners = false;
  bool nooutput = false;
  bool toply = false;

  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-toply");
  ParseArgs args(argc, argv);
  HH_ARGSC("A progressive mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSP_O(verbose, "level : set output verbosity level (0..2)");
  HH_ARGSP_O(effort, "val : adjust optimization thoroughness (0..5)");
  HH_ARGSF_O(straight_boundaries, ": for charts, valid at all PM levels (as in TMPM 2001)");
  HH_ARGSF(natural_corners, ": position chart corners as in a free-boundary param (straight boundaries)");
  HH_ARGSF_O(base_seam_corners, ": make base-mesh vertices on chart boundaries corners (straight boundaries)");
  HH_ARGSF_O(visualize, ": pipe progress of domain parameterization to a G3dOGL viewer");
  HH_ARGSF_O(wait_on_visualizer, ": exit only after the user closes the G3dOGL viewer");
  HH_ARGSC("Signal-specialized parameterization:");
  HH_ARGSP(signal, "name : signal to specialize for (position, normal, or rgb)");
  HH_ARGSP(signal_mesh, "mesh : take signal by normal-shooting this detailed mesh");
  HH_ARGSP(signal_image, "image : take the rgb signal by projecting this image");
  HH_ARGSP(signal_frame, "view.s3d : viewpoint for -signal_image");
  HH_ARGSP(signal_subdivisions, "k : integrate signal over 4^k subtriangles per face");
  HH_ARGSP_O(signal_iterations, "n : num of fine-to-coarse/coarse-to-fine signal cycles");
  HH_ARGSP_O(geometric_weight, "w : weight of geom stretch added to signal stretch");
  HH_ARGSC("");
  HH_ARGSC("Texture atlas:");
  HH_ARGSP(texture_size, "n : to set gutter spacing between packed charts");
  HH_ARGSP(gutter, "texels : min spacing between bounding boxes of packed charts");
  HH_ARGSF(nopack, ": leave each chart in its own frame (domain area equal to surface area)");
  HH_ARGSF(nogrow, ": do not let the packed charts grow within their bounding rectangles");
  HH_ARGSP(ungrown_mesh, "mesh : also write param before growth (.m or .ply)");
  HH_ARGSC("");
  HH_ARGSF(nooutput, ": do not output parameterized mesh");
  args.f("-toply[", toply, ": write parameterized mesh as PLY rather than .m");
  HH_ARGSC("Examples:");
  HH_ARGSC("  AtlasParam bunny.charts.pm -texture_size 1024 >bunny.atlas.m");
  HH_ARGSC("  AtlasParam bunny.charts.pm -signal normal -texture_size 512 | \\");
  HH_ARGSC("    AtlasSample - -texture_size 512 -signal normal -sae -write_texture bunny.normal.png");
  HH_ARGSC("  FilterPM bunny.charts.pm -nfaces 5000 -truncate_beyond | \\");
  HH_ARGSC("    AtlasParam - -signal_mesh bunny.atlas.m -signal normal -texture_size 1024 >bunny.lo.m");
  HH_ARGSC("  AtlasParam bunny.charts.pm -signal_image gradchecker256.png -signal_frame bunny.s3d -signal rgb \\");
  HH_ARGSC("    -texture_size 1024 >bunny.image.m");
  HH_ARGSC("  AtlasParam bunny.charts.pm -texture_size 1024 -straight_boundaries -visualize -wait_on_visualizer \\");
  HH_ARGSC("    -nooutput");

  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  for (string line; fi().peek() == '#';) {
    assertx(my_getline(fi(), line));
    if (line.size() > 1) showff("|%s\n", line.substr(line[1] == ' ' ? 2 : 1).c_str());
  }
  showff("%s", args.header().c_str());
  Timer timer("AtlasParam");
  args.parse();
  if (!nopack && !texture_size) assertnever("-texture_size is required to size the gutters between packed charts");

  // Read the whole PM into memory, so that the iterator can also traverse it from fine to coarse.
  PMesh pmesh;
  pmesh.read(fi());
  PMeshRStream pmrs(pmesh);
  PMeshIter pmi(pmrs);
  const int base_nvertices = pmi._vertices.num();
  if (natural_corners) assertx(options.straight_boundaries);
  Array<Array<ChartUv>> natural_boundary_uvs =
      natural_corners ? compute_natural_boundary_uvs(pmi, options) : Array<Array<ChartUv>>{};
  AtlasMapper mapper(pmi, options);
  if (natural_corners) mapper.set_initial_boundary_uvs(std::move(natural_boundary_uvs));
  mapper.show_parameters();
  // The signal is that of the mesh itself, or the same attribute taken from a detailed mesh or from an image.
  if (signal_mesh != "" && signal_image != "") assertnever("-signal_mesh and -signal_image are mutually exclusive");
  if (signal_mesh != "" && signal == "") assertnever("-signal_mesh requires -signal (normal or rgb)");
  if (signal_image != "" && signal != "rgb") assertnever("-signal_image requires -signal rgb");
  if (signal == "rgb" && signal_mesh == "" && signal_image == "" && !pmrs._info._has_rgb)
    assertnever("Signal 'rgb' requires rgb colors in the progressive mesh");
  // The signal, if it is shot from a detailed mesh or projected from an image (rather than per-wedge).
  SignalSampler sampler;
  if (signal_mesh != "") {
    GMesh detailed_mesh;
    detailed_mesh.read(RFile(signal_mesh)());
    sampler = NormalShootingSampler(std::move(detailed_mesh), signal);
  } else if (signal_image != "") {
    if (signal_frame == "") assertnever("-signal_image requires -signal_frame");
    string frame_string;
    {
      RFile fi_frame(signal_frame);
      for (string line; my_getline(fi_frame(), line);)
        if (line.size() && line[0] == 'F') frame_string = line;
    }
    if (frame_string == "") assertnever("No frame found in '" + signal_frame + "'");
    sampler = ImageProjectionSampler(signal_image, frame_string);
  }
  if (signal != "") {
    HH_TIMER("_signal_metrics");
    assertx(pmi.goto_nvertices(pmi.rstream()._info._full_nvertices));
    mapper.set_signal_face_metrics(sampler ? compute_sampled_signal_metrics(pmi, signal_subdivisions, sampler)
                                           : compute_wedge_signal_metrics(pmi, signal));
    assertx(pmi.goto_nvertices(base_nvertices));
  }

  // Run a coarse-to-fine optimization to obtain the parameterization of the full-resolution mesh.
  mapper.compute();

  if (options.straight_boundaries) nogrow = true;  // Growth would not keep the chart boundaries straight.
  double ungrown_l2_efficiency = 0.;
  if (options.verbose >= 1 && !nopack && !nogrow) {  // The stretch of the optimized charts, before growth.
    showdf("Before growing the charts:\n");
    ungrown_l2_efficiency = mapper.show_stretch_statistics().l2_efficiency;
  }
  double packing_efficiency = 1., ungrown_packing_efficiency = 1.;
  Array<Uv> ungrown_wedge_uvs;
  const Array<Uv> wedge_uvs = nopack ? mapper.wedge_uvs()
                                     : pack_atlas(pmi, mapper, packer_options, !nogrow, packing_efficiency,
                                                  ungrown_packing_efficiency, ungrown_wedge_uvs);
  if (ungrown_mesh != "") {
    if (nopack) assertnever("-ungrown_mesh requires packing");
    write_parameterized_mesh(pmi, ungrown_wedge_uvs, ungrown_mesh.ends_with(".ply"), WFile(ungrown_mesh)());
  }
  if (options.verbose >= 1) {
    const AtlasMapper::StretchStatistics statistics = mapper.show_stretch_statistics();
    // The texture efficiency is surface_area^2 / (texture_area * integrated_stretch), i.e., the product of the L2
    // stretch efficiency and the packing efficiency [Sander et al. 2001].
    if (!nopack) {
      // Growth only makes use of otherwise wasted space, so the efficiency before growth assesses the charts and
      // their packing.
      if (ungrown_l2_efficiency)
        showdf("Texture efficiency before growth=%.6f\n", ungrown_l2_efficiency * ungrown_packing_efficiency);
      showdf("Texture efficiency=%.6f\n", statistics.l2_efficiency * packing_efficiency);
      if (statistics.signal_efficiency)
        showdf("Signal texture efficiency=%.6g\n", statistics.signal_efficiency * packing_efficiency);
    }
  }
  timer.terminate();
  hh_clean_up();

  if (!nooutput) write_parameterized_mesh(pmi, wedge_uvs, toply, std::cout);
  return 0;
}
