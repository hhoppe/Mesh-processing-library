// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASPARAM_ATLASMAPPER_H_
#define MESH_PROCESSING_ATLASPARAM_ATLASMAPPER_H_

#include "libHh/Array.h"
#include "libHh/Geometry.h"
#include "libHh/PMesh.h"

namespace hh {

// Compute a stretch-minimizing parameterization of a triangle mesh partitioned into charts, i.e., an assignment of
// texture coordinates `uv` to the corners of each chart that minimizes a stretch metric over the map from the
// texture domain to the surface.  The chart boundaries are free to move in the domain, while the map of each chart
// is kept an embedding.  The optimization proceeds coarse-to-fine over a progressive mesh, as described in [Sander
// et al. 2001, "Texture mapping progressive meshes"] and [Sander et al. 2002, "Signal-specialized
// parametrization"].
// See `compute()`.
class AtlasMapper {
 public:
  struct Options {
    int verbose{1};                   // 0=quiet; 1=default; 2=more.
    int effort{2};                    // Level (0..5) of thoroughness in optimization (slower but more accurate).
    bool straight_boundaries{false};  // Keep chart boundaries straight between the chart corners; see (1).
    bool base_seam_corners{false};    // Also make corners of the base mesh vertices on chart boundaries; see (2).
    int signal_iterations{1};         // Number of fine-to-coarse/coarse-to-fine cycles for signal stretch; see (3).
    float geometric_weight{.05f};     // Weight of geometric stretch added to (normalized) signal stretch; see (3).
    bool visualize{false};            // Launch a piped G3dOGL process to visualize the progress in the domain.
    bool wait_on_visualizer{false};   // Wait for the user to close the visualizer window.
    // (1) As in [Sander et al. 2001, "Texture mapping progressive meshes"]: the chart corners (vertices adjacent
    //     to 3 or more charts, counting the outside of the mesh) are fixed, the other vertices on the boundaries
    //     between charts slide along the straight segments between corners, consistently in the two adjacent
    //     charts, and the parameterization is kept an embedding at all levels of detail of the progressive mesh.
    //     (The vertices on the mesh boundary remain free.)  The PM must preserve the chart corners and boundaries
    //     (e.g., "MeshToPm -strict_sharp 2").
    // (2) With straight_boundaries, each vertex of the base mesh that lies on a boundary between two charts also
    //     becomes a corner, so that the chart polygons may bend there.
    // (3) For signal-specialized parameterization; used only if set_signal_face_metrics() is called.

    // The level of CPU parallelism can be overridden by setting OMP_NUM_THREADS (e.g. 1 or 24).

    // In addition, we can fine-tune the optimization parameters using the following environment variables:
    HH_IGNORE(atlasmapper_optim_line_search_iter);  // Max number of iterations in Brent 1D line search.
    HH_IGNORE(atlasmapper_optim_vsplit_vt_iter);    // Optimization iterations on new vsplit vertex vt.
    HH_IGNORE(atlasmapper_optim_vsplit_nei_iter);   // Optimization iterations on vsplit neighbor vertices.
    HH_IGNORE(atlasmapper_optim_global_iter);       // Num passes over all vertices in each global optimization.
    HH_IGNORE(atlasmapper_optim_movetol);           // In global optimization, ignore vertex if last move < tol.
    HH_IGNORE(atlasmapper_optim_nv_ratio);          // Series factor on #vertices at which to globally optimize.
    HH_IGNORE(atlasmapper_optim_progress_tol);      // End a global pass if its objective decreases more slowly.
    // E.g.: atlasmapper_optim_movetol=.02 AtlasParam ...

    // The environment variable ATLASPARAM_VISUALIZER_FILE, if set, is a file to which the stream of
    // options.visualize is written, instead of piping it to G3dOGL.
  };

  // A symmetric 2x2 matrix [m00 m01; m01 m11] that encodes, for one mesh face, the integrated metric tensor of its
  // surface or signal map, expressed in terms of the two face edge vectors emanating from the face's first corner.
  // For a signal that is linear over the face, with values s0, s1, s2 at its three corners and surface area A,
  // the matrix is A * [d1.d1 d1.d2; d1.d2 d2.d2] with d1 = s1 - s0 and d2 = s2 - s0 [Sander et al. 2002].
  // For the geometric metric, the signal is the surface position itself.
  struct FaceEdgeMetric {
    double edge_metric_00{0.};
    double edge_metric_01{0.};
    double edge_metric_11{0.};
  };

  // The surface mesh is represented as a progressive mesh.  The progressive mesh iterator `pmi` must be
  // initialized to the base mesh of the PM sequence, and its stream must be reversible (i.e., constructed from a
  // PMesh) if a signal is used.  The faces are partitioned into charts according to their material id, and each
  // chart must be topologically a disk (with a single boundary loop) at every level of detail.
  AtlasMapper(PMeshIter& pmi, Options options);
  ~AtlasMapper();  // Must be explicit because `Implementation` is not yet defined for ~unique_ptr().

  // Print a summary of the optimization parameters associated with the requested `options.effort`.
  void show_parameters() const;

  // Specify a signal on the surface, by its integrated metric tensor on each face of the fully refined mesh
  // (indexed by face id).  The parameterization then minimizes the signal stretch [Sander et al. 2002], using
  // options.signal_iterations cycles that propagate the metric tensors fine-to-coarse through the PM sequence and
  // then re-optimize the parameterization coarse-to-fine.  The signal metric is normalized such that its integral
  // over the surface matches that of the geometric metric, and options.geometric_weight times the geometric metric
  // is added to it to regularize the optimization where the signal is nearly constant.
  void set_signal_face_metrics(CArrayView<FaceEdgeMetric> fine_face_metrics);

  // The uv coordinates of a mesh vertex in the domain of one of its charts.
  struct ChartUv {
    int chart;
    Uv uv;
  };

  // With straight boundaries, specify the domain shapes of the chart polygons by a free-boundary parameterization
  // of the fully refined mesh (e.g., the result of compute() without straight boundaries): vertex_chart_uvs[v]
  // lists the uv coordinates of mesh vertex v in each of its charts.  The corners (and the vertices on the mesh
  // boundary) of each chart of the base mesh are then placed at these uv coordinates rather than on a circle,
  // unless this would make the parameterization of the base mesh invalid.
  void set_initial_boundary_uvs(Array<Array<ChartUv>> vertex_chart_uvs);

  // Perform a coarse-to-fine optimization to determine the uv parameterization of the fully refined mesh in the PM
  // sequence, i.e., uv coordinates for each pair (vertex, chart), which corresponds to a wedge.  (In contrast,
  // SphereMapper determines one sphere point per vertex.)  Each chart has its own domain coordinate frame, and the
  // charts are finally scaled relative to each other to minimize the total stretch for a given total domain area
  // [Sander et al. 2002].
  // As a side effect, the progressive mesh iterator `pmi` is advanced to the full-resolution mesh.
  void compute();

  // Returns the uv coordinates of each wedge of the full-resolution mesh (indexed by wedge id), in the coordinate
  // frame of the wedge's chart.  Each wedge must belong to a single chart, i.e., the PM must have wedge
  // discontinuities along the chart boundaries (as created by MeshToPm for material boundaries).
  [[nodiscard]] Array<Uv> wedge_uvs() const;

  // A box in which a chart must lie: its transformed coordinates rotation(angle) * uv + translation must lie
  // within [box_min, box_max].
  struct ChartBox {
    float angle{0.f};
    Vec2<float> translation{0.f, 0.f};
    Vec2<float> box_min{0.f, 0.f};
    Vec2<float> box_max{0.f, 0.f};
  };

  // After compute(), let each chart grow to reduce its stretch, while remaining within its box (e.g., its packed
  // bounding rectangle), as in [Sander et al. 2002, Section 4.5].  The charts must currently lie within their
  // boxes.  Different portions of the boundary of a chart are also kept at least `min_boundary_clearance` apart
  // (in uv units), e.g., the gutter width between charts, so that a texture sampled over the chart does not blend
  // unrelated parts of the surface where a growing chart would close its concavities.
  void grow_charts_into_boxes(CArrayView<ChartBox> chart_boxes, float min_boundary_clearance);

  struct StretchStatistics {
    double l2_efficiency;      // Surface area^2 / (domain area * integrated squared L2 stretch).
    double linf_efficiency;    // Surface area / (domain area * max squared Linf stretch).
    double signal_efficiency;  // As l2_efficiency, but for the signal stretch (or 0 if no signal).
  };

  // Print out (and return) stretch statistics on the computed parameterization.
  [[nodiscard]] StretchStatistics show_stretch_statistics() const;

 private:
  class Implementation;
  unique_ptr<Implementation> _impl;
};

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASPARAM_ATLASMAPPER_H_
