// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_MESHSIMPLIFIER_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_MESHSIMPLIFIER_H_

#include "libHh/Vec.h"
#include "progs/MeshToPm/WorkMesh.h"

namespace hh {

struct PmRecorder;

// Simplifies a mesh by sweeps of half-edge collapses, as MeshSimplify's parallel_optimize() does with "-minqem
// -vsgeom" (or with fitting), optionally recording the collapses into a progressive mesh.  Successive calls to
// simplify() may use different options, and the recording may start between any two calls.  The result is the mesh
// itself, read through mesh().
class MeshSimplifier {
 public:
  struct Options {
    // The targets of a simplify() call; zero means no limit.  Without any, simplify() continues until no collapse is
    // legal.
    int nfaces{0};
    int nvertices{0};
    float maxqemdist{0.f};  // Estimated rms distance from the constructor's mesh (fraction of its diagonal).
    // The parameters, with the defaults of MeshSimplify.
    float colfac{.05f};  // Weight of color in the quadric (fraction of the bounding box side).
    float norfac{.02f};  // Weight of normals in the quadric (fraction of the bounding box side).
    // Adaptive weight of normals: if nonzero, replaces norfac by anorfac * h / side, where h = sqrt(original area /
    // current number of faces) is a typical edge length.  This keeps the trade-off between distance and normals
    // similar at all resolutions: as a mesh is refined, its distance error decreases as h^2 but its normal error only
    // as h.  With 1.5, renderings of meshes of 100k to 1M faces are as similar to the original as with norfac = .02,
    // and the distance error is 3 dB smaller.
    float anorfac{0.f};
    float facenorfac{0.f};          // Weight of the face normals, for flat shading (fraction of the box side).
    float bndfac{0.f};              // Encourage boundary edge removal.
    float neptfac{1.f};             // Weight of the planes through sharp and boundary edges.
    float trishapeafac{0.f};        // Penalize the aspect ratio of triangles times area.
    int maxvalence{32};             // Maximum vertex valence resulting from a collapse.
    int strict_sharp{0};            // Disallow changes in the topology of discontinuity curves (0, 1, 2).
    int min_chart_bnd_vertices{0};  // With strict_sharp 2, keep at least this number of boundary vertices per chart.
    bool dihallow{false};           // Penalize but allow bad dihedral angles.
    bool keepglobalv{false};        // Do not remove vertices tagged global.
    // Optimize the position, colors, and normals of the kept vertex; not while recording, nor with minaps or
    // strict_sharp >= 2.
    bool fit{false};
    bool minaps{false};      // Use appearance-preserving simplification instead of the quadric error metric.
    float aps_bnd_fac{3.f};  // With minaps, the factor on the displacement of a removed boundary vertex.
    int verb{1};             // 0: quiet; 1: progress and summary; 2: also each sweep and the final attribute weights.
  };

  struct CollapseCost {
    Vec2<int> vertices;  // The vertices of the edge.
    float cost;          // BIGFLOAT if the collapse is illegal.
  };

  // Take the mesh, recording the largest side of its bounding box, its diagonal, and its area.
  explicit MeshSimplifier(WorkMesh&& mesh);
  ~MeshSimplifier();
  // Simplify the mesh until it has <= options.nfaces or <= options.nvertices faces or vertices, or would exceed
  // options.maxqemdist, or no collapse is legal.
  void simplify(const Options& options);
  // Start recording the collapses; the current mesh becomes the full mesh of the progressive mesh.
  void start_recording();
  [[nodiscard]] bool recording() const { return _recorder != nullptr; }
  [[nodiscard]] const WorkMesh& mesh() const { return _mesh; }
  // Returns the cost of the collapse of each canonical edge of the current mesh (each interior edge once, from its
  // lower-indexed face), with the attribute weights of the current mesh (for testing).
  [[nodiscard]] Array<CollapseCost> collapse_costs(const Options& options) const;
  // Returns the original ids of the vertices of the progressive mesh, in its vertex order: those of the current
  // (base) mesh, then those created by the vsplits (none if not recording).
  [[nodiscard]] Array<int> pm_original_ids() const;
  void finalize_pm();                     // End the recording; no simplify() may follow.
  void write_pm(std::ostream& os) const;  // Write the progressive mesh, after finalize_pm().
  void make_pmesh(PMesh& pmesh) const;    // Fill the (empty) progressive mesh, after finalize_pm().

 private:
  WorkMesh _mesh;
  float _diam;               // The largest side of the bounding box of the mesh given to the constructor.
  double _diagonal;          // The length of the diagonal of that bounding box.
  double _area{0.};          // The area of that mesh.
  double _distance_sum{0.};  // The sum of EcolResult::distance_sum over all the collapses.
  unique_ptr<PmRecorder> _recorder;
  bool _finalized{false};
  AWMesh _base_mesh;  // Set by finalize_pm().
  PMeshInfo _pminfo;  // Set by finalize_pm().
};

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_MESHSIMPLIFIER_H_
