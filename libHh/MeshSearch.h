// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_MESHSEARCH_H_
#define MESH_PROCESSING_LIBHH_MESHSEARCH_H_

#include "libHh/TriangleBvh.h"

#if 0
{
  const MeshSearch mesh_search(mesh, {.allow_local_project = true});
  Face hint_f = nullptr;
  const auto [f, bary, clp, d2] = mesh_search.search(p, hint_f);
}
#endif

namespace hh {

// Construct a spatial data structure from a mesh, to enable fast closest-point queries from arbitrary points.
// Optionally (allow_local_project), tries to speed up the search for points on the surface by walking over the mesh
// from a hint face; otherwise, the hint face is ignored.  The global search uses a TriangleBvh.
class MeshSearch {
 public:
  struct Options {
    bool allow_local_project{false};        // First try walking over the mesh from the hint face.
    bool allow_internal_boundaries{false};  // If the walk hits a mesh boundary, search globally; else fail.
    bool allow_off_surface{false};  // Let the walk end at the closest point of a face even if p is off the surface.
    float max_dis{1e15f};           // Maximum distance in the global search; beyond it, the resulting face is nullptr.
    bool gnomonic_search_warn_no_opp_face{true};  // In search_on_sphere(), warn upon reaching a mesh boundary.
  };
  explicit MeshSearch(const GMesh& mesh, Options options);

  struct Result {
    Face f;
    Bary bary;
    Point clp;
    float d2;
  };
  [[nodiscard]] Result search(const Point& p, Face hint_f) const;

  struct ResultOnSphere {
    Face f;
    Bary bary;
  };
  [[nodiscard]] ResultOnSphere search_on_sphere(const Point& p, Face hint_f, const Point* final_p = nullptr) const;

  // Find the first intersection of the segment (p1, p2) with the mesh, i.e., the one closest to p1 (watertight).
  [[nodiscard]] TriangleBvh::SegmentResult first_along_segment(const Point& p1, const Point& p2) const {
    return _bvh.first_along_segment(p1, p2);
  }

  [[nodiscard]] const GMesh& mesh() const { return _mesh; }

 private:
  const GMesh& _mesh;
  Options _options;
  float _local_scale{0.f};  // For allow_local_project, the scale of the mesh bbox in a small unit cube (tolerances).
  TriangleBvh _bvh;
};

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_MESHSEARCH_H_
