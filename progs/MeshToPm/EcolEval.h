// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_ECOLEVAL_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_ECOLEVAL_H_

#include "libHh/Array.h"
#include "progs/MeshToPm/MeshSimplifier.h"
#include "progs/MeshToPm/WorkMesh.h"

namespace hh {

constexpr float k_offset_cost = 1e-10f;  // Added to the cost of each edge collapse, as in MeshSimplify.

// What evaluate_ecol() derives from the mesh rather than from the options; MeshSimplifier sets it at each sweep.
struct EcolContext {
  float diam{0.f};  // The largest side of the bounding box of the mesh given to MeshSimplifier.
  // The weights of the attributes as fractions of diam, resolved for the current mesh.
  float colfac{0.f};
  float norfac{0.f};
  float facenorfac{0.f};
  // With min_chart_bnd_vertices: the number of boundary vertices of each chart (material).
  const Array<int>* chart_num_boundary_vertices{nullptr};
};

// A legal edge collapse: the vertex vt merges into vs.
struct EcolConfig {
  Point new_point;                     // New position of vs; same as its old position unless "fit".
  int ii{2};                           // As in Vsplit; always 2 (a recorded collapse keeps the position of vs).
  int vs{-1}, vt{-1}, vl{-1}, vr{-1};  // Here vr == -1 on a boundary edge.
  int fl{-1}, fr{-1};                  // fl = (vs, vt, vl); fr = (vs, vr, vt), or -1 on a boundary edge.
  // The new wedge of each corner (3 * f + j) of the faces adjacent to vs or vt other than fl and fr, as assigned
  // by MeshSimplify's replace_wi(); it is a wedge of vs or of vt.
  InlinedArray<std::pair<int, int>, 24> corner_wedges;
  // The new attributes of the wedges that the corners of corner_wedges refer to.
  InlinedArray<std::pair<int, PmWedgeAttrib>, 4> wedge_attribs;
};

struct EcolResult {
  float cost{BIGFLOAT};     // BIGFLOAT if the collapse is illegal.
  double distance_sum{0.};  // Sum over the affected faces of the area times the squared distance from plane to vs.
  EcolConfig config;        // Defined if cost < BIGFLOAT.
};

// Evaluate the collapse of edge e, as MeshSimplify's try_ecol() does with "-minqem -vsgeom", or if options.fit,
// with "-minqem -fit_colors 1 -fit_normals 1".
[[nodiscard]] EcolResult evaluate_ecol(const WorkMesh& mesh, EdgeHandle e, const MeshSimplifier::Options& options,
                                       const EcolContext& context);

// The hh99 quadric of the face with corner vectors p0, p1, p2 (in R^n, n = 3, 6, or 9: a position followed by
// attributes), evaluated at x, as Qem<double, n>::set_distance_hh99() and evaluate() compute it: the squared
// distance of the position from the face plane plus, for each attribute, the squared difference from its linear
// interpolation over the plane.  Computed in double, and unweighted.
[[nodiscard]] double hh99_face_distance2(CArrayView<float> p0, CArrayView<float> p1, CArrayView<float> p2,
                                         CArrayView<float> x);

// Returns true if edge e is a boundary edge, separates different materials, or has a wedge discontinuity.
[[nodiscard]] bool edge_sharp(const WorkMesh& mesh, EdgeHandle e);

// Returns the charts (materials) whose boundary contains vertex v, i.e., all its adjacent charts if it is adjacent
// to two or more charts or if it lies on the mesh boundary.
[[nodiscard]] InlinedArray<int, 8> charts_with_boundary_vertex(const WorkMesh& mesh, int v);

// Returns true if face f and its neighbors (-1 if absent) have a legal configuration of materials, as in
// MeshSimplify's strict_mat_neighbors().
[[nodiscard]] bool strict_mat_neighbors(const WorkMesh& mesh, int f, const Vec3<int>& fnei);

// Returns the number of sharp edges adjacent to vertex v.
[[nodiscard]] int vertex_num_sharp_edges(const WorkMesh& mesh, int v);

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_ECOLEVAL_H_
