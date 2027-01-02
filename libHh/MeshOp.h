// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_MESHOP_H_
#define MESH_PROCESSING_LIBHH_MESHOP_H_

#include "libHh/GMesh.h"
#include "libHh/Map.h"
#include "libHh/Polygon.h"
#include "libHh/Queue.h"
#include "libHh/Set.h"
#include "libHh/Stat.h"

namespace hh {

// *** Misc

// Given a mesh boundary edge, follow the boundary to construct a closed loop of edges.
[[nodiscard]] Queue<Edge> gather_boundary(const Mesh& mesh, Edge e);

// Given a mesh face, find all faces connected through Face-Edge-Face connections.
[[nodiscard]] Set<Face> gather_component(const Mesh& mesh, Face f);

// Given a mesh face, find all faces connected through vertices (at least as large as gather_component).
[[nodiscard]] Set<Face> gather_component_v(const Mesh& mesh, Face f);

// Gather all connected components (connected through Face-Edge-Face), in order of increasing size.
[[nodiscard]] Array<Array<Face>> gather_components(const Mesh& mesh);

// Returns statistics on the number of edges in each gather_boundary() loop.
[[nodiscard]] Stat mesh_stat_boundaries(const Mesh& mesh);

// Returns statistics on the number of faces in each gather_component() group.
[[nodiscard]] Stat mesh_stat_components(const Mesh& mesh);

// Returns the genus value (accounting for the number of components and boundaries, and ignoring isolated vertices).
[[nodiscard]] float mesh_genus(const Mesh& mesh);

// Returns a string giving the basic topological characteristics of the mesh.  Its number of vertices includes any
// isolated vertices, but its genus ignores them.
[[nodiscard]] string mesh_genus_string(const Mesh& mesh);

// Returns a color (with components in [.3, 1.]) that identifies a material or chart; it is never close to gray,
// which would suggest an uncolored surface.
[[nodiscard]] Vec3<float> matid_color(int matid);

// For faces with > 3 sides, find a good triangulation of the vertices.
// Returns success (the triangulation may fail if some edges already exist).
[[nodiscard]] bool triangulate_face(GMesh& mesh, Face f);

struct FairTriangulateOptions {
  bool refine{true};  // Refine the triangulation to the density of the surrounding mesh (step 2 below).
  bool fair{true};    // Fair the new vertices (step 3 below).
  float density_factor{1.41421356f};  // Liepa's alpha (sqrt(2)): a larger value splits more, giving smaller triangles.
  float size_growth{.25f};            // Slope of the desired edge length versus the distance from the loop (step 2).
  float rim_weight{1.f};              // From 1 (smooth across the loop) to 0 (membrane, like a soap film), in step 3.
  int max_dp_vertices{1000};          // For a larger loop, step 1 is just a fan around a new center vertex.
};

struct FairTriangulateResult {
  bool success{false};
  Array<Face> new_faces;
  Array<Vertex> new_vertices;  // Those not on the loop of f.
};

// Replace the polygonal face f (e.g., a hole closed by Filtermesh -fillholes) by a refined and faired
// triangulation, following the hole-filling method of Liepa, "Filling holes in meshes", SGP 2003:
// (1) a triangulation of its vertex loop that minimizes the largest dihedral angle (including the angles with the
//     adjacent mesh faces across its edges) and then the total area, found by dynamic programming in O(n^3) time
//     (for a loop of more than options.max_dp_vertices vertices, a fan around a new center vertex instead);
// (2) a refinement that splits each triangle larger than the local density (the desired edge length: at the loop
//     vertices, the mean length of their mesh edges, which increases inward at the rate options.size_growth, so
//     that the interior of a large hole gets few, large triangles; or, if that is 0, interpolated inward as in the
//     paper), alternated with edge swaps toward a Delaunay triangulation;
// (3) a fairing of the new vertices, with the loop vertices and their outer neighbors fixed: the thin-plate
//     (bi-Laplacian) energy, i.e., a spring from each vertex to the weighted mean of its neighbors (with cotangent
//     weights, and a stiffness that accounts for the varying density of the vertices).  The springs of the loop
//     vertices, scaled by options.rim_weight, make the patch continue the slope of the surrounding surface.  If
//     options.rim_weight is 0, or if a loop vertex lies on the mesh boundary, these springs are omitted.  Then
//     (and only then) the result is that of the membrane (Laplacian) energy, i.e., of springs along the edges,
//     since each new vertex can settle exactly at the weighted mean of its neighbors.
// The new faces get the string of f, and their corners at the loop vertices the strings of the corners of f;
// the new vertices get normals (from the final geometry) if the loop vertices have normals.
// Fails (leaving f unchanged) if every triangulation would create an edge already present in the mesh.
[[nodiscard]] FairTriangulateResult fair_triangulate_face(GMesh& mesh, Face f,
                                                          const FairTriangulateOptions& options = {});

// Returns the cosine of the signed angle away from "flatness" (== the exterior angle).
// Range -1.f .. 1.f  (1.f if flat, -1.f if foldover inwards/outwards)  (or -2.f if a triangle is degenerate).
// For non-triangles, looks at average of immediate neighbors on either side.
[[nodiscard]] float edge_dihedral_angle_cos(const GMesh& mesh, Edge e);

// Returns the angle from -TAU / 2 to TAU / 2 (negative is concave), or -10.f if degenerate.
// (== exterior angle)  (cos(signed_dihedral_angle()) == dihedral_angle_cos()).
[[nodiscard]] float edge_signed_dihedral_angle(const GMesh& mesh, Edge e);

// Must be a nice interior vertex.
[[nodiscard]] float vertex_solid_angle(const GMesh& mesh, Vertex v);

// Returns a criterion for the edge e that is low if the edge should be collapsed: the product of the edge length
// with the smallest inscribed radius of the two adjacent faces (its dimension is area).  The collapse moves the
// kept vertex to the position ii (2: vertex1, 0: vertex2, 1: the midpoint).  It returns BIGFLOAT if the collapse
// would flip the normal of a remaining face or make a nondegenerate one degenerate (a zero inscribed radius).
[[nodiscard]] float collapse_edge_inscribed_criterion(const GMesh& mesh, Edge e, int ii);

// Returns the change in volume, with a penalty for bad dihedral angles.
[[nodiscard]] float collapse_edge_volume_criterion(const GMesh& mesh, Edge e);

// Returns the memoryless QEM, with a penalty for bad dihedral angles.
[[nodiscard]] float collapse_edge_qem_criterion(const GMesh& mesh, Edge e);

// Fill the one or more holes associated with the boundary loop containing erep.  Returns the new multisided faces.
Set<Face> mesh_remove_boundary(GMesh& mesh, Edge erep);

// Apply vertex splits such that no vertex has valence > max_valence.
void split_valence(GMesh& mesh, int max_valence);

// *** Retriangulate

using EDGEF = bool (*)(const GMesh& m, Edge e);

// For all Mesh Edge e,
//  if dihedral angle cos of faces both before and after is > mincos, and if (fdoswap(e)) then
//    call fdel(e), swap the edge, and call fadd(newedge).
// Consider all affect edges again.
// Returns the number of edges swapped.
int retriangulate_all(GMesh& mesh, float mincos, EDGEF fdoswap, EDGEF fdel = nullptr, EDGEF fadd = nullptr);

// Consider only Edge e and recursively, all affected edges.  (e cannot be boundary edge!)
// Returns the number of edges swapped.
int retriangulate_from_edge(GMesh& mesh, Edge e, float mincos, EDGEF fdoswap, EDGEF fdel = nullptr,
                            EDGEF fadd = nullptr);

// Consider swapping Edge e. (e cannot be boundary edge!)
// Returns the number of edges swapped (0 or 1).
int retriangulate_one_edge(GMesh& mesh, Edge e, float mincos, EDGEF fdoswap, EDGEF fdel = nullptr,
                           EDGEF fadd = nullptr);

// Two EDGEF functions to determine which edges to swap in retriangulate functions above.
[[nodiscard]] bool circum_radius_swap_criterion(const GMesh& mesh, Edge e);
[[nodiscard]] bool diagonal_distance_swap_criterion(const GMesh& mesh, Edge e);

// *** Normal estimation

// Compute the normal(s) of the corners of faces around vertex v; output into vnors.
// Normals are obtained as follows:
//  EType::unspecified: look at environment variables to pick scheme
//  EType::angle: sum normals of adjacent faces, weighted by subtended angle
//  EType::sum: sum normals of adjacent faces
//  EType::area: sum normals of adjacent faces, weighted by area of faces
//  EType::sloan: sum normals of adjacent faces, weighted by inverse squared area
//  EType::subdiv: from the limit surface of the SIG94 piecewise smooth scheme
// If string(v) contains normal information, use that instead.
class Vnors {
 public:
  enum class EType { unspecified, angle, sum, area, sloan, subdiv };
  Vnors(const GMesh& mesh, Vertex v, EType nortype = EType::unspecified);
  [[nodiscard]] bool is_unique() const { return !_mfnor; }
  [[nodiscard]] const Vector& unique_nor() const { return ASSERTX(is_unique()), _nor; }
  [[nodiscard]] const Vector& face_nor(Face f) const { return ASSERTX(!is_unique()), _mfnor->get(f); }
  [[nodiscard]] const Vector& get_nor(Face f) const { return _mfnor ? _mfnor->get(f) : _nor; }  // In any case.

 private:
  unique_ptr<Map<Face, Vector>> _mfnor;  // If !_mfnor, the unique normal is stored in _nor.
  Vector _nor{};
};

// *** Projection onto mesh

// If fast is true and point p projects within interior of face and edges of face are not sharp,
//   do not consider neighboring faces.
float project_point_neighborhood(const GMesh& mesh, const Point& p, Face& pf, Bary& ret_bary, Point& ret_clp,
                                 bool fast);

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_MESHOP_H_
