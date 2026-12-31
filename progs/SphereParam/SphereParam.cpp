// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "PlyEditor.h"
#include "SphereMapper.h"
#include "libHh/Args.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"
#include "libHh/MeshSearch.h"
#include "libHh/PMesh.h"
#include "libHh/PlyMesh.h"
#include "libHh/PlyMeshOp.h"
#include "libHh/Set.h"
#include "libHh/Timer.h"
using namespace hh;

namespace {

string original_mesh;
string original_indices;
bool keep_uv = false;
bool toply = false;  // Write the mesh output as a binary ply file rather than a mesh file.

GMesh mesh_uv;
Map<Corner, Uv> map_c_uv;  // From a sparse set of corners in mesh_uv to Uv coordinates.

// Read a rotation frame from the specified filename and snap its axes to the canonical axes.
Frame get_rotate_frame(const string& rotate_s3d) {
  if (rotate_s3d == "") return Frame::identity();

  RFile fi(rotate_s3d);
  for (string line; fi().peek() == '#';) assertx(my_getline(fi(), line));
  const ObjectFrame object_frame = FrameIO::read(fi()).value();
  Frame frame = object_frame.frame;
  assertw(mag(cross(frame.v(0), frame.v(1)) - frame.v(2)) < 1e-4f);
  frame = ~frame;

  // Snap the frame axes to the nearest canonical axes.
  for_int(i, 3) {
    Vec3<float>& vec = frame.v(i);
    const int axis = arg_max(abs(vec));
    vec = thrice(0.f).with(axis, sign(vec[axis]));
  }

  frame.p() = Point(0.f, 0.f, 0.f);
  return frame;
}

// Returns the vertices of a unit-radius tetrahedron centered at the origin.
Vec4<Point> create_regular_tetrahedron() {
  // Create an initial tetrahedron with its first three vertices on the plane z = 0.
  const Vec4<Point> tetrav0 = V(Point(-1.f / sqrt(3.f), 0.f, 0.f), Point(sqrt(3.f) / 6.f, +.5f, 0.f),
                                Point(sqrt(3.f) / 6.f, -.5f, 0.f), Point(0.f, 0.f, sqrt(6.f) / 3));
  const Point center0 = tetrav0[3] / 4.f;
  assertx(dist(mean(tetrav0), center0) < 1e-6f);

  // Produce a final tetrahedron translated such that its centroid is at the origin.
  Vec4<Point> tetrav;
  for_int(i, 4) tetrav[i] = normalized(tetrav0[i] - center0);
  return tetrav;
}

// Create the spherical parameterization for the current `pmi` mesh (presumably the base mesh).
Array<Point> get_base_sphmap(const PMeshIter& pmi, const string& base_param_scheme, const string& mesh_for_base) {
  Array<Point> base_sphmap(pmi._vertices.num());

  if (base_param_scheme == "tetra") {  // Initialize the spherical map using a regular tetrahedron.
    assertx(pmi._vertices.num() == 4 && pmi._faces.num() == 4);
    const Vec4<Point> tetrav = create_regular_tetrahedron();
    const int f0 = 0;
    const int v0 = pmi.face_vertices(f0)[0];
    int i = 0;
    base_sphmap[v0] = tetrav[i++];
    for (const auto [vv, unused_ff] : pmi.ccw_vertices(v0, f0)) base_sphmap[vv] = tetrav[i++];

  } else if (base_param_scheme == "projection") {  // Use spherical projection.
    Array<Point> points;
    points.reserve(pmi._vertices.num());
    for_int(v, pmi._vertices.num()) points.push(pmi._vertices[v].attrib.point);
    const Point center = mean(points);
    for_int(v, pmi._vertices.num()) base_sphmap[v] = normalized(points[v] - center);

  } else if (base_param_scheme == "uv") {  // Use the PMesh uv (lon, lat) values.
    for_int(w, pmi._wedges.num()) {
      const Uv lonlat = pmi._wedges[w].attrib.uv;
      const Point sph = sph_from_lonlat(lonlat);
      const int v = pmi._wedges[w].vertex;
      base_sphmap[v] = sph;
    }

  } else if (base_param_scheme == "coord") {  // Use the mesh vertex positions, which must be on the sphere.
    for_int(w, pmi._wedges.num()) {
      const int v = pmi._wedges[w].vertex;
      base_sphmap[v] = pmi._vertices[v].attrib.point;
      assertx(is_unit(base_sphmap[v]));
    }

  } else if (base_param_scheme == "mesh") {  // Use the 'sph' keys in the mesh file named by mesh_for_base.
    assertx(mesh_for_base != "");
    RFile fi2(mesh_for_base);
    showff("Header information from %s:\n", mesh_for_base.c_str());
    GMeshInput input(fi2());
    GMesh mesh;
    input.read(mesh);
    assertx(mesh.num_vertices() == pmi._vertices.num());
    for (Vertex v : mesh.vertices()) {
      const int vi = mesh.vertex_id(v) - 1;
      assertx(vi < mesh.num_vertices());
      assertx(parse_key_vec(mesh.get_string(v), "sph", base_sphmap[vi]));
      base_sphmap[vi] = normalized(base_sphmap[vi]);
    }

  } else {
    assertnever("The parameter base_param_scheme '" + base_param_scheme + "' is unrecognized.");
  }
  return base_sphmap;
}

// *** Mesh output

constexpr int k_axis0 = 0;  // Axis whose zero value defines the plane of the prime meridian.
constexpr int k_axis1 = 1;  // Axis whose positive range defines the halfspace containing the prime meridian.
constexpr int k_axis2 = 2;  // Axis whose extreme values define the two poles.

// Introduce a vertex exactly at each pole, and give each of its corners a separate longitude.
constexpr bool k_split_at_poles = true;

// Attempt to repair the faces that are inverted in the uv parameterization (lon-lat or through the -uv_map domain),
// by relaxing vertices and by splitting edges; see the section introducing class UvFaceRepair.
constexpr bool k_repair_inverted_uv_faces = true;

constexpr float k_uv_undefined = -1.f;

HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, Uv, v_uv);  // For mesh_uv.

// The mesh to output, with a point on the sphere for each vertex.
struct SphMesh {
  PlyEditor edit;
  Array<Point> sph;
  [[nodiscard]] Vec3<Point> triangle_sphs(int f) const {
    return transformed(edit.triangle_vertices(f), [&](int v) { return sph[v]; });
  }
  // Split the edge of half-edge k at the point sph_new of its arc; returns the new vertex.
  int split_edge(int k, const Point& sph_new) {
    const Point& sph1 = sph[edit.vertex(k)];
    const Point& sph2 = sph[edit.dest_vertex(k)];
    const float frac1 = angle_between_unit_vectors(sph_new, sph2) / angle_between_unit_vectors(sph1, sph2);
    const int v = edit.split_edge(k, frac1);
    assertx(v == sph.num());
    sph.push(sph_new);
    return v;
  }
};

// Returns the normalized vector with its near-zero coordinates snapped to zero, e.g. to place a split point
// exactly on a splitting plane.  Unlike snap_coordinates(), it does not snap each coordinate near +-1, because a
// unit vector whose coordinate is within 1e-6 of 1 may still lie 1.4e-3 radians from that axis; the snap would
// move the point off the sphere and, in the lon-lat parameterization, onto the pole.  We divide by the length
// rather than multiply by its reciprocal (as normalized() does), so that a vector whose two other coordinates are
// negligible becomes exactly the axis point +-1.
Point snap_normalized(const Vector& vec) {
  const float len = assertx(mag(vec));
  return transformed(vec / len, [](float e) { return abs(e) < 1e-6f ? 0.f : e; });
}

// Collapse the edges of (nearly) zero length on the sphere that are adjacent to the new vertices, keeping these.
void collapse_zero_param_length_edges(SphMesh& mesh, CArrayView<int> new_vertices) {
  PlyEditor& edit = mesh.edit;
  for (const int v : new_vertices) {
    for (;;) {
      if (edit.is_removed_vertex(v)) break;  // Collapsed into another new vertex.
      int best_k = -1;                       // The candidate whose other vertex has the smallest index.
      for (const int k : edit.corners(v)) {
        const int v2 = edit.dest_vertex(k);
        if (dist(mesh.sph[v], mesh.sph[v2]) < 1e-5f && (best_k < 0 || v2 < edit.dest_vertex(best_k)) &&
            edit.legal_edge_collapse(k))
          best_k = k;
      }
      if (best_k < 0) break;
      edit.collapse_edge(best_k);
    }
  }
}

// Returns the point where the arc of half-edge k crosses the plane in which the coordinate axis is zero.
Point arc_crossing(const SphMesh& mesh, int k, int axis) {
  const Point& sph1 = mesh.sph[mesh.edit.vertex(k)];
  const Point& sph2 = mesh.sph[mesh.edit.dest_vertex(k)];
  const float sph1_weight = sph2[axis] / (sph2[axis] - sph1[axis]);
  return snap_normalized(interp(sph1, sph2, sph1_weight));
}

// Returns true if the two values lie strictly on opposite sides of zero.
bool straddles_zero(float a, float b) {
  constexpr float eps = 1e-5f;
  return (a < -eps && b > eps) || (b < -eps && a > eps);
}

// Split some `mesh` edges (by adding new vertices) such that no triangle face straddles the prime meridian.
void split_mesh_along_prime_meridian(SphMesh& mesh) {
  PlyEditor& edit = mesh.edit;
  Array<int> new_vertices;

  // Split the mesh edges on faces overlapping the zero meridian (along the plane x = 0, in halfspace y > 0).
  const float eps = 1e-5f;
  for (int f = 0; f < edit.num_faces(); f++) {  // Note that each split appends faces, which are visited later.
    if (edit.is_removed_face(f)) continue;
    const Bbox bbox{mesh.triangle_sphs(f)};
    const bool face_overlaps_meridian = bbox[0, k_axis0] < -eps && bbox[1, k_axis0] > eps && bbox[1, k_axis1] > eps;
    if (!face_overlaps_meridian) continue;
    for_int(j, 3) {
      const int k = edit.canonical_half_edge(3 * f + j);
      if (!straddles_zero(mesh.sph[edit.vertex(k)][k_axis0], mesh.sph[edit.dest_vertex(k)][k_axis0])) continue;
      new_vertices.push(mesh.split_edge(k, arc_crossing(mesh, k, k_axis0)));
      break;
    }
  }

  if (k_split_at_poles) {
    // The splitting above usually leaves each pole in the interior of an edge whose two endpoints lie in the plane
    // x = 0 and straddle y = 0.  We split that edge to obtain a vertex exactly at the pole, so that
    // write_parameterized_ply_mesh() can assign a separate longitude to each of its corners.
    for_int(i, 2) {
      const float pole_z = i == 0 ? 1.f : -1.f;
      const Point pole(0.f, 0.f, pole_z);
      // However, one of those splits may instead have landed a vertex on the pole itself, in which case no edge
      // straddles y = 0 there.  We just snap that vertex to the pole, as no further split is needed.
      int pole_vertex = -1;
      for_int(v, edit.num_vertices()) {
        const Point& sph = mesh.sph[v];
        if (!(abs(sph[k_axis0]) < eps && abs(sph[k_axis1]) < eps && sph[k_axis2] * pole_z > 0.f)) continue;
        if (pole_vertex < 0 || dist2(sph, pole) < dist2(mesh.sph[pole_vertex], pole)) pole_vertex = v;
      }
      if (pole_vertex >= 0) {
        mesh.sph[pole_vertex] = pole;  // The vertex is at the pole, up to rounding.
        continue;
      }
      int pole_edge = -1;
      for_int(k, edit.num_faces() * 3) {
        if (edit.is_removed_face(PlyEditor::face(k)) || edit.canonical_half_edge(k) != k) continue;
        const Point& sph1 = mesh.sph[edit.vertex(k)];
        const Point& sph2 = mesh.sph[edit.dest_vertex(k)];
        const bool in_meridian_plane = abs(sph1[k_axis0]) < eps && abs(sph2[k_axis0]) < eps;
        const bool in_pole_hemisphere = sph1[k_axis2] * pole_z > 0.f && sph2[k_axis2] * pole_z > 0.f;
        if (in_meridian_plane && in_pole_hemisphere && straddles_zero(sph1[k_axis1], sph2[k_axis1])) {
          assertx(pole_edge < 0);  // Two edges could both pass through the pole only if they overlapped.
          pole_edge = k;
        }
      }
      if (!assertw(pole_edge >= 0)) continue;  // The pole does not lie in the interior of any edge.
      const int v = mesh.split_edge(pole_edge, arc_crossing(mesh, pole_edge, k_axis1));
      new_vertices.push(v);
      assertx(dist(mesh.sph[v], pole) < 1e-3f);
      mesh.sph[v] = pole;  // The split point is the pole, up to rounding.
    }
  }

  collapse_zero_param_length_edges(mesh, new_vertices);
}

// Split the mesh edges that cross any of the three coordinate planes, i.e., the edges of the spherical octahedron.
void split_mesh_along_octa(SphMesh& mesh) {
  PlyEditor& edit = mesh.edit;
  Array<int> new_vertices;
  for_int(axis, 3) {
    for (int k = 0; k < edit.num_faces() * 3; k++) {  // Note that each split appends faces, which are visited later.
      if (edit.is_removed_face(PlyEditor::face(k)) || edit.canonical_half_edge(k) != k) continue;
      if (!straddles_zero(mesh.sph[edit.vertex(k)][axis], mesh.sph[edit.dest_vertex(k)][axis])) continue;
      new_vertices.push(mesh.split_edge(k, arc_crossing(mesh, k, axis)));
    }
  }
  collapse_zero_param_length_edges(mesh, new_vertices);
}

bool at_a_pole(const Point& sph) { return k_split_at_poles && sph[k_axis0] == 0.f && sph[k_axis1] == 0.f; }

bool near_prime_meridian(const Point& sph) { return abs(sph[k_axis0]) < 1e-5f && sph[k_axis1] > -1e-5f; }

// Returns true if the vertex needs a separate lon-lat uv on each of its corners: on the prime meridian the two
// sides of the cut get the extreme longitudes, and at a pole the longitude is undefined.
bool needs_multiple_lonlat_uv(const Point& sph) { return at_a_pole(sph) || near_prime_meridian(sph); }

// Returns the lon-lat uv of a corner, which differs from the uv of its vertex where needs_multiple_lonlat_uv().
Uv corner_lonlat_uv(const SphMesh& mesh, int k) {
  const int v = mesh.edit.vertex(k);
  const Point& sph = mesh.sph[v];
  const Uv lonlat = lonlat_from_sph(sph);
  const float lon = [&] {
    if (!needs_multiple_lonlat_uv(sph)) return lonlat[0];
    const int f = PlyEditor::face(k);
    if (at_a_pole(sph)) {
      // The longitude is undefined at a pole, so we give each corner the longitude of the midpoint of its face's
      // opposite edge, and give the two corners adjacent to the prime meridian the extreme longitudes 0 and 1.
      // Consequently the fan of polar faces leaves undefined gaps in the uv domain near the pole.
      Vector sum{};
      bool adjacent_to_meridian = false;
      for (const int vv : mesh.edit.triangle_vertices(f)) {
        if (vv == v) continue;
        sum += mesh.sph[vv];
        if (near_prime_meridian(mesh.sph[vv])) adjacent_to_meridian = true;
      }
      return adjacent_to_meridian ? (sum[k_axis0] < 0.f ? 0.f : 1.f) : lonlat_from_sph(normalized(sum))[0];
    }
    // The vertex lies on the prime meridian; tweak its texture coordinates for correct rendering, assuming that
    // split_mesh_along_prime_meridian() has been called, by giving each side of the cut an extreme longitude.
    return mean(mesh.triangle_sphs(f))[k_axis0] < 0.f ? 0.f : 1.f;
  }();
  return Uv(lon, lonlat[1]);
}

// Returns true if the spherical triangle is properly oriented, seen from outside the sphere, and not degenerate.
bool sph_triangle_is_positive(const Vec3<Point>& sphs) {
  return signed_spherical_triangle_area(sphs[0], sphs[1], sphs[2]) > 0.f;
}

Uv snap_uv(Uv uv) {
  for_int(c, 2) if (abs(uv[c]) < 1e-8f) uv[c] = 0.f;
  return uv;
}

template <int n> Vec<float, n> normalized_double(const Vec<float, n>& vec) {
  const double val = assertx(mag<double>(vec));
  return vec / float(val);
}

// Returns the uv of a point in the domain map mesh_uv (from the -uv_map file), which maps the sphere onto the
// image of a polyhedral domain.  The hint_f is the face of mesh_uv from which to start the search, and is updated.
Uv domain_uv(const MeshSearch& mesh_search, const Point& sph, Face& hint_f) {
  const auto [f, bary] = mesh_search.search_on_sphere(sph, hint_f);
  hint_f = f;
  const Vec3<Uv> uvs = transformed(mesh_uv.triangle_corners(f), [&](Corner c) {
    Vertex v = mesh_uv.corner_vertex(c);
    return v_uv(v)[0] != k_uv_undefined ? v_uv(v) : map_c_uv.get(c);
  });
  return snap_uv(interp(uvs, bary));
}

// Returns true if the point lies on a cut of the domain map (as split by split_mesh_along_octa()), where its
// vertex needs a separate uv on each of its corners.
bool on_domain_cut(const Point& sph) { return (abs(sph[1]) < 1e-5f || abs(sph[2]) < 1e-5f) && sph[0] > -1e-5f; }

// Returns the uv of a corner of the mesh whose vertex is on a cut of the domain map.
Uv domain_corner_uv(const SphMesh& mesh, int k, const MeshSearch& mesh_search, Face& hint_f) {
  // It is important that we identify the face of mesh_uv that is on the correct side of the cut.  To this end, we
  // first search using the mesh face centroid (which is guaranteed to not be on the cut), then we refine the
  // search while avoiding crossing the parametric discontinuity.
  const Point sph_face_center = normalized_double(mean(mesh.triangle_sphs(PlyEditor::face(k))));
  const auto [f, bary] = mesh_search.search_on_sphere(sph_face_center, hint_f, &mesh.sph[mesh.edit.vertex(k)]);
  hint_f = f;
  const Vec3<Uv> uvs = transformed(mesh_uv.triangle_corners(f), [&](Corner cc) {
    Vertex v = mesh_uv.corner_vertex(cc);
    return v_uv(v)[0] != k_uv_undefined ? v_uv(v) : map_c_uv.get(cc);
  });
  return snap_uv(interp(uvs, bary));
}

// *** Repair of the faces that are inverted in the uv parameterization
//
// The uv parameterization maps each vertex from its sph point, either to its longitude-latitude or (with -uv_map)
// through the domain map onto the image of a polyhedral domain.  Either map is curved, so the image of the
// great-circle arc of a face edge bows away from its straight uv chord.  Where it bows by more than the face
// itself extends, the third vertex falls between the arc's image and the chord, and the linear uv triangle through
// the three vertex uvs is reversed.  (The sph parameterization remains an embedding.)  For lon-lat, this happens
// where an arc bows poleward by more than the face extends in latitude; for the octaflat domain map, it happens to
// thin faces that span many domain faces where the map is strongly curved, e.g., near the octahedron vertices that
// map to the midpoints of the image borders.  The whole of this repair is best-effort: it lessens the inversion,
// usually to zero, and never worsens it.  It is self-contained in class UvFaceRepair, and setting
// k_repair_inverted_uv_faces to false removes it from the program entirely.  The file lonlat_inversion.svg in this
// directory illustrates the lon-lat case.

// A uv parameterization of the sphere, which assigns a uv to each point and, on its cuts, a separate uv to each
// corner.
struct UvMap {
  std::function<Uv(const Point& sph)> point_uv;                 // The uv of a point that is not on a cut.
  std::function<bool(const Point& sph)> on_cut;                 // Whether a point needs a uv for each corner.
  std::function<Uv(const SphMesh& mesh, int k)> cut_corner_uv;  // The uv of a corner whose vertex is on a cut.
};

// Repair of the faces of a mesh that are inverted in a uv parameterization of its "sph" points.
class UvFaceRepair {
 public:
  UvFaceRepair(SphMesh& mesh, const UvMap& uv_map, Array<Uv>& vertex_uv)
      : _mesh(mesh), _edit(mesh.edit), _uv_map(uv_map), _vertex_uv(vertex_uv) {}

  // Repair the faces that are inverted in the uv domain, first by relaxing vertices and then, for those that
  // remain, by splitting edges; a final relaxation addresses any face that the splitting itself left inverted.
  void repair() {
    HH_TIMER("_repair_inverted_uv");
    const int num_inverted = count_inverted_faces();
    if (!num_inverted) return;
    relax_vertices();
    split_edges();
    relax_vertices();
    showdf("Repair of the faces inverted in uv: %d -> %d\n", num_inverted, count_inverted_faces());
  }

 private:
  SphMesh& _mesh;
  PlyEditor& _edit;  // Same as _mesh.edit.
  const UvMap& _uv_map;
  Array<Uv>& _vertex_uv;  // The uv of each vertex not on a cut, updated with the vertices.

  // The extent to which some set of faces is inverted in the uv domain.
  struct Inversion {
    int num_faces{0};  // Number of inverted faces.
    float area{0.f};   // Total (positive) magnitude of their inverted areas.
    void enter(const Vec3<Uv>& uvs) {
      const float area2 = signed_area(uvs[0], uvs[1], uvs[2]);
      if (!(area2 > 0.f)) num_faces++, area += -area2;
    }
  };

  // Returns the uv of a corner; the uv of each vertex not on a cut is cached in _vertex_uv.
  [[nodiscard]] Uv corner_uv(int k) const {
    const int v = _edit.vertex(k);
    return _uv_map.on_cut(_mesh.sph[v]) ? _uv_map.cut_corner_uv(_mesh, k) : _vertex_uv[v];
  }

  // Returns the uv of the three corners of a face.
  [[nodiscard]] Vec3<Uv> face_uvs(int f) const {
    return V(corner_uv(3 * f + 0), corner_uv(3 * f + 1), corner_uv(3 * f + 2));
  }

  // Returns true if the face is inverted (or degenerate) in the uv domain.
  [[nodiscard]] bool face_is_inverted(int f) const {
    const Vec3<Uv> uvs = face_uvs(f);
    return !(signed_area(uvs[0], uvs[1], uvs[2]) > 0.f);
  }

  // Returns the number of faces that are inverted in the uv domain.
  [[nodiscard]] int count_inverted_faces() const {
    return narrow_cast<int>(ranges::count_if(range(_edit.num_faces()),
                                             [&](int f) { return !_edit.is_removed_face(f) && face_is_inverted(f); }));
  }

  // Sets the sph point of a vertex, and updates its cached uv.
  void set_sph(int v, const Point& sph) {
    _mesh.sph[v] = sph;
    if (!_uv_map.on_cut(sph)) _vertex_uv[v] = _uv_map.point_uv(sph);
  }

  // Returns true if `after` is an improvement over `before`.  We require a geometric decrease of the inverted area,
  // so that a sequence of such improvements terminates.
  [[nodiscard]] static bool is_lessened(const Inversion& after, const Inversion& before) {
    if (after.num_faces != before.num_faces) return after.num_faces < before.num_faces;
    return after.area < before.area * .99f;
  }

  // Returns the inversion, in the uv domain, of the faces incident to a vertex.
  [[nodiscard]] Inversion inversion_around_vertex(int v) const {
    Inversion inversion;
    for (const int k : _edit.corners(v)) inversion.enter(face_uvs(PlyEditor::face(k)));
    return inversion;
  }

  // Returns true if splitting the edge of k at the point sph_m (whose uv is uv_m) would lessen the inversion of
  // its adjacent faces, without creating a face that is flipped or degenerate on the sphere.  The split modifies
  // only the faces adjacent to that edge, so it cannot invert any other face, and the mesh inversion therefore
  // never increases.
  [[nodiscard]] bool split_is_an_improvement(int k, const Point& sph_m, const Uv& uv_m) const {
    Inversion before, after;
    for (const int f : {PlyEditor::face(k), PlyEditor::face(_edit.opp(k))}) {
      const Vec3<int> vertices = _edit.triangle_vertices(f);
      const Vec3<Uv> uvs = face_uvs(f);
      before.enter(uvs);
      for_int(i, 3) {  // The two sub-faces replace, in turn, each endpoint of the edge by the new vertex.
        if (vertices[i] != _edit.vertex(k) && vertices[i] != _edit.dest_vertex(k)) continue;
        Vec3<Uv> sub_uvs = uvs;
        sub_uvs[i] = uv_m;
        after.enter(sub_uvs);
        Vec3<Point> sub_sphs = _mesh.triangle_sphs(f);
        sub_sphs[i] = sph_m;
        if (!sph_triangle_is_positive(sub_sphs)) return false;
      }
    }
    return is_lessened(after, before);
  }

  // Move the sph coordinate of a vertex to lessen the inversion of its incident faces in the uv domain, keeping
  // those faces properly oriented on the sphere.  The move changes only the uv of the incident faces, so it cannot
  // invert any other face.  Returns true if the vertex was moved.
  bool relax_vertex(int v) {
    const Point sph_old = _mesh.sph[v];
    if (_uv_map.on_cut(sph_old)) return false;  // Its uv is constrained by the cut (or by the pole).
    const Uv uv_old = _vertex_uv[v];
    Inversion best = inversion_around_vertex(v);
    if (!best.num_faces) return false;
    float min_arc = BIGFLOAT;
    for (const int vv : _edit.neighbors(v)) min_arc = min(min_arc, angle_between_unit_vectors(sph_old, _mesh.sph[vv]));
    // Two orthonormal tangent directions at the vertex: toward the pole, and eastward along the parallel.
    // (A vertex at a pole is on a cut for both maps.)
    const Vector north = normalized(Vector(0.f, 0.f, 1.f) - sph_old[k_axis2] * sph_old);
    const Vector east = cross(north, sph_old);
    Point best_sph = sph_old;
    bool found = false;
    constexpr int k_num_directions = 8;
    for_int(i, k_num_directions) {
      const float angle = i * (TAU / k_num_directions);
      const Vector dir = std::cos(angle) * north + std::sin(angle) * east;
      // Ascending, so that (improvements being strict) the smallest sufficient displacement is the one retained.
      for (const float frac : {.03125f, .0625f, .125f, .25f, .5f}) {
        const Point sph_new = normalized(sph_old + (min_arc * frac) * dir);
        if (_uv_map.on_cut(sph_new)) continue;  // Do not move a vertex onto a cut (or onto a pole).
        set_sph(v, sph_new);
        const bool positive = ranges::all_of(_edit.corners(v), [&](int k) {
          return sph_triangle_is_positive(_mesh.triangle_sphs(PlyEditor::face(k)));
        });
        const Inversion after = positive ? inversion_around_vertex(v) : Inversion{};
        _mesh.sph[v] = sph_old, _vertex_uv[v] = uv_old;
        if (positive && is_lessened(after, best)) best = after, best_sph = sph_new, found = true;
      }
    }
    if (found) set_sph(v, best_sph);
    return found;
  }

  // Relax the vertices of the faces that are inverted.  Unlike an edge split, this adds no vertices, and it can
  // repair a face whose every candidate split merely hands the inversion to a neighbor; it does perturb the
  // spherical parameterization, though only locally and by a fraction of an edge.
  void relax_vertices() {
    constexpr int k_max_rounds = 20;
    for_int(round, k_max_rounds) {
      Set<int> visited;
      Array<int> candidates;  // In order of their first inverted face.
      for_int(f, _edit.num_faces()) {
        if (_edit.is_removed_face(f) || !face_is_inverted(f)) continue;
        for (const int v : _edit.triangle_vertices(f))
          if (visited.add(v)) candidates.push(v);
      }
      bool any_moved = false;
      for (const int v : candidates)
        if (relax_vertex(v)) any_moved = true;
      if (!any_moved) break;
    }
  }

  // Split an edge of each remaining inverted face at a point on its great-circle arc, which introduces the bow as
  // a new vertex.  Because the split also perturbs the face on the other side of the edge, we only perform a split
  // that is locally an improvement.
  void split_edges() {
    constexpr int k_max_rounds = 20;
    Array<int> new_vertices;
    for_int(round, k_max_rounds) {
      Set<int> modified;  // Faces already adjacent to a split in this round, whose uv is therefore not up to date.
      Array<int> edges_to_split;  // As half-edges.
      Array<Point> sph_split_points;
      for_int(f, _edit.num_faces()) {
        if (_edit.is_removed_face(f) || !face_is_inverted(f) || modified.contains(f)) continue;
        bool found = false;
        for_int(j, 3) {
          const int k = _edit.canonical_half_edge(3 * f + j);
          if (_edit.opp(k) < 0) continue;  // At a boundary.
          const Vec2<int> faces(PlyEditor::face(k), PlyEditor::face(_edit.opp(k)));
          if (ranges::any_of(faces, [&](int f2) { return modified.contains(f2); })) continue;
          const Point& sph1 = _mesh.sph[_edit.vertex(k)];
          const Point& sph2 = _mesh.sph[_edit.dest_vertex(k)];
          // The arc midpoint is the natural split point; we then try points progressively nearer the two ends.
          for (const float t : {.5f, .25f, .75f, .125f, .375f, .625f, .875f}) {
            const Point sph_m = normalized(interp(sph1, sph2, 1.f - t));
            // A split point on a cut (or at a pole) would need a separate uv on each of its corners.
            if (_uv_map.on_cut(sph_m)) continue;
            if (!split_is_an_improvement(k, sph_m, _uv_map.point_uv(sph_m))) continue;
            for (const int f2 : faces) modified.add(f2);
            edges_to_split.push(k);
            sph_split_points.push(sph_m);
            found = true;
            break;
          }
          if (found) break;
        }
      }
      if (edges_to_split.empty()) break;
      for_int(i, edges_to_split.num()) {
        new_vertices.push(_mesh.split_edge(edges_to_split[i], sph_split_points[i]));
        _vertex_uv.push(_uv_map.point_uv(sph_split_points[i]));
      }
    }
    collapse_zero_param_length_edges(_mesh, new_vertices);
  }
};

// Returns the uv parameterization by longitude and latitude.
UvMap get_lonlat_uv_map() {
  // Note the rendering challenges with lonlat parameterization: https://gamedev.stackexchange.com/a/197936.
  return {[](const Point& sph) { return lonlat_from_sph(sph); }, needs_multiple_lonlat_uv, corner_lonlat_uv};
}

// Returns the uv parameterization by the domain map mesh_uv.
UvMap get_domain_uv_map(const MeshSearch& mesh_search) {
  const auto point_uv = [&mesh_search](const Point& sph) {
    Face hint_f = nullptr;
    return domain_uv(mesh_search, sph, hint_f);
  };
  const auto cut_corner_uv = [&mesh_search](const SphMesh& mesh, int k) {
    Face hint_f = nullptr;
    return domain_corner_uv(mesh, k, mesh_search, hint_f);
  };
  return {point_uv, on_domain_cut, cut_corner_uv};
}

// Set the wedge attribute "uv" from uv_map, given its values vertex_uv at the vertices that are not on a cut, and
// move the original "uv" (if any) to "Ouv".
void assign_uv(SphMesh& mesh, const UvMap& uv_map, CArrayView<Uv> vertex_uv) {
  PlyEditor& edit = mesh.edit;
  // Near a parametric cut, each corner gets its own uv, hence its own wedge.
  Array<int> cut_corners;
  for_int(k, edit.num_faces() * 3) {
    if (edit.is_removed_face(PlyEditor::face(k)) || !uv_map.on_cut(mesh.sph[edit.vertex(k)])) continue;
    cut_corners.push(k);
  }
  Array<Uv> cut_uvs(cut_corners.num());
  parallel_for(range(cut_corners.num()),
               [&](const int i) { cut_uvs[i] = uv_map.cut_corner_uv(mesh, cut_corners[i]); });
  const Array<int> cut_wedges = transformed(cut_corners, [&](int k) { return edit.unshare_wedge(k); });
  PlyMesh& ply = edit.ply();
  ply.copy_attribute(PlyMesh::EElement::wedge, "uv", "Ouv");
  ply.remove_attribute(PlyMesh::EElement::wedge, "uv");
  ply._uvs = transformed(ply._wedge_vertex, [&](int v) { return vertex_uv[v]; });
  for_int(i, cut_wedges.num()) ply._uvs[cut_wedges[i]] = cut_uvs[i];
}

// Given a mesh and a point on the sphere for each of its vertices, optionally split its domain discontinuities,
// add the wedge attributes "sph" and "uv", and write it to std::cout.
void write_parameterized_ply_mesh(PlyMesh ply, Array<Point> sph, bool split_meridian) {
  assertx(!(split_meridian && !mesh_uv.empty()));  // (!mesh_uv.empty() uses split_mesh_along_octa() instead.)
  assertx(sph.num() == ply.num_mesh_vertices());
  SphMesh mesh{PlyEditor(std::move(ply)), std::move(sph)};
  const MeshSearch mesh_search(mesh_uv, {.allow_off_surface = true});
  if (split_meridian) split_mesh_along_prime_meridian(mesh);
  // Ideally, we should use mesh_uv "uv" discontinuities to perform splitting; this would be required for
  // cube and tetra domains; also it would result in fewer cuts for octa and octaflat.
  if (!mesh_uv.empty()) split_mesh_along_octa(mesh);
  if (!keep_uv) {
    const UvMap uv_map = mesh_uv.empty() ? get_lonlat_uv_map() : get_domain_uv_map(mesh_search);
    Array<Uv> vertex_uv(mesh.sph.num());  // For each vertex not on a cut.
    parallel_for(range(mesh.sph.num()), [&](const int v) {
      vertex_uv[v] = uv_map.on_cut(mesh.sph[v]) ? twice(k_uv_undefined) : uv_map.point_uv(mesh.sph[v]);
    });
    if (k_repair_inverted_uv_faces && (split_meridian || !mesh_uv.empty()))
      UvFaceRepair(mesh, uv_map, vertex_uv).repair();
    assign_uv(mesh, uv_map, vertex_uv);
  }
  {
    PlyMesh& ply2 = mesh.edit.ply();
    PlyMesh::Key key{"sph", 3, Array<float>(ply2._points.num() * 3)};
    for_int(w, ply2._points.num()) key.values.segment<3>(w * 3) = mesh.sph[ply2._wedge_vertex[w]];
    ply2.set_attribute(PlyMesh::EElement::wedge, std::move(key));
  }
  ply = mesh.edit.finish();
  if (k_debug && mesh_uv.empty() && !keep_uv) {
    // The lon-lat map inverts the faces of the fan at a pole, because the pole is not a vertex and the fan
    // therefore shares a single longitude, and also inverts faces whose great-circle edge bows poleward by more
    // than the face extends in latitude.  (The "sph" parameterization itself remains a valid embedding.)
    for_int(f, ply.num_faces()) {
      const CArrayView<int> wedges = ply.face(f);
      if (!(signed_area(ply._uvs[wedges[0]], ply._uvs[wedges[1]], ply._uvs[wedges[2]]) > 0.f))
        Warning("Face is inverted in the lon-lat uv parameterization");
    }
  }
  canonicalize(ply, false);
  hh_clean_up();
  if (toply) {
    HH_TIMER("_writeply");
    ply._comments.init(0);
    ply.add_comment_lines(diagnostics_transcript());
    ply.write_ply(std::cout);
  } else {
    GMesh gmesh = GMesh::from_ply(ply);
    for (Vertex v : gmesh.vertices()) gmesh.update_string(v, "wid", nullptr);
    for (Face f : gmesh.faces())
      for (Corner c : gmesh.corners(f)) gmesh.update_string(c, "wid", nullptr);
    gmesh.write(std::cout);
    if (k_fast_exit) exit_immediately(0);  // Skip ~GMesh().
  }
}

// Extract the mesh of the progressive mesh iterator, add "sph" and "uv" attributes, and write it to std::cout.
void write_parameterized_mesh(PMeshIter pmi, CArrayView<Point> sphmap, bool split_meridian) {
  dummy_mutate(pmi);  // This function's signature must match output_formatters.
  write_parameterized_ply_mesh(pmi.extract_gmesh().to_ply(), Array<Point>(sphmap), split_meridian);
}

// Read the PM's original mesh and original_vertex_indices.txt, add "sph" and "uv" attributes, and write it to
// std::cout.
void write_original_mesh(PMeshIter pmi, CArrayView<Point> sphmap, bool split_meridian) {
  dummy_mutate(pmi);  // This function's signature must match output_formatters.
  assertx(original_mesh != "");
  assertx(original_indices != "");
  Array<int> original_vertex_indices;
  {
    RFile fi(original_indices);
    string str;
    assertx(my_getline(fi(), str));
    const int num_vertices = to_int(str);
    assertx(num_vertices == pmi._vertices.num());
    original_vertex_indices.reserve(num_vertices);
    for_int(vi, num_vertices) {
      assertx(my_getline(fi(), str));
      original_vertex_indices.push(to_int(str));
    }
  }
  PlyMesh ply;
  {
    HH_TIMER("_read_original_mesh");
    ply = PlyMesh::read_mesh(original_mesh);
  }
  const int nv = ply.num_mesh_vertices();
  if (nv != original_vertex_indices.num())
    assertnever("The original mesh and the progressive mesh differ in vertices");
  Array<int> vertex_of_label(ply.max_vertex_label() + 1, -1);
  for_int(v, nv) vertex_of_label[ply.vertex_label(v)] = v;
  Array<Point> sph(nv);
  for_int(vi, nv) {
    const int label = original_vertex_indices[vi];
    // Each vertex must appear once.  (This also detects an old file with 1-based indices.)
    if (!(label >= 0 && label < vertex_of_label.num() && vertex_of_label[label] >= 0))
      assertnever(sform("The original vertex index %d (0-based) is invalid or repeated", label));
    sph[vertex_of_label[label]] = sphmap[vi];
    vertex_of_label[label] = -1;
  }
  write_parameterized_ply_mesh(std::move(ply), std::move(sph), split_meridian);
}

// *** PMesh output

// Split the edges on faces overlapping the zero meridian, adding new vertices and triangles but no extra wedges.
void split_awmesh_faces_along_meridian(AWMesh& awmesh) {
  const float eps = 1e-5f;
  for (int f = 0; f < awmesh._faces.num(); f++) {  // Note that awmesh._faces grows within the loop.
    const Vec3<Point> sphs{transformed(V(0, 1, 2), [&](int j) {
      const int w = awmesh._faces[f].wedges[j];
      return sph_from_lonlat(awmesh._wedges[w].attrib.uv);
    })};
    const Bbox bbox{sphs};
    bool changed = false;
    const bool face_overlaps_meridian = bbox[0, k_axis0] < -eps && bbox[1, k_axis0] > eps && bbox[1, k_axis1] > eps;
    const bool face_is_adjacent_to_pole =
        bbox[0, k_axis0] < eps && bbox[1, k_axis0] > -eps && bbox[0, k_axis1] < -eps && bbox[1, k_axis1] > eps;
    if (face_overlaps_meridian) {
      for_int(j, 3) {
        const Point sph1 = sphs[j], sph2 = sphs[mod3(j + 1)];
        const bool edge_crosses_meridian =
            (sph1[k_axis0] < -eps && sph2[k_axis0] > eps) || (sph2[k_axis0] < -eps && sph1[k_axis0] > eps);
        if (edge_crosses_meridian) {
          const float sph1_weight = sph2[k_axis0] / (sph2[k_axis0] - sph1[k_axis0]);
          const Point sph_new = snap_normalized(interp(sph1, sph2, sph1_weight));
          const float frac1 = angle_between_unit_vectors(sph_new, sph2) / angle_between_unit_vectors(sph1, sph2);
          awmesh.split_edge(f, j, frac1);
          awmesh._wedges.last().attrib.uv = lonlat_from_sph(sph_new);
          changed = true;
          break;
        }
      }
    } else if (face_is_adjacent_to_pole && 0) {  // There seems to be no clean solution near the pole.
      for_int(j, 3) {
        const Point sph1 = sphs[j], sph2 = sphs[mod3(j + 1)];
        const bool edge_crosses_pole =
            abs(sph1[k_axis0]) < eps && abs(sph2[k_axis0]) < eps && (sph1[k_axis1] < -eps && sph2[k_axis1] > eps);
        if (edge_crosses_pole) {
          const float sph1_weight = sph2[k_axis1] / (sph2[k_axis1] - sph1[k_axis1]);
          const Point sph_new = snap_normalized(interp(sph1, sph2, sph1_weight));
          const float frac1 = angle_between_unit_vectors(sph_new, sph2) / angle_between_unit_vectors(sph1, sph2);
          awmesh.split_edge(f, j, frac1);
          awmesh._wedges.last().attrib.uv = lonlat_from_sph(sph_new);
          changed = true;
          break;
        }
      }
    }
    if (changed) f--;  // Repeat the loop with the current (modified) face.
  }
}

// Split the vertices along the zero meridian into pairs of wedges and reconnect the existing triangles.
void split_awmesh_vertices_along_meridian(AWMesh& awmesh) {
  assertx(awmesh._wedges.num() == awmesh._vertices.num());
  const Array<int> someface = awmesh.gather_someface();
  for_int(w, awmesh._wedges.num()) {
    const Point sph = sph_from_lonlat(awmesh._wedges[w].attrib.uv);
    if (!near_prime_meridian(sph)) continue;
    const int v = awmesh._wedges[w].vertex;
    const int wnew = awmesh._wedges.add(1);
    awmesh._wedges[wnew].vertex = v;
    awmesh._wedges[wnew].attrib = awmesh._wedges[w].attrib;
    awmesh._wedges[w].attrib.uv[0] = 0.f;     // Leftmost longitude.
    awmesh._wedges[wnew].attrib.uv[0] = 1.f;  // Rightmost longitude.
    for (const int f : awmesh.ccw_faces(v, someface[v])) {
      const Vec3<Point> sphs{transformed(V(0, 1, 2), [&](int j) {
        const int w2 = awmesh._faces[f].wedges[j];
        return sph_from_lonlat(awmesh._wedges[w2].attrib.uv);
      })};
      const Point center = mean(sphs);
      if (center[0] <= 0.f) continue;  // Keep current assignment of face to wedge w; else change it to wnew.
      const int j = index(awmesh._faces[f].wedges, w);
      awmesh._faces[f].wedges[j] = wnew;
    }
  }
}

// Split some edges (by adding new vertices/wedges) such that no triangle face straddles the prime meridian.
void split_awmesh_along_prime_meridian(AWMesh& awmesh) {
  assertx(awmesh._wedges.num() == awmesh._vertices.num());
  for_int(w, awmesh._wedges.num()) assertw(awmesh._wedges[w].vertex == w);  // Possibly we could exploit this.
  split_awmesh_faces_along_meridian(awmesh);
  split_awmesh_vertices_along_meridian(awmesh);
}

// Write a single-resolution progressive mesh, encoding the spherical parameterization as lat-lon uv coordinates.
void write_parameterized_pm(PMeshIter pmi, CArrayView<Point> sphmap, bool split_meridian) {
  PMeshInfo pminfo = pmi.rstream()._info;
  pminfo._has_uv = true;
  for_int(w, pmi._wedges.num()) {
    const int v = pmi._wedges[w].vertex;
    pmi._wedges[w].attrib.uv = lonlat_from_sph(sphmap[v]);
  }
  if (split_meridian) split_awmesh_along_prime_meridian(pmi);
  hh_clean_up();
  const PMesh pmesh(std::move(pmi), pminfo);
  pmesh.write(std::cout);
}

// *** Ply output

// Write a *.ply mesh file, encoding the spherical parameterization as lat-lon uv coordinates on corners.
void write_parameterized_ply(PMeshIter pmi, CArrayView<Point> sphmap, bool split_meridian) {
  PMeshInfo& pminfo = pmi.rstream()._info;
  pminfo._has_uv = true;
  for_int(w, pmi._wedges.num()) {
    const int v = pmi._wedges[w].vertex;
    pmi._wedges[w].attrib.uv = lonlat_from_sph(sphmap[v]);
  }
  if (split_meridian) split_awmesh_along_prime_meridian(pmi);
  hh_clean_up();
  pmi.write_ply(std::cout, pminfo);
}

}  // namespace

int main(int argc, const char** argv) {
  SphereMapper::Options options;
  string base_param_scheme = "tetra";
  string mesh_for_base;
  string rotate_s3d;
  bool no_rot_align = false;
  bool split_meridian = false;
  string uv_map;
  string to = "mesh";
  bool nooutput = false;

  {
    // The last "-to" prevails, and "-to[" accepts no abbreviation.
    std::string_view last_to;
    for_intL(i, 1, argc - 1) if (argv[i] == std::string_view("-to")) last_to = argv[i + 1];
    if (last_to == "ply") keep_diagnostics_out_of_stdout();
  }
  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-toply");
  ParseArgs args(argc, argv);
  HH_ARGSC("A progressive mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSP_O(verbose, "level : set output verbosity level (0..2)");
  HH_ARGSP_O(effort, "val : adjust optimization thoroughness (0..5)");
  HH_ARGSF_O(visualize, ": pipe interactive parameterization to G3dOGL viewer");
  HH_ARGSF_O(wait_on_visualizer, ": exit only after user closes G3dOGL viewer");
  HH_ARGSF_O(fix_base, ": freeze all vertices of the base mesh");
  HH_ARGSF_O(optimize_inverse, ": minimize reciprocal stretch sphere_dist/mesh_dist");
  HH_ARGSP_O(conformal_weight, "w : anti-cruft weight (large approximates conformal)");
  HH_ARGSP_O(hole_weight, "w : factor for faces marked with 'hole'");
  HH_ARGSF_O(respect_sharp_edges, ": for consistent parameterization");
  HH_ARGSF_O(flatten_to_x0, ": set surface coordinate x = 0 (for flat octahedron)");
  HH_ARGSP(base_param_scheme, "method : Base mesh map: tetra, projection, uv, coord, mesh");
  HH_ARGSP(mesh_for_base, "mesh.m : To use with '-base_param_scheme mesh'");
  HH_ARGSP(rotate_s3d, "file.s3d : rotate spherical param using view (snapped to axes)");
  HH_ARGSF(no_rot_align, ": do not rotationally align map with face normals");
  HH_ARGSF(split_meridian, ": split mesh faces at prime meridian (zero lon)");
  HH_ARGSP(original_mesh, "file.m : file containing the original mesh");
  HH_ARGSP(original_indices, "file.txt : the 0-based original vertex indices");
  HH_ARGSP(uv_map, "file.uv.sphparam.m : define uv from sph using inverse of a spherical map");
  HH_ARGSP(keep_uv, "bool : do not overwrite mesh uv with lonlat coordinates");
  args.p("-to[", to, "format : set mesh output (mesh, pm, ply, original_mesh)");
  args.f("-toply[", toply, ": write the mesh or original_mesh output as ply");
  HH_ARGSF(nooutput, ": do not output parameterized mesh");
  HH_ARGSC("Examples:");
  HH_ARGSC("  SphereParam cow.pm -rot s3d/cow.s3d >cow.sphparam.m");
  HH_ARGSC("  SphereParam cow.pm -rot s3d/cow.s3d -visualize -nooutput");

  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  for (string line; fi().peek() == '#';) {
    assertx(my_getline(fi(), line));
    if (line.size() > 1) showff("|%s\n", line.substr(line[1] == ' ' ? 2 : 1).c_str());
  }
  showff("%s", args.header().c_str());
  Timer timer("SphereParam");
  args.parse();
  if (toply && to != "mesh" && to != "original_mesh") assertnever("-toply requires -to mesh or original_mesh");

  const Frame rotate_frame = get_rotate_frame(rotate_s3d);
  if (uv_map != "") {
    mesh_uv.read(RFile{uv_map}());
    for (Vertex v : mesh_uv.vertices()) {
      if (!parse_key_vec(mesh_uv.get_string(v), "uv", v_uv(v))) {
        v_uv(v) = twice(k_uv_undefined);
        for (Corner c : mesh_uv.corners(v)) {
          Uv uv;
          assertx(parse_key_vec(mesh_uv.get_string(c), "uv", uv));
          map_c_uv.enter(c, uv);
        }
      }
      Point sph;
      assertx(parse_key_vec(mesh_uv.get_string(v), "sph", sph));
      mesh_uv.set_point(v, sph);
    }
  }
  const Map<string, decltype(&write_parameterized_mesh)> output_formatters{
      {"mesh", &write_parameterized_mesh},
      {"pm", &write_parameterized_pm},
      {"ply", &write_parameterized_ply},
      {"original_mesh", &write_original_mesh},
  };
  const auto output_formatter = output_formatters.get(to);

  PMeshRStream pmrs(fi());
  PMeshIter pmi(pmrs);
  SphereMapper mapper(pmi, options);
  mapper.show_parameters();

  // Compute the spherical parameterization for the base mesh.
  if (mesh_for_base != "") base_param_scheme = "mesh";
  const Array<Point> base_sphmap = get_base_sphmap(pmi, base_param_scheme, mesh_for_base);

  // Run a coarse-to-fine optimization to obtain the spherical parameterization for the full-res mesh.
  Array<Point> sphmap{mapper.compute(base_sphmap)};

  if (options.verbose >= 1) mapper.show_total_stretch();
  timer.terminate();
  hh_clean_up();

  if (!nooutput) {
    if (!options.fix_base && !no_rot_align) {
      const Frame frame = mapper.frame_aligning_sphmap_to_surface_normals() * rotate_frame;
      for (Point& sph : sphmap) sph *= frame;
    }
    output_formatter(std::move(pmi), sphmap, split_meridian);
  }
  return 0;
}
