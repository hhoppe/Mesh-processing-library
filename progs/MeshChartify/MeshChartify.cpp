// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
// Partition a triangle mesh into charts suitable for texture atlas parameterization.
//
// The default method (-method greedy) follows [Sander et al. 2001, "Texture mapping progressive meshes", Section
// 4.1]: greedy pairwise merging of charts based on planarity and compactness, subject to topological constraints.
// In addition to the planarity (squared distance to the best-fitting plane) used by Sander et al., the merge cost
// penalizes the deviation of the surface normals from their dominant direction, because the planarity error alone
// barely penalizes thin tubes and sheets (e.g., the ears of a bunny), which wrap around although they are close to
// a plane.  The normal deviation is signed, so that a chart folding over the tip of a thin sheet (whose two sides
// have opposite normals) is strongly penalized.
//
// Alternatively (-method lloyd), the charts are first obtained by a Lloyd clustering that fits a cone to each
// chart, as in [Julius et al. 2005, "D-Charts: quasi-developable mesh segmentation"], with a floor on the fitting
// error so that compactness still matters where the surface is developable, and with a budget on the integrated
// Gaussian curvature of each chart, so that charts do not span caps.  (The budget applies to the signed integrated
// curvature, since the absolute curvature of a scanned surface is dominated by its small bumps.)  A minimum normal
// coherence (|integral of n dA| / area) keeps a chart from folding over the tip of a thin sheet.  The clusters are
// then turned into charts by greedy merging within each cluster, so that the charts satisfy the same topological
// constraints; the small charts are merged into their neighbors, and the remaining charts are optionally merged
// further down to num_charts.
//
// With either method, the boundary between two charts is then straightened by the shortest path between its end
// corners, unless that increases the cost of the two charts, and then by peephole moves that remove notches and
// slivers.  Finally, the charts are verified to be disks that a progressive mesh can preserve ("MeshToPm
// -strict_sharp 2").

#include <queue>  // std::priority_queue

#include "libHh/Args.h"
#include "libHh/Bbox.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/Map.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/PriorityQueue.h"
#include "libHh/RangeOp.h"
#include "libHh/Set.h"
#include "libHh/StringOp.h"
#include "libHh/Timer.h"
using namespace hh;

namespace {

int num_charts = 50;
float normal_weight = 1.f;
float compactness_weight = 1e-2f;
bool nostraighten = false;
bool unguarded_straightening = false;
string method = "greedy";
// Options of the Lloyd clustering.
string lloyd_init = "farthest";
int lloyd_seeds = 0;  // Number of initial seeds; 0 for num_charts.
int lloyd_iterations = 20;
float fit_max = .2f;
float fit_floor = .15f;
float compactness_exponent = .7f;
float straightness_exponent = .5f;
float curvature_budget = 1.f;
float min_normal_coherence = .5f;
string seed_rule = "interior";
int normal_smoothing = 5;
float min_area_fraction = .1f;
bool toply = false;
bool visualize = false;
float visualize_pause = .05f;  // Pause after each step shown by -visualize (and 10 times longer after each stage).

GMesh mesh;
double mesh_diagonal;

// *** Charts.

// A chart is a set of faces.  Its area moments define the plane that best fits the chart (in the least-squares
// sense, integrated over its surface), and its boundary edges determine its perimeter, its neighbors, and its
// corners.
struct Chart {
  Array<Face> faces;
  double area{0.};
  Vec3<double> moment1{0., 0., 0.};     // Integral of x dA.
  SGrid<double, 3, 3> moment2{};        // Integral of x x^T dA.
  Vec3<double> normal_sum{0., 0., 0.};  // Integral of n dA, where n is the unit surface normal.
  double curvature{0.};                 // Integral of K dA (its share of the angle deficits).
  double perimeter{0.};
  Set<Edge> boundary_edges;  // Edges with a face of the chart on one side only.
  int version{0};            // Incremented whenever the chart changes, to invalidate merge candidates.
  bool alive{true};
};

Array<Chart> charts;
Map<Face, int> face_chart;
Array<int> chart_color_keys;  // For -visualize: the color of each chart (kept by the chart into which it is merged).

[[nodiscard]] int chart_of(Face f) { return face_chart.get(f); }

// Returns the chart on the other side of boundary edge e of chart c, or -1 for the outside of the mesh.
[[nodiscard]] int chart_across(Edge e, int c) {
  const Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  if (!f2) return -1;
  const int c1 = chart_of(f1), c2 = chart_of(f2);
  return c1 == c ? c2 : c1;
}

[[nodiscard]] double edge_length(Edge e) {
  return dist<double>(mesh.point(mesh.vertex1(e)), mesh.point(mesh.vertex2(e)));
}

// Returns the smallest eigenvalue of a symmetric 3x3 matrix, using the closed-form trigonometric solution.
[[nodiscard]] double smallest_eigenvalue(const SGrid<double, 3, 3>& a) {
  const double p1 = square(a[0, 1]) + square(a[0, 2]) + square(a[1, 2]);
  if (p1 == 0.) return min({a[0, 0], a[1, 1], a[2, 2]});
  const double q = (a[0, 0] + a[1, 1] + a[2, 2]) / 3.;
  const double p2 = square(a[0, 0] - q) + square(a[1, 1] - q) + square(a[2, 2] - q) + 2. * p1;
  const double p = sqrt(p2 / 6.);
  SGrid<double, 3, 3> b;
  for_int(i, 3) for_int(j, 3) b[i, j] = (a[i, j] - (i == j ? q : 0.)) / p;
  const double determinant = b[0, 0] * (b[1, 1] * b[2, 2] - b[1, 2] * b[2, 1]) -
                             b[0, 1] * (b[1, 0] * b[2, 2] - b[1, 2] * b[2, 0]) +
                             b[0, 2] * (b[1, 0] * b[2, 1] - b[1, 1] * b[2, 0]);
  const double phi = std::acos(clamp(determinant / 2., -1., 1.)) / 3.;
  return q + 2. * p * std::cos(phi + D_TAU / 3.);
}

// The integrated squared distance of the chart surface to its best-fitting plane: area * smallest eigenvalue of
// the covariance of the surface points.
[[nodiscard]] double planarity_error(double area, const Vec3<double>& moment1, const SGrid<double, 3, 3>& moment2) {
  if (!(area > 0.)) return 0.;
  const Vec3<double> mean = moment1 / area;
  SGrid<double, 3, 3> covariance;
  for_int(i, 3) for_int(j, 3) covariance[i, j] = moment2[i, j] / area - mean[i] * mean[j];
  return area * max(smallest_eigenvalue(covariance), 0.);
}

// The deviation of the surface normals of the chart from their dominant direction m: the integral of
// 2 * (1 - n . m) dA (approximately the squared angle between n and m for small angles), minimized over m, i.e.,
// 2 * (area - |integral of n dA|).
[[nodiscard]] double normal_error(double area, const Vec3<double>& normal_sum) {
  return max(2. * (area - mag(normal_sum)), 0.);
}

// The cost of a chart combines its planarity error, its normal deviation, and its squared perimeter (a compactness
// measure), all made scale-invariant using the mesh diagonal.
[[nodiscard]] double chart_cost(double area, const Vec3<double>& moment1, const SGrid<double, 3, 3>& moment2,
                                const Vec3<double>& normal_sum, double perimeter) {
  return planarity_error(area, moment1, moment2) / square(square(mesh_diagonal)) +
         normal_weight * normal_error(area, normal_sum) / square(mesh_diagonal) +
         compactness_weight * square(perimeter / mesh_diagonal);
}

// *** Per-face data.

struct FaceInfo {
  Face face;
  Vec3<Vertex> vertices;
  double area;
  Vector normal;         // Unit normal.
  Vector smooth_normal;  // Unit normal smoothed over its neighborhood (for fitting cones on noisy surfaces).
  Point centroid;
  double curvature;           // Share of the angle deficits of its interior vertices (integral of K dA).
  Vec3<int> neighbors;        // Index of the face across edge (vertices[j], vertices[j + 1]), or -1.
  Vec3<double> edge_lengths;  // Length of edge (vertices[j], vertices[j + 1]).
};
Array<FaceInfo> face_infos;
Map<Face, int> face_index;

void compute_face_infos() {
  for (Face f : mesh.ordered_faces()) face_index.enter(f, face_infos.add(1));
  Map<Vertex, double> angle_sums;
  for (Face f : mesh.faces()) {
    FaceInfo& info = face_infos[face_index.get(f)];
    info.face = f;
    info.vertices = mesh.triangle_vertices(f);
    const Vec3<Point> triangle = mesh.triangle_points(f);
    info.area = sqrt(double(area2(triangle)));
    info.normal = get_normal_dir(triangle);
    if (!info.normal.normalize()) info.normal = Vector(0.f, 0.f, 1.f);
    info.centroid = interp(triangle[0], triangle[1], triangle[2]);
    for_int(j, 3) {
      const Vertex v0 = info.vertices[j], v1 = info.vertices[mod3(j + 1)];
      const Face ff = mesh.opp_face(f, mesh.edge(v0, v1));
      info.neighbors[j] = ff ? face_index.get(ff) : -1;
      info.edge_lengths[j] = dist<double>(mesh.point(v0), mesh.point(v1));
      angle_sums[info.vertices[j]] += double(angle_between_unit_vectors(
          normalized(triangle[mod3(j + 1)] - triangle[j]), normalized(triangle[mod3(j + 2)] - triangle[j])));
    }
  }
  // Distribute the angle deficit of each interior vertex to its faces, in proportion to their angles.
  for (FaceInfo& info : face_infos) {
    info.curvature = 0.;
    const Vec3<Point> triangle = mesh.triangle_points(info.face);
    for_int(j, 3) {
      const Vertex v = info.vertices[j];
      if (mesh.is_boundary(v)) continue;
      const double angle = angle_between_unit_vectors(normalized(triangle[mod3(j + 1)] - triangle[j]),
                                                      normalized(triangle[mod3(j + 2)] - triangle[j]));
      info.curvature += (D_TAU - angle_sums.get(v)) * angle / angle_sums.get(v);
    }
  }
  // Smooth the normals by iterated area-weighted averaging over each face and its adjacent faces.
  for (FaceInfo& info : face_infos) info.smooth_normal = info.normal;
  for_int(iter, normal_smoothing) {
    Array<Vector> smoothed(face_infos.num());
    parallel_for(range(face_infos.num()), [&](const int t) {
      const FaceInfo& info = face_infos[t];
      Vector sum = info.smooth_normal * float(info.area);
      for (const int u : info.neighbors)
        if (u >= 0) sum += face_infos[u].smooth_normal * float(face_infos[u].area);
      smoothed[t] = sum.normalize() ? sum : info.smooth_normal;
    });
    for_int(t, face_infos.num()) face_infos[t].smooth_normal = smoothed[t];
  }
}

// Add the area, area moments, and integrated normal of face f to the chart.
void add_face_geometry(Chart& chart, Face f) {
  const Vec3<Point> triangle = mesh.triangle_points(f);
  const double area = sqrt(double(area2(triangle)));
  chart.area += area;
  // For a triangle with area A and vertices p_i: integral of x dA = A * centroid, and
  // integral of x x^T dA = A / 12 * (sum_i p_i p_i^T + (sum_i p_i) (sum_i p_i)^T).
  Vec3<double> sum{0., 0., 0.};
  for (const Point& p : triangle) sum += convert<double>(p);
  chart.moment1 += sum * (area / 3.);
  for_int(i, 3) for_int(j, 3) {
    double value = sum[i] * sum[j];
    for (const Point& p : triangle) value += double(p[i]) * double(p[j]);
    chart.moment2[i, j] += area / 12. * value;
  }
  Vector normal = get_normal_dir(triangle);
  if (normal.normalize()) chart.normal_sum += convert<double>(normal) * area;
}

void initialize_charts() {
  charts.clear();  // (Unlike init(0), it destroys the previous charts, which add() would otherwise reuse.)
  face_chart.clear();
  chart_color_keys.init(0);
  for (Face f : mesh.faces()) {
    assertx(mesh.is_triangle(f));
    const int c = charts.add(1);
    chart_color_keys.push(c);
    face_chart.enter(f, c);
    Chart& chart = charts[c];
    chart.faces.push(f);
    add_face_geometry(chart, f);
    chart.curvature = face_infos[face_index.get(f)].curvature;
  }
  for (Face f : mesh.faces()) {
    Chart& chart = charts[chart_of(f)];
    for (Edge e : mesh.edges(f)) {
      chart.boundary_edges.enter(e);
      chart.perimeter += edge_length(e);
    }
  }
}

// The neighbors of a chart, with the total length of their shared boundary.
[[nodiscard]] Map<int, double> chart_neighbors(int c) {
  Map<int, double> neighbors;
  for (Edge e : charts[c].boundary_edges) {
    const int cc = chart_across(e, c);
    if (cc >= 0) neighbors[cc] += edge_length(e);
  }
  return neighbors;
}

// Returns the cost of the chart that would result from merging charts c1 and c2, which share boundary length
// `shared_length`.
[[nodiscard]] double merge_cost(int c1, int c2, double shared_length) {
  const Chart& chart1 = charts[c1];
  const Chart& chart2 = charts[c2];
  return chart_cost(chart1.area + chart2.area, chart1.moment1 + chart2.moment1, chart1.moment2 + chart2.moment2,
                    chart1.normal_sum + chart2.normal_sum, chart1.perimeter + chart2.perimeter - 2. * shared_length);
}

// *** Topological constraints.

// The charts adjacent to vertex v (with charts c1 and c2 identified as c1, to evaluate a hypothetical merge), and
// -1 if v lies on the mesh boundary.
[[nodiscard]] InlinedArray<int, 8> charts_around(Vertex v, int c1, int c2) {
  InlinedArray<int, 8> result;
  for (Face f : mesh.faces(v)) {
    int c = chart_of(f);
    if (c == c2) c = c1;
    if (!contains(result, c)) result.push(c);
  }
  if (mesh.is_boundary(v)) result.push(-1);
  return result;
}

// The vertices on the boundary of chart c.
[[nodiscard]] Set<Vertex> boundary_vertices(int c) {
  Set<Vertex> vertices;
  for (Edge e : charts[c].boundary_edges) vertices.add(mesh.vertex1(e)), vertices.add(mesh.vertex2(e));
  return vertices;
}

// The number of corners of chart c, i.e., the vertices of its boundary that are adjacent to 3 or more charts
// (counting the outside of the mesh as a chart), with charts c1 and c2 identified as c1.
[[nodiscard]] int num_corners(const Set<Vertex>& chart_boundary_vertices, int c1, int c2) {
  int count = 0;
  for (Vertex v : chart_boundary_vertices) count += charts_around(v, c1, c2).num() >= 3;
  return count;
}

// Returns true if a chart that is a disk has enough corners (with charts c1 and c2 identified as c1).  It needs at
// least 3, so that its boundary remains a polygon in the base mesh.  However, if some vertex of the chart lies on
// the mesh boundary and touches no other chart, it is free (i.e., not constrained to a straight seam), so the
// chart may have just 2 corners (at the ends of a seam with a single neighbor) or none (if it is an entire
// component of the mesh).
[[nodiscard]] bool has_enough_corners(const Set<Vertex>& chart_boundary_vertices, int c1, int c2) {
  const int count = num_corners(chart_boundary_vertices, c1, c2);
  const auto is_free = [&](Vertex v) { return mesh.is_boundary(v) && charts_around(v, c1, c2).num() == 2; };
  return count >= 3 || (count != 1 && ranges::any_of(chart_boundary_vertices, is_free));
}

// A bridge is an edge interior to a chart whose two vertices both touch the same other chart.  A progressive mesh
// cannot preserve such a chart, because the edge would connect two vertices of a seam that becomes a single edge.
[[nodiscard]] bool is_bridge(Edge e) {
  const Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  if (!f2 || chart_of(f1) != chart_of(f2)) return false;
  const int c = chart_of(f1);
  return ranges::any_of(mesh.faces(mesh.vertex1(e)), [&](Face fa) {
    const int cc = chart_of(fa);
    return cc != c && ranges::any_of(mesh.faces(mesh.vertex2(e)), [&](Face fb) { return chart_of(fb) == cc; });
  });
}

// Returns true if merging charts c1 and c2 preserves the constraints: (1) the two charts meet along a single path
// of edges, so that the merged chart remains a disk; (2) the merged chart and each of its neighbors have enough
// corners; and (3) the boundary between the merged chart and each neighbor (or the mesh boundary) is connected.
// (The merge may create a bridge, which straighten_boundaries() then removes.)  With the Lloyd clustering, the
// merged chart must also respect the curvature budget.
[[nodiscard]] bool merge_is_valid(int c1, int c2) {
  if (method == "lloyd") {
    if (abs(charts[c1].curvature + charts[c2].curvature) > curvature_budget * D_TAU) return false;
    const double area = charts[c1].area + charts[c2].area;
    if (mag(charts[c1].normal_sum + charts[c2].normal_sum) < min_normal_coherence * area) return false;
  }
  // (1) The shared edges must form a single open path, and the charts must share no other vertices.
  Map<Vertex, int> path_degree;
  int num_shared_edges = 0;
  const bool c1_smaller = charts[c1].boundary_edges.num() < charts[c2].boundary_edges.num();
  const int csmall = c1_smaller ? c1 : c2, cother = c1_smaller ? c2 : c1;
  for (Edge e : charts[csmall].boundary_edges) {
    if (chart_across(e, csmall) != cother) continue;
    num_shared_edges++;
    path_degree[mesh.vertex1(e)]++;
    path_degree[mesh.vertex2(e)]++;
  }
  if (!num_shared_edges || path_degree.num() != num_shared_edges + 1) return false;
  if (ranges::any_of(path_degree.values(), [](int degree) { return degree > 2; })) return false;
  const Set<Vertex> vertices1 = boundary_vertices(c1), vertices2 = boundary_vertices(c2);
  for (Vertex v : vertices1)
    if (vertices2.contains(v) && !path_degree.contains(v)) return false;

  // The boundary vertices of the merged chart (excluding the interior vertices of the shared path).
  Set<Vertex> merged_vertices;
  for (const Set<Vertex>* vertices : {&vertices1, &vertices2})
    for (Vertex v : *vertices)
      if (!(path_degree.contains(v) && path_degree.get(v) == 2)) merged_vertices.add(v);

  // (2) Corners of the merged chart and of its neighbors.
  if (!has_enough_corners(merged_vertices, c1, c2)) return false;
  Set<int> neighbors;
  for (const int c : {c1, c2})
    for (Edge e : charts[c].boundary_edges) {
      const int cc = chart_across(e, c);
      if (cc != c1 && cc != c2 && cc >= 0) neighbors.add(cc);
    }
  for (const int cc : neighbors)
    if (!has_enough_corners(boundary_vertices(cc), c1, c2)) return false;

  // (3) The contact of the merged chart with each neighbor (including the outside, -1) must be connected.
  Map<int, Map<Vertex, Vertex>> contact_parent;  // Union-find over the contact vertices of each neighbor.
  const auto find = [&](Map<Vertex, Vertex>& parent, Vertex v) {
    while (parent.get(v) != v) v = parent.get(v);
    return v;
  };
  for (Vertex v : merged_vertices)
    for (const int cc : charts_around(v, c1, c2))
      if (cc != c1) contact_parent[cc].enter(v, v);
  for (const int c : {c1, c2})
    for (Edge e : charts[c].boundary_edges) {
      const int cc = chart_across(e, c);
      if (cc == c1 || cc == c2) continue;
      Map<Vertex, Vertex>& parent = contact_parent[cc];
      const Vertex root1 = find(parent, mesh.vertex1(e)), root2 = find(parent, mesh.vertex2(e));
      if (root1 != root2) parent[root1] = root2;
    }
  for (const auto& [cc, parent] : contact_parent) {
    int num_components = 0;
    for (const auto& [v, p] : parent) num_components += v == p;
    if (num_components != 1) return false;
  }
  return true;
}

// *** Visualizer.

// With -visualize, the mesh is streamed to a G3dOGL viewer (or to the file given by the environment variable
// MESHCHARTIFY_VISUALIZER_FILE), with its faces colored by chart (as in "Filtermesh -colormatid"); then only the
// faces that change chart are sent, as each Lloyd iteration or each merge is shown in turn.
WFile* visualizer = nullptr;   // (Never deleted, so that the viewer remains open after the program ends.)
Array<int> visualized_charts;  // The chart shown for each face (by index), or -1.

[[nodiscard]] string chart_color_string(int c) {
  if (c < 0) return "rgb=(.5 .5 .5)";
  const uint32_t hash = uint32_t(c + 1) * 2654435761u;  // Knuth's multiplicative hash.
  const Vec3<float> bytes(float(hash & 255u), float((hash >> 8) & 255u), float((hash >> 16) & 255u));
  const Vec3<float> rgb = bytes * (.7f / 255.f) + .3f;
  return sform("rgb=(%.3f %.3f %.3f)", rgb[0], rgb[1], rgb[2]);
}

void visualizer_write_face(std::ostream& os, int index, int c) {
  const FaceInfo& info = face_infos[index];
  os << sform("Face %d  %d %d %d {%s}\n", mesh.face_id(info.face), mesh.vertex_id(info.vertices[0]),
              mesh.vertex_id(info.vertices[1]), mesh.vertex_id(info.vertices[2]), chart_color_string(c).c_str());
}

// The viewer state file (e.g., "bunny" for "data/bunny.orig.m") is looked up by G3dOGL, using s3dname.
void create_visualizer(const string& mesh_filename) {
  const string filename = getenv_string("MESHCHARTIFY_VISUALIZER_FILE");
  string command = "| G3dOGL -geom 1000x1000 -terse";
  if (const string tail = get_path_tail(mesh_filename); mesh_filename != "-" && tail != "")
    command += " -st " + quote_arg_for_shell(tail.substr(0, tail.find('.')));
  visualizer = new WFile(filename != "" ? filename : command);
  std::ostream& os = (*visualizer)();
  for (Vertex v : mesh.ordered_vertices()) {
    const Point& p = mesh.point(v);
    os << sform("Vertex %d  %g %g %g\n", mesh.vertex_id(v), p[0], p[1], p[2]);
  }
  for_int(index, face_infos.num()) visualizer_write_face(os, index, -1);
  os << "f 0 0 0\n" << std::flush;
  visualized_charts.init(face_infos.num(), -1);
}

// Show the faces (by index) in `indices` as belonging to `chart`, and pause for a number of seconds.
void visualize_faces(CArrayView<int> indices, int chart, float pause) {
  if (!visualizer) return;
  std::ostream& os = (*visualizer)();
  for (const int index : indices) {
    os << "DFace " << mesh.face_id(face_infos[index].face) << "\n";
    visualizer_write_face(os, index, chart);
    visualized_charts[index] = chart;
  }
  os << "f 0 0 0\n";
  if (pause > 0.f) os << sform("wait %g\n", pause);
  os << std::flush;
}

// Show the chart of each face (by index), sending only the faces whose shown chart changes.
void visualize_charts(CArrayView<int> face_charts, float pause) {
  if (!visualizer) return;
  std::ostream& os = (*visualizer)();
  for_int(index, face_infos.num()) {
    if (face_charts[index] == visualized_charts[index]) continue;
    os << "DFace " << mesh.face_id(face_infos[index].face) << "\n";
    visualizer_write_face(os, index, face_charts[index]);
    visualized_charts[index] = face_charts[index];
  }
  os << "f 0 0 0\n";
  if (pause > 0.f) os << sform("wait %g\n", pause);
  os << std::flush;
}

// Show the current charts.
void visualize_current_charts(float pause) {
  if (!visualizer) return;
  Array<int> face_charts(face_infos.num());
  for_int(index, face_infos.num()) face_charts[index] = chart_color_keys[chart_of(face_infos[index].face)];
  visualize_charts(face_charts, pause);
}

// *** Greedy merging.

void merge_charts(int c1, int c2) {
  Chart& chart1 = charts[c1];
  Chart& chart2 = charts[c2];
  for (Face f : chart2.faces) face_chart[f] = c1, chart1.faces.push(f);
  chart1.area += chart2.area;
  chart1.moment1 += chart2.moment1;
  chart1.moment2 += chart2.moment2;
  chart1.normal_sum += chart2.normal_sum;
  chart1.curvature += chart2.curvature;
  for (Edge e : chart2.boundary_edges) {
    if (chart1.boundary_edges.contains(e)) {
      chart1.boundary_edges.remove(e);
      chart1.perimeter -= edge_length(e);
    } else {
      chart1.boundary_edges.enter(e);
      chart1.perimeter += edge_length(e);
    }
  }
  chart1.version++;
  chart2 = Chart{};
  chart2.alive = false;
}

struct MergeCandidate {
  int c1, c2;
  int version1, version2;
};

Array<int> face_cluster;  // Lloyd cluster of each face (by index), or -1 if unassigned.

// Greedily merge pairs of adjacent charts in order of increasing merge cost, until num_charts charts remain.  If
// `within_clusters`, merge only the charts whose faces belong to the same Lloyd cluster, as much as possible.
void merge_greedily(bool within_clusters = false) {
  HH_TIMER("_merge");
  PriorityQueue<MergeCandidate> pq;
  const auto cluster_of = [&](int c) { return face_cluster[face_index.get(charts[c].faces[0])]; };
  const auto is_candidate = [&](int c, int cc) { return !within_clusters || cluster_of(c) == cluster_of(cc); };
  const auto enter_candidates = [&](int c) {
    for (const auto& [cc, shared_length] : chart_neighbors(c))
      if (is_candidate(c, cc))
        pq.enter({c, cc, charts[c].version, charts[cc].version}, float(merge_cost(c, cc, shared_length)));
  };
  for_int(c, charts.num()) {
    if (!charts[c].alive) continue;
    for (const auto& [cc, shared_length] : chart_neighbors(c))
      if (c < cc && is_candidate(c, cc))
        pq.enter_unsorted({c, cc, charts[c].version, charts[cc].version}, float(merge_cost(c, cc, shared_length)));
  }
  pq.heapify();
  int num_alive = int(ranges::count_if(charts, [](const Chart& chart) { return chart.alive; }));
  const int target = within_clusters ? 1 : num_charts;
  while (num_alive > target && !pq.empty()) {
    const MergeCandidate candidate = pq.remove_min();
    const auto [c1, c2, version1, version2] = candidate;
    if (!charts[c1].alive || !charts[c2].alive || charts[c1].version != version1 || charts[c2].version != version2)
      continue;  // The candidate is stale.
    if (!merge_is_valid(c1, c2)) continue;
    // Merge the smaller chart into the larger one.
    const bool c1_larger = charts[c1].faces.num() >= charts[c2].faces.num();
    const int ckeep = c1_larger ? c1 : c2, cremove = c1_larger ? c2 : c1;
    // Show the faces of the removed chart in the color of the kept chart, pausing in proportion to their number.
    if (visualizer && !within_clusters) {
      Array<int> indices;
      for (Face f : charts[cremove].faces) indices.push(face_index.get(f));
      visualize_faces(indices, chart_color_keys[ckeep], visualize_pause * 0.4f);
    }
    merge_charts(ckeep, cremove);
    num_alive--;
    enter_candidates(ckeep);
  }
  if (num_alive > target && !within_clusters) Warning("No more valid chart merges");
  showdf("Merged into %d charts%s\n", num_alive, within_clusters ? " within the clusters" : "");
}

// *** Boundary straightening.

// The cost of the two charts c1 and c2 if each face f of their union `union_faces` belonged to chart chart_of_face(f).
template <typename ChartOfFace>
[[nodiscard]] double pair_cost(int c1, CArrayView<Face> union_faces, ChartOfFace chart_of_face) {
  Vec2<Chart> pair;
  for (Face f : union_faces) {
    const int c = chart_of_face(f);
    Chart& chart = pair[c == c1 ? 0 : 1];
    add_face_geometry(chart, f);
    for (Edge e : mesh.edges(f)) {
      const Face ff = mesh.opp_face(f, e);
      if (!ff || chart_of_face(ff) != c) chart.perimeter += edge_length(e);
    }
  }
  double cost = 0.;
  for (const Chart& chart : pair)
    cost += chart_cost(chart.area, chart.moment1, chart.moment2, chart.normal_sum, chart.perimeter);
  return cost;
}

// Replace the boundary between two adjacent charts by the shortest path (over the mesh edges) between its two end
// corners within the union of the two charts, and reassign the faces of the union to the two sides of the path.
// Since the union is a disk and the path connects two of its boundary vertices through its interior, both
// resulting charts remain disks, and their corners and their boundaries with other charts are unchanged.  The new
// boundary is rejected if it increases the cost of the two charts: the shortest path may cut far from the original
// boundary, e.g., across one side of a bunny ear instead of along its rim, so that a chart wraps around the tip of
// the ear.  Returns true if the boundary changed.
bool straighten_by_shortest_path(int c1, int c2, CArrayView<Face> union_faces) {
  // Find the two ends of the shared path.
  Map<Vertex, int> path_degree;
  for (Edge e : charts[c1].boundary_edges)
    if (chart_across(e, c1) == c2) path_degree[mesh.vertex1(e)]++, path_degree[mesh.vertex2(e)]++;
  InlinedArray<Vertex, 2> ends;
  for (const auto& [v, degree] : path_degree)
    if (degree == 1) ends.push(v);
  if (ends.num() != 2) return false;
  const auto in_union = [&](Face f) {
    const int c = chart_of(f);
    return c == c1 || c == c2;
  };
  // A vertex is interior to the union if all its faces belong to it and it is not on the mesh boundary.
  const auto interior_to_union = [&](Vertex v) {
    return !mesh.is_boundary(v) && ranges::all_of(mesh.faces(v), [&](Face f) { return in_union(f); });
  };
  // Dijkstra's algorithm from ends[0] to ends[1] through vertices interior to the union.
  Map<Vertex, double> distance;
  Map<Vertex, Vertex> previous;
  PriorityQueue<Vertex> pq;
  distance.enter(ends[0], 0.);
  pq.enter(ends[0], 0.f);
  while (!pq.empty()) {
    const float pri = pq.min_priority();
    const Vertex v = pq.remove_min();
    if (pri > distance.get(v) * (1. + 1e-6)) continue;
    if (v == ends[1]) break;
    if (v != ends[0] && !interior_to_union(v)) continue;
    for (Vertex vv : mesh.vertices(v)) {
      if (vv != ends[1] && !interior_to_union(vv)) continue;
      // The edge must be interior to the union: both of its faces must belong to it.
      const Edge e = mesh.edge(v, vv);
      if (mesh.is_boundary(e) || !in_union(mesh.face1(e)) || !in_union(mesh.face2(e))) continue;
      const double d = distance.get(v) + edge_length(e);
      if (!distance.contains(vv) || d < distance.get(vv)) {
        distance[vv] = d;
        previous[vv] = v;
        pq.enter(vv, float(d));
      }
    }
  }
  if (!previous.contains(ends[1])) return false;
  Set<Edge> path_edges;
  for (Vertex v = ends[1]; v != ends[0]; v = previous.get(v)) path_edges.enter(mesh.edge(v, previous.get(v)));
  // Partition the faces of the union into the connected components separated by the path.
  Map<Face, int> side;
  Array<Face> stack;
  int num_components = 0;
  for (Face fseed : union_faces) {
    if (side.contains(fseed)) continue;
    side.enter(fseed, num_components);
    stack.push(fseed);
    while (stack.num()) {
      const Face f = stack.pop();
      for (Edge e : mesh.edges(f)) {
        if (path_edges.contains(e)) continue;
        const Face ff = mesh.opp_face(f, e);
        if (ff && in_union(ff) && !side.contains(ff)) side.enter(ff, num_components), stack.push(ff);
      }
    }
    num_components++;
  }
  if (num_components != 2) return false;
  // Assign each component to the chart with which it overlaps more.
  int overlap = 0;  // Number of faces of c1 in component 0 minus those in component 1.
  for (Face f : charts[c1].faces) overlap += side.get(f) == 0 ? 1 : -1;
  const int component_of_c1 = overlap >= 0 ? 0 : 1;
  const auto new_chart = [&](Face f) {
    if (!in_union(f)) return chart_of(f);
    return side.get(f) == component_of_c1 ? c1 : c2;
  };
  // Reject the path if it makes a face share two edges with the other chart (i.e., if it goes around a face whose
  // third edge is on the boundary of the union), as such a face is not allowed by "MeshToPm -strict_sharp 2".
  for (Face f : union_faces) {
    const int c = new_chart(f);
    int num_other = 0;
    for (Edge e : mesh.edges(f)) {
      const Face ff = mesh.opp_face(f, e);
      num_other += ff && in_union(ff) && new_chart(ff) != c;
    }
    if (num_other >= 2) return false;
  }
  if (!unguarded_straightening && pair_cost(c1, union_faces, new_chart) > pair_cost(c1, union_faces, chart_of))
    return false;
  bool changed = false;
  for (Face f : union_faces) {
    const int c = new_chart(f);
    if (chart_of(f) != c) changed = true, face_chart[f] = c;
  }
  return changed;
}

// Peephole straightening of the boundary between charts c1 and c2: move each face that has two consecutive edges
// on the boundary into the other chart, replacing the two edges by the third one.  This applies only if the vertex
// shared by the two edges touches no other face of its chart and does not lie on the mesh boundary, so that both
// charts remain disks and keep their corners.  Such faces are not allowed by "MeshToPm -strict_sharp 2", and they
// also make up the thin slivers along the boundary that would be bridged by an edge (see verify_charts()).
// Returns the number of faces moved.
int remove_boundary_notches(int c1, int c2, CArrayView<Face> union_faces) {
  int num_moved = 0;
  for (bool any = true; any;) {
    any = false;
    for (Face f : union_faces) {
      const int c = chart_of(f), other = c == c1 ? c2 : c1;
      Vec3<bool> to_other;
      const Vec3<Vertex> vertices = mesh.triangle_vertices(f);
      for_int(j, 3) {
        const Face ff = mesh.opp_face(f, mesh.edge(vertices[j], vertices[mod3(j + 1)]));
        to_other[j] = ff && chart_of(ff) == other;
      }
      for_int(j, 3) {
        // Edges j and j + 1 are on the boundary with the other chart, and meet at vertices[j + 1].
        if (!to_other[j] || !to_other[mod3(j + 1)] || to_other[mod3(j + 2)]) continue;
        const Vertex apex = vertices[mod3(j + 1)];
        if (mesh.is_boundary(apex)) continue;
        if (!ranges::all_of(mesh.faces(apex), [&](Face ff) { return ff == f || chart_of(ff) == other; })) continue;
        const Face ff = mesh.opp_face(f, mesh.edge(vertices[mod3(j + 2)], vertices[j]));
        if (!ff || chart_of(ff) != c) continue;  // The face must not be the whole chart.
        face_chart[f] = other;
        num_moved++;
        any = true;
        break;
      }
    }
  }
  return num_moved;
}

// Remove the slivers along the boundary between charts c1 and c2: a bridge of one chart (an interior edge whose
// two vertices touch the other chart) cuts it into two disks; if one of them touches only the other chart (and has
// at most half the faces of the two charts), move it into the other chart.  Since the sliver meets the other chart
// along a single path, both charts remain disks and keep their corners.  If `remove_all`, the sliver may have any
// size, and may touch a third chart at the two vertices of the bridge (which then remain corners).  Returns the
// number of faces moved.
int remove_boundary_slivers(int c1, int c2, CArrayView<Face> union_faces, bool remove_all) {
  const int max_sliver_faces = remove_all ? union_faces.num() : union_faces.num() / 2;
  int num_moved = 0;
  for (Face f0 : union_faces) {
    const int c = chart_of(f0), other = c == c1 ? c2 : c1;
    for (Edge e : mesh.edges(f0)) {
      const Face f1 = mesh.opp_face(f0, e);
      if (!f1 || chart_of(f1) != c) continue;
      const auto touches_other = [&](Vertex v) {
        return ranges::any_of(mesh.faces(v), [&](Face f) { return chart_of(f) == other; });
      };
      if (!touches_other(mesh.vertex1(e)) || !touches_other(mesh.vertex2(e))) continue;
      // Gather the part of chart c on the side of face f0, up to max_sliver_faces faces.
      Array<Face> part{f0};
      Set<Face> visited{f0};
      bool is_sliver = true;
      for (int i = 0; i < part.num() && is_sliver; i++) {
        for (Edge ee : mesh.edges(part[i])) {
          const Face ff = mesh.opp_face(part[i], ee);
          if (ee == e || !ff || chart_of(ff) != c || !visited.add(ff)) continue;
          if (part.num() == max_sliver_faces) {
            is_sliver = false;
            break;
          }
          part.push(ff);
        }
        for (Vertex v : mesh.vertices(part[i])) {
          if (remove_all && (v == mesh.vertex1(e) || v == mesh.vertex2(e))) continue;
          for (Face ff : mesh.faces(v))
            if (chart_of(ff) != c && chart_of(ff) != other) is_sliver = false;
        }
        for (Edge ee : mesh.edges(part[i]))
          if (mesh.is_boundary(ee)) is_sliver = false;
      }
      if (!is_sliver || visited.contains(f1)) continue;
      for (Face f : part) face_chart[f] = other;
      num_moved += part.num();
      break;
    }
  }
  return num_moved;
}

// Straighten the boundary between two adjacent charts, by a shortest path and then by peephole moves.  If
// `remove_all_slivers`, omit the shortest path, and remove all the bridges (see remove_boundary_slivers()).
// Returns true if the boundary changed.
bool straighten_boundary(int c1, int c2, bool remove_all_slivers = false) {
  Array<Face> union_faces(charts[c1].faces);
  for (Face f : charts[c2].faces) union_faces.push(f);
  bool changed = !nostraighten && !remove_all_slivers && straighten_by_shortest_path(c1, c2, union_faces);
  for (;;) {
    const int num_moved = remove_boundary_notches(c1, c2, union_faces) +
                          remove_boundary_slivers(c1, c2, union_faces, remove_all_slivers);
    if (!num_moved) break;
    changed = true;
  }
  if (!changed) return false;
  // Rebuild the faces, geometry, and boundary edges of the two charts.
  for (const int c : {c1, c2}) {
    Chart& chart = charts[c];
    chart.faces.init(0), chart.boundary_edges.clear();
    chart.area = chart.perimeter = 0.;
    chart.moment1 = chart.normal_sum = Vec3<double>(0., 0., 0.);
    chart.moment2 = {};
  }
  for (Face f : union_faces) {
    Chart& chart = charts[chart_of(f)];
    chart.faces.push(f);
    add_face_geometry(chart, f);
    for (Edge e : mesh.edges(f)) {
      const Face ff = mesh.opp_face(f, e);
      if (!ff || chart_of(ff) != chart_of(f)) chart.boundary_edges.add(e), chart.perimeter += edge_length(e);
    }
  }
  // The boundary edges of the neighboring charts are unchanged, since the boundary of the union is unchanged.
  return true;
}

void straighten_boundaries() {
  HH_TIMER("_straighten");
  int num_changed = 0;
  for_int(iter, 3) {
    int num_changed_iter = 0;
    for_int(c, charts.num()) {
      if (!charts[c].alive) continue;
      for (const auto& [cc, unused_length] : chart_neighbors(c))
        if (c < cc) num_changed_iter += straighten_boundary(c, cc);
    }
    num_changed += num_changed_iter;
    if (!num_changed_iter) break;
  }
  showdf("Straightened %d chart boundaries\n", num_changed);
  // Since two charts meet along a single path, any remaining bridge cuts off a part that (except perhaps at the
  // ends of the path) touches only the other chart.
  int num_repaired = 0;
  while (ranges::any_of(mesh.edges(), is_bridge)) {
    int num_repaired_iter = 0;
    for_int(c, charts.num()) {
      if (!charts[c].alive) continue;
      for (const auto& [cc, unused_length] : chart_neighbors(c))
        if (c < cc) num_repaired_iter += straighten_boundary(c, cc, true);
    }
    if (!num_repaired_iter) break;  // (Then verify_charts() fails.)
    num_repaired += num_repaired_iter;
  }
  if (num_repaired) showdf("Removed bridges at %d chart boundaries\n", num_repaired);
}

// *** Lloyd clustering.

// A cone (including planes and cylinders) fitted to the normals of a chart: the fitting error of a face with unit
// normal n is (axis . n - cos_angle)^2 [Julius et al. 2005].
struct ConeProxy {
  Vector axis{0.f, 0.f, 1.f};
  float cos_angle{1.f};
};

[[nodiscard]] float fit_error(const ConeProxy& proxy, const Vector& normal) {
  return square(dot(proxy.axis, normal) - proxy.cos_angle);
}

// Returns a unit eigenvector of the symmetric 3x3 matrix a for its eigenvalue lambda, or nothing if it is not unique.
[[nodiscard]] std::optional<Vec3<double>> eigenvector(const SGrid<double, 3, 3>& a, double lambda) {
  Vec3<Vec3<double>> rows;
  for_int(i, 3) for_int(j, 3) rows[i, j] = a[i, j] - (i == j ? lambda : 0.);
  Vec3<double> best{0., 0., 0.};
  for (const auto [i, j] : {V(0, 1), V(0, 2), V(1, 2)}) {
    const Vec3<double> candidate = cross(rows[i], rows[j]);
    if (mag2(candidate) > mag2(best)) best = candidate;
  }
  double scale = 0.;
  for_int(i, 3) for_int(j, 3) scale = max(scale, abs(a[i, j]));
  if (!(mag(best) > 1e-9 * square(max(scale, 1e-30)))) return {};
  return best / mag(best);
}

// Fit a cone to the normals of the faces (by index): for a given axis, the best cos_angle is the area-weighted
// mean of axis . n, and the best axis minimizes the area-weighted variance of axis . n, i.e., it is the
// eigenvector of the smallest eigenvalue of the covariance of the normals.  (A planar region has any axis; its
// mean normal is used.)
[[nodiscard]] ConeProxy fit_cone(CArrayView<int> indices) {
  double area = 0.;
  Vec3<double> mean{0., 0., 0.};
  SGrid<double, 3, 3> moment{};
  for (const int index : indices) {
    const FaceInfo& info = face_infos[index];
    const Vec3<double> n = convert<double>(info.smooth_normal);
    area += info.area;
    mean += n * info.area;
    for_int(i, 3) for_int(j, 3) moment[i, j] += info.area * n[i] * n[j];
  }
  assertx(area > 0.);
  mean /= area;
  SGrid<double, 3, 3> covariance;
  for_int(i, 3) for_int(j, 3) covariance[i, j] = moment[i, j] / area - mean[i] * mean[j];
  Vec3<double> axis = mean;
  if (const auto vector = eigenvector(covariance, smallest_eigenvalue(covariance)); vector && mag(mean) < .999)
    axis = *vector;
  if (!(mag(axis) > 0.)) axis = Vec3<double>(0., 0., 1.);
  axis /= mag(axis);
  double cos_angle = dot(axis, mean);
  if (cos_angle < 0.) axis = -axis, cos_angle = -cos_angle;
  return {Vector(convert<float>(axis)), float(min(cos_angle, 1.))};
}

struct Cluster {
  int seed;  // Face index.
  ConeProxy proxy;
  double target_area{0.};  // Area used in the compactness term: the area of the cluster after the previous flood.
  double area{0.};
  double curvature{0.};
  Vec3<double> normal_sum{0., 0., 0.};  // Integral of n dA.
};
Array<Cluster> clusters;

double mesh_area = 0.;

[[nodiscard]] int add_cluster(int seed) {
  ConeProxy proxy;
  proxy.axis = face_infos[seed].smooth_normal;
  // Initially, the target area is the mean area of the clusters (for the initial seeds, the number of seeds is not
  // yet known, so it is set in cluster_lloyd()).
  clusters.push(Cluster{seed, proxy, clusters.num() ? mesh_area / clusters.num() : mesh_area});
  return clusters.num() - 1;
}

// The cost of adding face t to cluster k, reached at in-chart distance `distance` from its seed, or infinity if
// the face does not fit the cone.  It combines the fitting error F (plus a floor, so that compactness still
// matters where all faces fit, e.g., on planes and cylinders), the compactness pi * distance^2 / cluster_area, and
// the ratio of the lengths of the face edges outside and inside the cluster [Julius et al. 2005].  The cluster
// area is that of the previous flood rather than the current (growing) one, so that the clusters compete on equal
// terms during the flood and the Lloyd iterations converge.  If `relax_fit`, a face that does not fit has the cost
// of the fitting threshold.
[[nodiscard]] double growth_cost(int k, int t, double distance, bool relax_fit) {
  const FaceInfo& info = face_infos[t];
  const Cluster& cluster = clusters[k];
  float error = fit_error(cluster.proxy, info.smooth_normal);
  if (error > fit_max) {
    if (!relax_fit) return BIGFLOAT;
    error = fit_max;
  }
  const double compactness = max(D_TAU / 2. * square(distance) / max(cluster.target_area, 1e-30), 1e-6);
  double inner = 0., outer = 0.;
  for_int(j, 3)(info.neighbors[j] >= 0 && face_cluster[info.neighbors[j]] == k ? inner : outer) +=
      info.edge_lengths[j];
  const double straightness = max(outer / max(inner, 1e-30), 1e-6);
  return (error + fit_floor * fit_max) * pow(compactness, double(compactness_exponent)) *
         pow(straightness, double(straightness_exponent));
}

// Returns true if adding face t to cluster k keeps its normal coherence |integral of n dA| / area at least
// min_normal_coherence.  (A half cylinder has a coherence of 2 / pi; a chart folding over the tip of a thin sheet,
// such as a bunny ear, has a low coherence because the normals on the two sides of the sheet cancel out.)
[[nodiscard]] bool keeps_normal_coherence(int k, int t) {
  const FaceInfo& info = face_infos[t];
  const Cluster& cluster = clusters[k];
  return mag(cluster.normal_sum + convert<double>(info.normal) * info.area) >=
         min_normal_coherence * (cluster.area + info.area);
}

[[nodiscard]] bool vertex_touches_cluster(Vertex v, int k) {
  return ranges::any_of(mesh.faces(v), [&](Face f) { return face_cluster[face_index.get(f)] == k; });
}

// Returns true if adding face t to cluster k keeps the clusters valid charts: (1) the cluster remains a disk: if
// the face shares a single edge with the cluster, its opposite vertex must not already touch the cluster; and (2)
// no cluster gets a bridge, i.e., an interior edge whose two vertices both touch the same other cluster (which
// would make the chart boundaries degenerate when "MeshToPm -strict_sharp 2" collapses edges); condition (2) is
// ignored if `allow_bridges`.
[[nodiscard]] bool keeps_valid_charts(int k, int t, bool allow_bridges) {
  const FaceInfo& info = face_infos[t];
  int num_shared = 0, shared_j = -1;
  for_int(j, 3) {
    if (info.neighbors[j] >= 0 && face_cluster[info.neighbors[j]] == k) num_shared++, shared_j = j;
  }
  if (num_shared == 1 && vertex_touches_cluster(info.vertices[mod3(shared_j + 2)], k)) return false;
  if (allow_bridges) return true;
  // The edges shared with cluster k become interior to it.
  for_int(j, 3) {
    if (info.neighbors[j] < 0 || face_cluster[info.neighbors[j]] != k) continue;
    const Vertex v1 = info.vertices[j], v2 = info.vertices[mod3(j + 1)];
    for (Face f : mesh.faces(v1)) {
      const int kk = face_cluster[face_index.get(f)];
      if (kk >= 0 && kk != k && f != info.face && vertex_touches_cluster(v2, kk)) return false;
    }
  }
  // The vertices of the face now touch cluster k, so the interior edges of other clusters at these vertices must
  // not have their other vertex touching cluster k.
  for (const Vertex v : info.vertices) {
    for (const Vertex w : mesh.vertices(v)) {
      const Edge e = mesh.edge(v, w);
      const Face f1 = mesh.face1(e), f2 = mesh.face2(e);
      if (!f2 || f1 == info.face || f2 == info.face) continue;
      const int kk = face_cluster[face_index.get(f1)];
      if (kk < 0 || kk == k || face_cluster[face_index.get(f2)] != kk) continue;
      if (vertex_touches_cluster(w, k)) return false;
    }
  }
  return true;
}

// Assign the faces to the clusters by growing them from their seeds, in order of increasing cost, subject to the
// fitting threshold (unless `ignore_fit`), the curvature budget, and the validity of the charts.  The faces that
// are not assigned are returned as `misfit`; they are then assigned with the fitting threshold relaxed and finally
// with bridges allowed (which charts_from_clusters() then resolves), so that only the curvature budget and the
// disk constraint can leave faces unassigned.
void flood_clusters(bool ignore_fit, Array<bool>& misfit) {
  fill(face_cluster, -1);
  struct Candidate {
    double cost;
    int face, cluster;
    double distance;
    bool operator>(const Candidate& other) const { return cost > other.cost; }
  };
  std::priority_queue<Candidate, std::vector<Candidate>, std::greater<>> pq;
  const double budget = curvature_budget * D_TAU;
  bool relax_fit = ignore_fit, allow_bridges = false;
  Array<double> face_distance(face_infos.num());
  const auto enter_neighbors = [&](int k, int t) {
    for_int(j, 3) {
      const int u = face_infos[t].neighbors[j];
      if (u < 0 || face_cluster[u] >= 0) continue;
      const double distance_u = face_distance[t] + dist<double>(face_infos[t].centroid, face_infos[u].centroid);
      const double cost = growth_cost(k, u, distance_u, relax_fit);
      if (cost < BIGFLOAT) pq.push({cost, u, k, distance_u});
    }
  };
  const auto assign = [&](int k, int t, double distance) {
    face_cluster[t] = k;
    face_distance[t] = distance;
    clusters[k].area += face_infos[t].area;
    clusters[k].curvature += face_infos[t].curvature;
    clusters[k].normal_sum += convert<double>(face_infos[t].normal) * face_infos[t].area;
    enter_neighbors(k, t);
  };
  const auto flood = [&] {
    while (!pq.empty()) {
      const Candidate candidate = pq.top();
      pq.pop();
      const auto [cost, t, k, distance] = candidate;
      if (face_cluster[t] >= 0) continue;
      // The cost may have increased since the candidate was entered (as the cluster grew); if so, enter it again.
      const double current_cost = growth_cost(k, t, distance, relax_fit);
      if (current_cost >= BIGFLOAT) continue;
      if (current_cost > cost * (1. + 1e-6) && !pq.empty() && current_cost > pq.top().cost) {
        pq.push({current_cost, t, k, distance});
        continue;
      }
      if (abs(clusters[k].curvature + face_infos[t].curvature) > budget || !keeps_normal_coherence(k, t) ||
          !keeps_valid_charts(k, t, allow_bridges))
        continue;
      assign(k, t, distance);
    }
  };
  for (Cluster& cluster : clusters) {
    cluster.area = cluster.curvature = 0.;
    cluster.normal_sum = Vec3<double>(0., 0., 0.);
  }
  for_int(k, clusters.num()) assign(k, clusters[k].seed, 0.);
  flood();
  misfit.init(face_infos.num());
  for_int(t, face_infos.num()) misfit[t] = face_cluster[t] < 0;
  const auto reflood = [&] {
    for_int(t, face_infos.num()) if (face_cluster[t] >= 0) enter_neighbors(face_cluster[t], t);
    flood();
  };
  if (!relax_fit) relax_fit = true, reflood();
  allow_bridges = true;
  reflood();
}

// For each face (by index), its distance (over the face centroids) from the boundary of its region, where each
// region is a set of faces with the same value in `assignment` (e.g., a cluster, or -1 for the unassigned faces).
[[nodiscard]] Array<double> distances_from_region_boundaries(CArrayView<int> assignment) {
  const int nf = face_infos.num();
  Array<double> distances(nf, BIGFLOAT);
  std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pq;
  for_int(t, nf) {
    if (ranges::any_of(face_infos[t].neighbors, [&](int u) { return u < 0 || assignment[u] != assignment[t]; }))
      distances[t] = 0., pq.emplace(0., t);
  }
  while (!pq.empty()) {
    const auto [d, t] = pq.top();
    pq.pop();
    if (d > distances[t]) continue;
    for (const int u : face_infos[t].neighbors) {
      if (u < 0 || assignment[u] != assignment[t]) continue;
      const double du = d + dist<double>(face_infos[t].centroid, face_infos[u].centroid);
      if (du < distances[u]) distances[u] = du, pq.emplace(du, u);
    }
  }
  return distances;
}

// Create a cluster for each connected component of misfit faces that contains an unassigned face or whose area is
// at least `min_area`, seeded at its most interior face.  Returns the number of new clusters.
int seed_misfit_faces(CArrayView<bool> misfit, double min_area) {
  Array<int> region(face_infos.num());
  for_int(t, face_infos.num()) region[t] = misfit[t] ? -1 : 0;
  const Array<double> distances = distances_from_region_boundaries(region);
  Array<bool> visited(face_infos.num(), false);
  int num_new = 0;
  for_int(t0, face_infos.num()) {
    if (!misfit[t0] || visited[t0]) continue;
    int best = t0;
    double area = 0.;
    bool any_unassigned = false;
    Array<int> stack{t0};
    visited[t0] = true;
    while (stack.num()) {
      const int t = stack.pop();
      area += face_infos[t].area;
      any_unassigned |= face_cluster[t] < 0;
      if (distances[t] > distances[best]) best = t;
      for (const int u : face_infos[t].neighbors)
        if (u >= 0 && misfit[u] && !visited[u]) visited[u] = true, stack.push(u);
    }
    if (area < min_area && !any_unassigned) continue;
    (void)add_cluster(best);
    num_new++;
  }
  return num_new;
}

void refit_proxies() {
  for (Cluster& cluster : clusters)
    if (cluster.area > 0.) cluster.target_area = cluster.area;
  Array<Array<int>> cluster_faces(clusters.num());
  for_int(t, face_infos.num()) if (face_cluster[t] >= 0) cluster_faces[face_cluster[t]].push(t);
  for_int(k, clusters.num()) if (cluster_faces[k].num()) clusters[k].proxy = fit_cone(cluster_faces[k]);
}

// Move the seed of each cluster to its most interior face or (seed_rule "fit") to the most interior of its 10
// best-fitting faces.
void relocate_seeds() {
  const Array<double> interior = distances_from_region_boundaries(face_cluster);
  Array<Array<int>> cluster_faces(clusters.num());
  for_int(t, face_infos.num()) if (face_cluster[t] >= 0) cluster_faces[face_cluster[t]].push(t);
  for_int(k, clusters.num()) {
    Array<int>& faces = cluster_faces[k];
    if (faces.empty()) continue;
    if (seed_rule == "fit") {
      const int count = min(10, faces.num());
      std::partial_sort(faces.begin(), faces.begin() + count, faces.end(), [&](int t1, int t2) {
        return fit_error(clusters[k].proxy, face_infos[t1].smooth_normal) <
               fit_error(clusters[k].proxy, face_infos[t2].smooth_normal);
      });
      faces.resize(count);
    } else if (seed_rule != "interior") {
      assertnever("Unknown seed_rule '" + seed_rule + "'");
    }
    clusters[k].seed = *ranges::max_element(faces, [&](int t1, int t2) { return interior[t1] < interior[t2]; });
  }
}

// Initial seeds by farthest-point sampling over the face centroids (distances along the surface).
void seed_farthest_points(int num_seeds) {
  const int nf = face_infos.num();
  Array<double> distances(nf, BIGFLOAT);
  const auto update_distances = [&](int seed) {
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pq;
    distances[seed] = 0.;
    pq.emplace(0., seed);
    while (!pq.empty()) {
      const auto [d, t] = pq.top();
      pq.pop();
      if (d > distances[t]) continue;
      for (const int u : face_infos[t].neighbors) {
        if (u < 0) continue;
        const double du = d + dist<double>(face_infos[t].centroid, face_infos[u].centroid);
        if (du < distances[u]) distances[u] = du, pq.emplace(du, u);
      }
    }
  };
  update_distances(0);
  int seed = narrow_cast<int>(ranges::max_element(distances) - distances.begin());
  fill(distances, BIGFLOAT);
  for_int(i, num_seeds) {
    (void)add_cluster(seed);
    update_distances(seed);
    seed = narrow_cast<int>(ranges::max_element(distances) - distances.begin());
    // (A component of the mesh not yet reached has infinite distance, and is seeded next.)
  }
}

// Initial seeds at the most interior faces of the charts obtained by greedy merging.
void seed_from_greedy_charts(int num_seeds) {
  initialize_charts();
  const int saved_num_charts = num_charts;
  num_charts = num_seeds;
  merge_greedily();
  num_charts = saved_num_charts;
  Array<int> face_charts(face_infos.num());
  for_int(t, face_infos.num()) face_charts[t] = chart_of(face_infos[t].face);
  const Array<double> interior = distances_from_region_boundaries(face_charts);
  Map<int, int> best_face;  // Most interior face of each chart.
  for_int(t, face_infos.num()) {
    const int c = face_charts[t];
    if (!best_face.contains(c) || interior[t] > interior[best_face.get(c)]) best_face[c] = t;
  }
  for (const auto& [c, t] : best_face) (void)add_cluster(t);
}

// Move each face that shares two edges with another cluster into that cluster (which fills a notch of that cluster
// and removes a protrusion of its own, so both remain disks), as required for chart boundaries preserved by a PM
// ("MeshToPm -strict_sharp 2").  Returns the number of faces moved.
int remove_cluster_protrusions() {
  int num_moved = 0;
  for (bool any = true; any;) {
    any = false;
    for_int(t, face_infos.num()) {
      const Vec3<int>& neighbors = face_infos[t].neighbors;
      for_int(j, 3) {
        const int u1 = neighbors[j], u2 = neighbors[mod3(j + 1)];
        if (u1 < 0 || u2 < 0) continue;
        const int k = face_cluster[u1];
        if (face_cluster[u2] != k || k == face_cluster[t]) continue;
        face_cluster[t] = k;
        num_moved++;
        any = true;
        break;
      }
    }
  }
  return num_moved;
}

// Partition the faces into clusters by Lloyd iterations: flood the clusters from their seeds, seed new clusters in
// the large regions that fit no cluster, refit the cone proxies, and move the seeds.
void cluster_lloyd() {
  HH_TIMER("_lloyd");
  const int nf = face_infos.num();
  face_cluster.init(nf, -1);
  clusters.clear();
  const int num_seeds = lloyd_seeds ? lloyd_seeds : max(num_charts, 1);
  mesh_area = 0.;
  for (const FaceInfo& info : face_infos) mesh_area += info.area;
  if (lloyd_init == "farthest") {
    seed_farthest_points(num_seeds);
  } else if (lloyd_init == "greedy") {
    seed_from_greedy_charts(num_seeds);
  } else {
    assertnever("Unknown lloyd_init '" + lloyd_init + "'");
  }
  for (Cluster& cluster : clusters) cluster.target_area = mesh_area / clusters.num();
  Array<int> previous(nf, -1);
  Array<bool> misfit;
  for_int(iter, lloyd_iterations) {
    // In the first iteration, the proxies are not yet fitted to the clusters, so the fitting threshold is ignored.
    flood_clusters(iter == 0, misfit);
    const int num_misfit = int(ranges::count(misfit, true));
    const int num_unassigned = int(ranges::count(face_cluster, -1));
    // Seed new clusters in the large regions that do not fit the clusters.
    const double min_area = min_area_fraction * mesh_area / clusters.num();
    const int num_new = num_misfit ? seed_misfit_faces(misfit, min_area) : 0;
    int num_changed = 0;
    for_int(t, nf) num_changed += face_cluster[t] != previous[t];
    visualize_charts(face_cluster, visualize_pause);
    showdf("Lloyd iteration %3d: %6d clusters, %9d faces changed, %7d misfit, %6d unassigned, %4d new clusters\n",
           iter, clusters.num() - num_new, num_changed, num_misfit, num_unassigned, num_new);
    previous = face_cluster;
    refit_proxies();
    if (!num_new && num_changed < nf / 100) break;
    relocate_seeds();
  }
  // Ensure that all faces are assigned (the seed of a new cluster is always assigned).
  for (;;) {
    flood_clusters(false, misfit);
    if (!ranges::count(face_cluster, -1)) break;
    (void)seed_misfit_faces(misfit, BIGFLOAT);
    refit_proxies();
  }
  const int num_moved = remove_cluster_protrusions();
  visualize_charts(face_cluster, 10.f * visualize_pause);
  showdf("Lloyd clustering: %d clusters (%d protruding faces moved)\n", clusters.num(), num_moved);
}

// Replace the per-face charts by the Lloyd clusters, by greedily merging the faces within each cluster, subject to
// merge_is_valid(), so that the charts have the topology required by "MeshToPm -strict_sharp 2".  (A cluster with
// a narrow neck, across which another cluster touches it on both sides, remains split into several charts.)
void charts_from_clusters() {
  initialize_charts();
  merge_greedily(true);
  // For -visualize, keep the color of each cluster for its (first) chart.
  Set<int> used_clusters;
  for_int(c, charts.num()) {
    if (!charts[c].alive) continue;
    const int k = face_cluster[face_index.get(charts[c].faces[0])];
    chart_color_keys[c] = used_clusters.add(k) ? k : clusters.num() + c;
  }
}

// Merge each chart that is small (relative to the mean chart area) or that lacks corners into the
// neighbor giving the lowest merge cost, if valid.
void merge_small_charts() {
  double total_area = 0.;
  int num_alive = 0;
  for (const Chart& chart : charts)
    if (chart.alive) total_area += chart.area, num_alive++;
  const double min_area = min_area_fraction * total_area / max(num_alive, 1);
  int num_merged = 0;
  for (bool any = true; any;) {
    any = false;
    for_int(c, charts.num()) {
      if (!charts[c].alive) continue;
      const bool too_few_corners = !has_enough_corners(boundary_vertices(c), c, c);
      if (charts[c].area >= min_area && !too_few_corners) continue;
      int best = -1;
      double best_cost = BIGFLOAT;
      for (const auto& [cc, shared_length] : chart_neighbors(c)) {
        const double cost = merge_cost(c, cc, shared_length);
        if (cost < best_cost && merge_is_valid(c, cc)) best = cc, best_cost = cost;
      }
      if (best < 0) continue;
      const bool c_larger = charts[c].faces.num() >= charts[best].faces.num();
      merge_charts(c_larger ? c : best, c_larger ? best : c);
      num_merged++;
      any = true;
    }
  }
  showdf("Merged %d small charts or charts with too few corners\n", num_merged);
}

// *** Input and output.

// Remove the wedge ids ("wid") of the mesh, if any, because MeshToPm would let them take precedence over the chart
// boundaries, across which each vertex needs separate wedges.
void remove_wedge_ids() {
  int num_removed = 0;
  const auto remove = [&](auto element) {
    if (!GMesh::string_has_key(mesh.get_string(element), "wid")) return;
    mesh.update_string(element, "wid", nullptr);
    num_removed++;
  };
  for (Vertex v : mesh.vertices()) {
    remove(v);
    for (Corner c : mesh.corners(v)) remove(c);
  }
  if (num_removed) showdf("Removed the wedge ids of the input mesh\n");
}

// Verify that each chart is a disk (connected, with Euler characteristic 1, and with a single fan of faces around
// each vertex) with enough corners, and that the charts can be preserved by a PM
// ("MeshToPm -strict_sharp 2"): no face shares two edges with the same other chart, and no chart has a bridge.
void verify_charts() {
  const int nf = face_infos.num();
  Array<int> face_charts(nf);
  for_int(t, nf) face_charts[t] = chart_of(face_infos[t].face);
  Map<int, int> euler_characteristic;  // Of each chart: V - E + F.
  for_int(t, nf) euler_characteristic[face_charts[t]]++;
  for (Vertex v : mesh.vertices()) {
    Set<int> vertex_charts;
    for (Face f : mesh.faces(v)) vertex_charts.add(face_charts[face_index.get(f)]);
    for (const int c : vertex_charts) euler_characteristic[c]++;
  }
  for (Edge e : mesh.edges()) {
    const int c1 = face_charts[face_index.get(mesh.face1(e))];
    const Face f2 = mesh.face2(e);
    const int c2 = f2 ? face_charts[face_index.get(f2)] : c1;
    euler_characteristic[c1]--;
    if (c2 != c1) euler_characteristic[c2]--;
  }
  for (Vertex v : mesh.vertices()) {
    // The faces of a chart around v form a single fan iff their number minus the number of edges interior to the
    // chart at v is at most 1.
    Map<int, int> fans;
    for (Face f : mesh.faces(v)) fans[face_charts[face_index.get(f)]]++;
    for (Edge e : mesh.edges(v)) {
      const Face f2 = mesh.face2(e);
      const int c1 = face_charts[face_index.get(mesh.face1(e))];
      if (f2 && face_charts[face_index.get(f2)] == c1) fans[c1]--;
    }
    for (const auto& [c, num] : fans) assertx(num <= 1);
  }
  Array<bool> visited(nf, false);
  Set<int> traversed_charts;
  for_int(t0, nf) {
    if (visited[t0]) continue;
    const int c = face_charts[t0];
    // A connected chart is a disk iff its Euler characteristic is 1, and a single traversal must visit all its faces.
    assertx(traversed_charts.add(c));  // Else the chart is not connected.
    assertx(euler_characteristic.get(c) == 1);
    Array<int> stack{t0};
    visited[t0] = true;
    while (stack.num()) {
      for (const int u : face_infos[stack.pop()].neighbors)
        if (u >= 0 && !visited[u] && face_charts[u] == c) visited[u] = true, stack.push(u);
    }
  }
  for_int(c, charts.num()) {
    if (!charts[c].alive) continue;
    assertx(has_enough_corners(boundary_vertices(c), c, c));
  }
  for_int(t, nf) {
    const Vec3<int>& neighbors = face_infos[t].neighbors;
    for_int(j, 3) {
      const int u1 = neighbors[j], u2 = neighbors[mod3(j + 1)];
      if (u1 >= 0 && u2 >= 0) assertx(!(face_charts[u1] == face_charts[u2] && face_charts[u1] != face_charts[t]));
    }
  }
  assertx(ranges::none_of(mesh.edges(), is_bridge));
}

void write_charts() {
  // MeshToPm requires all the faces of a chart to have the same attributes.
  Map<int, string> chart_string;
  const bool attributes_vary = ranges::any_of(mesh.ordered_faces(), [&](Face f) {
    const char* s = mesh.get_string(f);
    string face_string = s ? s : "";
    if (s && GMesh::string_has_key(s, "matid")) face_string = GMesh::string_update(face_string, "matid", nullptr);
    bool is_new;
    return chart_string.enter(chart_of(f), face_string, is_new) != face_string;
  });
  if (attributes_vary) Warning("Removing the face attributes, because they vary within the charts");
  // Renumber the charts consecutively, in the order of their first face.
  Map<int, int> chart_index;
  string str;
  for (Face f : mesh.ordered_faces()) {
    const int c = chart_of(f);
    if (!chart_index.contains(c)) chart_index.enter(c, chart_index.num());
    const int index = chart_index.get(c);
    if (attributes_vary) mesh.set_string(f, nullptr);
    mesh.update_string(f, "matid", csform(str, "%d", index));
  }
  if (toply) {
    mesh.to_ply().write_ply(std::cout);
  } else {
    mesh.write(std::cout);
  }
  std::cout.flush();
}

}  // namespace

int main(int argc, const char** argv) {
  keep_diagnostics_out_of_stdout_if_arg(argc, argv, "-toply");
  ParseArgs args(argc, argv);
  HH_ARGSC("A triangle mesh is read from stdin or first arg.  Subsequent options are:");
  HH_ARGSP(num_charts, "n : desired number of charts");
  args.f("-toply[", toply, ": write the mesh as PLY rather than .m");
  HH_ARGSP(normal_weight, "w : weight of normal deviation vs. planarity error");
  HH_ARGSP(compactness_weight, "w : weight of squared perimeter vs. planarity error");
  HH_ARGSF(nostraighten, ": straighten the chart boundaries only by peephole moves, not by shortest paths");
  HH_ARGSF(unguarded_straightening, ": accept the shortest paths even if they increase the chart costs (as before)");
  HH_ARGSP(method, "name : greedy (pair merging) or lloyd (cluster + merge)");
  HH_ARGSC("Lloyd clustering (with -num_charts 0, its number of charts is kept):");
  HH_ARGSP(lloyd_init, "name : initial seeds: farthest (points) or greedy (charts)");
  HH_ARGSP(lloyd_seeds, "n : number of initial seeds (default num_charts)");
  HH_ARGSP(lloyd_iterations, "n : maximum number of iterations");
  HH_ARGSP(fit_max, "f : maximum cone-fitting error of a face");
  HH_ARGSP(fit_floor, "f : floor added to fit error, as a fraction of fit_max");
  HH_ARGSP(normal_smoothing, "n : iterations of face-normal smoothing for cone fitting");
  HH_ARGSP(compactness_exponent, "a : exponent of the compactness term");
  HH_ARGSP(straightness_exponent, "b : exponent of the boundary-straightness term");
  HH_ARGSP(curvature_budget, "k : max chart |integrated Gaussian curvature|, in 2*pi");
  HH_ARGSP(min_normal_coherence, "f : minimum |integral of n dA| / area of a chart");
  HH_ARGSP(seed_rule, "name : seed relocation: interior or fit");
  HH_ARGSP(min_area_fraction, "f : merge charts smaller than this fraction of mean area");
  HH_ARGSF(visualize, ": show the progress in a G3dOGL viewer");
  HH_ARGSP(visualize_pause, "secs : pause after each step shown (10x after each stage)");
  HH_ARGSC("Examples:");
  HH_ARGSC("  MeshChartify bunny.orig.m -num_charts 50 >bunny.charts.m");
  HH_ARGSC("  MeshToPm bunny.charts.m -strict_sharp 2 >bunny.charts.pm");
  HH_ARGSC("  AtlasParam bunny.charts.pm -texture_size 1024 >bunny.atlas.m");
  HH_ARGSC("  MeshChartify bunny.orig.m -method lloyd -num_charts 0 -lloyd_seeds 50 -visualize >bunny.lloyd.m");
  HH_ARGSC("  MeshChartify bunny.orig.m -method lloyd -num_charts 50 -lloyd_seeds 100 >bunny.lloyd50.m");

  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  const string filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  RFile fi(filename);
  GMeshInput input(fi());
  showff("%s", args.header().c_str());
  Timer timer("MeshChartify", Timer::EMode::always);
  args.parse();
  assertx(num_charts >= (method == "lloyd" ? 0 : 1) && normal_weight >= 0.f && compactness_weight >= 0.f);
  input.read(mesh);
  if (mesh.empty()) assertnever("The mesh has no faces");
  remove_wedge_ids();
  const Bbox bbox{mesh.vertices() | views::transform([](Vertex v) { return mesh.point(v); })};
  mesh_diagonal = mag(bbox[1] - bbox[0]);

  compute_face_infos();
  if (visualize) create_visualizer(filename);
  if (method == "greedy") {
    initialize_charts();
    merge_greedily();
  } else if (method == "lloyd") {
    cluster_lloyd();
    charts_from_clusters();
    visualize_current_charts(10.f * visualize_pause);
    merge_small_charts();
    visualize_current_charts(10.f * visualize_pause);
    if (num_charts) {
      merge_greedily();
      visualize_current_charts(20.f * visualize_pause);
    }
  } else {
    assertnever("Unknown method '" + method + "'");
  }
  straighten_boundaries();
  visualize_current_charts(0.f);
  verify_charts();
  timer.terminate();
  hh_clean_up();
  write_charts();
  return 0;
}
