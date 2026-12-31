// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasParam/AtlasMapper.h"

#include "progs/AtlasParam/AtlasVisualizer.h"

#include "libHh/BrentMinimize.h"
#include "libHh/ConsoleProgress.h"
#include "libHh/Parallel.h"
#include "libHh/RangeOp.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"

namespace hh {

namespace {

// Notation: the parameterization maps each surface triangle (with 3D vertex positions) to a domain triangle (with
// 2D uv vertex positions).  The stretch of a triangle is measured on the inverse affine map from the domain
// triangle to the surface triangle, whose Jacobian J is a 3x2 matrix.  The squared L2 stretch norm of the triangle
// is trace(J^T J) / 2, i.e., the mean of the two squared singular values of J [Sander et al. 2001].

using Uvd = Vec2<double>;  // Uv coordinates in double precision, for robust geometric computations.

constexpr double k_huge_energy = 1e30;  // Finite stand-in for the energy of an inverted or degenerate triangle.

[[nodiscard]] Uvd to_uvd(const Uv& uv) { return Uvd(uv[0], uv[1]); }

[[nodiscard]] double cross2d(const Uvd& vec1, const Uvd& vec2) { return vec1[0] * vec2[1] - vec1[1] * vec2[0]; }

// Returns twice the signed area of the domain triangle; it is positive if the triangle has ccw orientation.
[[nodiscard]] double twice_signed_area(const Uvd& uv0, const Uvd& uv1, const Uvd& uv2) {
  return cross2d(uv1 - uv0, uv2 - uv0);
}

// The face metric (see AtlasMapper::FaceEdgeMetric) is a symmetric 2x2 matrix G expressed in terms of the two face
// edge vectors emanating from the face's first corner.  If E1 and E2 are the surface edge vectors (from corner 0
// to corners 1 and 2), the geometric metric is surface_area * [E1.E1 E1.E2; E1.E2 E2.E2].  The integrated squared
// stretch of the face for a domain triangle with edge vectors e1 and e2 is then
//   (edge_metric_11 * e1.e1 - 2 * edge_metric_01 * e1.e2 + edge_metric_00 * e2.e2) / (2 * cross(e1, e2)^2),
// because the Gram matrix [e1.e1 e1.e2; e1.e2 e2.e2] of the domain edge vectors has determinant cross(e1, e2)^2.
// This representation is invariant to rigid motions of the surface triangle, and it directly represents the
// integrated metric tensors (IMT) of signal-specialized parameterization [Sander et al. 2002].
using FaceEdgeMetric = AtlasMapper::FaceEdgeMetric;

[[nodiscard]] FaceEdgeMetric operator+(const FaceEdgeMetric& metric1, const FaceEdgeMetric& metric2) {
  return {metric1.edge_metric_00 + metric2.edge_metric_00, metric1.edge_metric_01 + metric2.edge_metric_01,
          metric1.edge_metric_11 + metric2.edge_metric_11};
}

[[nodiscard]] FaceEdgeMetric operator*(const FaceEdgeMetric& metric, double factor) {
  return {metric.edge_metric_00 * factor, metric.edge_metric_01 * factor, metric.edge_metric_11 * factor};
}

// An integrated metric tensor expressed in the coordinates of the domain (u, v), as a symmetric 2x2 matrix.
// The tensors of different faces can be summed in this common frame [Sander et al. 2002, Section 4.1].
struct UvMetricTensor {
  double m00{0.};
  double m01{0.};
  double m11{0.};
};

[[nodiscard]] UvMetricTensor operator+(const UvMetricTensor& tensor1, const UvMetricTensor& tensor2) {
  return {tensor1.m00 + tensor2.m00, tensor1.m01 + tensor2.m01, tensor1.m11 + tensor2.m11};
}

[[nodiscard]] UvMetricTensor operator*(const UvMetricTensor& tensor, double factor) {
  return {tensor.m00 * factor, tensor.m01 * factor, tensor.m11 * factor};
}

// Given a face metric G and the domain triangle of the face, returns the tensor M in domain coordinates.  With the
// domain edge matrix P = [e1 e2] (2x2, columns e1 and e2), the relation is G = P^T M P, so M = P^-T G P^-1.
[[nodiscard]] UvMetricTensor uv_metric_from_edge_metric(const FaceEdgeMetric& metric, const Vec3<Uvd>& uvds) {
  const Uvd e1 = uvds[1] - uvds[0], e2 = uvds[2] - uvds[0];
  const double determinant = cross2d(e1, e2);
  assertx(determinant != 0.);
  // The rows of P^-1 are r1 = (e2[1], -e2[0]) / det and r2 = (-e1[1], e1[0]) / det, so M = R^T G R with R = P^-1.
  const Uvd row1 = Uvd(e2[1], -e2[0]) / determinant, row2 = Uvd(-e1[1], e1[0]) / determinant;
  const double g00 = metric.edge_metric_00, g01 = metric.edge_metric_01, g11 = metric.edge_metric_11;
  const auto entry = [&](int i, int j) {
    return g00 * row1[i] * row1[j] + g01 * (row1[i] * row2[j] + row2[i] * row1[j]) + g11 * row2[i] * row2[j];
  };
  return {entry(0, 0), entry(0, 1), entry(1, 1)};
}

// Given a tensor M in domain coordinates and a domain triangle, returns the face metric G = P^T M P.
[[nodiscard]] FaceEdgeMetric edge_metric_from_uv_metric(const UvMetricTensor& tensor, const Vec3<Uvd>& uvds) {
  const Uvd e1 = uvds[1] - uvds[0], e2 = uvds[2] - uvds[0];
  const auto bilinear = [&](const Uvd& x, const Uvd& y) {
    return tensor.m00 * x[0] * y[0] + tensor.m01 * (x[0] * y[1] + x[1] * y[0]) + tensor.m11 * x[1] * y[1];
  };
  return {bilinear(e1, e1), bilinear(e1, e2), bilinear(e2, e2)};
}

// Returns trace(G * Gram^-1), where Gram is the Gram matrix of the surface edge vectors; for a signal metric G,
// this is the integral over the face of the squared norm of the surface gradient of the signal (its Dirichlet
// energy).
[[nodiscard]] double face_dirichlet_energy(const FaceEdgeMetric& metric, const Vec3<Point>& triangle) {
  const Vec3<double> edge1 = convert<double>(triangle[1] - triangle[0]);
  const Vec3<double> edge2 = convert<double>(triangle[2] - triangle[0]);
  const double gram_determinant = mag2(cross(edge1, edge2));
  if (!(gram_determinant > 0.)) return 0.;
  return (metric.edge_metric_00 * dot(edge2, edge2) - 2. * metric.edge_metric_01 * dot(edge1, edge2) +
          metric.edge_metric_11 * dot(edge1, edge1)) /
         gram_determinant;
}

[[nodiscard]] double surface_triangle_area(const Vec3<Point>& triangle) { return sqrt(area2(triangle)); }

[[nodiscard]] FaceEdgeMetric geometric_face_edge_metric(const Vec3<Point>& triangle) {
  const Vec3<double> edge1 = convert<double>(triangle[1] - triangle[0]);
  const Vec3<double> edge2 = convert<double>(triangle[2] - triangle[0]);
  const double area = mag(cross(edge1, edge2)) / 2.;
  return {area * dot(edge1, edge1), area * dot(edge1, edge2), area * dot(edge2, edge2)};
}

// Returns the integrated squared L2 stretch of a face (i.e., surface_area * squared_L2_stretch) for the given
// domain triangle (whose vertices are in the same order as the face corners), or k_huge_energy if the domain
// triangle is inverted or degenerate.
[[nodiscard]] double integrated_squared_stretch(const FaceEdgeMetric& metric, const Uvd& uv0, const Uvd& uv1,
                                                const Uvd& uv2) {
  const Uvd domain_edge1 = uv1 - uv0, domain_edge2 = uv2 - uv0;
  const double twice_area = cross2d(domain_edge1, domain_edge2);
  if (!(twice_area > 0.)) return k_huge_energy;
  const double numerator = metric.edge_metric_11 * dot(domain_edge1, domain_edge1) -
                           2. * metric.edge_metric_01 * dot(domain_edge1, domain_edge2) +
                           metric.edge_metric_00 * dot(domain_edge2, domain_edge2);
  return numerator / (2. * square(twice_area));
}

// Returns the face edge metric re-expressed in terms of the edge vectors emanating from the face corner
// `corner`, with the corners kept in ccw order, i.e., for edge vectors (q[c+1] - q[c], q[c+2] - q[c]).
[[nodiscard]] FaceEdgeMetric reanchor_face_edge_metric(const FaceEdgeMetric& metric, int corner) {
  if (corner == 0) return metric;
  // The new edge vectors are linear combinations [E1' E2'] = [E1 E2] * [column1 column2] of the old ones.
  const Uvd column1 = corner == 1 ? Uvd(-1., 1.) : Uvd(0., -1.);
  const Uvd column2 = corner == 1 ? Uvd(-1., 0.) : Uvd(1., -1.);
  const auto bilinear = [&](const Uvd& x, const Uvd& y) {
    return metric.edge_metric_00 * x[0] * y[0] + metric.edge_metric_01 * (x[0] * y[1] + x[1] * y[0]) +
           metric.edge_metric_11 * x[1] * y[1];
  };
  return {bilinear(column1, column1), bilinear(column1, column2), bilinear(column2, column2)};
}

// The integrated squared stretch and domain area of a face as functions of the domain position of one of its
// vertices, together with their gradients and the Hessian of the stretch with respect to that position.
struct FaceDerivatives {
  double integrated_stretch;
  Uvd stretch_gradient;
  SGrid<double, 2, 2> stretch_hessian;
  double domain_area;
  Uvd area_gradient;  // (The area is linear in the vertex position, so its Hessian is zero.)
};

// Given a face metric anchored at the moving vertex (see reanchor_face_edge_metric()), the moving vertex position
// `uvd`, and the positions `uvd1` and `uvd2` of the next two face vertices in ccw order, compute the derivatives
// of stretch = numerator / (2 * twice_area^2), where numerator = g11 e1.e1 - 2 g01 e1.e2 + g00 e2.e2 with
// e1 = uvd1 - uvd and e2 = uvd2 - uvd, and twice_area = cross(e1, e2).  Returns std::nullopt if the domain
// triangle is not ccw.
[[nodiscard]] std::optional<FaceDerivatives> face_derivatives(const FaceEdgeMetric& metric, const Uvd& uvd,
                                                              const Uvd& uvd1, const Uvd& uvd2) {
  const Uvd e1 = uvd1 - uvd, e2 = uvd2 - uvd;
  const double twice_area = cross2d(e1, e2);
  if (!(twice_area > 0.)) return {};
  const double g00 = metric.edge_metric_00, g01 = metric.edge_metric_01, g11 = metric.edge_metric_11;
  const double numerator = g11 * dot(e1, e1) - 2. * g01 * dot(e1, e2) + g00 * dot(e2, e2);
  const Uvd numerator_gradient = ((g01 - g11) * e1 + (g01 - g00) * e2) * 2.;  // Since de1/duvd = de2/duvd = -I.
  const double numerator_hessian_diagonal = 2. * (g00 + g11 - 2. * g01);
  const Uvd twice_area_gradient(uvd1[1] - uvd2[1], uvd2[0] - uvd1[0]);
  const double d = twice_area, d2 = square(d), d3 = d2 * d, d4 = d2 * d2;
  FaceDerivatives derivatives;
  derivatives.integrated_stretch = numerator / (2. * d2);
  derivatives.stretch_gradient = numerator_gradient / (2. * d2) - twice_area_gradient * (numerator / d3);
  for_int(i, 2) for_int(j, 2) {
    derivatives.stretch_hessian[i, j] =
        (i == j ? numerator_hessian_diagonal / (2. * d2) : 0.) -
        (numerator_gradient[i] * twice_area_gradient[j] + twice_area_gradient[i] * numerator_gradient[j]) / d3 +
        3. * numerator * twice_area_gradient[i] * twice_area_gradient[j] / d4;
  }
  derivatives.domain_area = twice_area / 2.;
  derivatives.area_gradient = twice_area_gradient / 2.;
  return derivatives;
}

// Returns the squared largest singular value of the Jacobian of the map from a domain triangle to a surface
// triangle (i.e., the squared L-infinity stretch norm of [Sander et al. 2001]).
[[nodiscard]] double squared_max_singular_value(const Vec3<Point>& triangle, const Uvd& uv0, const Uvd& uv1,
                                                const Uvd& uv2) {
  const Vec3<double> edge1 = convert<double>(triangle[1] - triangle[0]);
  const Vec3<double> edge2 = convert<double>(triangle[2] - triangle[0]);
  const Uvd domain_edge1 = uv1 - uv0, domain_edge2 = uv2 - uv0;
  const double twice_area = cross2d(domain_edge1, domain_edge2);
  if (!(twice_area > 0.)) return k_huge_energy;
  // The matrix J^T J has trace a + c and determinant a * c - b^2.
  const double trace =
      (dot(edge2, edge2) * dot(domain_edge1, domain_edge1) - 2. * dot(edge1, edge2) * dot(domain_edge1, domain_edge2) +
       dot(edge1, edge1) * dot(domain_edge2, domain_edge2)) /
      square(twice_area);
  const double determinant = mag2(cross(edge1, edge2)) / square(twice_area);
  return (trace + sqrt(max(square(trace) - 4. * determinant, 0.))) / 2.;
}

// Restrict the parametric interval [tmin, tmax] of the line `origin + t * direction` to the points that lie on the
// left side of the directed line from `line_point0` to `line_point1` (or on the line itself).
void clip_line_interval_to_left_halfplane(const Uvd& origin, const Uvd& direction, const Uvd& line_point0,
                                          const Uvd& line_point1, double& tmin, double& tmax) {
  const Uvd line_vector = line_point1 - line_point0;
  const double value_at_origin = cross2d(line_vector, origin - line_point0);
  const double rate_of_change = cross2d(line_vector, direction);
  if (rate_of_change > 0.) {
    tmin = max(tmin, -value_at_origin / rate_of_change);
  } else if (rate_of_change < 0.) {
    tmax = min(tmax, -value_at_origin / rate_of_change);
  } else if (value_at_origin < 0.) {
    tmax = tmin - 1.;  // The interval becomes empty.
  }
}

// Returns the closed parametric interval [lo, hi] over which the segment from the point `origin + t * direction`
// to the fixed point `anchor` intersects the segment [segment_point0, segment_point1]; the interval is empty if
// lo > hi.  The intersection occurs exactly when the moving point lies in the "shadow" of the segment as seen from
// the anchor, which is the intersection of three halfplanes.
[[nodiscard]] std::pair<double, double> segment_crossing_interval(const Uvd& origin, const Uvd& direction,
                                                                  const Uvd& anchor, Uvd segment_point0,
                                                                  Uvd segment_point1) {
  double lo = -BIGFLOAT, hi = BIGFLOAT;
  const double orientation = cross2d(segment_point0 - anchor, segment_point1 - anchor);
  if (orientation == 0.) return {1., 0.};  // The anchor is collinear with the segment; treat it as no crossing.
  if (orientation < 0.) std::swap(segment_point0, segment_point1);
  clip_line_interval_to_left_halfplane(origin, direction, anchor, segment_point0, lo, hi);
  clip_line_interval_to_left_halfplane(origin, direction, segment_point1, anchor, lo, hi);
  clip_line_interval_to_left_halfplane(origin, direction, segment_point1, segment_point0, lo, hi);
  return {lo, hi};
}

// Returns true if the closed segments [p0, p1] and [q0, q1] intersect.
[[nodiscard]] bool segments_intersect(const Uvd& p0, const Uvd& p1, const Uvd& q0, const Uvd& q1) {
  const auto side = [](const Uvd& a, const Uvd& b, const Uvd& c) { return cross2d(b - a, c - a); };
  const double d1 = side(q0, q1, p0), d2 = side(q0, q1, p1), d3 = side(p0, p1, q0), d4 = side(p0, p1, q1);
  if (((d1 > 0. && d2 < 0.) || (d1 < 0. && d2 > 0.)) && ((d3 > 0. && d4 < 0.) || (d3 < 0. && d4 > 0.))) return true;
  const auto on_segment = [](const Uvd& a, const Uvd& b, const Uvd& c) {  // Given c collinear with [a, b].
    return min(a[0], b[0]) <= c[0] && c[0] <= max(a[0], b[0]) && min(a[1], b[1]) <= c[1] && c[1] <= max(a[1], b[1]);
  };
  return (d1 == 0. && on_segment(q0, q1, p0)) || (d2 == 0. && on_segment(q0, q1, p1)) ||
         (d3 == 0. && on_segment(p0, p1, q0)) || (d4 == 0. && on_segment(p0, p1, q1));
}

// Returns the distance between the closed segments [p0, p1] and [q0, q1].
[[nodiscard]] double segment_distance(const Uvd& p0, const Uvd& p1, const Uvd& q0, const Uvd& q1) {
  if (segments_intersect(p0, p1, q0, q1)) return 0.;
  const auto point_segment_distance = [](const Uvd& p, const Uvd& a, const Uvd& b) {
    const Uvd ab = b - a;
    const double length2 = dot(ab, ab);
    const double t = length2 > 0. ? clamp(dot(p - a, ab) / length2, 0., 1.) : 0.;
    return mag(p - (a + ab * t));
  };
  return min({point_segment_distance(p0, q0, q1), point_segment_distance(p1, q0, q1),
              point_segment_distance(q0, p0, p1), point_segment_distance(q1, p0, p1)});
}

// Returns a strictly convex polygon close to the simple polygon `points` (with vertices in ccw order), with the
// same vertices in the same order: the vertices on its convex hull keep their positions, and each run of vertices
// between two consecutive hull vertices is placed on a shallow outward arc over the hull edge, spaced as along the
// polygon.  The polygon must turn by at least a minimum angle at each vertex, since nearly collinear corners would
// give nearly degenerate domain triangles.  Returns nothing if the polygon is not ccw or if no such arc gives
// these turns.
[[nodiscard]] std::optional<Array<Uvd>> convexify_polygon(CArrayView<Uvd> points) {
  const int n = points.num();
  if (n < 3) return {};
  double twice_area = 0.;
  for_int(i, n) twice_area += cross2d(points[i], points[(i + 1) % n]);
  if (!(twice_area > 0.)) return {};
  // Find the vertices on the convex hull (Andrew's monotone chain, excluding collinear vertices).
  Array<int> sorted(range(n));
  sort(sorted, [&](int i, int j) {
    return points[i][0] < points[j][0] || (points[i][0] == points[j][0] && points[i][1] < points[j][1]);
  });
  Array<int> hull;
  for (const int pass : {0, 1}) {
    const int start = hull.num();
    for_int(k, n) {
      const int i = pass == 0 ? sorted[k] : sorted[n - 1 - k];
      while (hull.num() >= start + 2 && cross2d(points[hull[hull.num() - 1]] - points[hull[hull.num() - 2]],
                                                points[i] - points[hull.last()]) <= 0.)
        hull.pop();
      hull.push(i);
    }
    hull.pop();  // The last vertex of each chain is the first vertex of the other chain.
  }
  Array<bool> on_hull(n, false);
  for (const int i : hull) on_hull[i] = true;
  const int first_hull = narrow_cast<int>(ranges::find(on_hull, true) - on_hull.begin());
  const double min_turn = rad_from_deg(5.);
  for (const double bulge : {.3, .2, .1, .05, .02}) {
    Array<Uvd> result(points);
    for (int ia = first_hull, count = 0; count < n;) {  // For each hull vertex ia, in polygon order.
      int ib = (ia + 1) % n;
      Array<int> run;
      while (!on_hull[ib]) run.push(ib), ib = (ib + 1) % n;
      if (run.num()) {
        Array<double> lengths{0.};
        for (int i = ia; i != ib; i = (i + 1) % n) lengths.push(lengths.last() + mag(points[(i + 1) % n] - points[i]));
        const Uvd edge = points[ib] - points[ia];
        const Uvd outward = Uvd(edge[1], -edge[0]) * bulge;  // (The interior lies to the left of the ccw edge.)
        for_int(j, run.num()) {
          const double t = lengths[j + 1] / lengths.last();
          result[run[j]] = points[ia] + edge * t + outward * (4. * t * (1. - t));
        }
      }
      count += run.num() + 1;
      ia = ib;
    }
    bool turns_enough = true;
    for_int(i, n) {
      const Uvd edge0 = result[i] - result[(i + n - 1) % n], edge1 = result[(i + 1) % n] - result[i];
      if (!(std::atan2(cross2d(edge0, edge1), dot(edge0, edge1)) >= min_turn)) turns_enough = false;
    }
    if (turns_enough) return result;
  }
  return {};
}

// Returns the kernel of the ring of a vertex, i.e., the convex region of domain positions for which all the ring
// faces have ccw orientation.  The ring vertices are in ccw order; if `is_open_chain`, the ring is the open chain
// of a boundary vertex and its last vertex does not connect back to its first one.  The region is computed by
// clipping a box against the left halfplane of each directed ring edge.  The box is the bounding box of the ring,
// by default expanded by its diagonal for an open chain (whose kernel is unbounded).  Returns an empty polygon if
// the kernel is empty.
[[nodiscard]] Array<Uvd> ring_kernel_polygon(CArrayView<Uvd> ring_uvds, bool is_open_chain,
                                             bool expand_box_for_open_chain = true) {
  Uvd bbox_min = ring_uvds[0], bbox_max = ring_uvds[0];
  for (const Uvd& uvd : ring_uvds) bbox_min = min(bbox_min, uvd), bbox_max = max(bbox_max, uvd);
  const bool expand = is_open_chain && expand_box_for_open_chain;
  const Uvd expansion = expand ? twice(mag(bbox_max - bbox_min)) : Uvd(0., 0.);
  bbox_min -= expansion, bbox_max += expansion;
  Array<Uvd> kernel{bbox_min, Uvd(bbox_max[0], bbox_min[1]), bbox_max, Uvd(bbox_min[0], bbox_max[1])};
  Array<Uvd> clipped;
  const int num_edges = is_open_chain ? ring_uvds.num() - 1 : ring_uvds.num();
  for_int(i, num_edges) {
    const Uvd& line_point0 = ring_uvds[i];
    const Uvd& line_point1 = ring_uvds[(i + 1) % ring_uvds.num()];
    const Uvd line_vector = line_point1 - line_point0;
    clipped.init(0);
    for_int(j, kernel.num()) {
      const Uvd& point1 = kernel[j];
      const Uvd& point2 = kernel[(j + 1) % kernel.num()];
      const double value1 = cross2d(line_vector, point1 - line_point0);
      const double value2 = cross2d(line_vector, point2 - line_point0);
      if (value1 >= 0.) clipped.push(point1);
      if ((value1 > 0. && value2 < 0.) || (value1 < 0. && value2 > 0.))
        clipped.push(point1 + (point2 - point1) * (value1 / (value1 - value2)));
    }
    std::swap(kernel, clipped);
    if (kernel.num() < 3) {
      kernel.init(0);
      break;
    }
  }
  return kernel;
}

// Returns the convex polygon obtained by clipping the box [box_min, box_max] against the halfplanes in which the
// signed distance to each directed ring edge line (positive on its left side) is at least `offset`.
[[nodiscard]] Array<Uvd> clip_box_to_ring_halfplanes(CArrayView<Uvd> ring_uvds, bool is_open_chain, const Uvd& box_min,
                                                     const Uvd& box_max, double offset) {
  Array<Uvd> polygon{box_min, Uvd(box_max[0], box_min[1]), box_max, Uvd(box_min[0], box_max[1])};
  Array<Uvd> clipped;
  const int num_edges = is_open_chain ? ring_uvds.num() - 1 : ring_uvds.num();
  for_int(i, num_edges) {
    const Uvd& line_point0 = ring_uvds[i];
    const Uvd line_vector = ring_uvds[(i + 1) % ring_uvds.num()] - line_point0;
    const double line_length = mag(line_vector);
    if (!line_length) continue;
    const auto signed_distance = [&](const Uvd& point) {
      return cross2d(line_vector, point - line_point0) / line_length - offset;
    };
    clipped.init(0);
    for_int(j, polygon.num()) {
      const Uvd& point1 = polygon[j];
      const Uvd& point2 = polygon[(j + 1) % polygon.num()];
      const double value1 = signed_distance(point1), value2 = signed_distance(point2);
      if (value1 >= 0.) clipped.push(point1);
      if ((value1 > 0. && value2 < 0.) || (value1 < 0. && value2 > 0.))
        clipped.push(point1 + (point2 - point1) * (value1 / (value1 - value2)));
    }
    std::swap(polygon, clipped);
    if (polygon.num() < 3) {
      polygon.init(0);
      break;
    }
  }
  return polygon;
}

// Returns the area centroid of a convex polygon with ccw vertex order, or std::nullopt if it is degenerate.
[[nodiscard]] std::optional<Uvd> polygon_centroid(CArrayView<Uvd> polygon) {
  if (polygon.num() < 3) return {};
  double twice_area = 0.;
  Uvd weighted_sum{0., 0.};
  Uvd bbox_min = polygon[0], bbox_max = polygon[0];
  for_int(j, polygon.num()) {
    const Uvd& point1 = polygon[j];
    const Uvd& point2 = polygon[(j + 1) % polygon.num()];
    const double twice_triangle_area = cross2d(point1, point2);
    twice_area += twice_triangle_area;
    weighted_sum += (point1 + point2) * twice_triangle_area;
    bbox_min = min(bbox_min, point1), bbox_max = max(bbox_max, point1);
  }
  if (!(twice_area > 1e-12 * mag2(bbox_max - bbox_min))) return {};
  return weighted_sum / (3. * twice_area);
}

// Returns the point of a convex polygon (with ccw vertex order) that is closest to the given point.
[[nodiscard]] Uvd closest_point_in_convex_polygon(CArrayView<Uvd> polygon, const Uvd& point) {
  bool inside = true;
  Uvd closest = polygon[0];
  double closest_distance2 = BIGFLOAT;
  for_int(j, polygon.num()) {
    const Uvd& point1 = polygon[j];
    const Uvd& point2 = polygon[(j + 1) % polygon.num()];
    const Uvd edge = point2 - point1;
    if (cross2d(edge, point - point1) < 0.) inside = false;
    const double edge_length2 = mag2(edge);
    const double t = edge_length2 > 0. ? clamp(dot(point - point1, edge) / edge_length2, 0., 1.) : 0.;
    const Uvd candidate = point1 + edge * t;
    if (const double distance2 = mag2(candidate - point); distance2 < closest_distance2)
      closest_distance2 = distance2, closest = candidate;
  }
  return inside ? point : closest;
}

// Returns true if the point lies inside the convex polygon (with ccw vertex order), at a distance from its
// boundary of more than a small fraction of the polygon diameter.
[[nodiscard]] bool is_strictly_inside_convex_polygon(CArrayView<Uvd> polygon, const Uvd& point) {
  Uvd bbox_min = polygon[0], bbox_max = polygon[0];
  for (const Uvd& uvd : polygon) bbox_min = min(bbox_min, uvd), bbox_max = max(bbox_max, uvd);
  const double tolerance = 1e-6 * mag(bbox_max - bbox_min);
  for_int(j, polygon.num()) {
    const Uvd edge = polygon[(j + 1) % polygon.num()] - polygon[j];
    const double edge_length = mag(edge);
    if (edge_length && !(cross2d(edge, point - polygon[j]) / edge_length > tolerance)) return false;
  }
  return true;
}

// Returns the point within the box [box_min, box_max] that (approximately) maximizes the minimum signed distance
// to the directed ring edge lines; if this minimum is positive, all the ring faces of a vertex at this point have
// ccw orientation.  The maximum is found by bisection on the offset of the clipping halfplanes.
[[nodiscard]] Uvd maximin_point_of_ring(CArrayView<Uvd> ring_uvds, bool is_open_chain, const Uvd& box_min,
                                        const Uvd& box_max) {
  double offset_lo = -2. * mag(box_max - box_min), offset_hi = -offset_lo;  // Feasible and infeasible offsets.
  Array<Uvd> polygon = clip_box_to_ring_halfplanes(ring_uvds, is_open_chain, box_min, box_max, offset_lo);
  assertx(polygon.num());
  for_int(iter, 50) {
    const double offset = (offset_lo + offset_hi) / 2.;
    Array<Uvd> clipped = clip_box_to_ring_halfplanes(ring_uvds, is_open_chain, box_min, box_max, offset);
    if (clipped.num()) {
      offset_lo = offset;
      polygon = std::move(clipped);
    } else {
      offset_hi = offset;
    }
  }
  Uvd mean{0., 0.};
  for (const Uvd& point : polygon) mean += point;
  return mean / double(polygon.num());
}

}  // namespace

// ***

class AtlasMapper::Implementation {
 public:
  Implementation(PMeshIter& pmi, Options options) : _pmi(pmi), _options(std::move(options)) {
    const auto initialize_param = [](auto& param, const string& name, auto default_value) {
      param = getenv_type("atlasmapper_" + name, default_value);
    };
    assertx(_options.effort >= 0 && _options.effort <= 5);
    const int effort = _options.effort;
    initialize_param(_optim_line_search_iter, "optim_line_search_iter", V(6, 8, 10, 40, 100, 200)[effort]);
    initialize_param(_optim_vsplit_vt_iter, "optim_vsplit_vt_iter", V(1, 1, 2, 3, 5, 5)[effort]);
    initialize_param(_optim_vsplit_nei_iter, "optim_vsplit_nei_iter", V(0, 0, 1, 3, 5, 20)[effort]);
    initialize_param(_optim_global_iter, "optim_global_iter", V(1, 2, 3, 5, 8, 20)[effort]);
    initialize_param(_optim_movetol, "optim_movetol", V(1e-2f, 5e-3f, 1e-3f, 1e-3f, 5e-4f, 3e-4f)[effort]);
    initialize_param(_optim_nv_ratio, "optim_nv_ratio", V(1.7f, 1.25f, 1.2f, 1.1f, 1.05f, 1.04f)[effort]);
    initialize_param(_optim_progress_tol, "optim_progress_tol", V(1e-3f, 3e-4f, 3e-4f, 1e-4f, 3e-5f, 1e-5f)[effort]);
    assertx(_options.signal_iterations >= 0 && _options.geometric_weight >= 0.f);
    _base_nvertices = _pmi._vertices.num();
    _num_charts = max(_pmi._materials.num(), 1);
    if (_options.visualize)
      _visualizer = make_unique<AtlasVisualizer>(_num_charts, getenv_string("ATLASPARAM_VISUALIZER_FILE"));
  }
  ~Implementation() {
    if (_visualizer) _visualizer->finish(_options.wait_on_visualizer);
  }

  void set_initial_boundary_uvs(Array<Array<ChartUv>> vertex_chart_uvs) {
    assertx(_options.straight_boundaries);
    _initial_boundary_uvs = std::move(vertex_chart_uvs);
  }

  void set_signal_face_metrics(CArrayView<FaceEdgeMetric> fine_face_metrics) {
    assertx(fine_face_metrics.num() == _pmi.rstream()._info._full_nfaces);
    assertx(_pmi.rstream().is_reversible());
    _signal_face_metrics = Array<FaceEdgeMetric>(fine_face_metrics);
  }

  void show_parameters() const {
    showdf("effort=%d optim_line_search_iter=%d optim_vsplit_vt_iter=%d optim_vsplit_nei_iter=%d\n",  //
           _options.effort, _optim_line_search_iter, _optim_vsplit_vt_iter, _optim_vsplit_nei_iter);
    showdf("optim_global_iter=%d optim_movetol=%g optim_nv_ratio=%g optim_progress_tol=%g\n",  //
           _optim_global_iter, _optim_movetol, _optim_nv_ratio, _optim_progress_tol);
  }

  void compute() {
    assertx(_optim_movetol > 0.f);
    assertx(_optim_nv_ratio > 1.f);
    assertx(_pmi._vertices.num() == _base_nvertices);
    _face_edge_metric.reserve(_pmi.rstream()._info._full_nfaces);
    // The first coarse-to-fine pass minimizes geometric stretch.  If a signal is specified, each subsequent pass
    // minimizes signal stretch, using metric tensors propagated fine-to-coarse from the previous parameterization.
    const int num_passes = _signal_face_metrics.num() ? 1 + _options.signal_iterations : 1;
    for_int(pass, num_passes) {
      if (pass > 0) {
        propagate_signal_metrics_fine_to_coarse();
        assertx(_pmi.goto_nvertices(_base_nvertices));
        _use_signal_metric = true;
      }
      run_coarse_to_fine_pass();
      if (_options.verbose >= 1 && num_passes > 1) {  // Show the progress of the signal-specialized passes.
        showdf("After pass %d:\n", pass);
        (void)show_stretch_statistics();
      }
    }
    scale_charts_relatively();
    if (_visualizer) _visualizer->reset_layout();  // The relative chart scales have changed.
    visualize_uvs();
  }

  void grow_charts_into_boxes(CArrayView<ChartBox> chart_boxes, float min_boundary_clearance) {
    HH_STIMER("_grow_charts");
    assertx(chart_boxes.num() == _num_charts);
    assertx(min_boundary_clearance >= 0.f);
    _chart_boxes = Array<ChartBox>(chart_boxes);
    _min_boundary_clearance = min_boundary_clearance;
    // Slightly enlarge each box to tolerate roundoff in the initial positions.
    for (ChartBox& box : _chart_boxes) {
      const Vec2<float> margin = (box.box_max - box.box_min) * 1e-5f;
      box.box_min -= margin, box.box_max += margin;
    }
    _growth_mode = true;
    recompute_chart_totals();
    for_int(iter, max(_optim_global_iter, 2)) optimize_all();
    verify_embedding();
    _growth_mode = false;
  }

  [[nodiscard]] Array<Uv> wedge_uvs() const {
    Array<Uv> uvs(_pmi._wedges.num(), Uv(0.f, 0.f));
    Array<int> wedge_chart(_pmi._wedges.num(), -1);
    for_int(f, _pmi._faces.num()) {
      const int chart = face_chart(f);
      const Vec3<int> cvs = face_chart_vertices(f);
      for_int(j, 3) {
        const int w = _pmi._faces[f].wedges[j];
        if (wedge_chart[w] >= 0 && wedge_chart[w] != chart)
          assertnever(sform("Wedge %d belongs to charts %d and %d; the PM must split wedges at chart boundaries", w,
                            wedge_chart[w], chart));
        wedge_chart[w] = chart;
        uvs[w] = _uv[cvs[j]];
      }
    }
    return uvs;
  }

  [[nodiscard]] StretchStatistics show_stretch_statistics() const {
    double surface_area = 0., domain_area = 0., integrated_stretch = 0., max_squared_stretch = 0.;
    Stat stat_face_l2_stretch, stat_face_linf_stretch;
    for_int(f, _pmi._faces.num()) {
      const Vec3<Point> triangle = _pmi.face_points(f);
      const Vec3<Uvd> uvds = face_uvds(f);
      const double face_surface_area = surface_triangle_area(triangle);
      const double face_integrated_stretch =
          integrated_squared_stretch(geometric_face_edge_metric(triangle), uvds[0], uvds[1], uvds[2]);
      const double face_squared_max_singular_value = squared_max_singular_value(triangle, uvds[0], uvds[1], uvds[2]);
      surface_area += face_surface_area;
      domain_area += twice_signed_area(uvds[0], uvds[1], uvds[2]) / 2.;
      integrated_stretch += face_integrated_stretch;
      max_squared_stretch = max(max_squared_stretch, face_squared_max_singular_value);
      if (face_surface_area > 0.) stat_face_l2_stretch.enter(float(sqrt(face_integrated_stretch / face_surface_area)));
      stat_face_linf_stretch.enter(float(sqrt(face_squared_max_singular_value)));
    }
    // The stretch efficiencies are invariant to a uniform scaling of the domain [Sander et al. 2001]:
    //  l2_efficiency = surface_area / (domain_area * rms_stretch^2), where rms_stretch^2 = integrated / surface_area.
    // With multiple charts, they also depend on the relative scaling of the charts.
    const double l2_efficiency = square(surface_area) / (domain_area * integrated_stretch);
    const double linf_efficiency = surface_area / (domain_area * max_squared_stretch);
    if (_options.verbose >= 2) {
      showdf("face_l2_stretch: %s\n", stat_face_l2_stretch.short_string().c_str());
      showdf("face_linf_stretch: %s\n", stat_face_linf_stretch.short_string().c_str());
    }
    showdf("faces=%d charts=%d surface_area=%g domain_area=%g\n", _pmi._faces.num(), num_charts_with_faces(),
           surface_area, domain_area);
    showdf("L2 stretch efficiency=%.6f  Linf stretch efficiency=%.6f\n", l2_efficiency, linf_efficiency);
    double signal_efficiency = 0.;
    if (_signal_face_metrics.num() && _pmi._faces.num() == _signal_face_metrics.num()) {
      // The signal-stretch efficiency is defined analogously, using the (unnormalized) signal metric.
      double integrated_signal_stretch = 0.;
      for_int(f, _pmi._faces.num()) {
        const Vec3<Uvd> uvds = face_uvds(f);
        integrated_signal_stretch += integrated_squared_stretch(_signal_face_metrics[f], uvds[0], uvds[1], uvds[2]);
      }
      signal_efficiency = square(surface_area) / (domain_area * integrated_signal_stretch);
      showdf("L2 signal-stretch efficiency=%.6g\n", signal_efficiency);
    }
    return {l2_efficiency, linf_efficiency, signal_efficiency};
  }

 private:
  PMeshIter& _pmi;
  const Options _options;

  int _optim_line_search_iter;
  int _optim_vsplit_vt_iter;
  int _optim_vsplit_nei_iter;
  int _optim_global_iter;
  float _optim_movetol;
  float _optim_nv_ratio;
  float _optim_progress_tol;

  int _base_nvertices;
  int _num_charts;  // The chart of a face is its material id.

  // A chart vertex is a pair (vertex, chart) for a vertex adjacent to a face of the chart.  A vertex on the boundary
  // between charts has a separate chart vertex (and thus separate domain coordinates) in each of its charts.
  Array<int> _cv_vertex;        // Mesh vertex of each chart vertex.
  Array<int> _cv_chart;         // Chart of each chart vertex.
  Array<int> _cv_someface;      // Some face of the chart adjacent to the chart vertex.
  Array<int> _cv_next;          // Next chart vertex of the same mesh vertex, or -1.
  Array<int> _vertex_first_cv;  // First chart vertex of each mesh vertex, or -1.
  Array<Uv> _uv;                // Domain coordinates of each chart vertex.

  Array<FaceEdgeMetric> _face_edge_metric;  // Metric of each face, which defines its stretch.

  // Signal-specialized parameterization.
  Array<FaceEdgeMetric> _signal_face_metrics;  // Signal metric of each face of the fully refined mesh.
  bool _use_signal_metric{false};              // Whether the current pass optimizes signal stretch.
  // Signal metric tensor of each face of the current mesh (normalized), expressed in the domain coordinates of the
  // reference parameterization _reference_uv (of each chart vertex), which is the fully refined parameterization
  // of the previous pass.  (The chart vertices are created in the same order in every pass.)
  Array<UvMetricTensor> _face_signal_uv_metric;
  Array<Uv> _reference_uv;
  // For each vertex split of the PM sequence, the information needed to propagate metric tensors fine-to-coarse.
  struct VsplitRecord {
    Vec2<int> removed_faces;              // Faces fl and fr introduced by the vertex split (fr may be < 0).
    Vec2<Vec2<int>> receiving_faces;      // Faces of the same chart that receive the tensor of each removed face.
    Array<int> changed_faces;             // Faces adjacent to vs or vt after the split.
    Array<UvMetricTensor> saved_metrics;  // Tensors of changed_faces in the finer mesh, saved fine-to-coarse.
  };
  Array<VsplitRecord> _vsplit_records;

  // Each chart boundary is represented by assigning to each of its chart vertices the next chart vertex along the
  // boundary, in the direction such that the boundary edge lies in the most clw chart face about the chart vertex.
  Array<int> _cv_boundary_next;           // Next boundary chart vertex, or -1 if not on the chart boundary.
  Array<Array<int>> _chart_boundary_cvs;  // For each chart, its boundary chart vertices, in arbitrary order.
  Array<int> _cv_boundary_index;          // Index of each chart vertex in _chart_boundary_cvs, or -1.

  // Totals over each chart, which define the scale-invariant chart objective (domain_area * integrated_stretch).
  struct ChartTotals {
    double domain_area{0.};
    double integrated_stretch{0.};
    double surface_area{0.};
  };
  Array<ChartTotals> _chart_totals;

  // Straight chart boundaries (options.straight_boundaries).  Each boundary between two charts, from corner to
  // corner, is a seam, and each mesh vertex in the interior of a seam has a parameter along it, shared by its chart
  // vertices in the two adjacent charts, whose domain positions interpolate those of the seam corners in each chart.
  struct ChartSeam {
    Vec2<int> corners;  // Mesh vertices at the two ends of the seam.
    Vec2<int> charts;   // The two charts on either side of the seam.
  };
  Array<ChartSeam> _seams;
  Map<string, int> _seam_index;      // Seam with key seam_key(corners, charts).
  Array<bool> _vertex_is_corner;     // For each mesh vertex.
  Array<int> _vertex_seam;           // Seam of each mesh vertex in the interior of a seam, or -1.
  Array<double> _vertex_seam_param;  // Parameter along the seam, from corners[0] (0) to corners[1] (1).
  // To keep the parameterization an embedding at all levels of detail, the ring of each chart vertex is recorded
  // whenever a vertex split is about to change it, and moves must also keep these recorded rings valid.
  struct RingSnapshot {
    int start;         // Index of the first neighbor in _snapshot_neighbors.
    int count;         // Number of neighbors.
    bool is_boundary;  // Whether the neighbors form an open chain.
    int previous;      // Previous snapshot of the same chart vertex, or -1.
  };
  Array<Array<ChartUv>> _initial_boundary_uvs;  // See set_initial_boundary_uvs(); per mesh vertex.
  Array<RingSnapshot> _snapshots;
  Array<int> _snapshot_neighbors;
  Array<int> _cv_last_snapshot;  // Last snapshot of each chart vertex, or -1.

  // Growth of the charts into boxes [Sander et al. 2002, Section 4.5].
  bool _growth_mode{false};
  Array<ChartBox> _chart_boxes;
  double _min_boundary_clearance{0.};  // Minimum distance between nonlocal portions of a chart boundary.

  // *** Chart vertices.

  [[nodiscard]] int face_chart(int f) const {
    const int chart = _pmi._faces[f].attrib.matid;
    ASSERTX(chart >= 0 && chart < _num_charts);
    return chart;
  }

  [[nodiscard]] int find_chart_vertex(int v, int chart) const {
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv])
      if (_cv_chart[cv] == chart) return cv;
    return -1;
  }

  [[nodiscard]] int chart_vertex(int v, int chart) const {
    const int cv = find_chart_vertex(v, chart);
    ASSERTX(cv >= 0);
    return cv;
  }

  // (The uv parameter is passed by value because it may reference an element of _uv, which push() may reallocate.)
  int create_chart_vertex(int v, int chart, Uv uv) {
    const int cv = _cv_vertex.add(1);
    _cv_vertex[cv] = v;
    _cv_chart.push(chart);
    _cv_someface.push(-1);
    _cv_next.push(_vertex_first_cv[v]);
    _vertex_first_cv[v] = cv;
    _uv.push(uv);
    _cv_boundary_next.push(-1);
    _cv_boundary_index.push(-1);
    _cv_last_snapshot.push(-1);
    return cv;
  }

  [[nodiscard]] Vec3<int> face_chart_vertices(int f) const {
    const int chart = face_chart(f);
    return transformed(_pmi.face_vertices(f), [&](int v) { return chart_vertex(v, chart); });
  }

  [[nodiscard]] Vec3<Uvd> face_uvds(int f) const {
    return transformed(face_chart_vertices(f), [&](int cv) { return to_uvd(_uv[cv]); });
  }

  // Set the someface of each chart vertex of v, given a face adjacent to v.  A chart vertex whose chart no longer
  // has faces adjacent to v (because a vertex split moved them all to the new vertex) becomes orphaned, with
  // someface -1.
  void update_chart_vertex_somefaces(int v, int someface) {
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv]) _cv_someface[cv] = -1;
    for (const int f : _pmi.ccw_faces(v, someface)) _cv_someface[chart_vertex(v, face_chart(f))] = f;
  }

  [[nodiscard]] bool is_orphaned(int cv) const { return _cv_someface[cv] < 0; }

  [[nodiscard]] int num_charts_with_faces() const {
    Array<bool> has_faces(_num_charts, false);
    for_int(f, _pmi._faces.num()) has_faces[face_chart(f)] = true;
    return int(ranges::count(has_faces, true));
  }

  void update_face_edge_metric(int f) {
    const FaceEdgeMetric geometric_metric = geometric_face_edge_metric(_pmi.face_points(f));
    if (!_use_signal_metric) {
      _face_edge_metric[f] = geometric_metric;
    } else {
      const Vec3<Uvd> reference_uvds =
          transformed(face_chart_vertices(f), [&](int cv) { return to_uvd(_reference_uv[cv]); });
      const FaceEdgeMetric signal_metric = edge_metric_from_uv_metric(_face_signal_uv_metric[f], reference_uvds);
      _face_edge_metric[f] = signal_metric + geometric_metric * double(_options.geometric_weight);
    }
  }

  // Initialize the state of the base mesh and run a coarse-to-fine optimization to the fully refined mesh.
  // In the base mesh, the boundary of a chart with 2 corners may consist of a seam and a single edge on the mesh
  // boundary (if the simplification removed all the vertices of the chart that touch only the mesh boundary).
  // With a straight seam, the chart would be a degenerate polygon.  Therefore, let such a seam bend at its
  // interior vertices, by making them corners (as with options.base_seam_corners).
  void bend_seams_of_degenerate_charts() {
    int num_bent = 0;
    for_int(chart, _num_charts) {
      int num_corners = 0;
      bool any_free = false;  // Is there a vertex on the mesh boundary that touches no other chart?
      for (const int cv : _chart_boundary_cvs[chart]) {
        const int v = _cv_vertex[cv];
        if (_vertex_is_corner[v])
          num_corners++;
        else if (_pmi.is_boundary(v, vertex_someface(v)))
          any_free = true;
      }
      if (num_corners != 2 || any_free) continue;
      for (const int cv : _chart_boundary_cvs[chart]) _vertex_is_corner[_cv_vertex[cv]] = true;
      num_bent++;
    }
    if (num_bent && _options.verbose >= 1) showdf("Bent the seams of %d charts with only 2 corners\n", num_bent);
  }

  void run_coarse_to_fine_pass() {
    const int expected_num_chart_vertices = _cv_vertex.num();
    _cv_vertex.init(0), _cv_chart.init(0), _cv_someface.init(0), _cv_next.init(0), _uv.init(0);
    _cv_boundary_next.init(0), _cv_boundary_index.init(0), _cv_last_snapshot.init(0);
    _vertex_first_cv.init(_pmi.rstream()._info._full_nvertices, -1);
    _seams.init(0), _seam_index.clear(), _snapshots.init(0), _snapshot_neighbors.init(0);
    _vertex_is_corner.init(_pmi.rstream()._info._full_nvertices, false);
    _vertex_seam.init(_pmi.rstream()._info._full_nvertices, -1);
    _vertex_seam_param.init(_pmi.rstream()._info._full_nvertices, 0.);
    _chart_boundary_cvs.init(_num_charts);
    for (Array<int>& boundary_cvs : _chart_boundary_cvs) boundary_cvs.init(0);
    _chart_totals.init(_num_charts);
    for_int(f, _pmi._faces.num()) {
      const int chart = face_chart(f);
      for (const int v : _pmi.face_vertices(f)) {
        int cv = find_chart_vertex(v, chart);
        if (cv < 0) cv = create_chart_vertex(v, chart, Uv(0.f, 0.f));
        _cv_someface[cv] = f;
      }
    }
    _face_edge_metric.init(_pmi._faces.num());
    for_int(f, _pmi._faces.num()) update_face_edge_metric(f);
    for_int(cv, _cv_vertex.num()) update_chart_vertex_boundary(cv);
    if (_options.straight_boundaries) {
      for_int(v, _pmi._vertices.num()) {
        const int num_charts = num_adjacent_charts(v);
        _vertex_is_corner[v] = num_charts >= 3 || (_options.base_seam_corners && num_charts == 2 &&
                                                   !_pmi.is_boundary(v, vertex_someface(v)));
      }
      bend_seams_of_degenerate_charts();
    }
    initialize_base_mesh_parameterization();
    visualize_mesh();
    goto_nverts(std::numeric_limits<int>::max());
    if (expected_num_chart_vertices) assertx(_cv_vertex.num() == expected_num_chart_vertices);
  }

  // Express the normalized signal metric of each fine face as a tensor in the domain coordinates of the current
  // parameterization of its chart, and propagate these tensors through the edge collapses of the PM sequence (in
  // reverse), recording for each vertex split the tensors of the faces it changes [Sander et al. 2002, Section 4.1].
  // Each face removed by an edge collapse gives its tensor to its neighboring faces of the same chart across the
  // edges that merge (half to each), so the sum of the tensors in each chart is preserved at all levels of detail.
  void propagate_signal_metrics_fine_to_coarse() {
    HH_STIMER("_propagate_fine_to_coarse");
    const int nfaces = _pmi._faces.num();
    assertx(nfaces == _signal_face_metrics.num());
    assertx(_vsplit_records.num() == _pmi._vertices.num() - _base_nvertices);
    // Normalize the signal metric such that its Dirichlet energy over the surface equals that of the geometric
    // metric (i.e., twice the surface area).
    double signal_dirichlet_energy = 0., surface_area = 0.;
    for_int(f, nfaces) {
      const Vec3<Point> triangle = _pmi.face_points(f);
      signal_dirichlet_energy += face_dirichlet_energy(_signal_face_metrics[f], triangle);
      surface_area += surface_triangle_area(triangle);
    }
    assertx(signal_dirichlet_energy > 0.);
    const double normalization = 2. * surface_area / signal_dirichlet_energy;
    Array<UvMetricTensor> tensors(nfaces);
    for_int(f, nfaces) tensors[f] = uv_metric_from_edge_metric(_signal_face_metrics[f] * normalization, face_uvds(f));
    for (int i = _vsplit_records.num() - 1; i >= 0; i--) {
      VsplitRecord& record = _vsplit_records[i];
      record.saved_metrics.init(0);
      for (const int f : record.changed_faces) record.saved_metrics.push(tensors[f]);
      for_int(side, 2) {
        const int f = record.removed_faces[side];
        if (f < 0) continue;
        const Vec2<int>& receiving = record.receiving_faces[side];
        const int num_receiving = (receiving[0] >= 0) + (receiving[1] >= 0);
        for (const int ff : receiving)
          if (ff >= 0) tensors[ff] = tensors[ff] + tensors[f] * (1. / num_receiving);
      }
    }
    // The entries of faces beyond the base mesh are restored from the saved tensors as the vertex splits are applied.
    _face_signal_uv_metric = std::move(tensors);
    _reference_uv = _uv;
  }

  // The ring of a chart vertex: its neighbor chart vertices in ccw order, and the faces between consecutive
  // neighbors, restricted to the faces of its chart.
  // For an interior chart vertex, faces[i] has vertices (v, neighbors[i], neighbors[(i + 1) % n]).
  // For a chart vertex on the chart boundary, the neighbors form an open chain, and
  // faces.num() == neighbors.num() - 1.
  struct VertexRing {
    InlinedArray<int, 12> neighbors;  // Chart vertices.
    InlinedArray<int, 12> faces;
    bool is_boundary;
  };

  [[nodiscard]] VertexRing get_vertex_ring(int cv) const {
    const int v = _cv_vertex[cv], chart = _cv_chart[cv];
    const int f0 = _cv_someface[cv];
    ASSERTX(f0 >= 0 && face_chart(f0) == chart);
    const auto is_chart_face = [&](int f) { return f >= 0 && face_chart(f) == chart; };
    // Rotate clockwise to the first face of the fan, if the chart vertex lies on the chart boundary.
    PmCorner cstart = _pmi.corner(v, f0);
    bool is_boundary = false;
    for (;;) {
      const PmCorner cprev = _pmi.clw_corner(cstart);
      if (!is_chart_face(cprev.f)) {
        is_boundary = true;
        break;
      }
      if (cprev.f == f0) break;
      cstart = cprev;
    }
    VertexRing ring;
    ring.is_boundary = is_boundary;
    for (PmCorner c = cstart;;) {
      const auto [f, j] = c;
      ring.neighbors.push(chart_vertex(_pmi._wedges[_pmi._faces[f].wedges[mod3(j + 1)]].vertex, chart));
      ring.faces.push(f);
      const PmCorner cnext = _pmi.ccw_corner(c);
      if (!is_chart_face(cnext.f)) {
        ASSERTX(is_boundary);
        ring.neighbors.push(chart_vertex(_pmi._wedges[_pmi._faces[f].wedges[mod3(j + 2)]].vertex, chart));
        break;
      }
      if (cnext.f == cstart.f) break;
      c = cnext;
    }
    return ring;
  }

  void update_chart_vertex_boundary(int cv) {
    const int next = is_orphaned(cv) ? -1 : [&] {
      const VertexRing ring = get_vertex_ring(cv);
      return ring.is_boundary ? ring.neighbors[0] : -1;
    }();
    _cv_boundary_next[cv] = next;
    Array<int>& boundary_cvs = _chart_boundary_cvs[_cv_chart[cv]];
    const bool was_listed = _cv_boundary_index[cv] >= 0;
    if (next >= 0 && !was_listed) {
      _cv_boundary_index[cv] = boundary_cvs.num();
      boundary_cvs.push(cv);
    } else if (next < 0 && was_listed) {
      const int index = _cv_boundary_index[cv];
      const int last_cv = boundary_cvs.last();
      boundary_cvs[index] = last_cv;
      _cv_boundary_index[last_cv] = index;
      boundary_cvs.pop();
      _cv_boundary_index[cv] = -1;
    }
  }

  [[nodiscard]] bool face_flipped(int f) const {
    const Vec3<Uvd> uvds = face_uvds(f);
    return !(twice_signed_area(uvds[0], uvds[1], uvds[2]) > 0.);
  }

  [[nodiscard]] bool ring_has_flipped_face(const VertexRing& ring) const {
    return ranges::any_of(ring.faces, [&](int f) { return face_flipped(f); });
  }

  // *** Straight chart boundaries.

  // Returns the number of charts adjacent to mesh vertex v, counting the outside of the mesh as a chart.
  // Returns some face adjacent to mesh vertex v.
  [[nodiscard]] int vertex_someface(int v) const {
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv])
      if (_cv_someface[cv] >= 0) return _cv_someface[cv];
    assertnever(sform("Vertex %d has no adjacent face", v));
  }

  [[nodiscard]] int num_adjacent_charts(int v) const {
    const int someface = vertex_someface(v);
    InlinedArray<int, 8> charts;
    for (const int f : _pmi.ccw_faces(v, someface))
      if (!contains(charts, face_chart(f))) charts.push(face_chart(f));
    return charts.num() + int(_pmi.is_boundary(v, someface));
  }

  [[nodiscard]] static string seam_key(int vertex0, int vertex1, int chart0, int chart1) {
    return sform("%d %d %d %d", min(vertex0, vertex1), max(vertex0, vertex1), min(chart0, chart1),
                 max(chart0, chart1));
  }

  // The chart across the boundary edge from chart vertex cv to the next boundary chart vertex, or -1 for the outside.
  [[nodiscard]] int chart_across_boundary_edge(int cv) const {
    const VertexRing ring = get_vertex_ring(cv);
    assertx(ring.is_boundary);
    const int f = ring.faces[0];  // Face (v, neighbors[0], neighbors[1]); the edge (v, neighbors[0]) is opposite
    const int f_across = _pmi.opp_face(f, _pmi.get_jvf(_cv_vertex[ring.neighbors[1]], f));  // neighbors[1].
    return f_across >= 0 ? face_chart(f_across) : -1;
  }

  // The parameter of mesh vertex v along seam k (where v is a corner of the seam or lies in its interior).
  [[nodiscard]] double seam_param(int v, int k) const {
    if (v == _seams[k].corners[0]) return 0.;
    if (v == _seams[k].corners[1]) return 1.;
    assertx(_vertex_seam[v] == k);
    return _vertex_seam_param[v];
  }

  // The domain position in chart `chart` of the point with parameter t along seam k.
  [[nodiscard]] Uvd seam_point(int k, int chart, double t) const {
    const Uvd uvd0 = to_uvd(_uv[chart_vertex(_seams[k].corners[0], chart)]);
    const Uvd uvd1 = to_uvd(_uv[chart_vertex(_seams[k].corners[1], chart)]);
    return uvd0 + (uvd1 - uvd0) * t;
  }

  // Set the seam parameter of mesh vertex v, and update the domain positions of its chart vertices.
  void set_seam_param(int v, double t) {
    _vertex_seam_param[v] = t;
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv])
      if (!is_orphaned(cv)) _uv[cv] = convert<float>(seam_point(_vertex_seam[v], _cv_chart[cv], t));
  }

  // A chart vertex whose domain position is constrained: a corner (fixed) or a seam vertex (moving along a line).
  [[nodiscard]] bool is_constrained(int cv) const {
    return _options.straight_boundaries && (_vertex_is_corner[_cv_vertex[cv]] || _vertex_seam[_cv_vertex[cv]] >= 0);
  }

  // The first non-orphaned chart vertex of mesh vertex v, which represents v in the optimization of a seam vertex.
  [[nodiscard]] int primary_chart_vertex(int v) const {
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv])
      if (!is_orphaned(cv)) return cv;
    return -1;
  }

  // Record the current rings of the chart vertices that a vertex split of vs may change: those of vs and of its
  // neighbors.
  void record_ring_snapshots(int vs, int someface) {
    InlinedArray<int, 16> vertices{vs};
    for (const auto [vv, unused_ff] : _pmi.ccw_vertices(vs, someface)) vertices.push(vv);
    for (const int v : vertices) {
      for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv]) {
        if (is_orphaned(cv)) continue;
        const VertexRing ring = get_vertex_ring(cv);
        _snapshots.push({_snapshot_neighbors.num(), ring.neighbors.num(), ring.is_boundary, _cv_last_snapshot[cv]});
        _cv_last_snapshot[cv] = _snapshots.num() - 1;
        for (const int cvv : ring.neighbors) _snapshot_neighbors.push(cvv);
      }
    }
  }

  // Restrict [tmin, tmax] such that the recorded rings of chart vertex cv remain valid.  Because the optimization
  // does not otherwise prevent the faces of coarser meshes from becoming slivers (which roundoff could then flip),
  // a moving vertex must also stay at a distance of at least k_relative_margin times the edge length from each
  // ring edge line, or, if it is already closer, must not move closer.
  void clip_line_interval_to_snapshot_kernels(int cv, const Uvd& origin, const Uvd& direction, double& tmin,
                                              double& tmax) const {
    constexpr double k_relative_margin = 1e-4;
    for (int k = _cv_last_snapshot[cv]; k >= 0; k = _snapshots[k].previous) {
      const RingSnapshot& snapshot = _snapshots[k];
      const int num_edges = snapshot.is_boundary ? snapshot.count - 1 : snapshot.count;
      for_int(i, num_edges) {
        const Uvd uvd0 = to_uvd(_uv[_snapshot_neighbors[snapshot.start + i]]);
        const Uvd uvd1 = to_uvd(_uv[_snapshot_neighbors[snapshot.start + (i + 1) % snapshot.count]]);
        const Uvd edge = uvd1 - uvd0;
        // The value cross(edge, point - uvd0) is twice the signed area of the face; it is linear in t.
        const double value_at_origin = cross2d(edge, origin - uvd0), rate_of_change = cross2d(edge, direction);
        const double required = min(k_relative_margin * mag2(edge), value_at_origin);
        if (rate_of_change > 0.) {
          tmin = max(tmin, (required - value_at_origin) / rate_of_change);
        } else if (rate_of_change < 0.) {
          tmax = min(tmax, (required - value_at_origin) / rate_of_change);
        }
      }
    }
  }

  // Lock the chart vertices that were neighbors of cv in its recorded rings, since a move of cv together with a
  // move of such a vertex could flip a face of a coarser mesh.
  void lock_snapshot_neighbors(int cv, ArrayView<bool> locked) const {
    for (int k = _cv_last_snapshot[cv]; k >= 0; k = _snapshots[k].previous)
      for_int(i, _snapshots[k].count) locked[_snapshot_neighbors[_snapshots[k].start + i]] = true;
  }

  // Returns the number of faces that are flipped in the recorded rings (i.e., in coarser meshes).
  [[nodiscard]] int num_flipped_snapshot_faces() const {
    int count = 0;
    for_int(cv, _cv_vertex.num()) {
      const Uvd uvd = to_uvd(_uv[cv]);
      for (int k = _cv_last_snapshot[cv]; k >= 0; k = _snapshots[k].previous) {
        const RingSnapshot& snapshot = _snapshots[k];
        const int num_faces = snapshot.is_boundary ? snapshot.count - 1 : snapshot.count;
        for_int(i, num_faces) {
          const Uvd uvd1 = to_uvd(_uv[_snapshot_neighbors[snapshot.start + i]]);
          const Uvd uvd2 = to_uvd(_uv[_snapshot_neighbors[snapshot.start + (i + 1) % snapshot.count]]);
          count += !(twice_signed_area(uvd, uvd1, uvd2) > 0.);
        }
      }
    }
    return count;
  }

  // Returns an improved seam parameter for mesh vertex v in the interior of a seam: a Brent line search along the
  // seam, minimizing the sum of the integrated stretch over the rings of its chart vertices in the two adjacent
  // charts (whose domain areas remain constant since the chart polygons are fixed).
  [[nodiscard]] double optimize_seam_vertex(int v) const {
    const int k = _vertex_seam[v];
    const double param = _vertex_seam_param[v];
    struct ChartData {
      InlinedArray<OptimizerFace, 12> faces;
      Uvd origin, direction;  // The domain position is origin + direction * t, for parameter param + t.
    };
    InlinedArray<ChartData, 2> chart_data;
    double tmin = -BIGFLOAT, tmax = BIGFLOAT;
    for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv]) {
      if (is_orphaned(cv)) continue;
      chart_data.add(1);
      ChartData& data = chart_data.last();
      const int chart = _cv_chart[cv];
      data.origin = to_uvd(_uv[cv]);
      data.direction = seam_point(k, chart, 1.) - seam_point(k, chart, 0.);
      const VertexRing ring = get_vertex_ring(cv);
      InlinedArray<Uvd, 12> ring_uvds;
      for (const int cvv : ring.neighbors) ring_uvds.push(to_uvd(_uv[cvv]));
      for (const int f : ring.faces) {
        const Vec3<int> cvs = face_chart_vertices(f);
        const int corner = _pmi.get_jvf(v, f);
        data.faces.push({reanchor_face_edge_metric(_face_edge_metric[f], corner), to_uvd(_uv[cvs[mod3(corner + 1)]]),
                         to_uvd(_uv[cvs[mod3(corner + 2)]])});
      }
      clip_line_interval_to_ring_kernel(data.origin, data.direction, ring_uvds, ring.is_boundary, tmin, tmax);
      clip_line_interval_to_snapshot_kernels(cv, data.origin, data.direction, tmin, tmax);
    }
    if (!(tmin <= 0. && tmax >= 0.)) return param;
    const double k_pad_fraction = .01;
    const double extent = tmax - tmin;
    tmin += extent * k_pad_fraction, tmax -= extent * k_pad_fraction;
    if (!(tmin < tmax)) return param;
    const auto stretch_along_seam = [&](double t) {
      double total = 0.;
      for (const ChartData& data : chart_data) {
        const Uvd uvd = data.origin + data.direction * t;
        for (const OptimizerFace& face : data.faces)
          total += integrated_squared_stretch(face.metric, uvd, face.uvd1, face.uvd2);
      }
      return total;
    };
    std::uintmax_t max_iter = _optim_line_search_iter;
    const auto [t_best, objective_best] = brent_minimize(stretch_along_seam, tmin, tmax, 26, max_iter);
    return objective_best < stretch_along_seam(0.) ? param + t_best : param;
  }

  // For a new vertex vt on a chart boundary (with straight boundaries), determine its seam and an initial
  // parameter between those of its two neighbors along the seam, such that its rings are valid.  Returns false if
  // no valid parameter was found.
  bool place_seam_vertex(int vt) {
    const int cv = primary_chart_vertex(vt);
    const VertexRing ring = get_vertex_ring(cv);
    assertx(ring.is_boundary);
    const int va = _cv_vertex[ring.neighbors[0]], vb = _cv_vertex[ring.neighbors.last()];
    int k = !_vertex_is_corner[va] ? _vertex_seam[va] : !_vertex_is_corner[vb] ? _vertex_seam[vb] : -1;
    if (k < 0) {  // Both neighbors are corners; find the seam between them.
      const int chart_across = chart_across_boundary_edge(cv);
      const int* pk = _seam_index.find_ptr(seam_key(va, vb, _cv_chart[cv], chart_across));
      if (!pk) assertnever(sform("Vertex split of vertex %d is not compliant with the chart boundaries", vt));
      k = *pk;
    }
    _vertex_seam[vt] = k;
    set_seam_param(vt, (seam_param(va, k) + seam_param(vb, k)) / 2.);
    // Ensure that the rings of the chart vertices of vt are valid, by moving to the middle of the valid interval.
    double tmin = -BIGFLOAT, tmax = BIGFLOAT;
    for (int cvt = _vertex_first_cv[vt]; cvt >= 0; cvt = _cv_next[cvt]) {
      const VertexRing ring_t = get_vertex_ring(cvt);
      InlinedArray<Uvd, 12> ring_uvds;
      for (const int cvv : ring_t.neighbors) ring_uvds.push(to_uvd(_uv[cvv]));
      const Uvd origin = to_uvd(_uv[cvt]);
      const Uvd direction = seam_point(k, _cv_chart[cvt], 1.) - seam_point(k, _cv_chart[cvt], 0.);
      clip_line_interval_to_ring_kernel(origin, direction, ring_uvds, ring_t.is_boundary, tmin, tmax);
    }
    if (!(tmin < tmax)) return false;
    const double pad = (tmax - tmin) * .01;
    if (!(tmin + pad <= 0. && tmax - pad >= 0.)) set_seam_param(vt, _vertex_seam_param[vt] + (tmin + tmax) / 2.);
    return true;
  }

  // *** Chart totals.

  struct LocalTotals {
    double domain_area{0.};
    double integrated_stretch{0.};
  };

  [[nodiscard]] LocalTotals face_totals(int f) const {
    const Vec3<Uvd> uvds = face_uvds(f);
    return {twice_signed_area(uvds[0], uvds[1], uvds[2]) / 2.,
            integrated_squared_stretch(_face_edge_metric[f], uvds[0], uvds[1], uvds[2])};
  }

  [[nodiscard]] LocalTotals ring_totals(const VertexRing& ring) const {
    LocalTotals totals;
    for (const int f : ring.faces) {
      const LocalTotals face = face_totals(f);
      totals.domain_area += face.domain_area;
      totals.integrated_stretch += face.integrated_stretch;
    }
    return totals;
  }

  // Add (sign = 1) or subtract (sign = -1) the contribution of face f to the totals of its chart.
  void accumulate_face_totals(int f, double sign) {
    const LocalTotals face = face_totals(f);
    ChartTotals& totals = _chart_totals[face_chart(f)];
    totals.domain_area += sign * face.domain_area;
    totals.integrated_stretch += sign * face.integrated_stretch;
    totals.surface_area += sign * surface_triangle_area(_pmi.face_points(f));
  }

  // The sum of the chart objectives, each normalized by the chart surface area (or, while growing the charts into
  // their boxes, the total integrated stretch).
  [[nodiscard]] double total_objective() const {
    double objective = 0.;
    for (const ChartTotals& totals : _chart_totals) {
      if (!(totals.surface_area > 0.)) continue;
      objective += _growth_mode ? totals.integrated_stretch
                                : totals.domain_area * totals.integrated_stretch / totals.surface_area;
    }
    return objective;
  }

  void recompute_chart_totals() {
    fill(_chart_totals, ChartTotals{});
    for_int(f, _pmi._faces.num()) accumulate_face_totals(f, 1.);
  }

  // Uniformly scale the domain of each chart about its centroid such that the chart domain area equals its surface
  // area.  This leaves the scale-invariant chart objectives unchanged, but keeps the domain coordinates at the
  // scale of the surface, so that the movement tolerances are meaningful.
  void normalize_chart_scales() {
    recompute_chart_totals();
    Array<double> scales(_num_charts, 1.);
    for_int(chart, _num_charts) {
      const ChartTotals& totals = _chart_totals[chart];
      if (totals.surface_area > 0.) {
        assertx(totals.domain_area > 0.);
        scales[chart] = sqrt(totals.surface_area / totals.domain_area);
      }
    }
    scale_charts(scales);
  }

  // Uniformly scale the domain of each chart about its centroid.
  void scale_charts(CArrayView<double> scales) {
    Array<Uvd> centroids(_num_charts, Uvd(0., 0.));
    Array<int> counts(_num_charts, 0);
    for_int(cv, _cv_vertex.num()) centroids[_cv_chart[cv]] += to_uvd(_uv[cv]), counts[_cv_chart[cv]]++;
    for_int(chart, _num_charts) if (counts[chart]) centroids[chart] /= double(counts[chart]);
    for_int(cv, _cv_vertex.num()) {
      const int chart = _cv_chart[cv];
      _uv[cv] = convert<float>(centroids[chart] + (to_uvd(_uv[cv]) - centroids[chart]) * scales[chart]);
    }
    recompute_chart_totals();
  }

  // Scale the charts relative to each other to minimize the total integrated stretch for a given total domain area
  // [Sander et al. 2002, Section 4.6].  If chart i with domain area a_i and integrated stretch E_i is scaled by
  // s_i, its integrated stretch becomes E_i / s_i^2, and minimizing the sum subject to sum(s_i^2 * a_i) = const
  // gives s_i proportional to (E_i / a_i)^(1/4).  The total domain area is set equal to the total surface area.
  void scale_charts_relatively() {
    normalize_chart_scales();
    Array<double> scales(_num_charts, 1.);
    double total_scaled_area = 0., total_surface_area = 0.;
    for_int(chart, _num_charts) {
      const ChartTotals& totals = _chart_totals[chart];
      if (!(totals.domain_area > 0.)) continue;
      scales[chart] = pow(totals.integrated_stretch / totals.domain_area, .25);
      total_scaled_area += square(scales[chart]) * totals.domain_area;
      total_surface_area += totals.surface_area;
    }
    const double normalization = sqrt(total_surface_area / total_scaled_area);
    for (double& scale : scales) scale *= normalization;
    scale_charts(scales);
  }

  // A characteristic length of a chart, used to define movement tolerances: the radius of a sphere with the same
  // surface area, so that the tolerances have the same meaning as in SphereMapper.
  [[nodiscard]] float chart_length_scale(int chart) const {
    return float(sqrt(_chart_totals[chart].surface_area / (2. * D_TAU)));
  }

  // *** Base mesh.

  // For each chart, map the boundary loop of its base mesh onto a circle using arc-length (chord-length) spacing,
  // and place its interior chart vertices using a uniform-weight (Tutte) embedding, which is guaranteed to be
  // valid for a convex boundary.
  void initialize_base_mesh_parameterization() {
    recompute_chart_totals();
    Array<bool> is_interior(_cv_vertex.num(), false);
    // For each chart, its boundary loop and the cumulative arc length along it, kept to place the chart again.
    Array<Array<int>> chart_loops(_num_charts);
    Array<Array<double>> chart_cumulative_lengths(_num_charts);
    Array<bool> chart_uses_initial_uvs(_num_charts, false);
    const auto point_on_circle_for_chart = [&](int chart) {
      const double radius = sqrt(_chart_totals[chart].surface_area / (D_TAU / 2.));
      return [&, chart, radius](int i) {
        const CArrayView<double> cumulative_length = chart_cumulative_lengths[chart];
        const double angle = D_TAU * cumulative_length[i] / cumulative_length.last();
        return Uvd(std::cos(angle), std::sin(angle)) * radius;
      };
    };
    for_int(chart, _num_charts) {
      const Array<int>& boundary_cvs = _chart_boundary_cvs[chart];
      if (!_chart_totals[chart].surface_area) continue;  // The chart has no faces.
      if (boundary_cvs.num() < 3)
        assertnever(sform("Chart %d has no boundary; each chart must be topologically a disk", chart));
      Array<int> loop;
      for (int cv = boundary_cvs[0];;) {
        loop.push(cv);
        cv = _cv_boundary_next[cv];
        assertx(cv >= 0);
        if (cv == loop[0]) break;
        assertx(loop.num() <= boundary_cvs.num());
      }
      if (loop.num() != boundary_cvs.num())
        assertnever(sform("Chart %d has more than one boundary loop (%d of %d boundary vertices in first loop)", chart,
                          loop.num(), boundary_cvs.num()));
      Array<double> cumulative_length(loop.num() + 1, 0.);
      for_int(i, loop.num()) {
        const Point& p0 = _pmi._vertices[_cv_vertex[loop[i]]].attrib.point;
        const Point& p1 = _pmi._vertices[_cv_vertex[loop[(i + 1) % loop.num()]]].attrib.point;
        cumulative_length[i + 1] = cumulative_length[i] + double(dist(p0, p1));
      }
      chart_loops[chart] = std::move(loop);
      chart_cumulative_lengths[chart] = std::move(cumulative_length);
      const auto point_on_circle = point_on_circle_for_chart(chart);
      if (!_options.straight_boundaries) {
        for_int(i, chart_loops[chart].num()) _uv[chart_loops[chart][i]] = convert<float>(point_on_circle(i));
      } else {
        chart_uses_initial_uvs[chart] =
            initialize_straight_chart_boundary(chart, chart_loops[chart], chart_cumulative_lengths[chart],
                                               point_on_circle, !_initial_boundary_uvs.empty());
      }
    }
    for_int(cv, _cv_vertex.num()) {
      is_interior[cv] = _cv_boundary_next[cv] < 0;
      if (is_interior[cv]) _uv[cv] = Uv(0.f, 0.f);
    }
    const auto relax_interior_vertices = [&] {
      for_int(iter, 1000) {  // Gauss-Seidel relaxation; the base mesh is assumed to have few interior vertices.
        double max_change = 0., max_radius = 0.;
        for_int(cv, _cv_vertex.num()) {
          max_radius = max(max_radius, mag(_uv[cv]));
          if (!is_interior[cv]) continue;
          Uvd sum{0., 0.};
          const VertexRing ring = get_vertex_ring(cv);
          for (const int cvv : ring.neighbors) sum += to_uvd(_uv[cvv]);
          const Uv new_uv = convert<float>(sum / double(ring.neighbors.num()));
          max_change = max(max_change, dist(new_uv, _uv[cv]));
          _uv[cv] = new_uv;
        }
        if (max_change <= 1e-7 * max_radius) break;
      }
      // Ensure that the domain triangles have ccw orientation, possibly by mirroring the domain of a chart.
      recompute_chart_totals();
      for_int(cv, _cv_vertex.num()) if (_chart_totals[_cv_chart[cv]].domain_area < 0.) _uv[cv][0] = -_uv[cv][0];
      recompute_chart_totals();
    };
    relax_interior_vertices();

    if (_initial_boundary_uvs.num()) {
      // A chart polygon with corners at the given uv coordinates may still give an invalid base-mesh
      // parameterization; place such a chart on a circle instead.
      Array<bool> chart_is_invalid(_num_charts, false);
      for_int(f, _pmi._faces.num()) if (face_flipped(f)) chart_is_invalid[face_chart(f)] = true;
      for_int(chart, _num_charts) {
        for (const int cv : _chart_boundary_cvs[chart])
          if (boundary_edges_cross_boundary(cv, get_vertex_ring(cv))) chart_is_invalid[chart] = true;
      }
      int num_invalid = 0;
      for_int(chart, _num_charts) {
        if (chart_is_invalid[chart] && chart_uses_initial_uvs[chart]) chart_uses_initial_uvs[chart] = false;
        num_invalid += chart_is_invalid[chart];
      }
      if (_options.verbose >= 1)
        showdf("Charts with polygons from the given boundary uv coordinates: %d of %d\n",
               int(ranges::count(chart_uses_initial_uvs, true)), num_charts_with_faces());
      if (num_invalid) {
        for_int(chart, _num_charts) {
          if (chart_is_invalid[chart])
            (void)initialize_straight_chart_boundary(chart, chart_loops[chart], chart_cumulative_lengths[chart],
                                                     point_on_circle_for_chart(chart), false);
        }
        relax_interior_vertices();
      }
    }
    for_int(f, _pmi._faces.num()) assertx(!face_flipped(f));
  }

  // Returns the uv coordinates of chart vertex cv given by set_initial_boundary_uvs(), if any.
  [[nodiscard]] std::optional<Uv> initial_boundary_uv(int cv) const {
    const int v = _cv_vertex[cv];
    if (v >= _initial_boundary_uvs.num()) return {};
    for (const auto& [chart, uv] : _initial_boundary_uvs[v])
      if (chart == _cv_chart[cv]) return uv;
    return {};
  }

  // With straight boundaries, place the corners of the boundary loop of a chart on a circle (spaced by arc length)
  // or, if `use_initial_uvs`, at the uv coordinates given by set_initial_boundary_uvs() (if all are available),
  // place the vertices of each seam (a boundary shared with another chart) on the straight segment between its two
  // corners (spaced by arc length), and register these seams, whose parameters are shared with the adjacent
  // charts.  The vertices on the mesh boundary remain free (placed like the corners), since only the boundaries
  // between charts need consistent parameterizations; constraining them too would make the ears of the mesh
  // boundary (faces with two boundary edges) degenerate.
  // Returns true if the given uv coordinates were used.
  template <typename PointOnCircle>
  bool initialize_straight_chart_boundary(int chart, CArrayView<int> loop, CArrayView<double> cumulative_length,
                                          const PointOnCircle& point_on_circle, bool use_initial_uvs) {
    Array<int> corner_indices;  // Indices in loop of the corners.
    for_int(i, loop.num()) if (_vertex_is_corner[_cv_vertex[loop[i]]]) corner_indices.push(i);
    bool placed = false;
    if (use_initial_uvs && corner_indices.num() >= 3 &&
        ranges::all_of(corner_indices, [&](int i) { return initial_boundary_uv(loop[i]).has_value(); })) {
      // The polygon must be convex (as on a circle), since a vertex split of a reflex corner may have no valid
      // position on the adjacent seams.
      Array<Uvd> corner_uvds;
      for (const int i : corner_indices) corner_uvds.push(to_uvd(*initial_boundary_uv(loop[i])));
      if (const auto convex = convexify_polygon(corner_uvds)) {
        // Place the corners, and the other boundary vertices on the polygon edges spaced by arc length.
        for_int(segment, corner_indices.num()) {
          const int i0 = corner_indices[segment];
          const int next = (segment + 1) % corner_indices.num();
          const int i1 = next ? corner_indices[next] : corner_indices[0] + loop.num();
          const Uvd uvd0 = (*convex)[segment], uvd1 = (*convex)[next];
          const auto length_at = [&](int i) {
            return i < loop.num() ? cumulative_length[i]
                                  : cumulative_length.last() + cumulative_length[i - loop.num()];
          };
          for (int i = i0; i < i1; i++) {
            const double fraction = (length_at(i) - length_at(i0)) / (length_at(i1) - length_at(i0));
            _uv[loop[i % loop.num()]] = convert<float>(interp(uvd1, uvd0, float(fraction)));
          }
        }
        placed = true;
      }
    }
    if (!placed) for_int(i, loop.num()) _uv[loop[i]] = convert<float>(point_on_circle(i));
    if (corner_indices.empty()) {
      if (ranges::any_of(loop, [&](int cv) { return chart_across_boundary_edge(cv) >= 0; }))
        assertnever(sform("Chart %d has a boundary with another chart but no corners", chart));
      return placed;
    }
    for_int(segment, corner_indices.num()) {
      const int i0 = corner_indices[segment];
      const int i1 = segment + 1 < corner_indices.num() ? corner_indices[segment + 1] : corner_indices[0] + loop.num();
      const int chart_across = chart_across_boundary_edge(loop[i0]);
      if (chart_across < 0) continue;  // The mesh boundary is not a seam; it remains free.
      const int v0 = _cv_vertex[loop[i0]], v1 = _cv_vertex[loop[i1 % loop.num()]];
      if (v0 == v1) assertnever(sform("The boundary between charts %d and %d is a closed loop", chart, chart_across));
      const string key = seam_key(v0, v1, chart, chart_across);
      int k;
      if (const int* pk = _seam_index.find_ptr(key)) {
        k = *pk;
      } else {
        k = _seams.add(1);
        _seams[k] = {V(v0, v1), V(chart, chart_across)};
        _seam_index.enter(key, k);
      }
      const auto length_at = [&](int i) {  // Cumulative arc length, continuing across the end of the loop.
        return i < loop.num() ? cumulative_length[i] : cumulative_length.last() + cumulative_length[i - loop.num()];
      };
      for (int i = i0 + 1; i < i1; i++) {
        const int v = _cv_vertex[loop[i % loop.num()]];
        if (_vertex_seam[v] < 0) {  // The first chart to reach the seam defines the parameters of its vertices.
          const double fraction = (length_at(i) - length_at(i0)) / (length_at(i1) - length_at(i0));
          _vertex_seam[v] = k;
          _vertex_seam_param[v] = _seams[k].corners[0] == v0 ? fraction : 1. - fraction;
        }
        assertx(_vertex_seam[v] == k);
      }
    }
    for (const int cv : loop)
      if (_vertex_seam[_cv_vertex[cv]] >= 0)
        _uv[cv] = convert<float>(seam_point(_vertex_seam[_cv_vertex[cv]], chart, _vertex_seam_param[_cv_vertex[cv]]));
    return placed;
  }

  // *** Vertex optimization.

  // Restrict [tmin, tmax] such that the moving point `origin + t * direction` (the new position of a chart vertex)
  // keeps all its ring faces with ccw orientation.
  static void clip_line_interval_to_ring_kernel(const Uvd& origin, const Uvd& direction, CArrayView<Uvd> ring_uvds,
                                                bool is_boundary, double& tmin, double& tmax) {
    const int num_edges = is_boundary ? ring_uvds.num() - 1 : ring_uvds.num();
    for_int(i, num_edges) clip_line_interval_to_left_halfplane(origin, direction, ring_uvds[i],
                                                               ring_uvds[(i + 1) % ring_uvds.num()], tmin, tmax);
  }

  // Gather the parametric intervals over which the two boundary edges of boundary chart vertex cv, as it moves
  // along `origin + t * direction`, would intersect other edges of the chart boundary.
  void gather_boundary_crossing_intervals(int cv, const VertexRing& ring, const Uvd& origin, const Uvd& direction,
                                          Array<std::pair<double, double>>& intervals) const {
    intervals.init(0);
    const int boundary_neighbor0 = ring.neighbors[0], boundary_neighbor1 = ring.neighbors.last();
    for (const int cv0 : _chart_boundary_cvs[_cv_chart[cv]]) {
      const int cv1 = _cv_boundary_next[cv0];
      if (cv0 == cv || cv1 == cv) continue;
      const Uvd uvd0 = to_uvd(_uv[cv0]), uvd1 = to_uvd(_uv[cv1]);
      for (const int anchor : {boundary_neighbor0, boundary_neighbor1}) {
        if (cv0 == anchor || cv1 == anchor) continue;
        const auto [lo, hi] = segment_crossing_interval(origin, direction, to_uvd(_uv[anchor]), uvd0, uvd1);
        if (lo <= hi) intervals.push({lo, hi});
      }
    }
  }

  // Returns true if the boundary edges of boundary chart vertex cv intersect any other edge of the chart boundary.
  [[nodiscard]] bool boundary_edges_cross_boundary(int cv, const VertexRing& ring) const {
    const Uvd uvd = to_uvd(_uv[cv]);
    const int boundary_neighbor0 = ring.neighbors[0], boundary_neighbor1 = ring.neighbors.last();
    for (const int cv0 : _chart_boundary_cvs[_cv_chart[cv]]) {
      const int cv1 = _cv_boundary_next[cv0];
      if (cv0 == cv || cv1 == cv) continue;
      const Uvd uvd0 = to_uvd(_uv[cv0]), uvd1 = to_uvd(_uv[cv1]);
      for (const int anchor : {boundary_neighbor0, boundary_neighbor1}) {
        if (cv0 == anchor || cv1 == anchor) continue;
        if (segments_intersect(uvd, to_uvd(_uv[anchor]), uvd0, uvd1)) return true;
      }
    }
    return false;
  }

  // Minimum distance between nonlocal portions of the boundary of a chart.  Even without packing gutters, a small
  // clearance is needed, or else the roundoff in rescaling the charts could make nearly touching portions intersect.
  [[nodiscard]] double boundary_clearance(int chart) const {
    const double k_min_fraction = 1e-4;
    return max(_growth_mode ? _min_boundary_clearance : 0., k_min_fraction * chart_length_scale(chart));
  }

  // Returns true if moving boundary chart vertex cv from old_uvd to new_uvd keeps its two boundary edges far
  // enough from the nonlocal edges of its chart boundary: each such edge must remain at least the minimum
  // clearance away, or else no closer than it was (so that a portion already too close may still move away).
  // The local edges, which are naturally close, are those adjacent to the two boundary neighbors of cv and those
  // within an arc length of 1.5 times the minimum clearance beyond these neighbors along the boundary.  (On a
  // straight boundary, the distance to the moving edges equals this arc length; at a right-angle corner, it
  // exceeds the clearance; only a narrower fold of the boundary is constrained.)
  [[nodiscard]] bool keeps_boundary_clearance(int cv, const VertexRing& ring, const Uvd& old_uvd,
                                              const Uvd& new_uvd) const {
    const double clearance = boundary_clearance(_cv_chart[cv]);
    const double local_arc_length = 1.5 * clearance;
    Array<int> local_cvs;  // Boundary chart vertices near cv along the boundary.
    local_cvs.push(cv);
    const auto boundary_previous = [&](int cvp) {
      const VertexRing ringp = get_vertex_ring(cvp);
      return ringp.neighbors[0] == _cv_boundary_next[cvp] ? ringp.neighbors.last() : ringp.neighbors[0];
    };
    for (const bool forward : {true, false}) {
      double arc_length = 0.;
      for (int cvp = cv, step = 0;; step++) {
        const int cvq = forward ? _cv_boundary_next[cvp] : boundary_previous(cvp);
        if (cvq == cv) break;
        // The arc length is measured from the boundary neighbor of cv, which is always local.
        if (step > 0) arc_length += mag(to_uvd(_uv[cvq]) - to_uvd(_uv[cvp]));
        if (arc_length > local_arc_length) break;
        if (!contains(local_cvs, cvq)) local_cvs.push(cvq);
        cvp = cvq;
      }
    }
    const Uvd neighbor_uvd0 = to_uvd(_uv[ring.neighbors[0]]), neighbor_uvd1 = to_uvd(_uv[ring.neighbors.last()]);
    const Uvd box_min = min(new_uvd, min(neighbor_uvd0, neighbor_uvd1)) - twice(clearance);
    const Uvd box_max = max(new_uvd, max(neighbor_uvd0, neighbor_uvd1)) + twice(clearance);
    for (const int cv0 : _chart_boundary_cvs[_cv_chart[cv]]) {
      const int cv1 = _cv_boundary_next[cv0];
      const Uvd uvd0 = to_uvd(_uv[cv0]), uvd1 = to_uvd(_uv[cv1]);
      if (max(uvd0[0], uvd1[0]) < box_min[0] || min(uvd0[0], uvd1[0]) > box_max[0] ||
          max(uvd0[1], uvd1[1]) < box_min[1] || min(uvd0[1], uvd1[1]) > box_max[1])
        continue;  // Quick test: the edge is farther than the clearance.
      if (contains(local_cvs, cv0) || contains(local_cvs, cv1)) continue;
      for (const int anchor : {ring.neighbors[0], ring.neighbors.last()}) {
        const Uvd anchor_uvd = to_uvd(_uv[anchor]);
        const double new_distance = segment_distance(new_uvd, anchor_uvd, uvd0, uvd1);
        if (new_distance < clearance && new_distance < segment_distance(old_uvd, anchor_uvd, uvd0, uvd1)) return false;
      }
    }
    return true;
  }

  // Returns the (closed) feasible parametric interval for moving chart vertex cv along `origin + t * direction`,
  // or an empty interval (tmin > tmax) if the origin is itself infeasible.
  [[nodiscard]] std::pair<double, double> feasible_line_interval(int cv, const VertexRing& ring,
                                                                 CArrayView<Uvd> ring_uvds, const Uvd& origin,
                                                                 const Uvd& direction) const {
    double tmin = -BIGFLOAT, tmax = BIGFLOAT;
    if (ring.is_boundary) {
      // The kernel of an open chain is unbounded, so limit the extent of the search.
      double max_distance = 0.;
      for (const Uvd& uvd : ring_uvds) max_distance = max(max_distance, mag(uvd - origin));
      tmin = -2. * max_distance, tmax = 2. * max_distance;
    }
    clip_line_interval_to_ring_kernel(origin, direction, ring_uvds, ring.is_boundary, tmin, tmax);
    if (_growth_mode) clip_line_interval_to_chart_box(_cv_chart[cv], origin, direction, tmin, tmax);
    if (_options.straight_boundaries) clip_line_interval_to_snapshot_kernels(cv, origin, direction, tmin, tmax);
    if (ring.is_boundary && tmin <= tmax) {
      Array<std::pair<double, double>> crossing_intervals;
      gather_boundary_crossing_intervals(cv, ring, origin, direction, crossing_intervals);
      for (const auto [lo, hi] : crossing_intervals) {
        if (hi < 0.) {
          tmin = max(tmin, hi);
        } else if (lo > 0.) {
          tmax = min(tmax, lo);
        } else {
          return {1., 0.};  // The origin is infeasible.
        }
      }
    }
    return {tmin, tmax};
  }

  // Restrict [tmin, tmax] such that `origin + t * direction` lies within the box of the chart, i.e., such that its
  // transformed position rotation(uv) + translation lies within [box_min, box_max].
  void clip_line_interval_to_chart_box(int chart, const Uvd& origin, const Uvd& direction, double& tmin,
                                       double& tmax) const {
    const ChartBox& box = _chart_boxes[chart];
    const double c = std::cos(double(box.angle)), s = std::sin(double(box.angle));
    // The transformed coordinates are (c * u - s * v + tx, s * u + c * v + ty), i.e., dot(row_k, uv) + t_k.
    const Vec2<Uvd> rows{Uvd(c, -s), Uvd(s, c)};
    for_int(k, 2) {
      const double value_at_origin = dot(rows[k], origin) + box.translation[k];
      const double rate_of_change = dot(rows[k], direction);
      for (const double sign : {1., -1.}) {  // Constraints value >= box_min[k] and value <= box_max[k].
        const double slack = sign > 0. ? value_at_origin - box.box_min[k] : box.box_max[k] - value_at_origin;
        const double rate = sign * rate_of_change;
        if (rate > 0.) {
          tmin = max(tmin, -slack / rate);
        } else if (rate < 0.) {
          tmax = min(tmax, -slack / rate);
        } else if (slack < 0.) {
          tmax = tmin - 1.;
        }
      }
    }
  }

  // Data for evaluating the objective on a ring face of a chart vertex being optimized.
  struct OptimizerFace {
    FaceEdgeMetric metric;  // Anchored at the chart vertex being optimized.
    Uvd uvd1, uvd2;         // Domain positions of the next two face vertices in ccw order.
  };

  // Returns an improved domain position for chart vertex cv.  The objective is the scale-invariant chart objective
  // (chart_domain_area * chart_integrated_stretch), as a function of the position of cv.  We compute its gradient
  // and Hessian analytically and perform two Brent line searches, along the Newton direction and along the
  // direction conjugate to it with respect to the Hessian; for a quadratic objective, these two searches reach the
  // exact minimum.  Where the Hessian is not positive definite, the directions are the negative gradient and its
  // perpendicular.  The line searches are restricted to positions that keep the map an embedding.
  [[nodiscard]] Uv optimize_vertex(int cv) const {
    const int v = _cv_vertex[cv];
    const VertexRing ring = get_vertex_ring(cv);
    InlinedArray<Uvd, 12> ring_uvds;
    for (const int cvv : ring.neighbors) ring_uvds.push(to_uvd(_uv[cvv]));
    InlinedArray<OptimizerFace, 12> optimizer_faces;
    for (const int f : ring.faces) {
      const Vec3<int> cvs = face_chart_vertices(f);
      const int corner = _pmi.get_jvf(v, f);
      ASSERTX(cvs[corner] == cv);
      optimizer_faces.push({reanchor_face_edge_metric(_face_edge_metric[f], corner),
                            to_uvd(_uv[cvs[mod3(corner + 1)]]), to_uvd(_uv[cvs[mod3(corner + 2)]])});
    }
    const ChartTotals& totals = _chart_totals[_cv_chart[cv]];
    const LocalTotals current_local = ring_totals(ring);
    const double rest_domain_area = totals.domain_area - current_local.domain_area;
    const double rest_integrated_stretch = totals.integrated_stretch - current_local.integrated_stretch;

    Uvd origin = to_uvd(_uv[cv]);
    const Uvd start = origin;
    const bool check_clearance = ring.is_boundary;

    // Compute the gradient and Hessian of the chart objective with respect to the position of cv.
    double local_stretch = 0., local_area = 0.;
    Uvd stretch_gradient{0., 0.}, area_gradient{0., 0.};
    SGrid<double, 2, 2> stretch_hessian{};
    for (const OptimizerFace& optimizer_face : optimizer_faces) {
      const auto derivatives =
          face_derivatives(optimizer_face.metric, origin, optimizer_face.uvd1, optimizer_face.uvd2);
      if (!derivatives) return _uv[cv];  // The current position is invalid; leave it unchanged.
      local_stretch += derivatives->integrated_stretch;
      local_area += derivatives->domain_area;
      stretch_gradient += derivatives->stretch_gradient;
      area_gradient += derivatives->area_gradient;
      stretch_hessian += derivatives->stretch_hessian;
    }
    // During growth into the chart boxes, the objective is the chart integrated stretch alone (without the domain
    // area factor), so that the chart expands until constrained by its box.
    const double total_area = _growth_mode ? 1. : rest_domain_area + local_area;
    const double total_stretch = rest_integrated_stretch + local_stretch;
    if (_growth_mode) area_gradient = Uvd(0., 0.);
    const Uvd gradient = area_gradient * total_stretch + stretch_gradient * total_area;
    SGrid<double, 2, 2> hessian;
    for_int(i, 2) for_int(j, 2) {
      hessian[i, j] = area_gradient[i] * stretch_gradient[j] + stretch_gradient[i] * area_gradient[j] +
                      total_area * stretch_hessian[i, j];
    }
    const double determinant = hessian[0, 0] * hessian[1, 1] - square(hessian[0, 1]);
    const bool positive_definite = hessian[0, 0] > 0. && determinant > 0.;
    Uvd direction1, direction2;
    if (positive_definite) {
      direction1 = -Uvd(hessian[1, 1] * gradient[0] - hessian[0, 1] * gradient[1],
                        hessian[0, 0] * gradient[1] - hessian[0, 1] * gradient[0]) /
                   determinant;
      const Uvd hessian_times_direction1(hessian[0, 0] * direction1[0] + hessian[0, 1] * direction1[1],
                                         hessian[0, 1] * direction1[0] + hessian[1, 1] * direction1[1]);
      direction2 = Uvd(-hessian_times_direction1[1], hessian_times_direction1[0]);
    } else {
      direction1 = -gradient;
      direction2 = Uvd(-gradient[1], gradient[0]);
    }
    if (!direction1.normalize() || !direction2.normalize()) return _uv[cv];  // Already at a stationary point.

    Uvd direction;
    const auto chart_objective_along_line = [&](double t) {
      const Uvd uvd = origin + direction * t;
      double line_area = 0., line_stretch = 0.;
      for (const OptimizerFace& optimizer_face : optimizer_faces) {
        line_area += twice_signed_area(uvd, optimizer_face.uvd1, optimizer_face.uvd2) / 2.;
        line_stretch +=
            integrated_squared_stretch(optimizer_face.metric, uvd, optimizer_face.uvd1, optimizer_face.uvd2);
      }
      if (_growth_mode) return rest_integrated_stretch + line_stretch;
      return (rest_domain_area + line_area) * (rest_integrated_stretch + line_stretch);
    };

    for (const Uvd& line_direction : {direction1, direction2}) {
      direction = line_direction;
      auto [tmin, tmax] = feasible_line_interval(cv, ring, ring_uvds, origin, direction);
      if (!(tmin <= 0. && tmax >= 0.)) break;
      // Keep some distance away from the boundary of the feasible interval to avoid degenerate triangles.
      const double k_pad_fraction = .01;
      const double extent = tmax - tmin;
      tmin += extent * k_pad_fraction;
      tmax -= extent * k_pad_fraction;
      if (!(tmin < tmax)) continue;
      const int bits = 26;  // Half the number of mantissa bits in double.
      std::uintmax_t max_iter = _optim_line_search_iter;
      const auto [t_best, objective_best] = brent_minimize(chart_objective_along_line, tmin, tmax, bits, max_iter);
      if (!(objective_best < chart_objective_along_line(0.))) continue;
      double t = t_best;
      if (check_clearance) {  // If the step brings boundary portions too close, try shorter steps.
        for (int i = 0; i < 6 && !keeps_boundary_clearance(cv, ring, start, origin + direction * t); i++) t *= .5;
        if (!keeps_boundary_clearance(cv, ring, start, origin + direction * t) ||
            !(chart_objective_along_line(t) < chart_objective_along_line(0.)))
          continue;
      }
      origin += direction * t;
    }
    return convert<float>(origin);
  }

  // Optimize the position of chart vertex cv and update the chart totals accordingly.
  void optimize_vertex_and_update_totals(int cv) {
    if (is_constrained(cv)) {
      const int v = _cv_vertex[cv];
      if (_vertex_is_corner[v]) return;  // Corners are fixed.
      // A seam vertex moves along the seam, in all its charts.
      Array<LocalTotals> old_locals;
      for (int cvv = _vertex_first_cv[v]; cvv >= 0; cvv = _cv_next[cvv])
        old_locals.push(is_orphaned(cvv) ? LocalTotals{} : ring_totals(get_vertex_ring(cvv)));
      set_seam_param(v, optimize_seam_vertex(v));
      int index = 0;
      for (int cvv = _vertex_first_cv[v]; cvv >= 0; cvv = _cv_next[cvv], index++) {
        if (is_orphaned(cvv)) continue;
        const LocalTotals new_local = ring_totals(get_vertex_ring(cvv));
        ChartTotals& totals = _chart_totals[_cv_chart[cvv]];
        totals.domain_area += new_local.domain_area - old_locals[index].domain_area;
        totals.integrated_stretch += new_local.integrated_stretch - old_locals[index].integrated_stretch;
      }
      return;
    }
    const VertexRing ring = get_vertex_ring(cv);
    const LocalTotals old_local = ring_totals(ring);
    _uv[cv] = optimize_vertex(cv);
    const LocalTotals new_local = ring_totals(ring);
    ChartTotals& totals = _chart_totals[_cv_chart[cv]];
    totals.domain_area += new_local.domain_area - old_local.domain_area;
    totals.integrated_stretch += new_local.integrated_stretch - old_local.integrated_stretch;
  }

  // Move chart vertex cv to the maximin point of its ring (see maximin_point_of_ring()), unless this would make
  // the boundary edges of a boundary chart vertex cross the chart boundary.
  void untangle_vertex(int cv) {
    if (is_constrained(cv)) return;
    const VertexRing ring = get_vertex_ring(cv);
    Array<Uvd> ring_uvds;
    for (const int cvv : ring.neighbors) ring_uvds.push(to_uvd(_uv[cvv]));
    Uvd box_min = ring_uvds[0], box_max = ring_uvds[0];
    for (const Uvd& uvd : ring_uvds) box_min = min(box_min, uvd), box_max = max(box_max, uvd);
    if (ring.is_boundary) {  // The kernel of an open chain is unbounded, so extend the search moderately.
      const Uvd expansion = twice(mag(box_max - box_min) * .5);
      box_min -= expansion, box_max += expansion;
    }
    const Uv old_uv = _uv[cv];
    _uv[cv] = convert<float>(maximin_point_of_ring(ring_uvds, ring.is_boundary, box_min, box_max));
    if (ring.is_boundary && boundary_edges_cross_boundary(cv, ring)) _uv[cv] = old_uv;
  }

  // Repair the flipped faces in the neighborhood of chart vertex cvt by repeatedly untangling the chart vertices
  // incident to flipped faces, starting with the ring of cvt and extending the watched faces to the rings of the
  // moved chart vertices.  Returns true if successful, i.e., if also the boundary edges of cvt do not cross the
  // chart boundary.
  bool untangle_neighborhood(int cvt) {
    Array<int> watched_faces(get_vertex_ring(cvt).faces);
    for_int(round, 50) {
      Array<int> cvs_to_move;
      for (const int f : watched_faces)
        if (face_flipped(f))
          for (const int cv : face_chart_vertices(f))
            if (!contains(cvs_to_move, cv)) cvs_to_move.push(cv);
      if (cvs_to_move.empty()) {
        const VertexRing ring = get_vertex_ring(cvt);
        return !ring.is_boundary || !boundary_edges_cross_boundary(cvt, ring);
      }
      for (const int cv : cvs_to_move) {
        untangle_vertex(cv);
        for (const int f : get_vertex_ring(cv).faces)
          if (!contains(watched_faces, f)) watched_faces.push(f);
      }
    }
    return false;
  }

  // *** Coarse-to-fine refinement.

  // Determine an initial domain position for a new chart vertex cvt of a vertex split, such that its ring faces
  // have ccw orientation (and, if it is on the chart boundary, such that the chart boundary does not
  // self-intersect).  Returns false if no such position was found.
  bool place_vsplit_vertex(int cvt) {
    const VertexRing ring = get_vertex_ring(cvt);
    Array<Uvd> ring_uvds;
    for (const int cvv : ring.neighbors) ring_uvds.push(to_uvd(_uv[cvv]));
    const Array<Uvd> kernel = ring_kernel_polygon(ring_uvds, ring.is_boundary);
    if (const std::optional<Uvd> kernel_centroid = polygon_centroid(kernel)) {
      if (!ring.is_boundary) {
        _uv[cvt] = convert<float>(*kernel_centroid);
        return true;
      }
      // For a boundary vertex, prefer the midpoint of its two boundary neighbors if it lies strictly inside the
      // kernel, or else the closest kernel point, moved slightly toward a centroid of the kernel near the ring, so
      // that it lies strictly inside the kernel.  If the resulting boundary edges cross the chart boundary, try
      // positions progressively closer to that centroid, and finally positions very close to the preferred one,
      // which succeed if another portion of the chart boundary is nearby.
      const Uvd midpoint = (ring_uvds[0] + ring_uvds.last()) / 2.;
      const Uvd preferred = closest_point_in_convex_polygon(kernel, midpoint);
      const std::optional<Uvd> local_centroid =
          polygon_centroid(ring_kernel_polygon(ring_uvds, true, /*expand_box_for_open_chain=*/false));
      const Uvd centroid = local_centroid ? *local_centroid : *kernel_centroid;
      const bool midpoint_is_inside = is_strictly_inside_convex_polygon(kernel, midpoint);
      for (const double fraction : {0., .02, .1, .25, .5, 1., 2e-3, 2e-4, 2e-5}) {
        if (fraction == 0. && !midpoint_is_inside) continue;
        _uv[cvt] = convert<float>(preferred + (centroid - preferred) * fraction);
        if (fraction == 0. && ring_has_flipped_face(ring)) continue;
        if (!boundary_edges_cross_boundary(cvt, ring)) return true;
      }
      // If the chart nearly surrounds the vertex, the valid positions may all lie in the part of the kernel on the
      // inner side of the line through the two boundary neighbors, away from the positions above.
      if (const std::optional<Uvd> inner_centroid = polygon_centroid(ring_kernel_polygon(ring_uvds, false))) {
        for (const double fraction : {0., .5, .9}) {
          for (const Uvd& neighbor_uvd : {ring_uvds.last(), ring_uvds[0]}) {
            _uv[cvt] = convert<float>(*inner_centroid + (neighbor_uvd - *inner_centroid) * fraction);
            if (!ring_has_flipped_face(ring) && !boundary_edges_cross_boundary(cvt, ring)) return true;
          }
        }
      }
    }
    Uvd centroid{0., 0.};
    for (const Uvd& uvd : ring_uvds) centroid += uvd;
    _uv[cvt] = convert<float>(centroid / double(ring_uvds.num()));
    return false;
  }

  bool apply_vsplit() {
    const Vsplit* vspl = _pmi.rstream().peek_next_vsplit();
    if (!vspl) return false;
    int vs;
    {
      const int flclw = vspl->flclw;
      const int vs_index = (vspl->code & Vsplit::VSINDEX_MASK) >> Vsplit::VSINDEX_SHIFT;
      vs = _pmi._wedges[_pmi._faces[flclw].wedges[vs_index]].vertex;
      for (const int f : _pmi.ccw_faces(vs, flclw)) accumulate_face_totals(f, -1.);
      if (_options.straight_boundaries) record_ring_snapshots(vs, flclw);
    }
    const bool has_right_face = vspl->vlr_offset1 > 1;
    assertx(_pmi.next());  // Perform the vertex split.
    const int vt = _pmi._vertices.num() - 1;
    const int fnew = _pmi._faces.num() - 1;
    // Create the chart vertices of vt, initially at the positions of the corresponding chart vertices of vs.
    for (const int f : _pmi.ccw_faces(vt, fnew)) {
      const int chart = face_chart(f);
      if (find_chart_vertex(vt, chart) >= 0) continue;
      const int cvs = find_chart_vertex(vs, chart);
      if (cvs < 0) assertnever(sform("Vertex split introduces chart %d at vertex %d", chart, vs));
      create_chart_vertex(vt, chart, _uv[cvs]);
    }
    // Gather the faces adjacent to vs or vt, i.e., the faces whose shape or metric may have changed.
    InlinedArray<int, 24> changed_faces;
    for (const int v : {vs, vt})
      for (const int f : _pmi.ccw_faces(v, fnew))
        if (!contains(changed_faces, f)) changed_faces.push(f);
    for (const int f : changed_faces)
      for (const int v : _pmi.face_vertices(f))
        if (find_chart_vertex(v, face_chart(f)) < 0)
          assertnever(sform("Vertex split introduces chart %d at vertex %d", face_chart(f), v));
    for (const int v : {vs, vt}) update_chart_vertex_somefaces(v, fnew);
    const int vsplit_index = vt - _base_nvertices;
    if (_signal_face_metrics.num() && !_use_signal_metric) {  // Record the vertex split for later propagation.
      assertx(_vsplit_records.num() == vsplit_index);
      _vsplit_records.add(1);
      VsplitRecord& record = _vsplit_records.last();
      const int fl = _pmi._faces.num() - 1 - int(has_right_face), fr = has_right_face ? _pmi._faces.num() - 1 : -1;
      record.removed_faces = V(fl, fr);
      for_int(side, 2) {
        const int f = record.removed_faces[side];
        record.receiving_faces[side] = V(-1, -1);
        if (f < 0) continue;
        // The removed face (vs, vt, vx) gives its tensor to the faces of the same chart across its edges (vt, vx)
        // and (vs, vx), or else to some other face of the same chart adjacent to vs or vt.
        for_int(i, 2) {
          const int ff = _pmi.opp_face(f, _pmi.get_jvf(i == 0 ? vs : vt, f));
          if (ff >= 0 && face_chart(ff) == face_chart(f)) record.receiving_faces[side, i] = ff;
        }
        if (record.receiving_faces[side] == V(-1, -1)) {
          for (const int ff : changed_faces) {
            if (ff != fl && ff != fr && face_chart(ff) == face_chart(f)) {
              record.receiving_faces[side, 0] = ff;
              break;
            }
          }
        }
      }
      record.changed_faces = Array<int>(changed_faces);
    }
    _face_edge_metric.resize(_pmi._faces.num());
    if (_use_signal_metric) {  // Restore the tensors of the changed faces at this level of detail.
      const VsplitRecord& record = _vsplit_records[vsplit_index];
      assertx(record.changed_faces.num() == changed_faces.num());
      for_int(i, changed_faces.num()) {
        assertx(record.changed_faces[i] == changed_faces[i]);
        _face_signal_uv_metric[changed_faces[i]] = record.saved_metrics[i];
      }
    }
    for (const int f : changed_faces) update_face_edge_metric(f);
    // Update the chart boundaries near the split.
    for (const int v : {vs, vt}) {
      for (const auto [vv, unused_ff] : _pmi.ccw_vertices(v, fnew))
        for (int cv = _vertex_first_cv[vv]; cv >= 0; cv = _cv_next[cv]) update_chart_vertex_boundary(cv);
      for (int cv = _vertex_first_cv[v]; cv >= 0; cv = _cv_next[cv]) update_chart_vertex_boundary(cv);
    }

    int nei_iter = _optim_vsplit_nei_iter;
    bool untangled = false;
    if (_options.straight_boundaries) {
      if (num_adjacent_charts(vt) >= 3)
        assertnever(sform("Vertex split introduces chart corner %d; the PM must preserve the chart corners", vt));
      const int cvt0 = primary_chart_vertex(vt);
      const bool on_chart_boundary = get_vertex_ring(cvt0).is_boundary && num_adjacent_charts(vt) == 2 &&
                                     _vertex_first_cv[vt] >= 0 && _cv_next[_vertex_first_cv[vt]] >= 0;
      if (on_chart_boundary && !place_seam_vertex(vt)) {
        Warning("No valid initial position along the chart boundary for a vertex split");
        nei_iter = max(nei_iter, 5);
      }
    }
    for (int cvt = _vertex_first_cv[vt]; cvt >= 0; cvt = _cv_next[cvt]) {
      if (is_constrained(cvt)) continue;
      if (!place_vsplit_vertex(cvt)) {
        // The kernel of the ring is empty, typically because a nearly degenerate domain triangle constrains it.
        // Repair the neighborhood by moving vertices to positions that maximize the minimum face size.
        Warning("Untangling the neighborhood of a vertex split");
        if (!untangle_neighborhood(cvt))  // Stop, because the flipped faces would spread.
          assertnever(sform("Failed to parameterize chart %d near vertex %d (at %d vertices).  %s", _cv_chart[cvt], vt,
                            _pmi._vertices.num(), k_failure_hint));
        untangled = true;
        nei_iter = max(nei_iter, 5);  // It can be a large number because this case is rare.
      }
    }
    for (const int f : changed_faces) accumulate_face_totals(f, 1.);
    if (untangled) recompute_chart_totals();  // (Untangling may move vertices beyond the changed faces.)

    for (int cvt = _vertex_first_cv[vt]; cvt >= 0; cvt = _cv_next[cvt]) {
      for_int(i, _optim_vsplit_vt_iter) optimize_vertex_and_update_totals(cvt);
      for_int(i, nei_iter) {
        for (const int cvv : get_vertex_ring(cvt).neighbors) optimize_vertex_and_update_totals(cvv);
        optimize_vertex_and_update_totals(cvt);
      }
    }
    visualize_vsplit(changed_faces);
    return true;
  }

  static constexpr float k_spatial_fade = 0.3f;

  // Optimize all chart vertices in parallel passes, as in SphereMapper::optimize_all().
  void optimize_all() {
    HH_STIMER("_optimize_all");
    if (!_growth_mode) normalize_chart_scales();
    const int ncv = _cv_vertex.num();
    if (_options.verbose >= 2) std::cerr << sform("nv=%d", _pmi._vertices.num()) << std::flush;
    Array<float> movetol(_num_charts);
    for_int(chart, _num_charts) movetol[chart] = _optim_movetol * chart_length_scale(chart);
    Array<Uv> ar_uv(ncv);
    Array<double> ar_param(_options.straight_boundaries ? _pmi._vertices.num() : 0);  // New seam parameters.
    Array<float> ar_displacement(ncv);
    Array<int> ar_cv(range(ncv));
    const auto by_decreasing_displacement = [&](int cv1, int cv2) {
      return ar_displacement[cv1] > ar_displacement[cv2];
    };

    for_int(iter, _optim_global_iter) {
      fill(ar_displacement, BIGFLOAT);  // Some value larger than any tolerance.
      int num_active = ncv;
      double previous_objective = BIGFLOAT;
      for (int update_iter = 0;; update_iter++) {
        if (!assertw(update_iter < 2000) || !num_active) break;

        ArrayView<int> active_cvs = ar_cv.head(num_active);
        // The cost estimate is deliberately low, so that parallelism is used only for >= ~1000 active vertices;
        // for fewer, the overhead of waking the thread pool in each update iteration exceeds the benefit.
        // A seam vertex (with straight boundaries) is optimized through its primary chart vertex, which sets the
        // new positions of all its chart vertices.
        for (const int cv : active_cvs) ar_uv[cv] = _uv[cv];
        parallel_for({.cycles_per_elem = 100}, range(num_active), [&](int i) {
          const int cv = active_cvs[i];
          if (is_orphaned(cv)) return;
          if (!is_constrained(cv)) {
            ar_uv[cv] = optimize_vertex(cv);
            return;
          }
          const int v = _cv_vertex[cv];
          if (_vertex_is_corner[v] || cv != primary_chart_vertex(v)) return;
          ar_param[v] = optimize_seam_vertex(v);
          for (int cvv = _vertex_first_cv[v]; cvv >= 0; cvv = _cv_next[cvv])
            if (!is_orphaned(cvv))
              ar_uv[cvv] = convert<float>(seam_point(_vertex_seam[v], _cv_chart[cvv], ar_param[v]));
        });
        for (const int cv : active_cvs)
          ar_displacement[cv] = min(ar_displacement[cv], BIGFLOAT / 2.f) + float(dist(ar_uv[cv], _uv[cv]));

        sort(active_cvs, by_decreasing_displacement);

        // Commit the moves of a subset of chart vertices with disjoint rings, so that each move remains valid.
        Array<bool> locked(ncv, false);
        for (const int cv : active_cvs) {
          if (locked[cv]) continue;
          if (is_orphaned(cv)) {
            ar_displacement[cv] = 0.f;
            continue;
          }
          if (is_constrained(cv)) {
            const int v = _cv_vertex[cv];
            if (_vertex_is_corner[v] || cv != primary_chart_vertex(v)) {
              ar_displacement[cv] = 0.f;
              continue;
            }
            // Commit the move of the seam vertex in all its charts, if none of its chart vertices is locked.
            bool any_locked = false;
            float displacement = 0.f;
            for (int cvv = _vertex_first_cv[v]; cvv >= 0; cvv = _cv_next[cvv]) {
              if (is_orphaned(cvv)) continue;
              any_locked |= locked[cvv];
              displacement = max(displacement, float(dist(ar_uv[cvv], _uv[cvv])));
            }
            if (any_locked) continue;
            set_seam_param(v, ar_param[v]);
            for (int cvv = _vertex_first_cv[v]; cvv >= 0; cvv = _cv_next[cvv]) {
              if (is_orphaned(cvv)) continue;
              ar_displacement[cvv] = 0.f;
              lock_snapshot_neighbors(cvv, locked);
              for (const int cvvv : get_vertex_ring(cvv).neighbors) {
                locked[cvvv] = true;
                ar_displacement[cvvv] += displacement * k_spatial_fade;
              }
            }
            continue;
          }
          const float displacement = float(dist(ar_uv[cv], _uv[cv]));
          const VertexRing ring = get_vertex_ring(cv);
          if (displacement > 0.f && _cv_boundary_next[cv] >= 0) {
            // A boundary move was validated against the previous boundary; verify it against the current one.
            const Uv old_uv = std::exchange(_uv[cv], ar_uv[cv]);
            bool crossing = boundary_edges_cross_boundary(cv, ring);
            _uv[cv] = old_uv;
            if (!crossing) crossing = !keeps_boundary_clearance(cv, ring, to_uvd(old_uv), to_uvd(ar_uv[cv]));
            if (crossing) {
              ar_displacement[cv] = 0.f;
              continue;
            }
          }
          _uv[cv] = ar_uv[cv];
          ar_displacement[cv] = 0.f;
          if (_options.straight_boundaries) lock_snapshot_neighbors(cv, locked);
          for (const int cvv : ring.neighbors) {
            locked[cvv] = true;
            ar_displacement[cvv] += displacement * k_spatial_fade;
          }
        }
        recompute_chart_totals();
        if (_options.verbose >= 2 && update_iter % 10 == 0) std::cerr << "." << std::flush;

        sort(ar_cv, by_decreasing_displacement);
        num_active = 0;
        while (num_active < ncv && ar_displacement[ar_cv[num_active]] > movetol[_cv_chart[ar_cv[num_active]]])
          num_active++;

        // End this pass if the objective has barely decreased over the last 100 update iterations.  A long tail of
        // small moves (e.g., when a large chart grows into its box, a deformation that vertex moves propagate only
        // gradually) improves the objective more slowly than the next pass, in which all vertices are active.
        if (update_iter % 100 == 99) {
          const double objective = total_objective();
          if (previous_objective - objective < _optim_progress_tol * objective) break;
          previous_objective = objective;
        }
      }
      if (_options.verbose >= 2) std::cerr << "|" << std::flush;
    }
    visualize_uvs();
  }

  // *** Visualizer.

  unique_ptr<AtlasVisualizer> _visualizer;
  int _visualizer_nsplits_since_end_frame{0};

  // Send the current mesh to the visualizer, replacing any previous one (e.g., at the start of a coarse-to-fine pass).
  void visualize_mesh() {
    if (!_visualizer) return;
    _visualizer->clear();
    for_int(cv, _cv_vertex.num()) _visualizer->set_vertex(cv, _cv_chart[cv], _uv[cv]);
    Array<int> faces;
    Array<Vec3<int>> faces_cvs;
    for_int(f, _pmi._faces.num()) faces.push(f), faces_cvs.push(face_chart_vertices(f));
    _visualizer->set_faces(faces, faces_cvs);
    _visualizer->end_frame();
  }

  // Send the faces changed by a vertex split and their chart vertices, and periodically show a frame.
  void visualize_vsplit(CArrayView<int> changed_faces) {
    if (!_visualizer) return;
    Array<Vec3<int>> faces_cvs;
    for (const int f : changed_faces) faces_cvs.push(face_chart_vertices(f));
    for (const Vec3<int>& cvs : faces_cvs)
      for (const int cv : cvs) _visualizer->set_vertex(cv, _cv_chart[cv], _uv[cv]);
    _visualizer->set_faces(changed_faces, faces_cvs);
    const int nsplits_threshold = max(1, int((_pmi._faces.num() - 1000) * .03f));
    if (++_visualizer_nsplits_since_end_frame >= nsplits_threshold) {
      _visualizer->end_frame();
      _visualizer_nsplits_since_end_frame = 0;
    }
  }

  // Send the chart vertices that moved (e.g., in a global optimization), and show a frame.
  void visualize_uvs() {
    if (!_visualizer) return;
    for_int(cv, _cv_vertex.num()) _visualizer->set_vertex(cv, _cv_chart[cv], _uv[cv]);
    _visualizer->end_frame();
    _visualizer_nsplits_since_end_frame = 0;
  }

  void goto_nverts(int target_nv) {
    target_nv = min(target_nv, _pmi.rstream()._info._full_nvertices);
    assertx(_pmi._vertices.num() <= target_nv);
    optimize_all();
    if (_pmi._vertices.num() == target_nv) return;

    const int orig_nv = _pmi._vertices.num();
    int nv_next_optimize_all = orig_nv;
    ConsoleProgress cprogress;
    for (;;) {
      if (_pmi._vertices.num() == target_nv) break;
      if (!apply_vsplit()) break;
      const int nv = _pmi._vertices.num();
      cprogress.update(float(nv - orig_nv) / (target_nv - orig_nv));
      if (nv >= nv_next_optimize_all) {
        if (_options.verbose >= 2) cprogress.clear();
        optimize_all();
        const int few_vertices = 1000;
        const float nv_ratio = nv <= few_vertices ? pow(_optim_nv_ratio, 0.5f) : _optim_nv_ratio;
        nv_next_optimize_all = int(nv * nv_ratio + 0.5f);
      }
    }
    if (_options.verbose >= 2) cprogress.clear();
    if (_options.verbose >= 2) std::cerr << "finest_" << std::flush;

    optimize_all();
    if (_options.verbose >= 2) std::cerr << "\n" << std::flush;
    verify_embedding();
  }

  static constexpr const char* k_failure_hint =
      "This is often due to sliver faces, or to sharp edges within the charts (which the PM preserves).  "
      "Try removing them using: Filtermesh -removekey sharp -inscribedc -normalized_maxcrit .02 -reduce";

  void verify_embedding() const {
    if (_options.straight_boundaries) {
      const int num_flipped_coarser = num_flipped_snapshot_faces();
      if (num_flipped_coarser)
        assertnever(sform("The parameterization is not an embedding in the coarser meshes: %d flipped faces",
                          num_flipped_coarser));
    }
    const int num_flipped = int(ranges::count_if(range(_pmi._faces.num()), [&](int f) { return face_flipped(f); }));
    if (num_flipped)
      assertnever(sform("The parameterization is not an embedding: %d of %d faces are flipped.  %s", num_flipped,
                        _pmi._faces.num(), k_failure_hint));
    for_int(chart, _num_charts) for (const int cv : _chart_boundary_cvs[chart]) if (boundary_edges_cross_boundary(
                                                                                        cv, get_vertex_ring(cv)))
        assertnever(sform("The parameterization is not an embedding: the boundary of chart %d self-intersects at "
                          "vertex %d",
                          chart, _cv_vertex[cv]));
  }
};

// ***

AtlasMapper::AtlasMapper(PMeshIter& pmi, Options options)
    : _impl(make_unique<AtlasMapper::Implementation>(pmi, std::move(options))) {}

AtlasMapper::~AtlasMapper() = default;

void AtlasMapper::show_parameters() const { _impl->show_parameters(); }

void AtlasMapper::set_initial_boundary_uvs(Array<Array<ChartUv>> vertex_chart_uvs) {
  _impl->set_initial_boundary_uvs(std::move(vertex_chart_uvs));
}

void AtlasMapper::set_signal_face_metrics(CArrayView<FaceEdgeMetric> fine_face_metrics) {
  _impl->set_signal_face_metrics(fine_face_metrics);
}

void AtlasMapper::compute() { _impl->compute(); }

void AtlasMapper::grow_charts_into_boxes(CArrayView<ChartBox> chart_boxes, float min_boundary_clearance) {
  _impl->grow_charts_into_boxes(chart_boxes, min_boundary_clearance);
}

Array<Uv> AtlasMapper::wedge_uvs() const { return _impl->wedge_uvs(); }

AtlasMapper::StretchStatistics AtlasMapper::show_stretch_statistics() const {
  return _impl->show_stretch_statistics();
}

}  // namespace hh
