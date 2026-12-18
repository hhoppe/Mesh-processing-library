// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/TriangleBvh.h"

#include "libHh/Array.h"
#include "libHh/Facedistance.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"
#include "libHh/Random.h"
using namespace hh;

namespace {

// Add to the mesh a separate triangle (with its own three vertices).
Face add_triangle(GMesh& mesh, const Vec3<Point>& triangle) {
  Vec3<Vertex> va;
  for_int(i, 3) {
    va[i] = mesh.create_vertex();
    mesh.set_point(va[i], triangle[i]);
  }
  return mesh.create_face(va);
}

// Compare the searches with a linear scan over all the triangles, for query points both near and far from the mesh.
void test_random(int num_triangles, float spread) {
  GMesh mesh;
  for_int(i, num_triangles) {
    const Point center(Random::G.unif(), Random::G.unif(), Random::G.unif());
    Vec3<Point> triangle;
    for_int(j, 3) for_int(c, 3) triangle[j][c] = center[c] + spread * (Random::G.unif() - .5f);
    add_triangle(mesh, triangle);
  }
  const TriangleBvh bvh(mesh);
  for_int(j, 200) {
    const float scale = j % 4 == 0 ? 10.f : 1.f;  // Some points are far from the mesh.
    Point p;
    for_int(c, 3) p[c] = scale * (Random::G.unif() - .5f) + .5f;
    const auto [f, bary, clp, d2] = bvh.search(p);
    const Vec3<Point> triangle = mesh.triangle_points(f);
    assertx(dist(interp(triangle, bary), clp) < 1e-5f && abs(dist2(p, clp) - d2) <= 1e-6f * max(d2, 1.f));
    // With a bound max_d2, a face is found only if it lies closer.
    assertx(!bvh.search(p, d2).face && bvh.search(p, d2 * 1.01f + 1e-20f).face);
    float mind2 = BIGFLOAT;
    for (Face f2 : mesh.faces()) mind2 = min(mind2, project_point_triangle(p, mesh.triangle_points(f2)).d2);
    assertx(d2 == mind2);  // The found face may differ from that of the linear scan only in a tie.
  }
}

// Compare first_along_segment() with a linear scan over all the triangles using intersect_segment_with_triangle().
void test_segments(int num_triangles, float spread) {
  GMesh mesh;
  for_int(i, num_triangles) {
    const Point center(Random::G.unif(), Random::G.unif(), Random::G.unif());
    Vec3<Point> triangle;
    for_int(j, 3) for_int(c, 3) triangle[j][c] = center[c] + spread * (Random::G.unif() - .5f);
    add_triangle(mesh, triangle);
  }
  const TriangleBvh bvh(mesh);
  int num_hits = 0;
  for_int(j, 300) {
    Point p1, p2;
    for_int(c, 3) p1[c] = 1.4f * Random::G.unif() - .2f, p2[c] = 1.4f * Random::G.unif() - .2f;
    const auto [f, pint] = bvh.first_along_segment(p1, p2);
    float ref_dist = BIGFLOAT;  // Distance from p1 to the first intersection of the linear scan.
    for (Face f2 : mesh.faces())
      if (const auto pint2 = intersect_segment_with_triangle(p1, p2, mesh.triangle_points(f2)))
        ref_dist = min(ref_dist, dist(p1, *pint2));
    // The linear scan may miss an intersection on a shared edge, but the watertight test does not; otherwise the
    // first intersections agree.
    if (ref_dist != BIGFLOAT) assertx(f && dist(p1, pint) <= ref_dist + 1e-6f);
    if (!f) continue;
    num_hits++;
    assertx(project_point_triangle(pint, mesh.triangle_points(f)).d2 < 1e-10f);
    assertx(abs(dist(p1, pint) + dist(pint, p2) - dist(p1, p2)) < 1e-5f);  // The point lies on the segment.
  }
  assertx(num_hits > 10);
}

// Segments through the center vertex and the shared edges of a fan of triangles always find an intersection.
void test_watertight() {
  GMesh mesh;
  const Vertex vc = mesh.create_vertex();
  mesh.set_point(vc, Point(.31f, .47f, .29f));
  const int n = 7;
  Array<Vertex> ring;
  for_int(i, n) {
    ring.push(mesh.create_vertex());
    const float angle = float(i) / n * TAU;
    mesh.set_point(ring.last(),
                   Point(.31f + std::cos(angle), .47f + std::sin(angle), .29f + .1f * std::sin(3.f * angle)));
  }
  for_int(i, n) mesh.create_face(vc, ring[i], ring[(i + 1) % n]);
  const TriangleBvh bvh(mesh);
  for_int(j, 2000) {
    // A point on a random shared edge (the center vertex when u == 0), and a random direction across the surface.
    const float u = j % 10 == 0 ? 0.f : Random::G.unif();
    const Point p = interp(mesh.point(vc), mesh.point(ring[j % n]), 1.f - u);
    const Vector dir(Random::G.unif() - .5f, Random::G.unif() - .5f, 1.f);
    assertx(bvh.first_along_segment(p - dir * .1f, p + dir * .1f).face);
  }
}

// The intersection of the segment (p1, p2) with the triangle, computed in double precision (Moller and Trumbore):
// the parameter t along the segment, and the smallest barycentric coordinate (negative outside the triangle).
std::optional<std::pair<double, double>> intersect_segment_double(const Point& p1, const Point& p2,
                                                                  const Vec3<Point>& triangle) {
  const auto a = convert<double>(triangle[0]), b = convert<double>(triangle[1]), c = convert<double>(triangle[2]);
  const auto q1 = convert<double>(p1), dir = convert<double>(p2) - q1;
  const auto e1 = b - a, e2 = c - a, h = cross(dir, e2);
  const double det = dot(e1, h);
  if (det == 0.) return {};
  const auto s = q1 - a, q = cross(s, e1);
  const double u = dot(s, h) / det, v = dot(dir, q) / det, t = dot(e2, q) / det;
  if (t < 0. || t > 1.) return {};
  return std::pair{t, min({1. - u - v, u, v})};
}

// Long thin triangles in random orientations (which the hierarchy enters as several pieces), compared with a linear
// scan for both closest points and segment intersections.
void test_slivers() {
  GMesh mesh;
  for_int(i, 300) {
    const Point center(Random::G.unif(), Random::G.unif(), Random::G.unif());
    Vector dir(Random::G.unif() - .5f, Random::G.unif() - .5f, Random::G.unif() - .5f);
    assertx(dir.normalize());
    const Vector side = normalized(cross(dir, Vector(.3f, .5f, .7f))) * 1e-3f;
    add_triangle(mesh, Vec3<Point>(center - dir * .4f, center + dir * .4f, center + side));
  }
  const TriangleBvh bvh(mesh);
  for_int(j, 200) {
    Point p1, p2;
    for_int(c, 3) p1[c] = Random::G.unif(), p2[c] = Random::G.unif();
    // The reference intersections are computed in double precision, in which the barycentric coordinates of a sliver
    // are accurate; an intersection near a sliver boundary (within 1e-6 in barycentric terms) may be found or not.
    float mind2 = BIGFLOAT, inside_dist = BIGFLOAT, near_dist = BIGFLOAT;
    for (Face f : mesh.faces()) {
      const Vec3<Point> triangle = mesh.triangle_points(f);
      mind2 = min(mind2, project_point_triangle(p1, triangle).d2);
      if (const auto result = intersect_segment_double(p1, p2, triangle)) {
        const auto [t, min_bary] = *result;
        const float d = float(t) * dist(p1, p2);
        if (min_bary > 1e-6) inside_dist = min(inside_dist, d);
        if (min_bary > -1e-6) near_dist = min(near_dist, d);
      }
    }
    assertx(bvh.search(p1).d2 == mind2);
    const auto [f, pint] = bvh.first_along_segment(p1, p2);
    if (inside_dist != BIGFLOAT) assertx(f && dist(p1, pint) <= inside_dist + 1e-5f);
    if (f) assertx(near_dist <= dist(p1, pint) + 1e-5f);
  }
}

// A hierarchy over a list of triangles, two of which (a quad) share a face.
void test_triangle_list() {
  const Face f1 = Face(intptr_t{1}), f2 = Face(intptr_t{2});
  const Array<TriangleBvh::Triangle> triangles{
      {V(Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(1.f, 1.f, 0.f)), f1},
      {V(Point(0.f, 0.f, 0.f), Point(1.f, 1.f, 0.f), Point(0.f, 1.f, 0.f)), f1},
      {V(Point(0.f, 0.f, 1.f), Point(1.f, 0.f, 1.f), Point(0.f, 1.f, 1.f)), f2},
  };
  const TriangleBvh bvh(triangles);
  assertx(bvh.search(Point(.8f, .2f, .1f)).face == f1);
  assertx(bvh.search(Point(.2f, .8f, .1f)).face == f1);
  assertx(bvh.search(Point(.2f, .2f, .9f)).face == f2);
  const auto [f, pint] = bvh.first_along_segment(Point(.3f, .6f, 2.f), Point(.3f, .6f, -1.f));
  assertx(f == f2 && pint == Point(.3f, .6f, 1.f));
  const Array<TriangleBvh::Triangle> no_triangles;
  assertx(!TriangleBvh(no_triangles).search(Point(0.f, 0.f, 0.f)).face);
}

}  // namespace

int main() {
  my_setenv("SHOW_STATS", "-2");
  Timer::set_show_times(-1);
  {
    // A mesh with a single triangle.
    GMesh mesh;
    const Face f = add_triangle(mesh, V(Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(0.f, 1.f, 0.f)));
    const TriangleBvh bvh(mesh);
    for (const Point& p : {Point(.2f, .3f, .5f), Point(2.f, 2.f, 0.f), Point(-1.f, -1.f, -1.f)}) {
      const auto [f2, bary, clp, d2] = bvh.search(p);
      assertx(f2 == f);
      SHOW(p, bary, clp, d2);
    }
  }
  {
    // Two parallel triangles, and a degenerate (collinear) one.
    GMesh mesh;
    const Face f1 = add_triangle(mesh, V(Point(0.f, 0.f, 0.f), Point(1.f, 0.f, 0.f), Point(0.f, 1.f, 0.f)));
    const Face f2 = add_triangle(mesh, V(Point(0.f, 0.f, 1.f), Point(1.f, 0.f, 1.f), Point(0.f, 1.f, 1.f)));
    const Face f3 = add_triangle(mesh, V(Point(2.f, 2.f, 2.f), Point(3.f, 3.f, 3.f), Point(4.f, 4.f, 4.f)));
    const TriangleBvh bvh(mesh);
    assertx(bvh.search(Point(.2f, .2f, .3f)).face == f1);
    assertx(bvh.search(Point(.2f, .2f, .7f)).face == f2);
    const auto [f, bary, clp, d2] = bvh.search(Point(5.f, 5.f, 4.f));
    assertx(f == f3);
    SHOW(bary, clp, d2);
  }
  for (const int num_triangles : {2, 3, 5, 8, 9, 100, 1000}) test_random(num_triangles, .1f);
  test_random(300, 1.f);    // Large overlapping triangles.
  test_random(1000, .01f);  // Small triangles.
  test_segments(100, .3f);
  test_segments(1000, .05f);
  test_watertight();
  test_slivers();
  test_triangle_list();
}
