// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/PointSpatial.h"

#include "libHh/Random.h"
#include "libHh/RangeOp.h"
using namespace hh;

namespace {

// Verify that a complete search from query visits each of the points exactly once, in order of increasing distance,
// and with correct distances.
void verify_complete_search(const PointSpatial& sp, const Point& query, CArrayView<Point> points) {
  auto ss = sp.search(query);
  Array<bool> visited(points.num(), false);
  float od2 = 0.f;
  int count = 0;
  for (const auto [i, d2] : ss) {
    assertx(i >= 0 && i < points.num() && !visited[i]);
    visited[i] = true;
    assertx(abs(d2 - dist2(query, points[i])) <= 1e-6f);
    assertx(d2 >= od2);
    od2 = d2;
    count++;
  }
  assertx(count == points.num());
}

// Verify that the first k results of a search match the k nearest points found by a linear scan.
void verify_nearest(const PointSpatial& sp, const Point& query, CArrayView<Point> points, int k) {
  auto ss = sp.search(query);
  Array<float> expected;
  for (const Point& p : points) expected.push(dist2(query, p));
  sort(expected);
  int count = 0;
  for (const auto [i, d2] : ss | views::take(k)) {
    assertx(abs(d2 - expected[count]) <= 1e-6f);
    assertx(abs(dist2(query, points[i]) - expected[count]) <= 1e-6f);
    count++;
  }
  assertx(count == min(k, points.num()));
}

}  // namespace

int main() {
  my_setenv("SHOW_STATS", "-2");
  {
    Vec<Point, 30> pa;
    Point p(.4f, .22f, .87621f);
    const Vector v(.0065f, .0212f, -.01623f);
    for_int(i, pa.num()) {
      pa[i] = p;
      p += v;
    }
    const PointSpatial sp(pa, {});
    auto ss = sp.search(Point(.7f, .2f, .8f));
    for (const auto [i, d2] : ss) std::cerr << sform("Found p%-3d at d2=%-9g  : ", i, d2) << pa[i] << "\n";
    {
      auto ss1 = sp.search(Point(.72f, .55f, .33f));
      for (const auto [i2, d2] : ss1 | views::take(2)) {
        SHOW(i2);
        SHOW(round_fraction_digits(d2, 1e6f));
      }
    }
  }
  {
    const int n = 1000;
    Array<Point> arpts;
    for_int(i, n) {
      Point p;
      for_int(c, 3) p[c] = .1f + .8f * Random::G.unif();
      arpts.push(p);
    }
    const PointSpatial sp(arpts, {});
    // A complete search returns each point once, in order of increasing distance.
    verify_complete_search(sp, Point(1.f / 7.f, .87f, .12f), arpts);
    // The nearest neighbors match a linear scan, for queries inside and outside the region of the points.
    Random random(1);
    for_int(iquery, 40) {
      Point query;
      for_int(c, 3) query[c] = random.unif();
      verify_nearest(sp, query, arpts, 10);
    }
  }
  {
    // An empty PointSpatial.
    const Array<Point> none;
    const PointSpatial sp(none, {});
    const auto ss = sp.search(Point(.5f, .5f, .5f));
    assertx(ss.empty() && ranges::empty(ss));
  }
  {
    // Coincident points and points on the boundary of the unit cube.
    const Array<Point> pa{Point(0.f, 0.f, 0.f), Point(1.f, 1.f, 1.f), Point(.5f, .5f, .5f), Point(.5f, .5f, .5f),
                          Point(1.f, 0.f, 1.f)};
    const PointSpatial sp(pa, {.points_per_cell = .1f});
    Array<int> found;
    auto ss = sp.search(Point(.5f, .5f, .5f));
    for (const auto [i, d2] : ss | views::take(2)) {
      assertx(d2 == 0.f);
      found.push(i);
    }
    sort(found);
    SHOW(found);
    verify_complete_search(sp, Point(1.f, 1.f, 1.f), pa);
    verify_complete_search(sp, Point(0.f, 1.f, 0.f), pa);
  }
  {
    // Grid resolutions from a single cell to a fine grid, and the default resolution.
    Random random(2);
    Array<Point> pa(300);
    for (Point& p : pa) for_int(c, 3) p[c] = random.unif();
    for (const float points_per_cell : {1000.f, 40.f, 4.f, 1.f}) {
      const PointSpatial sp(pa, {.points_per_cell = points_per_cell});
      showf("points_per_cell=%-6g gn=%d\n", points_per_cell, PointSpatial::grid_resolution(pa, points_per_cell));
      for_int(iquery, 20) {
        Point query;
        for_int(c, 3) query[c] = random.unif();
        verify_nearest(sp, query, pa, 8);
      }
      verify_complete_search(sp, Point(.9f, .1f, .5f), pa);
    }
    // The single closest point, as used for a nearest-neighbor query.
    const PointSpatial sp(pa, {});
    SHOW(PointSpatial::grid_resolution(pa));
    const Point query(.25f, .75f, .5f);
    auto ss = sp.search(query);
    const auto [i, d2] = *ss.begin();
    const int expected = narrow_cast<int>(arg_min(transformed(pa, [&](const Point& p) { return dist2(query, p); })));
    assertx(i == expected);
    SHOW(i, round_fraction_digits(d2, 1e6f));
  }
  {
    // The automatic grid resolution adapts to the dimension of the point distribution.
    Random random(3);
    const int n = 20'000;
    const auto show_resolution = [](const char* name, CArrayView<Point> pa) {
      const PointSpatial sp(pa, {});
      showf("%-9s gn=%d\n", name, PointSpatial::grid_resolution(pa));
      for_int(iquery, 10) verify_nearest(sp, pa[iquery * (pa.num() / 10) + 5], pa, 16);
    };
    Array<Point> pa(n);
    for (Point& p : pa) for_int(c, 3) p[c] = .1f + .8f * random.unif();
    show_resolution("volume", pa);
    for (Point& p : pa) {
      Vector v(random.gauss(), random.gauss(), random.gauss());
      assertx(v.normalize());
      p = Point(.5f, .5f, .5f) + v * .4f;
    }
    show_resolution("sphere", pa);
    for (Point& p : pa) p = Point(.1f, .2f, .3f) + Vector(.7f, .5f, .6f) * random.unif();
    show_resolution("segment", pa);
    // Each point repeated 20 times: the occupancy cannot drop below 20, so refining must stop early.
    for_int(i, n) {
      if (i % 20) {
        pa[i] = pa[i - 1];
      } else {
        for_int(c, 2) pa[i][c] = .1f + .8f * random.unif();
        pa[i][2] = .5f;
      }
    }
    show_resolution("repeated", pa);
    // Most points in a tiny cluster: a grid that suits the sparse points is too coarse for the cluster, so the
    // representation is instead a kd-tree, whose complete search must also visit all the points in order.
    for_int(i, n) {
      Point& p = pa[i];
      for_int(c, 3) p[c] = i < n / 10 ? random.unif() : .5f + .001f * random.unif();
    }
    show_resolution("clustered", pa);
    const PointSpatial sp(pa, {.verbose = 0});
    verify_complete_search(sp, pa[n - 1], pa);
  }
}
