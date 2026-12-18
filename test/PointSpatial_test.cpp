// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/PointSpatial.h"

#include "libHh/Random.h"
#include "libHh/RangeOp.h"
using namespace hh;

namespace {

// Verify that a complete search from query visits each of the points exactly once, in order of increasing distance,
// and with correct distances.
void verify_complete_search(const PointSpatial<int>& sp, const Point& query, CArrayView<Point> points) {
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
void verify_nearest(const PointSpatial<int>& sp, const Point& query, CArrayView<Point> points, int k) {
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
  // The clustered points below trigger this warning, whose message would include a line number of PointSpatial.h.
  my_setenv("ASSERTW_IGNORE", "PointSpatial: the points are too nonuniform for a grid");
  {
    PointSpatial<int> sp(40);
    Vec<Point, 30> pa;
    Point p(.4f, .22f, .87621f);
    const Vector v(.0065f, .0212f, -.01623f);
    for_int(i, pa.num()) {
      pa[i] = p;
      sp.enter(i, pa[i]);
      p += v;
    }
    for (int i = 8; i < pa.num(); i += 7) sp.remove(i, pa[i]);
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
    PointSpatial<int> sp(19);
    const int n = 1000;
    Array<Point> arpts;
    for_int(i, n) {
      Point p;
      for_int(c, 3) p[c] = .1f + .8f * Random::G.unif();
      arpts.push(p);
      sp.enter(i, arpts.last());
    }
    // A complete search returns each point once, in order of increasing distance.
    verify_complete_search(sp, Point(1.f / 7.f, .87f, .12f), arpts);
    // The nearest neighbors match a linear scan, for queries inside and outside the region of the points.
    Random random(1);
    for_int(iquery, 40) {
      Point query;
      for_int(c, 3) query[c] = random.unif();
      verify_nearest(sp, query, arpts, 10);
    }
    // After removing every other point, the search finds only the remaining points, in order.
    for (int i = 1; i < n; i += 2) sp.remove(i, arpts[i]);
    sp.shrink_to_fit();
    const Point query(.5f, .5f, .5f);
    Array<float> expected;
    for (int i = 0; i < n; i += 2) expected.push(dist2(query, arpts[i]));
    sort(expected);
    int count = 0;
    for (const auto [i, d2] : sp.search(query)) {
      assertx(i % 2 == 0 && abs(d2 - dist2(query, arpts[i])) <= 1e-6f);
      assertx(abs(d2 - expected[count]) <= 1e-6f);
      count++;
    }
    assertx(count == n / 2);
    // After clear(), a search finds nothing.
    sp.clear();
    const auto ss = sp.search(query);
    assertx(ss.empty() && ranges::empty(ss));
  }
  {
    // An empty PointSpatial.
    PointSpatial<int> sp(10);
    const auto ss = sp.search(Point(.5f, .5f, .5f));
    assertx(ss.empty());
  }
  {
    // Coincident points and points on the boundary of the unit cube.
    PointSpatial<int> sp(8);
    const Array<Point> pa{Point(0.f, 0.f, 0.f), Point(1.f, 1.f, 1.f), Point(.5f, .5f, .5f), Point(.5f, .5f, .5f),
                          Point(1.f, 0.f, 1.f)};
    for_int(i, pa.num()) sp.enter(i, pa[i]);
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
    // Various grid resolutions including a single cell, and the resolution chosen automatically.
    Random random(2);
    Array<Point> pa(300);
    for (Point& p : pa) for_int(c, 3) p[c] = random.unif();
    for (const int gridn : {1, 2, 7, 30}) {
      PointSpatial<int> sp(gridn);
      for_int(i, pa.num()) sp.enter(i, pa[i]);
      for_int(iquery, 20) {
        Point query;
        for_int(c, 3) query[c] = random.unif();
        verify_nearest(sp, query, pa, 8);
      }
      verify_complete_search(sp, Point(.9f, .1f, .5f), pa);
    }
    // The single closest point, as used for a nearest-neighbor query.
    const PointSpatial sp(pa);
    SHOW(sp.gn());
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
      const PointSpatial sp(pa);
      showf("%-9s gn=%d\n", name, sp.gn());
      for_int(iquery, 10) verify_nearest(sp, pa[iquery * 97], pa, 16);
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
    // Most points in a tiny cluster: the grid that suits the sparse points is too coarse for the cluster.
    for_int(i, n) {
      Point& p = pa[i];
      for_int(c, 3) p[c] = i < n / 10 ? random.unif() : .5f + .001f * random.unif();
    }
    show_resolution("clustered", pa);
  }
}
