// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasParam/ChartPacker.h"

#include <functional>  // std::function

#include "libHh/RangeOp.h"

namespace hh {

namespace {

using Uvd = Vec2<double>;

[[nodiscard]] double cross2d(const Uvd& vec1, const Uvd& vec2) { return vec1[0] * vec2[1] - vec1[1] * vec2[0]; }

// Returns the convex hull of the points in ccw order, using Andrew's monotone chain algorithm.
[[nodiscard]] Array<Uvd> convex_hull(Array<Uvd> points) {
  sort(points, [](const Uvd& p1, const Uvd& p2) { return p1[0] < p2[0] || (p1[0] == p2[0] && p1[1] < p2[1]); });
  if (points.num() < 3) return points;
  Array<Uvd> hull;
  for (const int pass : {0, 1}) {
    const int start = hull.num();
    for_int(i, points.num()) {
      const Uvd& point = points[pass == 0 ? i : points.num() - 1 - i];
      while (hull.num() >= start + 2 &&
             cross2d(hull[hull.num() - 1] - hull[hull.num() - 2], point - hull.last()) <= 0.)
        hull.pop();
      hull.push(point);
    }
    hull.pop();  // The last point of each chain is the first point of the other chain.
  }
  return hull;
}

// A chart rotated such that its minimum-area bounding rectangle is axis-aligned, with its width <= its height.
struct OrientedChart {
  double angle;     // Rotation applied to the chart.
  Uvd rotated_min;  // Lower corner of the bounding rectangle of the rotated chart.
  Uvd size;         // Width and height of the bounding rectangle.
};

[[nodiscard]] Uvd rotate(const Uvd& uvd, double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  return Uvd(c * uvd[0] - s * uvd[1], s * uvd[0] + c * uvd[1]);
}

[[nodiscard]] OrientedChart orient_chart(CArrayView<Uv> points) {
  Array<Uvd> uvds;
  for (const Uv& uv : points) uvds.push(Uvd(uv[0], uv[1]));
  const Array<Uvd> hull = convex_hull(std::move(uvds));
  // The minimum-area bounding rectangle has a side collinear with an edge of the convex hull.
  OrientedChart best{0., Uvd(0., 0.), Uvd(BIGFLOAT, BIGFLOAT)};
  for_int(i, hull.num()) {
    const Uvd edge = hull[(i + 1) % hull.num()] - hull[i];
    if (!mag2(edge)) continue;
    const double angle = -std::atan2(edge[1], edge[0]);  // Rotation that makes the edge horizontal.
    Uvd rotated_min(BIGFLOAT, BIGFLOAT), rotated_max(-BIGFLOAT, -BIGFLOAT);
    for (const Uvd& point : hull) {
      const Uvd rotated = rotate(point, angle);
      rotated_min = min(rotated_min, rotated), rotated_max = max(rotated_max, rotated);
    }
    const Uvd size = rotated_max - rotated_min;
    if (size[0] * size[1] < best.size[0] * best.size[1]) best = {angle, rotated_min, size};
  }
  if (best.size[0] > best.size[1]) {  // Rotate by a further quarter turn so that the chart is taller than wide.
    best.angle += D_TAU / 4.;
    // Rotating the rectangle [min, min + size] by 90 degrees maps (x, y) to (-y, x).
    best.rotated_min = Uvd(-(best.rotated_min[1] + best.size[1]), best.rotated_min[0]);
    best.size = Uvd(best.size[1], best.size[0]);
  }
  return best;
}

}  // namespace

Uv ChartPlacement::operator()(const Uv& uv) const {
  const Uvd rotated = rotate(Uvd(uv[0], uv[1]), angle);
  return Uv(float(rotated[0] + translation[0]), float(rotated[1] + translation[1]));
}

ChartPackingResult pack_charts(CArrayView<Array<Uv>> chart_points, CArrayView<double> chart_areas,
                               const ChartPackerOptions& options) {
  assertx(chart_points.num() == chart_areas.num());
  assertx(options.texture_size > 0 && options.gutter_texels >= 0.f);
  const int num_charts = chart_points.num();
  Array<OrientedChart> oriented(num_charts);
  Array<int> charts;  // Charts with points, sorted by decreasing height.
  double total_area = 0.;
  for_int(chart, num_charts) {
    if (chart_points[chart].empty()) continue;
    oriented[chart] = orient_chart(chart_points[chart]);
    charts.push(chart);
    total_area += chart_areas[chart];
  }
  assertx(charts.num());
  // Several orderings of the rectangles are tried, as each heuristic works best on different chart distributions.
  const auto height_key = [&](int chart) { return oriented[chart].size[1]; };
  const auto area_key = [&](int chart) { return oriented[chart].size[0] * oriented[chart].size[1]; };
  const auto perimeter_key = [&](int chart) { return oriented[chart].size[0] + oriented[chart].size[1]; };
  const Vec3<std::function<double(int)>> ordering_keys{height_key, area_key, perimeter_key};

  // Arrange the rectangles using a skyline bottom-left heuristic within a container of the given width: each
  // rectangle (possibly rotated by a quarter turn) is placed at the position that minimizes its top edge.
  // Returns the side of the enclosing square.
  Array<Uvd> corners(num_charts);        // Lower-left corner of each packed rectangle.
  Array<bool> quarter_turn(num_charts);  // Whether each rectangle is rotated by a further quarter turn.
  struct SkylineSegment {
    double x, width, y;
  };
  const auto pack_in_skyline = [&](double container_width, double gutter) {
    Array<SkylineSegment> skyline{{0., container_width, 0.}};
    double max_x = 0., max_y = 0.;
    for (const int chart : charts) {
      double best_top = BIGFLOAT, best_x = 0., best_y = 0.;
      bool best_turn = false;
      for (const bool turn : {false, true}) {
        const Uvd size = turn ? Uvd(oriented[chart].size[1], oriented[chart].size[0]) : oriented[chart].size;
        const double width = size[0] + gutter, height = size[1] + gutter;
        for_int(i, skyline.num()) {
          const double x = skyline[i].x;
          if (x + width > container_width + 1e-12 * container_width && x > 0.) break;
          double y = 0.;
          for (int k = i; k < skyline.num() && skyline[k].x < x + width; k++) y = max(y, skyline[k].y);
          if (y + height < best_top || (y + height == best_top && x < best_x))
            best_top = y + height, best_x = x, best_y = y, best_turn = turn;
        }
      }
      corners[chart] = Uvd(best_x, best_y);
      quarter_turn[chart] = best_turn;
      const Uvd& size = oriented[chart].size;
      const double width = (best_turn ? size[1] : size[0]) + gutter;
      max_x = max(max_x, best_x + width), max_y = max(max_y, best_top);
      // Replace the skyline over [best_x, best_x + width) by a segment at height best_top.
      Array<SkylineSegment> new_skyline;
      for (const SkylineSegment& segment : skyline) {
        const double segment_end = segment.x + segment.width;
        if (segment.x < best_x) new_skyline.push({segment.x, min(segment_end, best_x) - segment.x, segment.y});
        if (segment_end > best_x + width && segment.x < best_x + width) {
          new_skyline.push({best_x, width, best_top});
          new_skyline.push({best_x + width, segment_end - (best_x + width), segment.y});
        } else if (segment_end > best_x + width) {
          new_skyline.push(segment);
        }
      }
      if (!ranges::any_of(new_skyline, [&](const SkylineSegment& segment) { return segment.x == best_x; }))
        new_skyline.push({best_x, width, best_top});
      sort(new_skyline, [](const SkylineSegment& s1, const SkylineSegment& s2) { return s1.x < s2.x; });
      skyline = std::move(new_skyline);
    }
    return max(max_x, max_y);
  };

  // The gutter is specified in texels, so it depends on the side of the square; iterate to converge.
  double max_side = 0.;
  for (const int chart : charts) max_side = max(max_side, oriented[chart].size[1]);
  double side = sqrt(total_area), best_container_width = 0.;
  int best_ordering = 0;
  const auto sort_charts = [&](int ordering) {
    sort(charts, [&](int chart1, int chart2) {
      const double key1 = ordering_keys[ordering](chart1), key2 = ordering_keys[ordering](chart2);
      return key1 > key2 || (key1 == key2 && chart1 < chart2);
    });
  };
  for_int(iter, 4) {
    const double gutter = options.gutter_texels / options.texture_size * side;
    double best_side = BIGFLOAT;
    for_int(ordering, ordering_keys.num()) {
      sort_charts(ordering);
      for_int(k, 200) {
        const double container_width = max(max_side + gutter, sqrt(total_area) * (.7 + .01 * k));
        const double candidate_side = pack_in_skyline(container_width, gutter);
        if (candidate_side < best_side)
          best_side = candidate_side, best_container_width = container_width, best_ordering = ordering;
      }
    }
    side = best_side;
  }
  const double gutter = options.gutter_texels / options.texture_size * side;
  sort_charts(best_ordering);
  side = pack_in_skyline(best_container_width, gutter);
  // Offset all rectangles by half a gutter so that the charts also stay away from the texture border.
  side += gutter;
  double total_rectangle_area = 0.;
  for (const int chart : charts) total_rectangle_area += oriented[chart].size[0] * oriented[chart].size[1];

  ChartPackingResult result;
  result.placements.init(num_charts);
  result.boxes.init(num_charts, V(Vec2<float>(0.f, 0.f), Vec2<float>(0.f, 0.f)));
  for (const int chart : charts) {
    OrientedChart chart_orientation = oriented[chart];
    if (quarter_turn[chart]) {  // Rotating the rectangle [min, min + size] by 90 degrees maps (x, y) to (-y, x).
      chart_orientation.angle += D_TAU / 4.;
      chart_orientation.rotated_min =
          Uvd(-(chart_orientation.rotated_min[1] + chart_orientation.size[1]), chart_orientation.rotated_min[0]);
    }
    const Uvd translation = corners[chart] + twice(gutter / 2.) - chart_orientation.rotated_min;
    result.placements[chart] = {float(chart_orientation.angle), convert<float>(translation)};
    const Uvd size =
        quarter_turn[chart] ? Uvd(chart_orientation.size[1], chart_orientation.size[0]) : chart_orientation.size;
    const Uvd box_min = corners[chart] + twice(gutter / 2.);
    result.boxes[chart] = V(convert<float>(box_min), convert<float>(box_min + size));
  }
  result.square_side = float(side);
  result.efficiency = float(total_area / square(side));
  result.rectangle_efficiency = float(total_rectangle_area / square(side));
  result.intra_rectangle_efficiency = float(total_area / total_rectangle_area);
  return result;
}

}  // namespace hh
