// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASPARAM_CHARTPACKER_H_
#define MESH_PROCESSING_ATLASPARAM_CHARTPACKER_H_

#include "libHh/Array.h"
#include "libHh/Geometry.h"

namespace hh {

// Packing of the charts of a texture atlas into a square.  Each chart is rotated so that its minimum-area bounding
// rectangle is axis-aligned, and the rectangles (in order of decreasing height) are placed using a skyline
// bottom-left heuristic, possibly with a further quarter turn, choosing the container width that minimizes the
// side of the enclosing square.

struct ChartPackerOptions {
  int texture_size{0};       // Resolution of the square texture, which determines the size of the gutters.
  float gutter_texels{2.f};  // Minimum spacing between the bounding rectangles of the charts, in texels.
};

// A similarity transform of a chart: uv' = rotation(uv) + translation.
struct ChartPlacement {
  float angle{0.f};  // Rotation angle, in radians.
  Vec2<float> translation{0.f, 0.f};
  [[nodiscard]] Uv operator()(const Uv& uv) const;
};

struct ChartPackingResult {
  Array<ChartPlacement> placements;  // For each chart.
  Array<Vec2<Vec2<float>>> boxes;    // For each chart, its bounding rectangle (min, max) after its placement.
  float square_side;                 // Side of the square that contains the packed charts (with origin at zero).
  float efficiency;                  // Fraction of the square covered by the charts.
  float rectangle_efficiency;        // Fraction of the square covered by the bounding rectangles of the charts.
  float intra_rectangle_efficiency;  // Fraction of the bounding rectangles covered by the charts.
};

// Given the domain coordinates of the points of each chart (whose uv must not change scale) and the domain area of
// each chart, determine a placement of each chart in a square.  Charts without points are ignored.
[[nodiscard]] ChartPackingResult pack_charts(CArrayView<Array<Uv>> chart_points, CArrayView<double> chart_areas,
                                             const ChartPackerOptions& options);

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASPARAM_CHARTPACKER_H_
