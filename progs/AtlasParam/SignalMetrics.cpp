// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasParam/SignalMetrics.h"

#include "libHh/Bbox.h"
#include "libHh/Facedistance.h"
#include "libHh/FrameIO.h"
#include "libHh/GridOp.h"
#include "libHh/Image.h"
#include "libHh/Matrix.h"
#include "libHh/Parallel.h"
#include "libHh/Vector4.h"

namespace hh {

namespace {

// Returns the IMT of a face whose signal is linear, given the signal values at its three corners: the surface area
// times the Gram matrix of the signal differences along the two face edges from corner 0.
[[nodiscard]] AtlasMapper::FaceEdgeMetric linear_signal_face_metric(const Vec3<Point>& triangle,
                                                                    const Vec3<Vec3<float>>& corner_signals) {
  const double area = sqrt(double(area2(triangle)));
  const Vec3<double> difference1 = convert<double>(corner_signals[1] - corner_signals[0]);
  const Vec3<double> difference2 = convert<double>(corner_signals[2] - corner_signals[0]);
  return {area * dot(difference1, difference1), area * dot(difference1, difference2),
          area * dot(difference2, difference2)};
}

}  // namespace

Array<AtlasMapper::FaceEdgeMetric> compute_wedge_signal_metrics(const AWMesh& mesh, const string& signal_name) {
  if (!(signal_name == "rgb" || signal_name == "normal" || signal_name == "position"))
    assertnever("Signal '" + signal_name + "' is not rgb, normal, or position");
  Array<AtlasMapper::FaceEdgeMetric> metrics(mesh._faces.num());
  for_int(f, mesh._faces.num()) {
    Vec3<Vec3<float>> corner_signals;
    for_int(j, 3) {
      const int w = mesh._faces[f].wedges[j];
      const PmWedgeAttrib& attrib = mesh._wedges[w].attrib;
      corner_signals[j] = signal_name == "rgb"      ? Vec3<float>(attrib.rgb)
                          : signal_name == "normal" ? Vec3<float>(attrib.normal)
                                                    : Vec3<float>(mesh._vertices[mesh._wedges[w].vertex].attrib.point);
    }
    metrics[f] = linear_signal_face_metric(mesh.face_points(f), corner_signals);
  }
  return metrics;
}

Array<AtlasMapper::FaceEdgeMetric> compute_sampled_signal_metrics(const AWMesh& mesh, int num_subdivisions,
                                                                  const SignalSampler& sampler) {
  assertx(num_subdivisions >= 0 && num_subdivisions <= 6);
  const int n = 1 << num_subdivisions;
  Array<AtlasMapper::FaceEdgeMetric> metrics(mesh._faces.num());
  parallel_for({.cycles_per_elem = 50'000}, range(mesh._faces.num()), [&](int f) {
    const Vec3<Point> triangle = mesh.face_points(f);
    Vector face_normal = cross(triangle[0], triangle[1], triangle[2]);
    face_normal.normalize();
    Vec3<Vector> normals;
    for_int(j, 3) normals[j] = mesh._wedges[mesh._faces[f].wedges[j]].attrib.normal;
    // Evaluate the signal at the subdivision vertices, indexed by their (i, j) coordinates along the two face
    // edges emanating from corner 0, with i + j <= n.
    Matrix<Vec3<float>> samples(n + 1, n + 1);
    for_int(i, n + 1) for_int(j, n + 1 - i) {
      const float a = float(i) / n, b = float(j) / n;
      const Point point = interp(triangle[0], triangle[1], triangle[2], 1.f - a - b, a);
      Vector normal = interp(normals[0], normals[1], normals[2], 1.f - a - b, a);
      if (!normal.normalize()) normal = face_normal;
      samples[i, j] = sampler(point, normal);
    }
    // Sum the IMTs of the subtriangles, expressed in the coordinates (a, b) along the face edges.  For each
    // subtriangle, d_a and d_b are the derivatives of the signal with respect to a and b.
    double sum00 = 0., sum01 = 0., sum11 = 0.;
    const auto add_subtriangle = [&](const Vec3<float>& d_a, const Vec3<float>& d_b) {
      sum00 += dot(d_a, d_a), sum01 += dot(d_a, d_b), sum11 += dot(d_b, d_b);
    };
    for_int(i, n) for_int(j, n - i) {
      // Upright subtriangle (i, j), (i + 1, j), (i, j + 1).
      add_subtriangle((samples[i + 1, j] - samples[i, j]) * float(n), (samples[i, j + 1] - samples[i, j]) * float(n));
      // Inverted subtriangle (i + 1, j), (i + 1, j + 1), (i, j + 1), if it exists.
      if (i + j <= n - 2)
        add_subtriangle((samples[i + 1, j + 1] - samples[i, j + 1]) * float(n),
                        (samples[i + 1, j + 1] - samples[i + 1, j]) * float(n));
    }
    const double subtriangle_area = sqrt(double(area2(triangle))) / square(n);
    metrics[f] = {subtriangle_area * sum00, subtriangle_area * sum01, subtriangle_area * sum11};
  });
  return metrics;
}

}  // namespace hh
