// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasSample/SignalSamplers.h"

#include <optional>

#include "libHh/Bbox.h"
#include "libHh/Facedistance.h"
#include "libHh/FrameIO.h"
#include "libHh/GridOp.h"
#include "libHh/Image.h"
#include "libHh/Matrix.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/Resample.h"
#include "libHh/TriangleBvh.h"
#include "libHh/Vector4.h"

namespace hh {

// *** NormalShootingSampler.

class NormalShootingSampler::Implementation {
 public:
  Implementation(PlyMesh mesh, const string& signal_name) : _mesh(std::move(mesh)) {
    if (!_mesh.num_faces()) assertnever("The detailed mesh has no faces");
    if (!contains(V<std::string_view>("normal", "rgb", "uv"), signal_name))
      assertnever("Signal '" + signal_name + "' of the detailed mesh is not normal, rgb, or uv");
    _mesh.fold_corner_uvs();
    std::optional<PlyMesh::Key> key = _mesh.get_attribute(PlyMesh::EElement::wedge, signal_name);
    if (!key || key->dim != (signal_name == "uv" ? 2 : 3))
      assertnever("Detailed mesh lacks '" + signal_name + "' attribute");
    _signal = std::move(*key);
    const Bbox<float, 3> bbox{_mesh._points};
    _max_distance = .05f * mag(bbox[1] - bbox[0]);
    for_int(f, _mesh.num_faces()) {  // Triangulate each polygon as a fan.
      const CArrayView<int> wedges = _mesh.face(f);
      for (const int w : wedges)
        if (!_signal.has_value(w)) assertnever("Detailed mesh lacks '" + signal_name + "' attribute");
      for_int(i, wedges.num() - 2) _triangles.push(V(wedges[0], wedges[i + 1], wedges[i + 2]));
    }
    Array<Bvh::Triangle> triangles(_triangles.num());
    parallel_for({.cycles_per_elem = 100}, range(triangles.num()), [&](const int i) {  //
      triangles[i] = {triangle_points(i), i};
    });
    _bvh.emplace(triangles);
  }

  [[nodiscard]] Vec3<float> sample(const Point& point, const Vector& normal) const {
    int best = -1;  // The index of the triangle.
    Point best_point;
    float best_distance = _max_distance;
    for (const float sign : {1.f, -1.f}) {
      // After a hit in the first direction, the second direction only needs to look for a closer one.
      const Point p2 = point + normal * (sign * best_distance / max(mag(normal), 1e-20f));
      if (const auto [id, pint] = _bvh->first_along_segment(point, p2); id >= 0) {
        if (const float distance = dist(pint, point); best < 0 || distance < best_distance)
          best = id, best_point = pint, best_distance = distance;
      }
    }
    if (best < 0) {  // Fall back to the closest point on the detailed mesh.
      const auto result = _bvh->search(point);
      best = result.face, best_point = result.clp;
    }
    const Bary bary = project_point_triangle(best_point, triangle_points(best)).bary;
    const Vec3<int>& wedges = _triangles[best];
    Vec3<float> value(0.f, 0.f, 0.f);
    for_int(j, 3) for_int(c, _signal.dim) value[c] += _signal.values[wedges[j] * _signal.dim + c] * bary[j];
    return value;
  }

 private:
  using Bvh = GeneralTriangleBvh<int, -1>;  // Each triangle is identified by its index.
  PlyMesh _mesh;
  Array<Vec3<int>> _triangles;  // The wedges of each triangle.
  PlyMesh::Key _signal;         // Per wedge.
  float _max_distance;
  std::optional<Bvh> _bvh;

  [[nodiscard]] Vec3<Point> triangle_points(int i) const {
    const Vec3<int>& wedges = _triangles[i];
    return V(_mesh._points[wedges[0]], _mesh._points[wedges[1]], _mesh._points[wedges[2]]);
  }
};

NormalShootingSampler::NormalShootingSampler(PlyMesh detailed_mesh, const string& signal_name)
    : _impl(std::make_shared<Implementation>(std::move(detailed_mesh), signal_name)) {}

Vec3<float> NormalShootingSampler::operator()(const Point& point, const Vector& normal) const {
  return _impl->sample(point, normal);
}

// *** ImageProjectionSampler.

class ImageProjectionSampler::Implementation {
 public:
  Implementation(const string& image_filename, const string& view_frame_string) {
    std::istringstream iss(view_frame_string);
    const ObjectFrame object_frame = FrameIO::read(iss).value();
    _frame_inverse = ~object_frame.frame;
    _zoom = object_frame.zoom;
    assertx(_zoom > 0.f);
    const Image image(image_filename);
    _image.init(image.dims());
    convert(image, _image);
    _sampler.emplace(_image, SamplingOptions<2>{.filter = "cardinal3", .boundary = "reflect"});
  }

  [[nodiscard]] Vec3<float> sample(const Point& point) const {
    const Point p = point * _frame_inverse;
    if (p[0] <= 0.f) return Vec3<float>(0.f, 0.f, 0.f);  // The point is behind the viewpoint.
    const float x = p[1] / p[0] / _zoom * -0.5f + 0.5f;
    const float y = -p[2] / p[0] / _zoom * +0.5f + 0.5f;  // Negated because the image origin is at the upper left.
    const Vector4 color = general_clamp((*_sampler)(V(y, x)), Vector4(0.f), Vector4(1.f));
    return Vec3<float>(color[0], color[1], color[2]);
  }

 private:
  Frame _frame_inverse;
  float _zoom;
  Matrix<Vector4> _image;
  std::optional<Sampler<2, Vector4>> _sampler;  // The reconstruction of _image (after its digital filter).
};

ImageProjectionSampler::ImageProjectionSampler(const string& image_filename, const string& view_frame_string)
    : _impl(std::make_shared<Implementation>(image_filename, view_frame_string)) {}

Vec3<float> ImageProjectionSampler::operator()(const Point& point, const Vector& normal) const {
  dummy_use(normal);
  return _impl->sample(point);
}

}  // namespace hh
