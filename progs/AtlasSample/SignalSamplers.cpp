// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasSample/SignalSamplers.h"

#include <optional>

#include "libHh/Bbox.h"
#include "libHh/Facedistance.h"
#include "libHh/FrameIO.h"
#include "libHh/GridOp.h"
#include "libHh/Image.h"
#include "libHh/Matrix.h"
#include "libHh/MeshSearch.h"
#include "libHh/Resample.h"
#include "libHh/Vector4.h"

namespace hh {

// *** NormalShootingSampler.

class NormalShootingSampler::Implementation {
 public:
  Implementation(GMesh mesh, const string& signal_name, float max_distance_fraction)
      : _mesh(std::move(mesh)), _mesh_search(_mesh, {}) {
    if (!_mesh.num_faces()) assertnever("The detailed mesh has no faces");
    if (!contains(V<std::string_view>("normal", "rgb", "uv"), signal_name))
      assertnever("Signal '" + signal_name + "' of the detailed mesh is not normal, rgb, or uv");
    const Bbox<float, 3> bbox{_mesh.vertices() | views::transform([&](Vertex v) { return _mesh.point(v); })};
    _max_distance = max_distance_fraction * mag(bbox[1] - bbox[0]);
    int max_face_id = 0;
    for (Face f : _mesh.faces()) max_face_id = max(max_face_id, _mesh.face_id(f));
    _corner_signals.init(max_face_id + 1);
    for (Face f : _mesh.faces()) {
      const Vec3<Vertex> vertices = _mesh.triangle_vertices(f);
      Vec3<Vec3<float>>& corner_signals = _corner_signals[_mesh.face_id(f)];
      for_int(j, 3) {
        const Corner c = _mesh.corner(vertices[j], f);
        bool present;
        if (signal_name == "uv") {
          Uv uv;
          present = _mesh.parse_corner_key_vec(c, "uv", uv);
          if (present) corner_signals[j] = Vec3<float>(uv[0], uv[1], 0.f);
        } else {
          present = _mesh.parse_corner_key_vec(c, signal_name.c_str(), corner_signals[j]);
        }
        if (!present) assertnever("Detailed mesh lacks '" + signal_name + "' attribute");
      }
    }
  }

  [[nodiscard]] Vec3<float> sample(const Point& point, const Vector& normal) const {
    Face best_f = nullptr;
    Point best_point;
    float best_distance = _max_distance;
    for (const float sign : {1.f, -1.f}) {
      // After a hit in the first direction, the second direction only needs to look for a closer one.
      const Point p2 = point + normal * (sign * best_distance / max(mag(normal), 1e-20f));
      if (const auto [f, pint] = _mesh_search.first_along_segment(point, p2); f) {
        if (const float distance = dist(pint, point); !best_f || distance < best_distance)
          best_f = f, best_point = pint, best_distance = distance;
      }
    }
    if (!best_f) {  // Fall back to the closest point on the detailed mesh.
      const auto [f, unused_bary, clp, unused_d2] = _mesh_search.search(point, nullptr);
      best_f = f, best_point = clp;
    }
    const Bary bary = project_point_triangle(best_point, _mesh.triangle_points(best_f)).bary;
    const Vec3<Vec3<float>>& corner_signals = _corner_signals[_mesh.face_id(best_f)];
    return corner_signals[0] * bary[0] + corner_signals[1] * bary[1] + corner_signals[2] * bary[2];
  }

 private:
  GMesh _mesh;
  MeshSearch _mesh_search;  // (It refers to _mesh, so it is declared after it.)
  float _max_distance;
  Array<Vec3<Vec3<float>>> _corner_signals;  // Indexed by face_id.
};

NormalShootingSampler::NormalShootingSampler(GMesh detailed_mesh, const string& signal_name,
                                             float max_distance_fraction)
    : _impl(std::make_shared<Implementation>(std::move(detailed_mesh), signal_name, max_distance_fraction)) {}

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
