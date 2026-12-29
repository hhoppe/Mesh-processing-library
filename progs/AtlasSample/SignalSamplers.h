// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASSAMPLE_SIGNALSAMPLERS_H_
#define MESH_PROCESSING_ATLASSAMPLE_SIGNALSAMPLERS_H_

#include <functional>  // std::function
#include <memory>      // std::shared_ptr

#include "libHh/GMesh.h"

namespace hh {

// A signal defined on the surface, evaluated at a surface point with a given unit normal.
using SignalSampler = std::function<Vec3<float>(const Point& point, const Vector& normal)>;

// A signal defined by a per-corner attribute ("normal", "rgb", or "uv", whose third component is zero) of a separate
// (typically more detailed) mesh, which is transferred onto the surface by normal shooting: the signal at a surface point is the attribute interpolated at
// the nearest intersection of the normal line with the detailed mesh, within a maximum distance; if there is no such
// intersection, it is the attribute at the closest point of the detailed mesh.
class NormalShootingSampler {
 public:
  // The maximum shooting distance is `max_distance_fraction` times the bounding-box diagonal of the detailed mesh,
  // which the sampler takes over.
  NormalShootingSampler(GMesh detailed_mesh, const string& signal_name, float max_distance_fraction = .05f);
  [[nodiscard]] Vec3<float> operator()(const Point& point, const Vector& normal) const;

 private:
  class Implementation;
  std::shared_ptr<Implementation> _impl;  // (Shared, so that the sampler can be copied into a std::function.)
};

// A signal defined by projecting an image onto the surface from a viewpoint, as in "Filtermesh -projectimage":
// `view_frame_string` is a frame line "F 0 ... zoom" as stored in an .s3d file, and the image is assumed square.
class ImageProjectionSampler {
 public:
  ImageProjectionSampler(const string& image_filename, const string& view_frame_string);
  [[nodiscard]] Vec3<float> operator()(const Point& point, const Vector& normal) const;

 private:
  class Implementation;
  std::shared_ptr<Implementation> _impl;
};

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASSAMPLE_SIGNALSAMPLERS_H_
