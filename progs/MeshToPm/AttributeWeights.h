// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_ATTRIBUTEWEIGHTS_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_ATTRIBUTEWEIGHTS_H_

#include "libHh/Hh.h"

namespace hh {

// The weights of the vertex normals, colors, and face normals in the simplification metric (of MeshToPm and
// MeshSimplify) are adaptive.  Each is the product of a factor given by an option (-norfac, -colfac, or -facenorfac),
// one of the constants below, and h / D, where h = sqrt(original area / current number of faces) is a typical edge
// length of the current mesh and D is the largest side of the bounding box.  A distance error decreases faster than a
// normal or color error as a mesh is refined (as h^2 versus h), so a weight that is a fixed fraction of D lets the
// attributes dominate on fine meshes, whereas the adaptive weights keep the trade-off similar at all resolutions.  The
// constants for normals and colors were chosen (in December 2026) by sweeps over test models, measuring the distance,
// normal, and color errors with MeshDistance, and by visual comparison.
constexpr float k_norfac_unit = .5f;
constexpr float k_colfac_unit = 2.5f;
// Not validated: chosen so that a factor of 1 equals the earlier recommendation of .005 (a fraction of D) at the
// typical h / D = .012.
constexpr float k_facenorfac_unit = .4f;

// Returns the weight of an attribute as a fraction of D: `absolute` if it is nonnegative (the obsolete fixed weight),
// else factor * unit * h / D.
[[nodiscard]] inline float attribute_weight(float factor, float absolute, float unit, double area, int num_faces,
                                            float diam) {
  if (absolute >= 0.f) return absolute;
  return factor * unit * float(sqrt(area / max(num_faces, 1))) / diam;
}

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_ATTRIBUTEWEIGHTS_H_
