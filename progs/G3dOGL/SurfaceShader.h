// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_G3DOGL_SURFACESHADER_H_
#define MESH_PROCESSING_G3DOGL_SURFACESHADER_H_

#include "libHh/Geometry.h"

namespace hh {

// A GLSL program that shades a surface using the object-space normals stored in a texture map, and optionally the
// colors stored in another one.
class SurfaceShader {
 public:
  // The color texture map is on unit 0.
  static constexpr int k_normal_map_unit = 1;
  [[nodiscard]] static bool is_supported();  // Requires a current OpenGL context, as do all the other functions.
  SurfaceShader();
  // This does not activate the program.  It must not be recorded in a display list, which would freeze the values.
  void set_parameters(const Vector& lightdirmodel, const Vector& eyedirmodel, float ambient, float lightsource,
                      bool has_color);
  void activate() const;
  static void deactivate();  // Go back to the fixed-function pipeline.

 private:
  unsigned _program_id;
  [[nodiscard]] int get_loc(const char* name) const;
};

}  // namespace hh

#endif  // MESH_PROCESSING_G3DOGL_SURFACESHADER_H_
