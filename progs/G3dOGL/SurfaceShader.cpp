// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "progs/G3dOGL/SurfaceShader.h"

#include "Hw.h"
#include "libHh/Array.h"

namespace hh {

namespace {

// There is no vertex shader, so the fixed-function pipeline provides the texture coordinates (including any texgen).
// Great tutorial: "GLSL Tutorial von Lighthouse3D".
// https://web.archive.org/web/20170204132401/http://zach.in.tu-clausthal.de/teaching/cg_literatur/glsl_tutorial/
constexpr std::string_view k_fragment_shader = R"(#version 120  // Using GLSL version 1.20.
    uniform vec3 lightdirmodel;
    uniform vec3 eyedirmodel;
    uniform float ambient;
    uniform float lightsource;
    uniform int twolights;
    uniform bool has_color;

    uniform sampler2D color_map;
    uniform sampler2D normal_map;

    void main() {
      const float phong = 4.;
      vec4 color = vec4(gl_FrontMaterial.diffuse.rgb, 1.);
      if (has_color) color *= texture2D(color_map, gl_TexCoord[0].st);
      vec3 vnorm = normalize(texture2D(normal_map, gl_TexCoord[0].st).xyz * 2. - 1.);
      float ldot = dot(vnorm, lightdirmodel);
      vec3 diffuse = vec3(ambient + max(0., ldot) * lightsource);
      if (twolights > 0) {
        // The normals may face away from the viewer, e.g., if the surface is mapped onto a sphere or a square.  As
        // they turn away, blend to the shading of a second light, which comes from behind, at the upper left.
        diffuse += ambient * .6 * min(0., ldot);  // Show some relief in the shadows, too.
        vec3 side = normalize(lightdirmodel - dot(lightdirmodel, eyedirmodel) * eyedirmodel);
        vec3 reardir = normalize(cross(eyedirmodel, side) - eyedirmodel);
        vec3 rearcolor = twolights > 1 ? vec3(.6, .9, 1.5) : vec3(1.);  // Optionally bluish.
        float wrap = .5 + .5 * dot(vnorm, reardir);  // It has no abrupt boundary ("half-Lambert").
        vec3 rear = ambient * .4 + 1.5 * lightsource * (wrap * wrap) * rearcolor;
        diffuse = mix(diffuse, rear, smoothstep(0., .6, -dot(vnorm, eyedirmodel)));
      }
      vec3 vhalf = normalize(lightdirmodel + eyedirmodel);
      float vdot2 = max(0., dot(vnorm, vhalf));
      gl_FragColor.rgb = color.rgb * diffuse + gl_FrontMaterial.specular.rgb * pow(vdot2, phong) * lightsource;
      gl_FragColor.a = color.a;
    }
    )";

}  // namespace

bool SurfaceShader::is_supported() { return assertx(glGetString(GL_VERSION))[0] >= '2'; }

SurfaceShader::SurfaceShader() {
  USE_GL_EXT(glCreateShader, PFNGLCREATESHADERPROC);
  USE_GL_EXT(glShaderSource, PFNGLSHADERSOURCEPROC);
  USE_GL_EXT(glCompileShader, PFNGLCOMPILESHADERPROC);
  USE_GL_EXT(glGetShaderiv, PFNGLGETSHADERIVPROC);
  USE_GL_EXT(glGetShaderInfoLog, PFNGLGETSHADERINFOLOGPROC);
  USE_GL_EXT(glCreateProgram, PFNGLCREATEPROGRAMPROC);
  USE_GL_EXT(glAttachShader, PFNGLATTACHSHADERPROC);
  USE_GL_EXT(glLinkProgram, PFNGLLINKPROGRAMPROC);
  USE_GL_EXT(glGetProgramiv, PFNGLGETPROGRAMIVPROC);
  USE_GL_EXT(glGetProgramInfoLog, PFNGLGETPROGRAMINFOLOGPROC);
  const GLuint shader_id = assertx(glCreateShader(GL_FRAGMENT_SHADER));
  const GLint len = narrow_cast<GLint>(k_fragment_shader.size());
  const char* source = k_fragment_shader.data();
  glShaderSource(shader_id, 1, &source, &len);
  glCompileShader(shader_id);
  GLint success;
  glGetShaderiv(shader_id, GL_COMPILE_STATUS, &success);
  if (!success) {
    Array<char> str(10'000, '\0');
    glGetShaderInfoLog(shader_id, str.num(), nullptr, str.data());
    SHOW(str.data());
    assertnever("Error compiling the surface shader");
  }
  _program_id = assertx(glCreateProgram());
  glAttachShader(_program_id, shader_id);
  glLinkProgram(_program_id);
  glGetProgramiv(_program_id, GL_LINK_STATUS, &success);
  if (!success) {
    Array<char> str(10'000, '\0');
    glGetProgramInfoLog(_program_id, str.num(), nullptr, str.data());
    SHOW(str.data());
    assertnever("Error linking the surface shader");
  }
  assertx(!gl_report_errors());
}

void SurfaceShader::set_parameters(const Vector& lightdirmodel, const Vector& eyedirmodel, float ambient,
                                   float lightsource, bool has_color) {
  USE_GL_EXT(glUniform3fv, PFNGLUNIFORM3FVPROC);
  USE_GL_EXT(glUniform1f, PFNGLUNIFORM1FPROC);
  USE_GL_EXT(glUniform1i, PFNGLUNIFORM1IPROC);
  activate();
  glUniform3fv(get_loc("lightdirmodel"), 1, lightdirmodel.data());
  glUniform3fv(get_loc("eyedirmodel"), 1, eyedirmodel.data());
  glUniform1f(get_loc("ambient"), ambient);
  glUniform1f(get_loc("lightsource"), lightsource);
  static const int twolights = getenv_int("G3D_TWOLIGHTS");
  glUniform1i(get_loc("twolights"), twolights);
  glUniform1i(get_loc("has_color"), has_color);
  glUniform1i(get_loc("color_map"), 0);
  glUniform1i(get_loc("normal_map"), k_normal_map_unit);
  deactivate();
  assertx(!gl_report_errors());
}

void SurfaceShader::activate() const {
  USE_GL_EXT(glUseProgram, PFNGLUSEPROGRAMPROC);
  glUseProgram(_program_id);
  assertx(!gl_report_errors());
}

void SurfaceShader::deactivate() {
  USE_GL_EXT(glUseProgram, PFNGLUSEPROGRAMPROC);
  glUseProgram(0);  // See https://stackoverflow.com/questions/13546461/what-does-gluseprogram0-do
  assertx(!gl_report_errors());
}

int SurfaceShader::get_loc(const char* name) const {
  USE_GL_EXT(glGetUniformLocation, PFNGLGETUNIFORMLOCATIONPROC);
  const GLint loc = glGetUniformLocation(_program_id, name);
  assertx(loc >= 0);
  return loc;
}

}  // namespace hh
