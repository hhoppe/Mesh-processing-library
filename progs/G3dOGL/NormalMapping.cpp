// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "progs/G3dOGL/NormalMapping.h"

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
      if (twolights > 0 && dot(vnorm, lightdirmodel) < 0.) vnorm = -vnorm;
      float vdot1 = max(0., dot(vnorm, lightdirmodel) * lightsource);
      vec3 vhalf = normalize(lightdirmodel + eyedirmodel);
      float vdot2 = max(0., dot(vnorm, vhalf));
      gl_FragColor.rgb = (color.rgb * (ambient + vdot1) +
                          gl_FrontMaterial.specular.rgb * pow(vdot2, phong) * lightsource);
      gl_FragColor.a = color.a;
    }
    )";

}  // namespace

bool NormalMapping::is_supported() { return assertx(glGetString(GL_VERSION))[0] >= '2'; }

NormalMapping::NormalMapping() {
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
    assertnever("Error compiling the normal-mapping shader");
  }
  _program_id = assertx(glCreateProgram());
  glAttachShader(_program_id, shader_id);
  glLinkProgram(_program_id);
  glGetProgramiv(_program_id, GL_LINK_STATUS, &success);
  if (!success) {
    Array<char> str(10'000, '\0');
    glGetProgramInfoLog(_program_id, str.num(), nullptr, str.data());
    SHOW(str.data());
    assertnever("Error linking the normal-mapping shader");
  }
  assertx(!gl_report_errors());
}

void NormalMapping::set_parameters(const Vector& lightdirmodel, const Vector& eyedirmodel, float ambient,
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

void NormalMapping::activate() const {
  USE_GL_EXT(glUseProgram, PFNGLUSEPROGRAMPROC);
  glUseProgram(_program_id);
  assertx(!gl_report_errors());
}

void NormalMapping::deactivate() {
  USE_GL_EXT(glUseProgram, PFNGLUSEPROGRAMPROC);
  glUseProgram(0);  // See https://stackoverflow.com/questions/13546461/what-does-gluseprogram0-do
  assertx(!gl_report_errors());
}

int NormalMapping::get_loc(const char* name) const {
  USE_GL_EXT(glGetUniformLocation, PFNGLGETUNIFORMLOCATIONPROC);
  const GLint loc = glGetUniformLocation(_program_id, name);
  assertx(loc >= 0);
  return loc;
}

}  // namespace hh
