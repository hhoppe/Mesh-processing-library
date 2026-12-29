// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasParam/AtlasVisualizer.h"

#include <csignal>  // std::signal()

#include "libHh/StringOp.h"

namespace hh {

AtlasVisualizer::AtlasVisualizer(int num_charts, const string& filename)
    : _to_pipe(filename == ""), _num_charts(num_charts), _chart_offsets(num_charts, Vec2<float>(0.f, 0.f)) {
  my_setenv("G3D_TWOLIGHTS", "1");  // Exported environment variable; enables two-sided lighting in G3dOGL.
  _wfile = new WFile(_to_pipe ? "| G3dOGL -geom 1000x1000 -terse -st none -key De" : filename);
#if defined(SIGPIPE)
  // Make writes to a closed pipe fail (setting the stream state) instead of killing the process.
  std::signal(SIGPIPE, SIG_IGN);
#endif
}

AtlasVisualizer::~AtlasVisualizer() {
  // Closing a pipe would wait for the viewer process to exit, but a file is closed normally.
  if (!_to_pipe) delete _wfile;
}

std::ostream* AtlasVisualizer::stream() { return _wfile ? &(*_wfile)() : nullptr; }

void AtlasVisualizer::clear() {
  std::ostream* os = stream();
  if (!os) return;
  for_int(f, _face_exists.num()) if (_face_exists[f]) * os << "DFace " << f + 1 << "\n";
  for_int(cv, _vertex_exists.num()) if (_vertex_exists[cv]) * os << "DVertex " << cv + 1 << "\n";
  _vertex_exists.init(0), _vertex_chart.init(0), _vertex_uv.init(0);
  _face_exists.init(0), _face_cvs.init(0);
  check_stream();
}

void AtlasVisualizer::write_vertex(std::ostream& os, const char* command, int cv) const {
  const Vec2<float> position = _vertex_uv[cv] + _chart_offsets[_vertex_chart[cv]];
  os << sform("%s %d  %g %g 0\n", command, cv + 1, position[0], position[1]);
}

void AtlasVisualizer::set_vertex(int cv, int chart, const Uv& uv) {
  std::ostream* os = stream();
  if (!os) return;
  assertx(cv >= 0 && chart >= 0 && chart < _num_charts);
  while (cv >= _vertex_exists.num()) _vertex_exists.push(false), _vertex_chart.push(-1), _vertex_uv.push(Uv(0.f, 0.f));
  if (_vertex_exists[cv]) {
    assertx(_vertex_chart[cv] == chart);
    if (_vertex_uv[cv] == uv) return;
    _vertex_uv[cv] = uv;
    write_vertex(*os, "MVertex", cv);
  } else {
    _vertex_exists[cv] = true;
    _vertex_chart[cv] = chart;
    _vertex_uv[cv] = uv;
    write_vertex(*os, "Vertex", cv);
  }
}

void AtlasVisualizer::set_faces(CArrayView<int> faces, CArrayView<Vec3<int>> faces_cvs) {
  std::ostream* os = stream();
  if (!os) return;
  assertx(faces.num() == faces_cvs.num());
  // First remove all the faces whose vertices change, so that no intermediate state is a nonmanifold mesh.
  Array<int> new_faces;
  for_int(i, faces.num()) {
    const int f = faces[i];
    assertx(f >= 0);
    for (const int cv : faces_cvs[i]) assertx(cv < _vertex_exists.num() && _vertex_exists[cv]);
    while (f >= _face_exists.num()) _face_exists.push(false), _face_cvs.push(V(-1, -1, -1));
    if (_face_exists[f]) {
      if (_face_cvs[f] == faces_cvs[i]) continue;
      *os << "DFace " << f + 1 << "\n";
    }
    new_faces.push(i);
  }
  for (const int i : new_faces) {
    const int f = faces[i];
    const Vec3<int>& cvs = faces_cvs[i];
    _face_exists[f] = true;
    _face_cvs[f] = cvs;
    // Color the face by its chart, as in "Filtermesh -colormatid".
    const uint32_t hash = uint32_t(_vertex_chart[cvs[0]] + 1) * 2654435761u;  // Knuth's multiplicative hash.
    const Vec3<float> bytes(float(hash & 255u), float((hash >> 8) & 255u), float((hash >> 16) & 255u));
    const Vec3<float> rgb = bytes * (.7f / 255.f) + .3f;
    *os << sform("Face %d  %d %d %d {rgb=(%.3f %.3f %.3f)}\n",  //
                 f + 1, cvs[0] + 1, cvs[1] + 1, cvs[2] + 1, rgb[0], rgb[1], rgb[2]);
  }
}

// If the charts have not yet been laid out, lay them out and return true.  Each chart has a cell that exceeds its
// current bounding box by a margin (so that the chart can still change), and the cells are placed in rows, in chart
// order.  The layout is kept until reset_layout() (including across clear()), so that the view remains stable.
bool AtlasVisualizer::layout_charts() {
  if (_chart_cells.num()) return false;
  Array<Bbox<float, 2>> bboxes(_num_charts);  // Chart extents in their domain coordinates.
  for_int(cv, _vertex_exists.num()) {
    if (_vertex_exists[cv]) bboxes[_vertex_chart[cv]].union_with(_vertex_uv[cv]);
  }
  const auto is_empty = [](const Bbox<float, 2>& bbox) { return bbox[0, 0] > bbox[1, 0]; };
  double sum_area = 0.;
  float max_side = 0.f;
  for (const auto& bbox : bboxes) {
    if (is_empty(bbox)) continue;
    sum_area += square(double(bbox.max_side()));
    max_side = max(max_side, bbox.max_side());
  }
  if (!(max_side > 0.f)) return false;
  const float margin = .2f;  // Fraction of the chart size on each side.
  const float spacing = .03f * float(sqrt(sum_area));
  const float row_width = 1.5f * float(sqrt(sum_area));
  _chart_cells.init(_num_charts);
  Vec2<float> position(0.f, 0.f);  // Upper left corner of the next cell.
  float row_height = 0.f;
  for_int(chart, _num_charts) {
    const Bbox<float, 2>& bbox = bboxes[chart];
    if (is_empty(bbox)) continue;
    const Vec2<float> size = (bbox[1] - bbox[0]) + bbox.max_side() * 2.f * margin;
    if (position[0] > 0.f && position[0] + size[0] > row_width) {
      position = V(0.f, position[1] - row_height - spacing);
      row_height = 0.f;
    }
    _chart_cells[chart] = Bbox<float, 2>(V(position[0], position[1] - size[1]), V(position[0] + size[0], position[1]));
    _chart_offsets[chart] = (_chart_cells[chart][0] + _chart_cells[chart][1]) / 2.f - (bbox[0] + bbox[1]) / 2.f;
    position[0] += size[0] + spacing;
    row_height = max(row_height, size[1]);
  }
  return true;
}

void AtlasVisualizer::reset_layout() { _chart_cells.init(0); }

void AtlasVisualizer::end_frame() {
  std::ostream* os = stream();
  if (!os) return;
  if (layout_charts()) {
    for_int(cv, _vertex_exists.num()) {
      if (_vertex_exists[cv]) write_vertex(*os, "MVertex", cv);
    }
    // View the cells from above (looking along -z, with x to the right and y up), framing all of them.
    Bbox<float, 2> extent;
    for (const auto& cell : _chart_cells) {
      if (cell[0, 0] <= cell[1, 0]) extent.union_with(cell);
    }
    const Vec2<float> center = (extent[0] + extent[1]) / 2.f;
    const float half_extent = extent.max_side() / 2.f;
    const float distance = 10.f * half_extent;
    const float zoom = 1.05f * half_extent / distance;
    *os << sform("F 0  0 0 -1  -1 0 0  0 1 0  %g %g %g  %g\n", center[0], center[1], distance, zoom);
  }
  *os << "f 0 0 0\n" << std::flush;
  check_stream();
}

void AtlasVisualizer::finish(bool wait) {
  if (!stream()) return;
  end_frame();
  if (wait) delete std::exchange(_wfile, nullptr);  // Closing the pipe waits for the viewer process to exit.
}

void AtlasVisualizer::check_stream() {
  if (_wfile && !(*_wfile)()) {
    showf("Failed pipe write to visualizer; its window is likely closed.  Continuing non-interactively.\n");
    delete std::exchange(_wfile, nullptr);
  }
}

}  // namespace hh
