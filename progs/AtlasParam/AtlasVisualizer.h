// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASPARAM_ATLASVISUALIZER_H_
#define MESH_PROCESSING_ATLASPARAM_ATLASVISUALIZER_H_

#include "libHh/Array.h"
#include "libHh/Bbox.h"
#include "libHh/FileIO.h"
#include "libHh/Geometry.h"

namespace hh {

// Show the progress of a texture atlas parameterization in a G3dOGL viewer, by streaming to it a mesh whose
// vertices are the chart vertices at their domain (uv) positions.  The charts, each in its own domain coordinate
// frame, are laid out side by side in rows (at the first frame and on request), and their faces are colored by
// chart (as in "Filtermesh -colormatid").  The viewer is updated incrementally: only the vertices whose positions
// change and the faces whose vertices change are sent, and each call to end_frame() lets the viewer render the
// current state.
class AtlasVisualizer : noncopyable {
 public:
  // Opens a pipe to a new G3dOGL process, or else writes the stream to the file `filename` (e.g., for testing).
  explicit AtlasVisualizer(int num_charts, const string& filename = "");
  ~AtlasVisualizer();  // Leaves the viewer running, unless finish(true) was called.

  // Removes all vertices and faces.
  void clear();

  // Creates chart vertex cv (a nonnegative index) in chart `chart`, or moves it.
  void set_vertex(int cv, int chart, const Uv& uv);

  // Creates each face faces[i] (a nonnegative index) with chart vertices faces_cvs[i] (which must exist), or
  // updates its vertices.
  void set_faces(CArrayView<int> faces, CArrayView<Vec3<int>> faces_cvs);

  // Lays out the charts again at the next frame (e.g., after their scales change).
  void reset_layout();

  // Lets the viewer show the current state.
  void end_frame();

  // Shows the final state; if `wait`, waits for the user to close the viewer window.
  void finish(bool wait);

 private:
  bool _to_pipe;
  WFile* _wfile{nullptr};  // (For a pipe, never deleted unless finish(true) or the viewer window is closed.)
  int _num_charts;
  Array<bool> _vertex_exists;
  Array<int> _vertex_chart;
  Array<Uv> _vertex_uv;
  Array<bool> _face_exists;
  Array<Vec3<int>> _face_cvs;
  // The layout of the charts: chart c is translated by _chart_offsets[c] into its cell _chart_cells[c].
  Array<Bbox<float, 2>> _chart_cells;
  Array<Vec2<float>> _chart_offsets;

  [[nodiscard]] std::ostream* stream();
  void write_vertex(std::ostream& os, const char* command, int cv) const;
  bool layout_charts();
  void check_stream();
};

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASPARAM_ATLASVISUALIZER_H_
