// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/Args.h"
#include "libHh/Buffer.h"
#include "libHh/BufferedA3dStream.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/MeshOp.h"
#include "libHh/PMesh.h"
#include "libHh/Ply.h"
#include "libHh/Polygon.h"
#include "libHh/StringOp.h"
#include "progs/G3dOGL/G3d.h"
using namespace hh;

namespace g3d {

namespace {

int robn;  // Current a3d object to read.
string filename = "-";
float wait_command;
bool read_end_frame;     // Whether the last read_buffer() ended at an end-of-frame.
double next_input_time;  // With input_fps, the time at which to read the next input frame.

void add_extra(int n) {
  if (!n) return;
  const int oobn = robn - 1;
  assertx(oobn >= g_obs.first);
  if (!terse) showf(" (+%d)\n", n);
  for_int(i, n) {
    assertx(g_obs.legal(robn));
    g_obs.copy(oobn, robn);
    g_obs.last = max(g_obs.last, robn);
    HB::make_segment_link(oobn, robn);
    robn++;
  }
}

bool opened = false;
int total_gons = 0, total_lines = 0, total_points = 0;
int total_vertices = 0, total_faces = 0;
int ply_faces = 0, ply_points = 0;
int pm_base_nfaces = 0, pm_full_nfaces = 0;

void open_if_closed() {
  if (opened) return;
  assertx(g_obs.legal(robn));
  opened = true;
  total_gons = total_lines = total_points = 0;
  total_vertices = total_faces = 0;
  ply_faces = ply_points = 0;
  pm_base_nfaces = pm_full_nfaces = 0;
  g_obs.last = max(g_obs.last, robn);
  g_obs[robn].update();
  HB::open_segment(robn);
}

int decode_obn(const A3dElem& el) {
  int obn = robn;
  switch (int(el.f()[0])) {
    case 0: obn = int(el.f()[1] + .5f); break;
    case 1: obn += int(el.f()[1] + .5f); break;
    case 2: obn = int(g_obs.last - el.f()[1] + .5f); break;
    default:
      obn = 1;
      if (Warning("bad object number code")) SHOW(int(el.f()[0]));
  }
  assertx(g_obs.legal(obn));
  return obn;
}

A3dElem::EType read_a3delem(RA3dStream& ia3d) {
  A3dElem el;
  ia3d.read(el);
  const A3dElem::EType elt = el.type();
  if (elt == A3dElem::EType::polygon || elt == A3dElem::EType::polyline || elt == A3dElem::EType::point) {
    open_if_closed();
    switch (elt) {
      case A3dElem::EType::polygon: total_gons++; break;
      case A3dElem::EType::polyline: total_lines++; break;
      case A3dElem::EType::point: total_points++; break;
      default: assertnever(string("unknown type '") + narrow_cast<char>(elt) + "'");
    }
    for_int(i, el.num()) g_obs[robn].enter_point(el[i].p);
    HB::segment_add_object(el);
    return elt;
  }
  if (elt != A3dElem::EType::endframe && elt != A3dElem::EType::endobject && elt != A3dElem::EType::editobject &&
      elt != A3dElem::EType::endfile)
    return elt;
  CloseIfOpen();
  if (elt == A3dElem::EType::editobject) {
    assertx(!el.f()[2]);
    const int obn = decode_obn(el);
    g_obs[obn].clear();
    HB::clear_segment(obn);
  } else if (elt == A3dElem::EType::endobject) {
    robn = decode_obn(el);
  }
  return elt;
}

void read_mesh_line(char* sline) {
  open_if_closed();
  GMesh& mesh = *g_obs[robn].get_mesh();
  mesh.read_line(sline);
  switch (sline[0]) {
    case 'V':
      if (const char* s = after_prefix(sline, "Vertex ")) {
        const int vi = int_from_chars(s);
        total_vertices++;
        Vertex v = mesh.id_vertex(vi);
        g_obs[robn].enter_point(mesh.point(v));
        if (GMesh::string_has_key(mesh.get_string(v), "Opos")) {
          if (!lod_mode && 0) Warning("Entering lod_mode");
          lod_mode = true;
          Point po;
          assertx(parse_key_vec(mesh.get_string(v), "Opos", po));
          g_obs[robn].enter_point(po);
        }
      }
      break;
    case 'F':
      if (const char* s = after_prefix(sline, "Face ")) {
        dummy_use(s);
        total_faces++;
      }
      break;
    default: break;
  }
  mesh.gflags().flag(mflag_ok) = false;
}

// Whether the buffer starts with a complete line equal to s.
bool buffer_has_line(const RBuffer& buf, std::string_view s) {
  const int n = narrow_cast<int>(s.size());
  if (buf.num() <= n) return false;
  for_int(i, n) if (buf[i] != s[i]) return false;
  return buf[n] == '\n' || (buf[n] == '\r' && buf.num() > n + 1 && buf[n + 1] == '\n');
}

// Enter the bounding box of a progressive mesh into the current object, and report its size.
void enter_pmesh_info(const PMeshInfo& info, int base_nfaces) {
  pm_base_nfaces = base_nfaces;
  pm_full_nfaces = info._full_nfaces;
  const Bbox<float, 3>& bbox = info._full_bbox;
  for_int(i, 2) for_int(j, 2) for_int(k, 2) g_obs[robn].enter_point(Point(bbox[i, 0], bbox[j, 1], bbox[k, 2]));
  if (!terse)
    showf("G3d: (%d) File:%s  PM v=%d f=%d\n", robn, filename.c_str(), info._full_nvertices, info._full_nfaces);
}

// Read a progressive mesh (through its trailer "End of PM") into the current object.
void read_pmesh(RBuffer& buf) {
  open_if_closed();
  auto pmesh = make_unique<PMesh>();
  {
    RBufferStreambuf streambuf(buf);
    std::istream is(&streambuf);
    pmesh->read(is);
  }
  enter_pmesh_info(pmesh->_info, pmesh->_base_mesh._faces.num());
  HB::segment_add_pmesh(std::move(pmesh));
}

// Read a progressive mesh file into the current object, lazily: its vsplits are read as its level of detail
// increases.
void read_pmesh_file_lazily() {
  g_obs[robn].clear();
  HB::clear_segment(robn);
  open_if_closed();
  const auto [info, base_nfaces] = HB::segment_add_pmesh_file(make_unique<RFile>(filename));
  enter_pmesh_info(info, base_nfaces);
  CloseIfOpen();
}

// Read a PLY mesh (through its last element) into the current object.
void read_ply_mesh(RBuffer& buf) {
  open_if_closed();
  auto ply_mesh = make_unique<PlyMesh>();
  {
    RBufferStreambuf streambuf(buf);
    std::istream is(&streambuf);
    *ply_mesh = read_ply(is);
  }
  if (ply_mesh->points.empty()) Warning("ply: no vertices");  // (Without faces, it is shown as a point set.)
  assertx(!(ply_mesh->uvs.num() && ply_mesh->corner_uvs.num()));
  for (const Point& p : ply_mesh->points) g_obs[robn].enter_point(p);
  ply_faces = ply_mesh->num_faces();
  ply_points = ply_mesh->points.num();
  if (!terse)
    showf("G3d: (%d) File:%s  ply v=%d f=%d\n", robn, filename.c_str(), ply_mesh->points.num(), ply_mesh->num_faces());
  HB::segment_add_ply(std::move(ply_mesh));
}

bool try_g3d_command(const string& pstr) {
  string str = pstr;
  if (0) {
  } else if (remove_at_start(str, "keys ")) {
    KeysPressed(str);
    return true;
  } else if (remove_at_start(str, "wait ")) {
    wait_command = Args::parse_float(str);
    return true;
  } else if (remove_at_start(str, "lod ")) {
    float f = Args::parse_float(str);
    HB::escape(1, &f);
    return true;
  } else if (remove_at_start(str, "lod_log ")) {
    float f = Args::parse_float(str);
    HB::escape(3, &f);
    return true;
  } else if (remove_at_start(str, "screen_thresh ")) {
    float f = Args::parse_float(str);
    HB::escape(2, &f);
    return true;
  }
  return false;
}

enum class ETryInput { nothing, success, success_frame, eof };

ETryInput try_input(RBuffer& buf, RBufferedA3dStream& ra3d, string& str) {
  if (buf.empty()) return ETryInput::nothing;
  if (buf[0] == '\x0d') {  // DOS eol.
    if (buf.num() >= 2 && buf[1] == '\x0a') {
      buf.extract(2);
      return ETryInput::success;
    }
    return ETryInput::nothing;
  }
  if (buf[0] == '\n') {
    buf.extract(1);
    return ETryInput::success;
  }
  // Try A3d.
  switch (ra3d.recognize()) {
    case RBufferedA3dStream::ERecognize::parse_error: assertnever("");
    case RBufferedA3dStream::ERecognize::partial: return ETryInput::nothing;  // Partial a3d.
    case RBufferedA3dStream::ERecognize::yes: {
      const A3dElem::EType rr = read_a3delem(ra3d);
      if (rr == A3dElem::EType::endfile) return ETryInput::eof;
      if (rr == A3dElem::EType::endframe) return ETryInput::success_frame;
      return ETryInput::success;
    }
    case RBufferedA3dStream::ERecognize::no:
      // Fall-out.
      break;
    default: assertnever("");
  }
  // Try Frame.
  switch (FrameIO::recognize(buf)) {
    case FrameIO::ERecognize::parse_error: assertnever("");
    case FrameIO::ERecognize::partial: return ETryInput::nothing;  // Partial frame.
    case FrameIO::ERecognize::yes: {
      const auto object_frame = assertw(FrameIO::read(buf));
      if (!object_frame) return ETryInput::success;
      UpdateFrame(*object_frame);
      num_input_frames++;
      waitframe = false;
      return ETryInput::success;
    }
    case FrameIO::ERecognize::no:
      // Fall-out.
      break;
    default: assertnever("");
  }
  // Try a progressive mesh or a PLY mesh.
  if (buffer_has_line(buf, "PM")) {
    read_pmesh(buf);
    return ETryInput::success;
  }
  if (buffer_has_line(buf, "ply")) {
    read_ply_mesh(buf);
    return ETryInput::success;
  }
  if (!buf.extract_line(str)) return ETryInput::nothing;  // Partial something.
  // 2012-12-11: now trailing '\n' has been removed; all still OK?
  {  // Try Mesh.
    if (GMesh::recognize_line(str)) {
      char* s = const_cast<char*>(str.c_str());
      read_mesh_line(s);
      return ETryInput::success;
    }
  }
  if (try_g3d_command(str)) return ETryInput::success;
  if (Warning("Parse error")) showf("G3d: cannot parse '%s'\n", str.c_str());
  return ETryInput::success;
}

// Returns true at eof.
bool read_buffer(RBuffer& buf, RBufferedA3dStream& ra3d, bool during_init) {
  string str;
  for (;;) {
    if (buf.eof()) return true;
    if (buf.err()) assertnever("RBuffer error");
    {
      auto ret = try_input(buf, ra3d, str);
      if (ret != ETryInput::nothing && asynchronousinput) {
        HB::redraw_later();
        cur_needs_redraw = true;
      }
      if (ret == ETryInput::eof) return true;
      if (ret == ETryInput::success_frame || wait_command) {  // End of frame.
        read_end_frame = ret == ETryInput::success_frame;
        HB::redraw_later();
        cur_needs_redraw = true;
        break;
      }
      if (ret == ETryInput::success) continue;  // Read something.
    }
    // Nothing recognizable in buffer, so try filling it.
    {
      auto ret = buf.refill();
      if (ret == RBuffer::ERefill::no) {  // No more data to fill.
        if ((!asynchronousinput && (during_init || synchronousinput)) || (during_init && waitframe)) {
          buf.wait_for_input();
          continue;
        }
        break;
      }
    }
    // Got data, try again for more.
  }
  return false;
}

void read_file(int fd, bool during_init) {
  g_obs[robn].clear();
  HB::clear_segment(robn);
  RBuffer fbuf(fd);
  RBufferedA3dStream fa3d(fbuf);
  assertw(read_buffer(fbuf, fa3d, during_init));  // Should get eof.
  CloseIfOpen();
}

// The count n, abbreviated if it is large (e.g., "950", "1.0k", "69k", "1.2M", "25M", or "1.1G").
string count_string(int n) {
  const double v = n;
  if (n > 950'000'000) return sform("%.1fG", v / 1e9);
  if (n > 19'500'000) return sform("%.0fM", v / 1e6);
  if (n > 950'000) return sform("%.1fM", v / 1e6);
  if (n > 19'500) return sform("%.0fk", v / 1e3);
  if (n > 950) return sform("%.1fk", v / 1e3);
  return sform("%d", n);
}

// Describe the contents of the segment just read, e.g. "1.2M faces" or "[500, 69k] faces".
string segment_summary() {
  Array<string> parts;
  const auto add = [&](int n, const char* singular, const char* plural) {
    if (n) parts.push(count_string(n) + " " + (n == 1 ? singular : plural));
  };
  if (pm_full_nfaces) parts.push("[" + count_string(pm_base_nfaces) + ", " + count_string(pm_full_nfaces) + "] faces");
  int nfaces = ply_faces, nvertices = 0;
  if (total_vertices + total_faces) {
    const GMesh& mesh = *g_obs[robn].get_mesh();
    nfaces += mesh.num_faces();
    if (!mesh.num_faces()) nvertices = mesh.num_vertices();
  }
  add(nfaces, "face", "faces");
  add(nvertices, "vertex", "vertices");
  add(total_gons, "polygon", "polygons");
  add(total_lines, "line", "lines");
  add(total_points + (ply_faces ? 0 : ply_points), "point", "points");
  string s;
  for (const string& part : parts) s += (s == "" ? "" : ", ") + part;
  return s;
}

}  // namespace

void CloseIfOpen() {
  if (!opened) return;
  opened = false;
  HB::close_segment();
  g_obs[robn].update_stats();
  g_obs[robn].set_summary(segment_summary());
  UpdateWindowTitle();
  if (!terse) {
    const string s = sform("G3d: (%d) File:%s", robn, filename.c_str());
    if (total_gons + total_lines + total_points)
      showf("%s  %dgons %dlines %dpts\n", s.c_str(), total_gons, total_lines, total_points);
    if (total_vertices + total_faces) {
      const GMesh& mesh = *g_obs[robn].get_mesh();
      if (total_vertices == mesh.num_vertices()) {
        if (mesh.num_vertices() <= 50'000) {  // For speed, only compute on smaller meshes.
          showf("%s  %s\n", s.c_str(), mesh_genus_string(mesh).c_str());
        } else {
          showf("%s  v=%d f=%d\n", s.c_str(), mesh.num_vertices(), mesh.num_faces());
        }
      } else {
        showf("%s  %dv %df\n", s.c_str(), total_vertices, total_faces);
      }
    }
  }
}

void ReadFiles(bool during_init) {
  robn = g_obs.first;
  if (ob1_updated && robn == 1) robn++;
  for_int(i, g_aargs1.num()) {
    filename = g_aargs1[i];
    if (filename[0] == '+') {
      add_extra(to_int(filename.substr(1)));
      continue;
    }
    if (filename.ends_with(".pm") || filename.ends_with(".pm.gz")) {
      read_pmesh_file_lazily();
    } else {
      RFile fi(filename);
      read_file(HH_POSIX(fileno)(fi.cfile()), during_init);
    }
    g_obs[robn].set_filename(filename);
    if (anglethresh >= 0.f) RecomputeSharpEdges(*g_obs[robn].get_mesh());
    robn++;
  }
  filename = "-";
  UpdateWindowTitle();
}

void ReadInput(bool during_init) {
  static RBuffer buf(0);
  static RBufferedA3dStream ra3d(buf);
  assertx(input);
  tried_input = true;
  if (wait_command > 0.f) {
    wait_command = max(0.f, wait_command - fchange);
    HB::redraw_later();
    cur_needs_redraw = true;
    return;
  }
  // With input_fps, hold back the next input frame until its scheduled time, while still redrawing (so that, e.g.,
  //  selective refinement and its geomorphs advance at the display rate).  A frame that is due within a fifth of the
  //  period is read now, so that jitter in the redraw times does not cause it to wait for another redraw.
  const double period = input_fps > 0.f ? 1. / input_fps : 0.;
  if (period && !during_init && get_precise_time() < next_input_time - period * .2) {
    HB::redraw_later();
    cur_needs_redraw = true;
    return;
  }
  bool eof = false;
  {
    // When frames are due faster than the redraws (e.g., a 120 fps stream on a 60 Hz display), read several of them,
    //  but at most 1/60 s of the stream per redraw, so that rendering slower than 60 Hz (or a stall) slows the stream
    //  down rather than skipping frames.
    constexpr double k_max_catchup = 1. / 60.;
    bool any_end_frame = false;
    for (int nread = 1;; nread++) {
      read_end_frame = false;
      eof = read_buffer(buf, ra3d, during_init);
      if (!period || !read_end_frame) break;
      any_end_frame = true;
      next_input_time += period;  // Schedule the next frame one period later.
      if (eof || during_init || (nread + 1) * period > k_max_catchup * 1.0001) break;
      if (get_precise_time() < next_input_time - period * .2) break;  // The next frame is not yet due.
    }
    // If rendering has fallen behind by more than the catch-up, continue the stream from the current time.
    if (any_end_frame) next_input_time = max(next_input_time, get_precise_time());
  }
  if (eof) {
    HB::redraw_later();
    cur_needs_redraw = true;
    CloseIfOpen();
    input = false;
    HB::watch_fd0(nullptr);
    want_jump = 0;
    if (0 && !terse) SHOW("G3d: eof");
    if (killeof) HB::quit();
  }
}

void WriteOutput() {
  float z = 0.f;
  Frame frame;
  const int obn = eye_move ? obview : cob;
  if (g_obs[obn].visible() || obn == obview) {
    if (!obn) z = zoom;
    frame = g_obs[obn].t();
  } else {
    frame = FrameIO::get_not_a_frame();
  }
  if (!FrameIO::write(std::cout, ObjectFrame{frame, obn, z, obinary})) {
    // SIGPIPE is ignored (see main()), so a closed pipe is detected here on all platforms.
    showf("Write failed, maybe due to broken pipe.\n");
    hh_clean_up();
    k_fast_exit ? exit_immediately(0) : exit(0);  // Skip destruction of Pool data, etc.
  }
  std::cout.flush();
}

}  // namespace g3d
