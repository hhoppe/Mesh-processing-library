// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "progs/G3dOGL/G3d.h"

#if defined(_WIN32)
#include <io.h>  // close(), dup2()
#else
#include <unistd.h>  // close(), dup2()
#endif

#include <chrono>
#include <csignal>  // std::signal(), SIGPIPE.

#include "libHh/Args.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/Map.h"
#include "libHh/RangeOp.h"
#include "libHh/StringOp.h"
using namespace hh;

namespace g3d {

ERatemode ratemode = ERatemode::move;
EFlightmode flightmode = EFlightmode::none;
int cob = 1;
bool eye_move = true;
bool object_mode = true;
float ddistance = 1.f;
bool expo = true;
bool geomorph = true;
bool globemode = false;
bool sizemode = false;
bool viewmode = false;
bool editmode = false;
bool keep_active = false;
bool auto_level = false;
bool mode_centroid = true;
int want_jump = 0;
bool auto_hither = true;
int timingtest_nframes = 0;
bool play = false;
int obview = 0;
int info = 1;
bool input = false;
bool asynchronousinput = false;
bool synchronousinput = false;
bool keep_stdin_open = false;
bool waitframe = false;
float input_fps = 0.f;
bool killeof = false;
bool output = false;
bool obinary = false;
float fchange = 0.f;
bool spacekill = false;
bool cur_needs_redraw = false;
bool prev_needed_redraw = false;
int button_active = 0;
Selected selected;
Frame tview = Frame::identity();
float zoom = 1.f;
bool iostat = false;
int num_input_frames = 0;
bool timestat = false;
bool terse = false;
bool tried_input = false;
string statefile;
bool statefile_explicit = false;
string caption;
string keystring;
Array<string> g_aargs1;    // Not including argv0.
extern string g_filename;  // Used in G3dOGL.cpp.
string g_filename;
bool ob1_updated = false;
float anglethresh = -1.f;  // No angle threshold set.
bool lod_mode = false;
float lod_level = 1.f;  // Used to be default 0.f.
float override_frametime = 0.f;
Point rec_point;
std::optional<ObjectPoint> explicit_pivot;
namespace {
string g_title;  // If nonempty, the window title given by -title.
}  // namespace

Point ObjectPoint::world() const { return p * g_obs[obn].t(); }

const FlagMask mflag_ok = Mesh::allocate_flag();

// *** object

void object::clear() {
  _def = false;
  for_int(c, 3) _stat_coord[c].zero();
  _summary = "";
  if (_mesh) {
    _mesh = nullptr;
    HB::segment_attach_mesh(_obn, nullptr);
  }
}

void object::enter_point(const Point& p) {
  _def = true;
  for_int(c, 3) _stat_coord[c].enter(p[c]);
}

void object::update_stats() {
  if (_stat_coord[0].empty()) return;
  _radius = 0.f;
  for_int(c, 3) {
    _pavg[c] = _stat_coord[c].avg();
    _radius += _stat_coord[c].num() > 1 ? _stat_coord[c].sdv() : 0.f;
    _bbox[0, c] = _stat_coord[c].min();
    _bbox[1, c] = _stat_coord[c].max();
  }
}

bool object::defined() const { return _def; }
bool object::visible() const { return _vis; }
const Frame& object::t() const { return _t; }
void object::set_vis(bool i) {
  if (_vis != i) _needs_update = true;
  _vis = i;
}
Frame& object::tm() {
  _needs_update = true;
  return _t;
}

const Point& object::center() const {
  if (_obn) assertw(_def);
  static const Point k_origin(0.f, 0.f, 0.f);
  return !_def || !mode_centroid ? k_origin : _pavg;
}

const Bbox<float, 3>& object::bbox() const {
  static const Bbox k_bbempty(Point(0.f, 0.f, 0.f), Point(0.f, 0.f, 0.f));
  if (!_def) {
    Warning("Undefined bbox");
    return k_bbempty;
  }
  return _bbox;
}

float object::radius() const { return _radius; }

void object::update() {
  if (!_needs_update) return;
  _needs_update = false;
  HB::update_seg(_obn, t(), visible());
}

GMesh* object::get_mesh() {
  if (!_mesh) {
    _mesh = make_unique<GMesh>();
    _mesh->gflags().flag(g3d::mflag_ok) = true;
    HB::segment_attach_mesh(_obn, _mesh.get());
  }
  return _mesh.get();
}

// *** objects

void objects::copy(int obf, int obt) {
  assertx(legal(obf) && legal(obt));
  assertw(_ob[obf].defined());
  _ob[obt].clear();
  for_int(c, 3) _ob[obt]._stat_coord[c].add(_ob[obf]._stat_coord[c]);
  _ob[obt].update_stats();
  _ob[obt]._def = true;
  _ob[obt]._summary = _ob[obf]._summary;
}

objects g_obs;

void CurrentObjectChanged() {
  HB::set_current_object(cob);
  UpdateWindowTitle();
}

void UpdateWindowTitle() {
  static string current_title = "\x01";  // Never a valid title, so that the first call sets the title.
  string s = g_title;
  if (s == "") {
    // Describe cob, or else (e.g., for the eye object) the first object that has a description.
    int obn = cob;
    const auto has_description = [](int i) { return g_obs[i].filename() != "" || g_obs[i].summary() != ""; };
    if (!has_description(obn))
      for (int i = max(g_obs.first, 1); i <= g_obs.last; i++)
        if (has_description(i)) {
          obn = i;
          break;
        }
    if (has_description(obn)) {
      const string& filename = g_obs[obn].filename();
      s = filename == "" || filename == "-"       ? "<stdin>"
          : is_pipe(filename) || is_url(filename) ? filename
                                                  : get_path_tail(filename);
      if (s.size() > 80) s = s.substr(0, 77) + "...";
      if (g_obs[obn].summary() != "") s += " (" + g_obs[obn].summary() + ")";
    }
  }
  if (s == current_title) return;
  current_title = s;
  HB::set_window_title(s);
}

// A hook from HB.
void UpdateOb1Bbox(const Bbox<float, 3>& bbox) {
  Array<Point> corners;
  for_int(i, 2) for_int(j, 2) for_int(k, 2) corners.push(Point(bbox[i, 0], bbox[j, 1], bbox[k, 2]));
  UpdateOb1Points(corners);
}

// A hook from HB, for an object 1 whose geometry is not read as a mesh; its centroid and radius are those of
// the given points.
void UpdateOb1Points(CArrayView<Point> points) {
  assertx(!g_obs[1].defined());
  for (const Point& p : points) g_obs[1].enter_point(p);
  g_obs[1].update_stats();
  g_obs.last = 1;
  HB::open_segment(1);
  HB::close_segment();
  g_obs[1].update();
  ob1_updated = true;
  assertx(g_obs[1].defined());
}

namespace {

void do_key(Args& args) { keystring += args.get_string(); }

void do_frame(Args& args) {
  std::istringstream iss(args.get_string());
  const ObjectFrame object_frame = FrameIO::read(iss).value();
  UpdateFrame(object_frame);
}

bool s3dname_command_exists() { return command_exists_in_path("s3dname"); }

// Launch s3dname to find the state file associated with name, returning its output pipe, or nullptr if it cannot
// be launched.  The process runs concurrently until its output is read by read_s3dname_result().
unique_ptr<RFile> launch_s3dname(const string& name) {
  if (!s3dname_command_exists()) {
    if (k_debug && 0) std::cerr << "(s3dname not found)\n";
    return nullptr;
  }
  // Was "s3dname.bat" due to problem of launching "c:/perl/bin/perl /cygdrive/c/hh/bin/s3dname",
  //  but now solved using c:/cygwin/etc/fstab .
  // Added "<$nul" so that "G3dOGL ~/data/mesh/cat.m &" does not freeze.  (Nowadays we use "G3d ~/data/mesh".)
  // However, it still seems to freeze.  Added "close(STDIN)" inside s3dname.
  // #if 0 && defined(_WIN32)
  //   const string s_nul = "nul";
  // #else
  //   const string s_nul = "/dev/null";
  // #endif
  // bash:  0<&- or <&-  close stdin.
  // string com = "s3dname -s " + quote_arg_for_shell(name) + " <" + s_nul + " |";
  const string com = "s3dname -s " + quote_arg_for_shell(name) + " |";
  try {
    return make_unique<RFile>(com);  // May throw.
  } catch (const std::runtime_error& ex) {
    if (k_debug) std::cerr << string("Could not launch s3dname: ") + ex.what();
    return nullptr;
  }
}

// Returns the state file found by the s3dname process launched for name, or "" if none.
string read_s3dname_result(unique_ptr<RFile> pfi, const string& name) {
  // With G3D_NO_S3DNAME (set by the demos), report the found file instead of using it, so that a missing -st
  //  shows up rather than being silently filled in by a locally installed s3dname.
  static const bool no_s3dname = getenv_bool("G3D_NO_S3DNAME");
  string line;  // (The single returned variable, for the named return value optimization.)
  if (!pfi) return line;
  if (!my_getline((*pfi)(), line)) line = "";
  if (line == "") {
    if (k_debug) std::cerr << "(s3dname did not function)\n";
  } else if (no_s3dname) {
    showf("G3d: s3dname found '%s' for '%s'\n", line.c_str(), name.c_str());
    Warning("Ignoring the state file found by s3dname (G3D_NO_S3DNAME); specify it using -st");
    line = "";
  }
  return line;
}

// Returns the state file that s3dname finds for name, or "" if none.
string find_statefile(const string& name) { return read_s3dname_result(launch_s3dname(name), name); }

// If s3dname finds a state file for name, sets statefile to it and returns true.
bool try_finding_it(const string& name) {
  const string found = find_statefile(name);
  if (found != "") statefile = found;
  return found != "";
}

// Determine the state file in two steps, so that the s3dname process (which takes ~70 ms on Windows to launch sh,
// env, and perl) runs while ReadFiles() reads g_filename.  The first step returns the pipe of that process, if any.
unique_ptr<RFile> start_initial_statefile() {
  if (statefile != "" && (file_exists(statefile) || try_finding_it(statefile))) return nullptr;
  return g_filename != "" ? launch_s3dname(g_filename) : nullptr;
}

void finish_initial_statefile(unique_ptr<RFile> s3dname_pipe) {
  if (const string found = read_s3dname_result(std::move(s3dname_pipe), g_filename); found != "")
    statefile = found;
  else if (statefile == "")
    statefile = "noname.s3d";
}

}  // namespace

void ExpandStateFilename() {
  if (statefile.contains('/')) return;
  if (statefile.contains('\\')) return;
  try_finding_it(statefile);
}

// Returns the state file of the file that defined object obn, if that object is not the first one and the state
// file was not given explicitly; otherwise returns "", meaning the global statefile.
string object_statefile(int obn) {
  if (statefile_explicit || obn <= 1 || !g_obs.legal(obn)) return "";
  const string& filename = g_obs[obn].filename();
  if (filename == "" || filename == "-" || is_pipe(filename)) return "";
  static Map<string, string> cache;  // The s3dname lookups, which launch a process.
  bool is_new;
  string& found = cache.enter(filename, "", is_new);
  if (is_new) found = find_statefile(filename);
  return found;
}

// Returns the name of the file that defined object obn, or "" if there is none, for use by HB.
const string& object_filename(int obn) {
  static const string empty;
  const string& filename = g_obs[obn].filename();
  if (filename != "" && filename != "-" && !is_pipe(filename) && !is_url(filename)) return filename;
  return obn == 1 ? g_filename : empty;
}

void UpdateFrame(const ObjectFrame& object_frame) {
  const int obn = object_frame.obn;
  assertx(g_obs.legal(obn));
  if (FrameIO::is_not_a_frame(object_frame.frame)) {
    g_obs[obn].set_vis(false);
  } else {
    g_obs[obn].tm() = object_frame.frame;
    if (!obn && object_frame.zoom) zoom = object_frame.zoom;
  }
}

}  // namespace g3d

using namespace g3d;

int main(int argc, const char** argv) {
  ensure_utf8_encoding(argc, argv);
  Array<string> aargs(ArrayView(argv, argc));
  // G3D_IMAGE=image_file (or "-" for a png on stdout) renders a picture into that file without any window, as if
  //  given these options first (so that later ones override them); G3D_IGNORE_IMAGE=1 instead shows the window.
  if (const string image_name = getenv_string("G3D_IMAGE"); image_name != "" && !getenv_bool("G3D_IGNORE_IMAGE")) {
    if (image_name == "-") my_setenv("NO_DIAGNOSTICS_IN_STDOUT", "1");  // Before any diagnostics are written.
    showf("G3d: writing a picture to '%s' (G3D_IMAGE)\n", image_name.c_str());
    const Array<string> options{"-hidden", "-imagename", image_name, "-picture", "-noinfo", "1"};
    aargs = Array<string>(concatenate(aargs.head(1), options, aargs.slice(1)));
  }
#if defined(SIGPIPE)
  // Let writes to a closed pipe fail (handled in WriteOutput()) instead of killing the process.
  std::signal(SIGPIPE, SIG_IGN);
#endif
  lod_level = getenv_float("LOD_LEVEL", lod_level);
  override_frametime = getenv_float("G3D_FRAMETIME", override_frametime);
  selected.frel = Frame::identity();
  const bool hb_success = HB::init(aargs, KeyPressed, ButtonPressed, WheelTurned, Draw);
  float hither = -1.f, yonder = -1.f;
  bool eyeob = false;
  string statefilename;
  ParseArgs args(aargs);
  string& title = g_title;
  HH_ARGSP(title, "name : set window title bar");
  HH_ARGSP(hither, "f : set hither plane distance");
  HH_ARGSP(yonder, "f : set yonder plane distance");
  HH_ARGSF(eyeob, ": make first object be eye object");
  HH_ARGSP(zoom, "f : set focal length");
  HH_ARGSF(iostat, ": show I/O statistics");
  HH_ARGSF(timestat, ": show timing statistics");
  HH_ARGSF(terse, ": turn diagnostics off");
  HH_ARGSF(killeof, ": exit upon reading EOF");
  HH_ARGSF(spacekill, ": exit upon space key press");
  HH_ARGSP(statefilename, "s3dname : name of .s3d file (frames)");
  HH_ARGSP(caption, "string : draw at bottom of window");
  HH_ARGSD(key, "keystring : simulate key presses");
  HH_ARGSD(frame, "'frame' : change an object's frame");
  HH_ARGSF(input, ": read stdin even if have filenames");
  HH_ARGSF(asynchronousinput, ": update between EndFrames");
  HH_ARGSF(synchronousinput, ": block reading input until EndFrame or wait");
  HH_ARGSF(waitframe, ": open the window after the first input frame");
  HH_ARGSP(input_fps, "fps : pace the input frames to this rate");
  HH_ARGSP(anglethresh, "angle : sharp dihedral angle");
  args.other_args_ok();
  if (!args.parse_and_extract(g_aargs1) || !hb_success) return 0;
  assertx(!(asynchronousinput && synchronousinput));
  g_aargs1.shift();  // Ignore argv0.
  if (hither >= 0.f) {
    auto_hither = false;
    HB::set_hither(hither);
  }
  if (yonder >= 0.f) HB::set_yonder(yonder);
  if (eyeob) g_obs.first = 0;
  if (g_aargs1.empty() && !g_obs[1].defined() && !input) {  // Not UpdateOb1Bbox().
    if (const auto filenames = HB::query_files_if_no_stdin()) {
      if (filenames->empty()) return 0;  // The user canceled the dialog.
      g_aargs1 = *filenames;
    } else {
      input = true;
    }
  }
  if (contains(g_aargs1, "-")) keep_stdin_open = true;
  if (input) {
#if !defined(_WIN32)
    assertx(set_fd_no_delay(0, true));
#endif
    HB::watch_fd0(InputArrived);
  } else if (!keep_stdin_open) {
    // Close stdin unless we need it, for Windows app started from emacs shell.
    if (0) assertx(!HH_POSIX(close)(0));
    // Close stdin, but do not leave fd0 empty in case we open another file.
    if (1) assertx(HH_POSIX(dup2)(1, 0) >= 0);
  }
  const auto func_try_set_gfilename = [](const string& str) {
    if (g_filename != "") return;
    if (str.starts_with("bboxtomesh ") || is_pipe(str) || is_url(str)) return;
    g_filename = str;
  };
  if (eyeob && g_aargs1.num() >= 2) func_try_set_gfilename(g_aargs1[1]);
  if (!eyeob && g_aargs1.num()) func_try_set_gfilename(g_aargs1[0]);
  if (statefilename != "") {
    statefile = statefilename;
    statefile_explicit = true;
  }
  stamp_timeline("args_parsed");
  unique_ptr<RFile> s3dname_pipe = start_initial_statefile();  // Non-null only if g_filename != "".
  if (!s3dname_pipe) finish_initial_statefile(nullptr);
  if (g_filename == "" && statefile != "") g_filename = statefile;
  if (g_filename == "") g_filename = "-";
  ReadFiles(true);
  stamp_timeline("files_read");
  if (s3dname_pipe) finish_initial_statefile(std::move(s3dname_pipe));
  stamp_timeline("statefile_found");
  // With -waitframe, wait for the input frame as late as possible, so that the time-consuming setup of graphics in
  //  HB::open() occurs concurrently across the windows of g3d_cmp.
  if (input && waitframe) {
    HB::before_window([] { ReadInput(true); });
  } else if (input) {
    ReadInput(true);
  }
  // Always jump to a good viewpoint.
  if (keystring.contains('j') || statefile == "none") {
    // Do nothing.
  } else if (statefile != "noname.s3d") {
    keystring += ',';
  } else if (!keystring.contains('j')) {
    keystring += 'j';
  }
  CurrentObjectChanged();
  stamp_timeline("hb_open");
  HB::open();
  if (k_fast_exit) hh_clean_up(), exit_immediately(0);  // Skip destruction of Pool data, etc.
  for (int i = g_obs.first; i <= g_obs.last; i++) {
    g_obs[i].clear();
    HB::clear_segment(i);
  }
  return 0;
}
