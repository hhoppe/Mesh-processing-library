// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include <charconv>  // std::from_chars()
#include <sstream>   // std::ostringstream

#include "libHh/Args.h"
#include "libHh/Bbox.h"
#include "libHh/FileIO.h"
#include "libHh/FrameIO.h"
#include "libHh/GMesh.h"
#include "libHh/GridOp.h"
#include "libHh/MappedFile.h"
#include "libHh/Matrix.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/Resample.h"
#include "libHh/Timer.h"
#include "libHh/Vector4.h"
#include "progs/AtlasSample/AtlasSampler.h"
#include "progs/AtlasSample/SignalSamplers.h"
using namespace hh;

namespace {

string mesh_filename;  // Parameterized mesh (".m" or ".ply"), with per-corner "uv" texture coordinates.
string signal_;        // Surface signal {position, normal, rgb, texture, voxel}.
AtlasSampler::Options options;
string texture_file;  // Source image for the "texture" signal, looked up using "Ouv" (or the "uv" of signal_mesh).
string signal_mesh;   // Detailed mesh from which the "normal", "rgb", or "texture" signal is taken by normal shooting.
string signal_image;  // Image projected onto the surface to give the "rgb" signal.
string signal_frame;  // View frame (.s3d) for signal_image.
int voxel_grid_resolution = 50;
string rotate_s3d;  // View whose axis-snapped frame rotates the "normal" signal.
bool sae = false;
int sae_samples = 1'000'000;  // Number of random surface points for the signal approximation error.

// The parameterized mesh as per-face arrays, omitting the faces marked "filled" or "hole".
struct FaceData {
  Array<Vec3<Uv>> uvs;
  Array<Vec3<Point>> points;
  Array<Vec3<Vector>> normals;    // Empty if the mesh lacks "normal".
  Array<Vec3<Vec3<float>>> rgbs;  // Empty if the mesh lacks "rgb".
  Array<Vec3<Uv>> ouvs;           // Empty if the mesh lacks "Ouv".
  Array<float> areas;
};

FaceData g_faces;
bool g_loaded = false;

// The attributes of a vertex or a corner, parsed from its string; `has` is a bitmask of the keys present.
enum : uint8_t { k_has_uv = 1, k_has_normal = 2, k_has_rgb = 4, k_has_ouv = 8 };
struct Attribs {
  Uv uv, ouv;
  Vector normal;
  Vec3<float> rgb;
  uint8_t has{0};
};

// A parser of the fields of one line of a ".m" mesh file.
class LineParser {
 public:
  explicit LineParser(std::string_view line) : _line(line), _s(line.data()), _end(line.data() + line.size()) {}

  [[nodiscard]] int get_int() {
    skip_spaces();
    int value;
    const auto [ptr, ec] = std::from_chars(_s, _end, value);
    if (ec != std::errc()) fail();
    _s = ptr;
    return value;
  }

  [[nodiscard]] float get_float() {
    skip_spaces();
    float value;
    const auto [ptr, ec] = std::from_chars(_s, _end, value);
    if (ec != std::errc()) fail();
    _s = ptr;
    return value;
  }

  // Returns n numbers, parsed in order.  (Unlike the arguments of a function call, whose evaluation order is
  // unspecified, the calls in Vec::create() are sequenced.)
  template <int n> [[nodiscard]] Vec<int, n> get_ints() {
    return Vec<int, n>::create([&](int) { return get_int(); });
  }
  template <int n> [[nodiscard]] Vec<float, n> get_floats() {
    return Vec<float, n>::create([&](int) { return get_float(); });
  }

  // Returns true if a further number follows (e.g., a fourth vertex of a face).
  [[nodiscard]] bool number_follows() {
    skip_spaces();
    return _s < _end && (std::isdigit(static_cast<unsigned char>(*_s)) || *_s == '-');
  }

  // Parses an optional string "{key=(values) flag ...}", recording the attributes of interest and whether the flags
  // "filled" or "hole" are present.
  void get_string(Attribs& attribs, bool& omit) {
    skip_spaces();
    if (_s == _end || *_s != '{') return;
    _s++;
    while (_s < _end && *_s != '}') {
      while (_s < _end && *_s == ' ') _s++;
      const char* key_start = _s;
      while (_s < _end && *_s != '=' && *_s != ' ' && *_s != '}') _s++;
      const std::string_view key(key_start, _s - key_start);
      if (_s < _end && *_s == '=') {
        if (++_s == _end) fail();
        if (*_s == '"') {  // A quoted value, which may contain spaces (as in GMesh's StringKeyIter).
          const char* close = std::find(_s + 1, _end, '"');
          if (close == _end) fail();
          _s = close + 1;
          continue;
        }
        if (*_s != '(') {  // A value without parentheses, e.g. "wid=4".
          while (_s < _end && *_s != ' ' && *_s != '}') _s++;
          continue;
        }
        _s++;
        if (key == "uv") {
          attribs.uv = Uv(get_floats<2>()), attribs.has |= k_has_uv;
        } else if (key == "Ouv") {
          attribs.ouv = Uv(get_floats<2>()), attribs.has |= k_has_ouv;
        } else if (key == "normal") {
          attribs.normal = Vector(get_floats<3>()), attribs.has |= k_has_normal;
        } else if (key == "rgb") {
          attribs.rgb = get_floats<3>(), attribs.has |= k_has_rgb;
        }
        while (_s < _end && *_s != ')') _s++;
        if (_s == _end) fail();
        _s++;
      } else if (key == "filled" || key == "hole") {
        omit = true;
      }
    }
  }

 private:
  std::string_view _line;
  const char* _s;
  const char* _end;

  void skip_spaces() {
    while (_s < _end && (*_s == ' ' || *_s == '\t')) _s++;
  }
  [[noreturn]] void fail() const { assertnever("Cannot parse the mesh line '" + string(_line) + "'"); }
};

// Reads the text of a ".m" mesh of triangles with per-vertex or per-corner "uv", directly into the per-face arrays
// of g_faces (in order of face id), in parallel over chunks of lines; this is much faster than GMesh::read() followed
// by the parsing of the corner strings.  The optional keys "normal", "rgb", and "Ouv" are read if present at the first
// corner, in which case every corner must have them.
void fast_read_corners_from_mesh(std::string_view text) {
  struct VertexRecord {
    int id;
    Point point;
    Attribs attribs;
  };
  struct FaceRecord {
    int id;
    Vec3<int> vertex_ids;
    bool omit;  // The face is marked "filled" or "hole".
  };
  struct CornerRecord {
    int vertex_id, face_id;
    Attribs attribs;
  };
  struct Chunk {
    Array<VertexRecord> vertices;
    Array<FaceRecord> faces;
    Array<CornerRecord> corners;
  };
  // Divide the file into chunks of whole lines, and parse the chunks in parallel.
  const int num_chunks = get_max_threads() * 8;
  Array<size_t> bounds(num_chunks + 1);
  for_int(i, num_chunks + 1) {
    size_t b = text.size() * i / num_chunks;
    while (b > 0 && b < text.size() && text[b - 1] != '\n') b++;
    bounds[i] = b;
  }
  Array<Chunk> chunks(num_chunks);
  parallel_for({.cycles_per_elem = 100'000'000}, range(num_chunks), [&](int c) {
    Chunk& chunk = chunks[c];
    std::string_view rest = text.substr(bounds[c], bounds[c + 1] - bounds[c]);
    while (rest != "") {
      const size_t eol = min(rest.find('\n'), rest.size());
      std::string_view line = rest.substr(0, eol);
      rest.remove_prefix(min(eol + 1, rest.size()));
      if (line != "" && line.back() == '\r') line.remove_suffix(1);
      bool omit = false;
      if (line.starts_with("Vertex ")) {
        LineParser parser(line.substr(7));
        VertexRecord& record = chunk.vertices[chunk.vertices.add(1)];
        record.id = parser.get_int();
        record.point = Point(parser.get_floats<3>());
        parser.get_string(record.attribs, omit);
      } else if (line.starts_with("Face ")) {
        LineParser parser(line.substr(5));
        FaceRecord& record = chunk.faces[chunk.faces.add(1)];
        record.id = parser.get_int();
        record.vertex_ids = parser.get_ints<3>();
        if (parser.number_follows()) assertnever("Face " + SSHOW(record.id) + " is not a triangle");
        Attribs unused_attribs;
        parser.get_string(unused_attribs, omit);
        record.omit = omit;
      } else if (line.starts_with("Corner ")) {
        LineParser parser(line.substr(7));
        CornerRecord& record = chunk.corners[chunk.corners.add(1)];
        record.vertex_id = parser.get_int();
        record.face_id = parser.get_int();
        parser.get_string(record.attribs, omit);
      }
    }
  });
  // Index the vertices and faces by id.
  int max_vertex_id = 0, max_face_id = 0;
  for (const Chunk& chunk : chunks) {
    for (const VertexRecord& record : chunk.vertices) max_vertex_id = max(max_vertex_id, record.id);
    for (const FaceRecord& record : chunk.faces) max_face_id = max(max_face_id, record.id);
  }
  Array<const VertexRecord*> vertex_of_id(max_vertex_id + 1, nullptr);
  Array<const FaceRecord*> face_of_id(max_face_id + 1, nullptr);
  int num_faces = 0;
  for (const Chunk& chunk : chunks) {
    for (const VertexRecord& record : chunk.vertices) vertex_of_id[record.id] = &record;
    for (const FaceRecord& record : chunk.faces) face_of_id[record.id] = &record, num_faces++;
  }
  // Assign an index to each face that is not omitted, in order of face id.
  Array<int> face_index(max_face_id + 1, -1);
  int num_kept = 0;
  for_int(face_id, max_face_id + 1) {
    if (face_of_id[face_id] && !face_of_id[face_id]->omit) face_index[face_id] = num_kept++;
  }
  if (!num_kept) assertnever("The mesh has no faces to sample");
  Array<Vec3<Attribs>> corner_attribs(num_kept);
  Array<Vec3<Point>> points(num_kept);
  Array<float> areas(num_kept);
  parallel_for({.cycles_per_elem = 200}, range(max_face_id + 1), [&](int face_id) {
    const int i = face_index[face_id];
    if (i < 0) return;
    for_int(j, 3) {
      const int vertex_id = face_of_id[face_id]->vertex_ids[j];
      const VertexRecord* record = vertex_id <= max_vertex_id ? vertex_of_id[vertex_id] : nullptr;
      if (!record) assertnever("Face " + SSHOW(face_id) + " refers to an undefined vertex");
      points[i][j] = record->point;
      corner_attribs[i][j] = record->attribs;
    }
    areas[i] = sqrt(area2(points[i]));
  });
  // The attributes of a corner override those of its vertex.
  parallel_for({.cycles_per_elem = 1'000'000}, range(num_chunks), [&](int c) {
    for (const CornerRecord& record : chunks[c].corners) {
      const int i = record.face_id <= max_face_id ? face_index[record.face_id] : -1;
      if (i < 0) continue;
      const int j = index(face_of_id[record.face_id]->vertex_ids, record.vertex_id);
      Attribs& attribs = corner_attribs[i][j];
      const Attribs& corner_override = record.attribs;
      if (corner_override.has & k_has_uv) attribs.uv = corner_override.uv;
      if (corner_override.has & k_has_normal) attribs.normal = corner_override.normal;
      if (corner_override.has & k_has_rgb) attribs.rgb = corner_override.rgb;
      if (corner_override.has & k_has_ouv) attribs.ouv = corner_override.ouv;
      attribs.has |= corner_override.has;
    }
  });
  chunks.clear();
  // Gather the per-face arrays.
  const uint8_t keys = corner_attribs[0][0].has | k_has_uv;
  FaceData& fd = g_faces;
  fd.uvs.init(num_kept), fd.points = std::move(points), fd.areas = std::move(areas);
  if (keys & k_has_normal) fd.normals.init(num_kept);
  if (keys & k_has_rgb) fd.rgbs.init(num_kept);
  if (keys & k_has_ouv) fd.ouvs.init(num_kept);
  std::atomic<int> num_incomplete{0};
  parallel_for({.cycles_per_elem = 200}, range(num_kept), [&](int i) {
    for_int(j, 3) {
      const Attribs& attribs = corner_attribs[i][j];
      if ((attribs.has & keys) != keys) num_incomplete++;
      // (The analyzer, assuming that no vertex records were parsed, believes that attribs may be uninitialized.)
      fd.uvs[i][j] = attribs.uv;  // NOLINT(clang-analyzer-core.CallAndMessage)
      if (keys & k_has_normal) fd.normals[i][j] = attribs.normal;
      if (keys & k_has_rgb) fd.rgbs[i][j] = attribs.rgb;
      if (keys & k_has_ouv) fd.ouvs[i][j] = attribs.ouv;
    }
  });
  if (num_incomplete)
    assertnever(SSHOW(num_incomplete) + " corners lack uv or a key (normal, rgb, Ouv) present at the first corner");
  showdf("Parameterized mesh: %d faces (%d omitted as filled or hole)\n", num_kept, num_faces - num_kept);
}

// Read a PLY mesh of triangles into the per-face arrays of g_faces (in the order of the file), with the same result as
// fast_read_corners_from_mesh() for the equivalent ".m" mesh, except that a color "rgb" may be quantized to 8 bits.
void read_corners_from_ply(std::istream& is) {
  const PlyMesh ply = read_ply(is);
  const auto is_omitted_key = [](std::string_view key) { return key == "filled" || key == "hole"; };
  // A flag of a face is stored either in its material string or as a separate key.
  const Array<bool> material_is_omitted = transformed(ply._materials, [](const string& s) {
    return GMesh::string_has_key(s.c_str(), "filled") || GMesh::string_has_key(s.c_str(), "hole");
  });
  Array<int> kept_faces;
  for_int(f, ply.num_faces()) {
    const int matid = ply.face_matid(f);
    bool omit = matid < material_is_omitted.num() && material_is_omitted[matid];
    for (const PlyMesh::Key& key : ply._face_keys) omit = omit || (is_omitted_key(key.name) && key.has_value(f));
    if (omit) continue;
    if (ply.face(f).num() != 3)
      assertnever("Face " + SSHOW(f) + " (counting from 0) of the PLY file is not a triangle");
    kept_faces.push(f);
  }
  const int num_kept = kept_faces.num();
  if (!num_kept) assertnever("The mesh has no faces to sample");
  FaceData& fd = g_faces;
  std::atomic<int> num_incomplete{0};
  // Gather an attribute of the wedges (PLY vertices), if present at the first corner.
  const auto gather = [&]<typename T>(std::string_view name, Array<Vec3<T>>& values) {
    constexpr int dim = T::Num;
    const std::optional<PlyMesh::Key> key = ply.get_attribute(PlyMesh::EElement::wedge, name);
    if (!key || key->dim != dim || !key->has_value(ply.face(kept_faces[0])[0])) return;
    values.init(num_kept);
    parallel_for({.cycles_per_elem = 100}, range(num_kept), [&](const int i) {
      const CArrayView<int> face = ply.face(kept_faces[i]);
      for_int(j, 3) {
        if (!key->has_value(face[j])) num_incomplete++;
        values[i][j] = T(key->values.segment<dim>(face[j] * dim));
      }
    });
  };
  if (ply._corner_uvs.num()) {
    fd.uvs.init(num_kept);
    for_int(i, num_kept) for_int(j, 3) fd.uvs[i][j] = ply._corner_uvs[ply._face_start[kept_faces[i]] + j];
  } else {
    gather("uv", fd.uvs);
    if (fd.uvs.empty()) assertnever("The PLY mesh lacks texture coordinates (vertex properties 's' and 't')");
  }
  gather("normal", fd.normals);
  gather("rgb", fd.rgbs);
  gather("Ouv", fd.ouvs);
  if (num_incomplete)
    assertnever(SSHOW(num_incomplete) + " corners lack uv or a key (normal, rgb, Ouv) present at the first corner");
  fd.points.init(num_kept);
  fd.areas.init(num_kept);
  parallel_for({.cycles_per_elem = 100}, range(num_kept), [&](const int i) {
    const CArrayView<int> face = ply.face(kept_faces[i]);
    const Vec3<Point> triangle(ply._points[face[0]], ply._points[face[1]], ply._points[face[2]]);
    // (The analyzer does not see that the vertices of the PLY mesh are initialized.)
    fd.points[i] = triangle;  // NOLINT(clang-analyzer-core.CallAndMessage)
    fd.areas[i] = sqrt(area2(triangle));
  });
  showdf("Parameterized mesh: %d faces (%d omitted as filled or hole)\n", num_kept, ply.num_faces() - num_kept);
}

void load_mesh() {
  if (g_loaded) return;
  g_loaded = true;
  HH_TIMER("_read_mesh");
  RFile fi(mesh_filename);
  if (fi().peek() == 'p') {
    read_corners_from_ply(fi());
  } else if (file_requires_pipe(mesh_filename)) {
    // Read the same stream, because a pipe command that is run again may behave differently (e.g., if it reads stdin).
    std::ostringstream oss;
    oss << fi().rdbuf();
    const string text = std::move(oss).str();
    fast_read_corners_from_mesh(text);
  } else {
    fast_read_corners_from_mesh(MappedFile(mesh_filename).view());
  }
}

Frame get_rotate_frame() {
  if (rotate_s3d == "") return Frame::identity();
  RFile fi(rotate_s3d);
  for (string line; fi().peek() == '#';) assertx(my_getline(fi(), line));
  Frame frame = ~FrameIO::read(fi()).value().frame;
  // Snap the frame axes to the nearest canonical axes.
  for_int(i, 3) {
    Vec3<float>& vec = frame.v(i);
    const int axis = arg_max(abs(vec));
    vec = thrice(0.f).with(axis, sign(vec[axis]));
  }
  frame.p() = Point(0.f, 0.f, 0.f);
  return frame;
}

// The interpolated unit normal at a point of a face.
Vector get_normal(int f, const Bary& bary) {
  Vector normal;
  if (g_faces.normals.num()) {
    normal = interp(g_faces.normals[f], bary);
  } else {
    const Vec3<Point>& p = g_faces.points[f];
    normal = cross(p[0], p[1], p[2]);
  }
  if (!normal.normalize()) normal = Vector(0.f, 0.f, 1.f);
  return normal;
}

// Returns a function that evaluates the image `texture_file` at given texture coordinates.
std::function<Vec3<float>(const Uv& uv)> get_texture_lookup() {
  if (texture_file == "") assertnever("Signal 'texture' requires -texture_file");
  // The source texture is kept for subsequent actions.
  static string loaded_texture_file;
  static std::shared_ptr<Matrix<Vector4>> loaded_texture;
  if (texture_file != loaded_texture_file) {
    HH_TIMER("_read_texture_file");
    const Image image(texture_file);
    loaded_texture = std::make_shared<Matrix<Vector4>>(image.dims());
    convert(image, *loaded_texture);
    loaded_texture_file = texture_file;
  }
  const std::shared_ptr<Matrix<Vector4>> texture = loaded_texture;
  const auto sampler =
      std::make_shared<Sampler<2, Vector4>>(*texture, SamplingOptions<2>{.filter = "cubic", .boundary = "reflect"});
  return [texture, sampler](const Uv& uv) {
    // The image origin is at the upper left, whereas the uv origin is at the lower left.
    const Vector4 color = (*sampler)(V(1.f - uv[1], uv[0]));
    return Vec3<float>(color[0], color[1], color[2]);
  };
}

// The signal taken from a detailed mesh (-signal_mesh) or an image (-signal_image); AtlasParam has the same options.
AtlasSampler::FaceSignal get_external_signal() {
  SignalSampler sampler;
  if (signal_mesh != "") {
    if (signal_image != "") assertnever("-signal_mesh and -signal_image are mutually exclusive");
    if (!contains(V<std::string_view>("normal", "rgb", "texture"), signal_))
      assertnever("-signal_mesh requires -signal normal, rgb, or texture");
    const auto lookup = signal_ == "texture" ? get_texture_lookup() : nullptr;
    GMesh detailed_mesh;
    detailed_mesh.read(RFile(signal_mesh)());
    if (lookup) {
      const NormalShootingSampler uv_sampler(std::move(detailed_mesh), "uv");
      return [lookup, uv_sampler](int f, const Bary& bary) {
        return lookup(uv_sampler(interp(g_faces.points[f], bary), get_normal(f, bary)).head<2>());
      };
    }
    sampler = NormalShootingSampler(std::move(detailed_mesh), signal_);
  } else {
    if (signal_ != "rgb") assertnever("-signal_image requires -signal rgb");
    if (signal_frame == "") assertnever("-signal_image requires -signal_frame");
    string frame_string;
    {
      RFile fi(signal_frame);
      for (string line; my_getline(fi(), line);)
        if (line.size() && line[0] == 'F') frame_string = line;
    }
    if (frame_string == "") assertnever("No frame found in '" + signal_frame + "'");
    sampler = ImageProjectionSampler(signal_image, frame_string);
  }
  // A sampled normal is rotated and encoded as for the "normal" signal of the mesh itself.
  const bool is_normal = signal_ == "normal";
  const Frame frame = get_rotate_frame();
  const auto shared_sampler = std::make_shared<const SignalSampler>(std::move(sampler));
  return [shared_sampler, is_normal, frame](int f, const Bary& bary) {
    Vec3<float> value = (*shared_sampler)(interp(g_faces.points[f], bary), get_normal(f, bary));
    if (is_normal) {
      Vector normal(value);
      if (!normal.normalize()) normal = Vector(0.f, 0.f, 1.f);
      value = normal * frame * .5f + .5f;
    }
    return value;
  };
}

AtlasSampler::FaceSignal get_signal() {
  const auto require = [](bool present, const string& what) {
    if (!present) assertnever("Signal '" + signal_ + "' requires " + what);
  };
  if (signal_mesh != "" || signal_image != "") return get_external_signal();
  if (signal_ == "normal") {
    require(!g_faces.normals.empty(), "per-corner normal in the mesh");
    const Frame frame = get_rotate_frame();
    return [frame](int f, const Bary& bary) { return get_normal(f, bary) * frame * .5f + .5f; };
  }
  if (signal_ == "rgb") {
    require(!g_faces.rgbs.empty(), "per-corner rgb in the mesh");
    return [](int f, const Bary& bary) { return interp(g_faces.rgbs[f], bary); };
  }
  if (signal_ == "texture") {
    require(!g_faces.ouvs.empty(), "per-corner Ouv in the mesh");
    return [lookup = get_texture_lookup()](int f, const Bary& bary) { return lookup(interp(g_faces.ouvs[f], bary)); };
  }
  if (signal_ == "position" || signal_ == "voxel") {
    const Bbox bbox{g_faces.points | views::join};
    if (signal_ == "position") {
      return [bbox](int f, const Bary& bary) {
        return (interp(g_faces.points[f], bary) - bbox[0]) / (bbox[1] - bbox[0]);
      };
    }
    const Bbox<float, 3> cube = bbox.enclosing_hypercube();
    return [cube](int f, const Bary& bary) {
      const Vec3<float> t = (interp(g_faces.points[f], bary) - cube[0]) / (cube[1] - cube[0]);
      const Vec3<int> grid_index = convert<int>(t * float(voxel_grid_resolution));
      const float value = sum(grid_index) % 2 ? 250.f / 255.f : 30.f / 255.f;
      return Vec3<float>(value, value, value);
    };
  }
  assertnever("Signal '" + signal_ + "' not recognized");
}

void report_error(const string& what, const SignalApproximationError& error) {
  // (The bytes "\xC2\xB1" encode the plus-minus sign in UTF-8.)
  showdf("Signal approximation error%s (rms, in texture units)=%.6f \xC2\xB1 %.6f\n", what.c_str(), error.rms,
         error.two_sigma);
}

void do_signal(Args& args) {
  signal_ = args.get_string();
  if (!contains(V<std::string_view>("position", "normal", "rgb", "texture", "voxel"), signal_))
    assertnever("Signal '" + signal_ + "' not recognized");
  // The signal "normal" encodes unit vectors, unless a subsequent -unit_normals says otherwise.
  options.unit_normals = signal_ == "normal";
}

void do_write_texture(Args& args) {
  const string filename = args.get_filename();
  if (signal_ == "") assertnever("-write_texture requires a prior -signal");
  if (!options.texture_size) assertnever("-write_texture requires a prior -texture_size");
  load_mesh();
  const AtlasSampler::FaceSignal signal = get_signal();
  Image image;
  {
    HH_TIMER("_sample");
    image = AtlasSampler(g_faces.uvs, options).sample(signal);
  }
  {
    HH_TIMER("_write_image");
    image.write_file(filename);
  }
  if (sae)
    report_error("", compute_signal_approximation_error(g_faces.uvs, g_faces.areas, image, signal, sae_samples));
}

void do_evaluate_texture(Args& args) {
  const string filename = args.get_filename();
  if (signal_ == "") assertnever("-evaluate_texture requires a prior -signal");
  load_mesh();
  const Image image(filename);
  report_error(" of '" + filename + "'",
               compute_signal_approximation_error(g_faces.uvs, g_faces.areas, image, get_signal(), sae_samples));
}

}  // namespace

int main(int argc, const char** argv) {
  ParseArgs args(argc, argv);
  HH_ARGSC("A parameterized .m or .ply mesh (with per-corner uv) is read from stdin or first arg.  Options are:");
  HH_ARGSD(signal, "name : select {position, normal, rgb, texture, voxel}");
  HH_ARGSP(texture_file, "image : 'texture' signal, via Ouv (or uv of signal_mesh)");
  HH_ARGSP(signal_mesh, "mesh : take signal by normal-shooting this detailed mesh");
  HH_ARGSP(signal_image, "image : take the rgb signal by projecting this image");
  HH_ARGSP(signal_frame, "view.s3d : viewpoint for -signal_image");
  HH_ARGSP(voxel_grid_resolution, "n : resolution of 3D checkerboard for 'voxel' signal");
  HH_ARGSP(rotate_s3d, "file.s3d : rotate 'normal' signal by view (snapped to axes)");
  HH_ARGSP_O(texture_size, "n : resolution of the square texture image");
  HH_ARGSP_O(supersample, "n : n * n samples per texel (1 for point sampling)");
  HH_ARGSP_O(filter, "name : supersample filter, e.g. projection or cubic");
  HH_ARGSP_O(unit_normals, "bool : unit-normal signal (set by -signal; override after)");
  HH_ARGSP_O(sphere_domain, "name : uv sphere domain: tetra, octa, octaflat, or cube");
  HH_ARGSP_O(feather_texture, "bool : blend across image discontinuities of sphere_domain");
  HH_ARGSP_O(fill_gutters, "bool : fill unneeded texels (else transparent black)");
  HH_ARGSF(sae, ": report the signal approximation error of each texture");
  HH_ARGSP(sae_samples, "n : num of random surface points for -sae");
  HH_ARGSD(write_texture, "image : sample the signal into a texture image");
  HH_ARGSD(evaluate_texture, "image : report the signal approximation error of an existing texture image");
  HH_ARGSC("Examples:");
  HH_ARGSC("  AtlasSample mesh.sphparam.m -sphere_domain octaflat -signal normal -texture_size 4096 \\");
  HH_ARGSC("    -write_texture n.png");
  HH_ARGSC("  AtlasSample bunny.lo.m -signal normal -signal_mesh bunny.atlas.m -texture_size 1024 \\");
  HH_ARGSC("    -write_texture bunny.lo.normal.png");
  HH_ARGSC("  AtlasSample mesh.uv.m -signal texture -texture_file orig.jpg -texture_size 8192 -write_texture rgb.png");
  HH_ARGSC("  AtlasSample simplified.atlas.m -signal texture -signal_mesh orig.obj -texture_file orig.jpg \\");
  HH_ARGSC("    -texture_size 4096 -write_texture simplified.rgb.png");

  const string arg0 = args.num() ? args.peek_string() : "";
  if (ParseArgs::special_arg(arg0)) args.parse(), exit(0);
  mesh_filename = args.num() && (arg0 == "-" || arg0[0] != '-') ? args.get_filename() : "-";
  showff("%s", args.header().c_str());
  {
    HH_TIMER("AtlasSample");
    args.parse();
  }
  hh_clean_up();
  return 0;
}
