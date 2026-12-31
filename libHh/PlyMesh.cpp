// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/PlyMesh.h"

#include <bit>       // bit_cast(), byteswap(), endian
#include <cctype>    // islower(), isxdigit()
#include <charconv>  // to_chars()
#include <cstring>   // memcmp(), memcpy(), memmove()
#include <sstream>

#include "libHh/FileIO.h"
#include "libHh/GMesh.h"  // GMesh::string_update(), for_cstring_key_value_ptr()
#include "libHh/LineWriter.h"
#include "libHh/Map.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMeshOp.h"

namespace hh {

namespace {

// A scalar property type of the PLY format.
enum class PlyType : uint8_t { int8, uint8, int16, uint16, int32, uint32, float32, float64 };

PlyType ply_type(const string& name, const string& line) {
  if (name == "char" || name == "int8") return PlyType::int8;
  if (name == "uchar" || name == "uint8") return PlyType::uint8;
  if (name == "short" || name == "int16") return PlyType::int16;
  if (name == "ushort" || name == "uint16") return PlyType::uint16;
  if (name == "int" || name == "int32") return PlyType::int32;
  if (name == "uint" || name == "uint32") return PlyType::uint32;
  if (name == "float" || name == "float32") return PlyType::float32;
  if (name == "double" || name == "float64") return PlyType::float64;
  assertnever("ply: unrecognized property type '" + name + "' in '" + line + "'");
}

int type_size(PlyType type) {
  switch (type) {
    case PlyType::int8:
    case PlyType::uint8: return 1;
    case PlyType::int16:
    case PlyType::uint16: return 2;
    case PlyType::int32:
    case PlyType::uint32:
    case PlyType::float32: return 4;
    case PlyType::float64: return 8;
    default: assertnever("");
  }
}

bool is_float_type(PlyType type) { return type == PlyType::float32 || type == PlyType::float64; }

struct PlyProperty {
  string name;
  PlyType type;
  bool is_list{false};
  PlyType count_type{PlyType::uint8};  // Defined if is_list.
};

struct PlyElement {
  string name;
  int count;
  Array<PlyProperty> properties;
  [[nodiscard]] bool has_list() const {
    return ranges::any_of(properties, [](const PlyProperty& property) { return property.is_list; });
  }
  // The size in bytes of a binary instance; exact if !has_list(), else a lower bound (with empty lists).
  [[nodiscard]] int min_record_size() const {
    int size = 0;
    for (const PlyProperty& property : properties)
      size += type_size(property.is_list ? property.count_type : property.type);
    return size;
  }
  // Returns the index of the scalar property with the given name, or -1.
  [[nodiscard]] int find_scalar(std::string_view property_name) const {
    for_int(i, properties.num()) if (properties[i].name == property_name && !properties[i].is_list) return i;
    return -1;
  }
};

template <typename T> T load_raw(const char* p, bool swap) {
  T value;
  std::memcpy(&value, p, sizeof(T));
  if constexpr (sizeof(T) > 1) {
    if (swap) value = std::byteswap(value);
  }
  return value;
}

double load_value(const char* p, PlyType type, bool swap) {
  switch (type) {
    case PlyType::int8: return load_raw<int8_t>(p, swap);
    case PlyType::uint8: return load_raw<uint8_t>(p, swap);
    case PlyType::int16: return load_raw<int16_t>(p, swap);
    case PlyType::uint16: return load_raw<uint16_t>(p, swap);
    case PlyType::int32: return load_raw<int32_t>(p, swap);
    case PlyType::uint32: return load_raw<uint32_t>(p, swap);
    case PlyType::float32: return std::bit_cast<float>(load_raw<uint32_t>(p, swap));
    case PlyType::float64: return std::bit_cast<double>(load_raw<uint64_t>(p, swap));
    default: assertnever("");
  }
}

// The number of bytes of fixed-size records that are read at once in binary.
constexpr int k_chunk_bytes = 1 << 20;

// Reads the values of the element instances: in ASCII, one line per instance; in binary, through a buffer that is
// refilled with the requested bytes plus at most the minimum size of the instances not yet begun, so that the
// stream is never read beyond the PLY data (which other data may follow).
class PlyValueReader {
 public:
  PlyValueReader(std::istream& is, bool binary, bool big_endian, int64_t min_data_size)
      : _is(is),
        _binary(binary),
        _swap(big_endian != (std::endian::native == std::endian::big)),
        _unbegun_min_size(min_data_size) {}
  [[nodiscard]] bool binary() const { return _binary; }
  [[nodiscard]] bool swap() const { return _swap; }
  // Begin n instances of the element, which are read in binary through a single read_bytes().
  void begin_instances(const PlyElement& element, int n) {
    _unbegun_min_size -= int64_t{n} * element.min_record_size();
    ASSERTX(_unbegun_min_size >= 0);
  }
  // Begin instance i of the element; in ASCII, read its line.
  void begin_instance(const PlyElement& element, int i) {
    begin_instances(element, 1);
    if (_binary) return;
    for (;;) {
      if (!my_getline(_is, _line, false))
        assertnever(sform("ply: premature end of file in %s %d", element.name.c_str(), i));
      _s = _line.c_str();
      skip_spaces();
      if (*_s) break;  // Blank lines are ignored.
    }
  }
  // In ASCII, check that the line of the instance has no more values.
  void end_instance() {
    if (_binary) return;
    skip_spaces();
    if (*_s) assertnever("ply: too many values on line '" + _line + "'");
  }
  double read(PlyType type) {
    if (_binary) return load_value(read_bytes(type_size(type)), type, _swap);
    skip_spaces();
    if (!*_s) assertnever("ply: too few values on line '" + _line + "'");
    const char* const end = _line.data() + _line.size();
    double value;
    bool ok;
    if (type == PlyType::float32) {  // Parse a float directly (rather than through a double) for correct rounding.
      float fvalue;
      ok = real_from_chars(_s, end, fvalue);
      value = fvalue;
    } else {
      ok = real_from_chars(_s, end, value);
    }
    if (!ok) assertnever("ply: cannot parse a value in line '" + _line + "'");
    return value;
  }
  // Read count values of the given type, calling f(value) on each.
  void read_values(PlyType type, int count, const auto& f) {
    if (_binary) {
      const int size = type_size(type);
      const char* p = read_bytes(assert_narrow_cast<int>(int64_t{count} * size));
      for_int(k, count) {
        f(load_value(p, type, _swap));
        p += size;
      }
    } else {
      for_int(k, count) f(read(type));
    }
  }
  void skip(PlyType type, int count) {
    if (_binary) {
      (void)read_bytes(assert_narrow_cast<int>(int64_t{count} * type_size(type)));
    } else {
      for_int(k, count) { (void)read(type); }
    }
  }
  // Read the count of a list property.
  int read_count(PlyType type) {
    const double value = read(type);
    if (!(value >= 0. && value <= 1e9 && value == floor(value)))
      assertnever(sform("ply: invalid list count %g", value));
    return int(value);
  }
  // In binary, returns a pointer to the next n bytes, valid until the next read.
  const char* read_bytes(int n) {
    if (_end - _pos < n) refill(n);
    ASSERTX(_end - _pos >= n);
    const char* p = _buf.data() + _pos;
    _pos += n;
    return p;
  }

 private:
  std::istream& _is;
  bool _binary;
  bool _swap;
  string _line;  // ASCII.
  const char* _s{nullptr};
  Array<char> _buf;  // Binary; the bytes [_pos, _end) are not yet consumed.
  int _pos{0};
  int _end{0};
  int64_t _unbegun_min_size;  // A lower bound on the size of the binary data of the instances not yet begun.
  void skip_spaces() {
    while (*_s == ' ' || *_s == '\t' || *_s == '\r') _s++;
  }
  void refill(int n) {
    const int remaining = _end - _pos;
    if (remaining) std::memmove(_buf.data(), _buf.data() + _pos, remaining);
    _pos = 0;
    _end = remaining;
    const int size = n + int(min(_unbegun_min_size, int64_t{k_chunk_bytes}));
    if (size > _buf.num()) _buf.resize(size);
    _end += int(_is.rdbuf()->sgetn(_buf.data() + _end, size - _end));
    if (_end < n) assertnever("ply: premature end of binary data");
  }
};

// Skip all the instances of an element.
void skip_element(PlyValueReader& reader, const PlyElement& element) {
  if (reader.binary() && !element.has_list()) {
    const int record_size = element.min_record_size();
    const int chunk = max(k_chunk_bytes / max(record_size, 1), 1);
    for (int i = 0; i < element.count; i += chunk) {
      const int n = min(chunk, element.count - i);
      reader.begin_instances(element, n);
      (void)reader.read_bytes(n * record_size);
    }
    return;
  }
  for_int(i, element.count) {
    reader.begin_instance(element, i);
    for (const PlyProperty& property : element.properties) {
      const int count = property.is_list ? reader.read_count(property.count_type) : 1;
      reader.skip(property.type, count);
    }
    reader.end_instance();
  }
}

uint8_t color_component(double value, PlyType type) {
  if (is_float_type(type)) {
    const double scaled = value * 255.;
    return scaled >= 255. ? 255 : scaled > 0. ? uint8_t(scaled + .5) : 0;  // Also maps NaN to 0.
  }
  if (!(value >= 0. && value <= 255.)) assertnever(sform("ply: color value %g is outside [0, 255]", value));
  return uint8_t(value);
}

// The vertex properties that are used.
enum EVertexSlot { k_x, k_y, k_z, k_nx, k_ny, k_nz, k_red, k_green, k_blue, k_alpha, k_u, k_v, k_num_slots };

void read_vertices(PlyValueReader& reader, const PlyElement& element, PlyMesh& ply, Array<string>& ignored) {
  Vec<int, k_num_slots> iprop;  // Index of the property of each slot, or -1.
  fill(iprop, -1);
  // Assign the named properties to the consecutive slots starting at slot0 if all of them are present.
  const auto assign = [&](int slot0, std::initializer_list<const char*> names) {
    for (const char* name : names)
      if (element.find_scalar(name) < 0) return false;
    int slot = slot0;
    for (const char* name : names) iprop[slot++] = element.find_scalar(name);
    return true;
  };
  for (const char* name : {"x", "y", "z"})
    if (element.find_scalar(name) < 0) assertnever(sform("ply: the vertex element lacks a property '%s'", name));
  assertx(assign(k_x, {"x", "y", "z"}));
  const bool has_normals = assign(k_nx, {"nx", "ny", "nz"});
  const bool has_colors = assign(k_red, {"red", "green", "blue"});
  const bool has_alpha = has_colors && assign(k_alpha, {"alpha"});
  const bool has_uvs = assign(k_u, {"s", "t"}) || assign(k_u, {"u", "v"}) || assign(k_u, {"texture_u", "texture_v"});
  for_int(i, element.properties.num()) {
    if (!contains(iprop, i)) ignored.push("vertex property '" + element.properties[i].name + "'");
  }
  Array<int> slot(element.properties.num(), -1);
  for_int(s, k_num_slots) if (iprop[s] >= 0) slot[iprop[s]] = s;
  Vec<PlyType, k_num_slots> slot_type;
  fill(slot_type, PlyType::float32);
  for_int(s, k_num_slots) if (iprop[s] >= 0) slot_type[s] = element.properties[iprop[s]].type;
  const int nv = element.count;
  ply._points.init(nv);
  if (has_normals) ply._normals.init(nv);
  if (has_colors) ply._colors.init(nv);
  if (has_uvs) ply._uvs.init(nv);
  Vec<double, k_num_slots> values;
  fill(values, 0.);
  const auto store = [&](int v) {
    ply._points[v] = convert<float>(values.segment<k_x, 3>());
    if (has_normals) ply._normals[v] = convert<float>(values.segment<k_nx, 3>());
    if (has_colors) {
      Pixel& pixel = ply._colors[v];
      for_int(c, 3) pixel[c] = color_component(values[k_red + c], slot_type[k_red + c]);
      pixel[3] = has_alpha ? color_component(values[k_alpha], slot_type[k_alpha]) : 255;
    }
    if (has_uvs) ply._uvs[v] = convert<float>(values.segment<k_u, 2>());
  };
  if (reader.binary() && !element.has_list()) {  // Fast path: fixed-size records.
    const int record_size = element.min_record_size();
    Vec<int, k_num_slots> offset;
    fill(offset, 0);
    int off = 0;
    for_int(i, element.properties.num()) {
      if (slot[i] >= 0) offset[slot[i]] = off;
      off += type_size(element.properties[i].type);
    }
    Array<int> used_slots;
    for_int(s, k_num_slots) if (iprop[s] >= 0) used_slots.push(s);
    const bool swap = reader.swap();
    const int chunk = max(k_chunk_bytes / max(record_size, 1), 1);
    for (int v0 = 0; v0 < nv; v0 += chunk) {
      const int n = min(chunk, nv - v0);
      reader.begin_instances(element, n);
      const char* record = reader.read_bytes(n * record_size);
      for_int(i, n) {
        for (const int s : used_slots) values[s] = load_value(record + offset[s], slot_type[s], swap);
        store(v0 + i);
        record += record_size;
      }
    }
    return;
  }
  for_int(v, nv) {
    reader.begin_instance(element, v);
    for_int(i, element.properties.num()) {
      const PlyProperty& property = element.properties[i];
      if (property.is_list) {
        const int count = reader.read_count(property.count_type);
        reader.skip(property.type, count);
      } else {
        const double value = reader.read(property.type);
        if (slot[i] >= 0) values[slot[i]] = value;
      }
    }
    reader.end_instance();
    store(v);
  }
}

void read_faces(PlyValueReader& reader, const PlyElement& element, int nv, PlyMesh& ply, Array<string>& ignored) {
  const auto find_list = [&](std::string_view name) {
    for_int(i, element.properties.num()) {
      const PlyProperty& property = element.properties[i];
      if (property.name != name) continue;
      if (!property.is_list) assertnever("ply: face property '" + property.name + "' is not a list");
      return i;
    }
    return -1;
  };
  int iindices = find_list("vertex_indices");
  if (iindices < 0) iindices = find_list("vertex_index");  // A less common spelling.
  if (iindices < 0) assertnever("ply: the face element lacks a list 'vertex_indices'");
  const int itexcoord = find_list("texcoord");
  // The indices of the color properties (red, green, blue, alpha), if the first three are present.
  Vec4<int> icolor;
  for_int(c, 4) icolor[c] = element.find_scalar(V("red", "green", "blue", "alpha")[c]);
  const bool has_colors = icolor[0] >= 0 && icolor[1] >= 0 && icolor[2] >= 0;
  if (!has_colors) fill(icolor, -1);
  if (has_colors && ply.num_faces()) assertnever("ply: face colors after other faces");
  for_int(i, element.properties.num()) {
    if (i != iindices && i != itexcoord && !contains(icolor, i))
      ignored.push("face property '" + element.properties[i].name + "'");
  }
  const int nf = element.count;
  const int f0 = ply.num_faces();
  ply._face_start.reserve(f0 + nf + 1);
  ply._face_vertices.reserve(ply._face_vertices.num() + int(min(int64_t{nf} * 3, int64_t{1} << 30)));
  Array<float> texcoords;
  if (has_colors) ply._face_colors.init(nf, Pixel(0, 0, 0, 255));
  int num_small_faces = 0;
  for_int(f, nf) {
    reader.begin_instance(element, f);
    int nfv = 0;
    texcoords.clear();
    for_int(i, element.properties.num()) {
      const PlyProperty& property = element.properties[i];
      const int count = property.is_list ? reader.read_count(property.count_type) : 1;
      if (i == iindices) {
        nfv = count;
        reader.read_values(property.type, count, [&](double value) {
          if (!(value >= 0. && value < nv && value == floor(value)))
            assertnever(sform("ply: face %d has an invalid vertex index %.17g (the number of vertices is %d)", f0 + f,
                              value, nv));
          ply._face_vertices.push(int(value));
        });
      } else if (i == itexcoord) {
        reader.read_values(property.type, count, [&](double value) { texcoords.push(float(value)); });
      } else if (const std::optional<int> c = find_index(icolor, i)) {
        ply._face_colors[f][*c] = color_component(reader.read(property.type), property.type);
      } else {
        reader.skip(property.type, count);
      }
    }
    reader.end_instance();
    if (nfv < 3) num_small_faces++;
    ply._face_start.push(ply._face_vertices.num());
    if (itexcoord >= 0) {
      if (f0) assertnever("ply: a face list texcoord after other faces");
      if (texcoords.num() != 2 * nfv)
        assertnever(sform("ply: face %d has %d texcoord values for its %d vertices", f, texcoords.num(), nfv));
      for_int(k, nfv) ply._corner_uvs.push(Uv(texcoords[2 * k + 0], texcoords[2 * k + 1]));
    }
  }
  if (num_small_faces) {
    Warning("ply: face has fewer than 3 vertices");
    showdf("(ply: %d faces have fewer than 3 vertices)\n", num_small_faces);
  }
}

// Read the triangle strips of the element "tristrips" (its list "vertex_indices", in which each index -1 starts a
// new strip) as triangle faces, omitting the degenerate ones; triangle k of a strip is (k, k + 1, k + 2) if k is
// even, and (k + 1, k, k + 2) if k is odd, so that the triangles have consistent orientations.
void read_tristrips(PlyValueReader& reader, const PlyElement& element, int nv, PlyMesh& ply, Array<string>& ignored) {
  int iindices = -1;
  for_int(i, element.properties.num()) {
    const PlyProperty& property = element.properties[i];
    if (property.name == "vertex_indices" && property.is_list) {
      iindices = i;
    } else {
      ignored.push("tristrips property '" + property.name + "'");
    }
  }
  if (iindices < 0) assertnever("ply: the tristrips element lacks a list 'vertex_indices'");
  if (ply._corner_uvs.num()) assertnever("ply: tristrips after faces with texcoord");
  Array<int> strip;
  const auto end_strip = [&] { strip.init(0); };
  for_int(i, element.count) {
    reader.begin_instance(element, i);
    for_int(k, element.properties.num()) {
      const PlyProperty& property = element.properties[k];
      const int count = property.is_list ? reader.read_count(property.count_type) : 1;
      if (k != iindices) {
        reader.skip(property.type, count);
        continue;
      }
      reader.read_values(property.type, count, [&](double value) {
        if (value == -1. || value == 4294967295.) return end_strip();  // (The latter if read as unsigned.)
        if (!(value >= 0. && value < nv && value == floor(value))) {
          assertnever(
              sform("ply: tristrips has an invalid vertex index %.17g (the number of vertices is %d)", value, nv));
        }
        strip.push(int(value));
        const int n = strip.num();
        if (n < 3) return;
        const int v0 = strip[n - 3], v1 = strip[n - 2], v2 = strip[n - 1];
        if (v0 == v1 || v1 == v2 || v2 == v0) return;
        const bool odd = (n - 3) % 2 != 0;
        for (const int v : {odd ? v1 : v0, odd ? v0 : v1, v2}) ply._face_vertices.push(v);
        ply._face_start.push(ply._face_vertices.num());
      });
    }
    reader.end_instance();
    end_strip();
  }
}

// Read all instances of an element that has only scalar properties, calling f(i, k, value) for property k of
// instance i.
void read_scalar_element(PlyValueReader& reader, const PlyElement& element, const auto& f) {
  if (element.has_list()) assertnever("ply: element '" + element.name + "' has a list property");
  const int np = element.properties.num();
  if (reader.binary()) {
    const int record_size = element.min_record_size();
    Array<int> offset(np);
    int off = 0;
    for_int(k, np) {
      offset[k] = off;
      off += type_size(element.properties[k].type);
    }
    const bool swap = reader.swap();
    const int chunk = max(k_chunk_bytes / max(record_size, 1), 1);
    for (int i0 = 0; i0 < element.count; i0 += chunk) {
      const int n = min(chunk, element.count - i0);
      reader.begin_instances(element, n);
      const char* record = reader.read_bytes(n * record_size);
      for_int(i, n) {
        for_int(k, np) f(i0 + i, k, load_value(record + offset[k], element.properties[k].type, swap));
        record += record_size;
      }
    }
    return;
  }
  for_int(i, element.count) {
    reader.begin_instance(element, i);
    for_int(k, np) f(i, k, reader.read(element.properties[k].type));
    reader.end_instance();
  }
}

// The family of a "<family>_<key>" element name with a nonempty key.
enum class EKeyFamily { none, wedge, edge, face };

[[nodiscard]] EKeyFamily key_family(std::string_view name) {
  for (auto [prefix, family] : {std::pair{"wedge_", EKeyFamily::wedge}, std::pair{"edge_", EKeyFamily::edge},
                                std::pair{"face_", EKeyFamily::face}}) {
    if (name.starts_with(prefix) && name.size() > std::string_view(prefix).size()) return family;
  }
  return EKeyFamily::none;
}

// Returns the value as a nonnegative integer less than bound, or dies.
int checked_index(double value, int bound, const char* what) {
  if (!(value >= 0. && value < bound && value == floor(value)))
    assertnever(sform("ply: invalid %s %.17g (the bound is %d)", what, value, bound));
  return int(value);
}

// If the element is a "wedge_<key>", "edge_<key>", or "face_<key>" element in one of the two recognized forms (see
// PlyMesh.h), returns the number of components of its values (0 for a flag), else -1.
[[nodiscard]] int key_dim(const PlyElement& element) {
  const auto& properties = element.properties;
  if (properties.num() == 1 && properties[0].name == "flag" && !properties[0].is_list &&
      properties[0].type == PlyType::uint8)
    return 0;
  if (properties.empty()) return -1;
  for_int(k, properties.num()) {
    if (properties[k].name != sform("c%d", k) || properties[k].is_list || !is_float_type(properties[k].type))
      return -1;
  }
  return properties.num();
}

}  // namespace

int PlyMesh::num_mesh_vertices() const {
  if (_wedge_vertex.empty()) return _points.num();
  int nv = 0;
  for (const int v : _wedge_vertex) nv = max(nv, v + 1);
  return nv;
}

void PlyMesh::Key::append_to(string& s, int i) const {
  LineWriter lw;
  if (dim == 0) {
    if (!values[i]) return;
    lw << name;
  } else {
    const CArrayView<float> vals = values.segment(i * dim, dim);
    if (ranges::all_of(vals, [](float value) { return std::isnan(value); })) return;  // An absent attribute.
    lw << name << '=';
    if (dim > 1) lw << '(';
    for_int(c, dim) {
      if (c) lw << ' ';
      lw << vals[c];
    }
    if (dim > 1) lw << ')';
  }
  if (s != "") s += ' ';
  s += lw.view();
}

string PlyMesh::face_string(int f) const {
  const int matid = face_matid(f);
  string s = matid < _materials.num() ? _materials[matid] : "";
  for (const Key& key : _face_keys) key.append_to(s, f);
  if (_face_colors.num()) {
    const Pixel& pixel = _face_colors[f];
    if (s != "") s += ' ';
    s += sform("rgb=(%.3f %.3f %.3f)", pixel[0] / 255.f, pixel[1] / 255.f, pixel[2] / 255.f);
  }
  return s;
}

string PlyMesh::edge_string(int i) const {
  string s;
  for (const Key& key : _edge_keys) key.append_to(s, i);
  return s;
}

bool PlyMesh::Key::has_value(int i) const {
  if (dim == 0) return values[i] != 0.f;
  const CArrayView<float> vals = values.segment(i * dim, dim);
  return !ranges::all_of(vals, [](float value) { return std::isnan(value); });
}

namespace {

// Returns the number of instances of the element (wedges, faces, or edges).
int num_instances(const PlyMesh& ply, PlyMesh::EElement element) {
  switch (element) {
    case PlyMesh::EElement::wedge: return ply._points.num();
    case PlyMesh::EElement::face: return ply.num_faces();
    case PlyMesh::EElement::edge: return ply._edge_vertices.num();
    default: assertnever("");
  }
}

// The dimension of the attribute stored in a dedicated array of the element, or 0 if there is none.
int dedicated_dim(PlyMesh::EElement element, std::string_view name) {
  if (element == PlyMesh::EElement::wedge) return name == "normal" || name == "rgb" ? 3 : name == "uv" ? 2 : 0;
  if (element == PlyMesh::EElement::face) return name == "rgb" ? 3 : 0;
  return 0;
}

// The value in [0, 1] of a color component, as written with 3 decimals by GMesh::from_ply() and
// PlyMesh::face_string().
float color_value(uint8_t component) {
  static const Vec<float, 256> table = [] {
    Vec<float, 256> result;
    for_int(i, 256) {
      const string s = sform("%.3f", i / 255.f);
      const char* p = s.c_str();
      result[i] = float_from_chars(p);
    }
    return result;
  }();
  return table[component];
}

// The 8-bit color component of a value in [0, 1], as in GMesh::to_ply().
uint8_t quantized_color(float value) { return uint8_t(clamp(value, 0.f, 1.f) * 255.f + .5f); }

// Parse a numeric attribute value (empty for a flag, a number, or a parenthesized list of numbers) into values.
// Returns false if it is not numeric.
[[nodiscard]] bool parse_numeric_value(std::string_view value, Array<float>& values) {
  values.init(0);
  if (value == "") return true;
  const bool is_vector = value.size() >= 2 && value.front() == '(' && value.back() == ')';
  if (is_vector) value = value.substr(1, value.size() - 2);
  const char* s = value.data();
  const char* const end = s + value.size();
  for (;;) {
    while (s < end && (*s == ' ' || *s == '\t')) s++;
    if (s == end) break;
    float f;
    if (!real_from_chars(s, end, f)) return false;
    values.push(f);
  }
  return values.num() == 1 || (is_vector && values.num());
}

// The attributes of a sequence of instances (e.g., the vertices of a text mesh file), which are parsed from the
// strings of the instances into one column of values per key.
class KeyColumns {
 public:
  static constexpr int k_invalid = -1;
  struct Column {
    string name;
    int dim;              // As in PlyMesh::Key, or k_invalid if some value is non-numeric or has another dimension.
    Array<float> values;  // As in PlyMesh::Key, but the last instances may be omitted if they lack the attribute.
    [[nodiscard]] int stride() const { return max(dim, 1); }
    // Resize the values to those of the first n instances.
    void resize(int n) {
      const int old_num = values.num();
      values.resize(n * stride());
      for_intL(i, old_num, values.num()) values[i] = dim ? NAN : 0.f;
    }
    void invalidate() { dim = k_invalid, values.clear(); }
  };
  // If a key is repeated within a string, either its last value is used, or the key is invalid.
  explicit KeyColumns(bool allow_repeats) : _allow_repeats(allow_repeats) {}
  // Append an instance with the attributes "key=value key ..." of the string, or none if it is nullptr.  If wid is
  // not nullptr, the value of the key "wid" is instead stored in *wid, because a float cannot represent every int.
  void push(const char* str, int* wid = nullptr) {
    for_cstring_key_value_ptr(str, [&](const char* kb, int kl, const char* vb, int vl) {
      const std::string_view name(kb, kl), value(vb, vl);
      const int dim = parse_numeric_value(value, _values) ? _values.num() : k_invalid;
      if (wid && dim == 1 && name == "wid") {
        *wid = to_int(string(value));
        return false;
      }
      Column& column = find(name, dim);
      if (column.dim == k_invalid) return false;
      const bool is_repeated = column.values.num() > _num * column.stride();
      if (dim != column.dim || (is_repeated && !_allow_repeats)) {
        column.invalidate();
        return false;
      }
      column.resize(_num);
      if (dim) {
        column.values.push_array(_values);
      } else {
        column.values.push(1.f);
      }
      return false;
    });
    _num++;
  }
  // Append the instances of another object.
  void append(const KeyColumns& other) {
    for (const Column& other_column : other._columns) {
      if (other_column.dim != k_invalid && other_column.values.empty()) continue;
      Column& column = find(other_column.name, other_column.dim);
      if (column.dim == k_invalid) continue;
      if (column.dim != other_column.dim) {
        column.invalidate();
        continue;
      }
      column.resize(_num);
      column.values.push_array(other_column.values);
    }
    _num += other._num;
  }
  // Remove the instances but keep the columns, to reuse their memory.
  void clear() {
    for (Column& column : _columns) column.values.init(0);
    _num = 0;
  }
  // Make instance order[i] the new instance i.
  void reorder(CArrayView<int> order) {
    for (Column& column : _columns) {
      if (column.dim == k_invalid) continue;
      column.resize(_num);
      const int stride = column.stride();
      Array<float> values(order.num() * stride);
      for_int(i, order.num()) for_int(c, stride) values[i * stride + c] = column.values[order[i] * stride + c];
      column.values = std::move(values);
    }
    _num = order.num();
  }
  // Returns the columns, each with the values of all the instances if valid, leaving the object unusable.
  [[nodiscard]] Array<Column> release() {
    for (Column& column : _columns)
      if (column.dim != k_invalid) column.resize(_num);
    return std::move(_columns);
  }

 private:
  bool _allow_repeats;
  int _num{0};
  Array<Column> _columns;  // In order of first use; there are few, so a linear search is fast.
  Array<float> _values;    // Temporary storage.
  // Returns the column of the key, creating it with the given dimension if it is new.
  [[nodiscard]] Column& find(std::string_view name, int dim) {
    for (Column& column : _columns)
      if (column.name == name) return column;
    _columns.push(Column{string(name), dim, {}});
    return _columns.last();
  }
};

// Report the keys that are omitted because they are invalid.
void report_dropped_keys(CArrayView<string> names) {
  if (names.empty()) return;
  Warning("m: keys that are non-numeric or have varying dimensions are dropped");
  string s;
  for (const string& name : names) s += (s == "" ? "" : " ") + name;
  showdf("m: dropping the keys: %s\n", s.c_str());
}

}  // namespace

Array<string> PlyMesh::attribute_names(EElement element) const {
  Array<string> names;
  if (element == EElement::wedge) {
    if (_normals.num()) names.push("normal");
    if (_colors.num()) names.push("rgb");
    if (_uvs.num() || _corner_uvs.num()) names.push("uv");
  }
  if (element == EElement::face && _face_colors.num()) names.push("rgb");
  const Array<Key>& keys = element == EElement::wedge  ? _wedge_keys
                           : element == EElement::face ? _face_keys
                                                       : _edge_keys;
  const int n = num_instances(*this, element);
  for (const Key& key : keys)
    if (ranges::any_of(range(n), [&](int i) { return key.has_value(i); })) names.push(key.name);
  if (element == EElement::face) {
    // The materials used by some face (all the faces have material 0 if _face_matids is empty).
    Array<bool> used(_materials.num(), false);
    if (_face_matids.empty()) {
      if (num_faces() && _materials.num()) used[0] = true;
    } else {
      for (const int matid : _face_matids) used[matid] = true;
    }
    for_int(matid, _materials.num()) {
      if (!used[matid]) continue;
      for_cstring_key_value_ptr(_materials[matid].c_str(), [&](const char* kb, int kl, const char*, int) {
        names.push(string(kb, kl));
        return false;
      });
    }
  }
  sort(names);
  names.resize(narrow_cast<int>(std::unique(names.begin(), names.end()) - names.begin()));
  return names;
}

std::optional<PlyMesh::Key> PlyMesh::get_attribute(EElement element, std::string_view name) const {
  const int n = num_instances(*this, element);
  const auto from_array = [&](int dim, const auto& get_component) {
    Array<float> values(n * dim);
    for_int(i, n) for_int(c, dim) values[i * dim + c] = get_component(i, c);
    return Key{string(name), dim, std::move(values)};
  };
  if (element == EElement::wedge) {
    if (name == "uv" && _corner_uvs.num()) assertnever("PlyMesh: the uv values are per face corner, not per wedge");
    if (name == "normal" && _normals.num()) return from_array(3, [&](int i, int c) { return _normals[i][c]; });
    if (name == "rgb" && _colors.num()) return from_array(3, [&](int i, int c) { return color_value(_colors[i][c]); });
    if (name == "uv" && _uvs.num()) return from_array(2, [&](int i, int c) { return _uvs[i][c]; });
  }
  if (element == EElement::face && name == "rgb" && _face_colors.num())
    return from_array(3, [&](int i, int c) { return color_value(_face_colors[i][c]); });
  const Array<Key>& keys = element == EElement::wedge  ? _wedge_keys
                           : element == EElement::face ? _face_keys
                                                       : _edge_keys;
  for (const Key& key : keys)
    if (key.name == name) return key;
  return {};
}

void PlyMesh::set_attribute(EElement element, Key key) {
  const int n = num_instances(*this, element);
  assertx(key.name != "" && key.dim >= 0 && key.values.num() == n * max(key.dim, 1));
  remove_attribute(element, key.name);
  const auto has_value = [&](int i) { return key.has_value(i); };
  if (!ranges::any_of(range(n), has_value)) return;
  const int dim = dedicated_dim(element, key.name);
  if (dim && key.dim == dim && ranges::all_of(range(n), has_value)) {
    const auto value = [&](int i, int c) { return key.values[i * dim + c]; };
    if (element == EElement::face) {
      _face_colors.init(n);
      for_int(i, n) _face_colors[i] =
          Pixel(quantized_color(value(i, 0)), quantized_color(value(i, 1)), quantized_color(value(i, 2)), 255);
    } else if (key.name == "normal") {
      _normals.init(n);
      for_int(i, n) _normals[i] = key.values.segment<3>(i * 3);
    } else if (key.name == "rgb") {
      _colors.init(n);
      for_int(i, n) {
        _colors[i] =
            Pixel(quantized_color(value(i, 0)), quantized_color(value(i, 1)), quantized_color(value(i, 2)), 255);
      }
    } else {
      _uvs.init(n);
      for_int(i, n) _uvs[i] = key.values.segment<2>(i * 2);
    }
    return;
  }
  Array<Key>& keys = element == EElement::wedge ? _wedge_keys : element == EElement::face ? _face_keys : _edge_keys;
  keys.push(std::move(key));
}

void PlyMesh::remove_attribute(EElement element, std::string_view name) {
  if (element == EElement::wedge) {
    if (name == "normal") _normals.init(0);
    if (name == "rgb") _colors.init(0);
    if (name == "uv") _uvs.init(0), _corner_uvs.init(0);
  }
  if (element == EElement::face) {
    if (name == "rgb") _face_colors.init(0);
    const string sname(name);
    for (string& material : _materials)
      if (GMesh::string_has_key(material.c_str(), sname.c_str()))
        material = GMesh::string_update(material, sname.c_str(), nullptr);
  }
  Array<Key>& keys = element == EElement::wedge ? _wedge_keys : element == EElement::face ? _face_keys : _edge_keys;
  for (int i = keys.num() - 1; i >= 0; i--)
    if (keys[i].name == name) keys.erase(i, 1);
}

void PlyMesh::copy_attribute(EElement element, std::string_view old_name, std::string_view new_name) {
  if (old_name == new_name) return;
  const std::optional<Key> key = get_attribute(element, old_name);
  // The values of old_name within the material strings.
  Array<std::optional<string>> material_values;
  if (element == EElement::face) {
    const string sold(old_name);
    for (const string& material : _materials) {
      string str;
      const char* s = GMesh::string_key(str, material.c_str(), sold.c_str());
      material_values.push(s ? std::optional<string>(s) : std::nullopt);
    }
  }
  remove_attribute(element, new_name);
  if (key) {
    Key new_key = *key;
    new_key.name = new_name;
    set_attribute(element, std::move(new_key));
  }
  const string snew(new_name);
  for_int(matid, material_values.num()) if (material_values[matid]) _materials[matid] =
      GMesh::string_update(_materials[matid], snew.c_str(), material_values[matid]->c_str());
}

void PlyMesh::assign_attribute(EElement element, std::string_view name, std::string_view value) {
  Array<float> values;
  const bool is_numeric = parse_numeric_value(value, values);
  if (element == EElement::face && (!is_numeric || (_face_keys.empty() && _face_colors.empty()))) {
    remove_attribute(element, name);
    if (_materials.empty()) _materials.push("");
    const string sname(name), svalue(value);
    for (string& material : _materials) material = GMesh::string_update(material, sname.c_str(), svalue.c_str());
    return;
  }
  if (!is_numeric)
    assertnever("ply: the value '" + string(value) + "' of attribute '" + string(name) + "' is not numeric");
  const int n = num_instances(*this, element);
  const int dim = values.num();
  Key key{string(name), dim, Array<float>(n * max(dim, 1))};
  for_int(i, n) {
    if (dim == 0) {
      key.values[i] = 1.f;
    } else {
      for_int(c, dim) key.values[i * dim + c] = values[c];
    }
  }
  set_attribute(element, std::move(key));
}

void PlyMesh::split_materials() {
  const int nm = _materials.num(), nf = num_faces();
  if (!nm || !nf) return;
  Array<bool> used(nm, false);
  for_int(f, nf) if (const int matid = face_matid(f); matid < nm) used[matid] = true;
  KeyColumns key_columns(false);
  for_int(matid, nm) key_columns.push(used[matid] ? _materials[matid].c_str() : nullptr);
  Array<string> moved_names;
  for (const KeyColumns::Column& column : key_columns.release()) {
    const string& name = column.name;
    if (column.dim == KeyColumns::k_invalid) continue;
    if (name == "matid" || is_reserved_face_key(name)) continue;
    if (name == "rgb" && _face_colors.num()) continue;
    if (ranges::any_of(_face_keys, [&](const Key& key) { return key.name == name; })) continue;
    moved_names.push(name);
    const int stride = column.stride();
    Key key{name, column.dim, Array<float>(nf * stride, column.dim ? NAN : 0.f)};
    for_int(f, nf) {
      const int matid = face_matid(f);
      if (matid < nm) for_int(c, stride) key.values[f * stride + c] = column.values[matid * stride + c];
    }
    _face_keys.push(std::move(key));
  }
  if (moved_names.empty()) return;
  for (string& material : _materials) {
    string rest;
    for_cstring_key_value_ptr(material.c_str(), [&](const char* kb, int kl, const char* vb, int vl) {
      if (ranges::any_of(moved_names, [&](const string& name) { return name == std::string_view(kb, kl); }))
        return false;
      if (rest != "") rest += ' ';
      rest += std::string_view(kb, vl ? vb + vl - kb : kl);
      return false;
    });
    material = std::move(rest);
  }
}

Array<string> read_ply_header(std::istream& is) {
  Array<string> lines;
  string line;
  for (;;) {
    if (!my_getline(is, line, false))
      assertnever(lines.empty() ? "ply: the file is empty" : "ply: premature end of file in the header");
    while (!line.empty() && (line.back() == ' ' || line.back() == '\t' || line.back() == '\r')) line.pop_back();
    if (lines.empty() && line != "ply") assertnever("ply: the file starts with '" + line + "' rather than 'ply'");
    lines.push(line);
    if (line == "end_header") break;
  }
  return lines;
}

PlyMesh PlyMesh::read_ply_body(std::istream& is, CArrayView<string> header_lines) {
  if (header_lines.empty() || header_lines[0] != "ply") assertnever("ply: the header does not start with 'ply'");
  PlyMesh ply;
  ply._face_start.init(1, 0);
  string format;
  Array<PlyElement> elements;
  for (const string& line : header_lines.slice(1)) {
    std::istringstream iss(line);
    string keyword;
    iss >> keyword;
    if (keyword == "format") {
      if (!(iss >> format)) assertnever("ply: bad line '" + line + "'");
    } else if (keyword == "element") {
      PlyElement element;
      if (!(iss >> element.name >> element.count) || element.count < 0) assertnever("ply: bad line '" + line + "'");
      elements.push(std::move(element));
    } else if (keyword == "property") {
      if (elements.empty()) assertnever("ply: property before any element in '" + line + "'");
      PlyProperty property;
      string type;
      iss >> type;
      if (type == "list") {
        string count_type, item_type;
        iss >> count_type >> item_type;
        property.is_list = true;
        property.count_type = ply_type(count_type, line);
        property.type = ply_type(item_type, line);
      } else {
        property.type = ply_type(type, line);
      }
      if (!(iss >> property.name)) assertnever("ply: bad line '" + line + "'");
      elements.last().properties.push(std::move(property));
    } else if (keyword == "end_header") {
      break;
    } else if (keyword == "comment") {
      const std::string_view rest = std::string_view(line).substr(min(line.size(), size_t{8}));  // After "comment ".
      if (rest.starts_with("material ")) {
        std::istringstream iss2{string(rest.substr(9))};
        int matid;
        if (!(iss2 >> matid) || matid < 0 || matid >= 65536) assertnever("ply: bad line '" + line + "'");
        if (iss2.peek() == ' ') iss2.get();
        string material;
        std::getline(iss2, material);
        if (matid >= ply._materials.num()) ply._materials.resize(matid + 1);
        ply._materials[matid] = material;
      } else {
        ply._comments.push(string(rest));
      }
    } else if (keyword != "obj_info" && keyword != "") {
      assertnever("ply: unrecognized header line '" + line + "'");
    }
  }
  bool binary = false, big_endian = false;
  if (format == "binary_little_endian") {
    binary = true;
  } else if (format == "binary_big_endian") {
    binary = true;
    big_endian = true;
  } else if (format != "ascii") {
    assertnever(format == "" ? "ply: the header lacks a format line" : "ply: unrecognized format '" + format + "'");
  }
  int ivertex = -1, iface = -1, iedge = -1;
  for_int(i, elements.num()) {
    for (auto [name, index] : {std::pair{"vertex", &ivertex}, std::pair{"face", &iface}, std::pair{"edge", &iedge}}) {
      if (elements[i].name != name) continue;
      if (*index >= 0) assertnever("ply: more than one element '" + elements[i].name + "'");
      *index = i;
    }
  }
  if (ivertex < 0) assertnever("ply: the header lacks a vertex element");
  const int nv = elements[ivertex].count;
  // The edge element is used if it has the scalar properties vertex1 and vertex2 (and no list).
  if (iedge >= 0 && (elements[iedge].has_list() || elements[iedge].find_scalar("vertex1") < 0 ||
                     elements[iedge].find_scalar("vertex2") < 0))
    iedge = -1;
  Array<string> ignored;
  int64_t min_data_size = 0;
  for (const PlyElement& element : elements) min_data_size += int64_t{element.count} * element.min_record_size();
  PlyValueReader reader(is, binary, big_endian, min_data_size);
  for_int(i, elements.num()) {
    const PlyElement& element = elements[i];
    const auto check_count = [&](int count) {
      if (element.count != count) {
        assertnever(
            sform("ply: element '%s' has %d instances rather than %d", element.name.c_str(), element.count, count));
      }
    };
    if (i == ivertex) {
      read_vertices(reader, element, ply, ignored);
    } else if (i == iface) {
      read_faces(reader, element, nv, ply, ignored);
    } else if (i == iedge) {
      const int iv1 = element.find_scalar("vertex1"), iv2 = element.find_scalar("vertex2");
      for_int(k, element.properties.num()) {
        if (k != iv1 && k != iv2) ignored.push("edge property '" + element.properties[k].name + "'");
      }
      ply._edge_vertices.init(element.count);
      read_scalar_element(reader, element, [&](int e, int k, double value) {
        if (k == iv1 || k == iv2) ply._edge_vertices[e][k == iv1 ? 0 : 1] = checked_index(value, nv, "edge vertex");
      });
    } else if (element.name == "tristrips") {
      read_tristrips(reader, element, nv, ply, ignored);
    } else if (element.name == "wedge_vertex" && element.properties.num() == 1 &&
               element.properties[0].name == "vertex") {
      check_count(nv);
      ply._wedge_vertex.init(nv);
      read_scalar_element(reader, element, [&](int w, int, double value) {
        ply._wedge_vertex[w] = checked_index(value, nv, "wedge vertex");
      });
    } else if (element.name == "face_material" && element.properties.num() == 1 &&
               element.properties[0].name == "matid") {
      if (iface < 0) assertnever("ply: element face_material without a face element");
      check_count(elements[iface].count);
      ply._face_matids.init(element.count);
      read_scalar_element(reader, element, [&](int f, int, double value) {
        ply._face_matids[f] = checked_index(value, 65536, "face matid");
      });
    } else if ((element.name == "vertex_label" || element.name == "face_label") && element.properties.num() == 1 &&
               element.properties[0].name == "label") {
      Array<int>& labels = element.name == "vertex_label" ? ply._vertex_labels : ply._face_labels;
      labels.init(element.count);
      read_scalar_element(reader, element, [&](int k, int, double value) {
        labels[k] = checked_index(value, std::numeric_limits<int>::max(), "label");
      });
    } else if (element.name == "vertex_id" || element.name == "face_id") {
      assertnever("ply: the element '" + element.name + "' (with 1-based ids) is obsolete; recreate the file");
    } else if (const int dim = key_dim(element); dim >= 0 && key_family(element.name) != EKeyFamily::none) {
      const EKeyFamily family = key_family(element.name);
      const string family_name = family == EKeyFamily::wedge ? "wedge" : family == EKeyFamily::edge ? "edge" : "face";
      const int family_index = family == EKeyFamily::wedge ? ivertex : family == EKeyFamily::edge ? iedge : iface;
      if (family_index < 0)
        assertnever("ply: element '" + element.name + "' without a usable " + family_name + " element");
      check_count(elements[family_index].count);
      Array<PlyMesh::Key>& keys = family == EKeyFamily::wedge  ? ply._wedge_keys
                                  : family == EKeyFamily::edge ? ply._edge_keys
                                                               : ply._face_keys;
      keys.push(PlyMesh::Key{element.name.substr(family_name.size() + 1), dim, {}});
      PlyMesh::Key& key = keys.last();
      const int stride = max(dim, 1);
      key.values.init(element.count * stride);
      read_scalar_element(reader, element, [&](int w, int k, double value) {
        key.values[w * stride + k] = dim ? float(value) : value ? 1.f : 0.f;
      });
    } else {
      ignored.push("element '" + element.name + "'");
      skip_element(reader, element);
    }
  }
  if (ply._face_matids.num() && ply._face_matids.num() != ply.num_faces())
    assertnever("ply: element face_material together with tristrips");
  if ((ply._face_keys.num() || ply._face_colors.num()) && elements[iface].count != ply.num_faces())
    assertnever("ply: face colors or face keys together with tristrips");
  if (ply._face_labels.num() && ply._face_labels.num() != ply.num_faces())
    assertnever("ply: element face_label has the wrong number of instances");
  if (ply._vertex_labels.num() && ply._vertex_labels.num() != ply.num_mesh_vertices())
    assertnever("ply: element vertex_label has the wrong number of instances");
  if (ply._face_matids.num()) {
    const int max_matid = max(ply._face_matids);
    if (max_matid >= ply._materials.num()) ply._materials.resize(max_matid + 1);
  }
  if (!ignored.empty()) {
    string s;
    for (const string& item : ignored) s += (s == "" ? "" : ", ") + item;
    showdf("ply: ignoring %s\n", s.c_str());
  }
  return ply;
}

PlyMesh PlyMesh::read_ply(std::istream& is) {
  const Array<string> header_lines = read_ply_header(is);
  return read_ply_body(is, header_lines);
}

bool PlyMesh::is_reserved_face_key(std::string_view name) {
  return name == "material" || name == "label" || name == "id";
}

bool is_obj_line(std::string_view line) {
  if (line.starts_with("#MRGB ")) return true;  // ZBrush vertex colors, which precede the vertices.
  const size_t end = line.find_first_of(" \t");
  const std::string_view token = line.substr(0, end);
  if (token == "o") {  // Unless it is the object line "o 1 1 0" of an a3d/mesh stream.
    std::istringstream iss{string(line.substr(1))};
    int i1, i2, i3;
    string rest;
    if (iss >> i1 >> i2 >> i3 && !(iss >> rest)) return false;
  }
  for (const char* keyword : {"v", "vt", "vn", "vp", "f", "l", "g", "s", "o", "usemtl", "mtllib"})
    if (token == keyword) return true;
  return false;
}

PlyMesh PlyMesh::read_obj(std::istream& is) {
  constexpr int k_no_smoothing = 0, k_default_smoothing = 1;  // Smoothing is "on" by default.
  Map<string, int> smoothing_ids;
  smoothing_ids.enter("off", k_no_smoothing);
  smoothing_ids.enter("1", k_default_smoothing);
  int smoothing = k_default_smoothing;
  Array<int> face_smoothing;
  string groups = "default", material = "nomaterial";
  Map<string, int> matid_of_string;
  int matid = -1;  // The index of the current material and groups, or -1 if not yet known.
  Array<Point> points;
  Array<Uv> uvs;
  Array<Vector> normals, colors;
  // The attributes that are given per vertex (rather than per face corner), because at the first face after the
  // vertex, there are as many of them as vertices.
  struct VertexInfo {
    int first_wedge{-1};  // The wedges of a vertex form a linked list.
    bool has_uv, has_normal, has_color;
  };
  Array<VertexInfo> vertex_infos;  // Only for the vertices that precede some face; the others are omitted.
  struct Wedge {
    int vertex;
    int uv, normal;  // Indices, or -1 if absent.
    int next;        // The next wedge of the same vertex, or -1.
  };
  Array<Wedge> wedges;
  PlyMesh ply;
  ply._face_start.push(0);
  const auto more_values = [](const char*& s) {  // Skips whitespace and returns true if a value follows.
    while (*s == ' ' || *s == '\t' || *s == '\r') s++;
    return *s != '\0';
  };
  const auto rest_of_line = [](const char* s) {  // Without any trailing whitespace.
    string str = s;
    while (str != "" && (str.back() == ' ' || str.back() == '\t' || str.back() == '\r')) str.pop_back();
    return str;
  };
  const auto hex_color = [](const char* s) {  // Parses "rrggbb".
    Vector rgb;
    for_int(c, 3) rgb[c] = float(std::stoi(string(s, 6).substr(size_t{2} * c, 2), nullptr, 16)) / 255.f;
    return rgb;
  };
  const auto parse_index = [](const char*& s, int n, const string& line) {  // Returns a 0-based index.
    const int i = int_from_chars(s);
    if (i == 0 || i > n || i < -n) assertnever("obj: index out of range in line '" + line + "'");
    return i > 0 ? i - 1 : n + i;  // A negative index is relative to the end.
  };
  const auto find_wedge = [&](int v, int uv, int normal) {
    int& first_wedge = vertex_infos[v].first_wedge;
    for (int w = first_wedge; w >= 0; w = wedges[w].next)
      if (wedges[w].uv == uv && wedges[w].normal == normal) return w;
    wedges.push(Wedge{v, uv, normal, first_wedge});
    first_wedge = wedges.num() - 1;
    return first_wedge;
  };
  bool seen_data = false;
  int num_ignored = 0;
  for (string line; my_getline(is, line, false);) {
    if (!seen_data) {
      const size_t i = line.find_first_not_of(" \t\r");
      if (i == string::npos || (line[i] == '#' && !line.starts_with("#MRGB "))) continue;
      seen_data = true;
      if (!is_obj_line(line)) assertnever("obj: the file starts with '" + line + "', unlike a Wavefront OBJ file");
    }
    const char* const s0 = line.c_str();
    if (const char* s = after_prefix(s0, "v ")) {
      const Point p = vec_from_chars<3>(s);
      points.push(p);
      if (!more_values(s)) continue;
      if (*s == '#') {  // The color format of Phil Dench's ply2obj: "#rrggbb".
        colors.push(hex_color(s + 1));
        continue;
      }
      Array<float> values;
      while (more_values(s)) values.push(float_from_chars(s));
      const int n = values.num();
      if (n == 3 || n == 4) {  // Colors "r g b", possibly after the weight w.
        colors.push(Vector(values[n - 3], values[n - 2], values[n - 1]));
      } else if (n != 1) {  // A lone value is the weight w, which is ignored.
        assertnever("obj: cannot parse line '" + line + "'");
      }
    } else if (const char* svt = after_prefix(s0, "vt ")) {
      const Uv uv = vec_from_chars<2>(svt);  // An optional third coordinate is ignored.
      uvs.push(uv);
    } else if (const char* svn = after_prefix(s0, "vn ")) {
      const Vector normal = vec_from_chars<3>(svn);
      normals.push(normal);
    } else if (const char* sf = after_prefix(s0, "f ")) {
      const int nv = points.num();
      const bool vertex_uvs = uvs.num() == nv, vertex_normals = normals.num() == nv;
      while (vertex_infos.num() < nv) vertex_infos.push({-1, vertex_uvs, vertex_normals, colors.num() == nv});
      while (more_values(sf)) {
        const int v = parse_index(sf, nv, line);
        int uv = vertex_infos[v].has_uv ? v : -1, normal = vertex_infos[v].has_normal ? v : -1;
        const auto at_value = [&] { return *sf != '/' && *sf != ' ' && *sf != '\t' && *sf != '\r' && *sf; };
        if (*sf == '/') {
          sf++;
          if (at_value()) {
            uv = parse_index(sf, uvs.num(), line);
            if (vertex_uvs && uv != v)
              assertnever("obj: per-vertex texture coordinate index differs in line '" + line + "'");
          }
          if (*sf == '/') {
            sf++;
            if (at_value()) {
              normal = parse_index(sf, normals.num(), line);
              if (vertex_normals && normal != v)
                assertnever("obj: per-vertex normal index differs in line '" + line + "'");
            }
          }
        }
        ply._face_vertices.push(find_wedge(v, uv, normal));
      }
      ply._face_start.push(ply._face_vertices.num());
      if (matid < 0) {
        const string str = sform(R"(mat="%s" groups="%s")", material.c_str(), groups.c_str());
        bool is_new;
        matid = matid_of_string.enter(str, matid_of_string.num(), is_new);
        if (is_new) ply._materials.push(str);
      }
      ply._face_matids.push(matid);
      face_smoothing.push(smoothing);
    } else if (line == "s" || line.starts_with("s ")) {
      string name = rest_of_line(s0 + min(line.size(), size_t{2}));
      if (name == "") name = "1";
      if (name == "0") name = "off";
      bool is_new;
      smoothing = smoothing_ids.enter(name, smoothing_ids.num(), is_new);
    } else if (line == "g" || line.starts_with("g ")) {
      groups = rest_of_line(s0 + min(line.size(), size_t{2}));
      if (groups == "") groups = "default";
      matid = -1;
    } else if (const char* smtl = after_prefix(s0, "usemtl ")) {
      material = rest_of_line(smtl);
      matid = -1;
    } else if (const char* smrgb = after_prefix(s0, "#MRGB ")) {  // ZBrush colors: MMRRGGBB per vertex (MM is a mask).
      for (; std::isxdigit(static_cast<unsigned char>(smrgb[0])) && strlen(smrgb) >= 8; smrgb += 8)
        colors.push(hex_color(smrgb + 2));
    } else {
      const size_t i = line.find_first_not_of(" \t\r");
      if (i == string::npos || line[i] == '#') continue;  // A blank line or a comment.
      if (GMesh::recognize_line(line)) assertnever("obj: unexpected mesh line '" + line + "'");
      // Lines "mtllib" (whose material colors are not read), "o", "l", "vp", etc. are ignored.
      num_ignored++;
    }
  }
  if (!seen_data) assertnever("obj: the file is empty");
  showdf("obj: vertices v=%d vt=%d vn=%d vrgb=%d, faces=%d\n", points.num(), uvs.num(), normals.num(), colors.num(),
         ply.num_faces());
  if (num_ignored) showdf("obj: ignored %d lines (e.g., mtllib, o, l)\n", num_ignored);
  // Each vertex without any face also gets a wedge.
  for_int(v, vertex_infos.num()) {
    const VertexInfo& info = vertex_infos[v];
    if (info.first_wedge < 0) (void)find_wedge(v, info.has_uv ? v : -1, info.has_normal ? v : -1);
  }
  const int nw = wedges.num();
  ply._wedge_vertex = transformed(wedges, [](const Wedge& wedge) { return wedge.vertex; });
  ply._points = transformed(wedges, [&](const Wedge& wedge) { return points[wedge.vertex]; });
  points.clear();
  // Set an attribute, given the index of its value for each wedge (or -1).
  const auto set_wedge_attribute = [&](const char* name, int n, const auto& values, auto index_of) {
    if (values.empty()) return;
    PlyMesh::Key key{name, n, Array<float>(nw * n)};
    for_int(w, nw) {
      const int i = index_of(wedges[w]);
      for_int(c, n) key.values[w * n + c] = i >= 0 ? values[i][c] : NAN;
    }
    ply.set_attribute(PlyMesh::EElement::wedge, std::move(key));
  };
  set_wedge_attribute("uv", 2, uvs, [](const Wedge& wedge) { return wedge.uv; });
  set_wedge_attribute("normal", 3, normals, [](const Wedge& wedge) { return wedge.normal; });
  set_wedge_attribute("rgb", 3, colors,
                      [&](const Wedge& wedge) { return vertex_infos[wedge.vertex].has_color ? wedge.vertex : -1; });
  // Without normals, the edges between faces of different smoothing groups (or with smoothing off) are sharp.
  if (normals.empty() && ranges::any_of(face_smoothing, [](int sg) { return sg != k_default_smoothing; })) {
    ply.ensure_face_labels();
    remove_illegal_elements(ply);  // (The remaining faces keep their ids.)
    const PlyAdjacency adj(ply);
    for_int(k, adj.num_corners()) {
      const int k2 = adj.opp(k);
      if (k2 < k) continue;  // Consider each interior edge once.
      const int sg1 = face_smoothing[ply._face_labels[adj.face(k)]];
      const int sg2 = face_smoothing[ply._face_labels[adj.face(k2)]];
      if (sg1 == k_no_smoothing || sg1 != sg2)
        ply._edge_vertices.push(V(ply._face_vertices[k], ply._face_vertices[adj.next(k)]));
    }
    const int ne = ply._edge_vertices.num();
    if (ne) ply._edge_keys.push(PlyMesh::Key{"sharp", 0, Array<float>(ne, 1.f)});
    showdf("obj: %d sharp edges\n", ne);
  }
  return ply;
}

namespace {

// The content of a text mesh file, or of a part of it, with its elements in the order of the lines.
struct MeshText {
  Array<int> vertex_ids;
  Array<Point> points;
  KeyColumns vertex_keys{true};
  Array<int> vertex_wids;      // The value of the key "wid" of each vertex, or 0 if it is absent.
  Array<int> face_ids;         // Zero if the face gets the next available id.
  Array<int> face_start{0};    // As in PlyMesh.
  Array<int> face_vertex_ids;  // The vertex ids of all the faces, concatenated.
  Array<int> face_matids;      // The string of each face, as an index into materials.
  Array<string> materials;     // Mostly distinct; see find_matid().
  Map<string, int> matid_of_string;
  Array<Vec2<int>> corners;  // The vertex id and the face id of each corner string.
  KeyColumns corner_keys{true};
  Array<int> corner_wids;  // The value of the key "wid" of each corner string, or 0 if it is absent.
  Array<Vec2<int>> edges;  // The two vertex ids of each edge string.
  KeyColumns edge_keys{false};

  // Parse the complete lines in the range [s, end) of a buffer, modifying it.
  void parse(char* s, char* end) {
    while (s < end) {
      char* eol = static_cast<char*>(std::memchr(s, '\n', end - s));
      *eol = '\0';
      if (eol > s && eol[-1] == '\r') eol[-1] = '\0';
      parse_line(s);
      s = eol + 1;
    }
  }

  // Append the content of the next part of the file.
  void append(const MeshText& part) {
    vertex_ids.push_array(part.vertex_ids);
    points.push_array(part.points);
    vertex_keys.append(part.vertex_keys);
    vertex_wids.push_array(part.vertex_wids);
    face_ids.push_array(part.face_ids);
    const int offset = face_vertex_ids.num();
    for (const int k : part.face_start.slice(1, part.face_start.num())) face_start.push(offset + k);
    face_vertex_ids.push_array(part.face_vertex_ids);
    const Array<int> new_matids = transformed(part.materials, [&](const string& s) { return find_matid(s); });
    for (const int matid : part.face_matids) face_matids.push(new_matids[matid]);
    corners.push_array(part.corners);
    corner_keys.append(part.corner_keys);
    corner_wids.push_array(part.corner_wids);
    edges.push_array(part.edges);
    edge_keys.append(part.edge_keys);
  }

  // Remove the content but keep the memory for the next part.
  void clear() {
    for (Array<int>* array : {&vertex_ids, &vertex_wids, &face_ids, &face_vertex_ids, &face_matids, &corner_wids})
      array->init(0);
    face_start.init(1);
    for (Array<Vec2<int>>* array : {&corners, &edges}) array->init(0);
    for (KeyColumns* keys : {&vertex_keys, &corner_keys, &edge_keys}) keys->clear();
    points.init(0);
    materials.init(0);
    matid_of_string.clear();
  }

 private:
  [[noreturn]] static void fail(const char* line) { assertnever("m: cannot parse line '" + string(line) + "'"); }

  static void skip_spaces(const char*& s) {
    while (*s == ' ' || *s == '\t') s++;
  }

  // Returns the string within the braces following s in the line, or nullptr if s has only trailing whitespace.
  // It null-terminates the string in place.
  static const char* get_braced_string(char* line, const char* s) {
    skip_spaces(s);
    if (!*s) return nullptr;
    char* close = *s == '{' ? std::strchr(line + (s - line), '}') : nullptr;
    if (!close) fail(line);
    *close = '\0';
    return s + 1;
  }

  // Returns the index in materials of the string, adding it if it is new.
  [[nodiscard]] int find_matid(const string& s) {
    // If there are many strings (e.g., a different color for each face), a map of all of them would take much
    // memory, so the later ones may be duplicated.
    constexpr int k_max_map_size = 10'000;
    bool is_new;
    if (matid_of_string.num() < k_max_map_size) {
      const int matid = matid_of_string.enter(s, materials.num(), is_new);
      if (!is_new) return matid;
    } else if (const int* matid = matid_of_string.find_ptr(s)) {
      return *matid;
    }
    materials.push(s);
    return materials.num() - 1;
  }

  void parse_line(char* line) {
    if (line[0] == '#' || line[0] == '\0') return;
    if (const char* s = after_prefix(line, "Vertex ")) {
      vertex_ids.push(int_from_chars(s));
      points.push(vec_from_chars<3>(s));
      int wid = 0;
      vertex_keys.push(get_braced_string(line, s), &wid);
      vertex_wids.push(wid);
    } else if (const char* sf = after_prefix(line, "Face ")) {
      face_ids.push(int_from_chars(sf));
      for (;;) {
        skip_spaces(sf);
        if (*sf == '\0' || *sf == '{') break;
        face_vertex_ids.push(int_from_chars(sf));
      }
      face_start.push(face_vertex_ids.num());
      const char* str = get_braced_string(line, sf);
      if (!str) str = "";
      const bool same_as_last = face_matids.num() && materials[face_matids.last()] == str;
      face_matids.push(same_as_last ? int(face_matids.last()) : find_matid(str));
    } else if (const char* sc = after_prefix(line, "Corner ")) {
      const int vertex_id = int_from_chars(sc), face_id = int_from_chars(sc);
      const char* str = get_braced_string(line, sc);
      if (!str) fail(line);
      corners.push(V(vertex_id, face_id));
      int wid = 0;
      corner_keys.push(str, &wid);
      corner_wids.push(wid);
    } else if (const char* se = after_prefix(line, "Edge ")) {
      const int vertex_id1 = int_from_chars(se), vertex_id2 = int_from_chars(se);
      const char* str = get_braced_string(line, se);
      if (!str) return;
      edges.push(V(vertex_id1, vertex_id2));
      edge_keys.push(str);
    } else if (GMesh::recognize_line(line)) {
      assertnever("m: use 'Filtermesh' to apply the edits of the mesh, such as '" + string(line) + "'");
    } else {
      const char* rest = line;
      skip_spaces(rest);
      if (*rest && Warning("m: ignoring unrecognized lines")) showdf("m: ignoring line '%s'\n", line);
    }
  }
};

// Parse a text mesh file in parallel, reading it in blocks to limit the memory.
MeshText read_mesh_text(std::istream& is) {
  constexpr int k_block_size = 1 << 25;  // 32 MiB.
  // There are more parts than threads, to balance the load, because some parts take longer to parse than others.
  const int num_parts = get_max_threads() * 4;
  MeshText text;
  Array<MeshText> parts(num_parts);  // The parts of the current block.
  Array<char> buffer(k_block_size);
  int size = 0;  // The number of characters in the buffer.
  for (bool at_end = false; !at_end;) {
    if (size == buffer.num()) buffer.resize(assert_narrow_cast<int>(int64_t{size} * 2));  // It has a very long line.
    while (!at_end && size < buffer.num()) {
      const int n = int(is.rdbuf()->sgetn(buffer.data() + size, buffer.num() - size));
      if (n > 0) {
        size += n;
      } else {
        at_end = true;
        if (size && buffer[size - 1] != '\n') buffer[size++] = '\n';
      }
    }
    // Each part starts at the beginning of a line.
    int end = size;
    while (end > 0 && buffer[end - 1] != '\n') end--;
    Array<int> starts(num_parts + 1);
    for_int(i, num_parts + 1) {
      int start = int(int64_t{end} * i / num_parts);
      while (start > 0 && start < end && buffer[start - 1] != '\n') start++;
      starts[i] = start;
    }
    const uint64_t cycles_per_part = uint64_t(end / num_parts) * 10;
    parallel_for({.cycles_per_elem = cycles_per_part}, range(num_parts), [&](const int i) {
      parts[i].clear();
      parts[i].parse(buffer.data() + starts[i], buffer.data() + starts[i + 1]);
    });
    for (const MeshText& part : parts) text.append(part);
    std::memmove(buffer.data(), buffer.data() + end, size - end);
    size -= end;
  }
  return text;
}

// Returns the order of the elements by increasing id, or an empty array if they already have this order.  The ids
// must be positive and distinct.
Array<int> order_by_id(CArrayView<int> ids, const char* element) {
  Array<int> order;
  if (!ranges::is_sorted(ids)) {
    order = Array<int>(range(ids.num()));
    sort(order, [&](int i1, int i2) { return ids[i1] < ids[i2]; });
  }
  int previous_id = 0;
  for_int(i, ids.num()) {
    const int id = ids[order.num() ? order[i] : i];
    if (id <= 0) assertnever(sform("m: %s id %d is not positive", element, id));
    if (id == previous_id) assertnever(sform("m: %s %d is defined twice", element, id));
    previous_id = id;
  }
  return order;
}

void order_vertices_by_id(MeshText& text) {
  const Array<int> order = order_by_id(text.vertex_ids, "Vertex");
  if (order.empty()) return;
  const auto reorder = [&](auto& array) { array = transformed(order, [&](int i) { return array[i]; }); };
  reorder(text.vertex_ids);
  reorder(text.points);
  reorder(text.vertex_wids);
  text.vertex_keys.reorder(order);
}

void order_faces_by_id(MeshText& text) {
  int max_id = 0;
  for (int& id : text.face_ids) {
    if (id == 0) id = max_id + 1;
    max_id = max(max_id, id);
  }
  const Array<int> order = order_by_id(text.face_ids, "Face");
  if (order.empty()) return;
  const auto reorder = [&](auto& array) { array = transformed(order, [&](int i) { return array[i]; }); };
  reorder(text.face_ids);
  reorder(text.face_matids);
  Array<int> start{0}, vertex_ids;
  vertex_ids.reserve(text.face_vertex_ids.num());
  for (const int f : order) {
    vertex_ids.push_array(text.face_vertex_ids.slice(text.face_start[f], text.face_start[f + 1]));
    start.push(vertex_ids.num());
  }
  text.face_start = std::move(start);
  text.face_vertex_ids = std::move(vertex_ids);
}

// Maps the ids of some elements, which must be increasing, to the indices of the elements.
class IdMap {
 public:
  explicit IdMap(CArrayView<int> ids) : _num(ids.num()) {
    if (are_consecutive(ids)) return;  // Then no array is needed.
    _index_of_id.init(ids.last() + 1, -1);
    for_int(i, ids.num()) _index_of_id[ids[i]] = i;
  }
  // Returns the index of the element with the given id, or -1 if there is none.
  [[nodiscard]] int find(int id) const {
    if (_index_of_id.empty()) return id >= 1 && id <= _num ? id - 1 : -1;
    return id >= 0 && id < _index_of_id.num() ? _index_of_id[id] : -1;
  }
  // Returns true if the increasing ids are 1, 2, ....
  [[nodiscard]] static bool are_consecutive(CArrayView<int> ids) { return ids.empty() || ids.last() == ids.num(); }

 private:
  int _num;
  Array<int> _index_of_id;
};

// Creates the wedges of a mesh ply whose faces refer to vertices, given the strings of the vertices and corners.
class WedgeCreator {
 public:
  // For each corner of the faces, corner_strings gives the index of its string in the text (or -1), or is empty.
  WedgeCreator(MeshText& text, PlyMesh& ply, Array<int> corner_strings)
      : _ply(ply),
        _corner_strings(std::move(corner_strings)),
        _vertex_wids(std::move(text.vertex_wids)),
        _corner_wids(std::move(text.corner_wids)),
        _vertex_points(std::move(text.points)) {
    Array<string> dropped_names;
    for (KeyColumns::Column& column : text.vertex_keys.release())
      _keys.push(WedgeKey{std::move(column.name), column.dim, std::move(column.values), {}});
    for (KeyColumns::Column& column : text.corner_keys.release()) {
      const int i = narrow_cast<int>(ranges::find(_keys, column.name, &WedgeKey::name) - _keys.begin());
      if (i == _keys.num()) {
        _keys.push(WedgeKey{std::move(column.name), column.dim, {}, std::move(column.values)});
      } else if (column.dim != _keys[i].dim) {
        _keys[i].dim = KeyColumns::k_invalid;
      } else {
        _keys[i].corner_values = std::move(column.values);
      }
    }
    for (int i = _keys.num() - 1; i >= 0; i--) {
      if (_keys[i].dim != KeyColumns::k_invalid) continue;
      dropped_names.unshift(_keys[i].name);
      _keys.erase(i, 1);
    }
    report_dropped_keys(dropped_names);
  }

  // Returns true if the wedges are given by the wid keys.
  bool create() {
    const bool any_wids = !ranges::all_of(_vertex_wids, [](int wid) { return wid == 0; }) ||
                          !ranges::all_of(_corner_wids, [](int wid) { return wid == 0; });
    const bool has_wids = any_wids && create_wedges_from_wids();
    _vertex_wids.clear(), _corner_wids.clear();
    if (!has_wids && _corner_strings.num()) create_wedges_from_values();
    // If no wedges were created, each vertex is a wedge.
    set_wedge_attributes();
    return has_wids;
  }

 private:
  // An attribute of the vertices and corners; an array is empty if no vertex or no corner string has the attribute.
  struct WedgeKey {
    string name;
    int dim;
    Array<float> vertex_values;
    Array<float> corner_values;  // For each corner string.
    [[nodiscard]] int stride() const { return max(dim, 1); }
    // Returns the values at a corner of vertex v with the corner string s (or -1), or nullptr if they are absent.
    // A corner string overrides the vertex string.
    [[nodiscard]] const float* find_values(int v, int s) const {
      if (s >= 0 && corner_values.num()) {
        const float* values = &corner_values[s * stride()];
        if (dim ? !std::isnan(values[0]) : values[0] != 0.f) return values;
      }
      return vertex_values.num() ? &vertex_values[v * stride()] : nullptr;
    }
  };
  PlyMesh& _ply;
  Array<int> _corner_strings;
  Array<int> _vertex_wids;
  Array<int> _corner_wids;
  Array<Point> _vertex_points;
  Array<WedgeKey> _keys;
  // Each wedge has the attributes of a vertex and a corner string (or -1).
  Array<int> _wedge_vertex;
  Array<int> _wedge_string;

  [[nodiscard]] int corner_string(int k) const { return _corner_strings.num() ? _corner_strings[k] : -1; }

  // Returns true if the attributes at vertex v are the same with the corner strings s1 and s2.
  [[nodiscard]] bool same_values(int v, int s1, int s2) const {
    if (s1 == s2) return true;
    return ranges::all_of(_keys, [&](const WedgeKey& key) {
      const float* values1 = key.find_values(v, s1);
      const float* values2 = key.find_values(v, s2);
      if (!values1 || !values2) return values1 == values2;
      return values1 == values2 || std::memcmp(values1, values2, key.stride() * sizeof(float)) == 0;
    });
  }

  // Create a wedge for each value of the wid keys, in increasing order, if these are valid (as in GMesh::to_ply()).
  [[nodiscard]] bool create_wedges_from_wids() {
    Array<int>& face_vertices = _ply._face_vertices;
    const int nc = face_vertices.num(), nv = _vertex_points.num();
    if (!nc) return false;
    Array<int> wids(nc);
    parallel_for({.cycles_per_elem = 10}, range(nc), [&](const int k) {
      const int s = corner_string(k);
      wids[k] = s >= 0 && _corner_wids[s] ? _corner_wids[s] : _vertex_wids[face_vertices[k]];
    });
    if (contains(wids, 0)) return false;
    const int min_wid = min(wids);
    // For each wid (minus min_wid), its first corner, or -1 if it is not used.
    Array<int> first_corner(assert_narrow_cast<int>(int64_t{max(wids)} - min_wid + 1), -1);
    for_int(k, nc) {
      int& k0 = first_corner[wids[k] - min_wid];
      if (k0 < 0) k0 = k;
      const int v = face_vertices[k];
      if (face_vertices[k0] != v || !same_values(v, corner_string(k0), corner_string(k))) return false;
    }
    Array<bool> is_isolated(nv, true);
    Array<int> wedge_of_wid(first_corner.num(), -1);
    for_int(i, first_corner.num()) {
      const int k = first_corner[i];
      if (k < 0) continue;
      wedge_of_wid[i] = _wedge_vertex.num();
      _wedge_vertex.push(face_vertices[k]);
      _wedge_string.push(corner_string(k));
      is_isolated[face_vertices[k]] = false;
    }
    for_int(v, nv) if (is_isolated[v]) _wedge_vertex.push(v), _wedge_string.push(-1);
    for_int(k, nc) face_vertices[k] = wedge_of_wid[wids[k] - min_wid];
    return true;
  }

  // Create a wedge for each distinct set of attribute values at each vertex.  Wedge v is the first one of vertex v.
  void create_wedges_from_values() {
    constexpr int k_unassigned = -2;
    const int nv = _vertex_points.num();
    _wedge_vertex = Array<int>(range(nv));
    _wedge_string.init(nv, k_unassigned);
    Array<int> next(nv, -1);  // The wedges of a vertex form a linked list.
    for_int(k, _ply._face_vertices.num()) {
      const int v = _ply._face_vertices[k], s = corner_string(k);
      int w = v;
      if (_wedge_string[w] == k_unassigned) _wedge_string[w] = s;
      while (!same_values(v, _wedge_string[w], s)) {
        if (next[w] < 0) {
          next[w] = _wedge_vertex.num();
          _wedge_vertex.push(v);
          _wedge_string.push(s);
          next.push(-1);
        }
        w = next[w];
      }
      _ply._face_vertices[k] = w;
    }
    for_int(v, nv) if (_wedge_string[v] == k_unassigned) _wedge_string[v] = -1;  // An isolated vertex.
  }

  void set_wedge_attributes() {
    const bool vertices_are_wedges = _wedge_vertex.empty();
    _corner_strings.clear();
    const int nw = _wedge_vertex.num();
    if (vertices_are_wedges) {
      _ply._points = std::move(_vertex_points);
    } else {
      _ply._points = transformed(_wedge_vertex, [&](int v) { return _vertex_points[v]; });
      _vertex_points.clear();
    }
    for (WedgeKey& key : _keys) {
      Array<float> values;
      if (vertices_are_wedges) {
        values = std::move(key.vertex_values);
        if (values.empty()) continue;  // Only some ignored corner strings have the attribute.
      } else {
        const int stride = key.stride();
        values.init(nw * stride);
        parallel_for({.cycles_per_elem = 20}, range(nw), [&](const int w) {
          const float* wedge_values = key.find_values(_wedge_vertex[w], _wedge_string[w]);
          for_int(c, stride) values[w * stride + c] = wedge_values ? wedge_values[c] : key.dim ? NAN : 0.f;
        });
        key.vertex_values.clear(), key.corner_values.clear();
      }
      _ply._wedge_keys.push(PlyMesh::Key{std::move(key.name), key.dim, std::move(values)});
    }
    if (!vertices_are_wedges) _ply._wedge_vertex = std::move(_wedge_vertex);
  }
};

}  // namespace

PlyMesh PlyMesh::read_m(std::istream& is, bool* has_wids) {
  MeshText text = read_mesh_text(is);
  const int nv = text.vertex_ids.num(), nf = text.face_ids.num();
  if (!nv) assertnever("m: the file has no vertices");
  order_vertices_by_id(text);
  order_faces_by_id(text);
  const IdMap vertex_map(text.vertex_ids), face_map(text.face_ids);
  PlyMesh ply;
  ply._face_start = std::move(text.face_start);
  ply._face_vertices = std::move(text.face_vertex_ids);
  parallel_for({.cycles_per_elem = 30}, range(nf), [&](const int f) {
    for_intL(k, ply._face_start[f], ply._face_start[f + 1]) {
      const int id = ply._face_vertices[k], v = vertex_map.find(id);
      if (v < 0) assertnever(sform("m: Face %d refers to undefined vertex %d", text.face_ids[f], id));
      ply._face_vertices[k] = v;
    }
  });
  if (!(text.materials.num() == 1 && text.materials[0] == "")) ply._materials = std::move(text.materials);
  if (ply._materials.num() > 1) ply._face_matids = std::move(text.face_matids);
  text.face_matids.clear(), text.matid_of_string.clear();
  // The string of each corner of the faces; if there are several, the last one replaces the others.
  Array<int> corner_strings;
  if (text.corners.num()) {
    corner_strings.init(ply._face_vertices.num(), -1);
    for_int(i, text.corners.num()) {
      const auto [vertex_id, face_id] = text.corners[i];
      const int v = vertex_map.find(vertex_id), f = face_map.find(face_id);
      if (v < 0) {
        Warning("Corner vertex does not exist");
      } else if (f < 0) {
        Warning("Corner face does not exist");
      } else {
        const auto corners = range(ply._face_start[f], ply._face_start[f + 1]);
        const auto it = ranges::find_if(corners, [&](int k) { return ply._face_vertices[k] == v; });
        if (it == corners.end())
          assertnever(sform("m: Corner %d %d: the face does not contain the vertex", vertex_id, face_id));
        corner_strings[*it] = i;
      }
    }
    text.corners.clear();
  }
  const bool wids_are_valid = WedgeCreator(text, ply, std::move(corner_strings)).create();
  if (has_wids) *has_wids = wids_are_valid;
  if (text.edges.num()) {
    Array<int> some_wedge(nv);
    for_int(w, ply._points.num()) some_wedge[ply.mesh_vertex(w)] = w;
    Array<bool> is_undefined(text.edges.num(), false);
    for_int(i, text.edges.num()) {
      const Vec2<int> vertices = transformed(text.edges[i], [&](int id) { return vertex_map.find(id); });
      is_undefined[i] = vertices[0] < 0 || vertices[1] < 0;
      if (is_undefined[i]) Warning("Edge vertex does not exist");
      ply._edge_vertices.push(is_undefined[i] ? V(0, 0) : V(some_wedge[vertices[0]], some_wedge[vertices[1]]));
    }
    Array<string> dropped_names;
    for (KeyColumns::Column& column : text.edge_keys.release()) {
      if (column.dim == KeyColumns::k_invalid) {
        dropped_names.push(column.name);
      } else {
        ply._edge_keys.push(PlyMesh::Key{std::move(column.name), column.dim, std::move(column.values)});
      }
    }
    report_dropped_keys(dropped_names);
    ply.remove_edges(is_undefined);
  }
  const auto labels_from_ids = [](CArrayView<int> ids) {
    return IdMap::are_consecutive(ids) ? Array<int>{} : transformed(ids, [](int id) { return id - 1; });
  };
  ply._vertex_labels = labels_from_ids(text.vertex_ids);
  ply._face_labels = labels_from_ids(text.face_ids);
  return ply;
}

PlyMesh PlyMesh::read_mesh(const string& filename) {
  RFile fi(filename);
  if (fi().peek() == 'p') return read_ply(fi());
  bool is_obj = filename.ends_with(".obj") || filename.ends_with(".obj.gz");
  if (!is_obj) {  // Recognize an OBJ file with another name: unlike in a .m file, its lines start in lowercase.
    for (string line; fi().peek() == '#' || fi().peek() == '\n';) assertx(my_getline(fi(), line, false));
    is_obj = std::islower(fi().peek()) != 0;
  }
  if (is_obj) {
    PlyMesh ply = read_obj(fi());
    canonicalize(ply, false);
    return ply;
  }
  bool has_wids = false;
  PlyMesh ply = read_m(fi(), &has_wids);
  remove_illegal_elements(ply);
  canonicalize(ply, has_wids);
  return ply;
}

namespace {

// Writes the values of the PLY body, in binary big-endian (through a buffer) or in ASCII (one line per instance).
class PlyValueWriter {
 public:
  PlyValueWriter(std::ostream& os, bool binary) : _os(os), _binary(binary) {}
  ~PlyValueWriter() { flush(); }
  void flush() {
    _os.write(_buf.data(), std::streamsize(_buf.size()));
    _buf.clear();
  }
  PlyValueWriter(const PlyValueWriter&) = delete;
  PlyValueWriter& operator=(const PlyValueWriter&) = delete;
  void put(float value) {
    if (_binary) return put_raw(std::bit_cast<uint32_t>(value));
    separate();
    char buf[32];
    _buf.append(buf, std::to_chars(buf, buf + sizeof(buf), value).ptr);  // The shortest exact representation.
  }
  template <typename T> void put_int(T value) {
    static_assert(std::is_integral_v<T>);
    if (_binary) return put_raw(value);
    separate();
    char buf[32];
    _buf.append(buf, std::to_chars(buf, buf + sizeof(buf), value).ptr);
  }
  void end_instance() {
    if (!_binary) _buf += '\n', _at_line_start = true;
    if (_buf.size() >= k_flush_size) flush();
  }

 private:
  static constexpr size_t k_flush_size = 1 << 20;
  std::ostream& _os;
  bool _binary;
  bool _at_line_start{true};
  string _buf;
  void separate() {
    if (!_at_line_start) _buf += ' ';
    _at_line_start = false;
  }
  template <typename T> void put_raw(T value) {
    if constexpr (sizeof(T) > 1 && std::endian::native != std::endian::big) value = std::byteswap(value);
    char bytes[sizeof(T)];
    std::memcpy(bytes, &value, sizeof(T));
    _buf.append(bytes, sizeof(T));
  }
};

}  // namespace

Array<string> ply_header_comments(CArrayView<string> header_lines) {
  Array<string> lines;
  for (const string& line : header_lines) {
    if (line.starts_with("obj_info ")) {
      lines.push(line);
    } else if (line.starts_with("comment ")) {
      const std::string_view rest = std::string_view(line).substr(8);
      if (rest != "" && !rest.starts_with("material ")) lines.push(string(rest));
    }
  }
  return lines;
}

// ** Modification of the elements.

void PlyMesh::ensure_wedge_vertex() {
  if (_wedge_vertex.empty()) _wedge_vertex = Array<int>(range(_points.num()));
}

void PlyMesh::ensure_vertex_labels() {
  if (_vertex_labels.empty()) _vertex_labels = Array<int>(range(num_mesh_vertices()));
}

void PlyMesh::ensure_face_labels() {
  if (_face_labels.empty()) _face_labels = Array<int>(range(num_faces()));
}

int PlyMesh::max_vertex_label() const { return _vertex_labels.num() ? max(_vertex_labels) : num_mesh_vertices() - 1; }

int PlyMesh::max_face_label() const { return _face_labels.num() ? max(_face_labels) : num_faces() - 1; }

void PlyMesh::remove_faces(CArrayView<bool> remove) {
  const int nf = num_faces();
  assertx(remove.num() == nf);
  if (!contains(remove, true)) return;
  ensure_face_labels();
  Array<int> new_face_vertices, new_face_start{0};
  Array<int> kept;
  for_int(f, nf) {
    if (remove[f]) continue;
    kept.push(f);
    new_face_vertices.push_array(face(f));
    new_face_start.push(new_face_vertices.num());
  }
  _face_vertices = std::move(new_face_vertices);
  _face_start = std::move(new_face_start);
  const auto gather = [&](auto& array) {
    if (array.num()) array = transformed(kept, [&](int f) { return array[f]; });
  };
  gather(_face_matids);
  gather(_face_labels);
  gather(_face_colors);
  for (Key& key : _face_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int f : kept) values.push_array(key.values.segment(f * stride, stride));
    key.values = std::move(values);
  }
}

void PlyMesh::remove_edges(CArrayView<bool> remove) {
  if (!contains(remove, true)) return;
  Array<int> kept;
  for_int(i, remove.num()) if (!remove[i]) kept.push(i);
  _edge_vertices = transformed(kept, [&](int i) { return _edge_vertices[i]; });
  for (Key& key : _edge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values;
    for (const int i : kept) values.push_array(key.values.segment(i * stride, stride));
    key.values = std::move(values);
  }
}

void PlyMesh::replace_wedges(CArrayView<int> source, CArrayView<int> corner_wedge) {
  ensure_wedge_vertex();
  const int nv = num_mesh_vertices();
  const Array<Vec2<int>> edges = transformed(
      _edge_vertices, [&](const Vec2<int>& edge) { return V(_wedge_vertex[edge[0]], _wedge_vertex[edge[1]]); });
  const auto gather = [&](auto& array) {
    if (array.num()) array = transformed(source, [&](int w) { return array[w]; });
  };
  gather(_points);
  gather(_normals);
  gather(_colors);
  gather(_uvs);
  gather(_wedge_vertex);
  for (Key& key : _wedge_keys) {
    const int stride = max(key.dim, 1);
    Array<float> values(source.num() * stride);
    for_int(i, source.num()) for_int(c, stride) values[i * stride + c] = key.values[source[i] * stride + c];
    key.values = std::move(values);
  }
  for_int(k, _face_vertices.num()) {
    _face_vertices[k] = corner_wedge[k];
    assertx(corner_wedge[k] >= 0);
  }
  Array<int> first_wedge(nv, -1);
  for_int(w, _points.num()) {
    int& fw = first_wedge[_wedge_vertex[w]];
    if (fw < 0) fw = w;
  }
  Array<bool> remove_edge(edges.num(), false);
  for_int(i, edges.num()) {
    for_int(j, 2) _edge_vertices[i][j] = first_wedge[edges[i][j]];
    remove_edge[i] = _edge_vertices[i][0] < 0 || _edge_vertices[i][1] < 0;
  }
  remove_edges(remove_edge);
}

void PlyMesh::select_wedges(CArrayView<int> kept) {
  Array<int> new_index(_points.num(), -1);
  for_int(i, kept.num()) new_index[kept[i]] = i;
  replace_wedges(kept, transformed(_face_vertices, [&](int w) { return new_index[w]; }));
}

void PlyMesh::remove_vertices(CArrayView<bool> remove) {
  if (!contains(remove, true)) return;
  ensure_wedge_vertex();
  ensure_vertex_labels();
  const int nv = num_mesh_vertices();
  Array<int> kept;
  for_int(w, _points.num()) if (!remove[_wedge_vertex[w]]) kept.push(w);
  select_wedges(kept);
  Array<int> new_vertex(nv, -1), new_vertex_labels;
  for_int(v, nv) {
    if (remove[v]) continue;
    new_vertex[v] = new_vertex_labels.num();
    new_vertex_labels.push(_vertex_labels[v]);
  }
  for (int& v : _wedge_vertex) v = new_vertex[v];
  _vertex_labels = std::move(new_vertex_labels);
}

int PlyMesh::append_wedge_copy(int w, int v) {
  ensure_wedge_vertex();
  const int neww = _points.num();
  _points.push(Point(_points[w]));
  if (_normals.num()) _normals.push(Vector(_normals[w]));
  if (_colors.num()) _colors.push(Pixel(_colors[w]));
  if (_uvs.num()) _uvs.push(Uv(_uvs[w]));
  _wedge_vertex.push(v);
  for (Key& key : _wedge_keys) {
    const int stride = max(key.dim, 1);
    for_int(c, stride) key.values.push(float(key.values[w * stride + c]));
  }
  return neww;
}

bool PlyMesh::same_wedge_attributes(int w1, int w2) const {
  const auto same = [](const auto& a, const auto& b) {
    for_int(c, a.num()) if (std::bit_cast<uint32_t>(a[c]) != std::bit_cast<uint32_t>(b[c])) return false;
    return true;
  };
  if (_normals.num() && !same(_normals[w1], _normals[w2])) return false;
  if (_colors.num() && _colors[w1].head<3>() != _colors[w2].head<3>()) return false;
  if (_uvs.num() && !same(_uvs[w1], _uvs[w2])) return false;
  for (const Key& key : _wedge_keys) {
    const int stride = max(key.dim, 1);
    if (std::memcmp(&key.values[w1 * stride], &key.values[w2 * stride], stride * sizeof(float)) != 0) return false;
  }
  return true;
}

void PlyMesh::check_wedges() const {
  Array<int> first_wedge(num_mesh_vertices(), -1);
  for_int(w, _points.num()) {
    const int v = mesh_vertex(w);
    int& fw = first_wedge[v];
    if (fw < 0) fw = w;
    if (_points[w] != _points[fw])
      assertnever(sform("ply: the wedges %d and %d of vertex %d have different positions", fw, w, v));
  }
  for_int(v, first_wedge.num()) if (first_wedge[v] < 0) assertnever(sform("ply: vertex %d has no wedges", v));
}

bool PlyMesh::set_corner_attribute(Key key) {
  const int stride = max(key.dim, 1), nw = _points.num();
  assertx(key.values.num() == _face_vertices.num() * stride);
  ensure_wedge_vertex();
  Key wedge_key{key.name, key.dim, Array<float>(nw * stride, key.dim ? NAN : 0.f)};
  if (std::optional<Key> previous = get_attribute(EElement::wedge, key.name); previous && previous->dim == key.dim)
    wedge_key.values = std::move(previous->values);
  remove_attribute(EElement::wedge, key.name);
  const auto same_value = [&](int w, int k) {  // Comparing the bits, as in same_wedge_attributes().
    return std::memcmp(&wedge_key.values[w * stride], &key.values[k * stride], stride * sizeof(float)) == 0;
  };
  // The copies of a wedge form a linked list, starting from the wedge itself.
  constexpr int k_last = -1, k_no_corner = -2;  // The latter if no corner has yet assigned the value of the wedge.
  Array<int> next_copy(nw, k_no_corner);
  for_int(k, _face_vertices.num()) {
    int w = _face_vertices[k];
    if (next_copy[w] == k_no_corner) {
      next_copy[w] = k_last;
      wedge_key.values.segment(w * stride, stride).assign(key.values.segment(k * stride, stride));
      continue;
    }
    while (!same_value(w, k) && next_copy[w] != k_last) w = next_copy[w];
    if (!same_value(w, k)) {
      const int neww = append_wedge_copy(w, _wedge_vertex[w]);
      wedge_key.values.push_array(key.values.segment(k * stride, stride));
      next_copy[w] = neww;
      next_copy.push(k_last);
      w = neww;
    }
    _face_vertices[k] = w;
  }
  set_attribute(EElement::wedge, std::move(wedge_key));
  return _points.num() > nw;
}

void PlyMesh::fold_corner_uvs() {
  if (_corner_uvs.empty()) return;
  Key key{"uv", 2, Array<float>(_corner_uvs.num() * 2)};
  for_int(k, _corner_uvs.num()) key.values.segment<2>(k * 2) = _corner_uvs[k];
  _corner_uvs.clear();
  (void)set_corner_attribute(std::move(key));
}

void PlyMesh::add_comment_lines(std::string_view text) {
  while (text != "") {
    const size_t i = text.find('\n');
    _comments.push(string(text.substr(0, i)));
    if (i == std::string_view::npos) break;
    text.remove_prefix(i + 1);
  }
}

void PlyMesh::write_ply(std::ostream& os) const {
  const PlyMesh& ply = *this;
  const bool binary = getenv_bool("PLY_BINARY", true);
  const int nv = ply._points.num(), nf = ply.num_faces();
  assertx(ply._normals.empty() || ply._normals.num() == nv);
  assertx(ply._colors.empty() || ply._colors.num() == nv);
  assertx(ply._uvs.empty() || ply._uvs.num() == nv);
  assertx(ply._corner_uvs.empty() || ply._corner_uvs.num() == ply._face_vertices.num());
  assertx(ply._wedge_vertex.empty() || ply._wedge_vertex.num() == nv);
  assertx(ply._face_matids.empty() || ply._face_matids.num() == nf);
  assertx(ply._vertex_labels.empty() || ply._vertex_labels.num() == ply.num_mesh_vertices());
  assertx(ply._face_labels.empty() || ply._face_labels.num() == nf);
  assertx(ply._face_colors.empty() || ply._face_colors.num() == nf);
  const bool has_alpha = ranges::any_of(ply._colors, [](const Pixel& pixel) { return pixel[3] != 255; });
  int max_face_size = 0;
  for_int(f, nf) max_face_size = max(max_face_size, ply._face_start[f + 1] - ply._face_start[f]);
  const bool int_count = max_face_size > 255;
  os << "ply\n";
  os << "format " << (binary ? "binary_big_endian" : "ascii") << " 1.0\n";
  for (const string& comment : ply._comments) {
    assertx(!comment.contains('\n'));
    os << "comment" << (comment == "" ? "" : comment.starts_with("material ") ? "  " : " ") << comment << "\n";
  }
  for_int(matid, ply._materials.num()) {
    assertx(!ply._materials[matid].contains('\n'));
    const string& material = ply._materials[matid];
    os << "comment material " << matid << (material == "" ? "" : " ") << material << "\n";
  }
  os << "element vertex " << nv << "\n";
  for (const char* name : {"x", "y", "z"}) os << "property float " << name << "\n";
  if (ply._normals.num())
    for (const char* name : {"nx", "ny", "nz"}) os << "property float " << name << "\n";
  if (ply._colors.num())
    for (const char* name : {"red", "green", "blue", "alpha"})
      if (name != std::string_view("alpha") || has_alpha) os << "property uchar " << name << "\n";
  if (ply._uvs.num())
    for (const char* name : {"s", "t"}) os << "property float " << name << "\n";
  os << "element face " << nf << "\n";
  os << "property list " << (int_count ? "int" : "uchar") << " int vertex_indices\n";
  if (ply._corner_uvs.num()) os << "property list " << (int_count ? "int" : "uchar") << " float texcoord\n";
  if (ply._face_colors.num())
    for (const char* name : {"red", "green", "blue"}) os << "property uchar " << name << "\n";
  const int ne = ply._edge_vertices.num();
  if (ne) os << "element edge " << ne << "\nproperty int vertex1\nproperty int vertex2\n";
  if (ply._wedge_vertex.num()) os << "element wedge_vertex " << nv << "\nproperty int vertex\n";
  if (ply._face_matids.num()) os << "element face_material " << nf << "\nproperty ushort matid\n";
  if (ply._vertex_labels.num()) os << "element vertex_label " << ply._vertex_labels.num() << "\nproperty int label\n";
  if (ply._face_labels.num()) os << "element face_label " << nf << "\nproperty int label\n";
  const auto write_key_headers = [&](CArrayView<PlyMesh::Key> keys, const char* family, int count) {
    for (const PlyMesh::Key& key : keys) {
      assertx(key.name != "" && key.name.find_first_of(" \t\n") == string::npos);
      assertx(key.dim >= 0 && key.values.num() == count * max(key.dim, 1));
      os << "element " << family << "_" << key.name << " " << count << "\n";
      if (key.dim == 0) os << "property uchar flag\n";
      for_int(k, key.dim) os << "property float c" << k << "\n";
    }
  };
  for (const PlyMesh::Key& key : ply._wedge_keys) assertx(key.name != "vertex");
  for (const PlyMesh::Key& key : ply._face_keys) assertx(!is_reserved_face_key(key.name));
  write_key_headers(ply._wedge_keys, "wedge", nv);
  write_key_headers(ply._edge_keys, "edge", ne);
  write_key_headers(ply._face_keys, "face", nf);
  os << "end_header\n";
  PlyValueWriter writer(os, binary);
  for_int(v, nv) {
    for_int(c, 3) writer.put(ply._points[v][c]);
    if (ply._normals.num()) for_int(c, 3) writer.put(ply._normals[v][c]);
    if (ply._colors.num()) for_int(c, has_alpha ? 4 : 3) writer.put_int(ply._colors[v][c]);
    if (ply._uvs.num()) for_int(c, 2) writer.put(ply._uvs[v][c]);
    writer.end_instance();
  }
  const auto put_count = [&](int count) {
    if (int_count) {
      writer.put_int(int32_t{count});
    } else {
      writer.put_int(uint8_t(count));
    }
  };
  for_int(f, nf) {
    const CArrayView<int> face = ply.face(f);
    put_count(face.num());
    for (const int v : face) {
      assertx(v >= 0 && v < nv);
      writer.put_int(int32_t{v});
    }
    if (ply._corner_uvs.num()) {
      put_count(2 * face.num());
      for_int(k, face.num()) for_int(c, 2) writer.put(ply._corner_uvs[ply._face_start[f] + k][c]);
    }
    if (ply._face_colors.num()) for_int(c, 3) writer.put_int(ply._face_colors[f][c]);
    writer.end_instance();
  }
  for (const Vec2<int>& edge : ply._edge_vertices) {
    for (const int v : edge) {
      assertx(v >= 0 && v < nv);
      writer.put_int(int32_t{v});
    }
    writer.end_instance();
  }
  for (const int v : ply._wedge_vertex) {
    writer.put_int(int32_t{v});
    writer.end_instance();
  }
  for (const int matid : ply._face_matids) {
    writer.put_int(assert_narrow_cast<uint16_t>(matid));
    writer.end_instance();
  }
  for (const int label : ply._vertex_labels) {
    writer.put_int(int32_t{label});
    writer.end_instance();
  }
  for (const int label : ply._face_labels) {
    writer.put_int(int32_t{label});
    writer.end_instance();
  }
  const auto write_key_values = [&](CArrayView<PlyMesh::Key> keys, int count) {
    for (const PlyMesh::Key& key : keys) {
      for_int(i, count) {
        if (key.dim == 0) {
          writer.put_int(uint8_t(key.values[i] ? 1 : 0));
        } else {
          for_int(k, key.dim) writer.put(key.values[i * key.dim + k]);
        }
        writer.end_instance();
      }
    }
  };
  write_key_values(ply._wedge_keys, nv);
  write_key_values(ply._edge_keys, ne);
  write_key_values(ply._face_keys, nf);
  writer.flush();
  assertx(os.flush());
}

}  // namespace hh
