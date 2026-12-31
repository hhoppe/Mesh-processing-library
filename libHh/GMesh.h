// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_GMESH_H_
#define MESH_PROCESSING_LIBHH_GMESH_H_

#include <atomic>
#include <cstring>  // memcpy()

#include "libHh/LineWriter.h"
#include "libHh/Map.h"
#include "libHh/Mesh.h"
#include "libHh/Polygon.h"

#if 0
{
  Mesh mesh;
  Vertex v1 = mesh.create_vertex();
  mesh.set_point(v1, Point(1.f, 2.f, 3.f));
  Vertex v2 = mesh.create_vertex();
  mesh.set_point(v2, Point(1.f, 4.f, 5.f));
  Vertex v3 = mesh.create_vertex();
  mesh.set_point(v3, Point(1.f, 6.f, 7.f));
  Face f1 = mesh.create_face(v1, v2, v3);
  for (Face f : mesh.ordered_faces())
    for (Vertex v : mesh.vertices(f)) process(f, mesh.point(v));
}
#endif

namespace hh {

// See documentation on MESH FILE FORMAT at the end of this file.

class WA3dStream;
class A3dElem;
struct A3dVertexColor;

// Corner data is currently not handled.

// A Mesh with geometric structure (Point at each Vertex) and with strings at each mesh element.
struct PlyMesh;
class GMeshInput;

class GMesh : public Mesh {
 public:
  GMesh() = default;
  GMesh(GMesh&& m) noexcept { swap(*this, m); }
  ~GMesh() override = default;
  GMesh& operator=(GMesh&& m) noexcept { return clear(), swap(*this, m), *this; }
  // Return the mesh of a PLY file (see PlyMesh.h), without echoing its header comments.  Each mesh vertex
  // (identified by the trailing element "wedge_vertex" if present) gets the attributes of its PLY vertices
  // (wedges) as in WMesh::extract_gmesh(): in its vertex string if it has a single wedge, else in the strings of
  // its corners, except that the keys with the same value on all its wedges stay in its vertex string.  These
  // attributes are the normal, the 8-bit color (as rgb), the uv, the per-wedge keys of the elements "wedge_<key>",
  // and the wedge id (wid, only with "wedge_vertex").  Each face string is PlyMesh::face_string(): the string of
  // its material followed by its per-face keys of the elements "face_<key>" and its face color (as rgb).  Each
  // edge listed in the element "edge" gets PlyMesh::edge_string(), its per-edge keys of the elements "edge_<key>",
  // and eflag_sharp if it has "sharp".
  [[nodiscard]] static GMesh from_ply(const PlyMesh& ply);

  // ** Extend functionality:
  void copy(const GMesh& m);  // Carries flags (but not sac fields), hence not named operator=().
  void merge(const GMesh& mo, Map<Vertex, Vertex>* mvvn = nullptr);
  void destroy_vertex(Vertex v) override;
  void destroy_face(Face f) override;
  // Do appropriate actions with geometry, eflag_sharp, and face strings.
  void collapse_edge_vertex(Edge e, Vertex vs) override;  // Vertex vs is kept.
  // Also, if the "normal" (or "uv") varies among the corners of either vertex, each remaining face keeps its
  // value, so that it does not get the value of another chart; else, the vertex keeps the value of vs.
  void collapse_edge_vertex_saving_attribs(Edge e, Vertex vs);
  void collapse_edge(Edge e) override;
  Vertex split_edge(Edge e, int id = 0) override;
  Edge swap_edge(Edge e) override;

  Vertex split_vertex(Vertex v1, Vertex vs1, Vertex vs2, int v2i) override;
  void merge_vertices(Vertex vs, Vertex vt) override;
  Vertex center_split_face(Face f) override;
  Edge split_face(Face f, Vertex v1, Vertex v2) override;
  Face coalesce_faces(Edge e) override;
  Vertex insert_vertex_on_edge(Edge e) override;
  Edge remove_vertex_between_edges(Vertex vr) override;
  Array<Vertex> fix_vertex(Vertex v) override;

  // ** Geometry:
  [[nodiscard]] const Point& point(Vertex v) const { return v->_point; }
  void set_point(Vertex v, const Point& p);
  void polygon(Face f, Polygon& poly) const;
  [[nodiscard]] Vec3<Point> triangle_points(Face f) const;
  [[nodiscard]] float length2(Edge e) const;
  [[nodiscard]] float length(Edge e) const;
  [[nodiscard]] float area(Face f) const;
  void transform(const Frame& frame);

  // ** Strings:
  [[nodiscard]] const char* get_string(Vertex v) const { return v->_string.get(); }
  [[nodiscard]] const char* get_string(Face f) const { return f->_string.get(); }
  [[nodiscard]] const char* get_string(Edge e) const { return e->_string.get(); }
  [[nodiscard]] const char* get_string(Corner c) const { return c->_string.get(); }
  [[nodiscard]] unique_ptr<char[]> extract_string(Vertex v) { return std::move(v->_string); }
  [[nodiscard]] unique_ptr<char[]> extract_string(Face f) { return std::move(f->_string); }
  [[nodiscard]] unique_ptr<char[]> extract_string(Edge e) { return std::move(e->_string); }
  [[nodiscard]] unique_ptr<char[]> extract_string(Corner c) { return std::move(c->_string); }
  [[nodiscard]] static bool string_has_key(const char* ss, const char* key);
  [[nodiscard]] static const char* string_key(string& str, const char* ss, const char* key);
  [[nodiscard]] const char* corner_key(string& str, Corner c, const char* key) const;  // Corner | Vertex
  bool parse_corner_key_vec(Corner c, const char* key, ArrayView<float> ar) const;     // Corner | Vertex
  // Copies the string.
  void set_string(Vertex v, const char* s) {
    note_string(_may_have_vertex_strings, v->_string = make_unique_c_string(s));
  }
  void set_string(Face f, const char* s) { note_string(_may_have_face_strings, f->_string = make_unique_c_string(s)); }
  void set_string(Edge e, const char* s) { note_string(_may_have_edge_strings, e->_string = make_unique_c_string(s)); }
  void set_string(Corner c, const char* s) {
    note_string(_may_have_corner_strings, c->_string = make_unique_c_string(s));
  }
  void set_string(Vertex v, unique_ptr<char[]> s) { note_string(_may_have_vertex_strings, v->_string = std::move(s)); }
  void set_string(Face f, unique_ptr<char[]> s) { note_string(_may_have_face_strings, f->_string = std::move(s)); }
  void set_string(Edge e, unique_ptr<char[]> s) { note_string(_may_have_edge_strings, e->_string = std::move(s)); }
  void set_string(Corner c, unique_ptr<char[]> s) { note_string(_may_have_corner_strings, c->_string = std::move(s)); }
  // Whether any vertex (face, edge, or corner) may have a string.  The flags are set by set_string() and
  // update_string() and are never reset, so false guarantees that no element of that type has a string, which lets
  // a client skip, e.g., traversing all the corners.
  [[nodiscard]] bool may_have_vertex_strings() const { return _may_have_vertex_strings.load(k_relaxed); }
  [[nodiscard]] bool may_have_face_strings() const { return _may_have_face_strings.load(k_relaxed); }
  [[nodiscard]] bool may_have_edge_strings() const { return _may_have_edge_strings.load(k_relaxed); }
  [[nodiscard]] bool may_have_corner_strings() const { return _may_have_corner_strings.load(k_relaxed); }
  [[nodiscard]] static string string_update(const string& s, const char* key, const char* val);
  void update_string(Vertex v, const char* key, const char* val);
  void update_string(Face f, const char* key, const char* val);
  void update_string(Edge e, const char* key, const char* val);
  void update_string(Corner c, const char* key, const char* val);
  static void update_string_ptr(unique_ptr<char[]>& ss, const char* key, const char* val);

  // ** Standard I/O for my meshes (see format below):
  // Read a whole mesh, discarding comments; the stream may instead contain a PLY file (detected by its first line)
  // or a Wavefront OBJ file (detected by its first line that is neither blank nor a comment).  (To echo the
  // provenance of the input, see GMeshInput.)
  void read(std::istream& is);

  [[nodiscard]] static bool recognize_line(std::string_view line);
  void read_line(char* s);  // No '\n' required.

  // Return the mesh as a PlyMesh (to be written by write_ply()), with one PLY vertex per wedge.  The wedges of a
  // vertex are given by its "wid" keys if these are consistent (even if a wedge then has corners that are not
  // contiguous), else by the maximal runs of corners around the vertex that are contiguous across edges with the
  // same attribute values at both endpoints (in order of first appearance), as in a progressive mesh.  The keys
  // normal, uv, and rgb (quantized to 8 bits) become standard properties if every wedge has them; the other vertex
  // and corner keys with numeric or no values become trailing elements "wedge_<key>".  The edges with strings are
  // listed in the element "edge" (by the first PLY vertex of each of their vertices), and their keys with numeric
  // or no values become elements "edge_<key>".  Any other vertex, corner, or edge key (e.g., a quoted string) is
  // dropped with a warning.  If there are at most 1000 distinct face strings, they become the materials; else the
  // face keys with numeric or no values, other than matid, become elements "face_<key>" (or, for an rgb on every
  // face, the standard face colors, quantized to 8 bits), and the remainders of the face strings become the
  // materials (at most 65536).  The comments record the provenance (the diagnostics written so far; see
  // diagnostics_transcript()).
  [[nodiscard]] PlyMesh to_ply() const;

  void write(std::ostream& os) const;
  void write(WA3dStream& oa3d, const A3dVertexColor& col) const;
  void write_face(WA3dStream& oa3d, A3dElem& el, const A3dVertexColor& col, Face f) const;
  std::ostream* record_changes(std::ostream* pos);  // Here, pos may be nullptr; returns the old value.

  // ** Flag bits:
  // Predefined {Vertex, Face, Edge} flag bits; vflag_cusp and eflag_sharp are parsed when reading a mesh.
  static const FlagMask vflag_cusp;   // "cusp" on a Vertex.
  static const FlagMask eflag_sharp;  // "sharp" on an Edge.

  // ** Discouraged:
  Vertex create_vertex_private(int id) override;
  Face create_face_private(int id, CArrayView<Vertex> va) override;  // Or die.

  // ** Misc:
  friend void swap(GMesh& l, GMesh& r) noexcept;

  void show_keys(Vertex v) const;

 private:
  std::ostream* _os{nullptr};  // For record_changes().
  // (Atomic, as strings may be set from parallel threads; a flag is written only when first set, to avoid
  // contention on its cache line.)
  static constexpr auto k_relaxed = std::memory_order_relaxed;
  std::atomic<bool> _may_have_vertex_strings{false}, _may_have_face_strings{false};
  std::atomic<bool> _may_have_edge_strings{false}, _may_have_corner_strings{false};
  static void note_string(std::atomic<bool>& flag, const unique_ptr<char[]>& s) {
    if (s && !flag.load(k_relaxed)) flag.store(true, k_relaxed);
  }

  // Read the rest of a Wavefront OBJ file into the empty mesh, as the former Perl script obj_to_mesh did, given
  // its first line that is neither blank nor a comment.  Vertices get the strings uv, normal, and rgb (from
  // "v x y z r g b", "v x y z #rrggbb", or ZBrush "#MRGB" lines) if those are given per vertex, else corners get
  // uv and normal; faces get mat="<usemtl>" and groups="<g>"; without normals, the edges between smoothing groups
  // are sharp.  Unlike obj_to_mesh, the material colors (from mtllib) are not read.
  void read_obj(std::istream& is, const string& first_line);
  void init_from_ply(const PlyMesh& ply);  // Requires an empty mesh; see from_ply().
  friend GMeshInput;
};

// Format a vector string "(%g ... %g)".
template <int n> [[nodiscard]] const char* csform_vec(string& str, const Vec<float, n>& vec);

// Parse a vector from a {key=value}+ string.
bool parse_key_vec(const char* ss, const char* key, ArrayView<float> ar);

// I/O Mesh Format (Vertices and Faces must fit on one line)
//   (vertex numbers begin with 1)
//   Vertex vi  x y z [{other_info}]
//   Face fi  vi1 vi2 ... vin [{other_info}]
//   MVertex vi newx newy newz
//   Ecol v1 v2
//   Eswa v1 v2
//   Espl v1 v2 vnew
// Example:
//   Vertex 1  1.5e2 0 1.5 {normal=(0,1,0)}
//   Vertex 2  0 1.5 0
//   Face 1  1 2 3
//   Face 2  2 3 4 5 {color=red phong=2}
//  Here fi may be zero, in which case a number is assigned.

class StringKeyIter {
 public:
  explicit StringKeyIter(const char* str) : _str(str), _s(str) {}
  bool next(const char*& kb, int& kl, const char*& vb, int& vl);

 private:
  const char* _str;
  const char* _s;
  // Default operator=() and copy_constructor are safe.
};

// Iterate through an info string, calling func for each attribute with the char* and length of its key and value.
template <invocable_r<bool, const char*, int, const char*, int> Func>
void for_cstring_key_value_ptr(const char* str, Func func) {
  StringKeyIter ski(str);
  const char* keystr;
  int keylen;
  const char* valstr;
  int vallen;
  while (ski.next(keystr, keylen, valstr, vallen)) {
    if (func(keystr, keylen, valstr, vallen)) break;
  }
}

// The mesh input of a program, read in two steps so that its provenance precedes the header of the program, e.g.:
//   GMeshInput input(fi());  // Echo with showff() the provenance at the start of the input: the '#' lines of a
//                            // mesh or OBJ file, or the comments of a PLY file, each with the prefix '|'.
//   showff("%s", args.header().c_str());
//   input.read(mesh);  // Read the mesh, as GMesh::read() would.
class GMeshInput {
 public:
  explicit GMeshInput(std::istream& is);
  void read(GMesh& mesh);  // The mesh must be empty.
  // Nonempty if the input is a PLY file, e.g. for a program that reads the rest of the input itself.
  [[nodiscard]] const Array<string>& ply_header_lines() const { return _ply_header_lines; }

 private:
  std::istream& _is;
  Array<string> _ply_header_lines;  // Nonempty if the input is a PLY file.
};

// Iterate through an info string, calling func for each attribute after setting arrays key and val appropriately.
template <std::invocable<> Func>
void for_cstring_key_value(const char* str, Array<char>& key, Array<char>& val, Func func) {
  for_cstring_key_value_ptr(str, [&](const char* keystr, int keylen, const char* valstr, int vallen) {
    key.init(keylen + 1);
    std::memcpy(key.data(), keystr, keylen);
    key[keylen] = 0;
    val.init(vallen + 1);
    std::memcpy(val.data(), valstr, vallen);
    val[vallen] = 0;
    func();
    return false;
  });
}

//----------------------------------------------------------------------------

template <int n> const char* csform_vec(string& str, const Vec<float, n>& vec) {
  LineWriter w;
  w << '(';
  for_int(i, n) {
    if (i) w << ' ';
    w << vec[i];
  }
  w << ')';
  str = w.view();
  return str.c_str();
}

inline Vec3<Point> GMesh::triangle_points(Face f) const {
  Vec3<Point> triangle;
  HEdge he = herep(f), he0 = he;
  dummy_use(he0);
  triangle[0] = he->_vert->_point, he = he->_next;
  triangle[1] = he->_vert->_point, he = he->_next;
  triangle[2] = he->_vert->_point, he = he->_next;
  ASSERTXX(he == he0);  // Check is_triangle().
  return triangle;
}

//----------------------------------------------------------------------------

// MESH FILE FORMAT
//
// Set of one-line records.  Each record contains either:
//
// # a comment with '#' in first column
// Vertex vi x y z [{other_info}]
// Face fi vi1 vi2 vi3 [{other_info}]
// Corner vi fi {other_info}
// Edge vi1 vi2 {other_info}
//
// The values vi and fi are vertex and face indices respectively, starting at 1.
//
// other_info: a string containing a list of attributes separated by exactly
//  one space; each attribute has the form:
//  - attrib=value
//  - attrib="some string value"
//  - attrib=(some string value)
//  - attrib                (its value is "")
//
// As mentioned in the PM paper, scalar attributes are associated with the mesh
//  vertices, or with the corners adjacent to a vertex.
// (If all corner attributes about a vertex are the same, the attributes can be
//  moved to the vertex.)
// Also, discrete attributes are associated with the faces of the mesh.
//
// My simplification procedure recognizes the following attributes on meshes:
//  - normal=(x y z)    normals (on vertices or corners)
//  - uv=(u v)          texture coordinates (on vertices or corners)
//  - rgb=(r g b)       color values (on vertices, corners, or on faces)
//  - wid=id            wedge_identifier (on vertices or corners)
//  - any set of attributes on faces (matid=d mat="material name", etc.)
//  - no attributes on edges (actually, it supports "sharp" edges on input).
//
// The wedge identifiers need not be present in the input mesh.
// They are created by the simplification procedure, and identify those corners
// about a vertex which share common attributes.  These wedge identifiers could
// be used for more efficient storage.
//
// In addition, meshes which are in fact geomorphs contain "ancestor"
// attributes (as they are called in the paper) to enable smooth visual
// interpolation.  These attributes are:
//
//  - Opos=(x y z)      the old position of the vertex
//  - Onormal=(x y z)   the old normal (on vertex or corner)
//  - Ouv=(u v)         the old texture coordinates (on vertex or corner)
//  - Orgb=(r g b)      the old color values (on vertex or corner)
//
// Example:
//
// # Some random mesh.
// Vertex 1  1.1e0 0 1.5 {normal=(0 1 0) uv=(0 0)}
// Vertex 2  0 1.5 0 {normal=(1 0 0) uv=(0.5 0.5)}
// Vertex 3  1 1.5 0
// Vertex 4  1 1.5 1 {normal=(1 0 0) uv=(0.5 0.5)}
// Face 1  1 2 3 {mat="red_brick17" rgb=(1 0 0)}
// Face 2  3 2 4 {mat="grey_cement" rgb=(.5 .5 .5)}
// Corner 3 1 {normal=(1 0 0) uv=(0.5 0.5)}
// Corner 3 2 {normal=(0 1 0) uv=(0 0.5)}
//
// (For exact specifications, refer to GMesh.cpp)

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_GMESH_H_
