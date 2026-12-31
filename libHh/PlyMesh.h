// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_PLYMESH_H_
#define MESH_PROCESSING_LIBHH_PLYMESH_H_

#include "libHh/Array.h"
#include "libHh/Geometry.h"
#include "libHh/Pixel.h"

namespace hh {

// A polygon mesh (or a point set if it has no faces) read from or written to a PLY file in the format ascii,
// binary_little_endian, or binary_big_endian.
//
// Each PLY vertex may be a wedge of a mesh vertex: a vertex together with the attributes (normal, color, uv) that
// it has in some of its adjacent faces.  The face element may have the standard color properties "red", "green",
// "blue" (and "alpha"), as uchar or float.  The optional element "edge" (properties int "vertex1", "vertex2")
// lists edges by their PLY vertices.  The optional trailing elements below, which other PLY readers can ignore,
// identify the mesh vertices and carry further per-wedge, per-edge, and per-face data:
// - "wedge_vertex" (property int "vertex"): the 0-based mesh vertex of each PLY vertex;
// - "face_material" (property ushort "matid"): the material of each face, whose string is given by a header line
//   "comment material <matid> <string>";
// - "vertex_label" (one per mesh vertex) and "face_label" (each with property int "label"): the labels of the mesh
//   vertices and faces, if these are not 0, 1, ....  They are distinct nonnegative integers that remain attached
//   to the vertices and faces when others are removed; each is the (1-based) id in a .m file minus one;
// - "wedge_<key>", "edge_<key>", and "face_<key>", with one instance per PLY vertex, edge, or face: either
//   (properties float "c0", "c1", ...) the numeric vector value of attribute <key>, with NaN in all components for
//   an absent value, or (property uchar "flag") whether the instance has the valueless attribute <key>.
struct PlyMesh {
  PlyMesh() = default;
  PlyMesh(PlyMesh&&) = default;  // Movable but not copyable, to avoid the unintended copy of a large mesh.
  PlyMesh& operator=(PlyMesh&&) = default;
  // An attribute of the PLY vertices, edges, or faces, stored in a trailing element "wedge_<name>", "edge_<name>",
  // or "face_<name>".
  struct Key {
    string name;
    int dim;              // Number of components; 0 for a valueless flag.
    Array<float> values;  // dim values per instance (NaN if absent); for a flag, one value 0.f or 1.f.
    // Returns true if instance i has the attribute (a set flag, or a value whose components are not all NaN).
    [[nodiscard]] bool has_value(int i) const;
    // Append to s the attribute of instance i as "name", "name=value", or "name=(value value ...)", preceded by
    // a space if s is nonempty; append nothing if the instance lacks the attribute.
    void append_to(string& s, int i) const;
  };
  // The kinds of instances that carry attributes.
  enum class EElement { wedge, face, edge };
  Array<Point> _points;       // Per vertex (x, y, z); required, so its size is the number of PLY vertices.
  Array<Vector> _normals;     // Per vertex (nx, ny, nz), or empty.
  Array<Pixel> _colors;       // Per vertex (red, green, blue[, alpha]; float colors scaled by 255), or empty.
  Array<Uv> _uvs;             // Per vertex (s, t; or u, v; or texture_u, texture_v), or empty.
  Array<int> _face_vertices;  // Concatenated vertex indices of all faces.
  Array<int> _face_start;     // Face f is _face_vertices[_face_start[f] .. _face_start[f + 1]); size nf + 1.
  Array<Uv> _corner_uvs;      // Parallel to _face_vertices (face list "texcoord"), or empty.
  Array<int> _wedge_vertex;   // Per vertex, its 0-based mesh vertex; empty if each PLY vertex is a mesh vertex.
  Array<int> _face_matids;    // Per face, its material; empty if all faces have material 0.
  Array<int> _vertex_labels;  // Per mesh vertex, its label; empty if the labels are 0, 1, ....
  Array<int> _face_labels;    // Per face, its label; empty if the labels are 0, 1, ....
  Array<string> _materials;   // Material strings, indexed by matid (possibly empty).
  Array<Key> _wedge_keys;
  Array<Vec2<int>> _edge_vertices;  // Per edge (element "edge"), its two PLY vertices.
  Array<Key> _edge_keys;            // Per-edge attributes, parallel to _edge_vertices.
  Array<Key> _face_keys;            // Per-face attributes.
  Array<Pixel> _face_colors;        // Per face (red, green, blue[, alpha]; float colors scaled by 255), or empty.
  Array<string> _comments;          // The header comments other than the materials (without the leading "comment ").

  // ** Input and output.

  // Read a PLY file (its header and body).
  [[nodiscard]] static PlyMesh read_ply(std::istream& is);

  // Read the body of a PLY file given its header lines.  The properties may have any order and type, a face list
  // named "vertex_indices" (or "vertex_index") may have any count type, triangle strips (element "tristrips",
  // whose list "vertex_indices" separates the strips by -1) are converted to faces, and other properties and
  // elements are skipped (and reported in one line).  Dies with a descriptive message on malformed data.  The
  // stream is read exactly up to the end of the PLY data, so other data may follow it.
  [[nodiscard]] static PlyMesh read_ply_body(std::istream& is, CArrayView<string> header_lines);

  // Read a Wavefront OBJ file, much faster and with much less memory than GMesh::read(), but with the same result:
  // the wedges get the attributes uv, normal, and rgb, the materials are the strings mat="<usemtl>" groups="<g>",
  // and, if the file has no normals, the edges between different smoothing groups are "sharp".  Each wedge is a
  // distinct tuple of indices (v, vt, vn), so some wedges of a vertex may have equal attributes; see
  // order_wedges().  Dies if the file is empty or has another format.
  [[nodiscard]] static PlyMesh read_obj(std::istream& is);

  // Read a text mesh file (*.m) in parallel, much faster and with much less memory than GMesh::read().  The
  // vertices and faces are ordered by id.  The wedge attributes are all in _wedge_keys (even "normal", "rgb", and
  // "uv", so that the colors are not quantized), and the materials are the face strings.  If each face corner has
  // a key "wid", which identifies a set of corners with the same vertex and attributes, these sets are the wedges,
  // in increasing order, and *has_wids is set to true.  Otherwise, each distinct set of attributes at a vertex is
  // a wedge.
  // To obtain the same mesh as GMesh::read() and GMesh::to_ply(), call this function, then
  // remove_illegal_elements(ply), and then canonicalize(ply, has_wids), as read_mesh() does.  (The only difference
  // is that an illegal face without an id, given as 0, uses up an id.)
  // Unlike in GMesh::read(), the lines may have any order.  Dies if the file has no vertices, or has lines that
  // edit the mesh (e.g., "Ecol").
  [[nodiscard]] static PlyMesh read_m(std::istream& is, bool* has_wids = nullptr);

  // Read a mesh file in any of the supported formats: PLY, OBJ, or a text mesh file (*.m), possibly compressed
  // (*.gz).  A PLY file is read as is.  For the others, the result is that of GMesh::read() and GMesh::to_ply(),
  // but is obtained without a GMesh, which is much faster and needs much less memory.
  [[nodiscard]] static PlyMesh read_mesh(const string& filename);

  // Write a PLY file, in the format binary_big_endian (network order) or else, if the environment variable
  // PLY_BINARY is 0 (read at each call), ascii, including the trailing elements above for the nonempty arrays.  A
  // comment that would read as a material definition is indented by a space.
  void write_ply(std::ostream& os) const;

  // Append each line of text (e.g., diagnostics_transcript(), to record the provenance) as a comment.
  void add_comment_lines(std::string_view text);
  [[nodiscard]] int num_faces() const { return max(_face_start.num() - 1, 0); }
  [[nodiscard]] CArrayView<int> face(int f) const { return _face_vertices.slice(_face_start[f], _face_start[f + 1]); }
  [[nodiscard]] int vertex_label(int v) const { return _vertex_labels.num() ? _vertex_labels[v] : v; }
  [[nodiscard]] int face_label(int f) const { return _face_labels.num() ? _face_labels[f] : f; }
  [[nodiscard]] int face_matid(int f) const { return _face_matids.num() ? _face_matids[f] : 0; }
  // Returns the number of mesh vertices, given _wedge_vertex.
  [[nodiscard]] int num_mesh_vertices() const;
  // Returns the string of face f: its material string, followed by its attributes of _face_keys and its color
  // _face_colors[f] (as "rgb=(r g b)" with 3 decimals).
  [[nodiscard]] string face_string(int f) const;
  // Returns the string of edge i: its attributes of _edge_keys.
  [[nodiscard]] string edge_string(int i) const;

  // ** Named attributes, as they appear in the strings of a GMesh (see GMesh::from_ply()).  The wedge attributes
  // "normal", "rgb", and "uv" and the face attribute "rgb" are stored in the dedicated arrays _normals, _colors,
  // _uvs, and _face_colors if every instance has them, and the other attributes in _wedge_keys, _face_keys, and
  // _edge_keys.  The faces may also have attributes within their material strings, which can have non-numeric
  // values.

  // Returns the sorted names of the attributes that some instance has, including, for the faces, the keys within
  // the material strings of the faces.
  [[nodiscard]] Array<string> attribute_names(EElement element) const;
  // Returns the numeric attribute of all the instances (with NaN, or a 0 flag, where it is absent), or nullopt if
  // it is not stored in a dedicated array or a key; the material strings are not considered.  A color has 3
  // components in [0, 1], rounded to 3 decimals as in GMesh::from_ply().  Dies for the wedge attribute "uv" if the
  // mesh has _corner_uvs, which may differ among the corners of a wedge.
  [[nodiscard]] std::optional<Key> get_attribute(EElement element, std::string_view name) const;
  // Set the numeric attribute key.name of all the instances, replacing any previous one (also within the material
  // strings): in its dedicated array if it has one, key.dim matches, and every instance has a value (a color being
  // quantized to 8 bits); else as a key, unless no instance has a value.
  void set_attribute(EElement element, Key key);
  // Returns true if the key cannot be stored in _face_keys, because its element "face_<key>" would conflict
  // with "face_material", "face_label", or the obsolete "face_id".
  [[nodiscard]] static bool is_reserved_face_key(std::string_view name);
  // Remove the attribute from all the instances: from its dedicated array, its key, and the material strings (and,
  // for the wedge attribute "uv", also _corner_uvs).
  void remove_attribute(EElement element, std::string_view name);
  // Copy the attribute old_name to new_name in all the instances, so that new_name is absent where old_name is.
  void copy_attribute(EElement element, std::string_view old_name, std::string_view new_name);
  // Assign the value to the attribute in all the instances.  The value is empty (for a flag), a number, or a
  // parenthesized list of numbers.  For the faces, it is assigned within the material strings (where it may be
  // non-numeric) unless the faces have keys or colors.  Dies on a non-numeric value for the wedges or edges.
  void assign_attribute(EElement element, std::string_view name, std::string_view value);
  // Move the numeric attributes within the material strings of the faces to _face_keys, unless they are named
  // "matid", or have a non-numeric value or different dimensions in some faces.
  void split_materials();

  // ** Modification of the elements.  Here, a "wedge" is a PLY vertex, and a "vertex" is a mesh vertex.

  // Returns the mesh vertex of wedge w.
  [[nodiscard]] int mesh_vertex(int w) const { return _wedge_vertex.num() ? _wedge_vertex[w] : w; }
  // Make the optional array _wedge_vertex, _vertex_labels, or _face_labels explicit.
  void ensure_wedge_vertex();
  void ensure_vertex_labels();
  void ensure_face_labels();
  // Return the largest label, or -1 if there are no elements.
  [[nodiscard]] int max_vertex_label() const;
  [[nodiscard]] int max_face_label() const;
  // Remove the faces f for which remove[f] is true; the other faces keep their order and labels.
  void remove_faces(CArrayView<bool> remove);
  // Remove the edges i (of the element "edge") for which remove[i] is true.
  void remove_edges(CArrayView<bool> remove);
  // Remove the vertices v for which remove[v] is true, with all their wedges (which no face may use); the other
  // vertices keep their order and labels.
  void remove_vertices(CArrayView<bool> remove);
  // Keep only the wedges kept[0], kept[1], ..., which become the wedges 0, 1, ..., and update the faces and edges
  // accordingly.  Every wedge used by a face must be kept.  An edge is removed if one of its vertices has no more
  // wedge.
  void select_wedges(CArrayView<int> kept);
  // More generally, make each new wedge i a copy of the old wedge source[i] (at the same vertex), and make each
  // face corner k (an index into _face_vertices) refer to the new wedge corner_wedge[k].
  void replace_wedges(CArrayView<int> source, CArrayView<int> corner_wedge);
  // Append a copy of wedge w as a wedge of vertex v; returns its index.
  [[nodiscard]] int append_wedge_copy(int w, int v);
  // Returns true if the two wedges have the same attributes (comparing the bits of the values, as GMesh::to_ply()
  // compares its records).
  [[nodiscard]] bool same_wedge_attributes(int w1, int w2) const;
  // Die unless each vertex has wedges, all at the same position, as GMesh::from_ply() requires.
  void check_wedges() const;
  // Set a wedge attribute given its values per face corner (parallel to _face_vertices), replacing any previous
  // one: the first corner of each wedge assigns its value to the wedge, and each other value among the corners of
  // the wedge gets a copy of the wedge.  A wedge used by no face keeps its previous value.  Returns true if some
  // wedge was copied.
  bool set_corner_attribute(Key key);
  // Convert the uv values of the face corners (_corner_uvs, the only attribute that is stored per corner), if any,
  // to those of wedges, using set_corner_attribute().
  void fold_corner_uvs();
};

// Read the header lines of a PLY file, from "ply" through "end_header", without any trailing whitespace or '\r'.
[[nodiscard]] Array<string> read_ply_header(std::istream& is);

// Returns the provenance lines in the header of a PLY file: its comments (other than empty ones and the materials)
// and its "obj_info" lines (with that keyword), for a reader to echo with a '|' prefix.
[[nodiscard]] Array<string> ply_header_comments(CArrayView<string> header_lines);

// Returns true if the line (the first one that is neither blank nor a comment) belongs to a Wavefront OBJ file
// rather than a mesh file.
[[nodiscard]] bool is_obj_line(std::string_view line);

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_PLYMESH_H_
