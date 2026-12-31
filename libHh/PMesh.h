// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_PMESH_H_
#define MESH_PROCESSING_LIBHH_PMESH_H_

#include "libHh/A3dStream.h"  // A3dColor
#include "libHh/Array.h"
#include "libHh/Bbox.h"
#include "libHh/GMesh.h"
#include "libHh/Geometry.h"  // Point, Vector
#include "libHh/Materials.h"
#include "libHh/Pixel.h"

namespace hh {

class Ancestry;
class PMeshIter;
struct PMeshInfo;

// Vertex attributes.
struct PmVertexAttrib {
  Point point;
};

// Vertex attribute deltas.
struct PmVertexAttribD {
  Vector dpoint;
};

void interp(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttrib& a2, float frac1);
void add(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttribD& ad);
void sub(PmVertexAttrib& a, const PmVertexAttrib& a1, const PmVertexAttribD& ad);
void diff(PmVertexAttribD& ad, const PmVertexAttrib& a1, const PmVertexAttrib& a2);
std::partial_ordering compare(const PmVertexAttrib& a1, const PmVertexAttrib& a2);
std::weak_ordering compare(const PmVertexAttrib& a1, const PmVertexAttrib& a2, float tol);

// Wedge attributes.
struct PmWedgeAttrib {
  Vector normal;
  A3dColor rgb;
  Uv uv;
};

// Wedge attribute deltas.
struct PmWedgeAttribD {
  Vector dnormal;
  A3dColor drgb;
  Uv duv;
};

void interp(PmWedgeAttrib& a, const PmWedgeAttrib& a1, const PmWedgeAttrib& a2, float frac1);
void add(PmWedgeAttrib& a, const PmWedgeAttrib& a1, const PmWedgeAttribD& ad);
void sub_noreflect(PmWedgeAttrib& a, const PmWedgeAttrib& abase, const PmWedgeAttribD& ad);
void sub_reflect(PmWedgeAttrib& a, const PmWedgeAttrib& abase, const PmWedgeAttribD& ad);
void add_zero(PmWedgeAttrib& a, const PmWedgeAttribD& ad);
void diff(PmWedgeAttribD& ad, const PmWedgeAttrib& a1, const PmWedgeAttrib& a2);
std::partial_ordering compare(const PmWedgeAttrib& a1, const PmWedgeAttrib& a2);
std::weak_ordering compare(const PmWedgeAttrib& a1, const PmWedgeAttrib& a2, float tol);

// Face attribute is discrete: an integer material identifier that indexes into the _materials array.
struct PmFaceAttrib {
  int matid;
  // Note: a high bit is used for k_Face_visited_mask in SrMesh::ogl_render_faces_strips().
};

struct PmVertex {
  PmVertexAttrib attrib;
};

struct PmWedge {
  int vertex;
  PmWedgeAttrib attrib;
};

struct PmFace {
  Vec3<int> wedges;
  PmFaceAttrib attrib;
};

// Optimize: use pointers in PmFace::wedges and W_Edge::vertex.
// However, this requires arrays that don't reallocate.
// So either reserve, or use versatile Win32 memory allocation.

// Wedge mesh: faces -> wedges -> vertices.
class WMesh {
 public:
  // Sentinel for an absent vertex, wedge, face, or corner index.  Its quotient by 3 is negative (whereas -1 / 3 == 0),
  // so a corner index can be divided to get its face before testing the sign.
  static constexpr int k_undefined = std::numeric_limits<int>::min();

  void read(std::istream& is, const PMeshInfo& pminfo);  // Must be empty.
  void write(std::ostream& os, const PMeshInfo& pminfo) const;
  // Write a PLY file (see PlyMesh.h) with one PLY vertex per wedge.
  void write_ply(std::ostream& os, const PMeshInfo& pminfo) const;
  [[nodiscard]] GMesh extract_gmesh(const PMeshInfo& pminfo) const;
  void ok() const;
  [[nodiscard]] Vec3<int> face_vertices(int f) const;
  [[nodiscard]] Vec3<Point> face_points(int f) const;
  [[nodiscard]] int get_jvf(int v, int f) const;  // Get the index of vertex v in face f.
  [[nodiscard]] int get_wvf(int v, int f) const;
  [[nodiscard]] Array<int> gather_someface() const;  // Returns mapping: vertex index -> index of some adjacent face.

  Materials _materials;
  Array<PmVertex> _vertices;
  Array<PmWedge> _wedges;
  Array<PmFace> _faces;
};

// Vertex split record.  Records the information necessary to split a vertex of the mesh, to add to the mesh 1 new
// vertex and 1 or 2 new faces.
struct Vsplit {
  void read(std::istream& is, const PMeshInfo& pminfo);
  void write(std::ostream& os, const PMeshInfo& pminfo) const;
  void ok() const;
  [[nodiscard]] bool adds_two_faces() const;
  // This format provides these limits:
  // - maximum number of faces: 1u << 31.
  // - maximum vertex valence:  1u << 15.
  // - maximum number of materials: 1u << 16.

  // ** Encoding of vertices vs, vl, vr:
  // Face flclw is the face just CLW of vl from vs.
  //  vs is the vs_index\'th vertex of flclw
  //  vl is the ((vs_index + 2) % 3)'th vertex of face flclw
  //  vr is the (vlr_offset1 - 1)'th vertex when rotating CLW about vs from vl
  // Special cases:
  // - vlr_offset1 == 1 : no_vr and no_fr
  // - vlr_offset1 == 0 : no flclw! vspl.flclw is actually flccw.
  int flclw;          // 0 .. (mesh.num_faces() - 1)
  short vlr_offset1;  // 0 .. (max_vertex_valence) (prob < valence / 2)
  ushort code;        // (vs_index (2), ii (2), ws (3), wt (3), wl (2), wr (2), fl_matid >= 0 (1), fr_matid >= 0 (1))
  enum EMaskBase : unsigned {
    B_STMASK = 0x0007,
    B_LSAME = 0x0001,
    B_RSAME = 0x0002,
    B_CSAME = 0x0004,

    B_LRMASK = 0x0003,
    B_ABOVE = 0x0000,
    B_BELOW = 0x0001,
    B_NEW = 0x0002,  // Must be on a separate bit.
  };
  enum EMask : unsigned {
    VSINDEX_SHIFT = 0,
    VSINDEX_MASK = 0x0003 << VSINDEX_SHIFT,

    II_SHIFT = 2,
    II_MASK = 0x0003 << II_SHIFT,

    S_SHIFT = 4,
    S_MASK = B_STMASK << S_SHIFT,
    S_LSAME = B_LSAME << S_SHIFT,
    S_RSAME = B_RSAME << S_SHIFT,
    S_CSAME = B_CSAME << S_SHIFT,

    T_SHIFT = 7,
    T_MASK = B_STMASK << T_SHIFT,
    T_LSAME = B_LSAME << T_SHIFT,
    T_RSAME = B_RSAME << T_SHIFT,
    T_CSAME = B_CSAME << T_SHIFT,

    L_SHIFT = 10,
    L_MASK = B_LRMASK << L_SHIFT,
    L_ABOVE = B_ABOVE << L_SHIFT,
    L_BELOW = B_BELOW << L_SHIFT,
    L_NEW = B_NEW << L_SHIFT,

    R_SHIFT = 12,
    R_MASK = B_LRMASK << R_SHIFT,
    R_ABOVE = B_ABOVE << R_SHIFT,
    R_BELOW = B_BELOW << R_SHIFT,
    R_NEW = B_NEW << R_SHIFT,

    FLN_SHIFT = 14,
    FLN_MASK = 1u << FLN_SHIFT,

    FRN_SHIFT = 15,
    FRN_MASK = 1u << FRN_SHIFT,
  };
  // *** Documentation:
  // vs_index: 0..2: index of vs within face flclw
  // ii: 0..2: == alpha(1.0, 0.5, 0.0)
  //   ii = 2: a = 0.0 (old_vs = ~new_vs)
  //   ii = 1: a = 0.5
  //   ii = 0: a = 1.0 (old_vs = ~new_vt)
  // Inside wedges
  //  {S,T}{LSAME}: if exists outside left wedge and if same
  //  {S,T}{RSAME}: if exists outside right wedge and if same
  //  {S,T}{CSAME}: if inside left and right wedges are same
  //  (when no_vr, {S,T}RSAME == 1, {S,T}CSAME == 0)
  // Outside wedges
  //  (when no_vr, RABOVE == 1)
  // New face material identifiers
  //  {L,R}NF: if 1, face matids not predicted correctly using ii,
  //     so included in f{l,r}_matid
  //  (when no_vr, RNF == 0 obviously)
  //
  // *** Probabilities:
  //  vs_index: 0..2 (prob. uniform)
  //  ii: ii == 2 prob. low/med   (med if 'MeshSimplify -nominii1')
  //      ii == 0 prob. low/med
  //      ii == 1 prob. high/zero (zero if 'MeshSimplify -nominii1')
  //  {S,T}LSAME: prob. high
  //  {S,T}RSAME: prob. high
  //  {S,T}CSAME: prob. low
  //  {L,R}ABOVE: prob. high
  //  {L,R}BELOW: prob. low
  //  {L,R}NEW:   prob. low
  // Note: wl, wr, ws, wt are correlated since scalar half-edge
  //  discontinuities usually match up at both ends of edges.
  // -> do entropy coding on (ii, wl, wr, ws, wt) symbol as a whole.

  // ** Face attribute values (usually predicted correctly)
  // These are defined only if {L,R}NF respectively; otherwise for now they are set to 0.
  ushort fl_matid;
  ushort fr_matid;

  // ** Vertex attribute deltas
  // for ii == 2: vad_large = new_vt - old_vs, vad_small = new_vs - old_vs
  // for ii == 0: vad_large = new_vs - old_vs, vad_small = new_vt - old_vs
  // for ii == 1: vad_large = new_vt - new_i,  vad_small = new_i - old_vs
  //    where new_i=interp(new_vt, new_vs)
  PmVertexAttribD vad_large;
  PmVertexAttribD vad_small;  // Is zero if "MeshSimplify -nofitgeom".

  // ** Wedge attribute deltas (size 1--6)
  Array<PmWedgeAttribD> ar_wad;
  // Order: [(wvtfl, wvsfl), [(wvtfr, wvsfr)], wvlfl, [wvrfr]].

  // ** Residual information:
  float resid_uni;
  float resid_dir;
  [[nodiscard]] int expected_wad_num(const PMeshInfo& pminfo) const;
};

// A face corner: the corner j of face f.  An absent corner is denoted by an invalid f < 0.
struct PmCorner {
  int f{WMesh::k_undefined};
  int j{0};
  [[nodiscard]] explicit operator bool() const { return f >= 0; }
  [[nodiscard]] bool operator==(const PmCorner&) const = default;
  [[nodiscard]] static PmCorner from_index(int c) {  // From the corner index 3 * f + j.
    ASSERTXX(c >= 0);
    const int f = c / 3;
    return PmCorner{f, c - 3 * f};
  }
};

// Wedge mesh augmented with adjacency information.
// Specifically, for each face corner, the opposite corner in the face across the edge.
class AWMesh : public WMesh {
 private:
  struct VF_range;
  struct VV_range;

 public:
  AWMesh() = default;
  // Take the mesh and build its adjacency.
  explicit AWMesh(WMesh&& wmesh) : WMesh(std::move(wmesh)) { build_face_adjacency(); }
  void read(std::istream& is, const PMeshInfo& pminfo);  // Must be empty.
  void write(std::ostream& os, const PMeshInfo& pminfo) const;
  void ok() const;

  // Rendering: common code and data.
  static constexpr int k_Face_visited_mask = 1 << 30;  // The high bit of matid.
  int _cur_frame_mask{0};                              // 0 or k_Face_visited_mask.

  // Rendering using OpenGL.
  // Set the color of each material: its "rgb" if any, else default_color.  Required before rendering the faces.
  void ogl_process_materials(const Pixel& default_color);
  [[nodiscard]] CArrayView<Pixel> ogl_material_colors() const { return _ogl_mat_byte_rgba; }
  void ogl_render_faces_individually(const PMeshInfo& pminfo, int use_texture);
  void ogl_render_faces_strips(const PMeshInfo& pminfo, int use_texture);
  void ogl_render_edges();

  // For the corner with index c = 3 * f + j, whose opposite edge lies between the corners mod3(j + 1) and
  // mod3(j + 2) of face f, _opp[c] is the index of the corner opposite the same edge in the adjacent face, or
  // k_undefined if the edge is on a boundary.  (In contrast, PlyAdjacency::opp() identifies an edge by the corner
  // at its origin.)  Every negative entry equals k_undefined.
  Array<int> _opp;  // Must have 3 times the size of _faces!

  // Returns the face across the edge opposite corner j of face f, or a negative value (not k_undefined) at a boundary.
  [[nodiscard]] int opp_face(int f, int j) const { return _opp[3 * f + j] / 3; }
  // Returns the corner of vertex v in face f.
  [[nodiscard]] PmCorner corner(int v, int f) const { return PmCorner{f, get_jvf(v, f)}; }
  // Return the corner of the same vertex in the next face ccw or clw, or an invalid corner across a boundary.
  [[nodiscard]] PmCorner ccw_corner(PmCorner c) const { return rotated_corner(c, 1); }
  [[nodiscard]] PmCorner clw_corner(PmCorner c) const { return rotated_corner(c, 2); }
  // Make the corners with indices c1 and c2 opposite each other; if one is negative, the other is on a boundary.
  void link_corners(int c1, int c2) {
    if (c1 >= 0) _opp[c1] = c2;
    if (c2 >= 0) _opp[c2] = c1;
  }

  [[nodiscard]] int most_clw_face(int v, int f) const;  // Negative if v is an interior vertex.
  [[nodiscard]] int most_ccw_face(int v, int f) const;  // Negative if v is an interior vertex.
  [[nodiscard]] bool is_boundary(int v, int f) const;
  [[nodiscard]] VF_range ccw_faces(int v, int f) const { return VF_range(*this, v, f); }
  [[nodiscard]] VV_range ccw_vertices(int v, int f) const { return VV_range(*this, v, f); }  // Range over [vv, ff].

  // Split the edge between _faces[f].wedges[j] and _faces[f].wedges[mod3(j + 1)] with interp(v1, v2, frac1).
  void split_edge(int f, int j, float frac1);

  // Fill _opp from _faces (whose wedges must refer to vertices), by matching each half-edge (a, b) with (b, a).
  // Die if any edge is non-manifold or inconsistently oriented, after reporting the first few in face order.  The
  // messages show vertex_labels[v] and face_labels[f] if these are given, and otherwise the indices v and f.
  void build_face_adjacency(CArrayView<int> vertex_labels = CArrayView<int>(nullptr, 0),
                            CArrayView<int> face_labels = CArrayView<int>(nullptr, 0));

 private:
  void apply_vsplit_ancestry(Ancestry* ancestry, int vs, bool isr, int onumwedges, int code, int wvlfl, int wvrfr,
                             int wvsfl, int wvsfr, int wvtfl, int wvtfr);
  Array<Pixel> _ogl_mat_byte_rgba;  // For rendering using OpenGL; size is _materials.num().

  // The corner of the same vertex in the face across the edge opposite corner mod3(c.j + dj).
  [[nodiscard]] PmCorner rotated_corner(PmCorner c, int dj) const {
    const int c2 = _opp[3 * c.f + mod3(c.j + dj)];
    if (c2 < 0) return PmCorner{};
    const auto [f2, j2] = PmCorner::from_index(c2);
    return PmCorner{f2, mod3(j2 + dj)};
  }

  // Returns the corner at which to start a ccw walk about the vertex of corner c, i.e., the most clw corner if the
  // vertex lies on a boundary, or else c itself; and whether the vertex lies on a boundary.
  [[nodiscard]] std::pair<PmCorner, bool> start_corner(PmCorner c) const {
    PmCorner cc = c, last;
    do {
      last = cc;
      cc = clw_corner(cc);
    } while (cc && cc.f != c.f);
    return cc ? std::pair{c, false} : std::pair{last, true};
  }

  struct VF_sentinel {
    int _stopf{k_undefined};  // The face closing the ccw cycle, or k_undefined if v lies on a boundary.
  };

  struct VF_iterator {
    using type = VF_iterator;
    using iterator_concept = std::forward_iterator_tag;
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    VF_iterator(const AWMesh& mesh, PmCorner c) : _mesh(&mesh), _c(c), _beg(true) {}
    VF_iterator() = default;
    [[nodiscard]] bool operator==(const type& rhs) const { return _c.f == rhs._c.f && _beg == rhs._beg; }
    // The faces form a cycle, so only the initial position distinguishes begin() from the end of an interior cycle.
    [[nodiscard]] bool operator==(VF_sentinel s) const { return !_beg && _c.f == s._stopf; }
    [[nodiscard]] int operator*() const noexcept { return ASSERTXX(_c.f >= 0), _c.f; }
    type& operator++() {
      _beg = false;
      const auto [f, j] = _mesh->ccw_corner(_c);
      _c.f = f, _c.j = j;  // With MSVC, assigning the members separately makes the walk much faster than "_c = ...".
      return *this;
    }
    type operator++(int) { return postfix_increment(*this); }
    const AWMesh* _mesh{};
    PmCorner _c;
    bool _beg{};  // True only for begin(), to distinguish it from the end of the cycle.
  };

  struct VF_range : ranges::view_interface<VF_range> {
    VF_range(const AWMesh& mesh, int v, int f) : _mesh(&mesh) {
      const auto [start, is_boundary] = mesh.start_corner(mesh.corner(v, f));
      _start = start;
      _stopf = is_boundary ? k_undefined : f;  // On a boundary, the ccw walk instead falls off the edge.
    }
    [[nodiscard]] VF_iterator begin() const noexcept { return VF_iterator(*_mesh, _start); }
    [[nodiscard]] VF_sentinel end() const noexcept { return VF_sentinel{_stopf}; }
    // Note that size() is not trivially computable.
    const AWMesh* _mesh;
    PmCorner _start;
    int _stopf;
  };

  struct VV_iterator {
    using type = VV_iterator;
    using iterator_concept = std::forward_iterator_tag;
    using value_type = std::pair<int, int>;
    using difference_type = std::ptrdiff_t;
    VV_iterator(const AWMesh& mesh, PmCorner c) : _mesh(&mesh), _c(c) {
      _vv = mesh._wedges[mesh._faces[c.f].wedges[mod3(c.j + 1)]].vertex;
      _stopv = _vv;
      _nextv = mesh._wedges[mesh._faces[c.f].wedges[mod3(c.j + 2)]].vertex;
    }
    VV_iterator() = default;
    [[nodiscard]] bool operator==(const type& rhs) const { return _vv == rhs._vv && _c.f == rhs._c.f; }
    // The lookahead _nextv is set to k_undefined once the last neighbor has been reached.
    [[nodiscard]] bool operator==(std::default_sentinel_t) const { return _vv == k_undefined; }
    [[nodiscard]] std::pair<int, int> operator*() const noexcept {
      return ASSERTXX(_vv != k_undefined), std::pair{_vv, _c.f};
    }
    type& operator++() {
      _vv = _nextv;
      _nextv = k_undefined;
      if (const PmCorner c = _mesh->ccw_corner(_c)) {
        _c = c;
        const int v = _mesh->_wedges[_mesh->_faces[c.f].wedges[mod3(c.j + 2)]].vertex;
        if (v != _stopv) _nextv = v;  // Else the cycle has closed.
      }
      return *this;
    }
    type operator++(int) { return postfix_increment(*this); }
    const AWMesh* _mesh{};
    PmCorner _c;
    int _vv{k_undefined}, _nextv{k_undefined}, _stopv{k_undefined};
  };

  struct VV_range : ranges::view_interface<VV_range> {
    VV_range(const AWMesh& mesh, int v, int f) : _mesh(&mesh), _start(mesh.start_corner(mesh.corner(v, f)).first) {}
    [[nodiscard]] VV_iterator begin() const noexcept { return VV_iterator(*_mesh, _start); }
    [[nodiscard]] std::default_sentinel_t end() const noexcept { return {}; }
    // Note that size() is not trivially computable.
    const AWMesh* _mesh;
    PmCorner _start;
  };

 protected:
  void apply_vsplit(const Vsplit& vspl, const PMeshInfo& pminfo, Ancestry* ancestry = nullptr);
  void undo_vsplit(const Vsplit& vspl, const PMeshInfo& pminfo);
  // Default operator=() and copy_constructor are safe.
 public:  // Hidden.
  void apply_vsplit_private(const Vsplit& vspl, const PMeshInfo& pminfo, Ancestry* ancestry = nullptr);
};

struct PMeshInfo {
  int _read_version{0};
  bool _has_rgb{false};
  bool _has_uv{false};
  bool _has_resid{false};
  bool _has_wad2{false};
  int _tot_nvsplits{0};
  int _full_nvertices{0};
  int _full_nwedges{0};
  int _full_nfaces{0};
  Bbox<float, 3> _full_bbox;
};

// Progressive mesh: contains a base mesh and a sequence of vertex split records.
class PMesh : noncopyable {
 public:
  PMesh();
  PMesh(AWMesh&& awmesh, const PMeshInfo& pminfo);
  // A non-progressive read, through the trailer.
  void read(std::istream& is);  // Die unless empty.
  void write(std::ostream& os) const;
  // The parts of write(), for writing a progressive mesh whose vsplits are generated on the fly: the header and
  // base mesh, then each Vsplit::write(os, info), and then the trailer.
  static void write_header_and_base_mesh(std::ostream& os, const PMeshInfo& info, const AWMesh& base_mesh);
  static void write_trailer(std::ostream& os);
  void truncate_beyond(PMeshIter& pmi);  // Remove all vsplits beyond the iterator.
  void truncate_prior(PMeshIter& pmi);   // Advance the base mesh.
 public:
  friend class PMeshRStream;
  AWMesh _base_mesh;
  Array<Vsplit> _vsplits;
  PMeshInfo _info;

 private:
  static constexpr uchar k_magic_first_byte = 0xFF;  // (Network-order first byte (MSB) of int flclw is <= 127.)
  [[nodiscard]] static PMeshInfo read_header(std::istream& is);
  [[nodiscard]] static bool at_trailer(std::istream& is) { return is.peek() == k_magic_first_byte; }
  // const AWMesh& base_mesh const { return _base_mesh; }
};

// Progressive mesh stream
// Can be either:
//  - read from an existing PMesh, or
//  - read from an input stream, or
//  - read from an input stream and archived to a PMesh.
class PMeshRStream : noncopyable {
 public:
  explicit PMeshRStream(const PMesh& pm);
  explicit PMeshRStream(std::istream& is, PMesh* ppm_construct = nullptr);
  ~PMeshRStream();
  void read_base_mesh(AWMesh* bmesh = nullptr);  // Always call this first!
  [[nodiscard]] const AWMesh& base_mesh();
  [[nodiscard]] bool is_reversible() const { return !!_pm; }
  const Vsplit* next_vsplit();
  const Vsplit* prev_vsplit();                     // Die if !is_reversible().
  [[nodiscard]] const Vsplit* peek_next_vsplit();  // Peek without using it.
  PMeshInfo _info;

 private:
  friend PMeshIter;
  friend PMesh;             // For PMesh::truncate_*().
  std::istream* _is;        // May be nullptr.
  PMesh* _pm;               // May be nullptr.
  int _vspliti{-1};         // Defined if _pm; next to read from _pm->_vsplits; -1 before base_mesh is read.
  Vsplit _tmp_vspl;         // Defined if !_pm.
  bool _vspl_ready{false};  // Defined if !_pm; true if _tmp_vspl is only peeked.
  // If _pm, the vsplit k after the next one (reading it into _pm if needed), or nullptr if past the end.
  [[nodiscard]] const Vsplit* vsplit_ahead(int k);
  AWMesh _lbase_mesh;  // Used to store the base mesh if !_pm.
};

// Progressive mesh iterator (is an AWMesh!).
class PMeshIter : public AWMesh {
 public:
  explicit PMeshIter(PMeshRStream& pmrs);
  bool next() { return next_ancestry(nullptr); }  // Returns success.
  bool prev();                                    // Returns success; die if !_pmrs.is_reversible().
  bool goto_nvertices(int nv) { return goto_nvertices_ancestry(nv, nullptr); }  // Returns success.
  bool goto_nfaces(int nf) { return goto_nfaces_ancestry(nf, nullptr); }        // Within +- 1, favor 0 or -1.
  [[nodiscard]] auto rstream(this auto&& self) -> copy_const_t<decltype(self), PMeshRStream>& { return self._pmrs; }
  [[nodiscard]] GMesh extract_gmesh() const { return AWMesh::extract_gmesh(rstream()._info); }

 private:
  friend class Geomorph;
  friend PMesh;  // For PMesh::truncate_*().
  PMeshRStream& _pmrs;
  bool next_ancestry(Ancestry* ancestry);
  void prefetch_vsplits(bool forward);  // For the vsplits to be applied next (forward) or undone next (!forward).
  bool goto_nvertices_ancestry(int nvertices, Ancestry* ancestry);
  bool goto_nfaces_ancestry(int nfaces, Ancestry* ancestry);
  // Default operator=() is disabled due to reference; default copy_constructor is safe.
};

// Records vertex and wedge ancestry during PM traversal in order to construct geomorphs.
class Ancestry {
 public:
  Array<PmVertexAttrib> _vancestry;
  Array<PmWedgeAttrib> _wancestry;
};

// Geomorph endstates: pair of attributes for a changing vertex.
struct PmVertexAttribG {
  int vertex;
  Vec2<PmVertexAttrib> attribs;
};

// Geomorph endstates: pair of attributes for a changing wedge.
struct PmWedgeAttribG {
  int wedge;
  Vec2<PmWedgeAttrib> attribs;
};

// A geomorph is a mesh which is able to smoothly transition between two endstates.
// It is a mesh together with a list of vertices and wedges that change and their endstates.
// It can be evaluated over a continuous blend parameter 0 <= alpha <= 1.
// It is created by applying a sequence of vsplits to a PM iterator.
class Geomorph : public WMesh {
 public:
  // ** Construction:
  // Create a geomorph from pmi's current mesh to the mesh obtained after applying n vsplits to pmi.
  // Note side-effect on pmi!
  // Returns true if all nvsplits vsplits were applied.  The geomorph must initially be empty.
  [[nodiscard]] bool construct_next(PMeshIter& pmi, int nvsplits);
  // Same up to nvertices
  // Returns success.
  bool construct_goto_nvertices(PMeshIter& pmi, int nvertices);
  // Same up to nfaces (or nfaces - 1)
  // Returns success.
  bool construct_goto_nfaces(PMeshIter& pmi, int nfaces);

  // ** Evaluation:
  // Modify each vertex and wedge attributes of this mesh by linearly interpolating between attribs[0] and attribs[1].
  // Could optimize this by:
  //  (1) creating a list of only the changing attributes  (done)
  //  (2) precomputing (attribs[1] - attribs[0])
  //  (3) renormalizing only normals that vary significantly
  void evaluate(float alpha);  // 0 <= alpha <= 1 (0 == coarse)
 private:
  friend class SGeomorph;
  Array<PmVertexAttribG> _vgattribs;
  Array<PmWedgeAttribG> _wgattribs;
  enum class EWant { vsplits, nvertices, nfaces };
  bool construct(PMeshIter& pmi, EWant want, int num);
  // Default operator=() and copy_constructor are safe.
};

// A simple mesh is one in which wedges are converted to vertices:  faces -> vertices
// This means that geometry information (vertex positions) may be duplicated.
// The PM representation should not operate on such meshes directly because vsplits would tear the surface
//   (unless complicated constraints were introduced to keep duplicated vertices together which is essentially what
//    WMesh does.)

// Simple vertex attributes.
struct PmSVertexAttrib {
  PmVertexAttrib v;
  PmWedgeAttrib w;
};

void interp(PmSVertexAttrib& a, const PmSVertexAttrib& a1, const PmSVertexAttrib& a2, float frac1);

struct PmSVertex {
  PmSVertexAttrib attrib;
};

struct PmSFace {
  Vec3<int> vertices;
  PmFaceAttrib attrib;
};

struct PmSVertexAttribG {
  int vertex;
  Vec2<PmSVertexAttrib> attribs;
};
static_assert(std::is_standard_layout_v<PmSVertexAttribG>);
static_assert(std::is_trivially_default_constructible_v<PmSVertexAttribG>);
static_assert(std::is_trivially_copyable_v<PmSVertexAttribG>);

// Simple mesh: faces -> vertices.
// Split wedges into independent vertices.
class SMesh {
 public:
  explicit SMesh(const WMesh& wmesh);
  [[nodiscard]] GMesh extract_gmesh(int has_rgb, int has_uv) const;

 public:
  Materials _materials;
  Array<PmSVertex> _vertices;
  Array<PmSFace> _faces;
  // Default operator=() and copy_constructor are safe.
};

// Simple geomorph.
// Efficiency trade-off:
// - a simple mesh is quicker to render since there is one less level of indirection (no wedges).
// - but, it may be more expensive to geomorph since duplicated vertex positions must be interpolated separately.
class SGeomorph : public SMesh {
 public:
  explicit SGeomorph(const Geomorph& geomorph);
  void evaluate(float alpha);  // 0 <= alpha <= 1 (0 == coarse)
  [[nodiscard]] GMesh extract_gmesh(int has_rgb, int has_uv) const;

 private:
  Array<PmSVertexAttribG> _vgattribs;
  // Default operator=() and copy_constructor are safe.
};

//----------------------------------------------------------------------------

inline Vec3<int> WMesh::face_vertices(int f) const {
  Vec3<int> vertices;
  for_int(j, 3) vertices[j] = _wedges[_faces[f].wedges[j]].vertex;
  return vertices;
}

inline Vec3<Point> WMesh::face_points(int f) const {
  Vec3<Point> points;
  for_int(j, 3) points[j] = _vertices[_wedges[_faces[f].wedges[j]].vertex].attrib.point;
  return points;
}

#if defined(HH_DEBUG)
inline int WMesh::get_jvf(int v, int f) const {
  ASSERTX(_vertices.ok(v));
  ASSERTX(_faces.ok(f));
  for_int(j, 3) {
    if (_wedges[_faces[f].wedges[j]].vertex == v) return j;
  }
  assertnever("");
}
inline int WMesh::get_wvf(int v, int f) const { return _faces[f].wedges[get_jvf(v, f)]; }
#else
inline int WMesh::get_jvf(int v, int f) const {
  return _wedges[_faces[f].wedges[0]].vertex == v ? 0 : _wedges[_faces[f].wedges[1]].vertex == v ? 1 : 2;
}
inline int WMesh::get_wvf(int v, int f) const {
  int w0 = _faces[f].wedges[0];
  if (_wedges[w0].vertex == v) return w0;
  int w1 = _faces[f].wedges[1];
  if (_wedges[w1].vertex == v) return w1;
  int w2 = _faces[f].wedges[2];
  return w2;
}
#endif  // defined(HH_DEBUG)

inline bool Vsplit::adds_two_faces() const { return vlr_offset1 > 1; }

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_PMESH_H_
