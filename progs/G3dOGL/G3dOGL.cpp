// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#define DEF_SR
#define DEF_SC

#include "Hw.h"

#include <cstring>  // memcpy()

#include "libHh/A3dStream.h"
#include "libHh/Args.h"
#include "libHh/Array.h"
#include "libHh/ConsoleProgress.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/Image.h"
#include "libHh/MathOp.h"
#include "libHh/MeshOp.h"  // Vnors
#include "libHh/PMesh.h"
#include "libHh/Parallel.h"
#include "libHh/PlyMesh.h"
#include "libHh/Polygon.h"
#include "libHh/RangeOp.h"  // sort()
#include "libHh/SrMesh.h"   // DEF_SR
#include "libHh/StringOp.h"
#include "libHh/Timer.h"
#include "libHh/Vec.h"
#include "libHh/Video.h"
#include "progs/G3dOGL/HB.h"
#include "progs/G3dOGL/NormalMapping.h"
#include "progs/G3dOGL/ScGeomorph.h"         // DEF_SC
#include "progs/G3dOGL/SimplicialComplex.h"  // DEF_SC
#include "progs/G3dOGL/SplitRecord.h"        // DEF_SC

using namespace hh;

#define ALLOW_LOD  // Comment this out to minimize space usage.

namespace hh {

extern bool g_is_ati;  // Used in PMesh_ogl.cpp.
bool g_is_ati = false;

}  // namespace hh

namespace g3d {

extern string statefile;   // To modify statefile name.
extern float fchange;      // To get constant speed sliders.
extern bool input;         // To detect EOF for -picture.
extern bool killeof;       // To allow -hidden without a picture.
extern bool output;        // To output lod changes.
extern Frame tview;        // To let SR access view matrix.
extern int info;           // For SR diagnostics.
extern string g_filename;  // To override filename for ob1.
extern float lod_level;    // In movie/video.
extern const string& object_filename(int obn);
extern void UpdateOb1Bbox(const Bbox<float, 3>& bbox);
extern void UpdateOb1Points(CArrayView<Point> points);
extern void update_lod();
extern float override_frametime;
extern bool lod_mode;
extern bool statefile_explicit;

}  // namespace g3d

namespace {

struct Slider {
  string name;
  float* val;
};

constexpr int k_max_object = 2048;  // Should be >= objects::MAX.

// const string k_default_geometry = "600x600+0+0";
// const string k_default_geometry = "1000x1000+0+0";
const string k_default_geometry = "1000x1000+150+0";
constexpr float k_default_hither = .1f;
constexpr float k_default_yonder = BIGFLOAT;
constexpr bool lod_use_nvertices = true;  // Lod input/output uses #vertices, not slider.

struct DerivedHw : Hw {
  bool key_press(string s) override;
  void button_press(int butnum, bool pressed, const Vec2<int>& yx) override;
  void wheel_turn(float v) override;
  void draw_window(const Vec2<int>& dims) override;
  void input_received() override {
    if (_finpu) _finpu();
  }
  void (*_finpu)(){nullptr};
};

DerivedHw hw;

bool quickmode;  // Draw quick segments.
int quicki;      // Draw every quicki'th segment.
bool butquick;   // Do quickmode when button is pressed.
bool mdepthcue;
bool antialiasing;
int thickboundary = 2;
int thicksharp = 2;
int thicknormal = 1;
int thicka3d = 1;
float thickpoint = 2.f;  // Was 1.f.
bool perspec = true;
bool uvtopos;
bool slidermode;
bool dbuffer;
bool picture;
bool inpicture;
std::optional<ConsoleProgress> movie_cprogress;
int movie_nframes;
string movie_root_name;
bool movie_desire_video;
std::optional<Video> movie_video;
int movie_frame;
bool cullbackedges = true;
bool outside_frustum;
float frustum_frac = 1.4f;
float hither;
float yonder;
float ambient;
float lightsource;
Vec3<float> backfacec;
float fdisplacepolygon = 1.f;
float flinewidth = 1.f;
float sphereradius = 0.f;  // Was .005.
Array<string> texturemaps;
Array<string> normalmaps;
bool texturelit = true;
int texturenormal = -1;    // -1: unassigned; 0: false; 1: true.
float texturescale = 0.f;  // 0 == no wrapping
bool worldlight;
int anisotropy = 1;
bool noinfo;
bool g_twosided = getenv_bool("G3D_TWOSIDED");        // No green ever.
const int g_twolights = getenv_int("G3D_TWOLIGHTS");  // 0, 1, 2
// Whether to draw the lit faces of an object whose back faces are visible in two one-sided passes (see
// draw_lit_faces()) rather than with GL_LIGHT_MODEL_TWO_SIDE.  This is the default with an NVIDIA GPU, on which
// two-sided lighting is slow (Windows, RTX 3080 Ti, Dec 2026: 7.7 ms versus 0.32 ms per frame at 1000x750);
// G3D_TWO_PASS_LIGHTING=0 or 1 overrides it.
bool g_two_pass_lighting;

bool use_dl = true;
Set<int> svalid_dl;
bool defining_dl = false;
bool was_using_dl = false;

float real_zoom;
float view_zoom;
Frame tpos;
Frame tcam;
bool (*fkeyp)(const string& s);
void (*fbutp)(int butnum, bool pressed, bool shift, const Vec2<float>& yx);
void (*fwheel)(float v);
void (*fdraw)();

// string imagefilename="| Filterimage -to jpg | clip";
// string imagefilename="| Filterimage -to jpg >~/tmp/v.jpg";
// string imagefilename="| Filterimage -to png >c:/hh/tmp/v.png";
string imagefilename = "| Filterimage -to png | write_to_desktop";
bool is_window;      // Window is open and drawable.
Vec2<int> win_dims;  // Window dimensions.
Vec2<float> tzp;
float edgeoffset;
Frame tcami;
Frame feyetomodel;
// Frame fpostomodel;
int cob = 1;      // As in g3d::cob, before HB::set_current_object() is first called.
bool lquickmode;  // Is quickmode active now?
bool lshading;
bool lsmooth;
bool ledges;
bool lcullface;
bool lreverse_cull;
int button_active;
int num_concave;
bool texture_active;           // Show the texture maps of the objects that have any.
bool colormap_active = true;   // If texture_active, show the color texture maps.
bool normalmap_active = true;  // If texture_active, show the normal maps.

// State of the current object, set by setup_ob().
bool lcolormap;   // The faces show a color texture map.
bool lnormalmap;  // The faces are shaded using a normal map.
bool ltexture;    // Either of these, so the faces need texture coordinates.

int strip_lines;  // 0..2

string edgecolor;                // If "", see edge_color().
Pixel pix_edgecolor;             // The color edgecolor, or black.
string sharpedgecolor = "blue";  // Was "#FFFF40".
Pixel pix_sharpedgecolor;
string bndedgecolor = "blue";  // Was "#FFFF40".
Pixel pix_bndedgecolor;
Vec2<float> yx_pointer_old;
const Frame k_eye_to_gleye{Vector(0.f, 0.f, -1.f), Vector(-1.f, 0.f, 0.f), Vector(0.f, 1.f, 0.f),
                           Point(0.f, 0.f, 0.f)};
constexpr float k_one_slider_left_thresh = 0.2f;  // Left area of screen for 1 slider.
const Vector k_lightdir_eye0{-1.f, -.6f, .3f};
const Vector k_lightdir_eye1{+1.f, +.6f, -.3f};

struct Color {
  Pixel d;
  Pixel s;
  float g;
};

struct VertexLOD {
  Point Opos;
  Point Npos;
  Vector Onor;
  Vector Nnor;
  Pixel Od;
  Pixel Nd;
  Uv Ouv;
  Uv Nuv;
};

struct CornerLOD {
  Vector Onor;
  Vector Nnor;
  Pixel Od;
  Pixel Nd;
};

#if defined(ALLOW_LOD)
HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, VertexLOD, v_lod);
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, CornerLOD, c_lod);
#else
VertexLOD& v_lod(Vertex) { assertnever(""); }
CornerLOD& c_lod(Corner) { assertnever(""); }
#endif

HH_SAC_ALLOCATE_FUNC(Mesh::MFace, Vector, f_pnor);

const FlagMask mflag_f_colors = Mesh::allocate_flag();
const FlagMask fflag_color = Mesh::allocate_Face_flag();
HH_SAC_ALLOCATE_FUNC(Mesh::MFace, Pixel, f_color);

const FlagMask mflag_v_colors = Mesh::allocate_flag();
const FlagMask vflag_color = Mesh::allocate_Vertex_flag();
HH_SAC_ALLOCATE_FUNC(Mesh::MVertex, Pixel, v_color);

const FlagMask mflag_c_colors = Mesh::allocate_flag();
const FlagMask vflag_c_color = Mesh::allocate_Vertex_flag();
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, Pixel, c_color);

const FlagMask vflag_unique_nors = Mesh::allocate_Vertex_flag();  // v_lod.{Onor,Nnor}
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, Vector, c_nor);

const FlagMask mflag_uv = Mesh::allocate_flag();
HH_SAC_ALLOCATE_FUNC(Mesh::MCorner, Uv, c_uv);

const Pixel k_color_invalid{0xCD, 0xAB, 0xFF, 0x00};
bool lmcad;    // lmcolor() state.
Pixel curcol;  // Current color (for lines and points).
Color matcol;  // Material color (for polygons).

// Default color for polygons  (was (.9f, .6f, .4f) before 2002-01-17.
// const A3dVertexColor k_default_color{A3dColor(.8f, .5f, .4f), A3dColor(.5f, .5f, .5f), A3dColor(4.f, 0.f, 0.f)};
const A3dVertexColor k_default_color{A3dColor(.6f, .6f, .6f), A3dColor(.5f, .5f, .5f), A3dColor(4.f, 0.f, 0.f)};

// Default color for polylines and points  (was 1.f, 1.f, 1.f,  0.f, 0.f, 0.f,  1.f, 0.f, 0.f).
const A3dVertexColor k_default_poly_color{A3dColor(0.f, 0.f, 0.f), A3dColor(0.f, 0.f, 0.f), A3dColor(1.f, 0.f, 0.f)};

// Default color for mesh polygons (now defined in meshcold, meshcols, meshcolp, meshca).
// const A3dVertexColor MESHCOL{A3dColor(.8f, .5f, .4f), A3dColor(.5f, .5f, .5f), A3dColor(4.f, 0.f, 0.f)};
Color mesh_color;
Color lmesh_color;  // The material of the current object, set by setup_ob().
Color cusp_color;

struct Node : noncopyable {
  virtual ~Node() = default;
  enum class EType { polygon, line, point };
  EType _type;  // Faster than virtual function or dynamic_cast() or hh::dynamic_exact_cast(), and avoids RTTI.
 protected:
  explicit Node(EType type) : _type(type) {}
};

struct NodePolygon : Node {
  NodePolygon() : Node(Node::EType::polygon) {}
  Polygon poly;
  Vector pnor;
  Array<Vector> vnors;
  Array<Color> colors;
};

struct NodeLine : Node {
  NodeLine() : Node(Node::EType::line) {}
  Array<Point> pa;
  Array<Pixel> colors;
};

struct NodePoint : Node {
  NodePoint() : Node(Node::EType::point) {}
  Point p;
  Pixel color;
};

struct Texture {
  GLuint texture_name{0};  // Zero if there is no texture.
  Vec2<int> dims{0, 0};
  [[nodiscard]] explicit operator bool() const { return texture_name != 0; }
};

// The texture maps of an object, loaded when it is first drawn with textures.
struct ObTextures {
  Texture color, normal;
};

Map<int, ObTextures> g_ob_textures;  // The key is the object number.

// The files of the texture maps of an object; an empty name means none.
struct ObTextureFiles {
  string color, normal;
};

Array<ObTextureFiles> g_ob_texture_files;  // Those given as arguments, for objects 1, 2, ...

// By default, a progressive mesh is shown at full resolution but with at most this number of faces, unless the
// environment variable PM_LOD_MAX_INITIAL_NFACES sets another limit (or none if -1).
constexpr int k_default_max_initial_pm_nfaces = 500'000;

// A progressive mesh, traversed to a level of detail.
struct PmState {
  // Both constructors set the initial level of detail.
  explicit PmState(unique_ptr<PMesh> pmesh_);  // A progressive mesh that is completely read.
  explicit PmState(unique_ptr<RFile> file_);   // A progressive mesh whose vsplits are read from a file as needed.
  ~PmState();
  // Whether draw() renders the mesh from OpenGL buffer objects (in which case it is not put in a display list).
  [[nodiscard]] bool uses_buffers() const;
  // As given by an input "lod_log" command, with the position t of the logarithmic slider.
  void set_lod_slider(float t);
  void draw();
  void wrap_draw(bool show);  // Process (!show) or draw (show) its LOD slider.
  void set_lod(float lod);    // As given by an input "lod" command.
  bool key_press(char ch);    // Returns true if recognized.
  unique_ptr<RFile> file;     // If nonnull, the file from which pmrs reads the vsplits that pmesh does not yet have.
  unique_ptr<PMesh> pmesh;
  PMeshRStream pmrs;
  PMeshIter pmi;
  float lod_level{0.f};  // Fraction of the vsplits that are applied.

 private:
  float shared_slider_applied{-1.f};  // The shared slider position that lod_level last adopted.
  // OpenGL buffer objects, refilled after each change of the level of detail: the position of each wedge, the
  // wedges themselves (whose normal, rgb, and uv are read with a stride), the vertex indices of the triangles
  // grouped by material, and those of the edges.
  // With flat shading (buffers_flat), flat_buffers replace buffers[1] and buffers[2]: the interleaved position,
  // normal, and any uv of each vertex (see fill_flat_vertex_buffer()), and the vertex indices of the triangles.
  Vec4<unsigned> buffers{0u, 0u, 0u, 0u};
  Vec2<unsigned> flat_buffers{0u, 0u};
  bool buffers_filled{false}, edge_buffer_filled{false};
  bool buffers_reordered{false};  // Whether the triangles are in the order of an adjacency walk.
  bool buffers_flat{false};       // Whether the faces are in flat_buffers.
  int flat_stride{0};             // The byte size of a vertex in flat_buffers[0].
  struct MaterialRange {
    int matid, start, count;
  };
  Array<MaterialRange> material_ranges;  // Ranges of triangle indices in buffers[2].
  int num_edge_indices{0};
  [[nodiscard]] bool flat_shaded() const;  // Whether the faces are drawn from flat_buffers.
  void fill_buffers(bool reorder);
  void fill_edge_buffer();
  void draw_faces_from_buffers(int use_texture);
  void draw_faces_immediate(int use_texture);  // Draw the faces in immediate mode (possibly into a display list).
  void draw_edges_from_buffers();
  void draw_edges_in_uv_domain() const;  // For uvtopos (an immediate-mode path).
  void init_lod();
  [[nodiscard]] float nv_ratio() const;
  void change_lod(float lod);  // Set the level chosen by the user, and share its slider position.
  void sync_shared_lod();      // Adopt the shared slider position if it has changed.
  void update_lod(bool output = true);
};

// A PLY mesh (or point set), with the data derived from it for drawing.
struct PlyState {
  explicit PlyState(unique_ptr<PlyMesh> ply);
  ~PlyState();
  // Whether draw() renders the mesh from OpenGL buffer objects (in which case it is not put in a display list).
  [[nodiscard]] bool uses_buffers() const;
  void draw();
  unique_ptr<PlyMesh> _ply;  // Its normals are computed in draw() if absent and needed.

 private:
  Array<Vec2<int>> _edges;  // Each edge of the faces once, computed when first drawn.
  // The edges of the element "edge" that have the flag "sharp" (by their PLY vertices).
  Array<Vec2<int>> _sharp_edges;
  Array<Vec2<int>> _boundary_edges;  // The edges with a single adjacent face, computed when first drawn.
  bool _boundary_edges_computed{false};
  // The edges in _edges that coincide with _sharp_edges as mesh edges, and thus include both copies of a sharp edge
  // at a uv seam; computed when first drawn in the uv domain.
  Array<Vec2<int>> _uv_sharp_edges;
  bool _all_triangles;  // Whether all faces are triangles.
  // OpenGL buffer objects: the vertex attributes, the vertex indices of the triangles, and those of the edges.
  Vec3<unsigned> _buffers{0u, 0u, 0u};
  int _num_triangle_indices{0};
  Array<int> _new_index;  // The renumbering of the vertices in _buffers[0], to fill the edge buffer when first needed.
  bool _edge_buffer_filled{false};
  // The interleaved vertex attributes in _buffers[0]: the byte size of a vertex, and the byte offsets of its normal,
  // color, and uv after its position (or -1 if absent).
  int _stride{0}, _offset_normals{-1}, _offset_colors{-1}, _offset_uvs{-1};
  // For flat shading, OpenGL buffer objects with the vertex attributes and the vertex indices of the triangles, in
  // which the last vertex of each triangle carries the normal of its face.
  Vec2<unsigned> _flat_buffers{0u, 0u};
  // The interleaved vertex attributes in _flat_buffers[0]: the byte size of a vertex, whose normal follows its
  // position, and the byte offset of its uv (or -1 if absent).
  int _flat_stride{0}, _flat_offset_uvs{-1};
  void compute_edges();
  void compute_boundary_edges();
  void compute_uv_sharp_edges();
  void create_buffers();
  void create_flat_buffers();
  void draw_from_buffers(bool faces, bool has_rgb);
  // Draw the faces (or the points if there are none) in immediate mode (possibly into a display list).
  void draw_faces_immediate() const;
  void draw_edges_immediate();              // Likewise for the edges.
  void draw_edges_from_corner_uvs() const;  // For uvtopos (an immediate-mode path).
};

class GxObject {
 public:
  ~GxObject() { assertx(!_opened); }
  void open(bool todraw) {
    assertx(!_opened);
    _opened = true;
    s_idraw = todraw;
  }
  void add(const A3dElem& el);
  void close();
  void morph(float finterp);
  [[nodiscard]] CArrayView<unique_ptr<Node>> traverse() const {
    assertx(!_opened);
    return _arn;
  }
  GMesh* _mesh{nullptr};
  unique_ptr<PmState> _pms;
  unique_ptr<PlyState> _ply_state;
  bool _points_are_uncolored{false};  // Its A3d elements are all black points, drawn in the foreground color.

 private:
  bool _opened{false};
  Array<unique_ptr<Node>> _arn;
  static bool s_idraw;  // Draw elements as they are added.
  void append(unique_ptr<Node> n);
};

class GxObjects {
 public:
  GxObjects();
  Vec<Frame, k_max_object> t;
  Vec<bool, k_max_object> vis;
  Vec<bool, k_max_object> cullface;      // Backface culling (polygon normal).
  Vec<bool, k_max_object> reverse_cull;  // Reverse direction of culling.
  Vec<bool, k_max_object> shading;       // Shade the polygons.
  Vec<bool, k_max_object> smooth;        // Compute normals at vertices.
  Vec<bool, k_max_object> edges;         // Show polygon edges.
  [[nodiscard]] int min_segn() const { return _imin; }
  [[nodiscard]] int max_segn() const { return _imax; }
  void clear(int segn);
  void open(int segn);
  void add(const A3dElem& el) {
    assertx(_segn != -1);
    _ob[_segn]->add(el);
  }
  void close() {
    assertx(_segn != -1);
    _ob[_segn]->close();
    _segn = -1;
  }
  void make_link(int oldsegn, int newsegn);
  [[nodiscard]] bool defined(int segn) const { return !!obp(segn); }  // Recursion on links not permitted.
  [[nodiscard]] GxObject& operator[](int i) { return *assertx(obp(i)); }
  [[nodiscard]] GxObject& opened() {
    assertx(_segn != -1);
    return *_ob[_segn];
  }

 private:
  int _imin{k_max_object};
  int _imax{0};
  // If _link[i], is a link to GxObject _link[i].
  Vec<int, k_max_object> _link;
  Vec<unique_ptr<GxObject>, k_max_object> _ob;
  int _segn{-1};
  [[nodiscard]] GxObject* obp(int i) const;
};

bool GxObject::s_idraw;

GxObjects g_xobs;

// *** PM stuff (progressive mesh of an object)

bool pm_slider_hidden;  // Hide the LOD slider of the progressive mesh of the current object ('DS').
// Unless G3D_PER_OBJECT_LOD is set, the LOD sliders of the progressive meshes of all objects share one position, so
// that all show the same relative level of detail on the logarithmic scale.  It is unset until a slider changes.
const bool g_per_object_lod = getenv_bool("G3D_PER_OBJECT_LOD");
std::optional<float> g_shared_lod_slider;
// With G3D_OUTPUT_LOD_LOG, a change of LOD is output as "lod_log <slider position>" rather than "lod <#vertices>".
const bool g_lod_output_log = getenv_bool("G3D_OUTPUT_LOD_LOG");

// *** SR stuff (selective refinement)

bool sr_mode;
#if defined(DEF_SR)
void read_sr(const string& filename);
void draw_sr();
void sr_wrap_draw(bool show);
void sr_pre_space();
bool sr_key_press(char ch);
float sr_screen_thresh = 0.005f;
float sr_regulatenf = 0.f;  // Could be int except for sliders.
// Observation: sr_gain should be set approximately equal to sr_fracvtrav.
// The fact that they should be proportional is intuitive: the number of frames necessary to visit
//  all active vertices is  1.f / sr_fractrav; therefore the regulator factor should be modified
//  as pow(factor, sr_fractrav) in order to obtain the same affect.
// The fact that they have the same scale is likely luck and platform-dependent.
float sr_fracvtrav = 1.f;
float sr_gain = 1.f;
int sr_gtime = 32;
#endif

// *** SC stuff

bool sc_mode;
bool psc_mode;
bool sc_gm_mode;
bool hpix;
#if defined(DEF_SC)
void read_sc(const string& filename);
void read_psc(const string& filename);
void draw_sc();
void psc_wrap_draw(bool show);
void psc_set_lod(float lod);
// Geomorph.
void read_sc_gm(const string& filename);
void sc_gm_wrap_draw(bool show);
void sc_gm_set_lod(float lod);
void draw_sc_gm(const SimplicialComplex& kmesh);
Vec<ScGeomorph, 20> Gmorphs;  // Has to be here because of draw_all.
int sc_gm_morph = 0;
int sc_gm_num = -1;
bool psc_key_press(char ch);
#endif

// *** Sliders

// The progressive mesh whose LOD slider is active: that of the current object if it has vsplits, unless a mode
// (SR, PSC, or SC geomorph) takes over the slider.
PmState* slider_pm() {
  if (sr_mode || psc_mode || sc_gm_mode || !g_xobs.defined(cob)) return nullptr;
  PmState* pms = g_xobs[cob]._pms.get();
  return pms && pms->pmesh->_info._tot_nvsplits > 0 ? pms : nullptr;
}

// Whether the mouse button pressed at yx_pointer_old acts on a slider.
bool pointer_in_slider() {
  const bool in_left_area = yx_pointer_old[1] < k_one_slider_left_thresh;
  if (psc_mode || sc_gm_mode) return slidermode && in_left_area;
  if (slider_pm()) return !pm_slider_hidden && in_left_area;
  return slidermode;
}

// *** lighting

Pixel pack_color(const A3dColor& col) { return Vector4(col[0], col[1], col[2], 1.f).pixel(); }

// Unlit colors.

void initialize_unlit() {
  if (!lmcad) return;
  lmcad = false;
  glDisable(GL_LIGHTING);
  glDisable(GL_COLOR_MATERIAL);
  assertx(curcol == k_color_invalid);
  matcol.d = k_color_invalid;
  matcol.s = k_color_invalid;
  matcol.g = -1.f;
}

void update_cur_color2(const Pixel& col) {
  assertx(!lmcad);
  curcol = col;
  glColor4ubv(col.data());
}

inline void update_cur_color(const Pixel& col) {
  if (col != curcol) update_cur_color2(col);
}

// Set the color (for lines and points) to the foreground color of the theme.
void set_color_to_foreground() {
  assertx(!lmcad);
  hw.set_color_to_foreground();
  curcol = k_color_invalid;  // (The cached color no longer matches.)
}

// Returns the color of the ordinary edges (neither sharp nor boundary) of the current object.  By default, edges
// without any faces behind them have the foreground color, to be visible also in a dark theme.
Pixel edge_color() { return edgecolor == "" && !lshading ? hw.foreground_color() : pix_edgecolor; }

// Lit colors.

void initialize_lit() {
  if (lmcad) return;
  lmcad = true;
  glEnable(GL_LIGHTING);
  glColorMaterial(g_twosided ? GL_FRONT_AND_BACK : GL_FRONT, GL_AMBIENT_AND_DIFFUSE);
  glEnable(GL_COLOR_MATERIAL);
  assertx(matcol.d == k_color_invalid);
  assertx(matcol.s == k_color_invalid);
  assertx(matcol.g == -1);
  curcol = k_color_invalid;
}

inline void fast_update_mat_diffuse(const Pixel& cd) {
  matcol.d = cd;
  glColor4ubv(matcol.d.data());
}

void update_mat_color2(const Color& col) {
  assertx(lmcad);
  if (col.g != matcol.g) {
    matcol.g = col.g;
    const float shininess = min(matcol.g, 128.f);  // OpenGL limit is 128.
    glMaterialf(g_twosided ? GL_FRONT_AND_BACK : GL_FRONT, GL_SHININESS, shininess);
  }
  if (col.s != matcol.s) {
    matcol.s = col.s;
    glMaterialfv(g_twosided ? GL_FRONT_AND_BACK : GL_FRONT, GL_SPECULAR, Vector4(matcol.s).data());
  }
  if (col.d != matcol.d) fast_update_mat_diffuse(col.d);
  curcol = k_color_invalid;
}

inline void update_mat_color(const Color& col) {
  if (col.d != matcol.d || col.s != matcol.s || col.g != matcol.g) update_mat_color2(col);
}

inline void maybe_update_mat_diffuse(const Pixel& cd) {
  if (cd != matcol.d) fast_update_mat_diffuse(cd);
}

// *** normal mapping

unique_ptr<NormalMapping> pnormalmap;

bool normalmap_init() {
  if (!pnormalmap && NormalMapping::is_supported()) pnormalmap = make_unique<NormalMapping>();
  return !!pnormalmap;
}

void normalmap_setlight(const Vector& lightdirmodel, const Vector& eyedirmodel, float lambient) {
  assertx(pnormalmap)->set_parameters(lightdirmodel, eyedirmodel, lambient, lightsource, lcolormap);
}

void normalmap_activate() { assertx(pnormalmap)->activate(); }

void normalmap_deactivate() { assertx(pnormalmap)->deactivate(); }

// ***

bool bigfont() { return HB::get_font_dims()[1] > 9; }

void invalidate_dls() { svalid_dl.clear(); }

inline Vector interp_normal(const Vector& n1, const Vector& n2, float f1) { return ok_normalized(interp(n1, n2, f1)); }

inline Pixel interp_color(const Pixel& c1, const Pixel& c2, int f1, int f2) {
  ASSERTX(f1 + f2 == 256);
  return ((Vector4i(c1) * f1 + Vector4i(c2) * f2 + 128) >> 8).pixel();
}

// ***

void do_movie(Args& args) {
  picture = true;
  if (!g3d::override_frametime) g3d::override_frametime = 1.f / 60.f;  // 60fps
  movie_nframes = args.get_int();
  assertx(movie_nframes >= 2);
  movie_root_name = args.get_filename();
  movie_cprogress.emplace();
  movie_desire_video = false;
  if (0) use_dl = false;
}

// G3dOGL -video 360 movie.mp4 -noinfo 1 -geom 800x800 -key iiJDm ~/data/mesh/cat.m.
void do_video(Args& args) {
  picture = true;
  if (!g3d::override_frametime) g3d::override_frametime = 1.f / 60.f;  // 60fps
  movie_nframes = args.get_int();
  assertx(movie_nframes >= 2);
  movie_root_name = args.get_filename();
  movie_cprogress.emplace();
  movie_desire_video = true;
  if (0) use_dl = false;
}

void do_texturemap(Args& args) {
  const string filename = args.get_filename();
  texturemaps.push(filename);
}

void do_normalmap(Args& args) {
  const string filename = args.get_filename();
  normalmaps.push(filename);
}

// Assign the files given as arguments to the objects.
void assign_texture_files() {
  g_ob_texture_files.init(max(texturemaps.num(), normalmaps.num()));
  const auto assign = [](string& file, const string& name) {
    if (name == "none") return;
    if (file != "") assertnever("Object has two normal maps, '" + file + "' and '" + name + "'");
    file = name;
  };
  for_int(i, normalmaps.num()) assign(g_ob_texture_files[i].normal, normalmaps[i]);
  for_int(i, texturemaps.num()) {
    const string& name = texturemaps[i];
    const bool is_normal = texturenormal >= 0 ? texturenormal > 0 : name.contains(".nor");
    assign(is_normal ? g_ob_texture_files[i].normal : g_ob_texture_files[i].color, name);
  }
}

// *** Hw callback functions

bool DerivedHw::key_press(string s) { return fkeyp(s); }

void DerivedHw::button_press(int butnum, bool pressed, const Vec2<int>& yx) {
  // Control-left acts as the middle button (e.g., on a laptop trackpad), also on the matching button release.
  static bool control_left = false;
  if (butnum == 1) {
    if (pressed) control_left = get_key_modifier(EModifier::control);
    if (control_left) butnum = 2;
  }
  const Vec2<float> yxf = convert<float>(yx) / convert<float>(win_dims);
  if (pressed) yx_pointer_old = yxf;
  const bool shift = get_key_modifier(EModifier::shift);
  const bool in_slider = pointer_in_slider();
  if (pressed) {
    was_using_dl = use_dl;
    if (in_slider) {
      hw.redraw_later();
      use_dl = false;
    } else {
      fbutp(butnum, pressed, shift, yxf);
    }
    if (butnum <= 3) button_active = butnum;
  } else {
    if (in_slider) {
      use_dl = was_using_dl;
      was_using_dl = false;
      if (g3d::output) std::cout << "lod -1\n" << std::flush;
    } else {
      fbutp(butnum, pressed, shift, yxf);
    }
    button_active = 0;
  }
  if (butquick) {
    invalidate_dls();
    hw.redraw_now();
  }
}

void DerivedHw::wheel_turn(float v) { fwheel(v); }

void DerivedHw::draw_window(const Vec2<int>& dims) {
  // With HH_TIMELINE, stamp the drawing of the first two frames, each completed by the GPU.  (Environment variable
  // HW_GL_FINISH instead completes every frame, after presenting it; see libHw*/Hw.cpp.)
  static const bool timeline_enabled = getenv_bool("HH_TIMELINE");
  static int nframes = 0;
  const bool stamp = timeline_enabled && nframes++ < 2;
  if (stamp) stamp_timeline(nframes == 1 ? "draw1_begin" : "draw2_begin");
  is_window = true;
  win_dims = dims;
  fdraw();
  if (stamp) glFinish(), stamp_timeline(nframes == 1 ? "draw1_end" : "draw2_end");
}

int g_pthick;

void reset_thickness() { g_pthick = -1; }

void set_thickness2(int vthick) {
  static bool done = false;
  static bool line_width_supported = false;
  if (!done) {
    done = true;
    // More recent: GL_ALIASED_LINE_WIDTH_RANGE, GL_SMOOTHED_LINE_WIDTH_RANGE.
    Vec2<float> min_max;
    glGetFloatv(GL_LINE_WIDTH_RANGE, min_max.data());
    if (getenv_bool("OPENGL_DEBUG")) SHOW("line_width_range", min_max);  // Often [0.5, 10]; but [1, 1] on WSL.
    line_width_supported = min_max[1] > 1.f;
  }
  if (vthick != 1 && !line_width_supported) vthick = 1;
  g_pthick = vthick;
  if (vthick > 1) {
    if (antialiasing) glDisable(GL_LINE_SMOOTH);
    glLineWidth(float(g_pthick));
  } else {
    if (antialiasing) glEnable(GL_LINE_SMOOTH);
    glLineWidth(float(max(g_pthick, 1)));
  }
}

inline void set_thickness(int vthick) {
  if (vthick != g_pthick) set_thickness2(vthick);
}

void space_init() {
  if (yonder <= hither * 1.0001f) yonder = hither * 1.0001f;
  lquickmode = quickmode || (butquick && button_active);
  tzp = twice(.5f) / (view_zoom * convert<float>(win_dims) / float(min(win_dims)));
  const float cedgeoffset = 4.2e-3f;
  edgeoffset = cedgeoffset * view_zoom * fdisplacepolygon;
  dummy_use(edgeoffset);
}

// Find largest texture max_yx with specified internal format and aspect.
Vec2<int> find_max_texture(GLenum internal_format, const Vec2<int>& yx_aspect, int border, int max_mipmap_level) {
  Vec2<int> max_yx = twice(0);
  assertx(!gl_report_errors());
  Vec2<int> yx;
  int level_offset;
  {
    if (yx_aspect[1] > yx_aspect[0]) {
      yx = V(1, yx_aspect[1] / yx_aspect[0]);
      level_offset = int_floor_log2(yx[1]);
    } else {
      yx = V(yx_aspect[0] / yx_aspect[1], 1);
      level_offset = int_floor_log2(yx[0]);
    }
  }
  for (int level = 0;;) {
    if (level) {
      // First check to see if can allocate non-mipmap of same size.
      Vec2<int> yxt = (yx * (1 << level)) + 2 * border;
      glTexImage2D(GL_PROXY_TEXTURE_2D, 0, internal_format, yxt[1], yxt[0], border, GL_RGBA, GL_UNSIGNED_BYTE,
                   nullptr);
      if (glGetError() != GL_NO_ERROR) break;
      int w;
      glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &w);
      if (glGetError() != GL_NO_ERROR) break;
      if (!w) break;
    }
    {
      Vec2<int> yxt = yx + 2 * border;
      glTexImage2D(GL_PROXY_TEXTURE_2D, level, internal_format, yxt[1], yxt[0], border, GL_RGBA, GL_UNSIGNED_BYTE,
                   nullptr);
    }
    if (glGetError() != GL_NO_ERROR) break;
    int w;
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, level, GL_TEXTURE_WIDTH, &w);
    if (glGetError() != GL_NO_ERROR) break;
    static const bool debug = getenv_bool("TEXTURE_MAX_DEBUG");
    if (debug) SHOW("try", level, internal_format, yx, border, w);
    if (!w) break;  // Proxy allocation failed.
    max_yx = (yx * (1 << level)) + 2 * border;
    if (max_mipmap_level == 0) {
      // Try the next larger image size at level zero.
      yx *= 2;
    } else {
      // Try same image size at next higher mipmap level.
      level++;
      if (level + level_offset > max_mipmap_level) break;
      assertx(level < 16);
    }
  }
  if (product(max_yx)) {
    // Apply the successful one again in case the caller wants to get
    //  information on internal storage format (r/g/b/a).
    glTexImage2D(GL_PROXY_TEXTURE_2D, 0, internal_format, max_yx[1], max_yx[0], border, GL_RGBA, GL_UNSIGNED_BYTE,
                 nullptr);
    int w;
    glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &w);
    assertx(w);  // Else could set: max_yx = twice(0);
  }
  assertx(!gl_report_errors());
  return max_yx;
}

struct glt_format {
  GLenum format;
  std::string_view name;
};

#define E(f) {f, #f}
constexpr auto k_glt_formats = to_Vec<glt_format>({
    E(GL_COMPRESSED_RGB),
    E(GL_RGB16),
    E(GL_RGBA16),
    E(GL_LUMINANCE16),
    E(GL_RGB10),
    E(GL_RGB10_A2),
    E(GL_RGB),
    E(GL_RGB8),
    E(GL_RGBA8),
    E(GL_LUMINANCE),
    E(GL_LUMINANCE_ALPHA),
    E(GL_RGB5),
    E(GL_RGB5_A1),
    E(GL_RGB4),
    E(GL_RGBA4),
    E(GL_LUMINANCE4),
    E(GL_RGBA_FLOAT32_ATI),
    E(GL_RGB_FLOAT32_ATI),
    E(GL_RGBA_FLOAT16_ATI),
    E(GL_RGB_FLOAT16_ATI),
});
#undef E

// On PC/GeForce3Quadro3 2001-10-17
// GL_MAX_TEXTURE_SIZE: 4096
// GL_RGB16             1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGB10             1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGB               1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGBA16            1:1 (4096x4096) [8,8,8,8] mipmap
// GL_RGB10_A2          1:1 (4096x4096) [8,8,8,8] mipmap
// GL_RGBA8             1:1 (4096x4096) [8,8,8,8] mipmap
// GL_LUMINANCE         1:1 (4096x4096) [0,0,0,0] mipmap
// GL_LUMINANCE4        1:1 (4096x4096) [0,0,0,0] mipmap
// GL_RGBA16            1:1 (4096x4096) [0,0,0,0] mipmap
// GL_LUMINANCE16       1:1 (4096x4096) [0,0,0,0] mipmap
// GL_LUMINANCE_ALPHA   1:1 (4096x4096) [0,0,0,8] mipmap
// GL_RGB5              1:1 (4096x4096) [5,6,5,0] mipmap
// GL_RGB4              1:1 (4096x4096) [5,6,5,0] mipmap
// GL_RGB5_A1           1:1 (4096x4096) [5,5,5,1] mipmap
// GL_RGBA4             1:1 (4096x4096) [4,4,4,4] mipmap
// GL_RGB_FLOAT32_ATI   1:1 (   0x   0) [0,0,0,0] mipmap
// GL_RGB_FLOAT16_ATI   1:1 (   0x   0) [0,0,0,0] mipmap

// On PC/GeForce4Ti4200 2003-07-22
// GL_MAX_TEXTURE_SIZE: 4096
// GL_COMPRESSED_RGB    1:1 (4096x4096) [5,5,5,1] comp mipmap
// GL_RGB16             1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGBA16            1:1 (4096x4096) [8,8,8,8] mipmap
// GL_LUMINANCE16       1:1 (4096x4096) [0,0,0,0] mipmap
// GL_RGB10             1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGB10_A2          1:1 (4096x4096) [8,8,8,8] mipmap
// GL_RGB               1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGB8              1:1 (4096x4096) [8,8,8,0] mipmap
// GL_RGBA8             1:1 (4096x4096) [8,8,8,8] mipmap
// GL_LUMINANCE         1:1 (4096x4096) [0,0,0,0] mipmap
// GL_LUMINANCE_ALPHA   1:1 (4096x4096) [0,0,0,8] mipmap
// GL_RGB5              1:1 (4096x4096) [5,6,5,0] mipmap
// GL_RGB5_A1           1:1 (4096x4096) [5,5,5,1] mipmap
// GL_RGB4              1:1 (4096x4096) [5,6,5,0] mipmap
// GL_RGBA4             1:1 (4096x4096) [4,4,4,4] mipmap
// GL_LUMINANCE4        1:1 (4096x4096) [0,0,0,0] mipmap
// GL_RGB_FLOAT32_ATI   1:1 (   0x   0) [0,0,0,0] mipmap
// GL_RGB_FLOAT16_ATI   1:1 (   0x   0) [0,0,0,0] mipmap

// On PC/Radeon9700Pro 2003-07-21
// GL_MAX_TEXTURE_SIZE: 2048
// GL_COMPRESSED_RGB    1:1 (2048x2048) [5,6,5,0] mipmap
// GL_RGB16             1:1 (2048x2048) [16,16,16,16] mipmap
// GL_LUMINANCE16       1:1 (2048x2048) [0,0,0,0] mipmap
// GL_RGB10             1:1 (2048x2048) [10,10,10,2] mipmap
// GL_RGB               1:1 (2048x2048) [5,6,5,0] mipmap
// GL_RGB8              1:1 (2048x2048) [8,8,8,8] mipmap
// GL_RGBA8             1:1 (2048x2048) [4,4,4,4] mipmap
// GL_LUMINANCE         1:1 (2048x2048) [0,0,0,0] mipmap
// GL_LUMINANCE_ALPHA   1:1 (2048x2048) [0,0,0,8] mipmap
// GL_RGB5              1:1 (2048x2048) [5,6,5,0] mipmap
// GL_RGB5_A1           1:1 (2048x2048) [5,5,5,1] mipmap
// GL_RGB4              1:1 (2048x2048) [5,6,5,0] mipmap
// GL_RGBA4             1:1 (2048x2048) [4,4,4,4] mipmap
// GL_LUMINANCE4        1:1 (2048x2048) [0,0,0,0] mipmap
// GL_RGB_FLOAT32_ATI   1:1 (2048x2048) [32,32,32,32] mipmap
// GL_RGB_FLOAT16_ATI   1:1 (2048x2048) [16,16,16,16] mipmap

// On PC/RemoteDesktop (GeF4ti4200 over Radeon9700Pro) 2003-07-21
// On PC/RemoteDesktop (Radeon9700Pro over Quadro3) 2003-07-21
// GL_MAX_TEXTURE_SIZE: 1024
// GL_COMPRESSED_RGB    1:1 (   0x   0) [0,0,0,0] mipmap
// GL_RGB16             1:1 (1024x1024) [24,24,24,0] mipmap
// GL_RGBA16            1:1 (1024x1024) [24,24,24,24] mipmap
// GL_LUMINANCE16       1:1 (1024x1024) [0,0,0,0] mipmap
// GL_RGB10             1:1 (1024x1024) [24,24,24,0] mipmap
// GL_RGB10_A2          1:1 (1024x1024) [24,24,24,24] mipmap
// GL_RGB               1:1 (1024x1024) [8,8,8,0] mipmap
// GL_RGB8              1:1 (1024x1024) [8,8,8,0] mipmap
// GL_RGBA8             1:1 (1024x1024) [8,8,8,8] mipmap
// GL_LUMINANCE         1:1 (1024x1024) [0,0,0,0] mipmap
// GL_LUMINANCE_ALPHA   1:1 (1024x1024) [0,0,0,24] mipmap
// GL_RGB5              1:1 (1024x1024) [8,8,8,0] mipmap
// GL_RGB5_A1           1:1 (1024x1024) [8,8,8,8] mipmap
// GL_RGB4              1:1 (1024x1024) [8,8,8,0] mipmap
// GL_RGBA4             1:1 (1024x1024) [8,8,8,8] mipmap
// GL_LUMINANCE4        1:1 (1024x1024) [0,0,0,0] mipmap
// GL_RGB_FLOAT32_ATI   1:1 (   0x   0) [0,0,0,0] mipmap
// GL_RGB_FLOAT16_ATI   1:1 (   0x   0) [0,0,0,0] mipmap

void display_texture_size_info() {
  const bool detailed = true;
  assertx(!gl_report_errors());
  if (1) {
    GLint max_texture_size;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture_size);
    showf("GL_MAX_TEXTURE_SIZE: %d\n", max_texture_size);
  }
  for (const auto& glt_format : k_glt_formats) {
    for_intL(mm, 1 - detailed, 2) {
      for_intL(aspx, 1, 1 + 3 * detailed + 1) {
        if (aspx == 3) continue;  // Always fails to allocate.
        if (aspx == 4) continue;  // Always same size as aspx == 2.
        Vec2<int> aspyx(1, aspx);
        const int border = 0;
        Vec2<int> max_yx =
            find_max_texture(glt_format.format, aspyx, border, (mm ? std::numeric_limits<int>::max() : 0));
        int r = 0, g = 0, b = 0, a = 0, comp = 0;
        glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &r);
        glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_GREEN_SIZE, &g);
        glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_BLUE_SIZE, &b);
        glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_ALPHA_SIZE, &a);
        if (1) glGetTexLevelParameteriv(GL_PROXY_TEXTURE_2D, 0, GL_TEXTURE_COMPRESSED, &comp);
        glGetError();                                       // Ignore any error.
        showf("%-20s %d:%d (%4dx%4d) [%d,%d,%d,%d]%s%s\n",  //
              string(glt_format.name).c_str(), aspyx[1], aspyx[0], max_yx[1], max_yx[0], r, g, b, a,
              (comp ? " comp" : ""), (mm ? " mipmap" : ""));
      }
    }
    if (detailed) showf("\n");
  }
}

// Apply the variable anisotropy to the currently bound texture.
void set_anisotropy() {
  static const bool debug = getenv_bool("OPENGL_DEBUG");
  if (!gl_extensions_string().contains("GL_EXT_texture_filter_anisotropic")) {
    if (debug) Warning("No anisotropic extension");
    anisotropy = 1;
    return;
  }
  float max_anisotropy;
  glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &max_anisotropy);
  if (debug) SHOW(max_anisotropy);
  if (anisotropy > max_anisotropy) anisotropy = int(max_anisotropy);
  glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, float(anisotropy));
}

void update_anisotropy() {
  float max_anisotropy;
  glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &max_anisotropy);
  anisotropy *= 2;
  if (anisotropy > max_anisotropy) anisotropy = 1;
  for (const ObTextures& textures : g_ob_textures.values())
    for (const Texture& texture : {textures.color, textures.normal})
      if (texture) glBindTexture(GL_TEXTURE_2D, texture.texture_name), set_anisotropy();
  SHOW(anisotropy);
}

void set_light_ambient(float lambient) {
  Vec4<float> a{lambient, lambient, lambient, 1.f};
  glLightModelfv(GL_LIGHT_MODEL_AMBIENT, a.data());
}

// Find the texture maps of a mesh by replacing the extension of its file name.
ObTextureFiles find_texture_files(string name) {
  remove_at_end(name, ".gz");
  for (const char* suffix : {".ply", ".pm", ".s3d", ".m", ".obj"})
    if (remove_at_end(name, suffix)) break;
  if (name.contains(".nf")) name.erase(name.find(".nf"));
  name = replace_all(name, "Mesh-", "Atlas-");  // Kent data.
  Array<string> stems{name};
  if (remove_at_end(name, ".atlas")) stems.push(name);
  const auto find = [&](std::initializer_list<const char*> endings) -> string {
    for (const string& stem : stems)
      for (const char* ending : endings)
        if (file_exists(stem + ending)) return stem + ending;
    return "";
  };
  ObTextureFiles files;
  files.color = find({".colors.png", ".rgb.png"});
  files.normal = find({".normals.png", ".normalmap.png", ".nor.bmp", ".nor.jpg", ".nor.ppm", ".nor.rgb", ".nor.png"});
  // An image with just the name of the mesh may be unrelated to it, so consider it last.
  if (files.color == "" && files.normal == "") files.color = find({".bmp", ".jpg", ".ppm", ".rgb", ".png"});
  return files;
}

// Set the OpenGL state that is common to all texture maps, before the first one is loaded.
void init_texture_state() {
  static const bool debug = getenv_bool("TEXTURE_DEBUG");
  if (debug) display_texture_size_info();
  glEnable(GL_ALPHA_TEST);
  glAlphaFunc(GL_GREATER, 0.0);  // Discard fragments with zero alpha if partially transparent texture.
  if (getenv_bool("G3D_TEX_CLAMP")) Warning("G3D_TEX_CLAMP now obsolete; enabled by -texturescale 0");
  if (texturescale && texturescale != 1.f) {
    const auto m1 = V(V(texturescale, 0.f, 0.f, 0.f), V(0.f, texturescale, 0.f, 0.f),  //
                      V(0.f, 0.f, 1.f, 0.f), V(0.f, 0.f, 0.f, 1.f));
    glMatrixMode(GL_TEXTURE);
    glLoadMatrixf(m1.grid_view().data());
    glMatrixMode(GL_MODELVIEW);
  }
  anisotropy = std::numeric_limits<int>::max();
  if (getenv_bool("NO_ANISO")) {
    showdf("NO_ANISO\n");
    anisotropy = 1;
  }
  anisotropy = getenv_int("ANISOTROPY", anisotropy);

  bool texture_elev = getenv_bool("TEXTURE_ELEV");
  if (texture_elev && !gl_extensions_string().contains("GL_ARB_multitexture")) {
    Warning("GL_ARB_multitexture unsupported -> texture_elev=false");
    texture_elev = false;
  }
  if (texture_elev) {
    showf("Defining texture_elev\n");
    USE_GL_EXT(glActiveTexture, PFNGLACTIVETEXTUREPROC);
    GLint max_texture_units;
    glGetIntegerv(GL_MAX_TEXTURE_UNITS, &max_texture_units);
    if (0) SHOW(max_texture_units);
    assertx(max_texture_units >= 2);
    glActiveTexture(GL_TEXTURE1);
    glEnable(GL_TEXTURE_1D);
    GLuint texture_name1;
    glGenTextures(1, &texture_name1);
    glBindTexture(GL_TEXTURE_1D, texture_name1);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    const GLenum internal_format2 = GL_RGBA8;
    if (0) {
      const int n = 128;
      int level = 0, nl = n;
      for (;;) {
        Image etexture(V(1, nl));
        for_int(x, nl) {
          uint8_t v = 255;
          if (level == 1) {
            if (x < 2)
              v = 0;
            else if (x % (nl / 4) < 1)
              v = 0;
          } else if (level == 2) {
            if (x < 1)
              v = 0;
            else if (x % (nl / 4) < 1)
              v = 128;
          } else if (level == 3 && x < 1) {
            v = 128;
          }
          etexture[0, x] = Pixel::gray(v);
        }
        const int border = 0;
        glTexImage1D(GL_TEXTURE_1D, level, internal_format2, etexture.xsize(), border, GL_RGBA, GL_UNSIGNED_BYTE,
                     etexture.data());
        if (etexture.xsize() == 1) break;
        level++;
        nl /= 2;
      }
      glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
      glTexGenfv(GL_S, GL_OBJECT_PLANE, V(0.f, 0.f, 1000.f, 0.f).data());
      glEnable(GL_TEXTURE_GEN_S);
    } else {
      Image etexture("ramp1.png");
      const int level = 0, border = 0;
      glTexImage1D(GL_TEXTURE_1D, level, internal_format2, etexture.xsize(), border, GL_RGBA, GL_UNSIGNED_BYTE,
                   etexture.data());
      USE_GL_EXT_MAYBE(glGenerateMipmap, PFNGLGENERATEMIPMAPPROC);
      if (glGenerateMipmap) glGenerateMipmap(GL_TEXTURE_1D);  // Not supported on Remote Desktop.
      // To map it to elevation (in meters) use
      //   z = 10 x - 7995
      // where z is the elevation and x is the horizontal index of the texture, with the leftmost pixel
      // being centered at x = 0.
      //
      // Horizontal spacing is 10m -> 16385 samples span 163'840m
      //  x = 799.5 + z * 0.10
      //  x' in [0, 1]:  x' = x / 1600  [shift by 0.5?]
      //  z' in world_units:  z' = z / 163'840
      //  1600 * x' = 799.5 + z' * 163'840 * 0.10
      //  x' = 0.5 + z' * 10.24
      glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
      glTexGenfv(GL_S, GL_OBJECT_PLANE, V(0.f, 0.f, 10.24f, 0.5f).data());
      glEnable(GL_TEXTURE_GEN_S);
    }
    {
      glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
      glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_WRAP_S, GL_REPEAT);
      glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
      glTexParameteri(GL_TEXTURE_1D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    }
    glActiveTexture(GL_TEXTURE0);
  }
}

Texture load_texture(const string& filename) {
  Texture texture;
  Image itexture(filename);
  itexture.reverse_y();  // Because glTexImage2D() has image pixel-grid origin at lower-left.
  texture.dims = itexture.dims();
  glGenTextures(1, &texture.texture_name);
  glBindTexture(GL_TEXTURE_2D, texture.texture_name);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  bool define_mipmap = true;
  if (getenv_bool("NO_MIPMAP")) {
    showdf("NO_MIPMAP\n");
    define_mipmap = false;
  }
  int max_texture_size;
  glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture_size);
  if (max(itexture.dims()) > max_texture_size) {
    showf("texture too large (maxsize=%d), so downsampling\n", max_texture_size);
    const float s = min(twice(float(max_texture_size)) / convert<float>(itexture.dims()));
    itexture = resize(itexture, scaled_dims(itexture, twice(s)), {.filter = "triangle", .boundary = "reflect"});
  }
  {
    glEnable(GL_TEXTURE_2D);  // May need to come before glGenerateMipmap on old AMD drivers.
    const int level = 0, border = 0;
    glTexImage2D(GL_TEXTURE_2D, level, GL_RGBA8, itexture.xsize(), itexture.ysize(), border, GL_RGBA, GL_UNSIGNED_BYTE,
                 itexture.data());
    USE_GL_EXT_MAYBE(glGenerateMipmap, PFNGLGENERATEMIPMAPPROC);
    if (glGenerateMipmap && define_mipmap) glGenerateMipmap(GL_TEXTURE_2D);  // Not supported on Remote Desktop.
    glDisable(GL_TEXTURE_2D);
  }
  {
    int w, h, r, g, b, a;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &w);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &h);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_RED_SIZE, &r);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_GREEN_SIZE, &g);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_BLUE_SIZE, &b);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_ALPHA_SIZE, &a);
    showf("Loaded texture '%s' (%dx%d) [%d,%d,%d,%d]\n", filename.c_str(), w, h, r, g, b, a);
  }
  int wrap_mode = GL_REPEAT;
  if (!texturescale) {
    wrap_mode = GL_CLAMP_TO_EDGE;
    if (!gl_extensions_string().contains("GL_EXT_texture_edge_clamp")) {
      // Warning("No texture_edge_clamp extension!");  // It could be due to Remote Desktop, or Apple.
      wrap_mode = GL_CLAMP;  // (Obsolete; uses border texels; seems to work though.)
    }
  }
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap_mode);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap_mode);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                  define_mipmap ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);  // Default is NEAREST_MIPMAP_LINEAR.
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);      // Default is GL_LINEAR.
  if (getenv_bool("G3D_TEX_NEAREST"))
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);  // Show pixels blocks.
  set_anisotropy();
  return texture;
}

// Returns the texture maps of object obn, after loading them if necessary.
const ObTextures& get_ob_textures(int obn) {
  static const bool all_textured = getenv_bool("G3D_ALL_TEXTURED");
  const int num_given = g_ob_texture_files.num();
  if (all_textured && num_given) obn = min(obn, num_given);  // Share the last maps.
  bool is_new;
  ObTextures& textures = g_ob_textures.enter(obn, ObTextures{}, is_new);
  if (!is_new || obn < 1) return textures;
  static bool is_init = false;
  if (!is_init) is_init = true, init_texture_state();
  ObTextureFiles files;
  if (!num_given) {
    files = find_texture_files(g3d::object_filename(obn));
    if (files.color == "" && files.normal == "") Warning("Texture map file not found");
  } else if (obn <= num_given) {
    files = g_ob_texture_files[obn - 1];
  }
  if (files.normal != "" && !normalmap_init()) {
    Warning("Normal mapping is unsupported");
    files.normal = "";
  }
  if (files.color != "") textures.color = load_texture(files.color);
  if (files.normal != "") textures.normal = load_texture(files.normal);
  if (textures.color && textures.normal) {
    const Vec2<int> dims0 = textures.color.dims, dims1 = textures.normal.dims;
    if (int64_t{dims0[0]} * dims1[1] != int64_t{dims0[1]} * dims1[0])
      Warning("The color and normal maps have different aspect ratios");
  }
  return textures;
}

// Set the texture state and material for object obn, given the light and view directions in its frame.
void setup_ob_textures(int obn, const Vector& lightdirmodel, const Vector& eyedirmodel, float lambient) {
  lcolormap = lnormalmap = ltexture = false;
  lmesh_color = mesh_color;
  glDisable(GL_TEXTURE_2D);
  // Do not load the textures of hidden objects.
  if (!texture_active || !g_xobs.vis[obn] || !g_xobs.defined(obn)) return;
  const ObTextures& textures = get_ob_textures(obn);
  lcolormap = textures.color && colormap_active;
  lnormalmap = textures.normal && normalmap_active;
  ltexture = lcolormap || lnormalmap;
  if (!ltexture) return;
  glLightModeli(GL_LIGHT_MODEL_COLOR_CONTROL, GL_SINGLE_COLOR);
  if (lnormalmap) {  // Only the shader uses it.
    USE_GL_EXT(glActiveTexture, PFNGLACTIVETEXTUREPROC);
    glActiveTexture(GL_TEXTURE0 + NormalMapping::k_normal_map_unit);
    glBindTexture(GL_TEXTURE_2D, textures.normal.texture_name);
    glActiveTexture(GL_TEXTURE0);
  }
  if (lcolormap) {
    glBindTexture(GL_TEXTURE_2D, textures.color.texture_name);
    glEnable(GL_TEXTURE_2D);
    if (texturelit) {
      glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
      // Add the highlights after the texture.
      glLightModeli(GL_LIGHT_MODEL_COLOR_CONTROL, GL_SEPARATE_SPECULAR_COLOR);
    } else {  // The texture replaces the lit color, including its highlights.  (A normal map ignores this.)
      glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    }
    lmesh_color.d = Pixel(255, 255, 255, mesh_color.d[3]);
    // The highlights of an untextured mesh would make most textured surfaces look metallic.
    const float specular_factor = .4f;
    for_int(c, 3) lmesh_color.s[c] = uint8_t(mesh_color.s[c] * specular_factor + .5f);
  }
  // Texture coordinates for a mesh without any.
  const auto [ysize, xsize] = lcolormap ? textures.color.dims : textures.normal.dims;
  glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
  glTexGenfv(GL_S, GL_OBJECT_PLANE, V((ysize > xsize ? 2.f : 1.f), 0.f, 0.f, 0.f).data());
  glTexGeni(GL_T, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
  glTexGenfv(GL_T, GL_OBJECT_PLANE, V(0.f, (ysize < xsize ? 2.f : 1.f), 0.f, 0.f).data());
  glEnable(GL_TEXTURE_GEN_S);
  glEnable(GL_TEXTURE_GEN_T);
  if (lnormalmap) normalmap_setlight(lightdirmodel, eyedirmodel, lambient);
}

// Prepare to draw the faces of the current object with its texture maps (if any), given initialize_lit() and its
// material.
void begin_textured_faces() {
  if (lnormalmap) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(lmesh_color.d);
    set_light_ambient(0.f);
    normalmap_activate();
  } else if (lcolormap) {
    glDisable(GL_COLOR_MATERIAL);  // Ignore any colors of the mesh.
  }
}

void end_textured_faces() {
  if (lnormalmap) {
    normalmap_deactivate();
    set_light_ambient(ambient);
  }
  initialize_unlit(), initialize_lit();  // Re-synchronize.
}

void enable_polygon_offset() {
  // (1.f, 1.f) are good default parameters
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(1.f, fdisplacepolygon);
}

void disable_polygon_offset() { glDisable(GL_POLYGON_OFFSET_FILL); }

// Set the material that distinguishes the back faces (unless g_twosided), which has no specular term.
void set_back_material(GLenum face) {
  glMaterialfv(face, GL_AMBIENT, V(0.f, 0.f, 0.f, 1.f).data());
  glMaterialfv(face, GL_DIFFUSE, V(.15f, .15f, .15f, 1.f).data());
  glMaterialfv(face, GL_EMISSION, concat(backfacec, V(1.f)).data());
  glMaterialfv(face, GL_SPECULAR, V(0.f, 0.f, 0.f, 1.f).data());
}

// Specify the directions of the lights (negated if sign < 0), relative to the current model-view matrix.
void specify_light_directions(float sign) {
  glLightfv(GL_LIGHT0, GL_POSITION, concat(sign * (k_lightdir_eye0 * k_eye_to_gleye), V(0.f)).data());
  if (g_twolights) glLightfv(GL_LIGHT1, GL_POSITION, concat(sign * (k_lightdir_eye1 * k_eye_to_gleye), V(0.f)).data());
}

// Must be followed by setup_ob()!
void gl_init() {
  {  // Matrices.
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    const float a = 1.f / min(win_dims);
    if (perspec) {
      glFrustum(-win_dims[1] * a * view_zoom * hither, win_dims[1] * a * view_zoom * hither,
                -win_dims[0] * a * view_zoom * hither, win_dims[0] * a * view_zoom * hither, hither, yonder);
    } else {
      glOrtho(-win_dims[1] * a * view_zoom, win_dims[1] * a * view_zoom, -win_dims[0] * a * view_zoom,
              win_dims[0] * a * view_zoom, hither, yonder);
    }
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
  }
  {  // Materials.
    if (!g_twosided) set_back_material(GL_BACK);
    lmcad = false;
    curcol = k_color_invalid;
    matcol.d = k_color_invalid;
    matcol.s = k_color_invalid;
    matcol.g = -1.f;  // Here, phong == -1 is different.
  }
  {  // Lighting.
    if (1) {
      const Vector lightdireyegl = k_lightdir_eye0 * k_eye_to_gleye;
      glLightfv(GL_LIGHT0, GL_POSITION, concat(lightdireyegl, V(0.f)).data());  // Directional; current matrix.
      // Ambient color of light is (0, 0, 0, 1) by default  (!= scene_ambient).
      Vec4<float> color = concat(thrice(lightsource), V(1.f));
      glLightfv(GL_LIGHT0, GL_DIFFUSE, color.data());
      glLightfv(GL_LIGHT0, GL_SPECULAR, color.data());
      glEnable(GL_LIGHT0);
    }
    if (g_twolights) {
      const Vector lightdireyegl = k_lightdir_eye1 * k_eye_to_gleye;
      glLightfv(GL_LIGHT1, GL_POSITION, concat(lightdireyegl, V(0.f)).data());
      Vec4<float> color = concat(thrice(lightsource), V(1.f));
      if (g_twolights > 1) {
        // Make rear light blue.
        color[0] *= 0.5f;
        color[1] *= 0.7f;
        color[2] *= 1.5f;
      }
      glLightfv(GL_LIGHT1, GL_DIFFUSE, color.data());
      glLightfv(GL_LIGHT1, GL_SPECULAR, color.data());
      glEnable(GL_LIGHT1);
    }
  }
  {  // Misc.
    glPointSize(thickpoint);
    glEnable(GL_DEPTH_TEST);
    if (antialiasing) {
      glEnable(GL_POINT_SMOOTH);
      // glDisable(GL_BLEND);  // Only enable where drawing lines/points.
      // glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    } else {
      glDisable(GL_POINT_SMOOTH);
      // glDisable(GL_BLEND);
    }
    // Normals may be unnormalized (face normals) or scaled by a non-rigid object frame.
    glEnable(GL_NORMALIZE);
    if (mdepthcue) {
      glEnable(GL_FOG);
      glFogi(GL_FOG_MODE, GL_EXP);   // GL_EXP is default
      glFogf(GL_FOG_DENSITY, 1.0f);  // 1.0f is default.
      glFogf(GL_FOG_START, 0.0f);    // 0.0f is default.
      glFogf(GL_FOG_END, 1.0f);      // 1.0f is default.
      Vec4<float> fogcolor;
      glGetFloatv(GL_COLOR_CLEAR_VALUE, fogcolor.data());
      glFogfv(GL_FOG_COLOR, fogcolor.data());
    }
    reset_thickness();
    set_thickness(thicka3d);
    if (num_concave) Warning("Have concave polygons");
  }
  static const bool depthfunc_lequal = getenv_bool("DEPTHFUNC_LEQUAL");
  if (depthfunc_lequal) glDepthFunc(GL_LEQUAL);
}

void gl_fixup() {
  if (1 || texture_active) {
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_TEXTURE_GEN_S);
    glDisable(GL_TEXTURE_GEN_T);
  }
  glPointSize(1.f);
  set_thickness(1);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  // glOrtho(-.5, win_dims[1]-.5, win_dims[0]-.5, -.5, -1., 1.);  // Reverse y.
  glOrtho(0., win_dims[1] - 0., win_dims[0] - 0., 0., -1., 1.);  // Reverse y.
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  glDisable(GL_COLOR_MATERIAL);
  glDisable(GL_LIGHTING);
  glDisable(GL_DEPTH_TEST);
  // glDisable(GL_BLEND);
  // glBlendFunc(GL_ONE, GL_ZERO);
  glDisable(GL_LINE_SMOOTH);
  glDisable(GL_POINT_SMOOTH);
  glDisable(GL_FOG);
  glDisable(GL_CULL_FACE);
  glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
  disable_polygon_offset();
  glShadeModel(GL_FLAT);
  hw.set_color_to_foreground();  // Undo color changes.
  if (0) {
    // Try disabling multisample to improve text font
    // - it does not improve text rendering
    // - it would have to be re-enabled in gl_init();
    // The problem for text is in the MULTISAMPLE=(3, 5) settings only
    //  (the NVIDIA extension which looks at neighboring subsamples).
    // -> set MULTISAMPLE=4 by default.
    glDisable(GL_MULTISAMPLE);
  }
}

bool setup_ob(int i) {
  // tcur = g_xobs.t[i]*tcami;
  // My +x -> GL -z.
  // My +y -> GL -x.
  // My +z -> GL +y.
  Frame fmodeltoworld = g_xobs.t[i];
  static const bool g3d_radar = getenv_bool("G3D_RADAR");
  if (!i && g3d_radar) {
    // Scale view_object so if frustum it looks good (for radar view).
    fmodeltoworld.v(1) *= real_zoom * float(win_dims[1]) / min(win_dims);
    fmodeltoworld.v(2) *= real_zoom * float(win_dims[0]) / min(win_dims);
  }
  const Frame fworldtomodel = ~fmodeltoworld;
  const Frame fmodeltoeye = fmodeltoworld * tcami;
  const Frame fmodeltoeyegl = fmodeltoeye * k_eye_to_gleye;
  glLoadMatrixf(to_Matrix(fmodeltoeyegl).const_grid_view().data());
  // GL looks at orthonormality of f automatically (see nmode()).
  feyetomodel = tcam * fworldtomodel;
  // Note: fpostomodel = inverse(fmodeltoworld*tposi);
  // fpostomodel = tpos*fworldtomodel;
  // Set object attributes.
  lshading = g_xobs.shading[i];
  lsmooth = g_xobs.smooth[i];
  ledges = g_xobs.edges[i];
  if (!lshading && ledges) lsmooth = false;  // Cheaper.
  const bool twoside = !g_xobs.cullface[i] || g_xobs.reverse_cull[i];
  float lambient = ambient;
  if (i == 0 && worldlight) lambient = 1.f;
  set_light_ambient(lambient);
  {
    // The view direction for specular highlights varies over the surface only under perspective.
    glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, perspec ? 1 : 0);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, twoside);
  }
  if (worldlight) specify_light_directions(1.f);  // Rebind using the current model-view matrix.
  {
    lcullface = g_xobs.cullface[i];
    lreverse_cull = g_xobs.reverse_cull[i];
    if (g_xobs.cullface[i]) {
      glEnable(GL_CULL_FACE);
      glCullFace(!g_xobs.reverse_cull[i] ? GL_BACK : GL_FRONT);
    } else {
      glDisable(GL_CULL_FACE);
    }
  }
  glPolygonMode(GL_FRONT_AND_BACK, lshading ? GL_FILL : GL_LINE);
  setup_ob_textures(i, ok_normalized(k_lightdir_eye0 * ~fmodeltoeye),
                    ok_normalized(Vector(-1.f, 0.f, 0.f) * ~fmodeltoeye), lambient);
  if (ledges || strip_lines) enable_polygon_offset();
  return true;
}

// Draw the faces with draw_faces(), with the lighting and material state already set up.  If the back faces are
// visible (and therefore lit by GL_LIGHT_MODEL_TWO_SIDE, as set in setup_ob()), g_two_pass_lighting, and the faces are
// drawn from buffer objects or into a display list (in immediate mode, drawing them twice costs more than it saves),
// draw them instead in up to two one-sided passes: first the front faces, and then the back faces with the back
// material and the light directions negated.  Since the back material has no specular term, negating the light
// directions lights the back faces exactly as negating their normals does in two-sided lighting.  (With g_twosided,
// the back faces would need the specular term of the front material, so its lighting is unchanged.)
void draw_lit_faces(bool from_buffers, const auto& draw_faces) {
  const bool twoside = !lcullface || lreverse_cull;
  if (!(twoside && g_two_pass_lighting && !g_twosided && lmcad && (from_buffers || defining_dl))) {
    draw_faces();
    return;
  }
  glPushAttrib(GL_LIGHTING_BIT | GL_POLYGON_BIT);
  glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, 0);
  glEnable(GL_CULL_FACE);
  if (!lcullface) {
    glCullFace(GL_BACK);
    draw_faces();
  }
  glCullFace(GL_FRONT);
  glDisable(GL_COLOR_MATERIAL);  // The back material ignores the colors.
  set_back_material(GL_FRONT);
  glPushMatrix();
  if (!worldlight) glLoadIdentity();  // The lights are specified in eye coordinates, as in gl_init().
  specify_light_directions(-1.f);
  glPopMatrix();
  draw_faces();
  glPopAttrib();
  initialize_unlit(), initialize_lit();  // Re-synchronize the cached material colors.
}

// If points_are_uncolored (all the nodes are black points), the points are drawn in the foreground color of the theme.
void draw_list(CArrayView<unique_ptr<Node>> arn, bool points_are_uncolored = false) {
  glShadeModel(lsmooth ? GL_SMOOTH : GL_FLAT);
  int ii = lquickmode ? quicki : 0;
  const int buffer_ntriangles = g_is_ati ? std::numeric_limits<int>::max() : 32;
  const int buffer_nedges = g_is_ati ? std::numeric_limits<int>::max() : 128;
  const int buffer_npoints = g_is_ati ? std::numeric_limits<int>::max() : 128;
  for (int i = 0; i < arn.num(); i++) {  // Note: index i is also incremented within loop.
    if (ii) {
      if (!--ii)
        ii = quicki;
      else
        continue;
    }
    const Node* un = arn[i].get();
    switch (un->_type) {
      case Node::EType::polygon: {
        const auto* n = down_cast<const NodePolygon*>(un);
        if (ledges && !lshading) continue;
        initialize_lit();
        // OpenGL seems to have problem culling polygons, even if planar and convex.
        // Would probably have to tessellate to get around that bug.
        if (n->poly.num() == 3)
          glBegin(GL_TRIANGLES);
        else
          glBegin(GL_POLYGON);
        for (int j = 0;;) {
          const bool csmooth = lsmooth && n->vnors.num();
          const bool hascolors = n->colors.num() > 1;
          if (!hascolors) {
            update_mat_color(n->colors[0]);
            if (!csmooth) glNormal3fv(n->pnor.data());
            for_int(vi, n->poly.num()) {
              if (csmooth) glNormal3fv(n->vnors[vi].data());
              glVertex3fv(n->poly[vi].data());
            }
          } else {
            for_int(vi, n->poly.num()) {
              update_mat_color(n->colors[vi]);
              glNormal3fv(csmooth ? n->vnors[vi].data() : n->pnor.data());
              glVertex3fv(n->poly[vi].data());
            }
          }
          if (n->poly.num() != 3) break;
          if (i + 1 == arn.num()) break;
          n = down_cast<const NodePolygon*>(arn[i + 1].get());  // Node* but not necessarily NodePolygon*
          if (n->_type != Node::EType::polygon || n->poly.num() != 3 || ++j >= buffer_ntriangles) break;
          i++;
        }
        glEnd();
        break;
      }
      case Node::EType::line: {
        const auto* n = down_cast<const NodeLine*>(un);
        initialize_unlit();
        if (n->pa.num() == 2) {
          glBegin(GL_LINES);
          for (int j = 0;;) {
            for_int(vi, n->pa.num()) {
              update_cur_color(n->colors[vi]);
              glVertex3fv(n->pa[vi].data());
            }
            if (i + 1 == arn.num()) break;
            n = down_cast<const NodeLine*>(arn[i + 1].get());  // Node* but not necessarily NodeLine*
            if (n->_type != Node::EType::line || ++j >= buffer_nedges || n->pa.num() != 2) break;
            i++;
          }
          glEnd();
        } else {
          glBegin(GL_LINE_STRIP);
          for_int(vi, n->pa.num()) {
            update_cur_color(n->colors[vi]);
            glVertex3fv(n->pa[vi].data());
          }
          glEnd();
        }
        break;
      }
      case Node::EType::point: {
        const auto* n = down_cast<const NodePoint*>(un);
        initialize_unlit();
        if (points_are_uncolored) set_color_to_foreground();
        glBegin(GL_POINTS);
        for (int j = 0;;) {
          if (!points_are_uncolored) update_cur_color(n->color);
          glVertex3fv(n->p.data());
          if (i + 1 == arn.num()) break;
          n = down_cast<const NodePoint*>(arn[i + 1].get());  // Node* but not necessarily NodePoint*
          if (n->_type != Node::EType::point || ++j >= buffer_npoints) break;
          i++;
        }
        glEnd();
        break;
      }
      default: assertnever("");
    }
  }
  if (ledges) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(edge_color());
    glBegin(GL_LINES);
    int j = 0;
    for_int(i, arn.num()) {
      if (ii) {
        if (!--ii)
          ii = quicki;
        else
          continue;
      }
      const Node* un = arn[i].get();
      if (un->_type == Node::EType::polygon) {
        const auto* n = down_cast<const NodePolygon*>(un);
        const Polygon& poly = n->poly;
        j += poly.num();
        if (j > buffer_nedges) {
          glEnd();
          glBegin(GL_LINES);
          j = 0;
        }
        glVertex3fv(poly[0].data());
        for_intL(vi, 1, poly.num()) {
          glVertex3fv(poly[vi].data());
          glVertex3fv(poly[vi].data());
        }
        glVertex3fv(poly[0].data());
      }
    }
    glEnd();
  }
}

Map<const GMesh*, Array<Face>> map_mfa;

void mesh_init(GMesh& mesh) {
  static Set<const GMesh*> have_vnors, have_fnors;
  Polygon poly;
  const bool mesh_modified = !mesh.gflags().flag(g3d::mflag_ok).set(true);
  if (mesh_modified) {
    // Could free up mesh strings after use; useful?
    // For future: mesh.gflags().flag(mflag_f_colors) = false;
    have_vnors.remove(&mesh);
    have_fnors.remove(&mesh);
    map_mfa.remove(&mesh);  // Remove may return empty array.
    // Each vertex or face string costs one access per element, but the corner strings require traversing the ring
    //  of each vertex, so that traversal is skipped unless some corner may have a string or some vertex has a uv
    //  (which its corners inherit).
    const bool corner_strings = mesh.may_have_corner_strings();
    bool any_vertex_uv = false;
    if (mesh.may_have_vertex_strings()) {
      for (Vertex v : mesh.vertices()) {
        VertexLOD& vlod = v_lod(v);
        if (g3d::lod_mode && parse_key_vec(mesh.get_string(v), "Opos", vlod.Opos)) vlod.Npos = mesh.point(v);
        A3dColor co;
        if (parse_key_vec(mesh.get_string(v), "rgb", co)) {
          mesh.gflags().flag(mflag_v_colors) = true;
          mesh.flags(v).flag(vflag_color) = true;
          v_color(v) = pack_color(co);
          if (g3d::lod_mode) {
            vlod.Nd = v_color(v);
            if (parse_key_vec(mesh.get_string(v), "Orgb", co)) {
              vlod.Od = pack_color(co);
            } else {
              vlod.Od = pack_color(A3dColor(1.f, 1.f, 0.f));  // Yellow.
            }
          }
        }
        Uv vuv;
        if (parse_key_vec(mesh.get_string(v), "uv", vuv)) {
          any_vertex_uv = true;
          mesh.gflags().flag(mflag_uv) = true;
          if (g3d::lod_mode && parse_key_vec(mesh.get_string(v), "Ouv", v_lod(v).Ouv))
            assertx(parse_key_vec(mesh.get_string(v), "uv", v_lod(v).Nuv));
        }
      }
    }
    if (corner_strings || any_vertex_uv) {
      const auto set_corner_color = [&](Corner c, const A3dColor& co) {
        c_color(c) = pack_color(co);
        if (g3d::lod_mode) {
          c_lod(c).Nd = c_color(c);
          constexpr A3dColor k_orange(1.f, .8f, .5f);
          A3dColor oco;
          // Assign a local Pixel: gcc (without -march=native) would otherwise split pack_color() into four byte
          // stores into the Sac storage and misreport them as overflowing BaseSac::_a[k_dummy].
          const Pixel pixel = pack_color(parse_key_vec(mesh.get_string(c), "Orgb", oco) ? oco : k_orange);
          c_lod(c).Od = pixel;
        }
      };
      for (Vertex v : mesh.vertices()) {
        Uv vuv(BIGFLOAT, BIGFLOAT);
        if (any_vertex_uv) (void)parse_key_vec(mesh.get_string(v), "uv", vuv);
        int num_corners = 0, num_colored = 0;
        for (Corner c : mesh.corners(v)) {  // A single traversal for both the colors and the uvs.
          num_corners++;
          if (A3dColor co; corner_strings && parse_key_vec(mesh.get_string(c), "rgb", co)) {
            num_colored++;
            set_corner_color(c, co);
          }
          Uv& uv = c_uv(c);
          if (corner_strings && parse_key_vec(mesh.get_string(c), "uv", uv))
            mesh.gflags().flag(mflag_uv) = true;
          else
            uv = vuv;
        }
        if (num_colored) {
          if (mesh.flags(v).flag(vflag_color).set(false)) Warning("Found both vertex and corner rgb");
          mesh.gflags().flag(mflag_c_colors) = true;
          mesh.flags(v).flag(vflag_c_color) = true;
          if (num_colored < num_corners) {
            for (Corner c : mesh.corners(v)) {
              if (GMesh::string_has_key(mesh.get_string(c), "rgb")) continue;
              Warning("corner missing color");
              set_corner_color(c, A3dColor(0.f, 0.f, 0.f));
            }
          }
        }
      }
    }
    if (mesh.may_have_face_strings()) {
      for (Face f : mesh.faces()) {
        A3dColor co;
        if (parse_key_vec(mesh.get_string(f), "rgb", co)) {
          mesh.gflags().flag(mflag_f_colors) = true;
          mesh.flags(f).flag(fflag_color) = true;
          f_color(f) = pack_color(co);
        }
      }
    }
  }
  if (lsmooth && have_vnors.add(&mesh)) {
    // The vertices are independent (each writes only its own corners and flags), so evaluate them in parallel;
    //  on a mesh of 1.4M faces, this reduced the time from 0.87 s to 0.10 s (Windows, 24 threads).
    parallel_for({.cycles_per_elem = 4000}, mesh.vertices(), [&](Vertex v) {
      const Vnors vnors(mesh, v);
      bool uniquenors = true;
      int num = 0;
      Vector gOnor, gNnor;
      dummy_init(gOnor, gNnor);
      for (Corner c : mesh.corners(v)) {
        c_nor(c) = vnors.get_nor(mesh.corner_face(c));
        if (Vector onor; g3d::lod_mode && mesh.parse_corner_key_vec(c, "Onormal", onor)) {
          CornerLOD& clod = c_lod(c);
          clod.Nnor = c_nor(c);
          clod.Onor = onor;
          if (!num++) {
            gOnor = clod.Onor;
            gNnor = clod.Nnor;
          } else {
            if (gOnor != clod.Onor) uniquenors = false;
            if (gNnor != clod.Nnor) uniquenors = false;
          }
        } else {
          if (num) {
            Warning("missing Onormal");
            uniquenors = false;
          }
        }
      }
      // HH_SSTAT(Suniquenors, uniquenors);
      if (uniquenors) {
        mesh.flags(v).flag(vflag_unique_nors) = true;
        if (g3d::lod_mode) {
          VertexLOD& vlod = v_lod(v);
          vlod.Onor = gOnor;
          vlod.Nnor = gNnor;
        }
      }
    });
  }
  if ((!lsmooth || ((ledges || strip_lines) && cullbackedges && lcullface)) && have_fnors.add(&mesh)) {
    for (Face f : mesh.faces()) {
      mesh.polygon(f, poly);
      f_pnor(f) = poly.get_normal();
    }
  }
  if (0 && strip_lines && !map_mfa.contains(&mesh)) map_mfa.enter(&mesh, Array(mesh.ordered_faces()));
  if (strip_lines) {
    bool is_new;
    Array<Face>& fa = map_mfa.enter(&mesh, Array<Face>(), is_new);
    if (is_new) {
      fa.reserve(mesh.num_faces());
      for (Face f : mesh.ordered_faces()) fa.push(f);
    }
  }
}

// inline Pixel interp_color(const Pixel& col1, const Pixel& col2, float alpha) {
//   assertx(alpha >= 0.f && alpha <= 1.f);
//   int ialpha1 = int(alpha * 256.f), ialpha2 = 256 - ialpha1;
//   return interp_color(col1, col2, ialpha1, ialpha2);
// }

inline void setup_face(const GMesh& mesh, Face f) {
  if (!lnormalmap) {
    if (!lsmooth) glNormal3fv(f_pnor(f).data());
    if (mesh.flags(f).flag(fflag_color)) {
      maybe_update_mat_diffuse(f_color(f));
    } else if (mesh.gflags().flag(mflag_f_colors)) {
      Warning("face without color");
      maybe_update_mat_diffuse(lmesh_color.d);
    }
  }
}

inline void render_corner(const GMesh& mesh, Corner c) {
  Vertex v = mesh.corner_vertex(c);
  if (ltexture) {
    if (mesh.gflags().flag(mflag_uv)) {
      Uv uv = c_uv(c);
      if (uv[0] != BIGFLOAT) {
        glTexCoord2fv(uv.data());
      } else {
        Warning("No uv at corner");
      }
    } else {
      // Use GL_TEXTURE_GEN.
    }
  }
  if (!lnormalmap) {
    if (mesh.flags(v).flag(vflag_c_color)) {
      maybe_update_mat_diffuse(c_color(c));
    } else if (mesh.flags(v).flag(vflag_color)) {
      maybe_update_mat_diffuse(v_color(v));
    } else if (!mesh.flags(mesh.corner_face(c)).flag(fflag_color)) {
      // This may be optional.
      maybe_update_mat_diffuse(lmesh_color.d);
    }
    if (lsmooth) glNormal3fv(c_nor(c).data());
  }
  glVertex3fv(mesh.point(v).data());
}

inline void render_face(const GMesh& mesh, Face f) {
  setup_face(mesh, f);
  for (Corner c : mesh.corners(f)) render_corner(mesh, c);
}

inline bool same_corner_attrib(const GMesh& mesh, Vertex v1, Corner c1a, Corner c1b) {
  if (ltexture && mesh.gflags().flag(mflag_uv) && c_uv(c1a) != c_uv(c1b)) return false;
  if (mesh.flags(v1).flag(vflag_c_color) && c_color(c1a) != c_color(c1b)) return false;
  if (lsmooth && c_nor(c1a) != c_nor(c1b)) return false;
  return true;
}

inline bool edge_continuous(const GMesh& mesh, Edge e) {
  {
    Vertex v1 = mesh.vertex1(e);
    if (!same_corner_attrib(mesh, v1, mesh.ccw_corner(v1, e), mesh.clw_corner(v1, e))) return false;
  }
  {
    Vertex v2 = mesh.vertex2(e);
    if (!same_corner_attrib(mesh, v2, mesh.ccw_corner(v2, e), mesh.clw_corner(v2, e))) return false;
  }
  Face f1 = mesh.face1(e), f2 = mesh.face2(e);
  ASSERTX(f2);
  if (lsmooth && (mesh.flags(f1).flag(fflag_color) != mesh.flags(f2).flag(fflag_color) ||
                  (mesh.flags(f1).flag(fflag_color) && f_color(f1) != f_color(f2))))
    return false;
  return true;
}

// https://linux.die.net/man/3/glusphere
// https://github.com/funchal/libglu/blob/debian-unstable/src/libutil/quad.c
void render_sphere(const Point& center, float radius, int slices, int stacks) {
  const int nlon = slices, nlat = stacks;
  assertx(nlon >= 3 && nlat >= 2);
  Array<Vector> normals1(nlon), normals2(nlon);
  Array<Point> points1(nlon), points2(nlon);
  fill(normals1, Vector(0.f, 0.f, 1.f));
  fill(points1, center + Vector(0.f, 0.f, radius));
  glBegin(GL_TRIANGLES);
  for_intL(i, 1, nlat + 1) {
    const float angle1 = float(i) / nlat * (TAU / 2);
    const float c1 = std::cos(angle1), s1 = std::sin(angle1);
    for_int(j, nlon) {
      const float angle2 = float(j) / nlon * TAU;
      normals2[j] = Vector(std::cos(angle2) * s1, std::sin(angle2) * s1, c1);
      points2[j] = center + radius * normals2[j];
    }
    for_int(j, nlon) {
      // First triangle of quad.
      glNormal3fv(normals1[j].data());
      glVertex3fv(points1[j].data());
      glNormal3fv(normals2[j].data());
      glVertex3fv(points2[j].data());
      glNormal3fv(normals2[(j + 1) % nlon].data());
      glVertex3fv(points2[(j + 1) % nlon].data());
      // Second triangle of quad.
      glNormal3fv(normals1[j].data());
      glVertex3fv(points1[j].data());
      glNormal3fv(normals2[(j + 1) % nlon].data());
      glVertex3fv(points2[(j + 1) % nlon].data());
      glNormal3fv(normals1[(j + 1) % nlon].data());
      glVertex3fv(points1[(j + 1) % nlon].data());
    }
    normals1 = normals2;
    points1 = points2;
  }
  glEnd();
}

// Draw the faces of the mesh, with the shading and material state set up by draw_mesh().
void draw_mesh_faces(GMesh& mesh, bool cannot_strip) {
  const int buffer_ntriangles = g_is_ati ? std::numeric_limits<int>::max() : 32;
  const int buffer_nquads = g_is_ati ? std::numeric_limits<int>::max() : 32;
  int ii = lquickmode ? quicki : 0;
  // On ATI, display_list creation is unacceptably slow for many triangle strip primitives.
  // It is reasonably fast if given large buffers of GL_TRIANGLES.
  // Rendering performance is good except on meshes with vertex colors,
  //  where presumably the mesh connectivity is not reconstructed.
  // On NVIDIA, display_list creation is fast for small buffers of GL_TRIANGLE_STRIP.
  //
  // Set this variable for overlapped faces (lapped textures) to ensure all faces are rendered in same order and
  // with same vertex order.
  static const bool strict_mesh_order = getenv_bool("STRICT_MESH_ORDER");
  if (strict_mesh_order || (defining_dl && g_is_ati)) {
    int ntriangles = 0;
    int nquads = 0;
    for (Face f : mesh.ordered_faces()) {
      if (ii) {
        if (!--ii)
          ii = quicki;
        else
          continue;
      }
      int nv = mesh.num_vertices(f);
      // It appears that on some platforms, use of GL_QUADS results in GL_INVALID_OPERATION even
      // though the rendering succeeds.  Instead we use GL_POLYGON to be safe.
      const bool replace_quads_by_polygons = true;
      if (replace_quads_by_polygons && nv == 4) nv = -1;
      switch (nv) {
        case 3:
          if (nquads) {
            glEnd();
            nquads = 0;
          }
          if (ntriangles == buffer_ntriangles) {
            glEnd();
            ntriangles = 0;
          }
          if (!ntriangles) glBegin(GL_TRIANGLES);
          ntriangles++;
          break;
        case 4:
          if (ntriangles) {
            glEnd();
            ntriangles = 0;
          }
          if (nquads == buffer_nquads) {
            glEnd();
            nquads = 0;
          }
          if (!nquads) glBegin(GL_QUADS);
          nquads++;
          break;
        default:
          if (ntriangles) {
            glEnd();
            ntriangles = 0;
          }
          if (nquads) {
            glEnd();
            nquads = 0;
          }
          glBegin(GL_POLYGON);
      }
      render_face(mesh, f);
      if (!ntriangles && !nquads) glEnd();  // GL_POLYGON
    }
    if (ntriangles) glEnd();  // GL_TRIANGLES
    if (nquads) glEnd();      // GL_QUADS
  } else if (defining_dl && !lquickmode && !cannot_strip) {
    // Invest time to form triangle strips.
    HH_STAT_NP(Sstriplen);
    if (getenv_bool("STRIPS_DEBUG")) Sstriplen.set_print(true);
    // Toggle visited flag (to avoid a pass to clear all the flags).
    static const FlagMask mflag_fvisited = Mesh::allocate_flag();
    static const FlagMask fflag_visited = Mesh::allocate_Face_flag();
    const bool vis_new_state = !mesh.gflags().flag(mflag_fvisited);
    mesh.gflags().flag(mflag_fvisited) = vis_new_state;
    if (k_debug)
      for (Face f : mesh.faces()) assertw(mesh.flags(f).flag(fflag_visited) != vis_new_state);
    for (Face f : mesh.faces()) {
      if (mesh.flags(f).flag(fflag_visited) == vis_new_state) continue;
      mesh.flags(f).flag(fflag_visited) = vis_new_state;
      if (!mesh.is_triangle(f)) {
        glBegin(GL_POLYGON);
        render_face(mesh, f);
        glEnd();
        continue;
      }
      // Start a triangle strip at face f.
      glBegin(GL_TRIANGLE_STRIP);
      int striplen = 1;
      int vi = 0;
      Vec3<Vertex> va = mesh.triangle_vertices(f);
      for_int(i, 3) {
        Face fn = mesh.opp_face(va[i], f);
        if (!fn || !mesh.is_triangle(fn) || mesh.flags(fn).flag(fflag_visited) == vis_new_state ||
            !edge_continuous(mesh, mesh.opp_edge(va[i], f)))
          continue;
        vi = i;
      }
      setup_face(mesh, f);
      for_int(i, 3) {
        Vertex v = va[mod3(vi + i)];
        render_corner(mesh, mesh.corner(v, f));
      }
      int pivot = 1;
      Face ff = f;
      for (;;) {
        Face fn = mesh.opp_face(va[vi], ff);
        if (!fn || !mesh.is_triangle(fn) || mesh.flags(fn).flag(fflag_visited) == vis_new_state ||
            !edge_continuous(mesh, mesh.opp_edge(va[vi], ff)))
          break;
        static const int max_striplen = getenv_int("MAX_STRIPLEN");
        if (striplen == max_striplen) break;
        ff = fn;
        mesh.flags(ff).flag(fflag_visited) = vis_new_state;
        striplen++;
        Vertex vwaspiv = va[mod3(vi + pivot)];
        va = mesh.triangle_vertices(ff);
        vi = index(va, vwaspiv);
        if (!lnormalmap) {
          if (!lsmooth) glNormal3fv(f_pnor(ff).data());
          if (mesh.flags(ff).flag(fflag_color)) maybe_update_mat_diffuse(f_color(ff));
        }
        Vertex v = va[mod3(vi + pivot)];
        render_corner(mesh, mesh.corner(v, ff));
        pivot = 3 - pivot;
      }
      glEnd();
      Sstriplen.enter(striplen);
    }
  } else {
    int ntriangles = 0;
    for (Face f : mesh.faces()) {
      // The value quicki not ideal here since it can beat against the number of entries per list in the id_face Map.
      if (ii) {
        if (!--ii)
          ii = quicki;
        else
          continue;
      }
      if (mesh.is_triangle(f)) {
        if (ntriangles == buffer_ntriangles) {
          glEnd();
          ntriangles = 0;
        }
        if (!ntriangles) glBegin(GL_TRIANGLES);
        ntriangles++;
      } else {
        if (ntriangles) {
          glEnd();
          ntriangles = 0;
        }
        glBegin(GL_POLYGON);
      }
      render_face(mesh, f);
      if (!ntriangles) glEnd();  // GL_POLYGON.
    }
    if (ntriangles) glEnd();  // GL_TRIANGLES.
  }
}

void draw_mesh(GMesh& mesh) {
  mesh_init(mesh);
  const int buffer_nedges = g_is_ati ? std::numeric_limits<int>::max() : 128;
  if (!ledges || lshading) {
    const bool has_f_color = mesh.gflags().flag(mflag_f_colors);
    const bool has_v_color = mesh.gflags().flag(mflag_v_colors);
    const bool has_c_color = mesh.gflags().flag(mflag_c_colors);
    // const bool has_only_v_color = has_v_color && !has_c_color;
    const bool has_either_color = has_v_color || has_c_color;
    assertw(!(has_f_color && (has_v_color || has_c_color)));
    const bool smooth_shade_model = lsmooth || has_either_color;
    glShadeModel(smooth_shade_model ? GL_SMOOTH : GL_FLAT);
    const bool cannot_strip = !lsmooth && smooth_shade_model;
    initialize_lit();
    update_mat_color(lmesh_color);
    if (ltexture && mesh.gflags().flag(mflag_uv)) {
      glDisable(GL_TEXTURE_GEN_S);
      glDisable(GL_TEXTURE_GEN_T);
    }
    begin_textured_faces();
    draw_lit_faces(false, [&] { draw_mesh_faces(mesh, cannot_strip); });
    end_textured_faces();
  }
  if (lcolormap) glDisable(GL_TEXTURE_2D);
  if (ledges) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    int ii = lquickmode ? quicki : 0;
    int nedges = 0;
    const Pixel pix_ordinary = edge_color();
    for (Edge e : mesh.edges()) {
      if (ii) {
        if (!--ii)
          ii = quicki;
        else
          continue;
      }
      if (cullbackedges && lcullface && !uvtopos && !defining_dl) {
        const Point& p = mesh.point(mesh.vertex1(e));
        const Vector vtoe = p - feyetomodel.p();
        bool cull = true;
        for (Face f : mesh.faces(e)) {
          if (dot(vtoe, f_pnor(f)) < 0.f) {
            cull = false;
            break;
          }
        }
        if (cull) continue;
      }
      int ithick;
      const Pixel* pcolor;
      if (mesh.is_boundary(e)) {
        ithick = thickboundary;
        pcolor = &pix_bndedgecolor;
      } else if (mesh.flags(e).flag(GMesh::eflag_sharp)) {
        ithick = thicksharp;
        pcolor = &pix_sharpedgecolor;
      } else {
        ithick = thicknormal;
        pcolor = &pix_ordinary;
      }
      if (!ithick) continue;
      if (ithick != g_pthick && nedges) {
        glEnd();
        nedges = 0;  // Change of state.
      }
      set_thickness(ithick);
      if (nedges == buffer_nedges) {
        glEnd();
        nedges = 0;
      }
      // Set the color only after any glEnd(), so that it never follows the last vertex of a glBegin()/glEnd() block:
      //  in a display list, Mesa (26.0) loses such a trailing attribute if the state changes before the next block.
      update_cur_color(*pcolor);
      if (!nedges) glBegin(GL_LINES);
      nedges++;
      if (uvtopos && mesh.gflags().flag(mflag_uv)) {
        Uv uv11 = c_uv(mesh.corner(mesh.vertex1(e), mesh.face1(e)));
        Uv uv21 = c_uv(mesh.corner(mesh.vertex2(e), mesh.face1(e)));
        if (1) {
          Point p11(uv11[0], uv11[1], 0.f);
          Point p21(uv21[0], uv21[1], 0.f);
          glVertex3fv(p11.data());
          glVertex3fv(p21.data());
        }
        if (mesh.face2(e)) {
          Uv uv12 = c_uv(mesh.corner(mesh.vertex1(e), mesh.face2(e)));
          Uv uv22 = c_uv(mesh.corner(mesh.vertex2(e), mesh.face2(e)));
          if (uv11 != uv12) {
            Point p12(uv12[0], uv12[1], 0.f);
            Point p22(uv22[0], uv22[1], 0.f);
            glVertex3fv(p12.data());
            glVertex3fv(p22.data());
          }
        }
      } else {
        glVertex3fv(mesh.point(mesh.vertex1(e)).data());
        glVertex3fv(mesh.point(mesh.vertex2(e)).data());
      }
    }
    if (nedges) glEnd();  // GL_LINES
    if (sphereradius) {
      static Map<GMesh*, float> mesh_radii;
      bool is_new;
      float& mesh_radius = mesh_radii.enter(&mesh, 0.f, is_new);
      if (is_new) {
        const Bbox bbox{mesh.vertices() | views::transform([&](Vertex v) { return mesh.point(v); })};
        mesh_radius = bbox.max_side();
        assertw(mesh_radius > 0.f);
      }
      glShadeModel(GL_SMOOTH);
      initialize_lit();
      update_mat_color(cusp_color);
      for (Vertex v : mesh.vertices()) {
        if (!mesh.flags(v).flag(GMesh::vflag_cusp)) continue;
        render_sphere(mesh.point(v), sphereradius * mesh_radius, 8, 8);
      }
    }
    set_thickness(thicka3d);
  }
  if (strip_lines && !lquickmode) {
    const bool strip_always_connect = strip_lines >= 2;
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(pix_sharpedgecolor);
    set_thickness(thicksharp);
    Point pp;
    Face fp = nullptr;
    bool stripstarted = false;
    CArrayView<Face> fa = map_mfa.get(&mesh);
    for (Face f : fa) {
      const Vec3<Point> triangle = mesh.triangle_points(f);
      Point p = interp(triangle);
      if (1) p = interp(feyetomodel.p(), p, edgeoffset);
      int afound = 0;
      if (1) {
        for (Face ff : mesh.faces(f)) {
          if (ff == fp) {
            afound = 1;
            break;
          }
        }
      } else {  // For cover faces in Edge Processing project.
        for (Vertex v : mesh.vertices(f)) {
          for (Face ff : mesh.faces(v)) {
            if (ff == fp) {
              afound = 1;
              break;
            }
          }
        }
      }
      if (strip_always_connect && fp && !afound) afound = 2;
      if (afound && cullbackedges && lcullface) {
        if (dot(p - feyetomodel.p(), f_pnor(f)) > 0.f)
          afound = 0;
        else if (dot(pp - feyetomodel.p(), f_pnor(fp)) > 0.f)
          afound = 0;
      }
      if (afound) {
        if (!stripstarted) {
          stripstarted = true;
          glBegin(GL_LINE_STRIP);
          glVertex3fv(pp.data());
        }
        // const Pixel pix_lightblue(0xA0, 0xA0, 0xFF);
        // const Pixel pix_lightblue(0x90, 0x90, 0xFF);
        // const Pixel pix_lightblue(0xC0, 0xC0, 0xFF);
        const Pixel pix_lightblue = Pixel::white();
        update_cur_color(afound == 1 ? pix_sharpedgecolor : pix_lightblue);
        // Cannot change linewidth here in middle of line_strip.
        glVertex3fv(p.data());
      } else {
        if (stripstarted) {
          stripstarted = false;
          glEnd();
        }
      }
      fp = f;
      pp = p;
    }
    if (stripstarted) {
      // stripstarted = false;
      glEnd();
    }
    set_thickness(thicka3d);
  }
}

void draw_all() {
  static bool is_init = false;
  if (!is_init) {  // Make sure all loaded to avoid later stalls.
    is_init = true;
    for (int i = g_xobs.min_segn(); i <= g_xobs.max_segn(); i++) {
      if (!setup_ob(i)) continue;
      if (g_xobs[i]._mesh) mesh_init(*g_xobs[i]._mesh);
    }
  }
  static const bool no_dl = getenv_bool("G3D_NO_DL");
  for (int i = g_xobs.min_segn(); i <= g_xobs.max_segn(); i++) {
    if (hw.suggests_stop() && !inpicture) break;
    if (!g_xobs.defined(i) || !g_xobs.vis[i]) continue;
    if (!setup_ob(i)) continue;

    // DL Tests 2002-05-28: frames / sec (before use_dl -> after use_dl)
    //  dragonf 200k faces: (-geom 500x500)
    //   .m polygons        3.3 -> 5.8
    //   .m ntriangles=inf  3.7 -> 20.3 ** and long dl compile!
    //   .m ntriangles=128  3.7 -> 26.7
    //   .m ntriangles=32   3.7 -> 26.8
    //   .m strips~4 (NEW)      -> 45.5 !
    //   .pm (strips)       5.9 -> 42.5
    //   .pm ntriangles=inf 5.4 -> 9.9  (and long dl compile)
    //   .pm ntriangles=128 5.4 -> 26.7
    //   .tmpm shaded       6.7 -> 15.4
    //   .tmpm textured     6.4 -> 53.3
    //
    // If the mesh has been modified since cached, turn off all caching.
    if (use_dl && svalid_dl.contains(i) && g_xobs[i]._mesh && !g_xobs[i]._mesh->gflags().flag(g3d::mflag_ok)) {
      svalid_dl.remove(i);
      static const bool g3d_force_dl1 = getenv_bool("G3D_FORCE_DL1");
      if (!g3d_force_dl1) use_dl = false;
    }
    if (no_dl) use_dl = false;
    static Map<int, int> mdlnum;
    // A PLY mesh drawn from buffer objects is already in graphics memory, so its object needs no display list.
    const bool ob_uses_buffers = (g_xobs[i]._ply_state && g_xobs[i]._ply_state->uses_buffers()) ||
                                 (g_xobs[i]._pms && g_xobs[i]._pms->uses_buffers());
    if (use_dl && !ob_uses_buffers) {
      bool is_new;
      int& dlnum = mdlnum.enter(i, 0, is_new);
      if (is_new) dlnum = assertx(glGenLists(1));
      if (!svalid_dl.contains(i)) {
        defining_dl = true;
        // glNewList(dlnum, GL_COMPILE_AND_EXECUTE);  // Bad: slow!
        glNewList(dlnum, GL_COMPILE);
        initialize_lit(), initialize_unlit();  // Force state record.
      } else {
        glCallList(dlnum);
        continue;
      }
    }

    if (i == 1 && sr_mode) {
#if defined(DEF_SR)
      draw_sr();
#endif
    } else if (i == 1 && (sc_mode || psc_mode)) {
#if defined(DEF_SC)
      draw_sc();
#endif
    } else if (i == 1 && sc_gm_mode) {
#if defined(DEF_SC)
      draw_sc_gm(Gmorphs[sc_gm_morph].getK());
#endif
    } else {
      GxObject& ob = g_xobs[i];
      if (ob._mesh) draw_mesh(*ob._mesh);
      draw_list(ob.traverse(), ob._points_are_uncolored);
      if (ob._pms) ob._pms->draw();
      if (ob._ply_state) ob._ply_state->draw();
    }
    if (g_xobs[i]._mesh) g_xobs[i]._mesh->gflags().flag(g3d::mflag_ok) = true;  // If sc_mode, psc_mode, etc.

    if (defining_dl) {
      defining_dl = false;
      static const bool debug_dl = getenv_bool("DL_DEBUG");
      if (debug_dl) {
        HH_TIMER("_dl_create");
        glEndList();
      } else {
        glEndList();
      }
      assertx(svalid_dl.add(i));
      // Submit the new list before calling it: with an Intel driver (32.0.101.8826, 2026-11-26), the first call of a
      //  just-compiled list drew its flat-shaded triangle strips with smooth shading.
      glFlush();
      glCallList(mdlnum.get(i));
    }
  }
}

void wrap_draw(bool show) {
  if (sr_mode) {
#if defined(DEF_SR)
    sr_wrap_draw(show);
#endif
    return;
  }
  if (psc_mode) {
#if defined(DEF_SC)
    psc_wrap_draw(show);
#endif
    return;
  }
  if (sc_gm_mode) {
#if defined(DEF_SC)
    sc_gm_wrap_draw(show);
#endif
    return;
  }
  if (PmState* pms = slider_pm()) {
    if (!pm_slider_hidden) pms->wrap_draw(show);
    return;
  }
  if (!slidermode) return;
  Array<Slider> sliders = {
      Slider{"ambient", &ambient},
      Slider{"lightsource", &lightsource},
      Slider{"fdisplacepolygon", &fdisplacepolygon},
      Slider{"flinewidth", &flinewidth},
  };
  if (!show) {
    if (button_active) {
      const Vec2<float> yxf = HB::get_pointer().value();
      const float dval = std::exp((yxf[0] - yx_pointer_old[0]) * -1.5f * g3d::fchange);
      const int i = int(yx_pointer_old[1] * sliders.num() * .9999f);
      *sliders[i].val *= dval;
      hw.redraw_later();
    }
  } else {
    for_int(i, sliders.num()) {
      float x = (i + .2f) / sliders.num();
      HB::draw_text(V(.12f, x), sliders[i].name);
      HB::draw_text(V(.17f, x), sform("%g", *sliders[i].val));
    }
  }
}

void process_print() {
  hw.hard_flush();
  Image image(win_dims);
  const int nypix = win_dims[0], nxpix = win_dims[1];
  // IMAGE* image = iopen(imagefilename.c_str(), "w", RLE(1), 3, nxpix, nypix, 3);
  // pixmode(); default 32 bit size fine, row order unimportant.
  // drawmode(); NORMALDRAW is fine.
  glPushAttrib(GL_PIXEL_MODE_BIT);
  {         // Save GL_READ_BUFFER.
    if (0)  // On 2016-09-07, disabled because we do want the most-recent rendering, which is in the backbuffer.
      glReadBuffer(GL_FRONT);  // Default is GL_BACK if doublebuffered.
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    // glPixelStorei(GL_PACK_ROW_LENGTH, nxpix*3);
    if (nxpix < 44) {
      // Generally slow for RemoteDesktop, but must use this to counter OpenGL bug if nxpix < 44.
      for_int(y, nypix) glReadPixels(0, y, nxpix, 1, GL_RGBA, GL_UNSIGNED_BYTE, image[y].data());
    } else {
      glReadPixels(0, 0, nxpix, nypix, GL_RGBA, GL_UNSIGNED_BYTE, image.data());
    }
  }
  glPopAttrib();
  if (1) image.reverse_y();  // Because glReadPixels() has image origin at lower-left.
  if (movie_desire_video) {
    if (!movie_video) {
      assertx(!movie_frame);
      movie_video.emplace(concat(V(movie_nframes), image.dims()));
      movie_video->attrib().suffix = "mp4";                                             // Useful default.
      movie_video->attrib().framerate = 60;                                             // Useful default.
      movie_video->attrib().bitrate = max(1'000'000, int(product(image.dims()) * 10));  // ~20 Mbps at FullHD.
    }
    (*movie_video)[movie_frame].assign(image);
  } else {
    string name = imagefilename;
    if (movie_nframes) name = sform("%s.%03d.bmp", movie_root_name.c_str(), movie_frame);
    if (name[0] == '|') image.set_suffix("bmp");
    if (name == "-") image.set_suffix("png");
    if (movie_nframes) image.set_silent_io_progress(true);
    image.write_file(name);
  }
}

void toggle_attribute(Vec<bool, k_max_object>& attrib) {
  bool allvis = true;
  for (int i = g_xobs.min_segn(); i <= g_xobs.max_segn(); i++)
    if (g_xobs.defined(i) && !g_xobs.vis[i]) allvis = false;
  for_int(i, k_max_object) {
    if (!allvis && (!g_xobs.defined(i) || !g_xobs.vis[i])) continue;
    bool& val = attrib[i];
    val = !val;
  }
}

void all_reset() {
  for_int(i, k_max_object) {
    if (!g_xobs.defined(i)) continue;
    g_xobs.cullface[i] = true;
    g_xobs.reverse_cull[i] = false;
    g_xobs.shading[i] = true;
    g_xobs.smooth[i] = true;
    g_xobs.edges[i] = false;
  }
  mdepthcue = false;
  antialiasing = true;
  perspec = true;
  uvtopos = false;
  slidermode = false;
  pm_slider_hidden = false;
  outside_frustum = false;
  butquick = false;
  quickmode = false;
  strip_lines = 0;
  quicki = 4;
  fdisplacepolygon = 1.f;
  flinewidth = 1.f;
  frustum_frac = 1.4f;
  texture_active = false;
  colormap_active = normalmap_active = true;
  if (0) {
    ambient = .30f;
    lightsource = .65f;
    anisotropy = std::numeric_limits<int>::max();
    set_anisotropy();
  }
}

// *** GxObject

Color create_mat_color(const A3dVertexColor& vc) {
  Color col;
  col.d = pack_color(vc.d);
  col.s = pack_color(vc.s);
  col.g = vc.g[0];
  return col;
}

bool operator==(const A3dVertexColor& c1, const A3dVertexColor& c2) {
  return c1.d == c2.d && c1.s == c2.s && c1.g == c2.g;
}

void GxObject::add(const A3dElem& el) {
  assertx(_opened);
  assertx(el.num());
  switch (el.type()) {
    case A3dElem::EType::polygon: {
      auto n = make_unique<NodePolygon>();
      bool hasvnors = false, hascolors = false;
      for_int(i, el.num()) {
        if (!is_zero(el[i].n)) hasvnors = true;
        if (i && el[i].c != el[0].c) hascolors = true;
      }
      n->poly.init(el.num());
      if (hasvnors) n->vnors.init(el.num());
      n->colors.init(hascolors ? el.num() : 1);
      for_int(i, el.num()) {
        n->poly[i] = el[i].p;
        if (hasvnors) n->vnors[i] = el[i].n;
        if (!i || hascolors) {
          const A3dVertexColor* c = el[i].c.g[0] ? &el[i].c : &k_default_color;
          n->colors[i] = create_mat_color(*c);
        }
      }
      n->pnor = n->poly.get_normal();
      if (!n->poly.is_convex() && !num_concave++ && s_idraw) Warning("Have concave polygons in a3d");
      append(std::move(n));
      break;
    }
    case A3dElem::EType::polyline: {
      if (0 && el.num() == 2 && el[0].p == el[1].p) {
        // Because zero-length lines don't show up under GL; but, confuses OpenGL display list optimizer.
        // And, why treat zero-length lines differently from 1e-10f lines?
        auto n = make_unique<NodePoint>();
        n->p = el[0].p;
        n->color = pack_color(el[0].c.g[0] ? el[0].c.d : k_default_poly_color.d);
        append(std::move(n));
        return;
      }
      auto n = make_unique<NodeLine>();
      n->pa.init(el.num());
      n->colors.init(el.num());
      for_int(i, el.num()) {
        n->pa[i] = el[i].p;
        n->colors[i] = pack_color(el[i].c.g[0] ? el[i].c.d : k_default_poly_color.d);
      }
      // Problem is that line is still usually invisible, or too visible.
      if (0 && el.num() == 2 && el[0].p == el[1].p) n->pa[1] += Vector(1e-4f, 0.f, 0.f);
      append(std::move(n));
      break;
    }
    case A3dElem::EType::point: {
      auto n = make_unique<NodePoint>();
      n->p = el[0].p;
      n->color = pack_color(el[0].c.g[0] ? el[0].c.d : k_default_poly_color.d);
      append(std::move(n));
      break;
    }
    default: assertnever(string("unknown type '") + narrow_cast<char>(el.type()) + "'");
  }
}

void GxObject::append(unique_ptr<Node> n) {
  _arn.push(std::move(n));
  if (s_idraw) {
    assertx(is_window);
    draw_list(ArView(_arn.last()));
  }
}

void GxObject::close() {
  assertx(_opened);
  _opened = false;
  _points_are_uncolored = !_arn.empty() && ranges::all_of(_arn, [](const unique_ptr<Node>& n) {
    return n->_type == Node::EType::point && down_cast<const NodePoint*>(n.get())->color == Pixel(0, 0, 0, 255);
  });
  if (s_idraw) {
    gl_fixup();
    hw.end_draw_visible();
  }
}

// NOLINTNEXTLINE(readability-make-member-function-const): it modifies the mesh.
void GxObject::morph(float finterp) {  // Here, finterp == 1.f is new,   finterp == 0.f is old.
  use_dl = false;
  GMesh& mesh = *_mesh;
  mesh_init(mesh);
  const bool has_v_color = mesh.gflags().flag(mflag_v_colors);
  const bool has_c_color = mesh.gflags().flag(mflag_c_colors);
  const bool has_only_v_color = has_v_color && !has_c_color;
  const bool has_either_color = has_v_color || has_c_color;
  const int if1 = int(finterp * 256.f), if2 = 256 - if1;
  for (Vertex v : mesh.vertices()) {
    const VertexLOD& vlod = v_lod(v);
    mesh.set_point(v, interp(vlod.Npos, vlod.Opos, finterp));
    if (has_only_v_color) {
      v_color(v) = interp_color(vlod.Nd, vlod.Od, if1, if2);
    } else if (has_either_color) {
      if (mesh.flags(v).flag(vflag_color)) {
        v_color(v) = interp_color(vlod.Nd, vlod.Od, if1, if2);
      } else if (mesh.flags(v).flag(vflag_c_color)) {
        for (Corner c : mesh.corners(v)) {
          const CornerLOD& clod = c_lod(c);
          c_color(c) = interp_color(clod.Nd, clod.Od, if1, if2);
        }
      }
    }
    if (lsmooth) {
      if (mesh.flags(v).flag(vflag_unique_nors)) {
        const Vector nnor = interp_normal(vlod.Nnor, vlod.Onor, finterp);
        for (Corner c : mesh.corners(v)) c_nor(c) = nnor;
      } else {
        for (Corner c : mesh.corners(v)) {
          const CornerLOD& clod = c_lod(c);
          c_nor(c) = interp_normal(clod.Nnor, clod.Onor, finterp);
        }
      }
    }
    if (texture_active) {
      const Uv uv = interp(vlod.Nuv, vlod.Ouv, finterp);
      for (Corner c : mesh.corners(v)) c_uv(c) = uv;
    }
  }
  if (!lsmooth || (ledges && cullbackedges && lcullface)) {
    // We store non-normalized face normals, which OpenGL normalizes (GL_NORMALIZE is always enabled).
    Polygon poly;
    for (Face f : mesh.faces()) {
      if (mesh.is_triangle(f)) {  // The common case; going through Polygon here would be twice as slow.
        f_pnor(f) = get_normal_dir(mesh.triangle_points(f));
      } else {
        mesh.polygon(f, poly);
        f_pnor(f) = poly.get_normal_dir();
      }
    }
  }
}

// *** GxObjects

GxObjects::GxObjects() {
  for_int(i, k_max_object) {
    _link[i] = 0;
    t[i] = Frame::identity();
    vis[i] = false;
    cullface[i] = true;
    reverse_cull[i] = false;
    shading[i] = true;
    smooth[i] = true;
    edges[i] = false;
  }
}

void GxObjects::clear(int segn) {
  assertx(_segn == -1);
  assertx(_link.ok(segn));
  _link[segn] = 0;
  _ob[segn] = nullptr;
  svalid_dl.remove(segn);
  // We could update _imin, _imax here.
}

void GxObjects::open(int segn) {
  assertx(_segn == -1);
  _segn = segn;
  assertx(_link.ok(segn));
  _link[_segn] = 0;
  if (!_ob[_segn]) {  // Create GxObject.
    _imin = min(_imin, _segn);
    _imax = max(_imax, _segn);
    _ob[_segn] = make_unique<GxObject>();
  }
  if (is_window) {
    hw.begin_draw_visible();
    gl_init();
    setup_ob(_segn);
  }
  _ob[_segn]->open(is_window);
}

void GxObjects::make_link(int oldsegn, int newsegn) {
  assertx(_segn == -1);
  assertx(_link.ok(oldsegn));
  assertx(_link.ok(newsegn));
  assertx(oldsegn != newsegn);
  clear(newsegn);
  _link[newsegn] = oldsegn;
  _imin = min(_imin, newsegn);
  _imax = max(_imax, newsegn);
}

GxObject* GxObjects::obp(int i) const {
  assertx(_link.ok(i));
  if (_ob[i]) return _ob[i].get();
  if (_link[i]) return _ob[_link[i]].get();
  return nullptr;
}

}  // namespace

// *** HB function calls

bool HB::init(Array<string>& aargs, bool (*pfkeyp)(const string& s),
              void (*pfbutp)(int butnum, bool pressed, bool shift, const Vec2<float>& yx), void (*pfwheel)(float v),
              void (*pfdraw)()) {
  fkeyp = assertx(pfkeyp);
  fbutp = assertx(pfbutp);
  fwheel = assertx(pfwheel);
  fdraw = assertx(pfdraw);
  quicki = 4;
  mdepthcue = false;
  antialiasing = true;
  perspec = true;
  slidermode = false;
  hither = k_default_hither;
  yonder = k_default_yonder;
  // Had: ambient=.25 lightsource=.75 on SGI.
  // Had: ambient=.60 lightsource=.75 on PC.
  // Changed to high-contrast default on 2002-01-17.
  // (The contrast of the old normal-map images was nice.)
  // Had: ambient = .25f; lightsource = .85f;  // Before 2012-05-02.
  ambient = .30f;      // Was .60f.
  lightsource = .65f;  // Was .75f then .72f.
  backfacec = {.15f, .5f, .15f};
  dbuffer = true;
  Vec3<float> spherecolor = {.2f, 1.f, .2f};  // Was {1.f, .2f, .2f}.
  Vec3<float> meshcold = {.6f, .6f, .6f};     // Was {.8f, .5f, .4f} before 2012-05-02.
  Vec3<float> meshcols = {.5f, .5f, .5f};
  Vec3<float> meshcolp = {4.f, 0.f, 0.f};  // Value 4 to match normal-map; was 5 before 2002-01-17.
  Vec1<float> meshcola = {1.f};
  string sc_filename;
  string sc_gm_filename;
  string psc_filename;
  string sr_filename;
  const bool hw_success = hw.init(aargs);
  ParseArgs args(aargs, "HB_GL");
  HH_ARGSP(edgecolor, "color : 'De' (default: foreground if 'Ds', else black)");
  HH_ARGSP(sharpedgecolor, "#RRGGBB : ''");
  HH_ARGSP(bndedgecolor, "#RRGGBB : ''");
  HH_ARGSP(cullbackedges, "b : cull backfacing 'De' edges");
  HH_ARGSF(outside_frustum, ": view larger than frustum");
  HH_ARGSP(frustum_frac, "f : set fraction larger if outside");
  args.p("-lighta[mbient]", ambient, "f : set ambient intensity [0., 1.]");
  args.p("-lights[ource]", lightsource, "f : set light intensity [0., 1.]");
  args.p("-bfacec[olor]", backfacec, "r g b : set backfacing color");
  args.p("-imagen[ame]", imagefilename, "image_filename : set 'DP' name");
  HH_ARGSP(dbuffer, "val : set double buffering");
  HH_ARGSF(picture, ": output picture and end");
  HH_ARGSD(movie, "nframes root_name : create movie as set of root_name.%03d.bmp files");
  HH_ARGSD(video, "nframes name.mp4 : create movie (360 frames for one 'J' rotation)");
  args.p("-thickb[oundary]", thickboundary, "i : width of bnd edges");
  args.p("-thicks[harp]", thicksharp, "i : width of sharp edges");
  args.p("-thickn[ormal]", thicknormal, "i : width of edges");
  args.p("-thicka[3d]", thicka3d, "i : width of a3d edges");
  args.p("-thickp[oint]", thickpoint, "f : size of a3d points");
  HH_ARGSP(sphereradius, "f : tagged vertices radius");
  HH_ARGSP(spherecolor, "r g b : tagged vertices color");
  args.p("-meshcold[iffuse]", meshcold, "r g b : mesh color diffuse");
  args.p("-meshcols[pecular]", meshcols, "r g b : mesh color specular");
  args.p("-meshcolp[hong]", meshcolp, "c 0 0 : mesh color phong coef");
  args.p("-meshcola[lpha]", meshcola, "a : mesh color alpha");
  HH_ARGSD(texturemap, "image_filename : load color texture map");
  HH_ARGSD(normalmap, "image_filename : load object-space normal map");
  HH_ARGSP(texturenormal, "0 | 1 : whether -texturemap gives normal maps");
  HH_ARGSP(texturelit, "0 | 1 : light color textures without normal maps");
  HH_ARGSP(texturescale, "fac : scale texture coordinates (0=no_wrap)");
  args.p("-sr_mode", sr_filename, "file.pm : selective refinement");
  args.p("-sc_mode", sc_filename, "file.sc : simplicial complex mode");
  args.p("-psc_mode", psc_filename, "file.psc : sc unify stream");
  args.p("-sc_gm_mode", sc_gm_filename, "file.scg : sc geomorph");
  HH_ARGSF(hpix, ": do standard work for profiling");
  HH_ARGSF(worldlight, ": bind light to world coordinates");
  HH_ARGSP(fdisplacepolygon, "f : change OpenGL setting");
#if defined(DEF_SR)
  HH_ARGSP(sr_screen_thresh, "t : fraction window radius");
  HH_ARGSP(sr_regulatenf, "nfaces : regulate # faces");
  HH_ARGSP(sr_fracvtrav, "f : fraction active verts to traverse");
  HH_ARGSP(sr_gain, "val : set regulator gain");
  HH_ARGSP(sr_gtime, "val : # frames for geomorph refinement");
#endif
  HH_ARGSP(noinfo, "bool : do not show info or sliders");
  args.other_args_ok();
  args.other_options_ok();
  args.disallow_prefixes();
  if (!args.parse_and_extract(aargs)) return false;  // After showing the help for "-?".
  if (!hw_success) exit(1);                          // Hw has reported why it could not open the display.
  assign_texture_files();
  pix_edgecolor = parse_color(edgecolor != "" ? edgecolor : "black");
  pix_sharpedgecolor = parse_color(sharpedgecolor);
  pix_bndedgecolor = parse_color(bndedgecolor);
  const bool cusp_bright = sum(spherecolor) > 2.f;
  cusp_color = create_mat_color(
      A3dVertexColor(A3dColor(spherecolor), A3dColor(spherecolor), A3dColor((cusp_bright ? 1.f : 7.f), 0.f, 0.f)));
  mesh_color = create_mat_color(A3dVertexColor(A3dColor(meshcold), A3dColor(meshcols), A3dColor(meshcolp)));
  assertx(meshcola[0] >= 0.f && meshcola[0] <= 1.f);
  mesh_color.d[3] = uint8_from_unit(meshcola[0]);
  if (sr_filename != "") {
#if defined(DEF_SR)
    sr_mode = true;
    use_dl = false;
    read_sr(sr_filename);
#else
    assertnever("not enabled");
#endif
  }
  if (sc_filename != "") {
#if defined(DEF_SC)
    sc_mode = true;
    read_sc(sc_filename);
#else
    assertnever("not enabled");
#endif
  }
  if (psc_filename != "") {
#if defined(DEF_SC)
    assertx(!sc_mode);
    read_psc(psc_filename);
    psc_mode = true;
#else
    assertnever("not enabled");
#endif
  }
  if (sc_gm_filename != "") {
#if defined(DEF_SC)
    assertx(!sc_mode && !psc_mode);
    read_sc_gm(sc_gm_filename);
    sc_gm_mode = true;
    use_dl = false;
#else
    assertnever("not enabled");
#endif
  }
  dummy_use(lod_use_nvertices);
  return true;
}

void HB::set_window_title(const string& s) { hw.set_window_title(s == "" ? "G3dOGL" : s + " - G3dOGL"); }

std::optional<Array<string>> HB::query_files_if_no_stdin() {
  if (!hw.lacks_stdin() || hw.is_hidden()) return {};
  hw.set_open_file_type("Meshes and geometry", "*.ply;*.m;*.pm;*.a3d;*.pts;*.gz");
  return hw.query_open_filenames("");
}

void HB::before_window(void (*pfbefore)()) { hw._fbefore_window = pfbefore; }

void HB::open() {
  // Without a visible window, the program can only end upon the completion of a picture, movie, or video,
  // the "\c" escape in an -hwkey sequence, or -killeof.  (HB::init() runs before G3d parses -killeof.)
  if (hw.is_hidden() && !hw.is_offscreen() && !picture && !hw.has_hwkey() && !g3d::killeof)
    assertnever("Option -hidden requires -picture, -movie, -video, -hwkey, or -killeof (or use -offscreen)");
  // hw.set_default_background("#5987B3");  // Equivalently: .35 .53 .70; "hhblue" == 89, 135, 179.
  hw.set_default_background("white");
  hw.set_default_foreground("black");
  hw.set_default_colors_dark("#242424", "white");  // As in octaviewer.
  hw.set_default_geometry(k_default_geometry);
  hw.set_double_buffering(dbuffer);
  hw.open();
}

void HB::watch_fd0(void (*pfinpu)()) {
  hw._finpu = pfinpu;
  hw.watch_fd0(!!hw._finpu);
}

void HB::quit() { hw.quit(); }

void HB::redraw_later() { hw.redraw_later(); }

void HB::redraw_now() { hw.redraw_now(); }

Vec2<int> HB::get_extents() { return win_dims; }

std::optional<Vec2<float>> HB::get_pointer() {
  if (auto pointer = hw.get_pointer()) {
    const Vec2<int> yx = *pointer;
    return {convert<float>(yx) / convert<float>(win_dims)};
  }
  return {};
}

void HB::set_camera(const Frame& p_real_t, float p_real_zoom, const Frame& p_view_t, float p_view_zoom) {
  tpos = p_real_t;
  tcam = p_view_t;
  real_zoom = p_real_zoom;
  view_zoom = p_view_zoom;
  if (uvtopos) {
    tpos = Frame(Vector(0.f, 0.f, -1.f), Vector(-1.f, 0.f, 0.f), Vector(0.f, 1.f, 0.f), Point(0.5f, 0.5f, 2.5f));
    real_zoom = 0.2f;
    tcam = tpos;
    view_zoom = real_zoom;
    hither = 0.1f;
  }
  tcami = inverse(tcam);
  if (outside_frustum) view_zoom *= frustum_frac;
}

float HB::get_hither() { return hither; }

float HB::get_yonder() { return yonder; }

void HB::set_hither(float h) {
  if (uvtopos) {
    hither = 0.1f;
    return;
  }
  hither = h;
  if (!hither) hither = k_default_hither;
}

void HB::set_yonder(float y) {
  yonder = y;
  if (!yonder) yonder = k_default_yonder;
}

void HB::set_current_object(int obn) {
  // Lighting feature?
  cob = obn;
}

void HB::update_seg(int segn, const Frame& frame, bool vis) {
  assertx(segn >= 0 && segn < k_max_object);
  g_xobs.t[segn] = frame;
  g_xobs.vis[segn] = vis;
}

void HB::draw_space() {
  static bool is_init = false;
  if (!is_init) {
    is_init = true;
    string extensions = gl_extensions_string();
    if (getenv_bool("OPENGL_DEBUG")) SHOW(extensions);
    g_is_ati = extensions.contains("GL_ATI_envmap_bumpmap");
    if (getenv_bool("OPENGL_DEBUG")) SHOW(g_is_ati);
    const char* vendor = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
    const bool is_nvidia = vendor && std::string_view(vendor).contains("NVIDIA");
    g_two_pass_lighting = getenv_int("G3D_TWO_PASS_LIGHTING", is_nvidia ? 1 : 0) != 0;
    if (getenv_bool("OPENGL_DEBUG")) SHOW(vendor, g_two_pass_lighting);
  }
  space_init();
  if (movie_nframes) {
    g3d::lod_level = float(movie_frame) / (movie_nframes - 1.f);
    if (1) {
      // Disabled 2011-01-14 for terrain which became blank since no LOD.
      // Re-enabled 2012-03-06 to create movie from LOD slider; added check "if (!lod_mode)" in G3ddraw.cpp.
      g3d::update_lod();
    }
    // HB::segment_morph_mesh(1, g3d::lod_level);
  }
#if defined(DEF_SR)
  // We assume that there are no graphics calls before this since the last swapbuffer.
  if (sr_mode) sr_pre_space();
#endif
  // There is a 12% slowdown with gcanyon_4k2k_fly2.frames when placing the ClearWindow() before
  //  SrMesh::adapt_refinement() !
  hw.clear_window();  // Computation done before this!
  wrap_draw(false);
  if (picture && !g3d::input) {
    if (!dbuffer) {
      inpicture = true;
    } else {
      // Must generate some dummy frames.
      static int count = 0;
      // SHOW(count);
      HB::redraw_later();
      if (count++ == 2) inpicture = true;
    }
  }
  gl_init();
  draw_all();
  gl_fixup();
  if (outside_frustum) {
    const float xrad = .5f / frustum_frac;
    float x1 = .5f - xrad, x2 = .5f + xrad;
    const float yrad = .5f / frustum_frac;
    float y1 = .5f - yrad, y2 = .5f + yrad;
    HB::draw_segment(V(y1, x1), V(y1, x2));
    HB::draw_segment(V(y2, x1), V(y2, x2));
    HB::draw_segment(V(y1, x1), V(y2, x1));
    HB::draw_segment(V(y1, x2), V(y2, x2));
    if (thicknormal > 1) {
      Vec2<float> yxd = twice(1.f) / convert<float>(win_dims);
      x1 -= yxd[1];
      x2 += yxd[1];
      y1 -= yxd[0];
      y2 += yxd[0];
      HB::draw_segment(V(y1, x1), V(y1, x2));
      HB::draw_segment(V(y2, x1), V(y2, x2));
      HB::draw_segment(V(y1, x1), V(y2, x1));
      HB::draw_segment(V(y1, x2), V(y2, x2));
    }
  }
  if (inpicture) {
    process_print();
    if (movie_nframes) {
      if (movie_frame < movie_nframes - 1) {
        movie_frame++;
        movie_cprogress->update(float(movie_frame) / (movie_nframes - 1));
      } else {
        movie_cprogress.reset();
        inpicture = false;
        if (movie_video) {
          movie_video->write_file(movie_root_name);
          movie_video.reset();
        }
        HB::quit();
      }
    } else {
      inpicture = false;
      HB::quit();
    }
  }
  if (noinfo) {
    g3d::info = 0;
  } else {
    wrap_draw(true);
  }
  assertw(!gl_report_errors());
}

bool HB::special_keypress(char ch) {
  if (PmState* pms = slider_pm(); pms && pms->key_press(ch)) return true;
#if defined(DEF_SR)
  if (sr_mode && sr_key_press(ch)) return true;
#endif
#if defined(DEF_SC)
  if (psc_mode && psc_key_press(ch)) return true;
#endif
  switch (ch) {
    case 'b':
      toggle_attribute(g_xobs.cullface);
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'r':
      toggle_attribute(g_xobs.reverse_cull);
      invalidate_dls();
      hw.redraw_now();
      break;
    case 's':
      toggle_attribute(g_xobs.shading);
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'm':
      toggle_attribute(g_xobs.smooth);
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'e':
      toggle_attribute(g_xobs.edges);
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'u':
      mdepthcue = !mdepthcue;
      hw.redraw_now();
      break;
    case 'a':
      antialiasing = !antialiasing;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'p':
      perspec = !perspec;
      hw.redraw_now();
      break;
    case 'S':
      if (slider_pm()) {
        pm_slider_hidden = !pm_slider_hidden;
      } else {
        slidermode = !slidermode;
        if (slidermode) use_dl = false;
      }
      hw.redraw_now();
      break;
    case 'o':
      outside_frustum = !outside_frustum;
      hw.redraw_now();
      break;
    case 'Q':
      butquick = !butquick;
      quickmode = false;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'q':
      quickmode = !quickmode;
      butquick = false;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 't':
      texture_active = !texture_active;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'd':
      colormap_active = !colormap_active;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'n':
      normalmap_active = !normalmap_active;
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'y':
      update_anisotropy();
      hw.redraw_now();
      break;
    case 'U':
      uvtopos = !uvtopos;
      static bool prev_edges, prev_shading;
      if (uvtopos) {
        prev_edges = g_xobs.edges[cob];
        prev_shading = g_xobs.shading[cob];
        if (!prev_edges) toggle_attribute(g_xobs.edges);
        if (prev_shading) toggle_attribute(g_xobs.shading);
      } else {
        if (g_xobs.edges[cob] != prev_edges) toggle_attribute(g_xobs.edges);
        if (g_xobs.shading[cob] != prev_shading) toggle_attribute(g_xobs.shading);
      }
      invalidate_dls();
      hw.redraw_now();
      break;
    case 'C':
      use_dl = !use_dl;
      invalidate_dls();
      was_using_dl = false;
      hw.redraw_now();
      break;
    case 'T':
      strip_lines = (strip_lines + 1) % 3;  // 0..2
      invalidate_dls();
      hw.redraw_now();
      break;
    case ']':
      quicki *= 2;
      invalidate_dls();
      if (quickmode || butquick) hw.redraw_now();
      break;
    case '[':
      quicki /= 2;
      if (!quicki) quicki = 1;
      invalidate_dls();
      if (quickmode || butquick) hw.redraw_now();
      break;
    case 'E': {
      static int bu_thicknormal = 1;
      if (thicknormal) {
        bu_thicknormal = thicknormal;
        thicknormal = 0;
      } else {
        thicknormal = bu_thicknormal;
      }
      invalidate_dls();
      hw.redraw_now();
      break;
    }
    case '/': {
      string s = g3d::statefile;
      if (hw.query(V(30, 2), "Stateg3d:", s)) {
        g3d::statefile = s;
        g3d::statefile_explicit = true;  // It now applies to all objects.
      }
      break;
    }
    case 'R': {
      string s = imagefilename;
      if (hw.query(V(30, 2), "imagefilename:", s)) imagefilename = s;
      break;
    }
    case 'P': process_print(); break;
    case 'Z':
      all_reset();
      invalidate_dls();
      hw.redraw_now();
      break;
    case '\r':  // Key <enter>/<ret> (== uchar{13} == 'M' - 64); for use in: G3d -key $'\n'
    case '\n': hw.make_fullscreen(!hw.is_fullscreen()); break;
    case '?': {
      const string s = &R"(
Device commands (prefixed by 'D'):
VISIBLE OBJECTS (toggles):
b       backface culling                          r       reverse culling
s       shading (filled faces)                    m       smooth shading
e       mesh edges
TEXTURE MAPS:
t       toggle all texture maps                   y       double the anisotropy (or back to 1)
d       toggle just the diffuse colors            n       toggle just the normal maps
U       toggle view of the uv domain
RENDERING:
a       toggle antialiasing                       p       toggle perspective
u       toggle depth cue                          o       toggle view outside the frustum
E       toggle ordinary (not sharp) edges         T       show triangle strips (3 states)
q       toggle quick mode (draw 1/n of mesh)      Q       toggle quick mode during mouse drags
[ ]     halve, double n for quick mode            C       toggle display-list caching
S       toggle sliders (LOD or lighting)
PROGRESSIVE MESHES (instead of the keys above):
c a     coarsest, finest level of detail
SELECTIVE REFINEMENT (-sr_mode; instead of the keys above):
c a     coarsest, finest mesh (and freeze)        f       toggle freezing of the refinement
K       coarsest mesh, or unfreeze                r       toggle radar (top) view
g       toggle geomorphs                          G       double the geomorph time (2-256 frames)
R       toggle regulation of number of faces      T       toggle triangle strips
OTHER:
/       set the state file (*.s3d)                Z       reset all
P       write an image                            R       set the image file name
<ret>   toggle full screen
)"[1];
      std::cerr << s;
      break;
    }
    default: return false;
  }
  return true;
}

string HB::show_info() {
  const int obn = cob;
  const char texture_char = !texture_active                       ? ' '
                            : colormap_active && normalmap_active ? 't'
                            : colormap_active                     ? 'd'
                            : normalmap_active                    ? 'n'
                                                                  : ' ';
  return sform("[GL %c%c%c%c%c%c%c%c%c%c%c%c]",  //
               g_xobs.cullface[obn] ? 'b' : ' ', g_xobs.reverse_cull[obn] ? 'r' : ' ', g_xobs.shading[obn] ? 's' : ' ',
               g_xobs.smooth[obn] ? 'm' : ' ', g_xobs.edges[obn] ? 'e' : ' ', mdepthcue ? 'u' : ' ',
               antialiasing ? 'a' : ' ', perspec ? 'p' : ' ', slidermode ? 'S' : ' ', texture_char, use_dl ? 'C' : ' ',
               quickmode  ? 'q'
               : butquick ? 'Q'
                          : ' ');
}

HB::VdcResult HB::vdc_from_world(const Point& pi) {
  HB::VdcResult result;
  const Point p = pi * tcami;
  result.zs = p[0];
  if (p[0] >= hither) result.xys = V(.5f - p[1] / p[0] * tzp[1], .5f - p[2] / p[0] * tzp[0]);
  return result;
}

Vector HB::view_ray(const Vec2<float>& yx) {
  if (!perspec) return Vector(1.f, 0.f, 0.f);
  const Vec2<float> extents = view_zoom * convert<float>(win_dims) / float(min(win_dims));
  return Vector(1.f, (1.f - yx[1] * 2.f) * extents[1], (1.f - yx[0] * 2.f) * extents[0]);
}

bool HB::has_depth_buffer() { return true; }

std::optional<Point> HB::surface_point(const Vec2<float>& yx) {
  const int x = int(yx[1] * win_dims[1]), y = int(yx[0] * win_dims[0]);
  if (x < 0 || y < 0 || x >= win_dims[1] || y >= win_dims[0]) return {};
  float depth = 1.f;
  glReadPixels(x, win_dims[0] - 1 - y, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);  // Origin at lower-left.
  if (gl_report_errors() || depth >= 1.f) return {};  // The cleared depth means that no surface is visible.
  const double n = hither, f = yonder;
  const Vec2<float> extents = view_zoom * convert<float>(win_dims) / float(min(win_dims));
  const Vec2<float> lateral = (1.f - yx * 2.f) * extents;  // As in HB::view_ray().
  if (perspec) {
    // Invert the glFrustum() depth mapping.
    const float d = float(2. * f * n / ((f + n) - (2. * depth - 1.) * (f - n)));
    return Point(d, lateral[1] * d, lateral[0] * d) * tcam;
  }
  if (yonder >= k_default_yonder) return {};  // The depth buffer has no precision for an unbounded glOrtho().
  const float d = float(n + depth * (f - n));
  return Point(d, lateral[1], lateral[0]) * tcam;
}

void HB::draw_segment(const Vec2<float>& yx1, const Vec2<float>& yx2) {
  hw.draw_segment(yx1 * convert<float>(win_dims), yx2 * convert<float>(win_dims));
}

Vec2<int> HB::get_font_dims() { return hw.get_font_dims(); }

void HB::draw_text(const Vec2<float>& yx, const string& s) {
  hw.draw_text(convert<int>(floor(yx * convert<float>(win_dims))), s);
}

void HB::draw_row_col_text(const Vec2<int>& yx, const string& s) {
  auto fdims = HB::get_font_dims();
  hw.draw_text(V((yx[0] < 0 ? win_dims[0] + yx[0] * fdims[0] : yx[0] * fdims[0]),
                 (yx[1] == std::numeric_limits<int>::max() ? (win_dims[1] - narrow_cast<int>(s.size()) * fdims[1]) / 2
                  : yx[1] < 0                              ? win_dims[1] + yx[1] * fdims[1] - 2
                                                           : yx[1] * fdims[1] + 2)),
               s);
}

void HB::clear_segment(int segn) { g_xobs.clear(segn); }

void HB::open_segment(int segn) { g_xobs.open(segn); }

void HB::segment_add_object(const A3dElem& el) { g_xobs.add(el); }

namespace {

void set_pms(unique_ptr<PmState> pms) {
  GxObject& ob = g_xobs.opened();
  if (ob._pms) Warning("Object has more than one progressive mesh; keeping the last one");
  ob._pms = std::move(pms);
  invalidate_dls();
}

}  // namespace

void HB::segment_add_pmesh(unique_ptr<PMesh> pmesh) { set_pms(make_unique<PmState>(std::move(pmesh))); }

std::pair<PMeshInfo, int> HB::segment_add_pmesh_file(unique_ptr<RFile> file) {
  set_pms(make_unique<PmState>(std::move(file)));
  const PMesh& pmesh = *g_xobs.opened()._pms->pmesh;
  return {pmesh._info, pmesh._base_mesh._faces.num()};
}

void HB::segment_add_ply(unique_ptr<PlyMesh> ply) {
  GxObject& ob = g_xobs.opened();
  if (ob._ply_state) Warning("Object has more than one PLY mesh; keeping the last one");
  ob._ply_state = make_unique<PlyState>(std::move(ply));
  invalidate_dls();
}

const PlyMesh* HB::segment_ply(int segn) {
  if (!g_xobs.defined(segn) || !g_xobs[segn]._ply_state) return nullptr;
  return g_xobs[segn]._ply_state->_ply.get();
}

void HB::close_segment() { g_xobs.close(); }

void HB::segment_attach_mesh(int segn, GMesh* pmesh) {
  if (!assertw(g_xobs.defined(segn))) return;
  g_xobs[segn]._mesh = pmesh;
}

void HB::make_segment_link(int oldsegn, int newsegn) { g_xobs.make_link(oldsegn, newsegn); }

void HB::segment_morph_mesh(int segn, float finterp) {
  lshading = g_xobs.shading[segn];
  lsmooth = g_xobs.smooth[segn];
  ledges = g_xobs.edges[segn];
  lcullface = g_xobs.cullface[segn];
  lreverse_cull = g_xobs.reverse_cull[segn];
  if (!lshading && ledges) lsmooth = false;  // Cheaper.
  assertx(g_xobs[segn]._mesh);               // LOD mode requires that each object be a mesh.
  g_xobs[segn].morph(finterp);
}

void HB::reload_textures() {
  for (const ObTextures& textures : g_ob_textures.values())
    for (const Texture& texture : {textures.color, textures.normal})
      if (texture) glDeleteTextures(1, &texture.texture_name);
  g_ob_textures.clear();  // They are loaded again when next drawn.
}

void HB::flush() { hw.hard_flush(); }

void HB::beep() { hw.beep(); }

void HB::simulate_key_press(const string& s) { hw.simulate_key_press(s); }

int HB::id() { return 2000; }

void* HB::escape(int code, void* data) {
  const float fdata = *static_cast<float*>(data);
  switch (code) {
    case 1:    // Input "lod".
    case 3: {  // Input "lod_log".
      if (fdata < 0.f) {
        if (g3d::output) std::cout << "lod -1\n" << std::flush;
        if (!use_dl) use_dl = was_using_dl;
      } else {
        if (use_dl) {
          was_using_dl = use_dl;
          use_dl = false;
        }
        if (PmState* pms = slider_pm()) {
          if (code == 1) {
            pms->set_lod(fdata);
          } else {
            pms->set_lod_slider(fdata);
          }
        }
#if defined(DEF_SC)
        if (psc_mode && code == 1) psc_set_lod(fdata);
        if (sc_gm_mode && code == 1) sc_gm_set_lod(fdata);
#endif
      }
      break;
    }
    case 2:
#if defined(DEF_SR)
      if (sr_mode) sr_screen_thresh = fdata;
#endif
      break;
    default: assertnever("");
  }
  return nullptr;
}

namespace {

// *** LOD slider with a logarithmic scale, for PM and PSC modes

// The LOD fraction is linear in the number of vertices (from nv0 to nv1 = nv0 * nv_ratio), whereas the slider
// position t is linear in its logarithm, i.e., nv = nv0 * nv_ratio^t.
float lod_from_slider(float t, float nv_ratio) {
  return nv_ratio > 1.f ? (pow(nv_ratio, t) - 1.f) / (nv_ratio - 1.f) : t;
}

float slider_from_lod(float lod, float nv_ratio) {
  return nv_ratio > 1.f ? std::log1p(lod * (nv_ratio - 1.f)) / std::log(nv_ratio) : lod;
}

// Return the LOD fraction updated by the active mouse button: the left button sets the slider position, and the
// middle button moves it at a rate given by the pointer offset from the window center.
float drag_lod_slider(float lod, float nv_ratio) {
  const Vec2<float> yxf = HB::get_pointer().value();
  switch (button_active) {
    case 1: return lod_from_slider(clamp(1.1f - yxf[0] * 1.2f, 0.f, 1.f), nv_ratio);
    case 2: {
      const float a = (yxf[0] - 0.5f) * -3.f;
      const float a2 = pow(abs(a), 4.f) * sign(a) * g3d::fchange;
      if (!a2) return lod;
      return lod_from_slider(clamp(slider_from_lod(lod, nv_ratio) + a2, 0.f, 1.f), nv_ratio);
    }
    case 3: return lod;  // The right button does not act on the slider.
    default: assertnever("");
  }
}

// Draw the slider with the LOD fraction lod and with tick marks on one side at the powers of ten among the vertex
// counts nv0..nv1, which are distinct from the two-sided interval marks of the geomorph slider in G3ddraw.cpp.
void draw_lod_slider(float lod, int nv0, int nv1) {
  const float nv_ratio = float(nv1) / nv0;
  const auto y_of_slider = [](float t) { return (1.1f - t) / 1.2f; };
  const float yline = .004f, xleft = .05f;
  {  // Current level.
    const float y1 = y_of_slider(slider_from_lod(clamp(lod, 0.f, 1.f), nv_ratio)) - .002f, y2 = y1 + yline;
    const float x1 = xleft + .01f, x2 = xleft + .05f;
    HB::draw_segment(V(y1, x1), V(y1, x2));
    HB::draw_segment(V(y2, x1), V(y2, x2));
    HB::draw_segment(V(y1, x1), V(y2, x1));
    HB::draw_segment(V(y1, x2), V(y2, x2));
  }
  {  // Slider.
    const float y1 = y_of_slider(0.f) + .004f, y2 = y_of_slider(1.f) - .004f, yd = .01f;
    const float x1 = xleft + .02f, x2 = xleft + .04f, xm = xleft + .03f;
    HB::draw_segment(V(y1 + yd, x1), V(y1, xm));
    HB::draw_segment(V(y1 + yd, x2), V(y1, xm));
    HB::draw_segment(V(y1 + yd, x1), V(y1 + yd, x2));
    HB::draw_segment(V(y2 - yd, x1), V(y2, xm));
    HB::draw_segment(V(y2 - yd, x2), V(y2, xm));
    HB::draw_segment(V(y2 - yd, x1), V(y2 - yd, x2));
    HB::draw_segment(V(y1, xm), V(y2, xm));
  }
  if (nv_ratio > 1.f) {  // Tick marks.
    for (int64_t nv = 1; nv <= nv1; nv *= 10) {
      if (nv < nv0) continue;
      const float y = y_of_slider(std::log(float(nv) / nv0) / std::log(nv_ratio));
      HB::draw_segment(V(y, xleft + .03f), V(y, xleft + .037f));
    }
  }
}

// *** OpenGL buffer objects for the PM and PLY meshes

// Whether to draw from OpenGL buffer objects: the context supports them (OpenGL 1.5 or later), and the environment
// variable G3D_NO_BUFFERS is not set.
// (A function pointer from glXGetProcAddress() may be non-null even for an unsupported function.)
bool buffer_objects_supported() {
  static const bool supported = [] {
    if (getenv_bool("G3D_NO_BUFFERS")) return false;
    const char* s = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    if (!s || !std::isdigit(s[0]) || s[1] != '.' || !std::isdigit(s[2])) return false;
    const int major = s[0] - '0', minor = s[2] - '0';
    return major > 1 || minor >= 5;
  }();
  return supported;
}

// Whether an OpenGL context is current, so that buffers can be deleted (e.g., not during exit in a debug build).
bool gl_context_is_current() {
#if defined(_WIN32)
  return wglGetCurrentContext() != nullptr;
#else
  return glXGetCurrentContext() != nullptr;
#endif
}

// The pointer argument of an OpenGL array function, which is a byte offset into the bound buffer object.
const void* buffer_offset(size_t byte_offset) { return reinterpret_cast<const void*>(uintptr_t(byte_offset)); }

// For flat shading, which lights each triangle with the normal of its last (provoking) vertex, rotate each triangle
// to end with a vertex that ends no other triangle (or else with a new copy of a vertex), renumbering the vertices in
// their order of first use.  Returns the original vertex of each new vertex, and sets the normal of each new vertex
// that ends a triangle to that of the triangle (and the others to zero).
Array<int> make_flat_vertices(ArrayView<Vec3<int>> triangles, CArrayView<Vector> triangle_normals, int num_vertices,
                              Array<Vector>& normals) {
  assertx(triangle_normals.num() == triangles.num());
  Array<int> old_index;                      // The original vertex of each new vertex.
  Array<bool> ends_triangle;                 // Whether each new vertex is the last vertex of a triangle.
  Array<int> first_index(num_vertices, -1);  // The first new vertex of each original vertex.
  normals.init(0);
  const auto add_vertex = [&](int vi) {
    old_index.push(vi), normals.push(Vector{}), ends_triangle.push(false);
    return old_index.num() - 1;
  };
  for_int(t, triangles.num()) {
    Vec3<int>& triangle = triangles[t];
    for (int& vi : triangle) {
      if (first_index[vi] < 0) first_index[vi] = add_vertex(vi);
      vi = first_index[vi];
    }
    int k = 2;
    while (k >= 0 && ends_triangle[triangle[k]]) k--;
    if (k < 0) k = 2, triangle[2] = add_vertex(old_index[triangle[2]]);
    ends_triangle[triangle[k]] = true;
    normals[triangle[k]] = triangle_normals[t];
    // A rotation, which preserves the orientation.
    if (k == 0) triangle = V(triangle[1], triangle[2], triangle[0]);
    if (k == 1) triangle = V(triangle[2], triangle[0], triangle[1]);
  }
  return old_index;
}

// Make the vertices for flat shading (see make_flat_vertices()) from the vertex positions and any uvs, and fill
// vertex_buffer with the interleaved position, normal, and any uv of each.  Returns the byte size of a vertex.
int fill_flat_vertex_buffer(unsigned vertex_buffer, ArrayView<Vec3<int>> triangles,
                            CArrayView<Vector> triangle_normals, CArrayView<Point> positions, CArrayView<Uv> uvs,
                            GLenum usage) {
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
  Array<Vector> normals;
  const Array<int> old_index = make_flat_vertices(triangles, triangle_normals, positions.num(), normals);
  const bool has_uvs = uvs.num() > 0;
  const int stride = int(sizeof(Point) + sizeof(Vector) + (has_uvs ? sizeof(Uv) : 0));
  // The size in bytes may exceed the range of int, and thus that of Array.
  const int64_t num_bytes = int64_t{old_index.num()} * stride;
  const auto vertices = std::make_unique_for_overwrite<uint8_t[]>(num_bytes);
  parallel_for({.cycles_per_elem = 60}, range(old_index.num()), [&](int i) {
    const int vi = old_index[i];
    uint8_t* const p = vertices.get() + int64_t{i} * stride;
    std::memcpy(p, positions[vi].data(), sizeof(Point));
    std::memcpy(p + sizeof(Point), normals[i].data(), sizeof(Vector));
    if (has_uvs) std::memcpy(p + sizeof(Point) + sizeof(Vector), uvs[vi].data(), sizeof(Uv));
  });
  glBindBuffer(GL_ARRAY_BUFFER, vertex_buffer);
  glBufferData(GL_ARRAY_BUFFER, num_bytes, vertices.get(), usage);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  return stride;
}

// *** PM of an object

// The initial level of detail is given by the environment variable PM_LOD_NUM_FACES or PM_LOD_LEVEL, or else it is
// the full resolution limited to PM_LOD_MAX_INITIAL_NFACES (by default k_default_max_initial_pm_nfaces, and
// unlimited if -1) faces.
PmState::PmState(unique_ptr<PMesh> pmesh_) : pmesh(std::move(pmesh_)), pmrs(*pmesh), pmi(pmrs) { init_lod(); }

PmState::PmState(unique_ptr<RFile> file_)
    : file(std::move(file_)), pmesh(make_unique<PMesh>()), pmrs((*file)(), pmesh.get()), pmi(pmrs) {
  init_lod();
}

void PmState::init_lod() {
  static const int pm_lod_num_faces = getenv_int("PM_LOD_NUM_FACES", 0);
  static const float pm_lod_level = getenv_float("PM_LOD_LEVEL", -1.f);
  static const float pm_lod_log_level = getenv_float("PM_LOD_LOG_LEVEL", -1.f);
  static const int pm_lod_max_initial = getenv_int("PM_LOD_MAX_INITIAL_NFACES", k_default_max_initial_pm_nfaces);
  if (pm_lod_level >= 0.f && pm_lod_log_level >= 0.f) assertnever("Set only one of PM_LOD_LEVEL and PM_LOD_LOG_LEVEL");
  const PMeshInfo& info = pmesh->_info;
  const int base_nv = pmesh->_base_mesh._vertices.num();
  if (pm_lod_num_faces <= 0 && (pm_lod_level >= 0.f || pm_lod_log_level >= 0.f)) {
    lod_level = pm_lod_log_level >= 0.f ? lod_from_slider(pm_lod_log_level, nv_ratio()) : pm_lod_level;
    pmi.goto_nvertices(base_nv + int(info._tot_nvsplits * lod_level + .5f));
  } else {
    const int max_initial = pm_lod_max_initial >= 0 ? pm_lod_max_initial : info._full_nfaces;
    pmi.goto_nfaces(pm_lod_num_faces > 0 ? pm_lod_num_faces : min(info._full_nfaces, max_initial));
    lod_level = clamp(float(pmi._vertices.num() - base_nv) / max(info._full_nvertices - base_nv, 1), 0.f, 1.f);
  }
}

float PmState::nv_ratio() const { return float(pmesh->_info._full_nvertices) / pmesh->_base_mesh._vertices.num(); }

void PmState::change_lod(float lod) {
  lod_level = clamp(lod, 0.f, 1.f);
  if (!g_per_object_lod) g_shared_lod_slider = shared_slider_applied = slider_from_lod(lod_level, nv_ratio());
  update_lod();
}

void PmState::sync_shared_lod() {
  if (g_per_object_lod || !g_shared_lod_slider || *g_shared_lod_slider == shared_slider_applied) return;
  shared_slider_applied = *g_shared_lod_slider;
  lod_level = lod_from_slider(shared_slider_applied, nv_ratio());
  update_lod(false);
}

void PmState::update_lod(bool output) {
  const float flevel = min(lod_level, 1.f);
  const int nv0 = pmesh->_base_mesh._vertices.num();
  const int nvsplits = pmesh->_info._tot_nvsplits;
  // Apply floor(flevel * (nvsplits + 1)) vsplits, which spreads the levels evenly and applies all of them at 1.
  const int nv = nv0 + min(int(double(nvsplits + 1) * flevel), nvsplits);
  pmi.goto_nvertices(nv);
  invalidate_dls();
  buffers_filled = edge_buffer_filled = false;
  if (g3d::output && output) {
    if (g_lod_output_log) {
      std::cout << "lod_log " << slider_from_lod(lod_level, nv_ratio()) << '\n' << std::flush;
    } else {
      const float val = lod_use_nvertices ? pmi._vertices.num() : lod_level;
      std::cout << "lod " << val << '\n' << std::flush;
    }
  }
}

void PmState::wrap_draw(bool show) {
  sync_shared_lod();
  if (!show) {
    if (button_active && yx_pointer_old[1] < k_one_slider_left_thresh) {
      const float lod = drag_lod_slider(lod_level, nv_ratio());
      if (lod != lod_level) change_lod(lod);
      hw.redraw_later();
    }
  } else {
    int lmargin = !bigfont() ? 6 : 3;
    if (win_dims[1] < 400 && !bigfont()) lmargin -= 3;
    HB::draw_row_col_text(V(1, lmargin), "LOD");
    HB::draw_row_col_text(V(2, lmargin), sform(" %.3f", lod_level));
    HB::draw_row_col_text(V(1, lmargin + 8), "#Faces");
    HB::draw_row_col_text(V(2, lmargin + 8), sform(" %d", pmi._faces.num()));
    // HB::draw_row_col_text(V(4, 21), "#Verts");
    // HB::draw_row_col_text(V(5, 22), std::to_string(pmi._vertices.num()));
    draw_lod_slider(lod_level, pmesh->_base_mesh._vertices.num(), pmesh->_info._full_nvertices);
  }
}

void PmState::set_lod(float lod) {
  if (lod_use_nvertices) {
    const int nv = int(lod);
    const int nv0 = pmesh->_base_mesh._vertices.num();
    const int nvsplits = pmesh->_info._tot_nvsplits;
    if (!assertw(nvsplits)) return;
    change_lod((float(nv) - nv0) / nvsplits);
  } else {
    change_lod(lod);
  }
  hw.redraw_later();
}

void PmState::set_lod_slider(float t) {
  change_lod(lod_from_slider(clamp(t, 0.f, 1.f), nv_ratio()));
  hw.redraw_later();
}

PmState::~PmState() {
  if (gl_context_is_current()) {
    USE_GL_EXT(glDeleteBuffers, PFNGLDELETEBUFFERSPROC);
    if (buffers[0]) glDeleteBuffers(4, buffers.data());
    if (flat_buffers[0]) glDeleteBuffers(2, flat_buffers.data());
  }
}

bool PmState::uses_buffers() const {
  // (The edges in the uv domain, with uvtopos, are drawn by the immediate-mode path.)
  return !(uvtopos && pmesh->_info._has_uv) && buffer_objects_supported();
}

// (With vertex colors, the faces are drawn with GL_SMOOTH to interpolate the colors, and keep the smooth normals.)
bool PmState::flat_shaded() const { return !lsmooth && !pmesh->_info._has_rgb; }

// Whether fill_buffers() reorders the faces of a PM in its buffer objects by an adjacency walk, while the view is
// static.  (A PM drawn from buffer objects gets no display list, but the flag use_dl, which is cleared while the LOD
// slider is dragged, served to defer the walk until the slider is released.)
// On a 10M-face PM (Windows, RTX 3080 Ti, Nov 2026), the serial walk costs 1.0 s after each change of the level of
// detail, and it only speeds up drawing the faces from 5.7 ms to 3.0 ms per frame, which is below the display
// refresh interval at 120 Hz, so it is disabled.
// The walk could instead run in the background: fill_buffers() would upload the unordered triangles and launch
// std::async(std::launch::async, ...) to compute the reordered triangles, which then calls hw.wake_up(); draw()
// would test the std::future with wait_for(0s) and, once it is ready, upload its result into buffers[2].  Because the
// walk reads pmi._faces and pmi._opp, update_lod() would first set a std::atomic<bool> that the walk polls to stop
// early, and wait for the future, before changing the mesh.
constexpr bool k_reorder_pm_faces = false;

// Fill the buffers from the current mesh pmi: a position per wedge (also for the edges), and either the wedges as is
// and the triangles grouped by material, or else (with flat shading) the flat_buffers.
void PmState::fill_buffers(bool reorder) {
  USE_GL_EXT(glGenBuffers, PFNGLGENBUFFERSPROC);
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
  const AWMesh& wmesh = pmi;
  const bool flat = flat_shaded();
  if (!buffers[0]) glGenBuffers(4, buffers.data());
  if (flat && !flat_buffers[0]) glGenBuffers(2, flat_buffers.data());
  const int nw = wmesh._wedges.num(), nf = wmesh._faces.num();
  Array<Point> positions(nw);
  for_int(w, nw) positions[w] = wmesh._vertices[wmesh._wedges[w].vertex].attrib.point;
  glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
  glBufferData(GL_ARRAY_BUFFER, nw * int64_t{sizeof(Point)}, positions.data(), GL_DYNAMIC_DRAW);
  if (!flat) {
    glBindBuffer(GL_ARRAY_BUFFER, buffers[1]);
    glBufferData(GL_ARRAY_BUFFER, nw * int64_t{sizeof(PmWedge)}, wmesh._wedges.data(), GL_DYNAMIC_DRAW);
  }
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  // Group the triangles by material (a counting sort), ignoring the visited bit of the strip renderer.
  const int nmat = max(wmesh._materials.num(), 1);
  const auto matid_of = [&](int f) { return wmesh._faces[f].attrib.matid & ~AWMesh::k_Face_visited_mask; };
  Array<int> counts(nmat, 0);
  for_int(f, nf) counts[matid_of(f)]++;
  material_ranges.init(0);
  Array<int> next(nmat);
  int start = 0;
  for_int(matid, nmat) {
    next[matid] = start;
    if (counts[matid]) material_ranges.push(MaterialRange{matid, start * 3, counts[matid] * 3});
    start += counts[matid];
  }
  // If reorder, order the faces by walking across adjacent faces of the same material, as triangle strips do, so
  // that consecutive triangles share vertices (the order of the faces in a progressive mesh has poor locality).
  // This walk costs more than the rest of this function, so it is omitted while the level of detail changes
  // continuously (e.g., while dragging the slider, when use_dl is cleared).
  Array<int> order;
  order.reserve(nf);
  Array<bool> visited(reorder ? nf : 0, false);
  for_int(f0, nf) {
    if (!reorder) {
      order.push(f0);
      continue;
    }
    int j = 0;
    for (int f = f0; f >= 0 && !visited[f];) {
      visited[f] = true;
      order.push(f);
      int fnext = -1;
      for_int(k, 3) {
        const int jj = mod3(j + k), fn = wmesh.opp_face(f, jj);
        if (fn >= 0 && !visited[fn] && matid_of(fn) == matid_of(f)) {
          fnext = fn;
          j = mod3(jj + 1);
          break;
        }
      }
      f = fnext;
    }
  }
  Array<Vec3<int>> triangles(nf);
  for (const int f : order) triangles[next[matid_of(f)]++] = wmesh._faces[f].wedges;
  if (flat) {
    Array<Vector> triangle_normals(nf);
    parallel_for({.cycles_per_elem = 30}, range(nf), [&](int t) {
      const Vec3<int>& w = triangles[t];
      triangle_normals[t] = ok_normalized(cross(positions[w[0]], positions[w[1]], positions[w[2]]));
    });
    Array<Uv> uvs;
    if (pmesh->_info._has_uv) {
      uvs.init(nw);
      for_int(w, nw) uvs[w] = wmesh._wedges[w].attrib.uv;
    }
    flat_stride =
        fill_flat_vertex_buffer(flat_buffers[0], triangles, triangle_normals, positions, uvs, GL_DYNAMIC_DRAW);
  }
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, flat ? flat_buffers[1] : buffers[2]);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, nf * int64_t{sizeof(Vec3<int>)}, triangles.data(), GL_DYNAMIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
  buffers_filled = true;
  buffers_reordered = reorder;
  buffers_flat = flat;
  edge_buffer_filled = false;
  assertw(!gl_report_errors());
}

// Fill the edge buffer with each edge once (as in AWMesh::ogl_render_edges()), as a pair of wedges.
void PmState::fill_edge_buffer() {
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
  const AWMesh& wmesh = pmi;
  // Visit the faces in blocks, in parallel, first to count their edges and then to gather them in order.
  const int nf = wmesh._faces.num();
  constexpr int block_size = 16'384;
  const int num_blocks = (nf + block_size - 1) / block_size;
  const auto for_edges_in_block = [&](int block, auto func) {
    for (int f = block * block_size; f < min((block + 1) * block_size, nf); f++) {
      const Vec3<int>& w = wmesh._faces[f].wedges;
      for_int(j, 3) {
        const int w0 = w[j], w1 = w[mod3(j + 1)];
        const int v0 = wmesh._wedges[w0].vertex, v1 = wmesh._wedges[w1].vertex;
        if (v0 < v1 || wmesh.opp_face(f, mod3(j + 2)) < 0) func(V(w0, w1));
      }
    }
  };
  Array<int> block_start(num_blocks + 1, 0);
  parallel_for({.cycles_per_elem = 100'000}, range(num_blocks), [&](int block) {
    int count = 0;
    for_edges_in_block(block, [&](const Vec2<int>&) { count++; });
    block_start[block + 1] = count;
  });
  for_int(block, num_blocks) block_start[block + 1] += block_start[block];
  Array<Vec2<int>> edges(block_start[num_blocks]);
  parallel_for({.cycles_per_elem = 100'000}, range(num_blocks), [&](int block) {
    int i = block_start[block];
    for_edges_in_block(block, [&](const Vec2<int>& edge) { edges[i++] = edge; });
  });
  num_edge_indices = edges.num() * 2;
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[3]);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, edges.num() * int64_t{sizeof(Vec2<int>)}, edges.data(), GL_DYNAMIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
  edge_buffer_filled = true;
}

void PmState::draw_faces_from_buffers(int use_texture) {
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  const AWMesh& wmesh = pmi;
  const PMeshInfo& info = pmesh->_info;
  const CArrayView<Pixel> material_colors = wmesh.ogl_material_colors();
  const PmWedge wedge0{};
  const auto offset_in_wedge = [&](const void* member) {
    return buffer_offset(size_t(static_cast<const char*>(member) - reinterpret_cast<const char*>(&wedge0)));
  };
  const bool has_uv = info._has_uv && use_texture;
  if (has_uv) {
    glDisable(GL_TEXTURE_GEN_S);
    glDisable(GL_TEXTURE_GEN_T);
  }
  glEnableClientState(GL_VERTEX_ARRAY);
  glEnableClientState(GL_NORMAL_ARRAY);
  if (buffers_flat) {
    glBindBuffer(GL_ARRAY_BUFFER, flat_buffers[0]);
    glVertexPointer(3, GL_FLOAT, flat_stride, buffer_offset(0));
    glNormalPointer(GL_FLOAT, flat_stride, buffer_offset(sizeof(Point)));
    if (has_uv) {
      glEnableClientState(GL_TEXTURE_COORD_ARRAY);
      glTexCoordPointer(2, GL_FLOAT, flat_stride, buffer_offset(sizeof(Point) + sizeof(Vector)));
    }
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, flat_buffers[1]);
  } else {
    const int stride = int(sizeof(PmWedge));
    glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
    glVertexPointer(3, GL_FLOAT, 0, buffer_offset(0));
    glBindBuffer(GL_ARRAY_BUFFER, buffers[1]);
    glNormalPointer(GL_FLOAT, stride, offset_in_wedge(wedge0.attrib.normal.data()));
    if (has_uv) {
      glEnableClientState(GL_TEXTURE_COORD_ARRAY);
      glTexCoordPointer(2, GL_FLOAT, stride, offset_in_wedge(wedge0.attrib.uv.data()));
    } else if (info._has_rgb) {
      glEnableClientState(GL_COLOR_ARRAY);
      glColorPointer(3, GL_FLOAT, stride, offset_in_wedge(wedge0.attrib.rgb.data()));
    }
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[2]);
  }
  for (const MaterialRange& range : material_ranges) {
    if (!has_uv && !info._has_rgb && material_colors.ok(range.matid)) glColor4ubv(material_colors[range.matid].data());
    glDrawElements(GL_TRIANGLES, range.count, GL_UNSIGNED_INT, buffer_offset(range.start * sizeof(int)));
  }
  glDisableClientState(GL_VERTEX_ARRAY);
  glDisableClientState(GL_NORMAL_ARRAY);
  glDisableClientState(GL_TEXTURE_COORD_ARRAY);
  glDisableClientState(GL_COLOR_ARRAY);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

void PmState::draw_edges_from_buffers() {
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  if (!edge_buffer_filled) fill_edge_buffer();
  glBindBuffer(GL_ARRAY_BUFFER, buffers[0]);
  glEnableClientState(GL_VERTEX_ARRAY);
  glVertexPointer(3, GL_FLOAT, 0, nullptr);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffers[3]);
  glDrawElements(GL_LINES, num_edge_indices, GL_UNSIGNED_INT, nullptr);
  glDisableClientState(GL_VERTEX_ARRAY);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

void PmState::draw_edges_in_uv_domain() const {
  const AWMesh& wmesh = pmi;
  glBegin(GL_LINES);
  for_int(f, wmesh._faces.num()) for_int(j, 3) {
    const Vec3<int>& w = wmesh._faces[f].wedges;
    const int w0 = w[j], w1 = w[mod3(j + 1)];
    // An edge whose two faces share both wedges is continuous in the uv domain, so draw it from just one face; at
    // a uv seam, the two faces draw their two distinct copies of the edge.
    if (const int fn = wmesh.opp_face(f, mod3(j + 2)); fn >= 0 && w0 > w1) {
      const Vec3<int>& wn = wmesh._faces[fn].wedges;
      if (contains(wn, w0) && contains(wn, w1)) continue;
    }
    const Uv& uv0 = wmesh._wedges[w0].attrib.uv;
    const Uv& uv1 = wmesh._wedges[w1].attrib.uv;
    glVertex2fv(uv0.data());
    glVertex2fv(uv1.data());
  }
  glEnd();
}

void PmState::draw_faces_immediate(int use_texture) {
  AWMesh& wmesh = pmi;
  const PMeshInfo& info = pmesh->_info;
  // static const int pm_strips = getenv_int("PM_STRIPS");
  // 2002-05-28: it now always seems faster with strips and it greatly helps when Display Lists are enabled.
  static const bool pm_strips = !getenv_bool("PM_NOSTRIPS");
  if (!pm_strips || info._has_rgb) {
    if (0) Warning("PMesh: no strips for rendering (may be slower)");
    wmesh.ogl_render_faces_individually(info, use_texture);
  } else if (defining_dl && g_is_ati) {
    // Much faster to create display list, since fewer primitives.
    wmesh.ogl_render_faces_individually(info, use_texture);
  } else {
    wmesh.ogl_render_faces_strips(info, use_texture);
  }
}

void PmState::draw() {
  sync_shared_lod();
  AWMesh& wmesh = pmi;
  const PMeshInfo& info = pmesh->_info;
  const bool use_buffers = uses_buffers();
  const bool reorder = k_reorder_pm_faces && use_dl;
  if (use_buffers && (!buffers_filled || (reorder && !buffers_reordered) || buffers_flat != flat_shaded()))
    fill_buffers(reorder);
  if (!ledges || lshading) {
    // Option lquickmode not handled, nor option lsmooth without buffers.
    if (!use_buffers && !info._has_rgb) assertw(lsmooth);
    glShadeModel(lsmooth || info._has_rgb ? GL_SMOOTH : GL_FLAT);
    initialize_lit();
    update_mat_color(lmesh_color);
    begin_textured_faces();
    // A material without "rgb" has the mesh color.
    if (wmesh.ogl_material_colors().empty()) wmesh.ogl_process_materials(mesh_color.d);
    draw_lit_faces(use_buffers, [&] {
      if (use_buffers)
        draw_faces_from_buffers(ltexture);
      else
        draw_faces_immediate(ltexture);
    });
    end_textured_faces();
  }
  if (lcolormap) glDisable(GL_TEXTURE_2D);
  if (ledges) {
    // Options cullbackedges, lquickmode not handled.
    glShadeModel(GL_FLAT);
    initialize_unlit();
    set_thickness(thicknormal);
    update_cur_color(edge_color());
    if (uvtopos && info._has_uv)
      draw_edges_in_uv_domain();
    else if (use_buffers)
      draw_edges_from_buffers();
    else
      wmesh.ogl_render_edges();
    set_thickness(thicka3d);
  }
}

bool PmState::key_press(char ch) {
  switch (ch) {
    case 'c':
      change_lod(0.f);
      if (g3d::output) std::cout << "lod -1\n" << std::flush;
      hw.redraw_now();
      break;
    case 'a':
      change_lod(1.f);
      if (g3d::output) std::cout << "lod -1\n" << std::flush;
      hw.redraw_now();
      break;
    default: return false;
  }
  return true;
}

// *** SR mode

#if defined(DEF_SR)

SrMesh srmesh;
int sr_ntstrips;
int sr_ncachemiss;
bool sr_freeze;
bool sr_radar;
bool sr_striplines;
double sr_refinement_time;
constexpr float sr_hither_radar = 1.0f;
const string sr_stats_filename = getenv_string("G3D_SR_STATS");
float sr_radar_old_hither;
bool sr_morph_active;

void read_sr(const string& filename) {
  HH_TIMER("_read_sr");
  RFile fi(filename);
  for (string line; fi().peek() == '#';) assertx(my_getline(fi(), line));
  assertx(fi().peek() == 'P' || fi().peek() == 'S');
  const bool srm_input = fi().peek() == 'S';
  if (!srm_input) {
    PMeshRStream local_pmrs(fi());
    // Note that there is no memory-resident PMesh; great!
    srmesh.read_pm(local_pmrs);
  } else {
    srmesh.read_srm(fi());
  }
  g3d::UpdateOb1Bbox(srmesh.get_bbox());
  if (g3d::g_filename == "") g3d::g_filename = filename;
}

void sr_regulator() {
  const float goal_nfaces = sr_regulatenf;
  if (!goal_nfaces) return;
  const int cur_nfaces = srmesh.num_active_faces();
  const float minpixtol = 0.5f;
  if (!product(win_dims)) {  // Window is iconified on _WIN32.
    // Don't modify sr_screen_thresh.
  } else {
    const float min_screen_thresh = 2.0f * minpixtol / min(win_dims);
    if (abs(cur_nfaces - goal_nfaces) > 10) sr_screen_thresh *= pow(cur_nfaces / goal_nfaces, sr_gain);
    sr_screen_thresh = max(sr_screen_thresh, min_screen_thresh);
  }
  const float pixtol = sr_screen_thresh * min(win_dims) * .5f;
  static int count;
  if (++count > 50)  // Ignore the transient behavior in the first 50 frames.
    HH_SSTAT(Stau, pixtol);
}

void sr_adapt_refinement() {
  // Timer timer;
  // timer.start();
  // Note: called before setup_ob(), so we must form the parameters we need here ourselves!
  {
    SrViewParams vp;
    vp.set_frame(tpos * inverse(g_xobs.t[1]));
    if (!product(win_dims)) {  // Window is iconified on _WIN32.
      vp.set_zooms(twice(1.f));
    } else {
      vp.set_zooms(real_zoom * convert<float>(win_dims) / float(min(win_dims)));
    }
    vp.set_screen_thresh(sr_screen_thresh);
    const float true_hither = !sr_radar ? hither : hither < 1.f ? hither : sr_radar_old_hither;
    vp.set_hither(true_hither);
    vp.set_yonder(yonder == k_default_yonder ? -1.f : yonder);
    srmesh.set_view_params(vp);
  }
  {
    // const float upper_limit = 1.1f;
    // int max_active_faces = sr_regulatenf ? sr_regulatenf * upper_limit : std::numeric_limits<int>::max();
    const int nvtrav =
        sr_fracvtrav >= 1.f ? std::numeric_limits<int>::max() : int(srmesh.num_active_vertices() * sr_fracvtrav);
    srmesh.adapt_refinement(nvtrav);
  }
  // timer.stop();
  // sr_refinement_time = timer.real();
  sr_refinement_time = 0.;
  // if (sr_morph_active) hw.redraw_later();
  // NOTE: if sr_fractrav < 1.f, should somehow detect if the entire active
  //  vertex list has been traversed over several frames without any changes!
  if (srmesh.is_still_morphing() || srmesh.is_still_adapting()) hw.redraw_later();
}

unique_ptr<WFile> sr_stats_file;

void sr_pre_space() {
  if (sr_stats_filename != "") {
    // Output stats on previously drawn frame.
    if (!sr_stats_file) {
      sr_stats_file = make_unique<WFile>(sr_stats_filename);
    } else {
      // We have a previous frame.
      std::ostream& os = (*sr_stats_file)();
      os << sform("%6.4f %6.4f %6d %7.5f %4.2f\n",  //
                  sr_refinement_time, g3d::fchange, srmesh.num_active_faces(), sr_screen_thresh,
                  float(sr_ncachemiss) / srmesh.num_active_faces());
    }
  }
  {
    static const bool g3d_sr_stats = getenv_bool("G3D_SR_STATS2");
    if (g3d_sr_stats) {
      HH_SSTAT(Ssr_vgr, float(srmesh.num_vertices_refine_morphing()) / srmesh.num_active_vertices());
      HH_SSTAT(Ssr_vgc, float(srmesh.num_vertices_coarsen_morphing()) / srmesh.num_active_vertices());
    }
  }
  {
    static const int g3d_dump_frame = getenv_int("G3D_DUMP_FRAME");
    static int frame;
    if (g3d_dump_frame && frame++ == g3d_dump_frame) {
      SHOW("dumping v.m and sleep 10 s");
      const GMesh gmesh = srmesh.extract_gmesh();
      WFile fi("v.m");
      gmesh.write(fi());
      my_sleep(10.);
    }
  }
  if (!sr_freeze) {
    sr_regulator();
    sr_adapt_refinement();
  }
}

void draw_sr() {
  // Options lsmooth, lquickmode not handled.
  if (sr_striplines) enable_polygon_offset();
  sr_ntstrips = 0;
  sr_ncachemiss = 0;
  static const bool sr_no_strips = getenv_bool("SR_NO_STRIPS");
  static const bool sr_use_tvc = getenv_bool("SR_USE_TVC");
  // A material without "rgb" has the mesh color.
  if (srmesh.ogl_material_colors().empty()) srmesh.ogl_process_materials(mesh_color.d);
  if (!ledges || lshading) {
    assertw(lsmooth);
    glShadeModel(lsmooth ? GL_SMOOTH : GL_FLAT);
    initialize_lit();
    update_mat_color(lmesh_color);
    begin_textured_faces();
    if (sr_no_strips) {
      Warning("SrMesh: not using strips for rendering");
      srmesh.ogl_render_faces_individually(lnormalmap);
    } else if (!sr_use_tvc) {
      srmesh.ogl_render_faces_strips(lnormalmap);
    } else {
      srmesh.ogl_render_faces_tvc(lnormalmap);
    }
    end_textured_faces();
  }
  if (lcolormap) glDisable(GL_TEXTURE_2D);
  if (sr_striplines) {
    assertw(!ltexture);
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(pix_sharpedgecolor);
    set_thickness(thicksharp);
    if (!sr_use_tvc) {
      sr_ntstrips = srmesh.ogl_render_striplines();
    } else {
      sr_ncachemiss = srmesh.ogl_render_tvclines();
    }
  }
  if (ledges && !ltexture) {
    // Options cullbackedges, lquickmode not handled.
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(edge_color());
    set_thickness(thicknormal);
    srmesh.ogl_render_edges();
    set_thickness(thicka3d);
  }
  static const bool show_radii = getenv_bool("SHOW_RADII");
  if (show_radii) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(edge_color());
    srmesh.ogl_show_radii();
  }
  static const int show_residuals = getenv_int("SHOW_RESIDUALS");  // 0, 1, 2
  if (show_residuals) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    update_cur_color(edge_color());
    set_thickness(thicknormal);
    srmesh.ogl_show_residuals(show_residuals >= 2);
    set_thickness(thicka3d);
  }
}

void sr_wrap_draw(bool show) {
  if (sr_radar) {
    static float sr_bu_hither;
    static float sr_bu_yonder;
    if (!show) {
      sr_bu_hither = hither;
      hither = sr_hither_radar;  // To avoid shimmering.
      sr_bu_yonder = yonder;
      yonder = k_default_yonder;  // To be able to see in radar view.
    } else {
      hither = sr_bu_hither;
      yonder = sr_bu_yonder;
    }
  }
  if (show && g3d::info) {
    const int nf = srmesh.num_active_faces();
    float pixtol = sr_screen_thresh * min(win_dims) * .5f;
    if (outside_frustum) pixtol /= frustum_frac;
    const bool morph = sr_morph_active;
    const string s1 = sform("faces=%-5d", nf);
    string s2 = !bigfont() || !morph ? sform(" pixtol=%4.2f", pixtol) : sform(" pix=%4.2f", pixtol);
    string s3 =
        (!morph       ? ""
         : !bigfont() ? sform(" morph%02d vgr=%04.1f%% vgc=%04.1f%%",  //
                              sr_gtime, srmesh.num_vertices_refine_morphing() * 100.f / srmesh.num_active_vertices(),
                              srmesh.num_vertices_coarsen_morphing() * 100.f / srmesh.num_active_vertices())
                      : sform("vgr=%04.1f%% vgc=%04.1f%%",  //
                              srmesh.num_vertices_refine_morphing() * 100.f / srmesh.num_active_vertices(),
                              srmesh.num_vertices_coarsen_morphing() * 100.f / srmesh.num_active_vertices()));
    const string s4 = (sr_ntstrips     ? sform(" f/strip=%4.1f", float(nf) / sr_ntstrips)
                       : sr_ncachemiss ? sform(" v/t=%4.2f", float(sr_ncachemiss) / srmesh.num_active_faces())
                                       : "");
    if (!bigfont()) {
      HB::draw_row_col_text(V(1, 4), s1 + s2 + s3 + s4);
    } else {
      if (!morph) {
        s3 = s2.substr(1);
        s2 = "";
      }
      HB::draw_row_col_text(V(1, 0), s1 + s2);
      HB::draw_row_col_text(V(2, 0), s3);
      HB::draw_row_col_text(V(3, 0), s4);
    }
  }
  if (slidermode) {
    Array<Slider> sliders;
    if (sr_screen_thresh) sliders.push(Slider{"screen_thresh", &sr_screen_thresh});
    if (sr_regulatenf) sliders.push(Slider{"regulatenf", &sr_regulatenf});
    if (sr_gain) sliders.push(Slider{"gain", &sr_gain});
    if (sr_fracvtrav) sliders.push(Slider{"fracvtrav", &sr_fracvtrav});
    if (outside_frustum) sliders.push(Slider{"frustum_frac", &frustum_frac});
    if (!show) {
      if (button_active) {
        const Vec2<float> yxf = HB::get_pointer().value();
        const float dval = std::exp((yxf[0] - yx_pointer_old[0]) * -1.5f * g3d::fchange);
        const int i = int(yx_pointer_old[1] * sliders.num() * .9999f);
        *sliders[i].val *= dval;
        hw.redraw_later();
      }
    } else {
      if (!bigfont() || g3d::info == 2) {
        for_int(i, sliders.num()) {
          float x = (i + .2f) / sliders.num();
          HB::draw_text(V(.12f, x), sliders[i].name);
          HB::draw_text(V(.17f, x), sform("%g", *sliders[i].val));
        }
      } else {
        HB::draw_text(V(.22f, .05f), "MODIFY PARAMS");
      }
    }
  }
  if (!show && g3d::output) {
    static float old_screen_thresh;
    if (sr_screen_thresh != old_screen_thresh) {
      old_screen_thresh = sr_screen_thresh;
      std::cout << "screen_thresh " << sr_screen_thresh << '\n' << std::flush;
    }
  }
}

void sr_update_morph_times() {
  const int refine_time = sr_morph_active ? sr_gtime : 0;
  int coarsen_time = sr_morph_active ? sr_gtime / 2 : 0;
  if (coarsen_time == 1) coarsen_time = 2;
  srmesh.set_refine_morph_time(refine_time);
  srmesh.set_coarsen_morph_time(coarsen_time);
  if (0) showf("sr_morph %s (%d)\n", (sr_morph_active ? "active" : "inactive"), sr_gtime);
}

bool sr_key_press(char ch) {
  switch (ch) {
    case 'f':
      sr_freeze = !sr_freeze;
      hw.redraw_now();
      break;
    case 'a':
      srmesh.fully_refine();
      sr_freeze = true;
      hw.redraw_now();
      break;
    case 'c':
      srmesh.fully_coarsen();
      sr_freeze = true;
      hw.redraw_now();
      break;
    case 'g':
      sr_morph_active = !sr_morph_active;
      sr_update_morph_times();
      hw.redraw_now();
      break;
    case 'G':
      if (sr_gtime == 256)
        sr_gtime = 2;
      else
        sr_gtime *= 2;
      sr_update_morph_times();
      hw.redraw_now();
      break;
    case 'T': {
      static bool striplines_old_edges;
      static bool striplines_old_shading;
      static bool striplines_old_textureactive;
      sr_striplines = !sr_striplines;
      if (sr_striplines) {
        striplines_old_edges = std::exchange(g_xobs.edges[1], true);
        striplines_old_shading = std::exchange(g_xobs.shading[1], false);
        striplines_old_textureactive = std::exchange(texture_active, false);
      } else {
        g_xobs.edges[1] = striplines_old_edges;
        g_xobs.shading[1] = striplines_old_shading;
        texture_active = striplines_old_textureactive;
      }
      hw.redraw_now();
      break;
    }
    case 'R':
      if (!sr_regulatenf) {
        sr_regulatenf = float(srmesh.num_active_faces());
      } else {
        sr_regulatenf = 0.f;
      }
      hw.redraw_now();
      break;
    case 'r': {
      Frame sr_tview;
      if (0)
        sr_tview = Frame(Vector(0.43588989f, 0.f, -0.9f), Vector(0.f, 1.f, 0.f), Vector(0.9f, 0.f, 0.43588989f),
                         Point(-0.65f, 0.f, 2.48f));
      const float vv = 0.25f;
      if (1)
        sr_tview = Frame(Vector(vv, 0.f, -sqrt(1.f - square(vv))), Vector(0.f, 1.f, 0.f),
                         Vector(sqrt(1.f - square(vv)), 0.f, vv), Point(-0.25f, 0.f, 2.8f));
      if (getenv_bool("G3D_RADAR_LOWER_SKEWED_RIGHT"))
        sr_tview = Frame(Vector(0.249389f, 0.0699849f, -0.965879f), Vector(-0.0175022f, 0.997555f, 0.0677609f),
                         Vector(0.968246f, 6.13302e-06f, 0.25f), Point(-0.0890237f, 0.021173f, 1.53995f));
      // float diam = srmesh._bbox.max_side();
      // Value diam == 0.823263 for teapot20.b.pm (for SIGGRAPH 97 images).
      // sr_tview = Frame::scaling(thrice(1.f / diam)) * sr_tview;  // Doesn't work.

      static Frame radar_old_tview;
      static bool radar_old_edges;
      static bool radar_old_textureactive;
      static bool radar_old_outside_frustum;

      sr_radar = !sr_radar;
      if (sr_radar) {
        radar_old_tview = std::exchange(g3d::tview, sr_tview);
        radar_old_edges = std::exchange(g_xobs.edges[1], true);
        sr_radar_old_hither = hither;
        radar_old_textureactive = std::exchange(texture_active, false);
        radar_old_outside_frustum = std::exchange(outside_frustum, false);
        // hither = sr_hither_radar;
        if (g_xobs.min_segn() == 0 && g_xobs.defined(0)) g_xobs.vis[0] = true;
      } else {
        g3d::tview = radar_old_tview;
        g_xobs.edges[1] = radar_old_edges;
        hither = sr_radar_old_hither;
        texture_active = radar_old_textureactive;
        outside_frustum = radar_old_outside_frustum;
        if (g_xobs.min_segn() == 0 && g_xobs.defined(0)) g_xobs.vis[0] = false;
      }
      hw.redraw_now();
      break;
    }
    case 'O':
      // Traverse all data structures to force into memory.
      srmesh.ok();
      break;
    case 'K':  // Was 13 <enter>.
      if (!sr_freeze) {
        assertx(sr_key_press('c'));
      } else {
        assertx(sr_key_press('f'));
      }
      return true;
    default: return false;
  }
  return true;
}

#endif  // defined(DEF_SR)

// *** SC mode

#if defined(DEF_SC)

class Cylinder {
 public:
  explicit Cylinder(int depth);
  void draw();
  void draw(const Point& p1, const Point& p2, float r);

 private:
  Array<Point> _v;   // Verts.
  Array<Vector> _n;  // Normals.
  // Endcaps.
  Point bc;  // Bottom center.
  Point tc;  // Top center.
  Vector tn;
  Vector bn;
};

// Variables.
struct NormalRecord {
  int fid;
  Vector fct_nor;
  Vec3<Vector> corner_nor;
};

// (Not Array<Array<T>> because std::nullopt distinguishes "non-computed" from "empty array".)
Array<std::optional<Array<NormalRecord>>> psc_unify_normal_list;
Array<std::optional<Array<NormalRecord>>> psc_split_normal_list;
Array<std::optional<Array<AreaData>>> psc_unify_area_list;
Array<SplitRecord> psc_lod_list;  // HH: last entry is null!
int psc_lod_num = 0;
float psc_lod_level = getenv_float("PSC_LOD_LEVEL", 0.f);
SimplicialComplex Kmesh;
Array<Vector> fct_pnor;
Array<Vector> corner_pnor;
Array<Pixel> s_color;
Array<int> s_norgroup;
Set<Simplex> psc_principal_edges;
Set<Simplex> psc_principal_verts;

int psc_orphan_nedges = 0;
int psc_orphan_nverts = 0;
Cylinder cyl{2};

// Geomorph.
float sc_gm_lod_level = 0.f;

void psc_update_lod();

// Determine vertex normal by averaging normals of adjacent faces belonging to the same normal group.
void vertSmoothNormal(Simplex vs, Simplex corner_fct, Vector& avg_norm) {
  const int ngroup = s_norgroup[corner_fct->getVAttribute()];
  Vec3<Simplex> verts = corner_fct->vertices();
  const int i_vs = index(verts, vs);
  avg_norm = fct_pnor[corner_fct->getId()];
  // Go around in one direction averaging normals of adjacent facets with same normal group.
  // The orientation is given by the ordering of va and vb.
  Simplex va = verts[i_vs];
  Simplex vb = verts[mod3(i_vs + 1)];
  Simplex e = va->edgeTo(vb);
  assertx(e);
  Simplex fct = corner_fct;
  bool done = false;
  while (e->isManifold()) {
    // Find other facet around e.
    for (Simplex f : e->getParents()) {
      if (f != fct) {
        fct = f;
        break;
      }
    }
    // If the new fct is the corner_fct made a full circle, there is nothing left to do.
    if (fct == corner_fct) {
      done = true;
      break;
    }
    // If the new facet does not have the same smoothing group.
    if (s_norgroup[fct->getVAttribute()] != ngroup) break;
    const Vec3<Simplex> verts2 = fct->vertices();
    const int i_va = index(verts2, va);
    if (verts2[mod3(i_va + 1)] == vb) {
      // va is still before vb, which is inconsistent with previous fct, so flip the normal.
      avg_norm -= fct_pnor[fct->getId()];
      vb = verts2[mod3(i_va + 2)];
    } else {
      // va is after vb, which is consistent with the previous fct.
      avg_norm += fct_pnor[fct->getId()];
      vb = verts2[mod3(i_va + 1)];
    }
    e = va->edgeTo(vb);
    assertx(e);
  }
  if (!done) {
    // Go around in other direction averaging normals of adjacent facets with same normal group.
    // The orientation is given by the ordering of va and vb.
    va = verts[mod3(i_vs + 2)];
    vb = verts[i_vs];
    e = va->edgeTo(vb);
    assertx(e);
    fct = corner_fct;
    while (e->isManifold()) {
      // Find other facet around e.
      for (Simplex f : e->getParents()) {
        if (f != fct) {
          fct = f;
          break;
        }
      }
      // Cannot make a full circle this way.
      assertx(fct != corner_fct);
      // If the new facet does not have the same smoothing group.
      if (s_norgroup[fct->getVAttribute()] != ngroup) break;
      // Vec3<Simplex> verts;
      verts = fct->vertices();
      const int i_va = index(verts, va);
      if (verts[mod3(i_va + 1)] == vb) {
        // va still before vb, which is inconsistent with previous fct, so flip the normal.
        avg_norm -= fct_pnor[fct->getId()];
        va = verts[mod3(i_va + 2)];
      } else {
        // va after vb, which is consistent with the previous fct.
        avg_norm += fct_pnor[fct->getId()];
        va = verts[mod3(i_va + 1)];
      }
      e = va->edgeTo(vb);
      assertx(e);
    }
  }
  avg_norm.normalize();
}

void read_sc(const string& filename) {
  HH_TIMER("__read_sc");
  RFile fin(filename);
  Kmesh.read(fin());
  fct_pnor.init(Kmesh.getMaxId(2));
  // We have 3 verts per face; we will use face and vert id for indexing.
  corner_pnor.init(Kmesh.getMaxId(2) * 3);
  s_color.init(Kmesh.materialNum());
  s_norgroup.init(Kmesh.materialNum());
  string str;
  for_int(attrid, Kmesh.materialNum()) {
    const char* s = Kmesh.getMaterial(attrid);
    A3dColor co;
    s_color[attrid] = parse_key_vec(s, "rgb", co) ? pack_color(co) : mesh_color.d;
    s_norgroup[attrid] = to_int(assertx(GMesh::string_key(str, s, "norgroup")));
  }
  for (Simplex s2 : Kmesh.simplices_dim(2)) {
    const Vec3<Simplex> v = s2->vertices();
    fct_pnor[s2->getId()] = ok_normalized(cross(v[0]->getPosition(), v[1]->getPosition(), v[2]->getPosition()));
  }
  for (Simplex s2 : Kmesh.simplices_dim(2)) {
    const Vec3<Simplex> verts = s2->vertices();
    for_int(i, 3) vertSmoothNormal(verts[i], s2, corner_pnor[3 * s2->getId() + i]);
  }
  // Initialize principal verts and edges set.
  for (Simplex v : Kmesh.simplices_dim(0))
    if (v->isPrincipal()) psc_principal_verts.enter(v);
  for (Simplex e : Kmesh.simplices_dim(1))
    if (e->isPrincipal()) psc_principal_edges.enter(e);
  toggle_attribute(g_xobs.cullface);
  // No bbox information yet.
  // g3d::UpdateOb1Bbox(...);
  if (g3d::g_filename == "") g3d::g_filename = filename;
  g_twosided = true;
}

void read_psc(const string& filename) {
  HH_TIMER("__read_psc");
  RFile fin(filename);
  // Read in base point.
  Kmesh.read(fin());
  assertx(Kmesh.num(0) == 1 && Kmesh.num(1) == 0 && Kmesh.num(2) == 0);
  // Initialize principal verts and edges set.
  for (Simplex v : Kmesh.simplices_dim(0)) psc_principal_verts.enter(v);
  s_color.init(Kmesh.materialNum());
  s_norgroup.init(Kmesh.materialNum());
  string str;
  for_int(attrid, Kmesh.materialNum()) {
    const char* s = Kmesh.getMaterial(attrid);
    A3dColor co;
    s_color[attrid] = parse_key_vec(s, "rgb", co) ? pack_color(co) : mesh_color.d;
    s_norgroup[attrid] = to_int(assertx(GMesh::string_key(str, s, "norgroup")));
  }
  int last = psc_lod_list.add(1);
  psc_unify_normal_list.push(std::nullopt);
  psc_split_normal_list.push(std::nullopt);
  psc_unify_area_list.push(std::nullopt);
  while (!psc_lod_list[last].read(fin())) {
    last = psc_lod_list.add(1);
    psc_unify_normal_list.push(std::nullopt);
    psc_split_normal_list.push(std::nullopt);
    psc_unify_area_list.push(std::nullopt);
  }
  // Initialize area of the base vertex.
  Array<AreaData>& aar = psc_unify_area_list[0].emplace();
  AreaData ar;
  ar.dim = 0;
  ar.id = 1;
  ar.area = Kmesh.getSimplex(0, 1)->getArea();
  aar.push(ar);
  if (hpix) {
    for_int(times, 10) {
      {
        HH_ATIMER("vsplit");
        for_int(i, psc_lod_list.num() - 1) {
          SplitRecord& vsplit = psc_lod_list[i];
          vsplit.applySplit(Kmesh);
        }
      }
      {
        HH_ATIMER("vunify");
        for (int i = psc_lod_list.num() - 2; i >= 0; --i) {
          const SplitRecord& vsplit = psc_lod_list[i];
          vsplit.applyUnify(Kmesh);
        }
      }
    }
    return;
  }
  {
    // Let the bounding box, centroid, and radius of object 1 be those of the vertices at full detail, whose
    // positions are obtained by replaying the vertex splits on the positions alone (from the base complex).
    Map<int, Point> positions;  // Vertex id -> position.
    for (Simplex v : Kmesh.simplices_dim(0)) positions.enter(v->getId(), v->getPosition());
    for_int(i, psc_lod_list.num() - 1) {
      const SplitRecord& vsplit = psc_lod_list[i];
      const Point ps = positions.get(vsplit.getVs());
      const Vector dp = Vec3<float>(vsplit.getDeltap());
      positions.enter(vsplit.getVt(), ps + dp);
      if (vsplit.vsp() == 0) positions.replace(vsplit.getVs(), ps - dp);  // Vs was at the midpoint.
    }
    Array<Point> points;
    for (const Point& p : positions.values()) points.push(p);
    g3d::UpdateOb1Points(points);
  }
  toggle_attribute(g_xobs.cullface);
  if (psc_lod_level != 0.f) psc_update_lod();
  slidermode = true;
  if (g3d::g_filename == "") g3d::g_filename = filename;
  g_twosided = true;
}

void psc_update_lod() {
  const int new_lod_num = int((psc_lod_list.num() - 1) * psc_lod_level * .999999f);
  // SHOW(psc_lod_level, new_lod_num, psc_lod_num);
  // Go down in complexity.
  if (new_lod_num < psc_lod_num) {
    Simplex vs, vt;
    for (int i = psc_lod_num - 1; i >= new_lod_num; --i) {
      const SplitRecord& vsplit = psc_lod_list[i];
      vs = assertx(Kmesh.getSimplex(0, vsplit.getVs()));
      vt = assertx(Kmesh.getSimplex(0, vsplit.getVt()));
      // Remove former principal simplices.
      if (vs->isPrincipal()) {
        psc_principal_verts.remove(vs);
      } else {
        for (Simplex e : vs->getParents())
          if (e->isPrincipal()) psc_principal_edges.remove(e);
      }
      if (vt->isPrincipal()) {
        psc_principal_verts.remove(vt);
      } else {
        for (Simplex e : vt->getParents())
          if (e->isPrincipal()) psc_principal_edges.remove(e);
      }
      // Do unify.
      vsplit.applyUnify(Kmesh);
      // Add new principal simplices.
      if (vs->isPrincipal()) {
        psc_principal_verts.enter(vs);
      } else {
        for (Simplex e : vs->getParents())
          if (e->isPrincipal()) psc_principal_edges.enter(e);
      }
      if (psc_unify_normal_list[i]) {
        // If normals are cached, use them.
        for (NormalRecord& nr : *psc_unify_normal_list[i]) {
          fct_pnor.access(nr.fid);
          fct_pnor[nr.fid] = nr.fct_nor;
          corner_pnor.access(3 * nr.fid + 2);
          corner_pnor[3 * nr.fid] = nr.corner_nor[0];
          corner_pnor[3 * nr.fid + 1] = nr.corner_nor[1];
          corner_pnor[3 * nr.fid + 2] = nr.corner_nor[2];
        }
      } else {
        // Otherwise, compute and cache.
        int cnt = 0;
        for (Simplex f : vs->faces_of_vertex()) {
          dummy_use(f);
          cnt++;
        }
        Array<NormalRecord>& anr = psc_unify_normal_list[i].emplace();
        anr.reserve(cnt);
        Vec3<Simplex> verts;
        NormalRecord nr;
        // Calculate facet normals.
        for (Simplex s2 : vs->faces_of_vertex()) {
          assertx(s2->getDim() == 2);
          nr.fid = s2->getId();
          verts = s2->vertices();
          nr.fct_nor = ok_normalized(cross(verts[0]->getPosition(), verts[1]->getPosition(), verts[2]->getPosition()));
          fct_pnor.access(nr.fid);
          fct_pnor[nr.fid] = nr.fct_nor;
          anr.push(nr);
        }
        // Note: to be completely correct, we should also recalculate corners just outside starbar of vs, but
        // we do not bother.
        // Revisit facets in same order and calculate corner normals.
        int ii = 0;
        for (Simplex s2 : vs->faces_of_vertex()) {
          const Vec3<Simplex> verts2 = s2->vertices();
          corner_pnor.access(3 * anr[ii].fid + 2);
          for_int(v, 3) {
            vertSmoothNormal(verts2[v], s2, anr[ii].corner_nor[v]);
            corner_pnor[3 * anr[ii].fid + v] = anr[ii].corner_nor[v];
          }
          ii++;
        }
      }
      assertx(psc_unify_area_list[i]);
      for (const AreaData& ar : *psc_unify_area_list[i]) {
        Simplex s = Kmesh.getSimplex(ar.dim, ar.id);
        assertx(Kmesh.valid(s) && s->isPrincipal());
        s->setArea(ar.area);
      }
    }
  }
  // Go up in complexity.
  if (new_lod_num > psc_lod_num) {
    Simplex vs, vt;
    for (int i = psc_lod_num; i < new_lod_num; i++) {
      SplitRecord& vsplit = psc_lod_list[i];
      vs = assertx(Kmesh.getSimplex(0, vsplit.getVs()));
      // Remove former principal simplices.
      if (vs->isPrincipal()) {
        psc_principal_verts.remove(vs);
      } else {
        for (Simplex e : vs->getParents()) psc_principal_edges.remove(e);
      }
      // Do split.
      vsplit.applySplit(Kmesh);
      // Add new principal simplices.
      vt = assertx(Kmesh.getSimplex(0, vsplit.getVt()));
      if (vs->isPrincipal()) {
        psc_principal_verts.enter(vs);
      } else {
        for (Simplex e : vs->getParents())
          if (e->isPrincipal()) psc_principal_edges.enter(e);
      }
      if (vt->isPrincipal()) {
        psc_principal_verts.enter(vt);
      } else {
        Simplex vsvt = vs->edgeTo(vt);
        for (Simplex e : vt->getParents()) {
          if (e == vsvt || !e->isPrincipal()) continue;
          psc_principal_edges.enter(e);
        }
      }
      if (psc_split_normal_list[i]) {
        // If normals are cached, use them.
        for (const NormalRecord& nr : *psc_split_normal_list[i]) {
          fct_pnor.access(nr.fid);
          fct_pnor[nr.fid] = nr.fct_nor;
          corner_pnor.access(3 * nr.fid + 2);
          corner_pnor[3 * nr.fid] = nr.corner_nor[0];
          corner_pnor[3 * nr.fid + 1] = nr.corner_nor[1];
          corner_pnor[3 * nr.fid + 2] = nr.corner_nor[2];
        }
      } else {
        int cnt = 0;
        for (Simplex f : vs->faces_of_vertex()) {
          dummy_use(f);
          cnt++;
        }
        for (Simplex f : vt->faces_of_vertex()) {
          dummy_use(f);
          cnt++;
        }
        Array<NormalRecord>& anr = psc_split_normal_list[i].emplace();
        anr.reserve(cnt);
        NormalRecord nr;
        Vec3<Simplex> verts;
        // Calculate facet normals.
        for (Simplex s2 : vs->faces_of_vertex()) {
          assertx(s2->getDim() == 2);
          verts = s2->vertices();
          nr.fid = s2->getId();
          nr.fct_nor = ok_normalized(cross(verts[0]->getPosition(), verts[1]->getPosition(), verts[2]->getPosition()));
          fct_pnor.access(nr.fid);
          fct_pnor[nr.fid] = nr.fct_nor;
          anr.push(nr);
        }
        for (Simplex s2 : vt->faces_of_vertex()) {
          assertx(s2->getDim() == 2);
          verts = s2->vertices();
          nr.fid = s2->getId();
          nr.fct_nor = ok_normalized(cross(verts[0]->getPosition(), verts[1]->getPosition(), verts[2]->getPosition()));
          fct_pnor.access(nr.fid);
          fct_pnor[nr.fid] = nr.fct_nor;
          anr.push(nr);
        }
        // Revisit facets in same order and calculate corner normals.
        int ii = 0;
        for (Simplex s2 : vs->faces_of_vertex()) {
          const Vec3<Simplex> verts2 = s2->vertices();
          corner_pnor.access(3 * anr[ii].fid + 2);
          for_int(v, 3) {
            vertSmoothNormal(verts2[v], s2, anr[ii].corner_nor[v]);
            corner_pnor[3 * anr[ii].fid + v] = anr[ii].corner_nor[v];
          }
          ii++;
        }
        for (Simplex s2 : vt->faces_of_vertex()) {
          const Vec3<Simplex> verts2 = s2->vertices();
          corner_pnor.access(3 * anr[ii].fid + 2);
          for_int(v, 3) {
            vertSmoothNormal(verts2[v], s2, anr[ii].corner_nor[v]);
            corner_pnor[3 * anr[ii].fid + v] = anr[ii].corner_nor[v];
          }
          ii++;
        }
      }
      if (!psc_unify_area_list[i + 1]) {
        Array<AreaData>& aar = psc_unify_area_list[i + 1].emplace();
        CArrayView<AreaData> tmp = vsplit.getAreas();
        aar.reserve(tmp.num());
        AreaData ar;
        for_int(ii, tmp.num()) {
          Simplex s = Kmesh.getSimplex(tmp[ii].dim, tmp[ii].id);
          assertx(s && s->isPrincipal());
          ar.dim = tmp[ii].dim;
          ar.id = tmp[ii].id;
          ar.area = tmp[ii].area;
          aar.push(ar);
        }
      }
    }
  }
  psc_lod_num = new_lod_num;
  invalidate_dls();
  if (g3d::output) {
    const float val = lod_use_nvertices ? psc_lod_num + 1 : psc_lod_level;
    std::cout << "lod " << val << '\n' << std::flush;
  }
}

void psc_wrap_draw(bool show) {
  if (!slidermode) return;
  if (!show) {
    if (button_active && yx_pointer_old[1] < k_one_slider_left_thresh) {
      const float oldval = psc_lod_level;
      psc_lod_level = drag_lod_slider(psc_lod_level, float(psc_lod_list.num()));
      if (psc_lod_level != oldval) psc_update_lod();
      hw.redraw_later();
    }
  } else {
    const int nfaces = Kmesh.num(2);
    int lmargin = !bigfont() ? 7 : 3;
    if (win_dims[1] < 400 && !bigfont()) lmargin -= 3;
    static const bool psc2win = getenv_bool("G3D_PSC2WIN");
    static const bool psc2win1 = getenv_bool("G3D_PSC2WIN1");
    psc_orphan_nedges = psc_principal_edges.num();
    psc_orphan_nverts = psc_principal_verts.num();
    if (psc2win) {
      HB::draw_row_col_text(V(1, lmargin - 1), "#2s");
      HB::draw_row_col_text(V(1, lmargin + 3), std::to_string(nfaces));
      HB::draw_row_col_text(V(2, lmargin - 1), "#1s");
      HB::draw_row_col_text(V(2, lmargin + 3), std::to_string(psc_orphan_nedges));
      HB::draw_row_col_text(V(3, lmargin - 1), "#0s");
      HB::draw_row_col_text(V(3, lmargin + 3), std::to_string(psc_orphan_nverts));
    } else if (psc2win1) {
      HB::draw_row_col_text(V(1, lmargin), "#2s");
      HB::draw_row_col_text(V(1, lmargin + 4), std::to_string(nfaces));
      HB::draw_row_col_text(V(2, lmargin), "#1s");
      HB::draw_row_col_text(V(2, lmargin + 4), std::to_string(psc_orphan_nedges));
      HB::draw_row_col_text(V(3, lmargin), "#0s");
      HB::draw_row_col_text(V(3, lmargin + 4), std::to_string(psc_orphan_nverts));
    } else {
      HB::draw_row_col_text(V(1, lmargin), "LOD");
      HB::draw_row_col_text(V(1, lmargin + 4), std::to_string(psc_lod_num));
      HB::draw_row_col_text(V(3, lmargin), "#2s");
      HB::draw_row_col_text(V(3, lmargin + 4), std::to_string(nfaces));
      HB::draw_row_col_text(V(4, lmargin), "#1s");
      HB::draw_row_col_text(V(4, lmargin + 4), std::to_string(psc_orphan_nedges));
      HB::draw_row_col_text(V(5, lmargin), "#0s");
      HB::draw_row_col_text(V(5, lmargin + 4), std::to_string(psc_orphan_nverts));
    }
    draw_lod_slider(psc_lod_level, 1, psc_lod_list.num());
  }
}

void psc_set_lod(float lod) {
  if (lod_use_nvertices) {
    const int nv = int(lod);
    if (!assertw(psc_lod_list.num() > 1)) return;
    psc_lod_level = (float(nv) - 1) / (psc_lod_list.num() - 1);
  } else {
    psc_lod_level = lod;
  }
  if (!assertw(psc_lod_level >= 0.f)) psc_lod_level = 0.f;
  if (!assertw(psc_lod_level <= 1.f)) psc_lod_level = 1.f;
  psc_update_lod();
  hw.redraw_later();
}

// Determine projected area of a point x.
inline float projected_area(float area, const Point& x) {
  const float t1 = .5f * min(win_dims);
  // Find projected area.
  return area * t1 / (view_zoom * dist(x, tcam.p()));
}

void draw_point(const Point& vp, float area) {
  const float sphererad = sqrt(area / (TAU * 2));
  const float prad = projected_area(sphererad, vp);
  int complexity;
  if (prad < 10) {
    complexity = 3;
  } else if (prad < 40) {
    complexity = 8;
  } else {
    complexity = 20;
  }
  render_sphere(vp, sphererad, complexity, complexity);
}

void draw_sc() {
  if (defining_dl) Warning("Display lists should be off ('DC') if zooming in/out");
  glShadeModel(GL_SMOOTH);
  initialize_lit();
  update_mat_color(lmesh_color);
  if (!ledges || lshading) {
    // Options lsmooth, lquickmode not handled.
    assertw(lsmooth);
    glBegin(GL_TRIANGLES);
    int i = 0;
    for (Simplex s2 : Kmesh.simplices_dim(2)) {
      if ((++i & 0x7F) == 0 && i) {
        glEnd();
        glBegin(GL_TRIANGLES);
      }
      maybe_update_mat_diffuse(s_color[s2->getVAttribute()]);
      Simplex v0, v1, v2;
      const Vec3<Simplex> verts = s2->vertices();
      v0 = verts[0];
      v1 = verts[1];
      v2 = verts[2];
      const Point& p0 = v0->getPosition();
      const Point& p1 = v1->getPosition();
      const Point& p2 = v2->getPosition();
      const Vector& n0 = corner_pnor[3 * s2->getId()];
      const Vector& n1 = corner_pnor[3 * s2->getId() + 1];
      const Vector& n2 = corner_pnor[3 * s2->getId() + 2];
      glNormal3fv(n0.data());
      glVertex3fv(p0.data());
      glNormal3fv(n1.data());
      glVertex3fv(p1.data());
      glNormal3fv(n2.data());
      glVertex3fv(p2.data());
    }
    glEnd();
    // Draw all 1-simplices with no parents.
    psc_orphan_nedges = 0;
    for (Simplex s1 : psc_principal_edges) {
      assertx(s1->isPrincipal());
      psc_orphan_nedges++;
      const Point& vj = s1->getChild(0)->getPosition();
      const Point& vk = s1->getChild(1)->getPosition();
      const float area = s1->getArea();
      assertx(area >= 0.f);
      // Radius of a cylinder from vj to vk with same area.
      float rad;
      const float height = dist(vj, vk);
      rad = area / (TAU * height);
      // Cylinder center.
      const Point& center = interp(vj, vk);
      if (height < 2.f * rad) {
        // Draw as point.
        maybe_update_mat_diffuse(s_color[s1->getVAttribute()]);
        draw_point(center, area);
        continue;
      }
      // Find projected area.
      const float prad = projected_area(rad, center);
      // Skip lines of disregardable thickness.
      if (prad < 0.2f) continue;
      const int thickness = int(prad);
      if (thickness < 5) {
        // Draw a line.
        initialize_unlit();
        update_cur_color(s_color[s1->getVAttribute()]);
        set_thickness(thickness);
        glBegin(GL_LINES);
        glVertex3fv(vj.data());
        glVertex3fv(vk.data());
        glEnd();
        initialize_lit();
        update_mat_color(lmesh_color);
      } else {
        // Draw as cylinder.
        maybe_update_mat_diffuse(s_color[s1->getVAttribute()]);
        cyl.draw(vj, vk, rad);
      }
    }
    // Draw all 0-simplices with no parents.
    psc_orphan_nverts = 0;
    for (Simplex s0 : psc_principal_verts) {
      assertx(s0->isPrincipal());
      psc_orphan_nverts++;
      maybe_update_mat_diffuse(s_color[s0->getVAttribute()]);
      const float area = s0->getArea();
      assertx(area >= 0.f);
      draw_point(s0->getPosition(), area);
    }
  }
  if (ledges) {
    // Options cullbackedges, lquickmode not handled.
    glShadeModel(GL_FLAT);
    initialize_unlit();
    set_thickness(thicknormal);
    glBegin(GL_LINES);
    for (Simplex s : Kmesh.simplices_dim(1)) {
      update_cur_color(s->hasColor() ? s_color[s->getVAttribute()] : edge_color());
      Point p0 = s->getChild(0)->getPosition();
      Point p1 = s->getChild(1)->getPosition();
      glVertex3fv(p0.data());
      glVertex3fv(p1.data());
    }
    glEnd();
    set_thickness(thicka3d);
  }
}

// ScGeomorph stuff.
bool grab_sc_gm(std::istream& is, std::stringstream& grab_stream) {
  for (string line; my_getline(is, line);) {
    if (line.starts_with("[SC Geomorph]")) return true;
    grab_stream << line << "\n";
  }
  return false;
}

void read_sc_gm(const string& filename) {
  HH_TIMER("__read_sc_gm");
  RFile fin(filename);
  // Swallow stuff before first delim.
  {
    std::stringstream dummy;
    grab_sc_gm(fin(), dummy);
  }
  // Read in geomorphs.
  {
    bool ok = true;
    while (ok) {
      std::stringstream iss;
      if (!grab_sc_gm(fin(), iss)) ok = false;
      sc_gm_num++;
      Gmorphs[sc_gm_num].read(iss);
    }
  }
  sc_gm_num++;
  assertx(sc_gm_num > 0);
  const SimplicialComplex& Kmesh2 = Gmorphs[sc_gm_num - 1].getK();
  // 3 verts per each face
  // we will use face and vert id for indexing.
  corner_pnor.init(Kmesh2.getMaxId(2) * 3);
  s_color.init(Kmesh2.materialNum());
  s_norgroup.init(Kmesh2.materialNum());
  for_int(attrid, Kmesh2.materialNum()) {
    const char* s = Kmesh2.getMaterial(attrid);
    A3dColor co;
    s_color[attrid] = parse_key_vec(s, "rgb", co) ? pack_color(co) : mesh_color.d;
  }
  Gmorphs[sc_gm_morph].update(sc_gm_lod_level, corner_pnor);
  toggle_attribute(g_xobs.cullface);
  slidermode = true;
  // No bbox information yet.
  // g3d::UpdateOb1Bbox(...);
  if (g3d::g_filename == "") g3d::g_filename = filename;
  g_twosided = true;
}

void sc_gm_update_lod() {
  const float step = 1.f / sc_gm_num;
  sc_gm_morph = int((sc_gm_lod_level / step) - 1e-6);
  const float bot = sc_gm_morph * step;
  const float top = (sc_gm_morph + 1) * step;
  const float alpha = (sc_gm_lod_level - bot) / (top - bot);
  Gmorphs[sc_gm_morph].update(alpha, corner_pnor);
}

void sc_gm_wrap_draw(bool show) {
  if (!slidermode) return;
  if (!show) {
    if (button_active && yx_pointer_old[1] < k_one_slider_left_thresh) {
      const float oldval = sc_gm_lod_level;
      const Vec2<float> yxf = HB::get_pointer().value();
      switch (button_active) {
        case 1: {
          sc_gm_lod_level = 1.1f - yxf[0] * 1.2f;
          break;
        }
        case 2: {
          const float a = (yxf[0] - 0.5f) * -3.f;
          const float a2 = pow(abs(a), 4.f) * sign(a) * g3d::fchange * 1.f;
          sc_gm_lod_level += a2;
          break;
        }
        case 3: break;
        default: assertnever("");
      }
      sc_gm_lod_level = clamp(sc_gm_lod_level, 0.f, 1.f);
      if (sc_gm_lod_level != oldval) sc_gm_update_lod();
      hw.redraw_later();
    }
  } else {
    const int nfaces = Gmorphs[sc_gm_morph].getK().num(2);
    int lmargin = !bigfont() ? 7 : 3;
    if (win_dims[1] < 400 && !bigfont()) lmargin -= 3;
    HB::draw_row_col_text(V(1, lmargin), "GM#");
    HB::draw_row_col_text(V(1, lmargin + 4), std::to_string(sc_gm_morph));
    HB::draw_row_col_text(V(3, lmargin), "#2s");
    HB::draw_row_col_text(V(3, lmargin + 4), std::to_string(nfaces));
    HB::draw_row_col_text(V(4, lmargin), "#1s");
    HB::draw_row_col_text(V(4, lmargin + 4), std::to_string(psc_orphan_nedges));
    HB::draw_row_col_text(V(5, lmargin), "#0s");
    HB::draw_row_col_text(V(5, lmargin + 4), std::to_string(psc_orphan_nverts));
    const float yline = .004f, xleft = .05f;
    {  // Current level.
      const float lod = clamp(sc_gm_lod_level, 0.f, 1.f);
      float x1 = xleft + .01f, x2 = xleft + .05f;
      const float y1 = (1.1f - lod) / 1.2f - .002f;
      const float y2 = y1 + yline;
      HB::draw_segment(V(y1, x1), V(y1, x2));
      HB::draw_segment(V(y2, x1), V(y2, x2));
      HB::draw_segment(V(y1, x1), V(y2, x1));
      HB::draw_segment(V(y1, x2), V(y2, x2));
    }
    {  // Slider.
      const float y1 = (1.1f - 0) / 1.2f + .004f, y2 = (1.1f - 1) / 1.2f - .004f, yd = .01f;
      float x1 = xleft + .02f, x2 = xleft + .04f, xm = xleft + .03f;
      HB::draw_segment(V(y1 + yd, x1), V(y1, xm));
      HB::draw_segment(V(y1 + yd, x2), V(y1, xm));
      HB::draw_segment(V(y1 + yd, x1), V(y1 + yd, x2));
      HB::draw_segment(V(y2 - yd, x1), V(y2, xm));
      HB::draw_segment(V(y2 - yd, x2), V(y2, xm));
      HB::draw_segment(V(y2 - yd, x1), V(y2 - yd, x2));
      HB::draw_segment(V(y1, xm), V(y2, xm));
    }
  }
}

void sc_gm_set_lod(float lod) {
  sc_gm_lod_level = lod;
  if (!assertw(sc_gm_lod_level >= 0.f)) sc_gm_lod_level = 0.f;
  if (!assertw(sc_gm_lod_level <= 1.f)) sc_gm_lod_level = 1.f;
  sc_gm_update_lod();
  hw.redraw_later();
}

void draw_sc_gm(const SimplicialComplex& kmesh) {
  if (defining_dl) Warning("Display lists should be off ('DC') if zooming in/out");
  glShadeModel(GL_SMOOTH);
  initialize_lit();
  update_mat_color(lmesh_color);
  if (!ledges || lshading) {
    // Options lsmooth, lquickmode not handled.
    assertw(lsmooth);
    glBegin(GL_TRIANGLES);
    int i = 0;
    for (Simplex s2 : kmesh.simplices_dim(2)) {
      if ((++i & 0x7F) == 0 && i) {
        glEnd();
        glBegin(GL_TRIANGLES);
      }
      maybe_update_mat_diffuse(s_color[s2->getVAttribute()]);
      Simplex v0, v1, v2;
      const Vec3<Simplex> verts = s2->vertices();
      v0 = verts[0];
      v1 = verts[1];
      v2 = verts[2];
      const Point& p0 = v0->getPosition();
      const Point& p1 = v1->getPosition();
      const Point& p2 = v2->getPosition();
      const Vector& n0 = corner_pnor[3 * s2->getId()];
      const Vector& n1 = corner_pnor[3 * s2->getId() + 1];
      const Vector& n2 = corner_pnor[3 * s2->getId() + 2];
      glNormal3fv(n0.data());
      glVertex3fv(p0.data());
      glNormal3fv(n1.data());
      glVertex3fv(p1.data());
      glNormal3fv(n2.data());
      glVertex3fv(p2.data());
    }
    glEnd();
    // Draw all 1-simplices with no parents.
    psc_orphan_nedges = 0;
    for (Simplex s1 : kmesh.simplices_dim(1)) {
      if (s1->getArea() < 1e-3f) continue;
      psc_orphan_nedges++;
      const Point& vj = s1->getChild(0)->getPosition();
      const Point& vk = s1->getChild(1)->getPosition();
      const float area = s1->getArea();
      assertx(area >= 0.f);
      // Radius of a cylinder from vj to vk with same area.
      float rad;
      const float height = dist(vj, vk);
      rad = area / (TAU * height);
      // Cylinder center.
      const Point& center = interp(vj, vk);
      if (height < 2.f * rad) {
        // Draw as point.
        maybe_update_mat_diffuse(s_color[s1->getVAttribute()]);
        draw_point(center, area);
        continue;
      }
      // Find projected area.
      const float prad = projected_area(rad, center);
      // Skip lines of disregardable thickness.
      if (prad < 0.2) continue;
      const int thickness = int(prad);
      if (thickness < 5) {
        // Draw a line.
        initialize_unlit();
        update_cur_color(s_color[s1->getVAttribute()]);
        set_thickness(thickness);
        glBegin(GL_LINES);
        glVertex3fv(vj.data());
        glVertex3fv(vk.data());
        glEnd();
        initialize_lit();
        update_mat_color(lmesh_color);
      } else {
        // Draw as cylinder.
        maybe_update_mat_diffuse(s_color[s1->getVAttribute()]);
        cyl.draw(vj, vk, rad);
      }
    }
    // Draw all 0-simplices with no parents.
    psc_orphan_nverts = 0;
    for (Simplex s0 : kmesh.simplices_dim(0)) {
      if (s0->getArea() < 1e-3f) continue;
      psc_orphan_nverts++;
      maybe_update_mat_diffuse(s_color[s0->getVAttribute()]);
      const float area = s0->getArea();
      assertx(area >= 0.f);
      if (area < 1e-3f) continue;
      draw_point(s0->getPosition(), area);
    }
  }
  if (ledges) {
    // Options cullbackedges, lquickmode not handled.
    glShadeModel(GL_FLAT);
    initialize_unlit();
    set_thickness(thicknormal);
    glBegin(GL_LINES);
    for (Simplex s : kmesh.simplices_dim(1)) {
      update_cur_color(s->hasColor() ? s_color[s->getVAttribute()] : edge_color());
      Point p0 = s->getChild(0)->getPosition();
      Point p1 = s->getChild(1)->getPosition();
      glVertex3fv(p0.data());
      glVertex3fv(p1.data());
    }
    glEnd();
    set_thickness(thicka3d);
  }
}

// *** Cylinder

Cylinder::Cylinder(int depth) {
  Vec<float, 64> verts;
  // Clip maximum depth.
  depth = clamp(depth, 1, 3);
  const int nv = 4 * (1 << (depth - 1));
  assertx(nv > 0);  // For clang-tidy.
  const int num = 2 * (nv + 1);
  _v.init(num);
  _n.init(num);
  const float dth = TAU / nv;
  float th = .5f * dth;
  int i;
  for (i = 0; i < nv; i++) {
    verts[2 * i] = std::cos(th);
    verts[2 * i + 1] = std::sin(th);
    th += dth;
  }
  int ii = 0;
  // Verts.
  for (i = 0; i <= nv; i++) {
    _v[ii][0] = _v[ii + 1][0] = verts[2 * (i % nv)];
    _v[ii][1] = _v[ii + 1][1] = verts[2 * (i % nv) + 1];
    _v[ii][2] = 1.f;
    _v[ii + 1][2] = 0.f;
    ii += 2;
  }
  assertx(ii == num);
  // Normals.
  for (i = 0; i < num; i += 2) {
    Vector an{};
    an += ok_normalized(cross(_v[i], _v[i + 1], _v[(i + 2) % num]));
    an += ok_normalized(cross(_v[(i + 2) % num], _v[(i + 3) % num], _v[(i + 4) % num]));
    an = ok_normalized(an);
    _n[(i + 2) % num] = an;
    _n[(i + 3) % num] = an;
  }
  // Endcaps.
  tc[0] = bc[0] = 0.f;
  tc[1] = bc[1] = 0.f;
  tc[2] = 1.f;
  bc[2] = 0.f;
  tn = ok_normalized(cross(tc, _v[0], _v[2]));
  bn = ok_normalized(cross(bc, _v[1], _v[3]));
}

void Cylinder::draw() {
  // Optimize: disable double-side lighting.
  glBegin(GL_QUAD_STRIP);
  for_int(i, _v.num()) {
    glNormal3fv(_n[i].data());
    glVertex3fv(_v[i].data());
  }
  glEnd();

  glBegin(GL_TRIANGLE_FAN);
  glNormal3fv(tn.data());
  glVertex3fv(tc.data());
  for (int i = 0; i < _v.num(); i += 2) glVertex3fv(_v[i].data());
  glEnd();

  glBegin(GL_TRIANGLE_FAN);
  glNormal3fv(bn.data());
  glVertex3fv(bc.data());
  for (int i = _v.num() - 1; i >= 0; i -= 2) glVertex3fv(_v[i].data());
  glEnd();
}

void Cylinder::draw(const Point& p1, const Point& p2, float r) {
  const float D = dist(p1, p2);
  const Vector u = (p2 - p1) / D;
  const float d = sqrt(u[0] * u[0] + u[1] * u[1]);
  // Matrix4 m;
  const SGrid<float, 4, 4> m = {
      {-u[1] / d, u[0] / d, 0.f, 0.f},
      {-(u[0] * u[2]) / d, -(u[1] * u[2]) / d, d, 0.f},
      {u[0], u[1], u[2], 0.f},
      {0.f, 0.f, 0.f, 1.f},
  };
  glPushMatrix();
  {
    glTranslatef(p1[0], p1[1], p1[2]);
    glMultMatrixf(m.grid_view().data());
    glScalef(r, r, D);
    draw();
  }
  glPopMatrix();
}

bool psc_key_press(char ch) {
  switch (ch) {
    case 'c':
      psc_lod_level = 0.f;
      psc_update_lod();
      hw.redraw_now();
      break;
    case 'a':
      psc_lod_level = 1.f;
      psc_update_lod();
      hw.redraw_now();
      break;
    default: return false;
  }
  return true;
}

#endif  // defined(DEF_SC)

// *** PLY mesh of an object

// Find each undirected edge of the faces once, also for boundary edges, non-manifold edges, and faces with
// inconsistent orientations.  The edges are ordered by their smaller vertex index and then by their larger one.
void PlyState::compute_edges() {
  const PlyMesh& ply = *_ply;
  const int nv = ply._points.num();
  const auto for_face_edges = [&](auto func) {
    for_int(i, ply.num_faces()) {
      const CArrayView<int> face = ply.face(i);
      const int n = face.num();
      for_int(j, n) {
        const int v0 = face[j], v1 = face[j + 1 < n ? j + 1 : 0];
        func(min(v0, v1), max(v0, v1));
      }
    }
  };
  // Bucket the face edges by their smaller vertex index (a counting sort), recording their larger one.
  Array<int> start(nv + 1, 0);
  for_face_edges([&](int vmin, int) { start[vmin + 1]++; });
  for_int(vi, nv) start[vi + 1] += start[vi];
  Array<int> others(start[nv]);
  {
    Array<int> next(start);
    for_face_edges([&](int vmin, int vmax) { others[next[vmin]++] = vmax; });
  }
  // Sort and deduplicate each bucket, and gather the unique edges.
  Array<int> count(nv);
  parallel_for({.cycles_per_elem = 100}, range(nv), [&](int vi) {
    int* const begin = others.data() + start[vi];
    int* const end = others.data() + start[vi + 1];
    std::sort(begin, end);
    count[vi] = int(std::unique(begin, end) - begin);
  });
  Array<int> edge_start(nv + 1, 0);
  for_int(vi, nv) edge_start[vi + 1] = edge_start[vi] + count[vi];
  _edges.init(edge_start[nv]);
  parallel_for({.cycles_per_elem = 70}, range(nv), [&](int vi) {  //
    for_int(k, count[vi]) _edges[edge_start[vi] + k] = V(vi, others[start[vi] + k]);
  });
}

// Find the edges with a single adjacent face (by the PLY vertices of that face).  The vertices are compared as mesh
// vertices (using _wedge_vertex), so that the seams between the wedges of a vertex are not boundaries.
void PlyState::compute_boundary_edges() {
  _boundary_edges_computed = true;
  const PlyMesh& ply = *_ply;
  const int nmv = ply.num_mesh_vertices();
  const auto mesh_vertex = [&](int vi) { return ply._wedge_vertex.num() ? ply._wedge_vertex[vi] : vi; };
  struct FaceEdge {
    int other;               // The larger of its two mesh vertices.
    Vec2<int> ply_vertices;  // Its vertices in the face.
  };
  const auto for_face_edges = [&](auto func) {
    for_int(i, ply.num_faces()) {
      const CArrayView<int> face = ply.face(i);
      const int n = face.num();
      for_int(j, n) {
        const int v0 = face[j], v1 = face[j + 1 < n ? j + 1 : 0];
        const int m0 = mesh_vertex(v0), m1 = mesh_vertex(v1);
        func(min(m0, m1), FaceEdge{max(m0, m1), V(v0, v1)});
      }
    }
  };
  // Bucket the face edges by their smaller mesh vertex (a counting sort), and sort each bucket by the larger one.
  Array<int> start(nmv + 1, 0);
  for_face_edges([&](int mmin, const FaceEdge&) { start[mmin + 1]++; });
  for_int(i, nmv) start[i + 1] += start[i];
  Array<FaceEdge> face_edges(start[nmv]);
  {
    Array<int> next(start);
    for_face_edges([&](int mmin, const FaceEdge& face_edge) { face_edges[next[mmin]++] = face_edge; });
  }
  parallel_for({.cycles_per_elem = 100}, range(nmv), [&](int i) {
    std::sort(face_edges.data() + start[i], face_edges.data() + start[i + 1],
              [](const FaceEdge& e1, const FaceEdge& e2) { return e1.other < e2.other; });
  });
  // An edge whose larger mesh vertex occurs once in its bucket has a single adjacent face.
  for_int(i, nmv) {
    for (int k = start[i]; k < start[i + 1];) {
      int k2 = k + 1;
      while (k2 < start[i + 1] && face_edges[k2].other == face_edges[k].other) k2++;
      if (k2 - k == 1) _boundary_edges.push(face_edges[k].ply_vertices);
      k = k2;
    }
  }
}

void PlyState::compute_uv_sharp_edges() {
  const auto mesh_edge = [&](const Vec2<int>& edge) {
    const int v0 = _ply->mesh_vertex(edge[0]), v1 = _ply->mesh_vertex(edge[1]);
    return V(min(v0, v1), max(v0, v1));
  };
  Set<Vec2<int>> sharp_mesh_edges;
  for (const Vec2<int>& edge : _sharp_edges) sharp_mesh_edges.add(mesh_edge(edge));
  for (const Vec2<int>& edge : _edges)
    if (sharp_mesh_edges.contains(mesh_edge(edge))) _uv_sharp_edges.push(edge);
}

PlyState::PlyState(unique_ptr<PlyMesh> ply) : _ply(std::move(ply)) {
  _all_triangles = true;
  for_int(i, _ply->num_faces()) _all_triangles &= _ply->face(i).num() == 3;
  // Without face colors, use those of the materials (e.g., from "Filtermesh -colormatid"), if any.
  if (_ply->_face_colors.empty()) {
    const auto material_color = [](const string& material) -> std::optional<Pixel> {
      if (Vec3<float> rgb; parse_key_vec(material.c_str(), "rgb", rgb)) return pack_color(rgb);
      return {};
    };
    const Array<std::optional<Pixel>> colors = transformed(_ply->_materials, material_color);
    if (ranges::any_of(colors, [](const auto& color) { return color.has_value(); }))
      _ply->_face_colors = Array<Pixel>::create(
          _ply->num_faces(), [&](int f) { return colors[_ply->face_matid(f)].value_or(mesh_color.d); });
  }
  for (const PlyMesh::Key& key : _ply->_edge_keys)
    if (key.name == "sharp" && key.dim == 0)
      for_int(i, _ply->_edge_vertices.num()) if (key.values[i]) _sharp_edges.push(_ply->_edge_vertices[i]);
}

PlyState::~PlyState() {
  if (gl_context_is_current()) {
    USE_GL_EXT(glDeleteBuffers, PFNGLDELETEBUFFERSPROC);
    if (_buffers[0]) glDeleteBuffers(3, _buffers.data());
    if (_flat_buffers[0]) glDeleteBuffers(2, _flat_buffers.data());
  }
}

bool PlyState::uses_buffers() const {
  const bool draws_faces = !ledges || lshading;
  if (uvtopos && !_ply->_corner_uvs.empty()) return false;  // See draw_edges_from_corner_uvs().
  // Corner uvs need a uv per corner, which an indexed vertex lacks.  Flat shading with vertex colors interpolates the
  // colors (GL_SMOOTH) and therefore needs the face normal at every corner.
  // Without shading, the faces are drawn as outlines, which must not show the triangulation of a polygon.
  // Face colors (used if there are no vertex colors) are drawn only in immediate mode.
  const bool faces_ok = !(ltexture && !_ply->_corner_uvs.empty()) && (lsmooth || _ply->_colors.empty()) &&
                        (lshading || _all_triangles) && (_ply->_face_colors.empty() || !_ply->_colors.empty());
  return _ply->num_faces() > 0 && (!draws_faces || faces_ok) && buffer_objects_supported();
}

// Create (or recreate) the buffer objects from the mesh, its normals if present, and its edges.  The vertices are
// renumbered in their order of first use by the triangles, and their attributes are interleaved, so that drawing reads
// the vertex buffer nearly sequentially.
void PlyState::create_buffers() {
  USE_GL_EXT(glGenBuffers, PFNGLGENBUFFERSPROC);
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
  const PlyMesh& ply = *_ply;
  if (!_buffers[0]) glGenBuffers(3, _buffers.data());
  // The triangles, each polygon becoming a fan (as GL_POLYGON draws a convex polygon).
  Array<int> indices;
  for_int(i, ply.num_faces()) {
    const CArrayView<int> face = ply.face(i);
    for (int j = 1; j + 1 < face.num(); j++) indices.push_array(V(face[0], face[j], face[j + 1]));
  }
  _num_triangle_indices = indices.num();
  // Renumber the vertices by first use (then any unused ones).
  const int nv = ply._points.num();
  _new_index.init(nv, -1);
  Array<int> old_index;
  old_index.reserve(nv);
  for (int& vi : indices) {
    if (_new_index[vi] < 0) _new_index[vi] = old_index.add(1), old_index.last() = vi;
    vi = _new_index[vi];
  }
  for_int(vi, nv) {
    if (_new_index[vi] < 0) _new_index[vi] = old_index.add(1), old_index.last() = vi;
  }
  // The interleaved vertex attributes: position, then any normal, color, and uv.
  _stride = int(sizeof(Point));
  const auto allocate = [&](bool present, int size, int& offset) {
    offset = present ? _stride : -1;
    if (present) _stride += size;
  };
  allocate(ply._normals.num() > 0, int(sizeof(Vector)), _offset_normals);
  allocate(ply._colors.num() > 0, int(sizeof(Pixel)), _offset_colors);
  allocate(ply._uvs.num() > 0, int(sizeof(Uv)), _offset_uvs);
  // The size in bytes may exceed the range of int, and thus that of Array.
  const int64_t num_bytes = int64_t{nv} * _stride;
  const auto vertices = std::make_unique_for_overwrite<uint8_t[]>(num_bytes);
  for_int(i, nv) {
    const int vi = old_index[i];
    uint8_t* const p = vertices.get() + int64_t{i} * _stride;
    std::memcpy(p, ply._points[vi].data(), sizeof(Point));
    if (_offset_normals >= 0) std::memcpy(p + _offset_normals, ply._normals[vi].data(), sizeof(Vector));
    if (_offset_colors >= 0) std::memcpy(p + _offset_colors, ply._colors[vi].data(), sizeof(Pixel));
    if (_offset_uvs >= 0) std::memcpy(p + _offset_uvs, ply._uvs[vi].data(), sizeof(Uv));
  }
  glBindBuffer(GL_ARRAY_BUFFER, _buffers[0]);
  glBufferData(GL_ARRAY_BUFFER, num_bytes, vertices.get(), GL_STATIC_DRAW);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, _buffers[1]);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.num() * int64_t{sizeof(int)}, indices.data(), GL_STATIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
  _edge_buffer_filled = false;  // Filled when the edges are first drawn.
  assertw(!gl_report_errors());
}

// Create the buffer objects for flat shading (without vertex colors), using fill_flat_vertex_buffer().
void PlyState::create_flat_buffers() {
  USE_GL_EXT(glGenBuffers, PFNGLGENBUFFERSPROC);
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
  const PlyMesh& ply = *_ply;
  const CArrayView<Point> ply_vpos = ply._points;
  glGenBuffers(2, _flat_buffers.data());
  Array<Vec3<int>> triangles;
  Array<Vector> triangle_normals;
  for_int(i, ply.num_faces()) {
    const CArrayView<int> face = ply.face(i);
    // The same face normal as in draw_faces_immediate().
    const Vector normal = ok_normalized(cross(ply_vpos[face[0]], ply_vpos[face[1]], ply_vpos[face[2]]));
    for (int j = 1; j + 1 < face.num(); j++) {  // Each polygon becomes a fan (as GL_POLYGON draws a convex polygon).
      triangles.push(V(face[0], face[j], face[j + 1]));
      triangle_normals.push(normal);
    }
  }
  _num_triangle_indices = triangles.num() * 3;
  _flat_stride =
      fill_flat_vertex_buffer(_flat_buffers[0], triangles, triangle_normals, ply_vpos, ply._uvs, GL_STATIC_DRAW);
  _flat_offset_uvs = ply._uvs.num() > 0 ? int(sizeof(Point) + sizeof(Vector)) : -1;
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, _flat_buffers[1]);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangles.num() * int64_t{sizeof(Vec3<int>)}, triangles.data(),
               GL_STATIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
  assertw(!gl_report_errors());
}

// Draw the faces (with their normals, and any colors and uvs) or else the edges from the buffer objects.  With flat
// shading, the faces come from flat_buffers.  With uvtopos, the edges are drawn in the uv domain.
void PlyState::draw_from_buffers(bool faces, bool has_rgb) {
  USE_GL_EXT(glBindBuffer, PFNGLBINDBUFFERPROC);
  const bool flat = faces && !lsmooth;
  const int vertex_stride = flat ? _flat_stride : _stride;
  glBindBuffer(GL_ARRAY_BUFFER, flat ? _flat_buffers[0] : _buffers[0]);
  glEnableClientState(GL_VERTEX_ARRAY);
  glVertexPointer(3, GL_FLOAT, vertex_stride, buffer_offset(0));
  if (faces) {
    glEnableClientState(GL_NORMAL_ARRAY);
    glNormalPointer(GL_FLOAT, vertex_stride, buffer_offset(flat ? sizeof(Point) : size_t(_offset_normals)));
    if (has_rgb) {
      assertx(!flat);
      glEnableClientState(GL_COLOR_ARRAY);
      glColorPointer(4, GL_UNSIGNED_BYTE, _stride, buffer_offset(size_t(_offset_colors)));
    }
    const int uvs_offset = flat ? _flat_offset_uvs : _offset_uvs;
    if (ltexture && uvs_offset >= 0) {
      glEnableClientState(GL_TEXTURE_COORD_ARRAY);
      glTexCoordPointer(2, GL_FLOAT, vertex_stride, buffer_offset(size_t(uvs_offset)));
    }
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, flat ? _flat_buffers[1] : _buffers[1]);
    glDrawElements(GL_TRIANGLES, _num_triangle_indices, GL_UNSIGNED_INT, nullptr);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
  } else {
    if (uvtopos && _offset_uvs >= 0) glVertexPointer(2, GL_FLOAT, _stride, buffer_offset(size_t(_offset_uvs)));
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, _buffers[2]);
    if (!_edge_buffer_filled) {
      _edge_buffer_filled = true;
      USE_GL_EXT(glBufferData, PFNGLBUFFERDATAPROC);
      if (_edges.empty()) compute_edges();
      Array<Vec2<int>> new_edges(_edges.num());
      for_int(k, _edges.num()) new_edges[k] = V(_new_index[_edges[k][0]], _new_index[_edges[k][1]]);
      glBufferData(GL_ELEMENT_ARRAY_BUFFER, new_edges.num() * int64_t{sizeof(Vec2<int>)}, new_edges.data(),
                   GL_STATIC_DRAW);
    }
    glDrawElements(GL_LINES, _edges.num() * 2, GL_UNSIGNED_INT, nullptr);
  }
  glDisableClientState(GL_VERTEX_ARRAY);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

void PlyState::draw_edges_immediate() {
  if (_ply->num_faces() && _edges.empty()) compute_edges();
  const CArrayView<Point> ply_vpos = _ply->_points;
  const CArrayView<Uv> ply_vuv = _ply->_uvs;
  const bool in_uv_domain = uvtopos && !ply_vuv.empty();
  // Restart the primitive periodically: a single long one is slow to compile and draw in a display list.
  glBegin(GL_LINES);
  for_int(k, _edges.num()) {
    if ((k & 0xFF) == 0 && k) {
      glEnd();
      glBegin(GL_LINES);
    }
    for (const int vi : _edges[k]) {
      if (in_uv_domain)
        glVertex2fv(ply_vuv[vi].data());
      else
        glVertex3fv(ply_vpos[vi].data());
    }
  }
  glEnd();
}

// Draw the edges of each face in the uv domain, using the uvs of its corners.  An edge between two faces is drawn
// twice, and the boundary and sharp edges are not distinguished.
void PlyState::draw_edges_from_corner_uvs() const {
  const PlyMesh& ply = *_ply;
  glBegin(GL_LINES);
  for_int(i, ply.num_faces()) {
    const CArrayView<Uv> face_uvs = ply._corner_uvs.slice(ply._face_start[i], ply._face_start[i + 1]);
    const int n = face_uvs.num();
    for_int(j, n) {
      glVertex2fv(face_uvs[j].data());
      glVertex2fv(face_uvs[j + 1 < n ? j + 1 : 0].data());
    }
  }
  glEnd();
}

void PlyState::draw_faces_immediate() const {
  const PlyMesh& ply = *_ply;
  const CArrayView<Point> ply_vpos = ply._points;
  const CArrayView<Vector> ply_vnor = ply._normals;
  const CArrayView<Pixel> ply_vrgb = ply._colors;
  const CArrayView<Uv> ply_vuv = ply._uvs;
  const CArrayView<Uv> ply_fuv = ply._corner_uvs;
  const bool use_face_rgb = ply_vrgb.empty() && ply._face_colors.num();  // Face colors if no vertex colors.
  const int nf = ply.num_faces();
  const int buffer_ntriangles = g_is_ati ? std::numeric_limits<int>::max() : 32;
  int ntriangles = 0;
  for_int(i, nf) {
    const CArrayView<int> indices = ply.face(i);
    if (indices.num() == 3) {
      if (ntriangles == buffer_ntriangles) {
        glEnd();
        ntriangles = 0;
      }
      if (!ntriangles) glBegin(GL_TRIANGLES);
      ntriangles++;
    } else {
      if (ntriangles) {
        glEnd();
        ntriangles = 0;
      }
      glBegin(GL_POLYGON);
    }
    if (!lsmooth) {
      Vector fnormal = ok_normalized(cross(ply_vpos[indices[0]], ply_vpos[indices[1]], ply_vpos[indices[2]]));
      glNormal3fv(fnormal.data());
    }
    if (use_face_rgb) glColor4ubv(ply._face_colors[i].data());
    for_int(j, indices.num()) {
      const int vi = indices[j];
      if (ltexture) {
        if (ply_fuv.num())
          glTexCoord2fv(ply_fuv[ply._face_start[i] + j].data());
        else if (ply_vuv.num())
          glTexCoord2fv(ply_vuv[vi].data());
      }
      if (lsmooth) glNormal3fv(ply_vnor[vi].data());
      if (ply_vrgb.num()) glColor4ubv(ply_vrgb[vi].data());
      glVertex3fv(ply_vpos[vi].data());
    }
    if (!ntriangles) glEnd();  // GL_POLYGON
  }
  if (ntriangles) glEnd();  // GL_TRIANGLES
  if (!nf) {                // Draw points.
    initialize_unlit();
    if (ply_vrgb.empty()) set_color_to_foreground();
    glBegin(GL_POINTS);
    for_int(i, ply_vpos.num()) {
      if (ply_vnor.num()) glNormal3fv(ply_vnor[i].data());
      if (ply_vrgb.num()) glColor4ubv(ply_vrgb[i].data());
      glVertex3fv(ply_vpos[i].data());
    }
    glEnd();
  }
}

void PlyState::draw() {
  PlyMesh& ply = *_ply;
  const CArrayView<Point> ply_vpos = ply._points;
  Array<Vector>& ply_vnor = ply._normals;
  const CArrayView<Pixel> ply_vrgb = ply._colors;
  const int nf = ply.num_faces();
  if (lsmooth && ply_vnor.empty() && nf) {
    ply_vnor.init(ply_vpos.num(), Vector{});
    // Weight the normal of each face by its angle at the vertex, as Vnors does (EType::angle) for a .m mesh.
    // The weighted normal of each corner is independent, so compute these in parallel, and then sum them into
    // the vertices in the order of the corners.
    Array<Vector> corner_normals(ply._face_vertices.num());
    parallel_for({.cycles_per_elem = 600}, range(nf), [&](int i) {
      const CArrayView<int> face = ply.face(i);
      const int n = face.num();
      Polygon poly;
      for (const int vi : face) poly.push(ply_vpos[vi]);
      const Vector face_normal = poly.get_normal();
      for_int(j, n) {
        Vector& corner_normal = corner_normals[ply._face_start[i] + j];
        if (is_zero(face_normal)) {  // A degenerate face contributes nothing, as in Vnors.
          corner_normal = Vector{};
          continue;
        }
        const Point& p = poly[j];
        const float angle =
            angle_between_unit_vectors(ok_normalized(poly[(j + n - 1) % n] - p), ok_normalized(poly[(j + 1) % n] - p));
        corner_normal = face_normal * angle;
      }
    });
    for_int(k, corner_normals.num()) ply_vnor[ply._face_vertices[k]] += corner_normals[k];
    for (Vector& vnor : ply_vnor) assertw(vnor.normalize());
  }
  const bool use_buffers = uses_buffers();
  const bool draws_faces = !ledges || lshading;
  // (Recreate the buffers if the normals were computed since.)
  if (use_buffers && ((draws_faces && lsmooth) || ledges) &&
      (!_buffers[0] || (_offset_normals < 0 && !ply_vnor.empty())))
    create_buffers();
  if (use_buffers && draws_faces && !lsmooth && !_flat_buffers[0]) create_flat_buffers();
  if (ltexture) {
    glDisable(GL_TEXTURE_GEN_S);
    glDisable(GL_TEXTURE_GEN_T);
  }
  const bool has_rgb = !ply_vrgb.empty();
  if (draws_faces) {
    glShadeModel(lsmooth || has_rgb ? GL_SMOOTH : GL_FLAT);
    initialize_lit();
    update_mat_color(lmesh_color);
    begin_textured_faces();
    draw_lit_faces(use_buffers, [&] {
      if (use_buffers)
        draw_from_buffers(true, has_rgb);
      else
        draw_faces_immediate();
    });
    end_textured_faces();
  }
  if (lcolormap) glDisable(GL_TEXTURE_2D);
  if (ledges) {
    glShadeModel(GL_FLAT);
    initialize_unlit();
    set_thickness(thicknormal);
    update_cur_color(edge_color());
    const bool from_corner_uvs = uvtopos && !ply._corner_uvs.empty();
    if (from_corner_uvs)
      draw_edges_from_corner_uvs();
    else if (use_buffers)
      draw_from_buffers(false, false);
    else
      draw_edges_immediate();
    // Draw the boundary and sharp edges again, as GMesh meshes show them; their depths equal those of the edges just
    // drawn.
    if (!_boundary_edges_computed) compute_boundary_edges();
    const bool in_uv_domain = uvtopos && !ply._uvs.empty();
    if (in_uv_domain && _uv_sharp_edges.empty() && !_sharp_edges.empty()) compute_uv_sharp_edges();
    const auto draw_again = [&](CArrayView<Vec2<int>> some_edges, int thickness, const Pixel& color) {
      if (some_edges.empty() || !thickness) return;
      GLint depth_func;
      glGetIntegerv(GL_DEPTH_FUNC, &depth_func);
      glDepthFunc(GL_LEQUAL);
      set_thickness(thickness);
      update_cur_color(color);
      glBegin(GL_LINES);
      for (const Vec2<int>& edge : some_edges)
        for (const int vi : edge) {
          if (in_uv_domain)
            glVertex2fv(ply._uvs[vi].data());
          else
            glVertex3fv(ply_vpos[vi].data());
        }
      glEnd();
      glDepthFunc(depth_func);
    };
    if (!from_corner_uvs) {
      draw_again(_boundary_edges, thickboundary, pix_bndedgecolor);
      draw_again(in_uv_domain ? _uv_sharp_edges : _sharp_edges, thicksharp, pix_sharpedgecolor);
    }
    set_thickness(thicka3d);
  }
}

}  // namespace
