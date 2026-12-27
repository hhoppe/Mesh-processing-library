// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "SphereMapper.h"

#include <csignal>  // std::signal(), SIGPIPE.

#include "libHh/BrentMinimize.h"
#include "libHh/ConsoleProgress.h"
#include "libHh/FileIO.h"
#include "libHh/GMesh.h"
#include "libHh/GeomOp.h"
#include "libHh/Random.h"
#include "libHh/SingularValueDecomposition.h"
#include "libHh/Stat.h"
#include "libHh/Timer.h"

namespace hh {

namespace {

// Returns the spherical area of an ordered triangle, in the range [0, 2 * TAU].
template <typename T> T spherical_triangle_area(const Vec3<T>& pd0, const Vec3<T>& pd1, const Vec3<T>& pd2) {
  static_assert(std::is_floating_point_v<T>);
  using TT = double;
  // Calculate the angular lengths of the triangle sides using the norms of the cross products of the vertices.
  const Vec3<T> cross_a = cross(pd1, pd2);
  const Vec3<T> cross_b = cross(pd2, pd0);
  const Vec3<T> cross_c = cross(pd0, pd1);
  const bool larger_than_hemisphere = dot(cross_a, pd0) < 0.f;  // (Only relevant for tetra base mesh.)
  const TT a = mag<TT>(cross_a);
  const TT b = mag<TT>(cross_b);
  const TT c = mag<TT>(cross_c);
  // Compute the semi-perimeter.
  const TT s = (a + b + c) / 2;
  // Use L'Huilier's Theorem to find the spherical excess e (== area) of the unoriented spherical triangle.
  const T tan_half_omega = sqrt(
      max(std::tan(T(s / 2)) * std::tan(T((s - a) / 2)) * std::tan(T((s - b) / 2)) * std::tan(T((s - c) / 2)), T(0)));
  T e = 4 * std::atan(tan_half_omega);
  if (larger_than_hemisphere) e = T(2 * D_TAU) - e;
  return e;
}

inline bool vertex_is_on_sharp_edge(const AWMesh& awmesh, int v, int someface, int& vsh1, int& vsh2) {
  int w_last = -1;
  for (const auto [_, ff] : awmesh.ccw_vertices(v, someface)) w_last = awmesh.get_wvf(v, ff);
  vsh1 = vsh2 = -1;
  for (const auto [vv, ff] : awmesh.ccw_vertices(v, someface)) {
    const int w = awmesh.get_wvf(v, ff);
    if (w != w_last) {
      if (vsh1 < 0) {
        vsh1 = vv;
        w_last = w;
      } else {
        vsh2 = vv;
        return true;
      }
    }
  }
  assertx(vsh1 < 0);
  return false;
}

inline Vector average_normal_for_vertex(const AWMesh& awmesh, int v, int someface) {
  Vector normal{};
  for (const int f : awmesh.ccw_faces(v, someface)) {
    for_int(j, 3) {
      const int w = awmesh._faces[f].wedges[j];
      if (awmesh._wedges[w].vertex == v)
        normal += awmesh._wedges[w].attrib.normal;  // Could use a face-weighted sum as in Vnors.
    }
  }
  return normalized(normal);
}

template <typename T> Vec3<T> interp_on_arc(const Vec3<T>& x0, const Vec3<T>& dir, T t) {
  return x0 * std::cos(t) + dir * std::sin(t);
}

inline Vector get_random_unit_vector(float rand1, float rand2) {
  ASSERTX(rand1 >= 0.f && rand1 < 1.f && rand2 >= 0.f && rand2 < 1.f);
  const float theta = rand1 * TAU;  // Longitude (angle in x-y plane).
  const float z = rand2 * 2.f - 1.f;
  const float r = sqrt(1.f - square(z));  // Radius in x-y plane.
  return Vector(r * std::cos(theta), r * std::sin(theta), z);
}

}  // namespace

// ***

class SphereMapper::Implementation {
 public:
  Implementation(PMeshIter& pmi, Options options) : _pmi(pmi), _options(std::move(options)) {
    const auto initialize_param = [](auto& param, const string& name, auto default_value) {
      param = getenv_type("spheremapper_" + name, default_value);
    };
    assertx(_options.effort >= 0 && _options.effort <= 5);
    const int effort = _options.effort;
    initialize_param(_optim_line_search_iter, "optim_line_search_iter", V(6, 8, 10, 40, 100, 200)[effort]);
    initialize_param(_optim_vsplit_vt_iter, "optim_vsplit_vt_iter", V(1, 1, 2, 3, 5, 5)[effort]);
    initialize_param(_optim_vsplit_nei_iter, "optim_vsplit_nei_iter", V(0, 0, 1, 3, 5, 20)[effort]);
    initialize_param(_optim_global_iter, "optim_global_iter", V(1, 1, 1, 1, 2, 5)[effort]);
    initialize_param(_optim_movetol, "optim_movetol", V(1e-2f, 5e-3f, 1e-3f, 1e-3f, 5e-4f, 3e-4f)[effort]);
    initialize_param(_optim_gaintol, "optim_gaintol", V(1e-1f, 1e-2f, 2e-3f, 5e-4f, 2e-4f, 1e-4f)[effort]);
    initialize_param(_optim_nv_ratio, "optim_nv_ratio", V(1.7f, 1.25f, 1.2f, 1.1f, 1.05f, 1.04f)[effort]);

    _num_fixed_vertices = _options.fix_base ? _pmi._vertices.num() : 0;

    const Materials& materials = _pmi._materials;
    for_int(matid, materials.num()) _matid_is_hole.push(materials.get(matid).contains("hole"));

    // Compute and store the surface area of the base mesh.
    for_int(f, _pmi._faces.num()) _surface_area += sqrt(area2(_pmi.face_points(f)));

    if (_options.visualize) create_visualizer();
  }
  ~Implementation() { finalize_visualizer(); }

  void show_parameters() const {
    showdf("effort=%d optim_line_search_iter=%d optim_vsplit_vt_iter=%d optim_vsplit_nei_iter=%d\n",  //
           _options.effort, _optim_line_search_iter, _optim_vsplit_vt_iter, _optim_vsplit_nei_iter);
    showdf("optim_global_iter=%d optim_movetol=%g optim_gaintol=%g optim_nv_ratio=%g\n",  //
           _optim_global_iter, _optim_movetol, _optim_gaintol, _optim_nv_ratio);
    showdf("stretch_precision=%s conformal_weight=%g\n", type_name<Precision>().c_str(), _options.conformal_weight);
  }

  CArrayView<Point> compute(CArrayView<Point> base_sphmap) {
    assertx(base_sphmap.num() == _pmi._vertices.num());
    assertx(_optim_movetol > 0.f && _optim_gaintol > 0.f);
    assertx(_optim_nv_ratio > 1.f);
    _sphmap.init(_pmi.rstream()._info._full_nvertices);
    for_int(v, base_sphmap.num()) _sphmap[v] = normalized(convert<Precision>(base_sphmap[v]));
    for_int(f, _pmi._faces.num()) assertx(!face_flipped(f));
    initialize_visualizer();
    if (_options.flatten_to_x0)
      for (auto& vertex : _pmi._vertices) vertex.attrib.point[0] = 0.f;
    goto_nverts(std::numeric_limits<int>::max());
    _sphmap_float = transformed(_sphmap, [](const SphPoint& sph) { return Point(convert<float>(sph)); });
    return _sphmap_float;
  }

  void show_total_stretch() {
    set_stretch_scaling();
    Stat stat_tri_stretch;
    for_int(f, _pmi._faces.num()) stat_tri_stretch.enter(stretch_for_face(f));
    showdf("tri_stretch: %s\n", stat_tri_stretch.short_string().c_str());
    const float stretch = stat_tri_stretch.sum();

    const float area = float(_surface_area);
    const float rms_stretch = sqrt(stretch / (_options.optimize_inverse ? 2 * TAU : area));
    // The l2 stretch efficiency is: surface area / domain area / rms_stretch^2.
    const float l2_efficiency = (_options.optimize_inverse ? 2 * TAU : area) / stretch;
    const int num_faces = _pmi._faces.num();
    showdf("faces=%-7d area=%-11g  rms_stretch=%-7g  l2_efficiency=%.6f\n",  //
           num_faces, area, rms_stretch, l2_efficiency);
    show_partial_stretch();
  }

  [[nodiscard]] Frame frame_aligning_sphmap_to_surface_normals() const {
    // Compute the rotation that best aligns each face's centroid sphere point to its surface face normal.
    // Uses Horn's closed form solution with unit quaternions.
    SGrid<float, 3, 3> cov{};  // Weighted covariance matrix.
    for_int(f, _pmi._faces.num()) {
      const Vec3<int> vertices = _pmi.face_vertices(f);
      const Vec3<Point> triangle = _pmi.face_points(f);
      const Vec3<Point> sphs = transformed(vertices, [&](int v) { return Point(convert<float>(_sphmap[v])); });
      Vector face_normal = get_normal_dir(triangle);
      if (!face_normal.normalize()) continue;
      const float face_area = sqrt(area2(triangle));
      const Point sph_center = normalized(sum(sphs));
      for_int(i, 3) for_int(j, 3) cov[i, j] += sph_center[i] * face_normal[j] * face_area;
    }

    SGrid<float, 4, 4> n;
    const float trace = cov[0, 0] + cov[1, 1] + cov[2, 2];
    n[0, 0] = trace;
    n[1, 0] = n[0, 1] = cov[1, 2] - cov[2, 1];
    n[2, 0] = n[0, 2] = cov[2, 0] - cov[0, 2];
    n[3, 0] = n[0, 3] = cov[0, 1] - cov[1, 0];
    for_int(i, 3) for_int(j, 3) n[i + 1, j + 1] = i == j ? (2 * cov[i, i] - trace) : (cov[i, j] + cov[j, i]);

    SGrid<float, 4, 4> u, vt;
    Vec4<float> s;
    assertx(singular_value_decomposition(n.const_grid_view(), u.grid_view(), s.view(), vt.grid_view()));
    sort_singular_values(u.grid_view(), s.view(), vt.grid_view());
    // (Because matrix n is symmetric, the vectors in u and vt are generally identical.)

    const float q0 = u[0, 0], qx = u[1, 0], qy = u[2, 0], qz = u[3, 0];
    const Frame frame(
        Vector(q0 * q0 + qx * qx - qy * qy - qz * qz, 2.f * (qy * qx + q0 * qz), 2.f * (qz * qx - q0 * qy)),
        Vector(2.f * (qx * qy - q0 * qz), q0 * q0 - qx * qx + qy * qy - qz * qz, 2.f * (qz * qy + q0 * qx)),
        Vector(2.f * (qx * qz + q0 * qy), 2.f * (qy * qz - q0 * qx), q0 * q0 - qx * qx - qy * qy + qz * qz),
        Point(0.f, 0.f, 0.f));
    if (0) SHOW(cov, n, u, s, vt, frame);
    return frame;
  }

 private:
  // The floating-point type for the positions on the sphere and for the optimization.  It is double because a triangle
  // may become a sliver whose height on the sphere is near the rounding error of float coordinates (6e-8), and its
  // vertices would then be unable to move.  This was observed on meshes of 400K vertices or more.  It also works with
  // float, which is ~10% faster.  (The constants are float literals because they are promoted to Precision.)
  using Precision = double;
  using SphPoint = Vec3<Precision>;   // A position on the unit sphere.
  using SphVector = Vec3<Precision>;  // A direction, e.g., tangent to the sphere or normal to the plane of an arc.
  static constexpr Precision k_tau = Precision(D_TAU);
  static constexpr Precision k_eps = std::numeric_limits<Precision>::epsilon();

  PMeshIter& _pmi;

  const Options _options;

  int _optim_line_search_iter;
  int _optim_vsplit_vt_iter;
  int _optim_vsplit_nei_iter;
  int _optim_global_iter;
  float _optim_movetol;
  float _optim_gaintol;
  float _optim_nv_ratio;

  int _num_fixed_vertices;
  Array<bool> _matid_is_hole;
  Array<SphPoint> _sphmap;
  Array<Point> _sphmap_float;  // The result of compute().
  double _surface_area{0.};
  // The scaling factors of the stretch terms, which depend on the surface area.
  struct StretchScaling {
    Precision s1, s2, s3, s4;  // Stretch and anti-cruft terms, for naive_stretch() and naive_inverse_stretch().
  };
  StretchScaling _scaling;

  // Given a parametric arc on the sphere (from point x0, rotate by theta in direction l over the angle
  // interval [itmin, itmax], where l is tangent to the sphere at x0), determine the shrunken theta interval (modified
  // [itmin, itmax] for which the resulting point is in the positive halfspace of the provided normal.
  // It assumes all the given vectors are unit length.
  // The interval must be either the whole circle (given as (-k_tau, k_tau)), or smaller than a halfcircle.
  // Value itmin must be between -k_tau/2 and k_tau/2, so that the intersection can be expressed as a single interval.
  // If the circle lies in the halfspace plane (to within roundoff), the interval is left unchanged.
  static void intersect_param_circle_halfspace(const SphPoint& x0, const SphVector& l, const SphVector& nhs,
                                               Precision& itmin, Precision& itmax) {
    Precision tmin;
    {
      const Precision x0n = possible_cast<Precision>(dot<double>(x0, nhs)),
                      dnhsl = possible_cast<Precision>(dot<double>(nhs, l));
      if (square(x0n) + square(dnhsl) < square(8.f * k_eps)) return;
      tmin = std::atan2(-x0n, dnhsl);
    }
    if (itmin == -k_tau && itmax == k_tau) {
      itmin = tmin;
      itmax = tmin + k_tau / 2;
    } else {
      ASSERTX(itmax - itmin <= k_tau / 2 + 1e-6f);
      ASSERTX(itmin >= -k_tau / 2 && itmin <= k_tau / 2);
      Precision ttmin = max(tmin, itmin), ttmax = min(tmin + k_tau / 2, itmax);
      if (ttmin > ttmax && tmin > 0.f) {  // Empty interval; see if the intersection at the "other" end is also empty.
        ttmin = max(tmin - k_tau, itmin);
        ttmax = min(tmin - k_tau / 2, itmax);
      }
      if (ttmin > ttmax && itmax > k_tau / 2) {
        ttmin = max(tmin, itmin - k_tau);
        ttmax = min(tmin + k_tau / 2, itmax - k_tau);
      }
      itmin = ttmin;
      itmax = ttmax;
    }
  }

  // The kernel is a "convex" spherical polygon, defined as the intersection of the sphere and of each of the
  // halfspaces defined by the edges of the original polygon.
  // The initial edges are given as a list of normals to their supporting plane (great circle).
  // The centroid is computed using linear average and reprojection to sphere.
  // If the kernel is larger than a hemisphere, the centroid is flipped.
  // Returns std::nullopt if the polygon is not star-shaped, i.e. if its kernel is empty.
  static std::optional<SphPoint> kernel_centroid_of_spherical_polygon(CArrayView<SphVector> enormals) {
    SphPoint center{};
    for (const auto [i, enormal] : enumerate(enormals)) {
      // Get a point x0 on the edge.
      SphPoint x0;
      if (0) {  // Seemed like an improvement, but may be worse?
        if (abs(enormal[0]) < abs(enormal[1])) {
          x0 = normalized(SphPoint(1.f, 0.f, 0.f) - enormal[0] * enormal);
        } else {
          x0 = normalized(SphPoint(0.f, 1.f, 0.f) - enormal[1] * enormal);
        }
      } else {
        if (abs(enormal[0]) < 1.f - 2.f * k_eps) {
          x0 = normalized(SphPoint(1.f, 0.f, 0.f) - enormal[0] * enormal);
        } else {
          x0 = SphPoint(0.f, 1.f, 0.f);
        }
      }
      // Note that a Vector(1.f, 1e-4f, 1e-4f) is in fact normalized wrt to float32 precision.
      ASSERTX(abs(dot(enormal, x0)) < 3e-3f);
      const SphVector dir0 = convert<Precision>(cross(convert<double>(enormal), convert<double>(x0)));
      Precision tmin = -k_tau, tmax = k_tau;
      for_int(j, enormals.num()) {
        if (i != j) intersect_param_circle_halfspace(x0, dir0, enormals[j], tmin, tmax);
      }
      if (tmin < tmax) {
        const Precision tmid = (tmin + tmax) / 2;
        center += x0 * std::cos(tmid) + dir0 * std::sin(tmid);
      }
    }
    if (!center.normalize()) return {};
    if (dot(center, enormals[0]) < 0.f) center = -center;
    for_int(i, enormals.num()) ASSERTX(dot(enormals[i], center) >= -1e-6f);
    return center;
  }

  [[nodiscard]] bool face_flipped(int f) const {
    const Vec3<int> vertices = _pmi.face_vertices(f);
    const Vec3<SphPoint> triangle = transformed(vertices, [&](int v) { return _sphmap[v]; });
    const SphPoint center = mean(triangle);
    return dot(center, cross(triangle[1] - triangle[0], triangle[2] - triangle[0])) < -1e-5f;
  }

  [[nodiscard]] bool any_adjacent_face_flipped(int v, int someface) const {
    return ranges::any_of(_pmi.ccw_faces(v, someface), [&](int f) { return face_flipped(f); });
  }

  [[nodiscard]] auto gather_1ring_external_edges(int v, int someface) const {
    InlinedArray<SphVector, 12> edge_normals;
    const auto normalized_cross = [](const SphPoint& p1, const SphPoint& p2) {
      return convert<Precision>(normalized(cross(convert<double>(p1), convert<double>(p2) - convert<double>(p1))));
    };
    int f_last = -1;
    SphPoint v_first, v_last;
    dummy_init(v_first, v_last);
    for (const auto [vv, ff] : _pmi.ccw_vertices(v, someface)) {
      const SphPoint vp = _sphmap[vv];
      if (f_last < 0) {
        v_first = vp;
      } else {
        edge_normals.push(normalized_cross(v_last, vp));
      }
      v_last = vp;
      f_last = ff;
    }
    if (_pmi.ccw_corner(_pmi.corner(v, f_last)).f == someface)  // Not on boundary.
      edge_normals.push(normalized_cross(v_last, v_first));
    return edge_normals;
  }

  // Returns the point on the great-circle arc between _sphmap[v1] and _sphmap[v2] that is nearest the arc midpoint
  // yet lies within the kernel of the spherical polygon formed by the 1-ring neighbors of the vertex v.
  // If the kernel does not intersect the arc, it returns the arc midpoint as a fallback.
  [[nodiscard]] SphPoint arc_midpoint_within_kernel(int v, int someface, int v1, int v2) const {
    const SphPoint x0 = normalized(_sphmap[v1] + _sphmap[v2]);  // Midpoint of the arc; possibly outside the kernel.
    const SphVector d12 = _sphmap[v2] - _sphmap[v1];
    const SphVector dir = normalized(d12 - x0 * dot(x0, d12));
    Precision tmin = -k_tau, tmax = k_tau;
    for (const SphVector& enormal : gather_1ring_external_edges(v, someface))
      intersect_param_circle_halfspace(x0, dir, enormal, tmin, tmax);
    if (!assertw(tmin <= tmax)) {
      // The kernel does not meet the arc.  Rather than ignoring the constraints and keeping the midpoint (x0),
      // take the least infeasible point, which is the middle of the inverted interval; it minimizes the largest
      // violation.  This seems more principled, but no improvement has been demonstrated empirically.
      const Precision t = (tmin + tmax) / 2;
      return !t ? x0 : normalized(interp_on_arc(x0, dir, t));
    }
    const Precision k_pad_fraction =
        .01f;  // Keep some distance away from the kernel boundary, as in optimize_vertex().
    const Precision pad = (tmax - tmin) * k_pad_fraction;
    const Precision t = clamp(Precision(0.f), tmin + pad, tmax - pad);
    return !t ? x0 : normalized(interp_on_arc(x0, dir, t));  // The test on t keeps the common case bit-exact.
  }

  struct OptimizerFace {
    Vec3<Vec3<Precision>> pd;  // On spherical domain; [0] == sph_value_being_optimized.
    Vec3<Vec3<Precision>> ps;  // On mesh surface;     [0] == center_vertex.
    bool is_hole;
  };

  [[nodiscard]] auto get_ar_faces(int v, int someface) const {
    InlinedArray<OptimizerFace, 12> ar_faces;
    for (const int ff : _pmi.ccw_faces(v, someface)) {
      const Vec3<int> vertices = _pmi.face_vertices(ff);
      const int ii = (vertices[1] == v) * 1 + (vertices[2] == v) * 2;
      ASSERTX(vertices[ii] == v);
      OptimizerFace optf;
      for_int(j, 3) {
        const int vv = vertices[mod3(ii + j)];
        // (pd[0] is a variable to be filled in during the optimization.)
        optf.pd[j] = _sphmap[vv];
        optf.ps[j] = convert<Precision>(_pmi._vertices[vv].attrib.point);
      }
      const int matid = _pmi._faces[ff].attrib.matid;
      optf.is_hole = _matid_is_hole[matid];
      ar_faces.push(std::move(optf));
    }
    return ar_faces;
  }

  struct OptimizationDir {
    SphVector dir;              // Tangent direction at the vertex, along which to perform the line search.
    bool on_boundary;           // Whether the vertex is confined to a sharp-edge or mesh-boundary arc.
    Vec3<double> sharp_normal;  // Unit normal of the plane of the sharp arc, or zero if not on a sharp edge.
  };

  [[nodiscard]] OptimizationDir get_optimization_dir(int v, int someface, float rand1, float rand2) const {
    SphVector dir;
    bool on_boundary = false;
    Vec3<double> sharp_normal{};
    const SphPoint x0 = _sphmap[v];
    if (int vsh1, vsh2; _options.respect_sharp_edges && vertex_is_on_sharp_edge(_pmi, v, someface, vsh1, vsh2)) {
      on_boundary = true;
      sharp_normal = normalized(cross(convert<double>(_sphmap[vsh1]), convert<double>(_sphmap[vsh2])));
      dir = _sphmap[vsh2] - _sphmap[vsh1];
      dir = normalized(dir - x0 * dot(x0, dir));
      assertx(dot(cross(_sphmap[vsh1], _sphmap[vsh2]), x0) < 1e-5f);
    } else if (_pmi.is_boundary(v, someface)) {
      on_boundary = true;
      const int fclw = _pmi.most_clw_face(v, someface), fccw = _pmi.most_ccw_face(v, someface);
      const int vclw = _pmi._wedges[_pmi._faces[fclw].wedges[mod3(_pmi.get_jvf(v, fclw) + 1)]].vertex;
      const int vccw = _pmi._wedges[_pmi._faces[fccw].wedges[mod3(_pmi.get_jvf(v, fccw) + 2)]].vertex;
      dir = _sphmap[vccw] - _sphmap[vclw];
      dir = normalized(dir - x0 * dot(x0, dir));
    } else {
      // Pick random direction (tangent to sphere at x0) to do line search.
      dir = convert<Precision>(get_random_unit_vector(rand1, rand2));
      dir -= x0 * dot(x0, dir);
      if (!dir.normalize()) dir = normalized(SphVector(x0[1], x0[2], x0[0]));  // Extremely rare case.
    }
    return {dir, on_boundary, sharp_normal};
  }

  struct VertexUpdate {
    SphPoint sph;  // The new position.
    float gain;    // The decrease of the objective function.
  };

  // Compute an improved position for vertex v, using line searches in a random direction and its perpendicular.
  [[nodiscard]] VertexUpdate optimize_vertex_rand(int v, int someface, float rand1, float rand2,
                                                  const StretchScaling& scaling) const {
    SphPoint x0 = _sphmap[v];
    float gain = 0.f;
    if (v < _num_fixed_vertices) return {x0, gain};  // Hold the base vertices constant.
    auto ar_faces = get_ar_faces(v, someface);
    const auto edge_normals = gather_1ring_external_edges(v, someface);
    const OptimizationDir odir = get_optimization_dir(v, someface, rand1, rand2);
    const bool is_on_sharp_arc = mag2(odir.sharp_normal) > 0.;
    SphVector dir = odir.dir;

    const auto stretch_on_neighborhood = [&](Precision t) {
      const SphPoint pd0 = interp_on_arc(x0, dir, t);
      double total_stretch = 0.;
      for (auto& optimizer_face : ar_faces) {
        optimizer_face.pd[0] = pd0;
        Precision face_stretch =
            accurate_stretch_for_spherical_triangle(optimizer_face.pd, optimizer_face.ps, scaling);
        if (optimizer_face.is_hole) face_stretch *= _options.hole_weight;
        total_stretch += face_stretch;
      }
      return Precision(total_stretch);
    };

    for_int(dir_iter, odir.on_boundary ? 1 : 2) {
      // Find valid search interval (intersect with neighborhood kernel).
      Precision tmin = -k_tau, tmax = k_tau;
      for_int(i, edge_normals.num()) intersect_param_circle_halfspace(x0, dir, edge_normals[i], tmin, tmax);
      if (!assertw(tmin <= tmax)) break;
      if (1) {  // Keep some distance away from kernel boundary to prevent completely collapsing any triangle.
        const Precision k_pad_fraction = .01f;
        const Precision extent = tmax - tmin;
        tmin += extent * k_pad_fraction;
        tmax -= extent * k_pad_fraction;
      }
      if (_options.verbose >= 2) assertw(tmin <= 0.f && tmax >= 0.f);

      // The best attainable accuracy is half the number of bits in the mantissa (12 for float).
      const int bits = min(std::numeric_limits<Precision>::digits / 2, 14);
      std::uintmax_t max_iter = _optim_line_search_iter;
      const auto [tbest, fmin] = brent_minimize(stretch_on_neighborhood, tmin, tmax, bits, max_iter);
      // const int num_iterations = int(_optim_line_search_iter - max_iter);

      // An infinite fmin means that some face stays degenerate or flipped over the whole interval; then tbest is
      // arbitrary, and accepting it (as fmin == f(0) == inf would) lets two adjacent vertices displace each other
      // indefinitely, which was observed on the 9-vertex base mesh of the octaflat demo under MSVC debug.
      const Precision f0 = stretch_on_neighborhood(0.f);
      if (!std::isfinite(fmin) || fmin > f0) {
        if (0) Warning("Objective function increased");  // Due to k_pad_fraction or !(tmin <= 0.f && tmax >= 0.f).
      } else {
        x0 = normalized(interp_on_arc(x0, dir, tbest));
        gain += std::isfinite(f0) ? float(f0 - fmin) : BIGFLOAT;
        // Re-project onto the plane of the two sharp neighbors.  Each step keeps the vertex on its arc only to
        // within rounding, and the error would otherwise accumulate as the vertex slides a long way along the arc
        // over many optimizations.  The projection is in double precision and applies to few vertices.
        if (is_on_sharp_arc) {
          const Vec3<double> d = convert<double>(x0), n = odir.sharp_normal;
          x0 = convert<Precision>(normalized(d - n * dot(d, n)));
        }
        if (k_debug) assertw(!any_adjacent_face_flipped(v, someface));
      }
      dir = normalized(cross(x0, dir));  // Now try the perpendicular direction.
    }
    return {x0, gain};
  }

  // Returns false if the point sph is too far from the 1-ring of vertex v to lie within its spherical polygon.  (A
  // polygon whose vertices lie in a cap smaller than a hemisphere is contained in that cap, assuming that its interior
  // is the smaller side; this is only certain if the cap is small, so a point is otherwise assumed to be near.)
  [[nodiscard]] bool is_near_1ring(const SphPoint& sph, int v, int someface) const {
    SphVector sum{};
    for (const auto [vv, unused_ff] : _pmi.ccw_vertices(v, someface)) sum += _sphmap[vv];
    if (!sum.normalize()) return true;
    const SphPoint center = sum;
    Precision radius = 0.f;
    for (const auto [vv, unused_ff] : _pmi.ccw_vertices(v, someface)) radius = max(radius, dist(_sphmap[vv], center));
    return radius > .5f || dist(sph, center) <= radius * 1.01f + 8.f * k_eps;
  }

  // Place the new vertex v of a vertex split within the kernel of its 1-ring, and return the number of iterations of
  // the subsequent optimization of its neighbors.
  int place_vertex_split(int v, int someface) {
    int nei_iter = _optim_vsplit_nei_iter;
    if (int vsh1, vsh2; _options.respect_sharp_edges && vertex_is_on_sharp_edge(_pmi, v, someface, vsh1, vsh2)) {
      _sphmap[v] = arc_midpoint_within_kernel(v, someface, vsh1, vsh2);
      if (k_debug) assertw(!any_adjacent_face_flipped(v, someface));
    } else if (_pmi.is_boundary(v, someface)) {
      // Find the neighboring boundary vertices and take the midpoint of their arc.
      const int fclw = _pmi.most_clw_face(v, someface), fccw = _pmi.most_ccw_face(v, someface);
      const int vclw = _pmi._wedges[_pmi._faces[fclw].wedges[mod3(_pmi.get_jvf(v, fclw) + 1)]].vertex;
      const int vccw = _pmi._wedges[_pmi._faces[fccw].wedges[mod3(_pmi.get_jvf(v, fccw) + 2)]].vertex;
      _sphmap[v] = arc_midpoint_within_kernel(v, someface, vclw, vccw);
      if (k_debug) assertw(!any_adjacent_face_flipped(v, someface));
    } else {
      const auto edge_normals = gather_1ring_external_edges(v, someface);
      const std::optional<SphPoint> center = kernel_centroid_of_spherical_polygon(edge_normals);
      // If a tiny 1-ring has collapsed onto a great circle, up to rounding, its kernel may not be empty, but instead
      // be located anywhere along that circle (or, if the 1-ring is inverted, on the opposite side of the sphere).
      // A vertex placed there has faces that span much of the sphere, and which the later optimization does not
      // repair.  (It happened in 1 of 10 runs on happy_vrip, where one such face had 73% of the total stretch.)
      if (center && is_near_1ring(*center, v, someface)) {
        _sphmap[v] = *center;
      } else {
        // The 1-ring polygon is degenerate, or it is not star-shaped, e.g. when two of its edges lie on a common great
        // circle with opposite orientations, so there is no point from which all its vertices are visible.  Fall back
        // to the centroid of the 1-ring vertices.  That centroid may lie outside the (empty) kernel, which flips an
        // adjacent face and leaves the vertex unable to ever move again, because each later line search finds an
        // empty interval.  Therefore also optimize the 1-ring neighbors below, to let the kernel open up.
        Warning("Empty kernel for the 1-ring of a vertex split");
        nei_iter = 5;  // It can be a large number because this case is rare.
        SphVector centroid{};
        for (const auto [vv, unused_ff] : _pmi.ccw_vertices(v, someface)) centroid += _sphmap[vv];
        assertx(centroid.normalize());
        _sphmap[v] = centroid;
      }
      if (k_debug) assertw(!any_adjacent_face_flipped(v, someface));
    }
    return nei_iter;
  }

  // Optimize the new vertex v of a vertex split, and its neighbors nei_iter times, consuming two of the given random
  // numbers in each optimization of a vertex.
  void optimize_vertex_split(int v, int someface, int nei_iter, const StretchScaling& scaling, const float* randoms) {
    const auto optimize = [&](int vv, int ff) {
      const float rand1 = *randoms++, rand2 = *randoms++;
      return optimize_vertex_rand(vv, ff, rand1, rand2, scaling).sph;
    };
    for_int(i, _optim_vsplit_vt_iter) _sphmap[v] = optimize(v, someface);
    for_int(i, nei_iter) {
      for (const auto [vv, ff] : _pmi.ccw_vertices(v, someface)) _sphmap[vv] = optimize(vv, ff);
      _sphmap[v] = optimize(v, someface);
    }
  }

  // Call func(vv) for each vertex vv within distance 2 of vertex v (with repetitions).
  void for_vertices_within_2_rings(int v, int someface, const auto& func) const {
    func(v);
    for (const auto [vv, ff] : _pmi.ccw_vertices(v, someface)) {
      func(vv);
      for (const auto [vvv, unused_fff] : _pmi.ccw_vertices(vv, ff)) func(vvv);
    }
  }

  // A vertex split whose optimization (of its new vertex vt and the neighbors of vt) is deferred, so that the
  // optimizations of consecutive vertex splits whose neighborhoods are disjoint can run in parallel.  The
  // optimization of vt reads the positions of the vertices within distance 2 of vt and writes those within distance
  // 1, so the results are identical to those of the sequential optimizations if the vertex splits have disjoint
  // 2-rings.  Each one gets in advance the random numbers and the stretch scaling (which depends on the surface
  // area, updated by each vertex split) that it would have used sequentially.
  struct PendingVsplit {
    int vs, vt, vl, vr, fnew;
    int nei_iter;
    StretchScaling scaling;
    int random_index;  // The index of its first random number in _pending_randoms.
  };
  Array<PendingVsplit> _pending_vsplits;
  Array<float> _pending_randoms;
  Array<int> _vertex_claim;  // Equal to _claim_generation for the vertices in the 2-rings of the pending vsplits.
  int _claim_generation{1};

  // Perform the pending optimizations in parallel, and report the vertex splits to the visualizer in order.
  void complete_pending_vsplits() {
    if (_pending_vsplits.empty()) return;
    HH_STIMER("_optimize_vsplit_batch");
    parallel_for({.cycles_per_elem = 200'000}, range(_pending_vsplits.num()), [&](int i) {
      const PendingVsplit& pv = _pending_vsplits[i];
      optimize_vertex_split(pv.vt, pv.fnew, pv.nei_iter, pv.scaling, _pending_randoms.data() + pv.random_index);
    });
    for (const PendingVsplit& pv : _pending_vsplits) update_visualizer_vsplit(pv.vs, pv.vt, pv.vl, pv.vr, pv.fnew);
    _pending_vsplits.init(0);
    _pending_randoms.init(0);
    _claim_generation++;
  }

  // Perform the next vertex split and place its new vertex, deferring its optimization; return false if none remain.
  bool apply_vsplit() {
    const Vsplit* vspl = _pmi.rstream().peek_next_vsplit();
    if (!vspl) return false;
    while (_vertex_claim.num() <= _pmi._vertices.num()) _vertex_claim.push(0);
    int vs;
    {
      // (This code also works for the rare case when vspl->vlr_offset1 == 0.)
      const int flclw = vspl->flclw;
      const int vs_index = (vspl->code & Vsplit::VSINDEX_MASK) >> Vsplit::VSINDEX_SHIFT;
      const int wlclw = _pmi._faces[flclw].wedges[vs_index];
      vs = _pmi._wedges[wlclw].vertex;
      // The vertex split changes the mesh within distance 2 of vs (whose 1-ring contains that of vt), so if this
      // region meets the 2-ring of a pending vertex split, that one must first be completed.
      bool conflict = false;
      for_vertices_within_2_rings(vs, flclw,
                                  [&](int v) { conflict = conflict || _vertex_claim[v] == _claim_generation; });
      if (conflict) complete_pending_vsplits();
      for (const int f : _pmi.ccw_faces(vs, flclw)) _surface_area -= sqrt(area2(_pmi.face_points(f)));
    }
    assertx(_pmi.next());  // Perform the vertex split.
    const int vt = _pmi._vertices.num() - 1;
    const int fnew = _pmi._faces.num() - 1;
    const bool isr = vspl->vlr_offset1 > 1;
    const int fl = _pmi._faces.num() - 1 - isr, fr = isr ? _pmi._faces.num() - 1 : -1;
    const int vl = _pmi._wedges[_pmi._faces[fl].wedges[2]].vertex;
    const int vr = fr >= 0 ? _pmi._wedges[_pmi._faces[fr].wedges[1]].vertex : -1;
    if (_options.flatten_to_x0) _pmi._vertices[vt].attrib.point[0] = 0.f;
    for (const int v : {vs, vt})
      for (const int f : _pmi.ccw_faces(v, fnew))
        if (!(v == vt && (f == fl || f == fr)))  // Avoid double-counting the shared faces fl and/or fr.
          _surface_area += sqrt(area2(_pmi.face_points(f)));
    const int nei_iter = place_vertex_split(vt, fnew);
    int valence = 0;
    for (const auto [vv, unused_ff] : _pmi.ccw_vertices(vt, fnew)) dummy_use(vv), valence++;
    const int num_randoms = 2 * (_optim_vsplit_vt_iter + nei_iter * (valence + 1));
    const int random_index = _pending_randoms.num();
    for_int(i, num_randoms) _pending_randoms.push(Random::G.unif());
    _pending_vsplits.push(PendingVsplit{vs, vt, vl, vr, fnew, nei_iter, stretch_scaling(), random_index});
    while (_vertex_claim.num() <= vt) _vertex_claim.push(0);
    for_vertices_within_2_rings(vt, fnew, [&](int v) { _vertex_claim[v] = _claim_generation; });
    return true;
  }

  // Report the number of inverted faces and the l2 stretch efficiency over some subsets of the faces.  (This only
  // reports statistics; it does not affect the result.)
  void show_partial_stretch() const {
    struct FaceStretch {
      float density;       // Stretch per unit surface area.
      float surface_area;  // On the mesh.
      float domain_area;   // On the sphere; negative if inverted.
      bool is_hole;
    };
    Array<FaceStretch> faces(_pmi._faces.num());
    parallel_for({.cycles_per_elem = 400}, range(faces.num()), [&](int f) {
      const auto [d0, d1, d2] = transformed(_pmi.face_vertices(f), [&](int v) { return convert<double>(_sphmap[v]); });
      const double volume = dot(d0, cross(d1 - d0, d2 - d0));
      const double domain_area = 2. * std::atan2(volume, 1. + dot(d0, d1) + dot(d1, d2) + dot(d2, d0));
      const float surface_area = sqrt(area2(_pmi.face_points(f)));
      const float density = surface_area ? float(stretch_for_face(f)) / surface_area : 0.f;
      faces[f] = {density, surface_area, float(domain_area), _matid_is_hole[_pmi._faces[f].attrib.matid]};
    });
    const int num_inverted = int(ranges::count_if(faces, [](const auto& face) { return face.domain_area <= 0.f; }));
    if (num_inverted) showdf("The map has %d faces that are inverted on the sphere\n", num_inverted);
    if (_options.optimize_inverse) return;
    // Show the efficiency (surface area / domain area / rms_stretch^2) without the faces that satisfy the predicate.
    const auto show_efficiency_without = [&](const string& description, const auto& is_excluded) {
      int num_excluded = 0;
      double stretch = 0., surface_area = 0., domain_area = 0.;
      for (const auto [i, face] : enumerate(faces)) {
        if (is_excluded(i)) {
          num_excluded++;
          continue;
        }
        stretch += double(face.density) * face.surface_area;
        surface_area += face.surface_area;
        domain_area += abs(face.domain_area);
      }
      const double efficiency = square(surface_area) / _surface_area * (2 * D_TAU) / domain_area / stretch;
      showdf("Without the %d %s: l2_efficiency=%.6f\n", num_excluded, description.c_str(), efficiency);
    };
    if (ranges::any_of(faces, [](const auto& face) { return face.is_hole; }))
      show_efficiency_without("faces marked as holes", [&](int i) { return faces[i].is_hole; });
    // A few faces may dominate the total stretch, so also omit those of highest stretch.
    sort(faces, [](const auto& face1, const auto& face2) { return face1.density > face2.density; });
    int num_trimmed = 0;
    for (double sum_area = 0.; num_trimmed < faces.num(); num_trimmed++)
      if ((sum_area += faces[num_trimmed].surface_area) > .001 * _surface_area) break;
    show_efficiency_without("faces of highest stretch (0.1% of the area)", [&](int i) { return i < num_trimmed; });
  }

  // The fraction of the change of a vertex that remains for its neighbors.
  static constexpr float k_spatial_fade = .3f;

  void optimize_all() {
    HH_STIMER("_optimize_all");
    set_stretch_scaling();
    const int nv = _pmi._vertices.num();
    if (_options.verbose >= 2) std::cerr << sform("nv=%d", nv) << std::flush;
    const Array<int> someface = _pmi.gather_someface();
    Array<SphPoint> ar_sph(nv);
    // The change of a vertex: its displacement relative to _optim_movetol, plus the decrease of the objective function
    // relative to gaintol, plus a fraction of the later changes of its neighbors.  The vertex is optimized again while
    // its change exceeds 1.  The decrease of the objective function is important because a triangle may become a long
    // sliver on the sphere, whose vertices can only move within a region as thin as the sliver; then each displacement
    // is tiny, although it greatly reduces the stretch.  (On the 29M vertices of guang, 10 slivers had most of it.)
    Array<float> ar_change(nv);
    Array<float> ar_new_change(nv);
    // The objective function of a perfect map is normalized to equal this total area.
    const float total_objective = _options.optimize_inverse ? 2 * TAU : float(_surface_area);
    // The tolerance is relative to the average over the vertices.  It is tightened (up to 100 times) for a coarse
    // mesh, because any stretch that remains there affects all the vertices introduced later, and because it is fast.
    const int coarse_nv = min(_pmi.rstream()._info._full_nvertices, 100'000);
    const float coarse_factor = clamp(float(nv) / coarse_nv, .01f, 1.f);
    const float gaintol = _optim_gaintol * coarse_factor * total_objective / nv;
    Array<int> ar_vertex(range(nv));
    Matrix<float> ar_random(nv, 2);  // For reproducible results under parallelism.
    // A strict total order (with ties broken by vertex index), so that the result does not depend on the sort
    // algorithm and so that any subset of the vertices is ordered consistently.
    const auto by_decreasing_change = [&](int v1, int v2) {
      return ar_change[v1] != ar_change[v2] ? ar_change[v1] > ar_change[v2] : v1 < v2;
    };

    Array<int> active_vertices;  // The vertices whose change exceeds 1, in the total order.
    Array<bool> locked(nv, false);
    Array<int> locked_vertices;  // The vertices set in locked, to reset them efficiently.
    for_int(iter, _optim_global_iter) {
      fill(ar_change, 3.f / _optim_movetol);  // Larger than any displacement, so that all vertices are visited first.
      active_vertices.init(nv);
      active_vertices.assign(ar_vertex);  // All vertices, in the order of the end of the previous iteration.
      // (The limit is reached on some meshes with ~100 vertices, whose convergence is slow for the tight tolerance.)
      const int k_max_update_iter = 2000;
      for (int update_iter = 0; update_iter < k_max_update_iter; update_iter++) {
        if (active_vertices.empty()) break;
        const int num_active = active_vertices.num();
        for (const int v : active_vertices) for_int(c, 2) ar_random[v, c] = Random::G.unif();

        parallel_for({.cycles_per_elem = 30'000}, range(num_active), [&](int i) {
          const int v = active_vertices[i];
          const VertexUpdate update = optimize_vertex_rand(v, someface[v], ar_random[v, 0], ar_random[v, 1], _scaling);
          ar_sph[v] = update.sph;
          ar_new_change[v] = float(dist(update.sph, _sphmap[v])) / _optim_movetol + update.gain / gaintol;
          ar_change[v] += ar_new_change[v];
        });

        sort(active_vertices, by_decreasing_change);

        for (const int v : active_vertices) {
          if (locked[v]) continue;
          assertx(ar_change[v] > 1.f);
          _sphmap[v] = ar_sph[v];
          ar_change[v] = 0.f;
          for (const auto [vv, unused_ff] : _pmi.ccw_vertices(v, someface[v])) {
            if (!locked[vv]) locked_vertices.push(vv);
            locked[vv] = true;
            ar_change[vv] += ar_new_change[v] * k_spatial_fade;
          }
        }
        if (_options.verbose >= 2 && update_iter % 10 == 0) std::cerr << "." << std::flush;

        // The next active vertices are among the current ones and the neighbors of those that moved (whose locks we
        // reset).  They are found without visiting all vertices, and form a prefix of the total order.
        for (const int v : active_vertices)
          if (!locked[v]) locked_vertices.push(v);
        active_vertices.init(0);
        for (const int v : locked_vertices) {
          locked[v] = false;
          if (ar_change[v] > 1.f) active_vertices.push(v);
        }
        locked_vertices.init(0);
        sort(active_vertices, by_decreasing_change);
      }
      // The total order of all the vertices defines the order of the active vertices in the next iteration.
      sort(ar_vertex, by_decreasing_change);
      if (_options.verbose >= 2) std::cerr << "|" << std::flush;
      update_visualizer_optimize_all();
    }
  }

  void goto_nverts(int target_nv) {
    target_nv = min(target_nv, _pmi.rstream()._info._full_nvertices);
    assertx(_pmi._vertices.num() <= target_nv);
    if (_pmi._vertices.num() == target_nv) return;
    optimize_all();

    const int orig_nv = _pmi._vertices.num();
    int nv_next_optimize_all = orig_nv;
    ConsoleProgress cprogress;
    for (;;) {
      if (_pmi._vertices.num() == target_nv) break;
      if (!apply_vsplit()) break;
      const int nv = _pmi._vertices.num();
      cprogress.update(float(nv - orig_nv) / (target_nv - orig_nv));
      if (nv >= nv_next_optimize_all) {
        if (_options.verbose >= 2) cprogress.clear();
        complete_pending_vsplits();
        optimize_all();
        // Extra optimization at coarse resolution improves the final l2_efficiency by ~0.1% (mean over the corpus of
        // ~/proj/octaflat/Notes.txt, consistent over seeds), for ~10% more time; raising the effort level from 2 to 3
        // gains ~0.6% for ~93% more time.  It once also seemed needed for domains/tetra_eg*.uv.sphparam.m (no longer,
        // with the anti-cruft term in naive_inverse_stretch()) and for the lucy model (increased from 100 to 1000).
        const int few_vertices = 1000;
        const float nv_ratio = nv <= few_vertices ? pow(_optim_nv_ratio, 0.5f) : _optim_nv_ratio;
        nv_next_optimize_all = int(nv * nv_ratio + 0.5f);
      }
    }
    complete_pending_vsplits();
    if (_options.verbose >= 2) cprogress.clear();
    if (_options.verbose >= 2) std::cerr << "finest_" << std::flush;

    optimize_all();
    if (_options.verbose >= 2) std::cerr << "\n" << std::flush;
    {
      // The map must be an embedding; report the extent of any failure rather than just the first flipped face.
      const int num_flipped = int(ranges::count_if(range(_pmi._faces.num()), [&](int f) { return face_flipped(f); }));
      if (num_flipped)
        assertnever(sform("The spherical parameterization is not an embedding: %d of %d faces are flipped",
                          num_flipped, _pmi._faces.num()));
    }
  }

  [[nodiscard]] StretchScaling stretch_scaling() const {
    // Surface area is introduced here to induce a scale-invariant weighting of the conformal_weight term.
    // In both naive_stretch() and naive_inverse_stretch(), that term is conformal_weight times the stretch term for
    // a uniform scaling.
    return {possible_cast<Precision>(.5 / _surface_area * (2 * D_TAU) * .5),
            possible_cast<Precision>(_options.conformal_weight * pow(1.f / (2 * D_TAU) * _surface_area, 3.) * .5),
            possible_cast<Precision>(.5 / (2 * D_TAU) * _surface_area),
            possible_cast<Precision>(_options.conformal_weight * pow((2 * D_TAU) / _surface_area, 3.))};
  }

  void set_stretch_scaling() { _scaling = stretch_scaling(); }

  // Measure the squared stretch from the spherical domain "d" to the surface mesh "s", including the anti-cruft term
  // (weighted by _options.conformal_weight) if use_anti_cruft.
  template <bool use_anti_cruft = true>
  [[nodiscard]] Precision naive_stretch(const Vec3<Precision>& pd0, const Vec3<Precision>& pd1,
                                        const Vec3<Precision>& pd2, const Vec3<Precision>& ps0,
                                        const Vec3<Precision>& ps1, const Vec3<Precision>& ps2,
                                        const StretchScaling& scaling) const {
    // Determine a local frame on the spherical domain triangle.
    const Vec3<Precision> d_e01 = pd1 - pd0, d_e02 = pd2 - pd0;
    // Compute triangle coordinates in a canonical isometric frame: (0, 0), (d_x1, 0), (d_x2, d_y2).
    const Precision d_x1 = mag(d_e01), recip_d_x1 = 1.f / (d_x1 + 1e-20f);

    const Precision d_x2 = dot(d_e02, d_e01) * recip_d_x1;
    const Precision d_y2 = sqrt(mag2(d_e02) - square(d_x2));

    const Vec3<Precision> s_e01 = ps1 - ps0, s_e02 = ps2 - ps0;
    const Vec3<Precision> dfds = s_e01 * recip_d_x1;
    const Vec3<Precision> dfdt = (s_e01 * (-d_x2 * recip_d_x1) + s_e02) / d_y2;
    const Precision a = mag2(dfds);
    const Precision c = mag2(dfdt);
    // const Precision b = dot(dfds, dfdt);
    const Precision s_area = mag(cross(s_e01, s_e02));  // * .5f;

    // The eigenvalues of the metric tensor M are [Sander et al. Texture Mapping Progressive Meshes. 2001]:
    //  gamma2 = ( (a + c) \pm sqrt(square(a - c) + 4 * b * b) ) / 2.
    //  L2 stretch^2 = mean(gamma2) = (a + c) / 2.
    // BTW, the eigenvalues of M^-1 are [ChatGPT]:
    //  gamma2 = ( (a + c) \pm sqrt(square(a - c) + 4 * b * b) ) / (2 * det), with det = a * c - b * b.
    //  L2 stretch^2 = mean(gamma2) = (a + c ) / (2 * det).

    Precision stretch = (a + c) * scaling.s1;  // * .5f / _surface_area * (2 * D_TAU).
    if constexpr (use_anti_cruft) {
      // Anti-cruft : power 6 of the inverse L^infinity stretch.
      // Formula for \Gamma^2 on M^-1, as described in SIGGRAPH 2003 paper:
      // const Precision inv_gamma2 = ((a + c) + sqrt(square(a - c) + 4 * b * b)) / (2 * (a * c - b * b));
      // Simpler approximation that behaves even better:
      const Precision inv_gamma2 = 1.f / min(a, c);
      stretch += inv_gamma2 * inv_gamma2 * inv_gamma2 * scaling.s2;
    }
    return stretch * s_area;
  }

  // Measure the squared stretch from the surface mesh "s" to the spherical domain "d"; see naive_stretch().
  template <bool use_anti_cruft = true>
  [[nodiscard]] Precision naive_inverse_stretch(const Vec3<Precision>& pd0, const Vec3<Precision>& pd1,
                                                const Vec3<Precision>& pd2, const Vec3<Precision>& ps0,
                                                const Vec3<Precision>& ps1, const Vec3<Precision>& ps2,
                                                const StretchScaling& scaling) const {
    // Determine a local frame on the surface mesh triangle.
    const Vec3<Precision> s_e01 = ps1 - ps0, s_e02 = ps2 - ps0;
    const Precision s_x1 = mag(s_e01), recip_s_x1 = 1.f / (s_x1 + 1e-20f);

    const Precision s_x2 = dot(s_e02, s_e01) * recip_s_x1;
    const Precision s_y2 = sqrt(mag2(s_e02) - square(s_x2));

    const Vec3<Precision> d_e01 = pd1 - pd0, d_e02 = pd2 - pd0;
    const Vec3<Precision> dfds = d_e01 * recip_s_x1;
    const Vec3<Precision> dfdt = (d_e01 * (-s_x2 * recip_s_x1) + d_e02) / s_y2;
    const Precision a = mag2(dfds);
    const Precision c = mag2(dfdt);
    // const Precision b = dot(dfds, dfdt);

    Precision stretch = (a + c) * scaling.s3;  // * .5f / (2 * D_TAU) * _surface_area.
    // Anti-cruft, as in naive_stretch(): power 6 of the inverse L^infinity stretch.  Without it, the energy of a
    // spherical triangle vanishes as the triangle collapses, so a collapse lowers the objective.  On the tetra domain,
    // coarse-level triangles then collapsed to area ratios of 1e-7, with their vertices pinned at kernel boundaries.
    if constexpr (use_anti_cruft) {
      const Precision inv_gamma2 = 1.f / min(a, c);
      stretch += inv_gamma2 * inv_gamma2 * inv_gamma2 * scaling.s4;
    }
    const Precision d_area = spherical_triangle_area(pd0, pd1, pd2);
    return stretch * d_area;
  }

  // Measure the squared stretch from the spherical domain "d" to the surface mesh "s"; see naive_stretch().
  template <bool use_anti_cruft = true>
  [[nodiscard]] Precision accurate_stretch_for_spherical_triangle(const Vec3<Vec3<Precision>>& pd,
                                                                  const Vec3<Vec3<Precision>>& ps,
                                                                  const StretchScaling& scaling) const {
    if (0)
      return naive_stretch<use_anti_cruft>(pd[0], pd[1], pd[2], ps[0], ps[1], ps[2],
                                           scaling);  // "-no_perp_split" -> accordion effect.
    // Split the triangle to avoid the "accordion" effect (sliver spherical triangles not being penalized
    // because the area of the corresponding subtended linear triangle does not go to zero as it rotates).
    const Vec3<Precision> elen(mag2(pd[1] - pd[2]), mag2(pd[2] - pd[0]), mag2(pd[0] - pd[1]));
    // Index of vertex opposite to the longest spherical triangle arc.
    const int i = elen[0] > elen[1] ? (elen[0] > elen[2] ? 0 : 2) : (elen[1] > elen[2] ? 1 : 2);
    const int j = mod3(i + 1), k = mod3(i + 2);

    const Vec3<Precision> nor = fast_normalized(cross(pd[j], pd[k]));
    const Vec3<Precision> perp0 = pd[i] - nor * dot(nor, pd[i]);  // Projection of i on plane containing 0, j, k.
    const Vec3<Precision> perp = fast_normalized(perp0);          // Point on arc(j, k) closest to i.
    // (This could fail in the rare case that the spherical triangle is large (e.g. larger than an octant).

    // Matches https://chat.openai.com/share/98d692e1-b9dc-4c0c-9116-cf11811d66b4.
    const Vec3<Precision> dq = pd[j] - pd[k];
    const Precision dq2 = elen[i];  // == mag2(dq).
    const Precision dpdq = dot(perp, dq);
    const Precision tkj = (dpdq * dot(perp, pd[k]) - dot(dq, pd[k])) / (dq2 - square(dpdq));  // Not arc-length.
    const Vec3<Precision>& perp_d = perp;
    const Vec3<Precision> perp_s = ps[j] * tkj + ps[k] * (1.f - tkj);  // interp(ps[j], ps[k], float(tkj));
    Precision stretch1, stretch2;
    if (_options.optimize_inverse) {
      stretch1 = naive_inverse_stretch<use_anti_cruft>(perp_d, pd[i], pd[j], perp_s, ps[i], ps[j], scaling);
      stretch2 = naive_inverse_stretch<use_anti_cruft>(perp_d, pd[k], pd[i], perp_s, ps[k], ps[i], scaling);
    } else {
      stretch1 = naive_stretch<use_anti_cruft>(perp_d, pd[i], pd[j], perp_s, ps[i], ps[j], scaling);
      stretch2 = naive_stretch<use_anti_cruft>(perp_d, pd[k], pd[i], perp_s, ps[k], ps[i], scaling);
    }
    Precision total_stretch = stretch1 + stretch2;
    if (!std::isfinite(total_stretch)) {
      // If the foot of the perpendicular coincides with vertex j (tkj == 1) or k (tkj == 0), the corresponding
      // sub-triangle has zero area on both the domain and the surface, so it contributes nothing, but evaluating it
      // may divide 0 by 0.  The resulting infinity let a vertex jump along its sharp arc in every update iteration,
      // so that optimize_all() reached assertw(update_iter < 2000).  An exact coincidence arises in a spherical
      // triangle with two right angles, whose two longest arcs tie, as in the octaflat step of
      // create_spherical_param_bunny.sh, where a vertex lies on a sharp arc through a fixed octahedron vertex.
      if (tkj == 1.f) total_stretch = stretch2;
      if (tkj == 0.f) total_stretch = stretch1;
      if (!std::isfinite(total_stretch)) total_stretch = std::numeric_limits<Precision>::infinity();
    }
    return total_stretch;
  }

  // Returns the stretch of face f without the anti-cruft term, which is infinite for a degenerate surface triangle.
  [[nodiscard]] Precision stretch_for_face(int f) const {
    const Vec3<int> vertices = _pmi.face_vertices(f);
    const auto pd = transformed(vertices, [&](int v) { return _sphmap[v]; });
    const auto ps = transformed(_pmi.face_points(f), [&](const Point& p) { return convert<Precision>(p); });
    return accurate_stretch_for_spherical_triangle<false>(pd, ps, _scaling);
  }

  // *** Visualizer

  WFile* _visualizer{nullptr};  // (Never deleted if !_options.wait_on_visualizer.)
  int _visualizer_nsplits_since_end_frame{0};

  void create_visualizer() {
    my_setenv("G3D_TWOLIGHTS", "1");  // Exported environment variable; enables two-sided lighting in G3dOGL.
    string filename = "| G3dOGL -geom 1500x1500 -terse -hither 0.1 -st none -key CDe---";
    if (0) filename = "debug_output.txt";
    _visualizer = new WFile(filename);
#if defined(SIGPIPE)
    // Make writes to a closed pipe fail (setting the stream state) instead of killing the process.
    std::signal(SIGPIPE, SIG_IGN);
#endif
  }

  void initialize_visualizer() {
    if (!_visualizer) return;
    std::ostream& os = (*_visualizer)();
    // Viewer frame from unitsphere.s3d.
    os << "F 0  0.577347 0.577382 -0.577363  -0.707142 0.707087 0  0.408249 0.408274 0.816517"
          "  -19.0715 -19.0767 19.0628  0.0319575\n";
    GMesh gmesh = _pmi.extract_gmesh();
    for (Vertex gv : gmesh.vertices()) gmesh.set_point(gv, Point(convert<float>(_sphmap[gmesh.vertex_id(gv) - 1])));
    for (Face gf : gmesh.faces())
      for (Corner c : gmesh.corners(gf)) gmesh.set_string(c, nullptr);  // Remove normals.
    const Array<int> someface = _pmi.gather_someface();
    string str;
    for_int(v, _pmi._vertices.num()) {
      const Vector normal = average_normal_for_vertex(_pmi, v, someface[v]);
      gmesh.update_string(gmesh.id_vertex(v + 1), "normal", csform_vec(str, normal));
    }
    gmesh.write(os);
    check_ostream();
  }

  void update_visualizer_vertex_position(std::ostream& os, int v, const char* sinfo) const {
    const Point sph = convert<float>(_sphmap[v]);
    os << sform("MVertex %d %g %g %g%s\n", v + 1, sph[0], sph[1], sph[2], sinfo);
  }

  void update_visualizer_vsplit(int vs, int vt, int vl, int vr, int fnew) {
    if (!_visualizer) return;
    std::ostream& os = (*_visualizer)();
    assertx(vs >= 0 && vt >= 0 && vl >= 0 && vr >= -1 && fnew >= 0);
    os << "Vspl " << vs + 1 << " " << vl + 1 << " " << vr + 1 << " " << vt + 1 << "\n";
    os << "Face 0  " << vs + 1 << " " << vt + 1 << " " << vl + 1 << "\n";
    if (vr >= 0) os << "Face 0  " << vs + 1 << " " << vr + 1 << " " << vt + 1 << "\n";
    string str;
    const Vector normal = average_normal_for_vertex(_pmi, vt, fnew);
    const string sinfo = string(" {normal=") + csform_vec(str, normal) + "}";
    update_visualizer_vertex_position(os, vt, sinfo.c_str());
    for (const auto [vv, unused_ff] : _pmi.ccw_vertices(vt, fnew)) update_visualizer_vertex_position(os, vv, "");
    const int nf = fnew + 1;  // The number of faces just after this vertex split (even if reported later).
    const int nsplits_threshold = max(1, int((nf - 1000) * .03f));
    if (++_visualizer_nsplits_since_end_frame >= nsplits_threshold) {
      // Some alternative speedups as the mesh becomes fine would be to:
      // - Press "De" in the viewer to turn off the edges.
      // - Press "u" in the viewer to turn off rendering altogether.
      os << "f 0 0 0\n" << std::flush;
      _visualizer_nsplits_since_end_frame = 0;
    }
    check_ostream();
  }

  void update_visualizer_optimize_all() {
    if (!_visualizer) return;
    std::ostream& os = (*_visualizer)();
    for_int(v, _pmi._vertices.num()) update_visualizer_vertex_position(os, v, "");
    os << "f 0 0 0\n" << std::flush;
    check_ostream();
    _visualizer_nsplits_since_end_frame = 0;
  }

  void finalize_visualizer() {
    if (!_visualizer) return;
    std::ostream& os = (*_visualizer)();
    os << "f 0 0 0\n" << std::flush;
    os << "keys DeDC\n";           // Turn off edges; turn on display-list caching.
    os << "f 0 0 0\nkeys DCDC\n";  // Hack to get display-list caching to reset properly.
    os << "keys J\n";              // Start rotating.
    os << std::flush;
    if (_options.wait_on_visualizer) {
      delete std::exchange(_visualizer, nullptr);
    }
  }

  void check_ostream() {
    const std::ostream& os = (*_visualizer)();
    if (!os) {
      showf("Failed pipe write to visualizer; its window is likely closed.  Continuing non-interactively.\n");
      delete std::exchange(_visualizer, nullptr);
    }
  }
};

// ***

SphereMapper::SphereMapper(PMeshIter& pmi, Options options)
    : _impl(make_unique<SphereMapper::Implementation>(pmi, std::move(options))) {}

SphereMapper::~SphereMapper() = default;

void SphereMapper::show_parameters() const { _impl->show_parameters(); }

CArrayView<Point> SphereMapper::compute(CArrayView<Point> base_sphmap) { return _impl->compute(base_sphmap); }

void SphereMapper::show_total_stretch() { _impl->show_total_stretch(); }

Frame SphereMapper::frame_aligning_sphmap_to_surface_normals() const {
  return _impl->frame_aligning_sphmap_to_surface_normals();
}

}  // namespace hh
