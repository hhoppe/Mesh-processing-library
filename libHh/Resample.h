// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_RESAMPLE_H_
#define MESH_PROCESSING_LIBHH_RESAMPLE_H_

// Resize and resample grids, matrices, and images: resize(), resize_slices(), uniform_resize(), Resizer, Sampler,
// sample_domain(), resample(), transform(), etc.  The options are defined in ResampleOptions.h.
//
// The resize functions take the new dimensions and return the resized grid; those named *_to() instead write into an
// existing grid, whose dimensions determine the resizing.  Image.h and Video.h add overloads that preserve the image
// and video attributes, and scaled_dims() to obtain the new dimensions from a scaling factor.

#include "libHh/Array.h"
#include "libHh/DigitalFilter.h"
#include "libHh/Filter.h"
#include "libHh/Geometry.h"
#include "libHh/Grid.h"
#include "libHh/Matrix.h"
#include "libHh/MatrixOp.h"
#include "libHh/ParallelCoords.h"
#include "libHh/Pixel.h"
#include "libHh/ResampleOptions.h"
#include "libHh/SampleConvert.h"
#include "libHh/StridedArrayView.h"
#include "libHh/Vector4.h"

#if 0
#include "libHh/Timer.h"
#define HH_RESAMPLE_TIMER(name) HH_TIMER(name)
#elif !defined(HH_RESAMPLE_TIMER)
#define HH_RESAMPLE_TIMER(name)
#endif

namespace hh {

// Resize a grid to have new dimensions ndims, specialized to nearest sampling; works on arbitrary types T,
// even those that are non-interpolable.
template <int D, typename T>
[[nodiscard]] Grid<D, T> resize_nearest(CGridView<D, T> grid, const Vec<int, D>& ndims,
                                        Grid<D, T>&& gr = Grid<D, T>());

// Apply in place the digital filters of the kernels of the options that require one (e.g. cardinal3), so that the
// reconstruction with the kernels given by Filter::digital_filter_kernel() (e.g. bspline3) interpolates the grid;
// the values are assumed linear (the gamma is not applied).  Sampler does this automatically.
template <int D, typename T>
void apply_digital_filter(GridView<D, T> grid, const SamplingOptions<D>& options, const T* cval = nullptr);

// Resize a grid to have new dimensions ndims according to the resampling options (sample placement, kernels,
// boundary rules); cval is the constant value referenced by some boundary rules (e.g. "border").
template <int D, typename T>
[[nodiscard]] Grid<D, T> resize(CGridView<D, T> grid, const Vec<int, D>& ndims, const ResizeOptions<D>& options = {},
                                const T* cval = nullptr, Grid<D, T>&& gr = Grid<D, T>());

// Resize a grid into the existing grid out.  (To resize several grids of the same dimensions, use a Resizer.)
template <int D, typename T>
void resize_to(CGridView<D, T> grid, const ResizeOptions<D>& options, const std::type_identity_t<T>* cval,
               GridView<D, T> out);

// Resize each slice grid[i] (e.g., each frame of a video) to dimensions ndims, computing the kernel weights only once.
template <int D, typename T>
[[nodiscard]] Grid<D, T> resize_slices(CGridView<D, T> grid, const Vec<int, D - 1>& ndims,
                                       const ResizeOptions<D - 1>& options = {},
                                       const std::type_identity_t<T>* cval = nullptr);

// Resize each slice grid[i] into the existing slice out[i].  The computation is parallelized either over the slices or
// within each slice, depending on their number and size.
template <int D, typename T>
void resize_slices_to(CGridView<D, T> grid, const ResizeOptions<D - 1>& options, const std::type_identity_t<T>* cval,
                      GridView<D, T> out);

// Evaluate the reconstruction at point p of grid g, where samples lie at integers ([0, dim(0) - 1], ...).
template <int D, typename T>
[[nodiscard]] T sample_grid(CGridView<D, T> g, const Vec<float, D>& p, const SamplingOptions<D>& options = {},
                            const T* cval = nullptr);

// Evaluate the reconstruction at point p of grid g, whose domain is [0, 1]^D with the samples placed according to
// options.gridtype (dual: (i + .5) / dim(d); primal: i / (dim(d) - 1)).
template <int D, typename T>
[[nodiscard]] T sample_domain(CGridView<D, T> g, const Vec<float, D>& p, const SamplingOptions<D>& options = {},
                              const T* cval = nullptr);

enum class ObjectFit { contain, cover };  // As in CSS: fit the source within the destination, or cover it.

// Resize a grid to dimensions ndims with the same scaling in every dimension (preserving the aspect ratio), like
// CSS object-fit; options.scale and options.translate must be their defaults, and the boundary rule "auto" means
// "natural" here (cval, or T{} if null, outside the source domain).
template <int D, typename T>
[[nodiscard]] Grid<D, T> uniform_resize(CGridView<D, T> grid, const Vec<int, D>& ndims, ObjectFit object_fit,
                                        ResizeOptions<D> options = {}, const T* cval = nullptr);

// A grid prepared for reconstruction at arbitrary points with the kernels, boundary rules, and sample placement of
// the options: the coefficients (the grid after the digital filter when the kernel requires one) are computed once
// and the reconstruction is evaluated many times.  The grid must outlive the Sampler unless it is copied.
template <int D, typename T> class Sampler : noncopyable {
 public:
  using F = sample_float_t<T>;  // The type of the coefficients and of the reconstruction (T for floating types).
  explicit Sampler(CGridView<D, T> grid, const SamplingOptions<D>& options = {}, const T* cval = nullptr);
  Sampler(Sampler&& rhs) noexcept;
  // Reconstruct the value at point p of the unit domain [0, 1]^D (integer samples are encoded with the gamma).
  [[nodiscard]] T operator()(const Vec<float, D>& p) const { return encode_value<T>(*_gamma, linear(p)); }
  // Reconstruct the value at point p in grid coordinates (the samples lie at the integers).
  [[nodiscard]] T at_grid(const Vec<float, D>& p) const { return encode_value<T>(*_gamma, linear_at_grid(p)); }
  // Reconstruct the linear (decoded) value at point p of the unit domain, or at grid coordinates.
  [[nodiscard]] F linear(const Vec<float, D>& p) const;
  [[nodiscard]] F linear_at_grid(const Vec<float, D>& x) const;
  // Reconstruct the value at point p of the unit domain, where `spacing` is the distance between neighboring
  // reconstruction points in each dimension (antialiasing the transition to cval of the rules that override the
  // value outside the domain) and `override_exterior` false disables those rules (see resample()).
  [[nodiscard]] T evaluate(const Vec<float, D>& p, const Vec<float, D>& spacing, bool override_exterior) const;
  [[nodiscard]] CGridView<D, F> coefficients() const { return _coefficients; }

 private:
  Grid<D, F> _owned;  // The coefficients when they differ from the grid.
  CGridView<D, F> _coefficients;
  const Gamma* _gamma;
  Vec<Gridtype, D> _gridtypes;
  Vec<const Boundary*, D> _boundaries;
  Vec<KernelFunc, D> _funcs;  // The kernels evaluated after the digital filter.
  Vec<float, D> _radii;
  F _cval{};
  [[nodiscard]] F evaluate_linear(const Vec<float, D>& p0, const Vec<float, D>& spacing, bool override_exterior) const;
  [[nodiscard]] F evaluate_grid(const Vec<float, D>& x, const Vec<float, D>& p, const Vec<float, D>& spacing,
                                bool override_exterior) const;
};

// Reconstruct the grid at the unit-domain points `coords`, producing a grid of the dimensions of `coords`.
template <int Dout, int D, typename T>
[[nodiscard]] Grid<Dout, T> resample(CGridView<D, T> grid, CGridView<Dout, Vec<float, D>> coords,
                                     const SamplingOptions<D>& options = {}, const T* cval = nullptr);

// The precomputed kernel weights for resizing grids of dimensions dims to dimensions ndims according to options.
// The rows whose kernel window lies inside the grid keep dense weights; the other rows have their taps folded by the
// boundary rule into interior samples (and the constant value cval).  One Resizer serves any number of grids.
template <int D> class Resizer {
 public:
  Resizer(const Vec<int, D>& dims, const Vec<int, D>& ndims, const ResizeOptions<D>& options);
  [[nodiscard]] const Vec<int, D>& dims() const { return _dims; }
  [[nodiscard]] const Vec<int, D>& ndims() const { return _ndims; }
  [[nodiscard]] const Vec<int, D>& dim_order() const { return _dim_order; }
  [[nodiscard]] const Filter& filter(int d) const { return *_plan[d].filter; }
  [[nodiscard]] const Boundary& boundary(int d) const { return *_plan[d].boundary; }
  [[nodiscard]] const Gamma& gamma() const { return *_gamma; }
  // Resize a grid of dimensions dims() into a grid of dimensions ndims(); cval is the constant value referenced by
  // some boundary rules (e.g. "border").  Integer samples (e.g. Pixel) are decoded with the gamma, filtered in
  // sample_float_t<T>, and encoded back with rounding and clamping; an all-impulse resize gathers them unchanged.
  template <typename T>
  [[nodiscard]] Grid<D, T> apply(CGridView<D, T> grid, const T* cval = nullptr, Grid<D, T>&& gr = Grid<D, T>()) const;
  // Resize into an existing grid of dimensions ndims().
  template <typename T> void apply_to(CGridView<D, T> grid, const T* cval, GridView<D, T> out) const;
  // Resize a grid of linear (decoded) floating-point values; cval is likewise decoded.
  template <typename F>
  [[nodiscard]] Grid<D, F> apply_linear(CGridView<D, F> grid, const F* cval = nullptr,
                                        Grid<D, F>&& gr = Grid<D, F>()) const;
  // The taps of output sample i along dimension d.  For an interior row, `indices` is empty and the taps are the
  // contiguous source samples [index0, index0 + weights.num()).  Otherwise `indices` gives the source index of each
  // tap, possibly repeating an index, where -1 denotes cval (whose total weight is cval_weight).
  struct Row {
    int index0;
    CArrayView<int> indices;
    CArrayView<float> weights;
    float cval_weight;
  };
  [[nodiscard]] Row row(int d, int i) const;

 private:
  // The precomputed kernel weights of one dimension.
  struct Dim {
    const Filter* filter{nullptr};      // The resolved kernel (the prefilter when minifying).
    const Boundary* boundary{nullptr};  // The resolved boundary rule.
    Gridtype src_gridtype{Gridtype::dual}, dst_gridtype{Gridtype::dual};
    bool identity{false};  // Same size and interpolating kernel: the dimension is copied.
    bool is_minification{false};
    Array<int> index0;           // [nx] First source index of each row's window of nk dense weights.
    Matrix<float> weights;       // [nx][nk] The dense weights, used directly by the interior rows.
    int ioutmin{0}, ioutmax{0};  // The rows [ioutmin, ioutmax) are interior: their windows lie inside the grid.
    // The folded rows: the taps j in [row_begin[x], row_begin[x + 1]) of row x have source index col[j] (or -1 for
    // the constant value cval) and weight val[j], in the order of the window so that sums match the dense rows.
    Array<int> row_begin;  // [nx + 1]
    Array<int> col;
    Array<float> val;
  };
  Vec<int, D> _dims, _ndims, _dim_order;
  const Gamma* _gamma;
  Vec<Dim, D> _plan;
  bool _is_plain_dual{true};  // Dual samples, unit scale, and zero translation in every dimension.
  bool _all_impulse{false};
  bool _all_identity{false};    // Every dimension is copied, so the samples are copied without any conversion.
  bool _all_preprocess{false};  // All kernels are "preprocess": only the digital filter is applied.
  bool _all_bspline3{false};    // All kernels are "bspline3": the value range is expanded afterwards.
  [[nodiscard]] SamplingOptions<D> sampling_options() const;  // The resolved kernels and rules per dimension.
  // Compute the rows of kernel weights for resizing cx samples to nx samples along one dimension.
  static void compute_dim(Dim& rd, int cx, int nx, Gridtype src_gridtype, Gridtype dst_gridtype, double scale,
                          double translate);
  // Resample dimension d of the grid using the precomputed rows of weights.
  template <typename T>
  [[nodiscard]] static Grid<D, T> evaluate_rows(CGridView<D, T> grid, int d, const Dim& rd, const T* cval);
  // Gather the nearest samples along dimension d (the rows of an impulse kernel have a single tap each).
  template <typename T>
  [[nodiscard]] static Grid<D, T> gather_rows(CGridView<D, T> grid, int d, const Dim& rd, const T* cval);
};

// Compute a new matrix nm by transforming input matrix m according to frame,
//  where frame maps from destination pixel (y, x, 0) to source pixel (y, x, 0);
//  both have domain [-0.5, +0.5]^2 (even if rectangular in pixel dimensions).
// The boundary rules of a minification (the approximate antialiasing path) must be the extensions reflect, wrap,
// clamp, or border.
template <typename T>
void transform(CMatrixView<T> m, const Frame& frame, const SamplingOptions<2>& options, MatrixView<T> nm,
               const T* cval = nullptr);

//----------------------------------------------------------------------------

namespace details {

// Apply the digital filter (inverse convolution) of a generalized kernel along dimension d, in place.
template <int D, typename T>
void inverse_convolution_d(GridView<D, T> grid, const Filter& filter, const Boundary& boundary, Gridtype gridtype,
                           int d, const T* cval) {
  HH_RESAMPLE_TIMER("__inv_convol");
  const Vec<int, D>& dims = grid.dims();
  const int cx = dims[d];
  const DigitalFilter& digital_filter = DigitalFilter::get(filter, boundary, gridtype, cx);
  const size_t stride = grid_stride(dims, d);
  const Vec<int, D> rows = dims.with(d, 1);
  // TODO: Always process a coherent swath of the last dimension together for better cache performance.
  parallel_for_coords(rows, [&](const Vec<int, D>& urow) {
    digital_filter.solve(StridedArrayView<T>(&grid[urow], cx, stride), cval);
  });
}

// True for the sample types whose value range [0, 1] the "preprocess" and "bspline3" kernels shrink and expand.
template <typename T> constexpr bool has_value_range = std::is_arithmetic_v<T> || std::is_same_v<T, Vector4>;

// The factor by which the "bspline3" kernel (the cubic B-spline evaluated after the "preprocess" digital filter)
// expands the value range, and by which the "preprocess" filter shrinks it.
inline float expand_value_range() {
  // Note: IMAGE_EXPAND_VALUE_RANGE would be 2. to get a range [-.5, 1.5].
  // The lower factor of 1.5 was found empirically to yield the best results; see ~/prevproj/2011/vtfilter/Notes.txt.
  static const float k_expand_value_range = getenv_float("IMAGE_EXPAND_VALUE_RANGE", 1.5f, true);
  return assertx(k_expand_value_range);
}

// The "preprocess" kernels: apply the digital filter of the cubic B-spline to the grid, shrink the value range, and
// optimize the coefficients so that the reconstruction stays within [0, 1].
template <int D, typename T>
Grid<D, T> resize_preprocess(CGridView<D, T> grid, const SamplingOptions<D>& options, Grid<D, T>&& gr) {
  const Vec<int, D>& dims = grid.dims();
  const float expand_value_range = 1.f / details::expand_value_range();
  const bool no_constrained_optimization = getenv_bool("IMAGE_NO_CONSTRAINED_OPTIMIZATION");
  Grid<D, T> ogrid;
  if (!no_constrained_optimization) ogrid = grid;  // A backup of the original grid.
  gr = grid;                                       // A no-op if gr.data() == grid.data().
  apply_digital_filter(GridView<D, T>(gr), options);
  for (T& e : gr) e = T{.5f} + (e - T{.5f}) * expand_value_range;  // Shrink the range.
  if (!no_constrained_optimization) {
    // Slow implementation: no parallelism, no fast interior, no precomputed grid of weights.
    Vec<Extension, D> extensions;
    for_int(d, D) extensions[d] =
        parse_extension(options.boundary[d]->is_auto() ? "reflect" : options.boundary[d]->name());
    for (T& e : ogrid) e = T{.5f} + (e - T{.5f}) * expand_value_range;
    for (T& e : gr) e = general_clamp(e, T{0.f}, T{1.f});
    for_int(iter, 5) {  // 10 Gauss-Seidel iterations are a tiny bit better; 100 are no different.
      for (const auto& u : range(dims)) {
        // if (gr[u] == 0.f || gr[u] == 1.f) continue;  // Constrained forever at limit, if T is scalar.
        T newv = ogrid[u];
        float wcenter = 0.f;
        for (const auto& ud : range(ntimes<D>(-1), ntimes<D>(+2))) {  // [-1, 0, +1]^D
          Vec<int, D> uu = u + ud;
          assertx(gr.map_inside(uu, extensions));
          float w = 1.f;
          for_int(d, D) w *= (ud[d] == 0 ? (4.f / 6.f) : (1.f / 6.f));
          if (uu == u) {
            wcenter += w;
          } else {
            newv -= w * gr[uu];
          }
        }
        gr[u] = general_clamp(newv / wcenter, T{0.f}, T{1.f});
      }
    }
  }
  return std::move(gr);
}

// Magnify by a factor of two by replicating each pixel; equivalent to resizing with the "box" or "impulse" kernel.
inline void replicate_pixels(CMatrixView<Pixel> matrixp, MatrixView<Pixel> nmatrixp) {
  const int cx = matrixp.xsize();
  parallel_for(range(nmatrixp.ysize()), [&](const int y) {
    // for_int(x, nx) nmatrixp(y, x) = matrixp(y / 2, x / 2);
    Pixel* __restrict an = nmatrixp[y].data();
    const Pixel* __restrict ao = matrixp[y / 2].data();
    for_int(x, cx) {
      *an++ = *ao;
      *an++ = *ao++;
    }
  });
}

// Minify by integer factors by averaging blocks of pixels in integer arithmetic; equivalent (up to the rounding of
// ties) to resizing with the "box" kernel.
inline void average_pixel_blocks(CMatrixView<Pixel> matrixp, MatrixView<Pixel> nmatrixp) {
  if (nmatrixp.dims() * 2 == matrixp.dims()) {
    constexpr int DS = 2, DS2 = square(DS);
    const int nx = nmatrixp.xsize();
    parallel_for(range(nmatrixp.ysize()), [&](const int y) {
      Pixel* __restrict an = nmatrixp[y].data();
      const Pixel* __restrict ao0 = matrixp[y * DS + 0].data();
      const Pixel* __restrict ao1 = matrixp[y * DS + 1].data();
      for_int(x, nx) {
        for_int(z, 4) {
          an[0][z] = narrow_cast<uint8_t>((ao0[0][z] + ao0[1][z] + ao1[0][z] + ao1[1][z] + (DS2 / 2)) / DS2);
        }
        an += 1, ao0 += DS, ao1 += DS;  // OPT:DS == 2
      }
    });
    return;
  }
  if (nmatrixp.dims() * 4 == matrixp.dims()) {
    constexpr int DS = 4, DS2 = square(DS);
    const int nx = nmatrixp.xsize();
    parallel_for(range(nmatrixp.ysize()), [&](const int y) {
      Pixel* __restrict an = nmatrixp[y].data();
      const Pixel* __restrict ao0 = matrixp[y * DS + 0].data();
      const Pixel* __restrict ao1 = matrixp[y * DS + 1].data();
      const Pixel* __restrict ao2 = matrixp[y * DS + 2].data();
      const Pixel* __restrict ao3 = matrixp[y * DS + 3].data();
      for_int(x, nx) {
        for_int(z, 4) {
          an[0][z] = narrow_cast<uint8_t>((ao0[0][z] + ao0[1][z] + ao0[2][z] + ao0[3][z] + ao1[0][z] + ao1[1][z] +
                                           ao1[2][z] + ao1[3][z] + ao2[0][z] + ao2[1][z] + ao2[2][z] + ao2[3][z] +
                                           ao3[0][z] + ao3[1][z] + ao3[2][z] + ao3[3][z] + (DS2 / 2)) /
                                          DS2);
        }
        an += 1, ao0 += DS, ao1 += DS, ao2 += DS, ao3 += DS;  // OPT:DS == 4
      }
    });
    return;
  }
  const Vec2<int> Dyx = matrixp.dims() / nmatrixp.dims();
  const int Dyx2 = Dyx[0] * Dyx[1], nx = nmatrixp.xsize();
  parallel_for(range(nmatrixp.ysize()), [&](const int y) {
    for_int(x, nx) {
      Vec4<int> sums = ntimes<4>(Dyx2 / 2);
      for_int(dy, Dyx[0]) {
        auto matrixpy = matrixp[y * Dyx[0] + dy];
        for_int(dx, Dyx[1]) for_int(z, 4) sums[z] += matrixpy[x * Dyx[1] + dx][z];  // OPT:Dyx
      }
      // for_int(z, 4) nmatrixp[y, x][z] = narrow_cast<uint8_t>(sums[z] / Dyx2);
      auto& nmatrixpyx = nmatrixp[y, x];
      for_int(z, 4) nmatrixpyx[z] = narrow_cast<uint8_t>(sums[z] / Dyx2);
    }
  });
}

// The convenience functions sample_grid() and sample_domain() build a transient Sampler, so they assert that the
// kernels need no digital filter (which would be applied to the whole grid at every call); construct a Sampler
// explicitly for those kernels.
template <int D> void assert_no_digital_filter(const SamplingOptions<D>& options) {
  for_int(d, D) assertx(!options.filter[d]->requires_digital_filter());
}

}  // namespace details

template <int D, typename T>
void apply_digital_filter(GridView<D, T> grid, const SamplingOptions<D>& options, const T* cval) {
  static const Boundary& k_reflect = Boundary::get("reflect");
  for_int(d, D) {
    const Filter& filter = *options.filter[d];
    if (!filter.requires_digital_filter()) continue;
    const Boundary& boundary = options.boundary[d]->is_auto() ? k_reflect : *options.boundary[d];
    details::inverse_convolution_d(grid, filter, boundary, options.gridtype[d], d, cval);
  }
}

template <int D, typename T>
Grid<D, T> resize_nearest(CGridView<D, T> grid, const Vec<int, D>& ndims, Grid<D, T>&& gr) {
  HH_RESAMPLE_TIMER("__resize_nearest");
  if (!product(ndims)) {
    gr.init(ndims);
    return std::move(gr);
  }
  const Vec<int, D> dims = grid.dims();
  if (ndims == dims) {
    gr = grid;
    return std::move(gr);
  }
  Grid<D, T> ngrid(ndims);
  Vec<Array<int>, D> maps;
  if constexpr (D > 1) {
    for_int(d, D) {
      Array<int>& map = maps[d];
      map.init(ndims[d]);
      for_int(i, ndims[d]) {
        map[i] = int((i + .5f) / ndims[d] * dims[d] - 1e-4f);
        ASSERTX(map[i] >= 0 && map[i] < dims[d]);
      }
    }
  }
  if constexpr (D == 1) {
    ASSERTX(maps[0].empty());
    parallel_for({.cycles_per_elem = 3}, range(ndims[0]), [&](const int i) {
      const int ii = int((i + .5f) / ndims[0] * dims[0] - 1e-4f);
      ngrid[i] = grid[ii];
    });
  } else if constexpr (D == 2) {
    parallel_for({.cycles_per_elem = uint64_t(ndims[1]) * 3}, range(ndims[0]), [&](const int y) {
      const int yy = maps[0][y];
      for_int(x, ndims[1]) ngrid[y, x] = grid[yy, maps[1][x]];
    });
  } else if constexpr (D == 3) {
    parallel_for({.cycles_per_elem = uint64_t(ndims[1] * ndims[2]) * 3}, range(ndims[0]), [&](const int z) {
      const int zz = maps[0][z];
      for_int(y, ndims[1]) {
        const int yy = maps[1][y];
        for_int(x, ndims[2]) ngrid[z, y, x] = grid[zz, yy, maps[2][x]];
      }
    });
  } else {
    const auto func = [&](const Vec<int, D>& u) {
      Vec<int, D> uu;
      for_int(d, D) uu[d] = maps[d][u[d]];
      ngrid[u] = grid[uu];
    };
    parallel_for_coords({.cycles_per_elem = 20}, ndims, func);
  }
  return ngrid;
}

template <int D>
void Resizer<D>::compute_dim(Dim& rd, int cx, int nx, Gridtype src_gridtype, Gridtype dst_gridtype, double scale,
                             double translate) {
  const Filter& filter = *rd.filter;
  const Boundary& boundary = *rd.boundary;
  const bool src_dual = src_gridtype == Gridtype::dual, dst_dual = dst_gridtype == Gridtype::dual;
  assertx(cx >= (src_dual ? 1 : 2) && nx >= (dst_dual ? 1 : 2));
  const double scaling = (dst_dual ? nx : nx - 1.) / (src_dual ? cx : cx - 1.) * scale;
  const bool is_impulse = filter.is_impulse(), is_trapezoid = filter.is_trapezoid();
  const KernelFunc kernel_func = is_impulse || is_trapezoid ? nullptr : filter.func();
  // The trapezoid has value 1 for |x| <= 1 - radius and decreases linearly to 0 at |x| = radius (always .5 at .5).
  const double radius = is_trapezoid ? .5 + .5 * min(scaling, 1. / scaling) : filter.radius();
  const auto kernel = [&](double v) {
    return is_trapezoid ? clamp((.5 + .25 / (radius - .5)) - (.5 / (radius - .5)) * abs(v), 0., 1.) : kernel_func(v);
  };
  // (The tolerance avoids an extra zero-weight tap when the ratio is an integer up to floating-point error.)
  const int nk = is_impulse ? 1 : int(ceil((rd.is_minification ? radius * 2. / scaling : radius * 2.) - 1e-6));
  // The distance in the source domain between consecutive destination samples (for antialiased boundaries);
  // a single destination sample gets a hard cutoff instead, as in resampler.
  const double spacing = nx >= 2 ? (dst_dual ? 1. / nx : 1. / (nx - 1)) / scale : 0.;
  const bool nkodd = (nk % 2) > 0;
  rd.index0.init(nx);
  rd.weights.init(nx, nk);
  rd.row_begin.init(nx + 1);
  rd.col.clear();
  rd.val.clear();
  Array<bool> interior(nx);
  Array<int> indices;
  Array<float> folded;
  const auto src_position_of = [&](int x) {
    const double dst_position = dst_dual ? (x + .5) / nx : double(x) / (nx - 1);  // In the unit domain.
    return boundary.remap_coordinate((dst_position - translate) / scale);
  };
  // As in resampler, the rules that override the value outside the unit domain do so (with an antialiased
  // transition) only if some destination sample maps outside the domain; otherwise they pass the domain center.
  bool any_outside = false;
  for_int(x, nx) {
    const double src_position = src_position_of(x);
    if (src_position < 0. || src_position > 1.) any_outside = true;
  }
  for_int(x, nx) {
    const double src_position = src_position_of(x);
    const double src_index =
        src_dual ? src_position * cx - .5 : src_position * (cx - 1);  // Source sample coordinates.
    const double wf = floor(src_index + (nkodd ? .5 : 0.));
    const int index0 = int(wf) - ((nk - 1) / 2);
    rd.index0[x] = index0;
    double sum = 0.;
    for_int(k, nk) {
      const double w0 = double(index0 + k);
      const double v = is_impulse            ? 1.
                       : !rd.is_minification ? kernel(src_index - w0)
                                             : kernel((src_index - w0) * scaling) * scaling;
      rd.weights[x, k] = float(v);
      sum += v;
    }
    rd.weights[x] /= float(sum);
    rd.row_begin[x] = rd.col.num();
    indices.clear();
    folded.clear();
    boundary.fold(index0, rd.weights[x], cx, src_gridtype, any_outside ? src_position : .5, spacing, indices, folded);
    rd.col.push_array(indices);
    rd.val.push_array(folded);
    // The row is interior if its window lies inside the grid and the rule left its taps unchanged.
    interior[x] = index0 >= 0 && index0 + nk <= cx && indices.num() == nk;
    for_int(k, nk) {
      if (interior[x] && (indices[k] != index0 + k || folded[k] != rd.weights[x, k])) interior[x] = false;
    }
  }
  rd.row_begin[nx] = rd.col.num();
  rd.ioutmin = 0;
  while (rd.ioutmin < nx && !interior[rd.ioutmin]) rd.ioutmin++;
  rd.ioutmax = nx;
  while (rd.ioutmax > rd.ioutmin && !interior[rd.ioutmax - 1]) rd.ioutmax--;
  for_intL(x, rd.ioutmin, rd.ioutmax) {
    if (!interior[x]) {  // E.g. "tile" remaps coordinates non-monotonically: all rows use their folded taps.
      rd.ioutmin = rd.ioutmax = 0;
      break;
    }
  }
}

template <int D>
template <typename T>
Grid<D, T> Resizer<D>::evaluate_rows(CGridView<D, T> grid, int d, const Dim& rd, const T* cval) {
  HH_RESAMPLE_TIMER("__evaluate");
  static_assert(std::is_trivially_default_constructible_v<T>);
  const Vec<int, D>& dims = grid.dims();
  const int nx = rd.index0.num();
  const int nk = rd.weights.xsize();
  const Vec<int, D> ndims = dims.with(d, nx);
  Grid<D, T> ngrid(ndims);
  const size_t stride = grid_stride(dims, d);
  assertx(stride == grid_stride(ndims, d));  // Same stride in the new grid (other dims unchanged).
  const CArrayView<int> ar_pixelindex0 = rd.index0;
  const CMatrixView<float> mat_weights = rd.weights;
  const auto func = [&](const Vec<int, D>& u) {  // A row evaluated through its folded taps.
    const int x = u[d];
    T v{};
    for_intL(j, rd.row_begin[x], rd.row_begin[x + 1]) {
      const int i = rd.col[j];
      v += rd.val[j] * (i >= 0 ? grid[u.with(d, i)] : *cval);
    }
    ngrid[u] = v;
  };
  const auto func_interior = [&](const Vec<int, D>& u) {
    const int x = u[d];
    const Vec<int, D> u0 = u.with(d, ar_pixelindex0[x]);
    const size_t i0 = ravel_index(dims, u0);
    T v{};
    const float* mat_weights_x = mat_weights[x].data();
    const T* grid_i0 = grid.data() + i0;
    for_int(k, nk) v += mat_weights_x[k] * grid_i0[k * stride];
    ngrid[u] = v;
  };
  // TODO: Use 2D tiling approach so that both grid and mat_weights fit in cache for wide grids.
  if (ngrid.size() * 20 < k_parallel_thresh) {
    for_coords(ndims, func);
  } else {
    // Timing test using:
    // Filterimage ~/data/image/lake.png -tile 10 10 -scaleu 2 | vv
    // Filterimage ~/data/image/lake.png -tile 4 4 -info $(printf -- '-scaleu 2 -scaleu .5 %.0s' {1..10}) | vv
    for_coordsL(ntimes<D>(0).with(d, 0), ndims.with(d, rd.ioutmin), func);
    parallel_for_coordsL(ntimes<D>(0).with(d, rd.ioutmin), ndims.with(d, rd.ioutmax), func_interior);
    for_coordsL(ntimes<D>(0).with(d, rd.ioutmax), ndims.with(d, nx), func);
  }
  return ngrid;
}

template <int D>
Resizer<D>::Resizer(const Vec<int, D>& dims, const Vec<int, D>& ndims, const ResizeOptions<D>& options)
    : _dims(dims), _ndims(ndims), _gamma(options.gamma.ptr) {
  const PerDim<Gridtype, D>& dst_gridtype = options.dst_gridtype ? *options.dst_gridtype : options.gridtype;
  int npreprocess = 0, nbspline3 = 0;
  for_int(d, D) {
    Dim& rd = _plan[d];
    const int cx = dims[d], nx = ndims[d];
    const Gridtype src_gridtype = options.gridtype[d];
    const double src_in_samples = src_gridtype == Gridtype::dual ? cx : cx - 1.;
    const double dst_in_samples = dst_gridtype[d] == Gridtype::dual ? nx : nx - 1.;
    const double scaling = dst_in_samples / src_in_samples * options.scale[d];
    rd.is_minification = scaling < 1.;
    rd.filter =
        rd.is_minification && !options.prefilter[d]->is_auto() ? options.prefilter[d].ptr : options.filter[d].ptr;
    rd.boundary = options.boundary[d]->is_auto() ? &Boundary::get(rd.is_minification ? "clamp" : "reflect")
                                                 : options.boundary[d].ptr;
    rd.src_gridtype = src_gridtype, rd.dst_gridtype = dst_gridtype[d];
    if (src_gridtype != Gridtype::dual || dst_gridtype[d] != Gridtype::dual || options.scale[d] != 1. ||
        options.translate[d] != 0.)
      _is_plain_dual = false;
    if (rd.filter->is_preprocess()) npreprocess++;
    if (rd.filter->name() == "bspline3") nbspline3++;
    rd.identity = nx == cx && rd.filter->is_interpolating() && options.scale[d] == 1. && options.translate[d] == 0. &&
                  src_gridtype == dst_gridtype[d];
    if (rd.identity || rd.filter->is_preprocess()) continue;
    compute_dim(rd, cx, nx, src_gridtype, dst_gridtype[d], options.scale[d], options.translate[d]);
  }
  assertx(npreprocess == 0 || npreprocess == D);
  _all_preprocess = npreprocess == D;
  _all_impulse = ranges::all_of(_plan, [](const Dim& rd) { return rd.filter->is_impulse(); });
  _all_identity = ranges::all_of(_plan, [](const Dim& rd) { return rd.identity; });
  if (_all_preprocess) assertx(ndims == dims);
  assertx(nbspline3 == 0 || nbspline3 == D);
  _all_bspline3 = nbspline3 == D;
  if (options.dim_order) {
    _dim_order = *options.dim_order;
    Vec<int, D> sorted = _dim_order;
    sort(sorted);
    for_int(d, D) assertx(sorted[d] == d);  // A permutation of the dimensions.
  } else {
    struct Tup {
      int dim;
      float scaling;
    };
    Array<Tup> ar;
    for_int(d, D) ar.push(Tup{d, float(ndims[d]) / assertx(dims[d])});
    // Sort dimensions for quickest domain size reduction (or slowest domain size increase).
    // However, operating on last dimension is most efficient due to memory layout.
    // Therefore, if identical downsampling on multiple dimensions, we prefer to do last dimension first.
    // And,       if identical upsampling   on multiple dimensions, we prefer to do last dimension last.
    const auto by_quickest_size_reduction = [](const Tup& t1, const Tup& t2) {
      Vec2<Tup> tups(t1, t2);
      for (Tup& t : tups) {
        if (1 && t.dim == D - 1) {
          const float adjust = 2.f;
          if (t.scaling < 1.f) t.scaling /= adjust;  // Encourage earlier minification of the last dimension.
          if (t.scaling > 1.f) t.scaling *= adjust;  // Encourage later magnification of last dimension.
        }
      }
      return tups[0].scaling < tups[1].scaling;
    };
    sort(ar, by_quickest_size_reduction);
    for_int(i, D) _dim_order[i] = ar[i].dim;
  }
}

template <int D> SamplingOptions<D> Resizer<D>::sampling_options() const {
  SamplingOptions<D> options;
  for_int(d, D) {
    options.gridtype[d] = _plan[d].src_gridtype;
    options.filter[d] = FilterRef(*_plan[d].filter);
    options.boundary[d] = BoundaryRef(*_plan[d].boundary);
  }
  return options;
}

template <int D> Resizer<D>::Row Resizer<D>::row(int d, int i) const {
  const Dim& rd = _plan[d];
  assertx(!rd.identity && !rd.filter->is_preprocess());
  if (i >= rd.ioutmin && i < rd.ioutmax) return Row{rd.index0[i], CArrayView<int>(nullptr, 0), rd.weights[i], 0.f};
  const int j0 = rd.row_begin[i], j1 = rd.row_begin[i + 1];
  float cval_weight = 0.f;
  for_intL(j, j0, j1) {
    if (rd.col[j] < 0) cval_weight += rd.val[j];
  }
  return Row{rd.index0[i], rd.col.slice(j0, j1), rd.val.slice(j0, j1), cval_weight};
}

template <int D>
template <typename T>
Grid<D, T> Resizer<D>::gather_rows(CGridView<D, T> grid, int d, const Dim& rd, const T* cval) {
  const Vec<int, D> ndims = grid.dims().with(d, rd.index0.num());
  Grid<D, T> ngrid(ndims);
  parallel_for_coords({.cycles_per_elem = 10}, ndims, [&](const Vec<int, D>& u) {
    const int x = u[d];
    assertx(rd.row_begin[x + 1] - rd.row_begin[x] == 1);
    const int i = rd.col[rd.row_begin[x]];
    ngrid[u] = i >= 0 ? grid[u.with(d, i)] : *assertx(cval);
  });
  return ngrid;
}

template <int D>
template <typename T>
Grid<D, T> Resizer<D>::apply(CGridView<D, T> grid, const T* cval, Grid<D, T>&& gr) const {
  HH_RESAMPLE_TIMER("__resize");
  assertx(grid.dims() == _dims);
  for_int(d, D) {
    if (_plan[d].boundary->uses_cval()) assertx(cval);
  }
  if (_all_identity) {
    gr = grid;  // (A no-op if gr.data() == grid.data().)
    return std::move(gr);
  }
  if (_all_impulse) {  // Gather the nearest samples without any conversion (exact for any sample type).
    CGridView<D, T> gridref(grid);
    for (const int d : _dim_order) {
      if (_plan[d].identity) {
        gr = gridref;
      } else {
        gr = gather_rows(gridref, d, _plan[d], cval);
      }
      gridref.reinit(gr);
    }
    return std::move(gr);
  }
  if constexpr (is_integer_sample_v<T>) {
    Grid<D, T> result(_ndims);
    apply_to(grid, cval, result);
    return result;
  } else {
    if (_gamma->is_identity()) return apply_linear(grid, cval, std::move(gr));
    const T fcval = cval ? decode_value(*_gamma, *cval) : T{};
    Grid<D, T> fgrid = decode(*_gamma, grid);
    fgrid = apply_linear(CGridView<D, T>(fgrid), cval ? &fcval : nullptr, std::move(fgrid));
    encode<D, T>(*_gamma, fgrid, fgrid);
    return fgrid;
  }
}

template <int D>
template <typename T>
void Resizer<D>::apply_to(CGridView<D, T> grid, const T* cval, GridView<D, T> out) const {
  assertx(grid.dims() == _dims && out.dims() == _ndims);
  if (_all_identity) {
    out.assign(grid);
    return;
  }
  if constexpr (D == 2 && std::is_same_v<T, Pixel>) {
    // The integer fast paths apply only when no transfer function alters the values and the samples align in blocks.
    if (_gamma->is_identity() && _is_plain_dual && product(_ndims)) {
      if (filter(0).is_trivial_magnify() && filter(1).is_trivial_magnify() && _ndims == _dims * 2) {
        details::replicate_pixels(grid, out);
        return;
      }
      if (filter(0).is_trivial_minify() && filter(1).is_trivial_minify() && _ndims * (_dims / _ndims) == _dims) {
        details::average_pixel_blocks(grid, out);
        return;
      }
    }
  }
  if constexpr (is_integer_sample_v<T>) {
    if (!_all_impulse) {
      using F = sample_float_t<T>;
      const F fcval = cval ? decode_value(*_gamma, *cval) : F{};
      Grid<D, F> fgrid = decode(*_gamma, grid);
      fgrid = apply_linear(CGridView<D, F>(fgrid), cval ? &fcval : nullptr, std::move(fgrid));
      encode<D, T>(*_gamma, fgrid, out);
      return;
    }
  }
  out.assign(apply(grid, cval));
}

template <int D>
template <typename F>
Grid<D, F> Resizer<D>::apply_linear(CGridView<D, F> grid, const F* cval, Grid<D, F>&& gr) const {
  using T = F;
  assertx(grid.dims() == _dims && !_all_impulse);
  if (_all_preprocess) {
    if constexpr (details::has_value_range<T>)
      return details::resize_preprocess(grid, sampling_options(), std::move(gr));
    else
      assertnever("The preprocess kernel applies to scalar or Vector4 grids");
  }
  CGridView<D, T> gridref(grid);  // (Becomes gr after the first dimension.)
  for (const int d : _dim_order) {
    const Dim& rd = _plan[d];
    if (rd.identity) {
      gr = gridref;
    } else if (!rd.is_minification) {  // Resampling or magnification.
      if (rd.filter->requires_digital_filter()) {
        if (gridref.data() != gr.data()) gr = gridref;  // Else directly modify the temporary input buffer.
        details::inverse_convolution_d(gr, *rd.filter, *rd.boundary, rd.src_gridtype, d, cval);
        gr = evaluate_rows(CGridView<D, T>(gr), d, rd, cval);
      } else {
        gr = evaluate_rows(gridref, d, rd, cval);
      }
    } else {  // Minification.
      gr = evaluate_rows(gridref, d, rd, cval);
      if (rd.filter->requires_digital_filter())
        details::inverse_convolution_d(gr, *rd.filter, *rd.boundary, rd.dst_gridtype, d, cval);
    }
    gridref.reinit(gr);
  }
  assertx(gridref.data() == gr.data());
  if (_all_bspline3) {
    if constexpr (details::has_value_range<T>) {
      const float expand_value_range = details::expand_value_range();
      for (T& e : gr) e = T{.5f} + (e - T{.5f}) * expand_value_range;  // Expand the range.
    } else {
      assertnever("The bspline3 kernel applies to scalar or Vector4 grids");
    }
  }
  return std::move(gr);
}

template <int D, typename T>
Grid<D, T> resize(CGridView<D, T> grid, const Vec<int, D>& ndims, const ResizeOptions<D>& options, const T* cval,
                  Grid<D, T>&& gr) {
  const Resizer<D> resizer(grid.dims(), ndims, options);
  return resizer.apply(grid, cval, std::move(gr));
}

template <int D, typename T>
void resize_to(CGridView<D, T> grid, const ResizeOptions<D>& options, const std::type_identity_t<T>* cval,
               GridView<D, T> out) {
  Resizer<D>(grid.dims(), out.dims(), options).apply_to(grid, cval, out);
}

template <int D, typename T>
Grid<D, T> resize_slices(CGridView<D, T> grid, const Vec<int, D - 1>& ndims, const ResizeOptions<D - 1>& options,
                         const std::type_identity_t<T>* cval) {
  Grid<D, T> out(concat(V(grid.dim(0)), ndims));
  resize_slices_to(grid, options, cval, GridView<D, T>(out));
  return out;
}

template <int D, typename T>
void resize_slices_to(CGridView<D, T> grid, const ResizeOptions<D - 1>& options, const std::type_identity_t<T>* cval,
                      GridView<D, T> out) {
  assertx(grid.dim(0) == out.dim(0));
  const int nslices = grid.dim(0);
  if (!nslices) return;
  const Resizer<D - 1> resizer(grid[0].dims(), out[0].dims(), options);
  // Parallelizing over the slices is much faster if the slices are small, but it requires enough slices to occupy the
  // threads, and each thread allocates temporary floating-point grids, which are large for high-resolution slices.
  // Otherwise, a zero cost makes this loop sequential, which defers any parallelism to the intra-slice processing.
  const int num_threads = get_max_threads();
  const size_t slice_size = max(grid[0].size(), out[0].size());
  const size_t max_temporary_bytes = size_t{512} << 20;
  const bool parallelize_slices =
      nslices >= num_threads && slice_size * sizeof(sample_float_t<T>) * num_threads <= max_temporary_bytes;
  const uint64_t cycles_per_sample = 100;  // Approximate; measured as 60-180 for kernels from "box" to "cardinal3".
  parallel_for({.cycles_per_elem = parallelize_slices ? slice_size * cycles_per_sample : 0}, range(nslices),
               [&](const int i) { resizer.apply_to(grid[i], cval, out[i]); });
}

template <int D, typename T>
Grid<D, T> uniform_resize(CGridView<D, T> grid, const Vec<int, D>& ndims, ObjectFit object_fit,
                          ResizeOptions<D> options, const T* cval) {
  const PerDim<Gridtype, D>& dst_gridtype = options.dst_gridtype ? *options.dst_gridtype : options.gridtype;
  Vec<double, D> raw_scales;
  for_int(d, D) {
    assertx(options.scale[d] == 1. && options.translate[d] == 0.);
    const double src_in_samples = options.gridtype[d] == Gridtype::dual ? grid.dim(d) : grid.dim(d) - 1.;
    const double dst_in_samples = dst_gridtype[d] == Gridtype::dual ? ndims[d] : ndims[d] - 1.;
    raw_scales[d] = dst_in_samples / src_in_samples;
  }
  const double scale0 = object_fit == ObjectFit::contain ? min(raw_scales) : max(raw_scales);
  for_int(d, D) {
    options.scale[d] = scale0 / raw_scales[d];
    options.translate[d] = (1. - options.scale[d]) / 2.;
    if (options.boundary[d]->is_auto()) options.boundary[d] = BoundaryRef(Boundary::get("natural"));
  }
  const T default_cval{};
  return resize(grid, ndims, options, cval ? cval : &default_cval);
}

template <int D, typename T>
Sampler<D, T>::Sampler(CGridView<D, T> grid, const SamplingOptions<D>& options, const T* cval)
    : _coefficients(nullptr, ntimes<D>(0)), _gamma(options.gamma.ptr) {
  static_assert(std::is_trivially_default_constructible_v<T>);
  static const Boundary& k_reflect = Boundary::get("reflect");
  if (cval) _cval = decode_value(*_gamma, *cval);
  bool digital = false;
  if constexpr (is_integer_sample_v<T>) {
    digital = true;  // (The decoded coefficients are always owned.)
  } else {
    if (!_gamma->is_identity()) digital = true;
    _coefficients.reinit(grid);
  }
  for_int(d, D) {
    const Filter& filter = *options.filter[d];
    assertx(!filter.is_impulse() && !filter.is_trapezoid());  // These kernels serve only resize().
    _gridtypes[d] = options.gridtype[d];
    assertx(grid.dim(d) >= (_gridtypes[d] == Gridtype::dual ? 1 : 2));
    _boundaries[d] = options.boundary[d]->is_auto() ? &k_reflect : options.boundary[d].ptr;
    if (_boundaries[d]->uses_cval()) assertx(cval);
    const Filter& kernel = filter.digital_filter_kernel();
    _funcs[d] = kernel.func(), _radii[d] = float(kernel.radius());
    if (filter.requires_digital_filter()) digital = true;
  }
  if (digital) {
    _owned = decode(*_gamma, grid);
    for_int(d, D) {
      if (options.filter[d]->requires_digital_filter())
        details::inverse_convolution_d(GridView<D, F>(_owned), *options.filter[d], *_boundaries[d], _gridtypes[d], d,
                                       cval ? &_cval : nullptr);
    }
    _coefficients.reinit(_owned);
  }
}

template <int D, typename T>
Sampler<D, T>::Sampler(Sampler&& rhs) noexcept
    : _owned(std::move(rhs._owned)),
      _coefficients(_owned.size() ? CGridView<D, F>(_owned) : rhs._coefficients),
      _gamma(rhs._gamma),
      _gridtypes(rhs._gridtypes),
      _boundaries(rhs._boundaries),
      _funcs(rhs._funcs),
      _radii(rhs._radii),
      _cval(rhs._cval) {}

template <int D, typename T> Sampler<D, T>::F Sampler<D, T>::linear(const Vec<float, D>& p) const {
  return evaluate_linear(p, ntimes<D>(0.f), true);
}

template <int D, typename T> Sampler<D, T>::F Sampler<D, T>::linear_at_grid(const Vec<float, D>& x) const {
  Vec<float, D> p;
  for_int(d, D) {
    const int dim = _coefficients.dim(d);
    p[d] = _gridtypes[d] == Gridtype::dual ? (x[d] + .5f) / dim : x[d] / (dim - 1);
  }
  return evaluate_grid(x, p, ntimes<D>(0.f), true);
}

template <int D, typename T>
T Sampler<D, T>::evaluate(const Vec<float, D>& p, const Vec<float, D>& spacing, bool override_exterior) const {
  return encode_value<T>(*_gamma, evaluate_linear(p, spacing, override_exterior));
}

template <int D, typename T>
Sampler<D, T>::F Sampler<D, T>::evaluate_linear(const Vec<float, D>& p0, const Vec<float, D>& spacing,
                                                bool override_exterior) const {
  Vec<float, D> p, x;
  for_int(d, D) {
    p[d] = float(_boundaries[d]->remap_coordinate(p0[d]));  // (The "tile" rule maps the point into the unit domain.)
    const int dim = _coefficients.dim(d);
    x[d] = _gridtypes[d] == Gridtype::dual ? p[d] * dim - .5f : p[d] * (dim - 1);
  }
  return evaluate_grid(x, p, spacing, override_exterior);
}

template <int D, typename T>
Sampler<D, T>::F Sampler<D, T>::evaluate_grid(const Vec<float, D>& x, const Vec<float, D>& p,
                                              const Vec<float, D>& spacing, bool override_exterior) const {
  // The taps of each dimension: either the dense kernel window, when it lies inside the grid and the boundary rule
  // leaves it unchanged (the common case), or the taps folded by the rule.  The scratch arrays avoid allocations.
  struct Taps {
    int index0, count;
    const float* weights;
    const int* indices;  // Null for the contiguous indices [index0, index0 + count).
  };
  Vec<Taps, D> taps;
  Vec<int, D> counts;
  static thread_local Vec<Array<float>, D> dense;
  static thread_local Vec<Array<int>, D> indices;
  static thread_local Vec<Array<float>, D> folded;
  for_int(d, D) {
    const int dim = _coefficients.dim(d);
    const float radius = _radii[d];
    const int i0 = int(floor(x[d] - radius)), i1 = int(ceil(x[d] + radius)) + 1;
    Array<float>& dense_d = dense[d];
    dense_d.init(i1 - i0);
    double sum = 0.;
    for_intL(i, i0, i1) sum += dense_d[i - i0] = float(_funcs[d](x[d] - float(i)));
    dense_d /= float(sum);
    const Boundary& boundary = *_boundaries[d];
    const bool overridden =
        override_exterior && boundary.overrides_exterior() && (p[d] < 0.f || p[d] > 1.f || spacing[d] > 0.f);
    if (i0 >= 0 && i1 <= dim && !overridden) {
      taps[d] = Taps{i0, i1 - i0, dense_d.data(), nullptr};
    } else {
      indices[d].clear(), folded[d].clear();
      boundary.fold(i0, dense_d, dim, _gridtypes[d], override_exterior ? p[d] : .5, spacing[d], indices[d], folded[d]);
      taps[d] = Taps{0, indices[d].num(), folded[d].data(), indices[d].data()};
    }
    counts[d] = taps[d].count;
  }
  F val{};
  for (const Vec<int, D>& k : range(counts)) {
    float w = 1.f;
    bool exterior = false;
    Vec<int, D> u;
    for_int(d, D) {
      const Taps& t = taps[d];
      const int i = t.indices ? t.indices[k[d]] : t.index0 + k[d];
      if (i < 0) exterior = true;
      u[d] = max(i, 0);
      w *= t.weights[k[d]];
    }
    if (w) val += w * (exterior ? _cval : _coefficients[u]);
  }
  return val;
}

template <int Dout, int D, typename T>
Grid<Dout, T> resample(CGridView<D, T> grid, CGridView<Dout, Vec<float, D>> coords, const SamplingOptions<D>& options,
                       const T* cval) {
  const Sampler<D, T> sampler(grid, options, cval);
  Grid<Dout, T> result(coords.dims());
  // As in resampler, the rules that override the value outside the unit domain apply only if some point lies
  // outside, and the transition to cval is then antialiased using the gradient of the coordinates over the
  // output grid (central differences).
  bool any_outside = false;
  for (const Vec<float, D>& p : coords) {
    for_int(d, D) {
      if (p[d] < 0.f || p[d] > 1.f) any_outside = true;
    }
  }
  const bool antialias = any_outside && min(coords.dims()) >= 2;
  parallel_for_coords({.cycles_per_elem = 500}, coords.dims(), [&](const Vec<int, Dout>& u) {
    Vec<float, D> spacing = ntimes<D>(0.f);
    if (antialias) {
      for_int(d, D) {
        float sum2 = 0.f;
        for_int(a, Dout) {
          const Vec<int, Dout> um = u.with(a, max(u[a] - 1, 0)), up = u.with(a, min(u[a] + 1, coords.dim(a) - 1));
          const float g = (coords[up][d] - coords[um][d]) / float(up[a] - um[a]);
          sum2 += g * g;
        }
        spacing[d] = sqrt(sum2);
      }
    }
    result[u] = sampler.evaluate(coords[u], spacing, any_outside);
  });
  return result;
}

template <int D, typename T>
T sample_grid(CGridView<D, T> g, const Vec<float, D>& p, const SamplingOptions<D>& options, const T* cval) {
  details::assert_no_digital_filter(options);
  return Sampler<D, T>(g, options, cval).at_grid(p);
}

template <int D, typename T>
T sample_domain(CGridView<D, T> g, const Vec<float, D>& p, const SamplingOptions<D>& options, const T* cval) {
  details::assert_no_digital_filter(options);
  return Sampler<D, T>(g, options, cval)(p);
}

template <typename T>
void transform(CMatrixView<T> m, const Frame& frame, const SamplingOptions<2>& options, MatrixView<T> nm,
               const T* cval) {
  static_assert(std::is_trivially_default_constructible_v<T>);
  assertx(frame[2, 2] == 1.f);
  const Frame frame_inv = inverse(frame);
  float max_shrinkage;
  {
    // Determine vectors in source pixels for y and x destination unit pixel spacings (i.e. inverse Jacobian).
    SGrid<float, 2, 2> src_vecs;
    for_int(i, 2) {
      src_vecs[i] =
          affine_transform(twice(0.f).with(i, 1.f) / convert<float>(m.dims()), frame) * convert<float>(nm.dims());
    }
    max_shrinkage = max_abs_element(src_vecs.grid_view());
    // SHOW(src_vecs, max_shrinkage);
  }
  const float transform_minification_threshold = getenv_float("TRANSFORM_MINIFICATION_THRESHOLD", 1.3f, true);
  const bool minification_case = max_shrinkage > transform_minification_threshold;
  const bool has_digital_filter =
      ranges::any_of(options.filter, [](const FilterRef& f) { return f->requires_digital_filter(); });
  if (minification_case && !has_digital_filter) {
    // Special slow case to do accurate minification.
    const Vec2<KernelFunc> kernels = transformed(options.filter, [](const FilterRef& f) { return f->func(); });
    const Vec2<Extension> extensions = transformed(
        options.boundary, [](const BoundaryRef& b) { return parse_extension(b->is_auto() ? "reflect" : b->name()); });
    const Vec2<float> kernel_radii =
        transformed(options.filter, [](const FilterRef& f) { return float(f->radius()); });
    const bool transform_filter_expensive = getenv_bool("TRANSFORM_FILTER_EXPENSIVE");
    const bool transform_filter_radial = getenv_bool("TRANSFORM_FILTER_RADIAL");
    if (!transform_filter_expensive) {
      // Approach 1: find conservative rectangular box in source image and compute sum of source samples
      //  weighted by filter kernel.
      Vec2<float> src_kernel_radii = twice(0.f);
      {  // Conservative radii in the source image (in pixels).
        for_int(i, 2) {
          Vec2<float> dst_vec = kernel_radii;
          if (i == 1) dst_vec[1] *= -1.f;  // Opposite diagonal.
          Vec2<float> src_vec =
              affine_transform(dst_vec / convert<float>(m.dims()), frame) * convert<float>(nm.dims());
          for_int(c, 2) src_kernel_radii[c] = max(src_kernel_radii[c], abs(src_vec[c]));
        }
        // SHOW(src_kernel_radii);
      }
      parallel_for({.cycles_per_elem = uint64_t(nm.xsize()) * 10'000}, range(nm.ysize()), [&](const int y) {
        for_int(x, nm.xsize()) {
          const Vec2<float> p = (convert<float>(V(y, x)) + .5f) / convert<float>(nm.dims());  // In [0, 1]^2.
          const Vec2<float> tp = transform_about_center(p, frame);
          const Vec2<float> psrc = tp * convert<float>(m.dims()) - .5f;  // In coordinates [0 .. m.dims() - 1].
          int num = 0;
          T val{};
          double sumw = 0.;
          for (const Vec2<int> yx :
               range(convert<int>(floor(psrc - src_kernel_radii)), convert<int>(ceil(psrc + src_kernel_radii)) + 1)) {
            const Vec2<float> dyx = convert<float>(yx) - psrc;
            Vec2<float> dst_dyx = affine_transform(dyx, frame_inv);  // Unreasonably slow.
            float w = 1.f;
            if (!transform_filter_radial) {  // Normal tensor-product of kernels.
              for_int(c, 2) w *= float(kernels[c](dst_dyx[c]));
            } else {  // Single kernel based on radial distance.
              w = float(kernels[0](mag(dst_dyx)));
            }
            // SHOW(yx, dyx, dst_dyx, w, m.inside(yx, extensions, cval));
            if (!w) continue;
            val += w * m.inside(yx, extensions, cval);
            sumw += w;
            num++;
          }
          dummy_use(num);
          // HH_SSTAT(Snum, num); HH_SSTAT(Ssumw, sumw);
          nm[y, x] = val / assertx(float(sumw));
          // SHOW(num, sumw, nm[y, x]); assertnever("");
        }
      });
    } else {
      // Approach 2: supersample uniformly in kernel window of destination image, evaluating reconstruction
      //  kernels at corresponding points in source image (expensive!).
      const Vec2<int> super_sampling = twice(8);  // Samples per pixel on each axis.
      const Vec2<int> num_samples = convert<int>(convert<float>(super_sampling) * kernel_radii + .5f);
      SamplingOptions<2> reconstruction = options;  // Bicubic reconstruction kernel.
      reconstruction.filter = "cubic";
      const Sampler<2, T> sampler(m, reconstruction, cval);
      // for (const Vec2<int>& yx : range(nm.dims())) {
      // { const int y = 500, x = 400;
      parallel_for({.cycles_per_elem = uint64_t(nm.xsize()) * 10'000}, range(nm.ysize()), [&](const int y) {
        for_int(x, nm.xsize()) {
          const Vec2<int> yx = V(y, x);
          int num = 0;
          T val{};
          double sumw = 0.;
          for (const Vec2<int>& sample_yx : range(num_samples)) {
            const Vec2<float> sample_offset =
                ((convert<float>(sample_yx) + .5f) / convert<float>(num_samples) * 2.f - 1.f) *
                kernel_radii;  // Pixels.
            float w = 1.f;
            if (!transform_filter_radial) {  // Normal tensor-product of kernels.
              for_int(c, 2) w *= float(kernels[c](sample_offset[c]));
            } else {  // Single kernel based on radial distance.
              w = float(kernels[0](mag(sample_offset)));
            }
            const Vec2<float> p = (convert<float>(yx) + .5f + sample_offset) / convert<float>(nm.dims());  // [0, 1]^2
            const Vec2<float> tp = transform_about_center(p, frame);
            val += w * sampler(tp);
            // SHOW(yx, sample_yx, w, p, tp, sample_offset);
            sumw += w;
            num++;
          }
          dummy_use(num);
          // HH_SSTAT(Snum, num); HH_SSTAT(Ssumw, sumw);
          nm[yx] = val / assertx(float(sumw));
          // SHOW(num, sumw, nm[yx]); assertnever("");
        }
      });
    }
    return;
  }
  if (minification_case) Warning("Image transform: minification could result in aliasing");
  const Sampler<2, T> sampler(m, options, cval);
  parallel_for_coords({.cycles_per_elem = 500}, nm.dims(), [&](const Vec2<int>& yx) {
    const Vec2<float> p = (convert<float>(yx) + .5f) / convert<float>(nm.dims());  // In [0, 1]^2.
    const Vec2<float> tp = transform_about_center(p, frame);
    nm[yx] = sampler(tp);
  });
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_RESAMPLE_H_
