// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/AtlasSample/AtlasSampler.h"

#include <atomic>  // std::atomic_ref
#include <bit>     // std::bit_cast
#include <mutex>   // std::mutex, std::scoped_lock

#include "libHh/Facedistance.h"
#include "libHh/Filter.h"
#include "libHh/Matrix.h"
#include "libHh/Parallel.h"
#include "libHh/Random.h"
#include "libHh/Resample.h"
#include "libHh/SphereImage.h"
#include "libHh/Timer.h"
#include "libHh/Vector4.h"

namespace hh {

namespace {

// Texture coordinates are scaled to the sample grid and rounded to fixed point with this many fractional bits.
constexpr int k_subpixel_bits = 8;
constexpr int64_t k_subpixel_scale = int64_t{1} << k_subpixel_bits;
constexpr int64_t k_subpixel_half = k_subpixel_scale / 2;

// Estimated number of cycles to evaluate the signal at a surface point, for deciding whether to parallelize a loop
// over such points.  It is just a guess, as the actual cost depends on the signal: about 150 cycles for an
// interpolated normal, and 1'200 for shooting a ray at the bunny mesh.  A high value is the safer choice, because
// parallelizing a short loop unnecessarily costs less than evaluating an expensive signal serially.
// (The loops over the rows of the texture omit such an estimate, so they always run in parallel.)
constexpr uint64_t k_cycles_per_signal_sample = 2'000;

// A point (x, y) in fixed point, ordered like Uv (not like a Matrix index (y, x)).  The coordinates are bounded by
// 2^24, but the edge functions multiply two coordinate differences, so int64_t avoids casting each product.
using Fixed2 = Vec2<int64_t>;

[[nodiscard]] int64_t floor_div(int64_t a, int64_t b) {
  const int64_t q = a / b;
  return a % b != 0 && (a < 0) != (b < 0) ? q - 1 : q;
}

[[nodiscard]] int64_t ceil_div(int64_t a, int64_t b) { return -floor_div(-a, b); }

[[nodiscard]] int64_t cross2(const Fixed2& a, const Fixed2& b) { return a[0] * b[1] - a[1] * b[0]; }

// A face in the fixed-point coordinates of an n x n sample grid, in which sample (x, y) lies at
// ((x + .5) * k_subpixel_scale, (y + .5) * k_subpixel_scale), with y increasing upward like v.
struct FixedTriangle {
  Vec3<Fixed2> p;
  int64_t area2;  // Twice the signed area.
};

[[nodiscard]] FixedTriangle get_fixed_triangle(const Vec3<Uv>& uvs, int n) {
  FixedTriangle t;
  // (The product is exact in double precision, so equal uvs give equal fixed-point coordinates.)
  for_int(i, 3) for_int(c, 2) t.p[i][c] = std::llround(double(uvs[i][c]) * n * k_subpixel_scale);
  t.area2 = cross2(t.p[1] - t.p[0], t.p[2] - t.p[0]);
  return t;
}

// Returns the range [y0, y1] of the sample rows whose centers lie within the vertical extent of the triangle.
[[nodiscard]] Vec2<int64_t> get_sample_rows(const FixedTriangle& t) {
  const int64_t ymin = min({t.p[0, 1], t.p[1, 1], t.p[2, 1]});
  const int64_t ymax = max({t.p[0, 1], t.p[1, 1], t.p[2, 1]});
  return V(ceil_div(ymin - k_subpixel_half, k_subpixel_scale), floor_div(ymax - k_subpixel_half, k_subpixel_scale));
}

// Calls func(x, bary) for each sample x in [0, n - 1] of row y that the triangle (with positive area2) covers.
// A sample on an edge is covered only if the edge direction d satisfies d[1] > 0 || (d[1] == 0 && d[0] < 0);
// this is equivalent to displacing all samples infinitesimally by (-1, -epsilon), so that each sample within a
// set of faces with shared corners is covered exactly once, even at a vertex.  With include_ties, every sample
// on an edge is covered.
template <typename Func>
void rasterize_row(const FixedTriangle& t, int64_t y, int n, Func func, bool include_ties = false) {
  const int64_t py = y * k_subpixel_scale + k_subpixel_half;
  int64_t x0 = 0, x1 = n - 1;
  // The edge function of edge i (from vertex i to vertex i + 1) at sample x is a[i] * (x * scale + half) + c[i].
  Vec3<int64_t> a, c;
  for_int(i, 3) {
    const Fixed2& p0 = t.p[i];
    const Fixed2 d = t.p[mod3(i + 1)] - p0;
    a[i] = -d[1];
    c[i] = d[0] * (py - p0[1]) + d[1] * p0[0];
    const bool covers_ties = include_ties || d[1] > 0 || (d[1] == 0 && d[0] < 0);
    // The sample is inside the edge if a * (x * scale + half) + c >= threshold, i.e., a * scale * x >= r.
    const int64_t r = (covers_ties ? 0 : 1) - c[i] - a[i] * k_subpixel_half;
    if (a[i] > 0) {
      x0 = max(x0, ceil_div(r, a[i] * k_subpixel_scale));
    } else if (a[i] < 0) {
      x1 = min(x1, floor_div(r, a[i] * k_subpixel_scale));
    } else if (r > 0) {
      return;
    }
  }
  const double recip_area2 = 1. / double(t.area2);
  for (int64_t x = x0; x <= x1; x++) {
    const int64_t px = x * k_subpixel_scale + k_subpixel_half;
    Bary bary;
    // The edge function of edge i is the weight of the opposite vertex i + 2.
    for_int(i, 3) bary[mod3(i + 2)] = float(double(a[i] * px + c[i]) * recip_area2);
    func(int(x), bary);
  }
}

// The weighted samples that a downscaling filter combines into each output texel, along one axis.
struct Taps {
  int num_per_output;
  Array<int> indices;    // Sample index of tap j of output i, at [i * num_per_output + j].
  Array<float> weights;  // Its normalized weight.
};

[[nodiscard]] Taps get_taps(int size, int s, const Filter& filter) {
  const int n = size * s;
  Taps taps;
  if (s == 1) {
    taps.num_per_output = 1;
    for_int(i, size) taps.indices.push(i), taps.weights.push(1.f);
    return taps;
  }
  const double radius = filter.radius() * s;  // In samples.
  const KernelFunc func = filter.func();
  const auto reflect = [&](int i) { return i < 0 ? -i - 1 : i >= n ? 2 * n - 1 - i : i; };
  for_int(i, size) {
    const double center = (i + .5) * s;  // Sample j lies at j + .5.
    const int j0 = int(ceil(center - radius - .5)), j1 = int(floor(center + radius - .5));
    if (i == 0) taps.num_per_output = j1 - j0 + 1;
    assertx(j1 - j0 + 1 == taps.num_per_output);
    double sum = 0.;
    for (int j = j0; j <= j1; j++) sum += func((j + .5 - center) / s);
    assertx(sum > 0.);
    for (int j = j0; j <= j1; j++) {
      taps.indices.push(reflect(j));
      taps.weights.push(float(func((j + .5 - center) / s) / sum));
    }
  }
  return taps;
}

// Fills each undefined texel with the value of a nearest defined texel, by breadth-first propagation.
void fill_undefined(MatrixView<Vec3<float>> values, MatrixView<uint8_t> defined) {
  // Seed the propagation with the defined texels that have an undefined neighbor.
  Array<Vec2<int>> queue;
  const auto neighbors = {V(0, 1), V(0, -1), V(1, 0), V(-1, 0)};
  for (const Vec2<int> yx : range(values.dims())) {
    if (!defined[yx]) continue;
    for (const Vec2<int> d : neighbors) {
      if (values.ok(yx + d) && !defined[yx + d]) {
        queue.push(yx);
        break;
      }
    }
  }
  for (int i = 0; i < queue.num(); i++) {
    const Vec2<int> yx = queue[i];
    for (const Vec2<int> d : neighbors) {
      const Vec2<int> yx2 = yx + d;
      if (!values.ok(yx2) || defined[yx2]) continue;
      defined[yx2] = 1;
      values[yx2] = values[yx];
      queue.push(yx2);
    }
  }
}

// The symmetric Gram matrix of the masked least-squares projection, stored per texel as its entries with the texel
// itself and with its neighbors at offsets (0, +1), (+1, -1), (+1, 0), and (+1, +1) in (y, x) (the entries with
// the other four neighbors are stored at those neighbors), followed by the sum of the texel's weights over the
// samples.
using GramStencil = Vec<float, 6>;

// Corrects the global least-squares projection near the texels that are only partially covered by the faces (whose
// weight sum over the covered samples is less than that of an interior texel, the number s^2 of samples per
// texel), where its inverse convolution mixes in the colors filled into the gutters.  The texels within a small
// distance of a partially covered texel are solved for in the masked least-squares system (gram * c = rhs, over
// the covered samples only), with the other texels fixed at their values in x, by Gauss-Seidel sweeps in four
// colors (by the parities of y and x, so that the texels of a color do not neighbor each other in the 9-point
// stencil).  A partially covered texel also has a penalty, proportional to its uncovered fraction, on its
// difference from its hat-weighted mean, so that the system remains well conditioned.
void refine_projection_near_partial_texels(MatrixView<GramStencil> gram, MatrixView<Vec3<float>> rhs,
                                           MatrixView<Vec3<float>> x, int s) {
  const int size = gram.ysize();
  const float full_weight = float(square(s));
  constexpr float k_ridge = .1f;      // Penalty weight of an uncovered texel, relative to the samples per texel.
  constexpr int k_free_distance = 4;  // Chebyshev distance (in texels) of the solved texels from a partial texel.
  const auto is_active = [&](int y, int xx) { return gram[y, xx][0] != 0.f; };
  // Find the partially covered texels, and add their penalties.
  Array<Vec3<int>> queue;  // (y, x, distance).
  Matrix<uint8_t> is_free(V(size, size), uint8_t{0});
  for_int(y, size) for_int(xx, size) {
    GramStencil& stencil = gram[y, xx];
    const float uncovered = 1.f - stencil[5] / full_weight;
    if (!is_active(y, xx) || uncovered <= .01f) continue;
    const float ridge = k_ridge * full_weight * uncovered;
    const Vec3<float> mean = rhs[y, xx] / stencil[5];
    stencil[0] += ridge;
    rhs[y, xx] += mean * ridge;
    is_free[y, xx] = 1;
    queue.push(V(y, xx, 0));
  }
  if (queue.empty()) return;
  // Free the active texels within k_free_distance of a partial texel, and list the free texels by color.
  for (int i = 0; i < queue.num(); i++) {
    const auto [y, xx, distance] = queue[i];
    if (distance == k_free_distance) continue;
    for (int y2 = max(y - 1, 0); y2 <= min(y + 1, size - 1); y2++) {
      for (int x2 = max(xx - 1, 0); x2 <= min(xx + 1, size - 1); x2++) {
        if (is_free[y2, x2] || !is_active(y2, x2)) continue;
        is_free[y2, x2] = 1;
        queue.push(V(y2, x2, distance + 1));
      }
    }
  }
  Vec<Array<Vec2<int>>, 4> free_texels;
  for (const auto& [y, xx, unused_distance] : queue) free_texels[(y % 2) * 2 + xx % 2].push(V(y, xx));
  // Returns the product of the Gram matrix with x at an active texel.
  const auto gram_times_x = [&](int y, int xx) {
    const GramStencil& g = gram[y, xx];
    Vec3<float> sum = x[y, xx] * g[0];
    if (xx + 1 < size) sum += x[y, xx + 1] * g[1];
    if (xx > 0) sum += x[y, xx - 1] * gram[y, xx - 1][1];
    if (y + 1 < size) {
      if (xx > 0) sum += x[y + 1, xx - 1] * g[2];
      sum += x[y + 1, xx] * g[3];
      if (xx + 1 < size) sum += x[y + 1, xx + 1] * g[4];
    }
    if (y > 0) {
      if (xx + 1 < size) sum += x[y - 1, xx + 1] * gram[y - 1, xx + 1][2];
      sum += x[y - 1, xx] * gram[y - 1, xx][3];
      if (xx > 0) sum += x[y - 1, xx - 1] * gram[y - 1, xx - 1][4];
    }
    return sum;
  };
  // Returns true if the residual over the free texels is small relative to their right-hand side.
  const auto has_converged = [&] {
    constexpr double k_tolerance = 1e-5;
    Vec3<double> residual_norm2(0., 0., 0.), rhs_norm2(0., 0., 0.);
    for (const auto& texels : free_texels) {
      for (const auto& [y, xx] : texels) {
        const Vec3<float> residual = rhs[y, xx] - gram_times_x(y, xx);
        for_int(c, 3) residual_norm2[c] += square(double(residual[c])), rhs_norm2[c] += square(double(rhs[y, xx][c]));
      }
    }
    bool converged = true;
    for_int(c, 3) converged &= residual_norm2[c] <= square(k_tolerance) * rhs_norm2[c];
    return converged;
  };
  constexpr int k_max_sweeps = 100;
  int sweep = 0;
  for (; sweep < k_max_sweeps && !has_converged(); sweep++) {
    for (const auto& texels : free_texels) {
      parallel_for({.cycles_per_elem = 30}, range(texels.num()), [&](int i) {
        const auto [y, xx] = texels[i];
        x[y, xx] += (rhs[y, xx] - gram_times_x(y, xx)) / gram[y, xx][0];
      });
    }
  }
  showdf("AtlasSampler: projection refined at %d texels near partial coverage (%d sweeps)\n", queue.num(), sweep);
}

[[nodiscard]] Vec3<float> bilinear_texture_lookup(const Image& image, const Uv& uv) {
  const int size = image.xsize();
  const float x = clamp(uv[0] * size - .5f, 0.f, size - 1.f);
  const float y = clamp((1.f - uv[1]) * size - .5f, 0.f, size - 1.f);  // Row coordinate from the image top.
  const int x0 = min(int(x), size - 2), y0 = min(int(y), size - 2);
  const float fx = x - x0, fy = y - y0;
  Vec3<float> result(0.f, 0.f, 0.f);
  for_int(dy, 2) for_int(dx, 2) {
    const float weight = (dy ? fy : 1.f - fy) * (dx ? fx : 1.f - fx);
    for_int(c, 3) result[c] += weight * (image[y0 + dy, x0 + dx][c] / 255.f);
  }
  return result;
}

}  // namespace

AtlasSampler::AtlasSampler(CArrayView<Vec3<Uv>> face_uvs, Options options)
    : _face_uvs(face_uvs), _options(std::move(options)) {
  assertx(_options.texture_size >= 2 && _options.supersample >= 1);
  if (_options.sphere_domain != "" && !is_sphere_image_domain(_options.sphere_domain))
    assertnever("Sphere domain '" + _options.sphere_domain + "' not recognized");
  // This bounds the fixed-point coordinates by 2^24 (so their products fit easily in int64_t) and the sample rows
  // of a band buffer by 2^16 elements (so a Matrix row index stays small).
  assertx(_options.texture_size * _options.supersample <= 1 << 16);
}

Image AtlasSampler::sample(const FaceSignal& signal) const {
  const int size = _options.texture_size, s = _options.supersample;
  const int num_faces = _face_uvs.num();
  Matrix<Vec3<float>> result(size, size);  // Row y of the texture, with y increasing upward like v.

  // A texel is needed if it contributes to the bilinear reconstruction of the texture over some face, i.e., if the
  // open square of half-width one texel about its center intersects the face.  Each needed texel records its
  // nearest face (the one of smallest index among those containing its center) in the low 32 bits of a key whose
  // high 32 bits are the distance (as nonnegative float bits, which order like the floats).
  Matrix<uint64_t> nearest_keys(V(size, size), std::numeric_limits<uint64_t>::max());
  {
    HH_TIMER("_atlas_needed");
    parallel_for({.cycles_per_elem = 2'000}, range(num_faces), [&](int f) {
      const Vec3<Vec2<double>> p = transformed(_face_uvs[f], [&](const Uv& uv) { return convert<double>(uv) * size; });
      const auto cross = [](const Vec2<double>& u, const Vec2<double>& v) { return u[0] * v[1] - u[1] * v[0]; };
      if (!(cross(p[1] - p[0], p[2] - p[0]) > 0.)) return;
      // For each edge, the projections of the triangle onto the edge normal span [lo, hi].
      Vec3<Vec2<double>> normals;
      Vec3<Vec2<double>> spans;
      for_int(i, 3) {
        const Vec2<double> d = p[mod3(i + 1)] - p[i];
        normals[i] = V(-d[1], d[0]);
        const double a = dot(normals[i], p[i]), b = dot(normals[i], p[mod3(i + 2)]);
        spans[i] = V(min(a, b), max(a, b));
      }
      const Vec3<Point> triangle =
          transformed(p, [](const Vec2<double>& q) { return Point(float(q[0]), float(q[1]), 0.f); });
      // Texel x (with center x + .5) overlaps the face extent [xmin, xmax] if xmin - 1.5 < x < xmax + .5.
      const auto texel_range = [&](int c) {
        const double lo = min({p[0, c], p[1, c], p[2, c]}), hi = max({p[0, c], p[1, c], p[2, c]});
        return V(max(int(floor(lo - 1.5)) + 1, 0), min(int(ceil(hi + .5)) - 1, size - 1));
      };
      const Vec2<int> xs = texel_range(0), ys = texel_range(1);
      for (int y = ys[0]; y <= ys[1]; y++) {
        for (int x = xs[0]; x <= xs[1]; x++) {
          const Vec2<double> center(x + .5, y + .5);
          bool separated = false;
          for_int(i, 3) {
            const double c = dot(normals[i], center), r = abs(normals[i, 0]) + abs(normals[i, 1]);
            separated |= spans[i, 1] <= c - r || spans[i, 0] >= c + r;
          }
          if (separated) continue;
          const Point point(x + .5f, y + .5f, 0.f);
          const float distance = dist(point, project_point_triangle(point, triangle).clp);
          const uint64_t key = uint64_t{std::bit_cast<uint32_t>(distance)} << 32 | uint32_t(f);
          std::atomic_ref<uint64_t> nearest_key(nearest_keys[y, x]);
          uint64_t previous = nearest_key.load(std::memory_order_relaxed);
          while (key < previous)
            if (nearest_key.compare_exchange_weak(previous, key, std::memory_order_relaxed)) break;
        }
      }
    });
  }
  const auto is_needed = [&](int y, int x) { return nearest_keys[y, x] != std::numeric_limits<uint64_t>::max(); };
  // Whether a needed texel already has its (supersampled) value.
  Matrix<uint8_t> has_value(V(size, size), uint8_t{0});

  const string& filter_name = _options.filter;
  // The filter "projection" gives the least-squares fit of the bilinear reconstruction of the texture to the
  // signal, which minimizes the signal approximation error.  Globally, it uses the exact Gram matrix of the
  // continuous hat basis, whose rows (1/6, 2/3, 1/6) per axis equal the samples of the cubic B-spline: the samples
  // are weighted by the hat (triangle) kernel, and the result is inverse-convolved as for "cardinal3".  Then, near
  // the texels that are only partially covered by the faces, where the inverse convolution would mix in the colors
  // filled into the gutters, the fit is solved over the covered samples only (see
  // refine_projection_near_partial_texels()).
  const bool is_projection = filter_name == "projection";
  const Filter& base_filter = Filter::get(is_projection ? "cardinal3" : filter_name);
  // For the projection, the normal equations of the least-squares fit (otherwise empty).  They are omitted for a
  // sphere domain whose image has no gutters (octa or octaflat), whose only partially covered texels surround the
  // (usually few) faces marked "filled" or "hole", which are not rasterized: there, the global projection mixes in
  // the colors filled into these holes.  This loss of accuracy is minor (e.g., the refinement would lower the
  // signal approximation error by only 0.08% on the guanglid model), whereas the normal equations would add 36
  // bytes per texel and about 10% to the sampling time.
  const bool has_gutters = !(_options.sphere_domain == "octa" || _options.sphere_domain == "octaflat");
  Matrix<GramStencil> gram(is_projection && s > 1 && has_gutters ? V(size, size) : V(0, 0),
                           GramStencil(0.f, 0.f, 0.f, 0.f, 0.f, 0.f));
  Matrix<Vec3<float>> rhs(gram.dims(), Vec3<float>(0.f, 0.f, 0.f));
  if (s > 1) {
    // For a filter with an inverse convolution, the kernel is applied to the samples and the inverse convolution
    // to the downscaled result, as in resize().
    const Filter& filter = is_projection ? Filter::get("triangle") : base_filter.digital_filter_kernel();
    sample_supersampled(signal, filter, result, has_value, gram, rhs);
  }

  {
    HH_TIMER("_atlas_point");
    // Each needed texel without a supersampled value (i.e., every needed texel when supersample is 1) takes the
    // signal at the point of its nearest face closest to its center (i.e., at its center if the face contains it).
    parallel_for(range(size), [&](int y) {
      for_int(x, size) {
        if (!is_needed(y, x) || has_value[y, x]) continue;
        const int f = int(nearest_keys[y, x] & 0xFFFF'FFFF);
        const Point point((x + .5f) / size, (y + .5f) / size, 0.f);
        const Vec3<Point> triangle = transformed(_face_uvs[f], [](const Uv& uv) { return Point(uv[0], uv[1], 0.f); });
        result[y, x] = signal(f, project_point_triangle(point, triangle).bary);
      }
    });
  }

  HH_TIMER("_atlas_finish");
  Matrix<uint8_t> defined(V(size, size));
  parallel_for(range(size), [&](int y) { for_int(x, size) defined[y, x] = is_needed(y, x); });
  fill_undefined(result, defined);  // (Also needed by the inverse convolution, even without fill_gutters.)
  if (s > 1 && base_filter.requires_digital_filter())
    apply_digital_filter(GridView<2, Vec3<float>>(result),
                         SamplingOptions<2>{.filter = base_filter, .boundary = "reflect"});
  if (gram.size()) {
    HH_TIMER("_atlas_refine");
    refine_projection_near_partial_texels(gram, rhs, result, s);
  }
  parallel_for(range(size), [&](int y) {
    for_int(x, size) {
      Vec3<float>& v = result[y, x];
      if (_options.unit_normals) {
        Vector normal(v * 2.f - 1.f);
        if (!normal.normalize()) normal = Vector(0.f, 0.f, 1.f);
        v = normal * .5f + .5f;
      }
      v = clamp(v, 0.f, 1.f);
    }
  });
  Image image(V(size, size));
  if (!_options.fill_gutters) image.set_zsize(4);
  parallel_for(range(size), [&](int y) {
    for_int(x, size) {
      const Vec3<uint8_t> rgb = transformed(result[y, x], uint8_from_unit);
      const bool visible = _options.fill_gutters || is_needed(y, x);
      // The image origin is at the upper left, whereas the uv origin is at the lower left.
      image[size - 1 - y, x] = visible ? Pixel(rgb[0], rgb[1], rgb[2], 255) : Pixel(0, 0, 0, 0);
    }
  });
  if (_options.sphere_domain != "" && _options.feather_texture) feather_sphere_image(image, _options.sphere_domain);
  return image;
}

void AtlasSampler::sample_supersampled(const FaceSignal& signal, const Filter& filter, MatrixView<Vec3<float>> result,
                                       MatrixView<uint8_t> has_value, MatrixView<GramStencil> gram,
                                       MatrixView<Vec3<float>> rhs) const {
  const int size = _options.texture_size, s = _options.supersample, n = size * s;
  const int num_faces = _face_uvs.num();
  const Taps taps = get_taps(size, s, filter);
  const int margin = int(ceil(s * filter.radius())) + 1;  // Sample rows beyond a band reached by the filter.
  const int band_size = max(1, 128 / s);                  // Output rows per band.
  const int band_samples = band_size * s;
  const int num_bands = (size + band_size - 1) / band_size;

  // Returns the range of bands whose sample rows (extended by the margin) overlap those of a triangle, or (1, 0).
  const auto get_band_range = [&](const FixedTriangle& t) {
    const Vec2<int64_t> rows = get_sample_rows(t);
    const int64_t y0 = max<int64_t>(rows[0], 0), y1 = min<int64_t>(rows[1], n - 1);
    if (y0 > y1) return V(1, 0);
    return V(int(max<int64_t>(floor_div(y0 - margin, band_samples), 0)),
             int(min<int64_t>(floor_div(y1 + margin, band_samples), num_bands - 1)));
  };
  // Bin the faces into the bands that they overlap; within each band, the faces remain in their original order.
  // A flipped face (which is not rasterized) lies within a fold of the parameterization: if the map has degree
  // one, the number of faces covering a sample is one plus the number of flipped faces covering it.  Therefore
  // only the samples within the flipped faces (the "fold samples") may be covered more than once; they are
  // assigned deterministically to the covering face of largest index.
  Array<int> band_starts(num_bands + 1);
  Array<int> band_faces;
  Array<int> flipped_faces;
  {
    HH_TIMER("_atlas_bin");
    const int num_chunks = get_max_threads() * 4;
    const auto chunk_faces = [&](int chunk) {
      return range(int(int64_t{num_faces} * chunk / num_chunks), int(int64_t{num_faces} * (chunk + 1) / num_chunks));
    };
    Matrix<int> chunk_counts(V(num_chunks, num_bands), 0);
    std::mutex mutex;
    parallel_for({.cycles_per_elem = 1'000'000}, range(num_chunks), [&](int chunk) {
      for (const int f : chunk_faces(chunk)) {
        FixedTriangle t = get_fixed_triangle(_face_uvs[f], n);
        if (t.area2 < 0) {
          const std::scoped_lock lock(mutex);
          flipped_faces.push(f);
        }
        if (t.area2 <= 0) continue;
        const Vec2<int> bands = get_band_range(t);
        for (int b = bands[0]; b <= bands[1]; b++) chunk_counts[chunk, b]++;
      }
    });
    sort(flipped_faces);  // (For a deterministic order.)
    int total = 0;
    for_int(b, num_bands) {
      band_starts[b] = total;
      for_int(chunk, num_chunks) total += std::exchange(chunk_counts[chunk, b], total);
    }
    band_starts[num_bands] = total;
    band_faces.init(total);
    parallel_for({.cycles_per_elem = 1'000'000}, range(num_chunks), [&](int chunk) {
      for (const int f : chunk_faces(chunk)) {
        const FixedTriangle t = get_fixed_triangle(_face_uvs[f], n);
        if (t.area2 <= 0) continue;
        const Vec2<int> bands = get_band_range(t);
        for (int b = bands[0]; b <= bands[1]; b++) band_faces[chunk_counts[chunk, b]++] = f;
      }
    });
  }

  // Each band is rasterized into a buffer whose row i holds sample row y_base + i.  The buffer is not circular:
  // each band rasterizes all its rows, including the margin rows that it shares with its neighbors.
  const int buffer_rows = band_samples + 2 * margin;
  Matrix<int> face_ids(buffer_rows, n);  // For the fold samples (and for all samples in debug).
  Matrix<uint8_t> is_fold(V(buffer_rows, n), uint8_t{0});
  Array<Vec2<int>> fold_samples;  // (row, x) of each fold sample of the band.
  Matrix<uint8_t> covered(buffer_rows, n);
  Matrix<Vec3<float>> values(buffer_rows, n);
  Matrix<Vec3<float>> hvalues(buffer_rows, size);  // Downscaled horizontally.
  Matrix<uint8_t> hcovered(buffer_rows, size);     // Whether all the horizontal taps are covered.
  // For the projection, the normal equations of the least-squares fit, accumulated over the covered samples.
  // Each sample weighs the (up to) four texels that its bilinear lookup combines, as in bilinear_texture_lookup(),
  // whose clamping at the image border we reproduce.
  const bool projection = !gram.empty();
  Array<int> sample_texel0(n);
  Array<float> sample_frac(n);
  if (projection) {
    for_int(i, n) {
      const float t = clamp((i + .5f) / s - .5f, 0.f, size - 1.f);  // In texel units.
      sample_texel0[i] = min(int(t), size - 2);
      sample_frac[i] = t - sample_texel0[i];
    }
  }
  std::atomic<int64_t> num_overlaps{0}, num_unexpected_overlaps{0};
  for_int(band, num_bands) {
    const int out_y0 = band * band_size, out_y1 = min((band + 1) * band_size, size);
    // The sample row of buffer row 0 lies `margin` rows below the band, so it is negative for the first band.
    const int y_base = out_y0 * s - margin;
    // The buffer rows [row0, row1) are those that lie within the image, i.e., whose sample rows are in [0, n).
    const int row0 = max(y_base, 0) - y_base, row1 = min(out_y1 * s + margin, n) - y_base;
    {
      HH_STIMER("_atlas_rasterize");
      fill(covered, uint8_t{0});
      if constexpr (k_debug) fill(face_ids, -1);
      for (const auto [row, x] : fold_samples) is_fold[row, x] = 0;
      fold_samples.clear();
      // Mark the fold samples of the band: those within (or on the boundary of) any flipped face.
      for (const int f : flipped_faces) {
        FixedTriangle t = get_fixed_triangle(_face_uvs[f], n);
        std::swap(t.p[1], t.p[2]);
        t.area2 = -t.area2;
        const Vec2<int64_t> rows = get_sample_rows(t);
        const int64_t y0 = max<int64_t>(rows[0], y_base + row0), y1 = min<int64_t>(rows[1], y_base + row1 - 1);
        for (int64_t y = y0; y <= y1; y++) {
          const int row = int(y - y_base);
          const auto mark = [&](int x, const Bary&) {
            if (is_fold[row, x]) return;
            is_fold[row, x] = 1;
            face_ids[row, x] = -1;
            fold_samples.push(V(row, x));
          };
          rasterize_row(t, y, n, mark, true);
        }
      }
      const auto face_range = range(band_starts[band], band_starts[band + 1]);
      parallel_for({.cycles_per_elem = k_cycles_per_signal_sample}, face_range, [&](int i) {
        const int f = band_faces[i];
        const FixedTriangle t = get_fixed_triangle(_face_uvs[f], n);
        const Vec2<int64_t> rows = get_sample_rows(t);
        const int64_t y0 = max<int64_t>(rows[0], y_base + row0), y1 = min<int64_t>(rows[1], y_base + row1 - 1);
        for (int64_t y = y0; y <= y1; y++) {
          const int row = int(y - y_base);
          rasterize_row(t, y, n, [&](int x, const Bary& bary) {
            if (is_fold[row, x]) {
              std::atomic_ref<int> face_id(face_ids[row, x]);
              int previous = face_id.load(std::memory_order_relaxed);
              while (previous < f)
                if (face_id.compare_exchange_weak(previous, f, std::memory_order_relaxed)) break;
              if (previous != -1) num_overlaps++;
              return;
            }
            if constexpr (k_debug)
              if (std::atomic_ref<int>(face_ids[row, x]).exchange(f) != -1) num_unexpected_overlaps++;
            covered[row, x] = 1;
            values[row, x] = signal(f, bary);
          });
        }
      });
      // Each covered fold sample takes the signal of its assigned face.
      parallel_for({.cycles_per_elem = k_cycles_per_signal_sample}, range(fold_samples.num()), [&](int i) {
        const auto [row, x] = fold_samples[i];
        const int f = face_ids[row, x];
        if (f < 0) return;
        const FixedTriangle t = get_fixed_triangle(_face_uvs[f], n);
        const Fixed2 sample((x * k_subpixel_scale + k_subpixel_half),
                            (int64_t{y_base + row} * k_subpixel_scale + k_subpixel_half));
        Bary bary;
        // The edge function of edge i is the weight of the opposite vertex i + 2.
        for_int(i2, 3) {
          const Fixed2 d = t.p[mod3(i2 + 1)] - t.p[i2];
          bary[mod3(i2 + 2)] = float(double(cross2(d, sample - t.p[i2])) / double(t.area2));
        }
        covered[row, x] = 1;
        values[row, x] = signal(f, bary);
      });
    }
    if (projection) {
      HH_STIMER("_atlas_project");
      // Each texel row y accumulates its own Gram entries and right-hand side, from the sample rows whose bilinear
      // lookups involve it (those whose lower texel row is y - 1 or y), so that the rows are processed in parallel.
      parallel_for(range(out_y0, out_y1), [&](int y) {
        for (int sy = max((y - 1) * s, 0); sy <= min((y + 2) * s, n - 1); sy++) {
          const int y0 = sample_texel0[sy];
          if (y0 != y && y0 != y - 1) continue;
          const float fy = sample_frac[sy];
          const float wy = y0 == y ? 1.f - fy : fy;  // Weight of row y.
          const int row = sy - y_base;
          assertx(row >= row0 && row < row1);
          for_int(sx, n) {
            if (!covered[row, sx]) continue;
            const int x0 = sample_texel0[sx];
            const float fx = sample_frac[sx];
            const float a0 = wy * (1.f - fx), a1 = wy * fx;  // Weights of texels (y, x0) and (y, x0 + 1).
            const Vec3<float>& value = values[row, sx];
            GramStencil& g0 = gram[y, x0];
            GramStencil& g1 = gram[y, x0 + 1];
            g0[0] += a0 * a0, g1[0] += a1 * a1, g0[1] += a0 * a1;
            g0[5] += a0, g1[5] += a1;
            rhs[y, x0] += value * a0, rhs[y, x0 + 1] += value * a1;
            if (y0 == y) {
              const float b0 = fy * (1.f - fx), b1 = fy * fx;  // Weights of texels (y + 1, x0) and (y + 1, x0 + 1).
              g0[3] += a0 * b0, g0[4] += a0 * b1;
              g1[2] += a1 * b0, g1[3] += a1 * b1;
            }
          }
        }
      });
    }
    {
      HH_STIMER("_atlas_downscale");
      // A texel takes the filtered samples only if all the samples that its filter weighs are covered; otherwise
      // (near a chart boundary) it is point-sampled later, so that no value from outside the faces enters the
      // filter.
      const int nt = taps.num_per_output;
      parallel_for(range(row0, row1), [&](int row) {
        for_int(x, size) {
          Vec3<float> sum(0.f, 0.f, 0.f);
          bool all_covered = true;
          for_int(j, nt) {
            const int x2 = taps.indices[x * nt + j];
            all_covered &= covered[row, x2] != 0;
            sum += values[row, x2] * taps.weights[x * nt + j];
          }
          hvalues[row, x] = sum;
          hcovered[row, x] = all_covered;
        }
      });
      parallel_for(range(out_y0, out_y1), [&](int y) {
        for_int(x, size) {
          bool all_covered = true;
          Vec3<float> sum(0.f, 0.f, 0.f);
          for_int(j, nt) {
            const int row = taps.indices[y * nt + j] - y_base;
            all_covered &= hcovered[row, x] != 0;
            sum += hvalues[row, x] * taps.weights[y * nt + j];
          }
          if (!all_covered) continue;
          result[y, x] = sum;
          has_value[y, x] = 1;
        }
      });
    }
  }
  if (num_overlaps)
    showdf("AtlasSampler: %d flipped faces; %lld samples covered by more than one face\n", flipped_faces.num(),
           static_cast<long long>(num_overlaps));
  if (num_unexpected_overlaps) {
    Warning("AtlasSampler: samples outside flipped faces are covered by more than one face");
    SHOW(num_unexpected_overlaps);
  }
}

SignalApproximationError compute_signal_approximation_error(CArrayView<Vec3<Uv>> face_uvs,
                                                            CArrayView<float> face_areas, const Image& image,
                                                            const AtlasSampler::FaceSignal& signal, int num_samples) {
  assertx(face_uvs.num() == face_areas.num());
  assertx(num_samples >= 2);  // The uncertainty divides by num_samples - 1.
  Array<double> cumulative_areas;
  double total_area = 0.;
  for (const float area : face_areas) cumulative_areas.push(total_area += area);
  // The samples are spaced evenly along the cumulative surface area (systematic sampling), with random
  // barycentric coordinates within each face.
  Random random(1);
  const double offset = random.dunif();
  Array<Vec2<float>> random_barys(num_samples);
  for (Vec2<float>& b : random_barys) {
    b = V(random.unif(), random.unif());
    if (b[0] + b[1] > 1.f) b = V(1.f - b[0], 1.f - b[1]);
  }
  Array<double> squared_errors(num_samples);
  parallel_for({.cycles_per_elem = k_cycles_per_signal_sample}, range(num_samples), [&](int i) {
    const double r = (i + offset) / num_samples * total_area;
    const int f =
        min(narrow_cast<int>(ranges::upper_bound(cumulative_areas, r) - cumulative_areas.begin()), face_uvs.num() - 1);
    const Bary bary(1.f - random_barys[i][0] - random_barys[i][1], random_barys[i][0], random_barys[i][1]);
    const Uv uv = interp(face_uvs[f][0], face_uvs[f][1], face_uvs[f][2], bary);
    squared_errors[i] = mag2(signal(f, bary) - bilinear_texture_lookup(image, uv));
  });
  const double mean = sum(squared_errors) / num_samples;
  double sum_variance = 0.;
  for (const double e2 : squared_errors) sum_variance += square(e2 - mean);
  // The standard deviation of the mean of the squared errors, propagated through the square root (delta method).
  const double sigma_mean = sqrt(sum_variance / (num_samples - 1) / num_samples);
  const double rms = sqrt(mean);
  return {rms, rms > 0. ? 2. * sigma_mean / (2. * rms) : 0.};
}

}  // namespace hh
