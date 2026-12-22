// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/Resample.h"

#include "libHh/Boundary.h"
#include "libHh/Filter.h"
#include "libHh/Gamma.h"
#include "libHh/GridOp.h"  // convert()
#include "libHh/MathOp.h"
#include "libHh/Matrix.h"
#include "libHh/Pixel.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/ResampleOptions.h"
#include "libHh/Stat.h"
#include "libHh/Vec.h"
#include "libHh/Vector4.h"

#include "Resample_parity.inc"  // Defines k_parity_cases.
using namespace hh;

namespace {

// The source grids and points of the parity cases, defined as in resampler_parity.py.
Grid<2, double> parity_source_2d() {
  Grid<2, double> grid(V(4, 5));
  for (const Vec2<int> yx : range(grid.dims())) grid[yx] = double(yx[0] * yx[0] + 3 * yx[1] - yx[1] * yx[0]) / 16.;
  return grid;
}

Grid<1, Vec2<float>> parity_coords_line() {
  Grid<1, Vec2<float>> coords(V(8));
  for_int(i, 8) coords[i] = V(-.25f, -.125f) + float(i) * .1875f;
  return coords;
}

Grid<2, Vec2<float>> parity_coords_grid() {
  Grid<2, Vec2<float>> coords(V(3, 4));
  for_int(i, 3) for_int(j, 4) {
    coords[i, j] = V(-.25f + .375f * float(i) + .125f * float(j), -.125f + .0625f * float(i) + .3125f * float(j));
  }
  return coords;
}

template <typename T> Grid<1, T> parity_integer_source(const Vec<int, 5>& values) {
  Grid<1, T> grid(V(5));
  for_int(i, 5) grid[i] = T(values[i]);
  return grid;
}

// The parameter of each dimension, from a word "a" (the same in every dimension) or "a,b".
Vec2<string> parity_per_dim(const string& word) {
  const size_t comma = word.find(',');
  return comma == string::npos ? V(word, word) : V(word.substr(0, comma), word.substr(comma + 1));
}

// Compare a result of libHh with that of the Python package resampler, for a case of Resample_parity.inc (generated
// by resampler_parity.py): "<function> <parameters> = <values>".
void check_parity(const string& spec) {
  std::istringstream iss(spec);
  string kind;
  iss >> kind;
  const double cval = -1.;
  Array<double> result;
  const auto collect = [&](const auto& grid) {
    for (const auto& v : grid) result.push(double(v));
  };
  if (kind == "resize") {
    string boundary, filter, gridtype, dst_gridtype;
    double scale_, translate;
    int src_size, dst_size;
    iss >> boundary >> filter >> gridtype >> dst_gridtype >> scale_ >> translate >> src_size >> dst_size;
    Grid<1, double> src(V(src_size));
    for_int(i, src_size) src[i] = double(i * i) / 25.;
    const ResizeOptions<1> options{.gridtype = parse_gridtype(gridtype),
                                   .filter = filter,
                                   .boundary = boundary,
                                   .dst_gridtype = parse_gridtype(dst_gridtype),
                                   .scale = scale_,
                                   .translate = translate};
    collect(resize(src, V(dst_size), options, &cval));
  } else if (kind == "resample_line" || kind == "resample_grid") {
    string boundary, filter, gridtype;
    iss >> boundary >> filter >> gridtype;
    const Vec2<string> gridtypes = parity_per_dim(gridtype);
    const SamplingOptions<2> options{.gridtype = V(parse_gridtype(gridtypes[0]), parse_gridtype(gridtypes[1])),
                                     .filter = parity_per_dim(filter),
                                     .boundary = parity_per_dim(boundary)};
    if (kind == "resample_line") {
      collect(resample(parity_source_2d(), parity_coords_line(), options, &cval));
    } else {
      collect(resample(parity_source_2d(), parity_coords_grid(), options, &cval));
    }
  } else if (kind == "uniform_resize") {
    string object_fit, filter, gridtype;
    int ny, nx;
    iss >> object_fit >> filter >> gridtype >> ny >> nx;
    assertx(object_fit == "contain" || object_fit == "cover");
    const ObjectFit fit = object_fit == "contain" ? ObjectFit::contain : ObjectFit::cover;
    const ResizeOptions<2> options{.gridtype = parse_gridtype(gridtype), .filter = filter};
    collect(uniform_resize(parity_source_2d(), V(ny, nx), fit, options, &cval));
  } else if (kind == "gamma") {
    string dtype, gamma, filter;
    int dst_size;
    iss >> dtype >> gamma >> filter >> dst_size;
    const ResizeOptions<1> options{.filter = filter, .gamma = gamma};
    if (dtype == "uint8") {
      collect(resize(parity_integer_source<uint8_t>(V(0, 30, 200, 255, 90)), V(dst_size), options));
    } else {
      assertx(dtype == "uint16");
      collect(resize(parity_integer_source<uint16_t>(V(0, 9000, 50000, 65535, 20000)), V(dst_size), options));
    }
  } else {
    assertnever("Unknown parity case: " + spec);
  }
  string equals;
  Array<double> expected;
  if (iss >> equals && equals == "=") {
    for (double e; iss >> e;) expected.push(e);
  }
  if (!iss.eof() || expected.num() != result.num()) assertnever("Malformed parity case: " + spec);
  for_int(i, result.num()) {
    if (!(abs(result[i] - expected[i]) < 1e-5)) assertnever(SSHOW(spec, i, result[i], expected[i]));
  }
}

template <int D> void test_dims(const Vec<int, D>& dims, const Vec<int, D>& ndims) {
  // Not: "gaussian", "preprocess", "bspline3", "justomoms".
  const auto filters =
      transformed(V("impulse", "box", "triangle", "quadratic", "mitchell", "cubic", "cardinal3", "omoms3"),
                  [](const std::string_view s) { return &Filter::get(s); });
  {  // Inverse convolution is partition-of-unity.
    Grid<D, float> grid(dims, 1.f);
    apply_digital_filter(GridView<D, float>(grid), SamplingOptions<D>{.filter = "cardinal3", .boundary = "reflect"});
    // SHOW(grid);
    assertx(abs(min(grid) - 1.f) < 1e-6f);
    assertx(abs(max(grid) - 1.f) < 1e-6f);
  }
  {  // Inverse convolution has unit integral.
    Grid<D, float> grid(dims, 0.f);
    Vec<int, D> p;
    for_int(c, D) p[c] = min(c, dims[c] - 1);  // E.g. V(0, 1, 2) for D == 3
    grid[p] = 1.f;
    // SHOW(grid);
    apply_digital_filter(GridView<D, float>(grid), SamplingOptions<D>{.filter = "cardinal3", .boundary = "reflect"});
    // SHOW(grid);
    assertx(abs(sum(grid) - 1.f) < 1e-6f);
    // SHOW(Stat(grid));
  }
  {  // Rescaling of unity-valued grid reproduces unity-valued grid.
    const Grid<D, float> grid(dims, 1.f);
    // Not: "border".
    for (const char* boundary : {"reflect", "wrap", "clamp"}) {
      for (const Filter* pfilter : filters) {
        const Filter& filter = *pfilter;
        const Grid<D, float> gridn = resize(grid, ndims, ResizeOptions<D>{.filter = filter, .boundary = boundary});
        // SHOW(Stat(gridn));
        assertx(abs(min(gridn) - 1.f) < 1e-6f);
        assertx(abs(max(gridn) - 1.f) < 1e-6f);
      }
    }
  }
  {  // Random samples of unity field all reproduce unity.
    for (const char* boundary : {"reflect", "wrap"}) {
      for (const char* filter_name : {"cardinal3", "omoms3"}) {
        const Grid<D, float> grid(dims, 1.f);
        const Sampler<D, float> sampler(grid, {.filter = filter_name, .boundary = boundary});
        for_int(i, 10) {
          Vec<float, D> p;
          for_int(d, D) p[d] = Random::G.unif();
          assertx(abs(sampler(p) - 1.f) < 1e-6f);
        }
      }
    }
  }
  if (product(dims) <= 30) {  // Interpolating filters do interpolate.
    Grid<D, float> ogrid(dims);
    for (float& e : ogrid) e = Random::G.unif();
    if (0) SHOW(ogrid);
    for (const Filter* pfilter : filters) {
      const Filter& ofilter = *pfilter;
      if (ofilter.is_impulse()) continue;         // Cannot be used in sample_domain().
      if (!ofilter.is_interpolating()) continue;  // (skip mitchell)
      // The boundary rules and grid types (reflect on a primal grid is the former reflected101).
      for (const auto& [boundary, gridtype] :
           {std::pair{"reflect", Gridtype::dual}, std::pair{"wrap", Gridtype::dual},
            std::pair{"clamp", Gridtype::dual}, std::pair{"reflect", Gridtype::primal},
            std::pair{"wrap", Gridtype::primal}}) {
        if (gridtype == Gridtype::primal && min(ogrid.dims()) < 2) continue;
        const Sampler<D, float> sampler(ogrid, {.gridtype = gridtype, .filter = ofilter, .boundary = boundary});
        for (const Vec<int, D> u : range(ogrid.dims())) {
          // On a primal grid, "wrap" replaces the last sample by the first one.
          if (gridtype == Gridtype::primal && string(boundary) == "wrap" && max(u - ogrid.dims() + 1) == 0) continue;
          Vec<float, D> p;
          for_int(d, D) p[d] =
              gridtype == Gridtype::dual ? (u[d] + .5f) / ogrid.dim(d) : float(u[d]) / (ogrid.dim(d) - 1);
          const float oval = ogrid[u];
          const float nval = sampler(p);
          if (!(abs(nval - oval) < 1e-6f)) assertnever(SSHOW(ofilter.name(), boundary, gridtype, u, p, oval, nval));
        }
      }
    }
  }
}

void test_resize_basics() {
  if (0) {
    Matrix<float> mat = {{1.f, 1.f, 2.f}, {1.f, 1.f, 1.f}, {1.f, 10.f, 1.f}};
    SHOW(mat);
    const ResizeOptions<2> primal{.gridtype = Gridtype::primal, .filter = "triangle", .boundary = "reflect"};
    SHOW(resize(mat, V(2, 2), primal));
    SHOW(resize(mat, V(5, 5), primal));
    SHOW(resize(resize(mat, V(5, 5), primal), V(3, 3), primal));
    exit(0);
  }
  {  // Most basic experiment.
    const int D = 2;
    const Grid<D, float> grid(V(2, 2), 1.f);
    const Grid<D, float> gridn = resize(grid, V(3, 3), ResizeOptions<D>{.filter = "impulse", .boundary = "reflect"});
    SHOW(Stat(gridn));
    assertx(abs(min(gridn) - 1.f) < 1e-5f);
    assertx(abs(max(gridn) - 1.f) < 1e-5f);
  }
  {
    SHOW("begin test");
    test_dims(V(9), V(3));
    test_dims(V(2), V(3));
    test_dims(V(1), V(3));
    test_dims(V(9, 5, 3), V(4, 5, 7));
    test_dims(V(3, 9, 5, 4), V(2, 7, 5, 2));
    test_dims(V(2, 1, 5, 3), V(1, 2, 1, 4));
    SHOW("end test");
  }
  {  // Magnification by a non-preprocessed filter matches pointwise evaluation by sample_domain().
    Random random(17);
    Matrix<float> mat(5, 4);
    for (float& e : mat) e = random.unif();
    for (const auto& [filter_name, boundary] :
         {std::pair{"triangle", "reflect"}, std::pair{"cubic", "clamp"}, std::pair{"mitchell", "wrap"}}) {
      const ResizeOptions<2> options{.filter = filter_name, .boundary = boundary};
      for (const Vec2<int> ndims : {V(5, 4), V(9, 11), V(5, 13)}) {
        const Grid<2, float> gridn = resize(mat, ndims, options);
        assertx(gridn.dims() == ndims);
        for (const auto& yx : range(ndims)) {
          const Vec2<float> p((yx[0] + .5f) / ndims[0], (yx[1] + .5f) / ndims[1]);
          const float expected = sample_domain(mat, p, options.sampling());
          if (!(abs(gridn[yx] - expected) < 1e-5f)) assertnever(SSHOW(filter_name, ndims, yx, gridn[yx], expected));
        }
      }
    }
  }
  {  // resize_nearest() in dimensions 1 to 4.
    // 1D
    constexpr SGrid<int, 5> grid1 = V(1, 2, 3, 4, 5);
    SHOW(resize_nearest(grid1.grid_view<1>(), V(1)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(2)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(3)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(4)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(5)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(6)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(10)));
    SHOW(resize_nearest(grid1.grid_view<1>(), V(11)));
    // 2D
    constexpr SGrid<int, 4, 5> grid2 =
        V(V(1, 2, 3, 4, 5), V(6, 7, 8, 9, 10), V(11, 12, 13, 14, 15), V(16, 17, 18, 19, 20));
    SHOW(resize_nearest(grid2.grid_view<2>(), V(2, 3)));
    SHOW(resize_nearest(grid2.grid_view<2>(), V(1, 8)));
    SHOW(resize_nearest(grid2.grid_view<2>(), V(4, 10)));
    // 3D
    constexpr SGrid<int, 2, 2, 5> grid3 = {{{1, 2, 3, 4, 5}, {11, 12, 13, 14, 15}},
                                           {{101, 102, 103, 104, 105}, {111, 112, 113, 114, 115}}};
    SHOW(resize_nearest(grid3.grid_view<3>(), V(2, 1, 5)));
    SHOW(resize_nearest(grid3.grid_view<3>(), V(1, 2, 7)));
    SHOW(resize_nearest(grid3.grid_view<3>(), V(1, 1, 3)));
    SHOW(resize_nearest(grid3.grid_view<3>(), V(2, 2, 3)));
    // 4D
    constexpr SGrid<int, 2, 2, 2, 2> grid4 =
        V(V(V(V(1, 2), V(3, 4)), V(V(5, 6), V(7, 8))), V(V(V(11, 12), V(13, 14)), V(V(15, 16), V(17, 18))));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(2, 2, 2, 2)));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(2, 1, 2, 2)));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(2, 4, 2, 2)));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(1, 2, 5, 2)));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(6, 2, 2, 2)));
    SHOW(resize_nearest(grid4.grid_view<4>(), V(3, 2, 2, 5)));
  }
  {  // Primal scaling with the (interpolating) triangle filter reproduces a linear ramp.
    const Grid<1, float> ramp = grid_from_flat(V(5), range(5) | views::transform([](int i) { return i / 4.f; }));
    const Grid<1, float> ramp2 =
        resize(ramp, V(9), ResizeOptions<1>{.gridtype = Gridtype::primal, .filter = "triangle", .boundary = "clamp"});
    for_int(i, 9) assertx(abs(ramp2[i] - i / 8.f) < 1e-6f);
    const Grid<2, float> grid(V(3, 3), 2.f);
    const Grid<2, float> grid2 = resize(
        grid, V(5, 7), ResizeOptions<2>{.gridtype = Gridtype::primal, .filter = "cardinal3", .boundary = "reflect"});
    for (const float e : grid2) assertx(abs(e - 2.f) < 1e-5f);
  }
  {  // Nearest-filter scaling to the same dimensions copies, and to a zero-size grid yields an empty grid.
    const Grid<2, int> grid = grid_from_flat(V(2, 3), range(6));
    assertx(ranges::equal(resize_nearest(grid, V(2, 3)), grid));
    const Grid<2, int> grid0 = resize_nearest(grid, V(0, 3));
    assertx(grid0.dims() == V(0, 3) && grid0.empty());
  }
  {  // Pointwise evaluation with the triangle filter is linear interpolation, with boundary rules outside.
    const Grid<1, float> grid = {0.f, 10.f, 20.f, 40.f};
    const float cval = 100.f;
    const SamplingOptions<1> filterb_clamp{.filter = "triangle", .boundary = "clamp"};
    const SamplingOptions<1> filterb_border{.filter = "triangle", .boundary = "border"};
    const SamplingOptions<1> filterb_wrap{.filter = "triangle", .boundary = "wrap"};
    const SamplingOptions<2> options2_clamp{.filter = "triangle", .boundary = "clamp"};
    SHOW(sample_grid(grid, V(0.f), filterb_clamp), sample_grid(grid, V(1.5f), filterb_clamp),
         sample_grid(grid, V(2.25f), filterb_clamp), sample_grid(grid, V(-1.f), filterb_clamp),
         sample_grid(grid, V(4.f), filterb_clamp));
    SHOW(sample_grid(grid, V(-.5f), filterb_border, &cval), sample_grid(grid, V(3.5f), filterb_wrap));
    SHOW(sample_domain(grid, V(.5f), filterb_clamp), sample_domain(grid, V(.125f), filterb_clamp));
    const Grid<2, float> grid2 = {{0.f, 1.f}, {2.f, 3.f}};
    SHOW(sample_grid(grid2, V(.5f, .5f), options2_clamp), sample_grid(grid2, V(1.f, .25f), options2_clamp));
  }
  {  // The digital filter preserves a constant grid (its kernel is a partition of unity).
    Grid<2, float> grid(V(4, 5), 1.f);
    apply_digital_filter(GridView<2, float>(grid),
                         SamplingOptions<2>{.filter = V("cardinal3", "omoms3"), .boundary = V("reflect", "wrap")});
    for (const float e : grid) assertx(abs(e - 1.f) < 1e-5f);
    // The digital filter along a dimension of size 1 (with reflect) is the identity.
    Grid<2, float> grid1(V(1, 1), 5.f);
    apply_digital_filter(GridView<2, float>(grid1), SamplingOptions<2>{.filter = "cardinal3", .boundary = "reflect"});
    assertx(abs((grid1[0, 0]) - 5.f) < 1e-5f);
    // The inverse convolution along dimension 0 commutes with the extraction of a column.
    Grid<2, float> grid2(V(6, 2));
    for_int(y, 6) grid2[y, 0] = grid2[y, 1] = float(y * y);
    Grid<1, float> column = grid_from_flat(V(6), grid_column<0>(CGridView<2, float>(grid2), V(0, 0)));
    apply_digital_filter(GridView<2, float>(grid2), SamplingOptions<2>{.filter = "cardinal3", .boundary = "reflect"});
    apply_digital_filter(GridView<1, float>(column), SamplingOptions<1>{.filter = "cardinal3", .boundary = "reflect"});
    for_int(y, 6) {
      const float tolerance = 1e-5f * (1.f + abs(column[y]));
      assertx(abs(grid2[y, 0] - column[y]) < tolerance && abs(grid2[y, 1] - column[y]) < tolerance);
    }
  }
}

void test_filters() {
  {  // Old names and single-letter shortcuts remain aliases of the resampler names.
    for (const auto& [alias, name] :
         {std::pair{"keys", "cubic"}, std::pair{"spline", "cardinal3"}, std::pair{"omoms", "omoms3"},
          std::pair{"justspline", "bspline3"}, std::pair{"lanczos6", "lanczos3"}, std::pair{"hamming6", "hamming3"},
          std::pair{"k", "cubic"}, std::pair{"s", "cardinal3"}, std::pair{"o", "omoms3"}, std::pair{"l", "lanczos3"},
          std::pair{"h", "hamming3"}, std::pair{"i", "impulse"}, std::pair{"b", "box"}, std::pair{"t", "triangle"},
          std::pair{"q", "quadratic"}, std::pair{"m", "mitchell"}, std::pair{"g", "gaussian"},
          std::pair{"p", "preprocess"}})
      assertx(Filter::get(alias).name() == name);
    assertx(&Filter::get("cardinal3").digital_filter_kernel() == &Filter::get("bspline3"));
    assertx(&Filter::get("omoms3").digital_filter_kernel() == &Filter::get("justomoms"));
    assertx(&Filter::get("cubic").digital_filter_kernel() == &Filter::get("cubic"));
    assertx(Filter::get("cardinal5").requires_digital_filter() && !Filter::get("cubic").requires_digital_filter());
    for (const string name : {"sharpcubic", "cardinal5", "omoms5", "lanczos10", "kaiser3", "bspline5", "justomoms5"})
      SHOW(name, Filter::get(name).radius(), Filter::get(name).func()(0.), Filter::get(name).func()(.5));
    SHOW(Filter::get("hamming3").func()(.5));  // The Hamming window uses a0 = 25 / 46, as in resampler.
  }
  {  // Boundary rules fold the exterior taps of a weight row into interior samples.
    assertx(Boundary::get("reflected").name() == "reflect" && Boundary::get("r").name() == "reflect");
    assertx(Boundary::get(Extension::wrap).name() == "wrap" && Boundary::get("periodic").name() == "wrap");
    assertx(Boundary::get("border").uses_cval() && !Boundary::get("clamp").uses_cval());
    assertx(Boundary::get("auto").is_auto() && !Boundary::get("reflect").is_auto());
    for (const string name : {"reflect", "wrap", "clamp", "border"}) {
      for (const Gridtype gridtype : {Gridtype::dual, Gridtype::primal}) {
        Array<int> indices;
        Array<float> folded;
        Boundary::get(name).fold(-2, Array<float>{.1f, .2f, .3f, .4f}, 3, gridtype, .5, 0., indices, folded);
        SHOW(name, gridtype, indices, folded);  // Taps at indices -2, -1, 0, 1 of a grid of 3 samples.
      }
    }
  }
  if (1) {
    const string name = "hamming3";
    const Filter& filter = Filter::get(name);
    KernelFunc func = filter.func();
    const double radius = filter.radius();
    const int n = 30;
    for_int(i, n) {
      const double x = ((double(i) / n) - .5) * radius * 1.1 + 1e-14;
      showf("func(%12f)=%12f\n", x, func(x));
    }
  }
  if (1) {
    for (string name : {"box", "triangle", "quadratic", "mitchell", "cubic", "sharpcubic", "cardinal3", "cardinal5",
                        "omoms3", "omoms5", "gaussian", "lanczos3", "lanczos5", "lanczos10", "hamming3", "kaiser3"}) {
      const Filter& filter = Filter::get(name);
      SHOW(filter.name());
      assertx(filter.name() == name);
      KernelFunc func = filter.func();
      const double radius = filter.radius();
      const bool is_partition_of_unity = filter.is_partition_of_unity();
      SHOW(name);
      const int n = 100'000;
      {
        double sum = 0., xo = 0.;
        for_int(i, n) {
          const double x = ((i + .5) / n - .5) * 2. * radius * (1 - 1e-10);
          sum += func(x);
          if (i) assertx(abs(x - xo) < .01);  // Verify that the function is continuous.
          xo = x;
        }
        sum = sum / double(n) * (2. * radius);
        SHOW(sum);
        assertx(abs(sum - 1.) < (filter.is_unit_integral() ? 1e-5 : .01));
      }
      {
        Stat stat;
        for_int(i, n) {
          const double x = (i + .5) / n - .5;
          double sum = 0.;
          for_intL(j, -10, 10 + 1) {
            const double xx = x + double(j);
            if (abs(xx) <= radius) sum += func(xx);
          }
          // For same Stat sd results between CONFIG=win (debug) and others (release).
          const float float_sum = float(sum);
          stat.enter(float_sum);
          assertw(abs(sum - 1.) < (is_partition_of_unity ? 1e-5 : .07));  // Gaussian needs .07.
        }
        if (1) SHOW(stat);
      }
    }
  }
  if (1) {
    SHOW(Filter::get("cardinal3").func()(0.));
    SHOW(Filter::get("cardinal3").func()(1.));
    SHOW(Filter::get("cardinal3").func()(2.));
    SHOW(Filter::get("omoms3").func()(0.));
    SHOW(Filter::get("omoms3").func()(1.));
    SHOW(Filter::get("omoms3").func()(2.));
  }
}

bool equal_grids(const auto& g1, const auto& g2) { return g1.dims() == g2.dims() && ranges::equal(g1, g2); }

void show_pixels(const string& name, CMatrixView<Pixel> matrix) {
  showf("%s (%dx%d):\n", name.c_str(), matrix.ysize(), matrix.xsize());
  for_int(y, matrix.ysize()) {
    showf(" ");
    for_int(x, matrix.xsize()) {
      const Pixel& pix = matrix[y, x];
      showf(" (%d %d %d %d)", pix[0], pix[1], pix[2], pix[3]);
    }
    showf("\n");
  }
}

ResizeOptions<2> reflect_options(const string& filter_name) { return {.filter = filter_name, .boundary = "reflect"}; }

Matrix<Pixel> scaled(CMatrixView<Pixel> matrix, const Vec2<int>& dims, const string& filter_name) {
  return resize(matrix, dims, reflect_options(filter_name));
}

void test_pixels() {
  // Pixel values are multiples of 4, so that the filtered values used below are integers.
  Matrix<Pixel> matrix(V(4, 4));
  for_int(y, 4) for_int(x, 4) {
    matrix[y, x] = Pixel(narrow_cast<uint8_t>(y * 64 + x * 16), narrow_cast<uint8_t>(x * 8), 200, 252);
  }
  show_pixels("matrix", matrix);
  {
    // Same size with an interpolating filter: a copy.
    assertx(equal_grids(scaled(matrix, V(4, 4), "triangle"), matrix));
  }
  {
    // Trivial magnification by 2 (box and impulse) replicates each pixel.
    const Matrix<Pixel> nmatrix = scaled(matrix, V(8, 8), "box");
    for_int(y, 8) for_int(x, 8) assertx((nmatrix[y, x] == matrix[y / 2, x / 2]));
    assertx(equal_grids(scaled(matrix, V(8, 8), "impulse"), nmatrix));
  }
  {
    // Trivial minification by 2 and by 4 averages blocks with rounding.
    const Matrix<Pixel> nmatrix2 = scaled(matrix, V(2, 2), "box");
    show_pixels("box 2x2", nmatrix2);
    for_int(y, 2) for_int(x, 2) for_int(z, 4) {
      int sum = 0;
      for_int(dy, 2) for_int(dx, 2) sum += matrix[y * 2 + dy, x * 2 + dx][z];
      assertx(nmatrix2[y, x][z] == (sum + 2) / 4);
    }
    const Matrix<Pixel> nmatrix1 = scaled(matrix, V(1, 1), "box");
    show_pixels("box 1x1", nmatrix1);
  }
  {
    // Trivial minification by other integer factors (here 3 and 2) uses the general block average.
    Matrix<Pixel> matrix2(V(6, 4));
    for_int(y, 6) for_int(x, 4) matrix2[y, x] = Pixel(narrow_cast<uint8_t>(y * 40 + x), 0, 255, 255);
    const Matrix<Pixel> nmatrix = scaled(matrix2, V(2, 2), "box");
    show_pixels("box 6x4 -> 2x2", nmatrix);
    for_int(y, 2) for_int(x, 2) {
      int sum = 0;
      for_int(dy, 3) for_int(dx, 2) sum += matrix2[y * 3 + dy, x * 2 + dx][0];
      assertx(nmatrix[y, x][0] == (sum + 3) / 6);
    }
  }
  {
    // The integer fast paths agree with floating-point resizing, also for the options that must bypass them.
    Random random(23);
    Matrix<Pixel> matrix2(V(24, 24));
    for (Pixel& pixel : matrix2) for_int(z, 4) pixel[z] = uint8_t(random.get_uint64() % 256);
    Matrix<Vector4> matrix2f(matrix2.dims());
    convert(matrix2, matrix2f);
    const Pixel cval(10, 20, 30, 255);
    const Vector4 fcval(cval);
    for (const char* filter_name : {"box", "impulse"}) {
      using Options = ResizeOptions<2>;
      for (const Options& options : {
               Options{.filter = filter_name},
               Options{.gridtype = Gridtype::primal, .filter = filter_name},
               Options{.filter = filter_name, .dst_gridtype = PerDim<Gridtype, 2>(Gridtype::primal)},
               Options{.filter = filter_name, .boundary = "border", .scale = .5},
               Options{.filter = filter_name, .boundary = "border", .translate = .25},
           }) {
        for (const auto& dims : {V(48, 48), V(24, 24), V(12, 12), V(8, 8), V(6, 6), V(4, 12)}) {
          const Matrix<Pixel> nmatrix = resize(matrix2, dims, options, &cval);
          Matrix<Pixel> expected(dims);
          convert(resize(matrix2f, dims, options, &fcval), expected);
          for (const size_t i : range(nmatrix.size()))  // The integer rounding may differ by one.
            for_int(z, 4) assertx(abs(int{nmatrix.flat(i)[z]} - int{expected.flat(i)[z]}) <= 1);
        }
      }
    }
  }
  {
    // A nontrivial filter goes through floating-point resampling; a constant image stays constant.
    show_pixels("triangle 2x2", scaled(matrix, V(2, 2), "triangle"));
    show_pixels("triangle 2x8", scaled(matrix, V(2, 8), "triangle"));
    Matrix<Pixel> constant(V(3, 5), Pixel(10, 20, 30, 40));
    for (const auto& dims : {V(3, 5), V(6, 10), V(7, 2)}) {
      for (const char* filter_name : {"triangle", "mitchell"}) {
        const Matrix<Pixel> nmatrix = scaled(constant, dims, filter_name);
        for (const Pixel& pix : nmatrix) assertx(pix == Pixel(10, 20, 30, 40));
      }
    }
  }
  {
    // A 3D grid is scaled frame by frame.
    Grid<3, Pixel> grid(V(2, 4, 4));
    grid[0].assign(matrix);
    for_int(y, 4) for_int(x, 4) grid[1][y, x] = Pixel::gray(narrow_cast<uint8_t>(x * 60));
    const Grid<3, Pixel> ngrid = resize_slices(grid, V(2, 8), reflect_options("triangle"));
    assertx(ngrid.dims() == V(2, 2, 8));
    for_int(f, 2) assertx(equal_grids(ngrid[f], scaled(grid[f], V(2, 8), "triangle")));
    Matrix<Pixel> frame(V(2, 8));
    resize_to(grid[1], reflect_options("triangle"), nullptr, frame);
    assertx(equal_grids(frame, ngrid[1]));
    // Many small slices are processed in parallel.
    Random random(29);
    Grid<3, Pixel> slices(V(200, 9, 7));
    for (Pixel& pixel : slices) for_int(z, 4) pixel[z] = uint8_t(random.get_uint64() % 256);
    const Grid<3, Pixel> nslices = resize_slices(slices, V(5, 12), reflect_options("cardinal3"));
    for_int(i, slices.dim(0)) assertx(equal_grids(nslices[i], scaled(slices[i], V(5, 12), "cardinal3")));
    show_pixels("frame 1", ngrid[1]);
  }
}

// Resample a matrix through an affine map of its unit domain, e.g. a rotation about its center.
void test_transform() {
  Matrix<float> m(V(7, 7), 0.f);  // The center sample (3, 3) lies at the center of the domain.
  for (const Vec2<int> u : range(m.dims())) m[u] = float(u[0] * 10 + u[1]);
  const Frame frame = Frame::rotation(2, D_TAU / 8);  // Rotate by 45 degrees.
  Matrix<float> nm(m.dims());
  const float cval = -1.f;
  transform(m, frame, SamplingOptions<2>{.filter = "cubic", .boundary = "constant"}, nm, &cval);
  SHOW(nm);
  assertx(nm[0, 0] == cval && nm[6, 6] == cval);  // The corners map outside the domain.
  assertx(abs(nm[3, 3] - m[3, 3]) < 1e-3f);       // The center is a fixed point of the rotation.
}

}  // namespace

int main() {
  {  // Gamma transfer functions.
    assertx(Gamma::get("power2").decode(.5f) == .25f);
    assertx(Gamma::get("identity").decode(.3f) == .3f && Gamma::get("identity").encode(.3f) == .3f);
    SHOW(Gamma::get("srgb").decode(.5f), Gamma::get("srgb").encode(.25f));
    SHOW(Gamma::get("power22").decode(.5f), Gamma::get("power22").encode(.25f));
    for (const string name : {"identity", "power2", "power22", "srgb"}) {
      const Gamma& gamma = Gamma::get(name);
      assertx(gamma.name() == name);
      for_int(i, 256) {
        const float x = i / 255.f;
        assertx(abs(gamma.encode(gamma.decode(x)) - x) < 1e-6f);
      }
      assertx(gamma.decode(0.f) == 0.f && abs(gamma.decode(1.f) - 1.f) < 1e-6f);
      const CArrayView<float> table = gamma.decode_table_uint8();
      assertx(table.num() == 256 && table[0] == 0.f && abs(table[255] - 1.f) < 1e-6f);
      assertx(table[128] == gamma.decode(128 / 255.f));
    }
    assertx(Gamma::get("power2").decode(.5) == .25);  // The double overload.
  }
  {  // Options structs: per-dimension fields broadcast from one value or take a Vec, and parse names at construction.
    const PerDim<FilterRef, 2> filters = "cubic";
    assertx(filters[0]->name() == "cubic" && filters[1]->name() == "cubic");
    const string filter_name = "lanczos3";  // A name held in a string also converts.
    assertx(ResizeOptions<1>{.filter = filter_name}.filter[0]->name() == "lanczos3");
    const ResizeOptions<2> options{.filter = V("cubic", "triangle"), .boundary = "clamp", .scale = .5};
    assertx(options.filter[1]->name() == "triangle" && options.boundary[0]->name() == "clamp");
    assertx(options.prefilter[0]->is_auto() && options.gridtype[1] == Gridtype::dual && options.scale[1] == .5);
    assertx(options.gamma->is_identity() && !options.dst_gridtype && !options.dim_order && options.translate[0] == 0.);
    const SamplingOptions<2> sampling = options.sampling();
    assertx(sampling.filter[1]->name() == "triangle" && sampling.boundary[1]->name() == "clamp");
    assertx(SamplingOptions<3>{}.filter[2]->name() == "cubic" && SamplingOptions<3>{}.boundary[0]->is_auto());
    const Filter& my_filter = Filter::get("mitchell");
    assertx(ResizeOptions<1>{.filter = my_filter}.filter[0].ptr == &my_filter);
    SHOW(options.filter, options.boundary, options.gamma);
  }
  {  // Primal grids and per-dimension kernels and rules.
    Grid<1, float> ramp(V(5));
    for_int(i, 5) ramp[i] = float(i * i);
    SHOW(
        resize(ramp, V(9), ResizeOptions<1>{.gridtype = Gridtype::primal, .filter = "triangle", .boundary = "clamp"}));
    // On a primal grid, "reflect" is the 101 reflection (the boundary sample is not repeated), as in resampler.
    SHOW(resize(ramp, V(9), ResizeOptions<1>{.gridtype = Gridtype::primal, .filter = "cubic", .boundary = "reflect"}));
    Random random(17);
    Grid<3, float> grid(V(4, 5, 3));
    for (float& e : grid) e = random.unif();
    const ResizeOptions<3> options{.filter = V("cubic", "triangle", "box"), .boundary = V("reflect", "wrap", "clamp")};
    for (const Vec3<int> ndims : {V(7, 2, 6), V(4, 9, 1), V(2, 2, 2)})
      SHOW(ndims, round_fraction_digits(float(sum(resize(grid, ndims, options))), 100.f));
  }
  {  // A single output sample gets a hard cutoff to cval (no antialiased transition), as in resampler.
    Grid<1, float> ramp(V(5));
    for_int(i, 5) ramp[i] = float(i);
    const float cval = -7.f;
    const ResizeOptions<1> options{.filter = "triangle", .boundary = "constant", .translate = .8};
    assertx(resize(ramp, V(1), options, &cval)[0] == cval);  // The sample at .5 maps to -.3, outside the domain.
  }
  {  // Resizer: rows of precomputed weights, with the boundary taps folded into interior samples.
    const Resizer<1> resizer(V(3), V(7), {.filter = "cubic", .boundary = "wrap"});
    for_int(i, 7) {
      const Resizer<1>::Row row = resizer.row(0, i);
      SHOW(i, row.index0, row.indices, row.weights, row.cval_weight);
      assertx(row.indices.num() == 4 && row.weights.num() == 4);  // The window of 4 taps is never interior.
      assertx(abs(sum(row.weights) - 1.f) < 1e-6f);
    }
    Grid<1, float> grid(V(3));
    grid[0] = 1.f, grid[1] = 2.f, grid[2] = 4.f;
    const Grid<1, float> result = resizer.apply(grid);
    assertx(ranges::equal(result, resize(grid, V(7), ResizeOptions<1>{.filter = "cubic", .boundary = "wrap"})));
    SHOW(result);
    const Grid<1, float> ones(V(3), 1.f);  // The resizer applies to any grid of the same dimensions.
    assertx(abs(max(resizer.apply(ones)) - 1.f) < 1e-6f && abs(min(resizer.apply(ones)) - 1.f) < 1e-6f);
    const Resizer<1> resizer2(V(3), V(7), {.filter = "triangle", .boundary = "border"});
    assertx(resizer2.row(0, 0).cval_weight > 0.f && resizer2.row(0, 3).cval_weight == 0.f);
    const float cval = 10.f;
    SHOW(resizer2.apply(grid, &cval));
    assertx(resizer2.apply(grid, &cval)[0] > 3.f);  // The border value (10) shows at the ends: .286 * 10 + .714 * 1.
    // The rules that alter only the boundary rows ("natural" here) keep the dense weights of the interior rows.
    const Resizer<1> resizer3(V(100), V(201), {.filter = "cubic", .boundary = "natural"});
    assertx(resizer3.row(0, 100).indices.empty() && resizer3.row(0, 0).indices.num());
  }
  {  // Sampler: point reconstruction with any kernel (after its digital filter) and boundary rule.
    Random random(31);
    Matrix<float> mat(5, 4);
    for (float& e : mat) e = random.unif();
    const float cval = .25f;
    for (const auto& [filter_name, boundary_name] :
         {std::pair{"triangle", "reflect"}, std::pair{"cubic", "clamp"}, std::pair{"cardinal3", "reflect"},
          std::pair{"cardinal3", "border"}, std::pair{"omoms5", "natural"}, std::pair{"lanczos3", "wrap"},
          std::pair{"cubic", "linear"}}) {
      const SamplingOptions<2> options{.filter = filter_name, .boundary = boundary_name};
      const Sampler<2, float> sampler(mat, options, &cval);
      for (const Vec2<int> u : range(mat.dims())) {  // Interpolating kernels reproduce the samples.
        const Vec2<float> p((u[0] + .5f) / 5.f, (u[1] + .5f) / 4.f);
        assertx(abs(sampler(p) - mat[u]) < 1e-5f);
        assertx(abs(sampler.at_grid(convert<float>(u)) - mat[u]) < 1e-5f);
      }
      const Vec2<int> ndims(9, 11);  // Magnification by resize() matches point sampling.
      const Grid<2, float> gridn =
          resize(mat, ndims, ResizeOptions<2>{.filter = filter_name, .boundary = boundary_name}, &cval);
      for (const Vec2<int> yx : range(ndims)) {
        const Vec2<float> p((yx[0] + .5f) / ndims[0], (yx[1] + .5f) / ndims[1]);
        if (!(abs(gridn[yx] - sampler(p)) < 1e-5f))
          assertnever(SSHOW(filter_name, boundary_name, yx, gridn[yx], sampler(p)));
      }
      if (!options.filter[0]
               ->requires_digital_filter())  // (sample_domain() asserts that no digital filter is needed.)
        assertx(sample_domain(mat, V(.3f, .6f), options, &cval) == sampler(V(.3f, .6f)));
    }
    {  // A primal grid: the samples lie at i / (n - 1).
      const Sampler<2, float> sampler(mat, {.gridtype = Gridtype::primal, .filter = "cubic", .boundary = "reflect"});
      for (const Vec2<int> u : range(mat.dims())) assertx(abs(sampler(V(u[0] / 4.f, u[1] / 3.f)) - mat[u]) < 1e-5f);
    }
    {  // The "tile" rule maps the point into the unit domain before reconstruction.
      const Sampler<2, float> sampler(mat, {.filter = "cubic", .boundary = "tile"});
      assertx(abs(sampler(V(1.1f, -.4f)) - sampler(V(.1f, .6f))) < 1e-5f);
    }
    {  // A point outside the domain gets cval with "constant", and the reflected value with "reflect".
      const Sampler<2, float> constant(mat, {.filter = "cubic", .boundary = "constant"}, &cval);
      assertx(constant(V(-.2f, .5f)) == cval && constant(V(.5f, 1.1f)) == cval);
      const Sampler<2, float> reflect(mat, {.filter = "cubic", .boundary = "reflect"});
      assertx(abs(reflect(V(-.2f, .5f)) - reflect(V(.2f, .5f))) < 1e-6f);
    }
  }
  {  // resample(): reconstruction at a grid of unit-domain coordinates.
    Random random(5);
    Grid<2, Vector4> grid(V(5, 7));
    for (Vector4& e : grid) {  // (Sequenced, because the evaluation order of arguments varies across compilers.)
      const float r = random.unif(), g = random.unif(), b = random.unif();
      e = Vector4(r, g, b, 1.f);
    }
    Grid<2, Vec2<float>> coords(grid.dims());  // The identity: the dual sample positions.
    for (const Vec2<int> u : range(grid.dims())) coords[u] = (convert<float>(u) + .5f) / convert<float>(grid.dims());
    const Grid<2, Vector4> same = resample(grid, coords, {.filter = "lanczos3"});
    for (const Vec2<int> u : range(grid.dims())) assertx(dist(same[u], grid[u]) < 1e-5f);
    Grid<1, Vec2<float>> line(V(6));  // A line of points crossing the boundary x = 1 of the domain.
    for_int(i, 6) line[i] = V(.5f, .9f + i * .05f);
    const Vector4 cval(0.f, 0.f, 0.f, 0.f);
    const Grid<1, Vector4> along = resample(grid, line, {.filter = "cubic", .boundary = "constant"}, &cval);
    SHOW(along);
    // The transition to cval (alpha 1, 1, .5, 0, 0, 0) is antialiased and monotone.
    for_int(i, 5) assertx(along[i][3] >= along[i + 1][3] - 1e-6f);
    assertx(abs(along[0][3] - 1.f) < 1e-6f && abs(along[2][3] - .5f) < 1e-6f && along[5][3] == 0.f);
  }
  {  // Integer sample types are decoded with the gamma, resampled, and encoded with rounding and clamping.
    Grid<1, uint8_t> g8(V(4));
    g8[0] = 0, g8[1] = 100, g8[2] = 200, g8[3] = 255;
    const Grid<1, uint8_t> r8 = resize(g8, V(7), ResizeOptions<1>{.filter = "triangle"});
    SHOW(convert<int>(r8));
    Grid<1, float> f(V(4));
    for_int(i, 4) f[i] = g8[i] / 255.f;
    const Grid<1, float> rf = resize(f, V(7), ResizeOptions<1>{.filter = "triangle"});
    for_int(i, 7) assertx(r8[i] == uint8_t(clamp(rf[i], 0.f, 1.f) * 255.f + .5f));
    Grid<1, uint8_t> two(V(2));
    two[0] = 0, two[1] = 255;  // The midpoint is 128 in the encoded space but sqrt(.5) * 255 = 180 with power2.
    assertx(resize(two, V(3), ResizeOptions<1>{.filter = "triangle"})[1] == 128);
    assertx(resize(two, V(3), ResizeOptions<1>{.filter = "triangle", .gamma = "power2"})[1] == 180);
    Grid<1, uint16_t> g16(V(4));  // The overshoot of the cubic kernel saturates at the maximum value.
    g16[0] = 0, g16[1] = 30000, g16[2] = 65535, g16[3] = 65535;
    const Grid<1, uint16_t> r16 = resize(g16, V(9), ResizeOptions<1>{.filter = "cubic"});
    SHOW(r16);
    assertx(max(r16) == 65535 && r16[0] == 0);
    Grid<1, uint32_t> g32(V(4));
    g32[0] = 0, g32[1] = 1'000'000'000u, g32[2] = 4294967295u, g32[3] = 4294967295u;
    const Grid<1, uint32_t> r32 = resize(g32, V(9), ResizeOptions<1>{.filter = "cubic", .gamma = "power2"});
    SHOW(r32);
    // (The float32 kernel weights limit the precision of 32-bit samples to about 2^-24 relative.)
    assertx(max(r32) == 4294967295u && r32[0] == 0 && r32[8] > 4294967295u - 512u);
    Grid<1, Vec3<uint16_t>> gv(V(3));
    gv[0] = convert<uint16_t>(V(0, 100, 65535)), gv[1] = convert<uint16_t>(V(1000, 200, 0));
    gv[2] = convert<uint16_t>(V(2000, 300, 65535));
    SHOW(resize(gv, V(5), ResizeOptions<1>{.filter = "triangle", .gamma = "srgb"}));
    Matrix<Pixel> pix(V(4, 4), Pixel(255, 255, 255, 255));  // The left half is white and the right half black.
    for (const Vec2<int> u : range(pix.dims()))
      if (u[1] >= 2) pix[u] = Pixel(0, 0, 0, 255);
    const Sampler<2, Pixel> sampler(pix, {.filter = "cubic"});
    assertx(sampler(V(.5f, .3125f)) == Pixel(255, 255, 255, 255));  // Overshoot above 255 is clamped.
    assertx(sampler(V(.5f, .6875f)) == Pixel(0, 0, 0, 255));        // Undershoot below 0 is clamped.
    const Sampler<2, Pixel> sampler2(pix, {.filter = "triangle", .gamma = "power2"});
    SHOW(sampler2(V(.5f, .5f)));  // The blend of white and black in linear space, encoded back: 180.
    assertx(sampler2(V(.5f, .5f))[0] == 180);
    // An identity resize copies the samples exactly, whatever the gamma.
    assertx(ranges::equal(resize(pix, pix.dims(), ResizeOptions<2>{.filter = "cubic", .gamma = "srgb"}), pix));
    const Grid<2, Pixel> near = resize(pix, V(7, 5), ResizeOptions<2>{.filter = "impulse"});  // An exact gather.
    for (const Vec2<int> u : range(near.dims())) {
      Vec2<int> src;
      for_int(d, 2) src[d] = int(floor((u[d] + .5) / near.dim(d) * pix.dim(d)));
      assertx(near[u] == pix[src]);
    }
  }
  {  // The accuracy of repeated resizing (64 -> 65 -> 64) of a smooth field with the cardinal cubic B-spline.
    Matrix<Vector4> matrix(V(64, 64));
    for (const Vec2<int> u : range(matrix.dims()))
      matrix[u] = Vector4(std::sin(u[0] * .3f) * std::cos(u[1] * .2f) * .5f + .5f);
    Matrix<Vector4> omatrix(matrix.dims());
    omatrix.assign(matrix);
    const ResizeOptions<2> options{.filter = "cardinal3", .boundary = "reflect"};
    for_int(i, 10) {
      matrix = resize(matrix, V(65, 65), options, implicit_cast<const Vector4*>(nullptr), std::move(matrix));
      matrix = resize(matrix, V(64, 64), options, implicit_cast<const Vector4*>(nullptr), std::move(matrix));
    }
    float max_error = 0.f;
    double sum2 = 0.;
    for (const Vec2<int> u : range(matrix.dims())) {
      for_int(c, 4) {
        const float e = abs(matrix[u][c] - omatrix[u][c]);
        max_error = max(max_error, e), sum2 += double(e) * e;
      }
    }
    const float rms_error = float(sqrt(sum2 / (matrix.size() * 4)));
    SHOW(round_fraction_digits(max_error, 100.f), round_fraction_digits(rms_error, 100.f));
    assertx(max_error < .02f && rms_error < .005f);
  }
  {  // Parity with the Python package resampler.
    for (const std::string_view parity_case : k_parity_cases) check_parity(string(parity_case));
    // Every output sample maps outside the source domain: the result is cval, not NaN.
    check_parity("resize natural cubic dual dual 0.5 2 3 4 = -1 -1 -1 -1");
  }
  {  // The digital filter of a cardinal spline on a primal grid of 2 samples with "wrap" (period 1) is well-posed.
    const Grid<1, double> two(V(2), 1.);
    const ResizeOptions<1> options{.gridtype = Gridtype::primal, .filter = "cardinal3", .boundary = "wrap"};
    const Grid<1, double> result = resize(two, V(5), options);
    SHOW(result);
    for (const double v : result) assertx(abs(v - 1.) < 1e-6);
  }
  {  // uniform_resize() preserves the aspect ratio (the doctests of resampler.uniform_resize).
    const Grid<2, double> ones2(V(2, 2), 1.);
    SHOW(uniform_resize(ones2, V(2, 4), ObjectFit::contain, {.filter = "trapezoid"}));
    const Grid<2, double> ones4(V(4, 8), 1.);
    SHOW(uniform_resize(ones4, V(2, 7), ObjectFit::contain, {.filter = "trapezoid"}));
    Grid<2, double> a(V(2, 3));
    for_int(i, 6) a.flat(i) = double(i);
    const Grid<2, double> covered = uniform_resize(a, V(2, 2), ObjectFit::cover, {.filter = "trapezoid"});
    SHOW(covered);
    assertx(abs(covered[0, 0] - .5) < 1e-6 && abs(covered[1, 1] - 4.5) < 1e-6);
  }
  test_resize_basics();
  test_filters();
  test_pixels();
  test_transform();
}
