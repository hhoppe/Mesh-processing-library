// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/GridOp.h"

#include "libHh/Matrix.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Vec.h"
using namespace hh;

int main() {
  {
    const Grid<2, int> grid(V(20, 20), 5);
    assertx(sum(grid) == 2000);
    const Grid<2, int> newgrid = crop(grid, V(0, 0), V(10, 10));
    assertx(newgrid.dims() == V(10, 10));
    assertx(sum(newgrid) == 500);
  }
  {
    Grid<2, Pixel> grid(V(20, 20), Pixel(65, 66, 67, 72));
    assertx(grid[19, 19] == Pixel(65, 66, 67, 72));
    const Extension extension = Extension::reflect;
    const Pixel gcolor(255, 255, 255, 255);
    grid = crop(grid, V(0, 0), V(10, 10), twice(extension), &gcolor);
    assertx(grid.dims() == V(10, 10));
    assertx(grid[9, 9] == Pixel(65, 66, 67, 72));
  }
  {  // Columns along compile-time dimensions.
    constexpr SGrid<int, 2, 2, 2, 2> grid4 =
        V(V(V(V(1, 2), V(3, 4)), V(V(5, 6), V(7, 8))), V(V(V(11, 12), V(13, 14)), V(V(15, 16), V(17, 18))));
    SHOW(grid_column<0>(grid4.grid_view<4>(), V(0, 0, 0, 0)));
    SHOW(grid_column<0>(grid4.grid_view<4>(), V(0, 0, 0, 1)));
    SHOW(grid_column<0>(grid4.grid_view<4>(), V(0, 1, 1, 1)));
    SHOW(grid_column<1>(grid4.grid_view<4>(), V(0, 0, 0, 0)));
    SHOW(grid_column<1>(grid4.grid_view<4>(), V(0, 0, 0, 1)));
    SHOW(grid_column<1>(grid4.grid_view<4>(), V(1, 0, 1, 1)));
    SHOW(grid_column<3>(grid4.grid_view<4>(), V(1, 1, 1, 0)));
  }
  if (1) {
    const Grid<2, Pixel> grid(V(20, 20), Pixel(65, 66, 67, 72));
    CGridView<3, Pixel> view = raise_grid_rank(grid);
    assertx(view.dims() == V(1, 20, 20));
    assertx(view.data() == grid.data());
    assertx(ranges::equal(view[0], grid));
  }
  {  // The runtime-dimension grid_column() matches the compile-time one, and the mutable column writes through.
    Grid<3, int> grid(V(2, 3, 4));
    for (const size_t i : range(grid.size())) grid.flat(i) = int(i);
    for (const auto& u : range(grid.dims())) {
      for_int(d, 3) {
        if (u[d] != 0) continue;
        const CStridedArrayView<int> column = grid_column(CGridView<3, int>(grid), d, u);
        assertx(column.num() == grid.dim(d));
        for_int(i, column.num()) assertx(column[i] == grid[u.with(d, i)]);
      }
      if (u[1] == 0) assertx(ranges::equal(grid_column<1>(CGridView<3, int>(grid), u), grid_column(grid, 1, u)));
    }
    StridedArrayView<int> column = grid_column<0>(GridView<3, int>(grid), V(0, 2, 3));
    for (int& e : column) e = -e;
    SHOW(grid_column(CGridView<3, int>(grid), 0, V(0, 2, 3)));
    grid_column(GridView<3, int>(grid), 2, V(1, 1, 0))[3] = 99;
    assertx((grid[1, 1, 3]) == 99);
  }
  {  // Cropping, including negative crops that grow the grid using each boundary rule.
    const Grid<2, int> grid = grid_from_flat(V(3, 4), range(12));
    const int cval = -1;
    for (const Extension extension :
         {Extension::reflect, Extension::wrap, Extension::clamp, Extension::border, Extension::reflect_primal}) {
      for (const auto& dLU : range(ntimes<4>(-3), ntimes<4>(2))) {
        const Vec2<int> dL = V(dLU[0], dLU[1]), dU = V(dLU[2], dLU[3]);
        const Grid<2, int> newgrid = crop(grid, dL, dU, twice(extension), &cval);
        assertx(newgrid.dims() == grid.dims() - dL - dU);
        for (const auto& yx : range(newgrid.dims())) {
          Vec2<int> yx2 = yx + dL;
          const int expected = grid.map_inside(yx2, twice(extension)) ? grid[yx2] : cval;
          assertx(newgrid[yx] == expected);
        }
      }
    }
    SHOW(crop(grid, V(1, 1), V(0, 2)));  // The fast path, cropping more than dim0.
    SHOW(crop(grid, V(1, 0), V(1, 0)));  // The fastest path, cropping just dim0.
    SHOW(crop(grid, V(-1, -2), V(-1, -2), twice(Extension::reflect)));
    SHOW(crop(grid, V(0, -1), V(0, -1), V(Extension::clamp, Extension::border), &cval));
    // A Extension::undefined dimension (not cropped negatively) combined with a negative crop in another dimension.
    SHOW(crop(grid, V(0, -1), V(0, -1), V(Extension::undefined, Extension::border), &cval));
    SHOW(crop(grid, V(1, -1), V(0, 0), V(Extension::undefined, Extension::wrap)));
    for (const auto& dLU : range(V(0, -3, 0, -3), V(2, 2, 2, 2))) {
      const Vec2<int> dL = V(dLU[0], dLU[1]), dU = V(dLU[2], dLU[3]);
      const Grid<2, int> newgrid = crop(grid, dL, dU, V(Extension::undefined, Extension::reflect_primal));
      assertx(newgrid.dims() == grid.dims() - dL - dU);
      for (const auto& yx : range(newgrid.dims())) {
        int x = yx[1] + dL[1];
        assertx(map_extension(x, grid.dim(1), Extension::reflect_primal));
        assertx(newgrid[yx] == grid[yx[0] + dL[0], x]);
      }
    }
  }
  {  // Assembly of a grid of grids with differing sizes and each alignment.
    Grid<2, Grid<2, int>> grids(V(2, 2));
    grids[0, 0] = Grid<2, int>(V(1, 2), 1);
    grids[0, 1] = Grid<2, int>(V(2, 1), 2);
    grids[1, 0] = Grid<2, int>(V(3, 3), 3);
    grids[1, 1] = Grid<2, int>(V(1, 1), 4);
    for (const Alignment alignment : {Alignment::left, Alignment::center, Alignment::right}) {
      const Grid<2, int> grid = assemble(grids, 0, twice(alignment));
      SHOW(grid);
    }
    SHOW(assemble(grids, 0, V(Alignment::right, Alignment::left)));
    Grid<1, Grid<1, int>> grids1(V(2));
    grids1[0] = Grid<1, int>{1, 2};
    grids1[1] = Grid<1, int>{3, 4, 5};
    SHOW(assemble(grids1));  // Tight packing.
  }
  {  // Conversions between integer and floating-point grids round-trip exactly.
    Grid<1, Pixel> gridu(V(256));
    for_int(i, 256) gridu[i] = Pixel(uint8_t(i), uint8_t(255 - i), uint8_t(i / 2), uint8_t(i * 7));
    Grid<1, Vector4> gridf(gridu.dims());
    convert(gridu, gridf);
    assertx(gridf[0][0] == 0.f && gridf[255][0] == 1.f && gridf[255][1] == 0.f);
    Grid<1, Pixel> gridu2(gridu.dims());
    convert(gridf, gridu2);
    assertx(ranges::equal(gridu, gridu2));
    Grid<2, uint8_t> gridb(V(16, 16));
    for (const size_t i : range(gridb.size())) gridb.flat(i) = uint8_t(i);
    Grid<2, float> gridbf(gridb.dims());
    convert(gridb, gridbf);
    assertx(gridbf[15, 15] == 255.f);
    Grid<2, uint8_t> gridb2(gridb.dims());
    convert(gridbf, gridb2);
    assertx(ranges::equal(gridb, gridb2));
    Grid<1, Vec2<uint8_t>> griduv(V(256));
    for_int(i, 256) griduv[i] = V(uint8_t(i), uint8_t(255 - i));
    Grid<1, Vector4> griduvf(griduv.dims());
    convert(griduv, griduvf);
    Grid<1, Vec2<uint8_t>> griduv2(griduv.dims());
    convert(griduvf, griduv2);
    assertx(ranges::equal(griduv, griduv2));
  }
  {  // Convolution of a pixel grid along each dimension, compared against floating-point evaluation.
    Random random(5);
    Grid<2, Pixel> grid(V(5, 7));
    for (Pixel& pixel : grid) for_int(z, 4) pixel[z] = uint8_t(random.get_uint64() % 256);
    const Pixel cval(255, 0, 0, 255);
    for (const Extension extension :
         {Extension::reflect, Extension::wrap, Extension::clamp, Extension::border, Extension::reflect_primal}) {
      for (const Array<float>& kernel :
           {Array<float>{1.f}, Array<float>{.25f, .5f, .25f}, Array<float>{.1f, .2f, .4f, .2f, .1f},
            Array<float>{.0625f, .0625f, .0625f, .625f, .0625f, .0625f, .0625f}}) {
        const int r = kernel.num() / 2;
        for_int(d, 2) {
          const Grid<2, Pixel> newgrid = convolve_d(grid, d, kernel, extension, &cval);
          const Grid<2, Pixel> newgrid2 = convolve_d<2, false>(grid, d, kernel, extension, &cval);
          assertx(ranges::equal(newgrid, newgrid2));
          for (const auto& yx : range(grid.dims())) {
            Vec4<float> v{};
            for_int(k, kernel.num()) {
              Vec2<int> yx2 = yx.with(d, yx[d] - r + k);
              const Pixel& pixel = grid.map_inside(yx2, twice(extension)) ? grid[yx2] : cval;
              for_int(z, 4) v[z] += kernel[k] * pixel[z];
            }
            for_int(z, 4) assertx(abs(newgrid[yx][z] - v[z]) <= .51f);
          }
        }
      }
    }
    const Grid<2, Pixel> grid1 = convolve_d(grid, 1, Array<float>{1.f}, Extension::reflect);
    assertx(ranges::equal(grid1, grid));
    SHOW(convolve_d(grid, 1, Array<float>{.25f, .5f, .25f}, Extension::clamp)[2]);
  }
}
