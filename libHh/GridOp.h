// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_GRIDOP_H_
#define MESH_PROCESSING_LIBHH_GRIDOP_H_

// General operations on grids.  To resize or resample a grid, see Resample.h.

#include "libHh/Array.h"
#include "libHh/Boundary.h"
#include "libHh/Grid.h"
#include "libHh/ParallelCoords.h"
#include "libHh/Pixel.h"
#include "libHh/StridedArrayView.h"
#include "libHh/Vector4.h"
#include "libHh/Vector4i.h"

#if 0
#include "libHh/Timer.h"
#define HH_GRIDOP_TIMER(name) HH_TIMER(name)
#elif !defined(HH_GRIDOP_TIMER)
#define HH_GRIDOP_TIMER(name)
#endif

namespace hh {

// Create a view (CStridedArrayView) onto the column of the grid (along dimension COL_D) starting at position u0.
template <int COL_D, int D, typename T>
[[nodiscard]] CStridedArrayView<T> grid_column(CGridView<D, T> grid, const Vec<int, D>& u0);

// Create a view (StridedArrayView) onto the column of the grid (along dimension COL_D) starting at position u0.
template <int COL_D, int D, typename T>
[[nodiscard]] StridedArrayView<T> grid_column(GridView<D, T> grid, const Vec<int, D>& u0);

// Create a view (CStridedArrayView) onto the column of the grid (along dimension col_d) starting at position u0.
template <int D, typename T>
[[nodiscard]] CStridedArrayView<T> grid_column(CGridView<D, T> grid, int col_d, const Vec<int, D>& u0);

// Create a view (StridedArrayView) onto the column of the grid (along dimension col_d) starting at position u0.
template <int D, typename T>
[[nodiscard]] StridedArrayView<T> grid_column(GridView<D, T> grid, int col_d, const Vec<int, D>& u0);

// Crop the sides of a D-dimensional grid (dL/dU for lower/upper extents); any negative crop grows the grid
//  and requires the definition of the extensions (and the border value if Extension::border).
template <int D, typename T>
[[nodiscard]] Grid<D, T> crop(CGridView<D, T> grid, const Vec<int, D>& dL, const Vec<int, D>& dU,
                              Vec<Extension, D> extensions = ntimes<D>(Extension::undefined), const T* cval = nullptr);

enum class Alignment { left, center, right };

// Merge a D-dimensional grid of D-dimensional grids into a single D-dimensional grid.
//  (U must be derived from CGridView<D, T>).
template <int D, typename U, typename T = U::value_type>
[[nodiscard]] Grid<D, T> assemble(CGridView<D, U> grids, const T& background = T{},
                                  const Vec<Alignment, D>& align = ntimes<D>(Alignment::center));

// Recast a grid view as a next-higher-dimensional grid view with just a single slice in dimension zero.
template <int D, typename T> [[nodiscard]] CGridView<D + 1, T> raise_grid_rank(CGridView<D, T> grid);

// Convert a grid of uint8_t pixel values into float values.
template <int D> void convert(CGridView<D, Pixel> gridu, GridView<D, Vector4> gridf);

// Convert a grid of float pixel values into uint8_t pixel values.
template <int D> void convert(CGridView<D, Vector4> gridf, GridView<D, Pixel> gridu);

// Convert a grid of uint8_t values into float values.
template <int D> void convert(CGridView<D, uint8_t> gridu, GridView<D, float> gridf);

// Convert a grid of float values into uint8_t values.
template <int D> void convert(CGridView<D, float> gridf, GridView<D, uint8_t> gridu);

// Convert a grid of Vec2<uint8_t> values into Vector4 values.
template <int D> void convert(CGridView<D, Vec2<uint8_t>> gridu, GridView<D, Vector4> gridf);

// Convert a grid of Vector4 values into Vec2<uint8_t> values.
template <int D> void convert(CGridView<D, Vector4> gridf, GridView<D, Vec2<uint8_t>> gridu);

// Convolve a Pixel grid along its d'th dimension with the 1D kernel (which must have odd length).
template <int D, bool parallel = true>
[[nodiscard]] Grid<D, Pixel> convolve_d(CGridView<D, Pixel> grid, int d, CArrayView<float> kernel, Extension extension,
                                        const Pixel* cval = nullptr);

//----------------------------------------------------------------------------

template <int COL_D, int D, typename T> CStridedArrayView<T> grid_column(CGridView<D, T> grid, const Vec<int, D>& u0) {
  static_assert(COL_D >= 0 && COL_D < D);
  ASSERTX(grid.ok(u0));
  ASSERTX(u0[COL_D] == 0);
  return CStridedArrayView<T>(&grid[u0], grid.dim(COL_D), grid_stride(grid.dims(), COL_D));
}

template <int COL_D, int D, typename T> StridedArrayView<T> grid_column(GridView<D, T> grid, const Vec<int, D>& u0) {
  static_assert(COL_D >= 0 && COL_D < D);
  ASSERTX(grid.ok(u0));
  ASSERTX(u0[COL_D] == 0);
  return StridedArrayView<T>(&grid[u0], grid.dim(COL_D), grid_stride(grid.dims(), COL_D));
}

template <int D, typename T> CStridedArrayView<T> grid_column(CGridView<D, T> grid, int col_d, const Vec<int, D>& u0) {
  ASSERTX(col_d >= 0 && col_d < D);
  ASSERTX(grid.ok(u0));
  ASSERTX(u0[col_d] == 0);
  return CStridedArrayView<T>(&grid[u0], grid.dim(col_d), grid_stride(grid.dims(), col_d));
}

template <int D, typename T> StridedArrayView<T> grid_column(GridView<D, T> grid, int col_d, const Vec<int, D>& u0) {
  ASSERTX(col_d >= 0 && col_d < D);
  ASSERTX(grid.ok(u0));
  ASSERTX(u0[col_d] == 0);
  return StridedArrayView<T>(&grid[u0], grid.dim(col_d), grid_stride(grid.dims(), col_d));
}

template <int D, typename T>
Grid<D, T> crop(CGridView<D, T> grid, const Vec<int, D>& dL, const Vec<int, D>& dU, Vec<Extension, D> extensions,
                const T* cval) {
  for_int(i, D) {
    if (extensions[i] == Extension::border) assertx(cval);
    if (grid.empty())
      assertx(extensions[i] != Extension::reflect && extensions[i] != Extension::wrap &&
              extensions[i] != Extension::clamp && extensions[i] != Extension::reflect_primal);
    if (extensions[i] == Extension::undefined) {
      assertx(dL[i] >= 0 && dU[i] >= 0);  // No negative crop.
      // So the dimension is never accessed outside its domain, and any defined rule maps it identically.  (The slower
      // path below maps every dimension through map_extension(), which rejects Extension::undefined.)
      extensions[i] = Extension::clamp;
    }
  }
  Vec<int, D> newdims = max(grid.dims() - dL - dU, ntimes<D>(0));
  if (product(newdims) == 0) {
    Warning("cropping to grid with zero volume");
    if (0) newdims = ntimes<D>(0);
  }
  Grid<D, T> newgrid(newdims);
  if (dL.in_range(grid.dims()) && dU.in_range(grid.dims())) {  // Faster path: no negative crop.
    if (is_zero(dL.with(0, 0)) && is_zero(dU.with(0, 0))) {    // Crop only in dim0.
      if (0) {
        newgrid = grid.slice(dL[0], grid.dim(0) - dU[0]);
      } else {
        const ParallelOptions parallel_options{
            .cycles_per_elem = uint64_t(product(newgrid.dims().template tail<D - 1>())),
        };
        parallel_for(parallel_options, range(newgrid.dim(0)), [&](const int d0) {  //
          newgrid[d0].assign(grid[d0 + dL[0]]);
        });
      }
    } else {
      parallel_for_coords({.cycles_per_elem = 20}, newdims, [&](const Vec<int, D>& u) {
        newgrid[u] = grid[u + dL];  // OPT:crop; almost as fast as above
      });
    }
  } else {
    // Slower path.
    parallel_for_coords({.cycles_per_elem = 20}, newdims, [&](const Vec<int, D>& u) {  //
      newgrid[u] = grid.inside(u + dL, extensions, cval);
    });
  }
  return newgrid;
}

template <int D, typename U, typename T>
Grid<D, T> assemble(CGridView<D, U> grids, const T& background, const Vec<Alignment, D>& align) {
  static_assert(std::is_base_of_v<CGridView<D, T>, U>);
  Vec<Array<int>, D> max_sizes;  // Maximum size of each slice [d = 0 .. D - 1][0 .. grids.dim(d)].
  for_int(d, D) max_sizes[d].init(grids.dim(d), 0);
  for (const auto& u : range(grids.dims()))
    for_int(d, D) max_sizes[d][u[d]] = max(max_sizes[d][u[d]], grids[u].dim(d));
  Vec<Array<int>, D> locs;  // Start locations on each axis; [d = 0 .. D - 1][0 .. grids.dim(d)].
  for_int(d, D) {
    int tot = 0;
    for_int(j, grids.dim(d)) {
      locs[d].push(tot);
      tot += max_sizes[d][j];
    }
    locs[d].push(tot);
  }
  Vec<int, D> dims;
  for_int(d, D) dims[d] = locs[d].last();
  bool tight_packing = true;
  for (const auto& u : range(grids.dims())) {
    for_int(d, D) {
      if (grids[u].dim(d) != max_sizes[d][u[d]]) tight_packing = false;
    }
  }
  if (0) {
    for_coords(grids.dims(), [&](const Vec<int, D>& ugrid) { SHOW(ugrid, grids[ugrid].dims()); });
    SHOW(locs, dims);
  }
  Grid<D, T> grid(dims);
  if (!tight_packing) fill(grid, background);
  parallel_for_coords(grids.dims(), [&](const Vec<int, D>& ugrid) {
    CGridView<D, T> agrid = grids[ugrid];
    Vec<int, D> offset;
    for_int(d, D) {
      const int uL = locs[d][ugrid[d]];
      const int uU = locs[d][ugrid[d] + 1];
      const int expected = uU - uL;
      switch (align[d]) {
        case Alignment::left: offset[d] = uL; break;
        case Alignment::center: offset[d] = uL + (expected - agrid.dim(d)) / 2; break;
        case Alignment::right: offset[d] = uL + (expected - agrid.dim(d)); break;
        default: assertnever("");
      }
    }
    for (const Vec<int, D> u : range(agrid.dims())) grid[offset + u] = agrid[u];
  });
  return grid;
}

template <int D, typename T> CGridView<D + 1, T> raise_grid_rank(CGridView<D, T> grid) {
  return CGridView<D + 1, T>(grid.data(), concat(V(1), grid.dims()));
}

template <int D> void convert(CGridView<D, Pixel> gridu, GridView<D, Vector4> gridf) {
  HH_GRIDOP_TIMER("__convert1");
  assertx(same_size(gridu, gridf));
  parallel_for({.cycles_per_elem = 4}, range(gridu.size()),
               [&](const size_t i) { gridf.flat(i) = Vector4(gridu.flat(i)); });
}

template <int D> void convert(CGridView<D, Vector4> gridf, GridView<D, Pixel> gridu) {
  HH_GRIDOP_TIMER("__convert2");
  assertx(same_size(gridf, gridu));
  parallel_for({.cycles_per_elem = 4}, range(gridf.size()),
               [&](const size_t i) { gridu.flat(i) = gridf.flat(i).pixel(); });
}

template <int D> void convert(CGridView<D, uint8_t> gridu, GridView<D, float> gridf) {
  assertx(same_size(gridu, gridf));
  parallel_for({.cycles_per_elem = 1}, range(gridu.size()),
               [&](const size_t i) { gridf.flat(i) = float(gridu.flat(i)); });
}

template <int D> void convert(CGridView<D, float> gridf, GridView<D, uint8_t> gridu) {
  assertx(same_size(gridf, gridu));
  parallel_for({.cycles_per_elem = 1}, range(gridf.size()),
               [&](const size_t i) { gridu.flat(i) = clamp_to_uint8(int(gridf.flat(i))); });
}

template <int D> void convert(CGridView<D, Vec2<uint8_t>> gridu, GridView<D, Vector4> gridf) {
  assertx(same_size(gridu, gridf));
  parallel_for({.cycles_per_elem = 4}, range(gridu.size()), [&](const size_t i) {
    const auto& uv = gridu.flat(i);
    gridf.flat(i) = Vector4(Pixel(uv[0], uv[1], 0, 0));
  });
}

template <int D> void convert(CGridView<D, Vector4> gridf, GridView<D, Vec2<uint8_t>> gridu) {
  assertx(same_size(gridf, gridu));
  parallel_for({.cycles_per_elem = 4}, range(gridf.size()), [&](const size_t i) {
    const Pixel p = gridf.flat(i).pixel();
    gridu.flat(i) = V(p[0], p[1]);
  });
}

//----------------------------------------------------------------------------

template <int D, bool parallel>
Grid<D, Pixel> convolve_d(CGridView<D, Pixel> grid, int d, CArrayView<float> kernel, Extension extension,
                          const Pixel* cval) {
  // HH_TIMER("__convolve_d");
  if (extension == Extension::border) assertx(cval);
  const Vec<int, D>& dims = grid.dims();
  const int nx = dims[d];
  const int nk = kernel.num(), r = (nk - 1) / 2;
  assertx(r * 2 + 1 == nk);  // The kernel must have odd size to be symmetric about each sample.
  const size_t stride = grid_stride(dims, d);
  // SHOW(dims, nx, nk, stride); SHOW(kernel);
  assertx(abs(sum(kernel) - 1.) < 1e-6);  // The kernel is expected to have unit integral.
  const int ishift = 16, fac = 1 << ishift, fach = 1 << (ishift - 1);
  Array<int> kerneli;
  {
    kerneli = convert<int>(kernel * float(fac) + .5f);  // All >= 0.f, so there is no need for floor().
    const int excess = narrow_cast<int>(sum(kerneli) - fac);
    assertx(abs(excess) <= nk);  // A sanity check.
    kerneli[r] -= excess;        // Adjust the center weight to make the quantized sum correct.
  }
  Grid<D, Pixel> ngrid(dims);
  const int ioutmin = min(r, nx);
  const int ioutmax = max(ioutmin, nx - r);
  assertx(0 <= ioutmin && ioutmin <= ioutmax && ioutmax <= nx);
  const auto func = [&](const Vec<int, D>& u) {
    const int x = u[d];
    Vector4i v{0};
    for_int(k, nk) {
      int ii = x - r + k;
      const Pixel* pvalue = map_extension(ii, nx, extension) ? &grid[u.with(d, ii)] : cval;
      v += kerneli[k] * Vector4i(*pvalue);
    }
    ngrid[u] = ((v + fach) >> ishift).pixel();
  };
  const auto func_interior = [&](const Vec<int, D>& u) {
    const int x = u[d];
    const Vec<int, D> u0 = u.with(d, x - r);
    const size_t i0 = ravel_index(dims, u0);
    Vector4i v{0};
    for_int(k, nk) v += kerneli[k] * Vector4i(grid.flat(i0 + k * stride));  // OPT:blur
    ngrid[u] = ((v + fach) >> ishift).pixel();
  };
  // TODO: Use 2D tiling approach so that both grid and kernel fit in cache for wide grids.
  if (0) {
    for_coords(dims, func);
  } else {
    // Timing test using:
    // Filterimage ~/data/image/lake.png -tile 10 10 -info -blur 1 -info | vv
    // Filterimage ~/data/image/lake.png -tile 2 2 -info $(printf -- '-blur 1 %.0s' {1..10}) -info | vv
    for_coordsL(ntimes<D>(0).with(d, 0), dims.with(d, ioutmin), func);
    if (!parallel || ngrid.size() * nk * 5 < k_parallel_thresh)
      for_coordsL(ntimes<D>(0).with(d, ioutmin), dims.with(d, ioutmax), func_interior);
    else
      parallel_for_coordsL(ntimes<D>(0).with(d, ioutmin), dims.with(d, ioutmax), func_interior);
    for_coordsL(ntimes<D>(0).with(d, ioutmax), dims.with(d, nx), func);
  }
  return ngrid;
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_GRIDOP_H_
