# libHh

The core library of the Mesh-processing-library: containers, geometry, meshes, images, video, and utilities.
Everything is in namespace `hh`.

## Arrays and views (one-dimensional)

- `Vec<T, n>`: fixed-size array of `n` elements, like `std::array<T, n>` but with constructors and support for
  `n == 0`; `Vec2<T>`, `Vec3<T>`, and `Vec4<T>` abbreviate the common sizes.  `V(a, b, ...)` creates a `Vec` whose
  element type and size are inferred from its arguments, e.g. `V(1.f, 2.f)` is a `Vec2<float>` (and `V<T>(...)`
  specifies the element type).
- `CArrayView<T>`: view of a contiguous range of const `T` elements (a `const T*` and a count); it can refer to a C
  array, `std::vector`, `Vec`, `Array`, `InlinedArray`, or a `Matrix` row.
- `ArrayView<T>`: same, with modifiable elements.
- `Array<T>`: heap-allocated resizable array, like `std::vector<T>`.
- `InlinedArray<T, n>`: resizable array whose first `n` elements use built-in storage, which avoids heap allocation
  for small arrays.
- `CStridedArrayView<T>`, `StridedArrayView<T>`: views whose elements are separated by a stride, e.g. a column of a
  `Matrix`.

The arrays derive from the views, so an array can be passed wherever a view is expected (solid lines show
derivation, and dashed lines show aliases):
```
CArrayView<T>                   (const elements)
└─ ArrayView<T>                 (modifiable elements)
   └─ GeneralArray<T, n>
      ├-- Array<T>              (= GeneralArray<T, 0>)
      └-- InlinedArray<T, n>    (= GeneralArray<T, n>)
```
A function that only reads or modifies elements should take a `CArrayView<T>` or `ArrayView<T>`, so that it accepts
any of these containers (a `Vec` also converts to them).

## Grids (any number of dimensions)

- `SGrid<T, D1, D2, ..., Dn>`: statically sized grid with `n >= 1` dimensions (nested `Vec`s).
- `CGridView<D, T>`: view of a contiguous `D`-dimensional grid of const `T` elements.
- `GridView<D, T>`: same, with modifiable elements.
- `Grid<D, T>`: heap-allocated `D`-dimensional grid; resizing it does not preserve its elements.
- `Matrix<T>`: alias of `Grid<2, T>`, with views `CMatrixView<T>` and `MatrixView<T>`.

As for arrays:
```
CGridView<D, T>             (const elements)
└─ GridView<D, T>           (modifiable elements)
   └─ Grid<D, T>
```

## Other containers

- `Map<Key, Value>`: hash map, a wrapper around `std::unordered_map`.
- `Set<T>`: hash set, a wrapper around `std::unordered_set`.
- `IdTable<T>`: hash map from `int` ids to non-null `T*`, with contiguous entries iterated in insertion order and an
  open-addressing index; it holds the vertices and faces of a `Mesh`.
- `InlinedSet<T, n>`: set stored in an `InlinedArray` (iterated in insertion order), searched linearly up to `n`
  elements and then through a hash index.
- `InlinedMap<Key, Value, n>`: map stored in an `InlinedArray`, searched linearly up to `n` entries,
  then via a hash index.
- `Queue<T>`: FIFO queue, a wrapper around `std::deque` with `dequeue()`.
- `Stack<T>`: LIFO stack, based on `std::vector`.
- `PriorityQueue<T>`: min-priority queue of elements with `float` priorities.
- `UpdatablePriorityQueue<T>`: priority queue whose elements can also be looked up, updated, and removed, using a
  hash map.
- `Graph<T>`: set of directed edges between elements, with fast iteration over the outgoing edges of an element.
- `UnionFind<T>`: equivalence classes of elements, as pairs of elements are unified.
- `IntrusiveList`: doubly linked list of `IntrusiveListNode` members embedded within other objects.
- `Pool`: custom memory allocation pool for the objects of a class (thread-safe within a `Pool::ThreadSafe` scope).
- `STree<T>`: ordered set, a wrapper around `std::set`.

## Geometry

- `Point`, `Vector`: a position and a translation in 3D space (both `Vec3<float>`).
- `Frame`: affine transformation of 3D points and vectors, as a 4x3 matrix applied to row vectors.
- `Bbox<T, dim>`: axis-aligned bounding box in `dim` dimensions.
- `Kdtree<T, D>`: k-d tree of elements represented by bounding boxes in `D` dimensions.
- `Bary`, `Uv`: barycentric coordinates within a triangle, and 2D texture coordinates.
- `Polygon`: array of `Point`s, with normal, area, clipping, and intersection operations.
- `Quaternion`: unit quaternion representing a 3D rotation, with `slerp()` and `squad()` interpolation.
- `PointSpatial<T>`: uniform grid over the unit cube, whose `search()` finds the points nearest a query point.
- `Vector4`, `VectorF<n>`: vectors of `float` accelerated using SSE or NEON instructions.
- `Lls`, `SparseLls`: linear least-squares solvers (dense QR or SVD, and sparse conjugate gradient).
- `maximize_linear_program()`, `maximize_over_halfspaces()`: linear programming (simplex method).

## Meshes, images, and video

- `Mesh`: vertices, faces, and edges of a polygon mesh, with their topological relations.
- `GMesh`: geometric mesh (hence the "G"), a `Mesh` with a `Point` at each vertex and string attributes on its
  elements; it reads a `*.m`, `*.ply`, or `*.obj` file.
- `MeshSearch`: spatial index over a `GMesh`, for closest-point queries.
- `TriangleBvh`: bounding volume hierarchy over the triangles of a `GMesh`, for faster closest-point queries from
  many points, including points far from the mesh.
- `SubMesh`: subdivides a `GMesh`, maintaining the relationship between the subdivided mesh and the base mesh.
- `PMesh`: progressive mesh, a base mesh (`AWMesh`) with a sequence of `Vsplit` records; `PMeshIter` traverses its
  levels of detail.
- `SrMesh`: selectively refinable progressive mesh, for view-dependent refinement.
- `RA3dStream`, `WA3dStream`: reading and writing streams of polygons, polylines, and points (`*.a3d`).
- `PointsInput`: reading a set of points (with normals) from a stream of points (`*.pts`) or a `*.ply` file.
- `read_ply()`, `write_ply()`: read and write a polygon mesh (`PlyMesh`) as a Stanford `*.ply` file (see
  [PLY files](PLY.md)); `PlyMeshOp.h` computes the adjacency of its faces.
- `Pixel`: RGBA color with 8-bit channels (a `Vec4<uint8_t>`).
- `Image`: 2D grid of `Pixel`s (a `Matrix<Pixel>`) with file input and output.
- `feather_sphere_image()`: blends the pixels across the discontinuities of the image of a spherical domain.
- `Video`: 3D grid of `Pixel`s with attributes such as frame rate, bit rate, and compression type.
- `RVideo`, `WVideo`: reading or writing a video one frame at a time; `VideoNv12` stores frames in YUV 4:2:0 (NV12).
- `Audio`: 2D grid of `float` samples (channels by samples), with a sample rate and bit rate.

## Resampling of grids

The functions are in [`Resample.h`](Resample.h), and their options in [`ResampleOptions.h`](ResampleOptions.h).

- `resize()`, `uniform_resize()`: resize a grid of any dimension and sample type (`float`, `Vector4`, `Pixel`, or
  16- and 32-bit integers) according to a `ResizeOptions`: per-dimension kernels (`Filter`: `cubic`, `cardinal3`,
  `lanczos3`, `trapezoid`, ...), boundary rules (`Boundary`: `reflect`, `wrap`, `clamp`, `border`, `natural`, ...),
  sample placement (`Gridtype`: dual or primal), a transfer function (`Gamma`), and a scaling and translation of the
  domain, following the Python package [resampler](https://github.com/hhoppe/resampler).
- `Resizer`: the precomputed kernel weights of a resize, reusable across grids (e.g., the frames of a video).
- `resize_slices()`: resizes each slice of a grid (e.g., each frame of a video) with the same options.
- `resize_to()`, `resize_slices_to()`: same, but write into an existing grid, whose dimensions determine the resizing.
- `scaled_dims()`: the new dimensions for an `Image` or `Video` scaled by a factor.
- `Sampler`, `sample_domain()`, `resample()`: reconstruct a grid at arbitrary points, applying the digital filter of a
  generalized kernel once.
- `transform()`: resamples a matrix through an affine map of its domain.

## Utilities

- `Stat`: accumulates statistics (count, min, max, mean, deviation) of a stream of values.
- `Timer`: measures and reports elapsed and CPU times.
- `parallel_for()`: runs a loop body in parallel over a range, using a pool of threads.
- `ParseArgs`: parses command-line options and generates their usage text.
- `RFile`, `WFile`: input and output file streams, which also accept `-` (stdin/stdout), pipe commands, and
  compressed files.
- `LineWriter`: fast output of a line of text in a data file, writing each `float` with the fewest digits that read
  back as the same value.
- `MappedFile`: read-only view of the entire contents of a file, memory-mapped where possible.
- `Random`: deterministic random-number generator, so that results are reproducible across platforms.
- `HH_STAT(S)`, `HH_SSTAT(S, v)`: macros that accumulate a `Stat`, reported at program exit.
- `PostscriptPlot`, `SvgPlot`: write a 2D line drawing as a PostScript or SVG file.

## Code details

The include file <code>libHh/<b>RangeOp</b>.h</code> defines many functions that act on <em>ranges</em>,
which are containers or views for which `begin()` and `end()` are defined.
For example, the function call `hh::fill(ar, 1.f)` assigns the value `1.f` to all
elements in the array named `ar`,
and the function call `hh::mean(matrix)` computes the average value of all entries in the
named `matrix`.

The debugging macro <code><b>SHOW</b>(expr)</code> outputs `expr = ...` on `stderr`
and also returns `expr`.
It also accepts multiple arguments in which case it returns `void`.
For example, `SHOW(min(1, 2), "hello", 3*2)` outputs the line `min(1, 2)=1 hello 3*2=6`.
Note the special treatment of literal string values.

Unicode strings are stored using <b>UTF-8</b> encoding into ordinary `std::string` variables.
The functions `hh::utf16_from_utf8()` and `hh::utf8_from_utf16()` convert to and from the
`std::wstring` UTF-16 encodings used in `Win32` system calls.

All files use end-of-line encodings based on Unix `'\n'` LF (rather than DOS `'\r\n'` CR+LF).
All streams are opened in binary mode.  This allows text and binary to coexist in the same file.
