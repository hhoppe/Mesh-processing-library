# PLY files

This page describes how the [Mesh Processing Library](../README.md) reads and writes Stanford PLY (`*.ply`) meshes
and point sets: the format extensions that let a PLY file hold a mesh with wedges, materials, and attributes, the
corresponding code in [`PlyMesh.h`](PlyMesh.h), and the program [`Filterply`](#filterply).

## Reading

The programs that read a mesh (e.g., `Filtermesh`, `MeshSimplify`, `MinCycles`, `Meshfit`) also accept a PLY file
(ASCII, or binary in either byte order, possibly `*.gz`), recognized by its first line.  Its vertex normals, colors,
and uv (`nx ny nz`, `red green blue`, and `s t`, `u v`, or `texture_u texture_v`) become the attributes `normal`,
`rgb`, and `uv`, and its face colors the face attribute `rgb`.  The properties may have any order and type; triangle
strips (element `tristrips`) become faces, and a face list `texcoord` gives the uv of each face corner; other
properties and elements are skipped (and reported in one line).
`Recon`, `Meshfit`, `Polyfit`, and `Subdivfit` read their points from the vertices of a PLY file (with their normals
if present).

## Writing

In `Filtermesh`, `Recon`, `Meshfit`, `Subdivfit`, `MinCycles`, `SphereParam`, `MeshChartify`, `AtlasParam`, `MeshToPm`,
and `FilterPM`, the option `-toply`, anywhere among the options, makes the final output on stdout a PLY file rather than a `*.m` mesh file
(or, for `MeshToPm` and `FilterPM`, a `*.pm` progressive mesh), so that PLY input becomes PLY output without a
conversion to text, e.g. `Meshfit -file points.ply -mfile recon.ply -crep 1e-5 -simplify -toply >refit.ply` or
`MeshToPm mesh.ply -nfaces 10000 -toply >mesh.nf10000.ply` (which simplifies without recording a progressive mesh).
`MeshToPm` and `FilterPM` also write the current mesh at any point with `-outply file.ply`, and
`SphereParam -to ply` writes the mesh with its spherical parameterization as lat-lon uv coordinates.
The files are binary (big-endian) unless the environment variable `PLY_BINARY` is 0.

## Trailing elements

A PLY file written by these programs has one PLY vertex per wedge (a vertex together with the attributes that it
has in some of its adjacent faces), followed by trailing elements, which other PLY readers can ignore:
- `wedge_vertex` (property `int vertex`): the mesh vertex of each PLY vertex, if some mesh vertex has several wedges;
- `face_material` (property `ushort matid`): the material of each face, whose string is given by a header line
  `comment material <matid> <string>`;
- `vertex_label` and `face_label` (property `int label`): the labels of the mesh vertices and faces, if these are
  not 0, 1, 2, ....  They are distinct nonnegative integers, which a vertex or face keeps when others are removed.
  Each is the 1-based id of a `*.m` file minus one;
- `wedge_<key>`, `edge_<key>`, and `face_<key>`, with one instance per PLY vertex, edge (of the element `edge`, with
  properties `int vertex1, vertex2`), or face: either a numeric vector (properties `float c0`, `c1`, ..., with NaN
  in all components for an absent value) or a flag (property `uchar flag`).

Reading such a file reproduces the mesh of `FilterPM -outmesh`.
Conversely, `Filterply mesh.m >mesh.ply` (or `Filtermesh mesh.m -toply`) writes such a file, whose wedges come from
the `wid` keys of the mesh (if consistent, even if a wedge then has corners that are not contiguous) or else from the maximal runs of
corners around each vertex that are contiguous across continuous edges (those whose two endpoints each have the same
attributes in the two adjacent faces).  So each wedge is contiguous, as in a progressive mesh, and the PLY vertices
form a manifold mesh even for a PLY reader that ignores `wedge_vertex`; the cost is a few wedges with the same
attributes, e.g. at a vertex where two fans of faces meet, or at the end of a seam of another vertex.
It keeps the vertex, corner, and edge keys with numeric values or no values (e.g., `sharp`, with the edges listed
in an element `edge`), and drops (with a warning) their other keys.
It keeps all the face strings: as materials if there are at most 1000 distinct ones, or else with their keys that
have numeric values or no values (other than `matid`) split off into `face_<key>` elements (an `rgb` on every face
becomes the standard face colors), so that only their remainders are materials; the keys of a face string may
then be reordered, and their numeric values rewritten as 32-bit floats (e.g., `0.50` as `0.5`, and `rgb` as 8-bit
colors).
When a mesh read from a PLY file is written again, its wedges keep their numbering (through the `wid` keys that
the reader assigns to the corners), unless the key `wid` is removed (e.g., `Filtermesh -removekey wid`), which
regroups the corners of each vertex into wedges as above.

## Provenance

The PLY files written by these programs record their provenance in `comment` header lines, just as the `#` header
lines of a `*.m` mesh file do, and the programs that read them echo those lines with a `|` prefix.
`Recon` and `Meshfit` likewise echo the header lines of their points file, so that a refit keeps the provenance of
its points even if its initial mesh (e.g., from an external reconstruction program) has lost it.

## Code

[`PlyMesh.h`](PlyMesh.h) declares `PlyMesh`, the contents of a PLY file as arrays (positions, optional normals,
colors, and uv per PLY vertex, face lists, and the trailing elements above), and its member functions
`PlyMesh::read_ply()` and `write_ply()`.
`GMesh::from_ply()` and `GMesh::to_ply()` convert between a `PlyMesh` and a `GMesh`.
The member functions `attribute_names()`, `get_attribute()`, `set_attribute()`, `remove_attribute()`,
`copy_attribute()`, and `assign_attribute()` access the attributes of the wedges, faces, and edges by name, as in the
strings of a `GMesh`: the attributes `normal`, `rgb`, and `uv` are in their dedicated arrays when every instance has
them, the others in keys, and the face attributes may also be within the material strings.
Other member functions remove faces, edges, and vertices, and modify the wedges.
[`PlyMeshOp.h`](PlyMeshOp.h) declares the adjacency `PlyAdjacency` and `canonicalize()`, which regroups the wedges as
`GMesh::to_ply()` does, for the programs that modify a `PlyMesh` directly (`Filterply` and `SphereParam`).
The functions `PlyMesh::read_obj()` and `PlyMesh::read_m()` read a Wavefront OBJ file and a `*.m` mesh file into a
`PlyMesh` without building a `GMesh`, which takes several times less memory, and `PlyMesh::read_mesh()` reads any of
the three formats.

## Filterply

`Filterply` applies some operations of `Filtermesh` directly to a PLY file (or a Wavefront
[OBJ file](../progs/README.md#wavefront-obj-obj) or a `*.m` mesh file), without building the mesh data structure of
`Filtermesh`, which makes it much faster and leaner on large meshes, e.g.
`Filterply mesh.ply -removekey normal -removekey rgb >geometry.ply`.
Its operations include `-removekey`, `-renamekey`, `-copykey`, `-assignkey`, `-removeinfo`, `-rmfaces`, `-renumber`,
`-bbox`, `-genus`, `-header`, `-info`, `-stat`, `-nice`, `-transf`, `-normaltransf`, `-uvtopos`, `-flip`,
`-triangulate`, `-colormatid`, `-assign_normals`, `-assign_tangents`, `-splitcorners`, `-merge`, `-fixvertices`,
`-fixfaces`, `-rmcomp`, `-rmcompn`, and `-gmerge` (see `Filterply --help`).
On a 6.4-million-face mesh (an AMD Ryzen 9 5900X under WSL, with a clang release build), removing 8 attributes took
0.50 s instead of 9.6 s with `Filtermesh -toply`, and a sequence of face removals and topological checks took 2.2 s
instead of 14.4 s.
Likewise, for a `*.m` file of 831 MB, `Filterply mesh.m >mesh.ply` took 2.5 s and 0.8 GB of memory instead of 7.3 s
and 3.5 GB with `Filtermesh mesh.m -toply`.

Its PLY output is that of `Filtermesh ... -toply`, apart from the header comments, except as follows:
- It writes a PLY file unless `-tomesh` (a `*.m` mesh file) or `-nooutput` is given.
  It rejects a `*.m` file with lines that edit the mesh (e.g., `Ecol`).
  The attribute values must be numeric (or flags), except within the material strings of the faces.
- `-rmfaces key` removes the faces having the key (e.g., `-rmfaces filled` does what
  `Filtermesh -proc remove_filled_faces` does).
- The wedges keep their numbering unless `-removekey wid` regroups the corners of each vertex into wedges, as in
  `Filtermesh`; `-cornermerge` is rejected, since it would have no effect on a PLY file.
  The `wid` keys of a `*.m` file are used only if they are consistent with the attributes in the file.
- The elements `v` and `c` of `-renamekey`, `-copykey`, and `-assignkey` both refer to the wedges.
- The faces that `Filtermesh` skips when reading (e.g., one that repeats a directed edge of an earlier face) are
  removed, with a similar warning, only by the first operation that needs the face adjacency (e.g., `-genus`).
- `-flip` keeps the face attributes and labels, and the edge attributes;
  `-splitcorners` keeps the face labels, and gives the label of each split vertex to its first new vertex (rather than
  new ones, or those of its `Ovi` keys), which can also change the order of the vertices;
  `-fixvertices` keeps each split vertex on the fan of faces of its first corner, and keeps the edge attributes;
  `-gmerge` keeps the attributes of the merged vertices in their wedges, and does not mark the former boundary edges
  as `sharp`; and `-triangulate` appends the new faces in the order of the faces that it splits.
- `-assign_normals` always weights the face normals by angle (whereas in `Filtermesh`, environment variables such
  as `AREA_NOR` select another method).  If only some corners of a vertex have normals, each other corner gets the
  normal of its fan of faces (rather than a zero normal if the vertex has several fans).
- `-checkcorners key` counts a value that is the same on all the corners of a vertex as a value of the vertex, even if
  the file gives it per face corner (as in the list `texcoord`).
- `-tomesh` writes the wedge ids (`wid` keys) only while the wedge numbering is kept.
- `-info` omits the statistics of solid and dihedral angles, and lists the attributes and how they are stored.

The script [`progs/test/Filterply_test.script`](../progs/test/Filterply_test.script) checks these equivalences
(`make progtest` runs it).
