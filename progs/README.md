# Programs

This page describes the programs of the [Mesh Processing Library](../README.md), with example commands, and the
[file formats](#file-formats) that they read and write.


## Filter programs

All programs recognize the argument `--help` (or `-?`) to show their many options.

The programs `Filterimage`, `Filtermesh`, `Filterply`, `Filtervideo`,
`FilterPM`, `Filtera3d`, and `Filterframe` are all designed to:
- read media from `stdin` (or from files or procedures specified as initial arguments),
- perform operations specified by arguments, and
- write media to `stdout` (unless `-nooutput` is specified).

### <a id="prog_Filterimage"></a>Filterimage

Processes an image.  For example, the command
```shell
Filterimage demos/data/gaudipark.png -rotate 20 -cropl 100 -cropr 100 \
  -filter lanczos3 -scaletox 100 -color 0 0 255 255 -boundary border -cropall -20 \
  -setalpha 255 -color 0 0 0 0 -drawrectangle 30% 30% -30% -30% -gdfill \
  -info -to jpg >gaudipark.new.jpg
```
- reads the specified image,
- rotates it 20 degrees counterclockwise (with the default reflection boundary rule),
- crops its left and right sides by 100 pixels,
- scales it uniformly to a horizontal resolution of 100 pixels using a 6&times;6 Lanczos filter,
- adds a 20-pixel blue border on all sides,
- adds an alpha channel and creates an undefined (`alpha=0`) rectangular region in the image center,
- fills this region using gradient-domain smoothing,
- outputs some statistics on pixel colors (to `stderr`), and
- writes the result to a file under a different encoding.

### <a id="prog_FilterPM"></a>FilterPM

Processes a progressive mesh (`*.pm`).  For example, the command
```shell
FilterPM demos/data/standingblob.pm -info -nfaces 1000 -outmesh |
  Filtermesh -info -signeddistcontour 60 -genus |
  G3dOGL -key DmDe
```
- reads a <em>progressive mesh</em> stream to construct a mesh with 1000 faces,
- reports statistics on the mesh geometry,
- remeshes the surface as the zero isocontour of its signed-distance function on a 60<sup>3</sup> grid,
- reports the new mesh genus, and
- shows the result in an interactive viewer,
  simulating the keypresses <kbd>Dm</kbd> to enable flat shading and <kbd>De</kbd> to make mesh edges visible.

### <a id="prog_Filtermesh"></a>Filtermesh

Processes a mesh (`*.m`, or a `*.ply` or `*.obj` file).  For example, the command
```shell
FilterPM demos/data/spheretext.pm -nf 2000 -outmesh |
  Filtermesh -angle 35 -silsubdiv -silsubdiv -mark |
  G3dOGL -key DmDeDbJ---- -st demos/data/spheretext.s3d
```
- reads a 2000-face mesh, marks all edges with dihedral angle greater than 35 degrees as sharp,
- applies two steps of adaptive subdivision near these sharp edges, and
- shows the result flat-shaded (<kbd>Dm</kbd>), with edges (<kbd>De</kbd>),
  without backface culling (<kbd>Db</kbd>), spinning (<kbd>J</kbd>) somewhat slowly (<kbd>----</kbd>),
- starting from the view parameters stored in the `spheretext.s3d` file.

### <a id="prog_Filtervideo"></a>Filtervideo

Processes a video.  For example, the command
```shell
Filtervideo demos/data/palmtrees_small.mp4 -filter cubic -scaleu 1.5 >palmtrees_small.scale1.5.mp4
```
- reads the video (entirely into memory),
- uniformly scales the two spatial dimensions by a factor 1.5 using the Keys bicubic filter, and
- saves the new video.

The command
```shell
Filtervideo demos/data/palmtrees_small.mp4 -info -trimbeg 4 -boundary clamp -trimend -20% \
    -tscale 1.5 -framerate 150% -croprectangle 50% 50% 400 240 -apply_gamma 1.5 -bitrate 10m |
  VideoViewer demos/data/palmtrees_small.mp4 - -key =an
```
- reads the video (entirely into memory),
- reports statistics on the color channels,
- trims off 4 frames at the beginning,
- adds repeated copies of the last frames (with length 20% of the video),
- temporally scales the content by a factor of 1.5 and adjusts the framerate accordingly,
- spatially crops a centered rectangle with width 400 pixels and height 240 pixels,
- adjusts the color gamma,
- sets the output bitrate to 10 megabits/sec, and
- shows the result (`-` for `stdin`) together with the original video in an interactive viewer,
- with keypress <kbd>=</kbd> to scale the window by 2, <kbd>a</kbd> to loop all (two) videos,
  and <kbd>n</kbd> to initially select the next video.

### <a id="prog_Filtera3d"></a>Filtera3d

Processes a geometry stream (`*.a3d`) of polygons, polylines, and points,
e.g., to cull, split, or join its elements; see the examples under [Recon](#prog_recon).

### <a id="prog_Filterframe"></a>Filterframe

Processes a stream of coordinate frames (`*.frame`), e.g., to transform, invert, or subsample them.


## Surface reconstruction

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../.github/images/reconstruction_dark.jpg">
  <img src="../.github/images/reconstruction.jpg" alt="Points sampled on a mannequin head, the initial mesh reconstruction (Recon), the optimized mesh (Meshfit), and the optimized subdivision control mesh and its limit surface (Subdivfit).">
</picture>

<em>Points sampled on a mannequin head, the initial mesh reconstruction (`Recon`), the optimized mesh (`Meshfit`),
and the optimized subdivision control mesh and its limit surface (`Subdivfit`).</em>

### <a id="prog_recon"></a>Recon

This program reads a list of 3D (x, y, z) points assumed to be sampled near some unknown manifold surface,
and reconstructs an approximating triangle mesh.
For example,
```shell
Recon demos/data/distcap.pts -samplingd 0.02 |
  Filtermesh -genus -rmcomp 100 -fillholes 30 -fairtriangulate -genus | tee distcap.recon.m |
  G3dOGL -st demos/data/distcap.s3d -key DmDe
```
- reads the text file of points,
- reconstructs a triangle mesh assuming a max sample spacing (&delta;+&rho; in paper) of 0.02 (in the units of the
  points),
- reports the genus of this initial mesh,
- removes all connected components with fewer than 100 triangle faces,
- fills any hole bounded by 30 or fewer mesh edges with refined and faired triangles, and
- displays it interactively starting from a specified viewpoint, with flat-shaded faces (<kbd>Dm</kbd>)
  and mesh edges (<kbd>De</kbd>).

To show the streaming reconstruction of the surface mesh,
```shell
Recon demos/data/distcap.pts -samplingd 0.02 -what m | Filtermesh -toa3d |
  Filtera3d -split 30 |
  G3dOGL demos/data/distcap.pts -key DCDb -st demos/data/distcap_backside.s3d -terse -input -key _Jo
```
- selects the default 'm' (mesh) output stream,
- converts the mesh to a stream of polygons, and
- shows the points and streamed reconstruction with a slow (<kbd>_</kbd>) rotation (<kbd>J</kbd>)
  about the object frame (<kbd>o</kbd>).

The same program can also read a list of 2D (y, z) points to reconstruct an approximating curve:
```shell
Recon demos/data/curve1.pts -samplingd 0.06 -grid 30 |
  Filtera3d -joinlines | tee curve1.a3d |
  G3dOGL demos/data/curve1.pts -input -st demos/data/curve1.s3d
```

The files of points are text (or binary) A3d streams, in which each point `p x y z` may be preceded by its normal
`n nx ny nz`; `Recon`, `Meshfit`, `Polyfit`, and `Subdivfit` also read points directly from a PLY file (by
convention, `*.points.ply`).
This command writes the reconstructed mesh as a PLY file:
```shell
Recon demos/data/mannequin.points.ply -samplingd 5.5 -toply >mannequin.recon.ply
```

### <a id="prog_Meshfit"></a>Meshfit

Given an initial mesh and a list of 3D points, this program optimizes both the mesh connectivity and
geometry to improve the fit, i.e., to minimize the squared distances from the points to the surface.
For example,
```shell
Meshfit -file demos/data/distcap.pts -mfile distcap.recon.m -crep 1e-5 -reconstruct |
  tee distcap.opt.m | G3dOGL -st demos/data/distcap.s3d -key DmDe
```
- reads the previously reconstructed mesh and the original list of points,
- applies an optimized sequence of perturbations to improve both the mesh connectivity and geometry,
- using a specified tradeoff between mesh conciseness and fidelity
  (<var>c<sub>rep</sub></var>=1e-4 yields a coarser mesh),
- saves the result to a file, and displays it interactively.

The input points can also be sampled from an existing surface, for example:
```shell
Filtermesh demos/data/blob5.orig.m -randpts 10000 -vertexpts |
  Meshfit -file - -mfile demos/data/blob5.orig.m -crep 1e-6 -simplify |
  G3dOGL -st demos/data/blob5.s3d -key DmDe
```

To view the real-time fitting optimization,
```shell
Meshfit -file demos/data/distcap.pts -mfile distcap.recon.m \
  -crep 1e-5 -record - -nooutput -reconstruct |
  G3dOGL -st demos/data/distcap.s3d -key DmDeDC -async -terse
```
- writes both the initial mesh and the stream of mesh modifications, and
- displays the changing mesh asynchronously with display-list caching disabled (<kbd>DC</kbd>).

The option `-postfit` refits an existing surface, such as a PoissonRecon reconstruction, to noisy oriented points
(see [`demos/postfit`](../demos/postfit/README.md)).

### <a id="prog_Polyfit"></a>Polyfit

This related program performs a similar optimization of a 1D polyline (either open or closed)
to fit a set of 2D points.  For example,
```shell
Polyfit -pfile curve1.a3d -file demos/data/curve1.pts -crep 3e-4 -spring 1 -reconstruct |
  G3dOGL demos/data/curve1.pts -input -st demos/data/curve1.s3d
```
- reads the previously reconstructed polyline and the original list of points,
- optimizes the vertex positions and reduces the number of line segments according to a representation cost, and
- displays the result together with the original points.

### <a id="prog_Subdivfit"></a>Subdivfit

In a subdivision surface representation, a coarse base mesh tagged with <em>sharp</em> edges
defines a <em>piecewise smooth</em> surface as the limit of a subdivision process.
Such a representation both improves geometric fidelity and leads to a more concise description.
```shell
Filtermesh distcap.opt.m -angle 52 -mark |
  Subdivfit -mfile - -file demos/data/distcap.pts -crep 1e-5 -csharp .2e-5 -reconstruct >distcap.sub0.m
```
- reads the previously optimized mesh and tags all edges with dihedral angle greater than 52 degrees as <em>sharp</em>,
- loads this tagged mesh and the original list of points,
- optimizes the mesh connectivity, geometry, and assignment of sharp edges to fit a
  <em>subdivision surface</em> to the points,
- with a representation cost of `1e-5` per vertex and `.2e-5` per sharp edge, and
- saves the resulting optimized base mesh to a file.

To view the result,
```shell
G3dOGL distcap.sub0.m "Subdivfit -mf distcap.sub0.m -nsub 2 -outn |" \
  -st demos/data/distcap.s3d -key DbNDmDe -hwdelay 5 -hwkey N
```
- reads the base mesh together with a second mesh obtained by applying two iterations of subdivision,
- disables backface culling (<kbd>Db</kbd>), and
  shows the first mesh (<kbd>N</kbd>) with flat-shaded faces and edges (<kbd>DmDe</kbd>),
- waits for 5 seconds, and displays the second mesh (<kbd>N</kbd>) as a smooth surface without edges.

### <a id="prog_MeshDistance"></a>MeshDistance

This program computes measures of differences between two meshes.
It samples a dense set of points from a first mesh and computes the
projections of each point onto the closest point on a second mesh.
```shell
MeshDistance -mfile distcap.recon.m -mfile distcap.opt.m -bothdir 1 -maxerror 1 -distance
```
- loads the earlier results of mesh reconstruction and mesh optimization,
- computes correspondences from points sampled on each mesh to the other mesh (in both directions), and
- reports differences in geometric distance, color, and surface normals,
  using both L<sup>2</sup> (rms) and L<sup>&infin;</sup> (max) norms.


## Mesh simplification

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../.github/images/progressive_mesh_dark.jpg">
  <img src="../.github/images/progressive_mesh.jpg" alt="A progressive mesh of a car, at four of its continuous levels of detail.">
</picture>

<em>A progressive mesh of a car, at four of its continuous levels of detail
(1500, 3000, 6000, and 29,282 faces).</em>

Given a mesh, `MeshSimplify` applies a sequence of <em>edge collapse</em> operations
to simplify it to a coarse <em>base mesh</em> while trying to best preserve the appearance of the original model.
It supports many different simplification criteria, as well as face properties,
edges tagged as sharp, and vertex and corner attributes
(<var>n<sub>x</sub></var>,<var>n<sub>y</sub></var>,<var>n<sub>z</sub></var> normals,
<var>r</var>,<var>g</var>,<var>b</var> colors, and <var>u</var>,<var>v</var> texture coordinates).

For example,<a id="prog_MeshSimplify"></a>
```shell
MeshSimplify demos/data/57chevy.orig.m -prog 57chevy.prog -simplify >57chevy.base.m
```
- reads the original mesh and randomly samples points over its surface,
- progressively simplifies it by examining point residual distances, while recording changes to a `*.prog` file, and
- writes the resulting base mesh.

When it records no progressive mesh (without `-prog`), `MeshSimplify` also optimizes the colors and (with `-minqem`)
the normals of each merged vertex; `-fit_colors 0` and `-fit_normals 0` disable this.  The value 1 enables it even
while recording, at the cost of larger vertex-split records, but only for a mesh whose attributes have no
discontinuities (one wedge per vertex).

(Because the simplification is multithreaded, repeated runs produce slightly different results;
setting the environment variable `OMP_NUM_THREADS=1` makes them deterministic.)

We construct a concise <em>progressive mesh</em> by encoding the base mesh together
with the sequence of <em>vertex splits</em> that exactly recover the original mesh,
obtained by reading the stored edge collapses in reverse order:<a id="prog_Filterprog"></a>
```shell
Filterprog -fbase 57chevy.base.m -fprog 57chevy.prog -pm_encode >57chevy.pm
```

Alternatively, the last two steps can be expressed using the script call:
```shell
bin/mesh_to_pm demos/data/57chevy.orig.m >57chevy.pm
```
(or `bin/mesh_to_pm.bat` under the Windows `cmd` shell).

For the common case of half-edge collapses (which keep the positions of the original vertices) under the
quadric error metric, as in `bin/mesh_to_pm mesh.m -minqem -vsgeom`, the program `MeshToPm` performs all the steps
in a single process, using much less memory (it reads a `*.m` mesh or a Stanford `*.ply` mesh with optional vertex
normals, colors, and texture coordinates):<a id="prog_MeshToPm"></a>
```shell
MeshToPm demos/data/bunny.orig.m >bunny.pm
```
Its arguments are processed in order, as in the following example:
```shell
MeshToPm demos/data/bunny.orig.m -norfac 0 -nfaces 20000 -presimplify -simplify -dihallow >bunny2.pm
```
- reads the initial mesh,
- configures the simplification to ignore fidelity to the interpolated normal field,
- simplifies the mesh to 20,000 faces without recording the edge collapses,
- continues simplifying while recording the progressive mesh,
- allows bad dihedral angles as a last resort,
- (implicitly) continues simplifying, and finally writes the progressive mesh.

When simplifying without recording a progressive mesh (with `-toply` or `-presimplify`), `MeshToPm` greatly improves
the accuracy by placing each merged vertex at the position that minimizes the quadric and by fitting its colors
and normals (unless `-fit 0` is given; `-minaps` and `-strict_sharp 2` also disable it), for example:
```shell
MeshToPm demos/data/nefertiti_100k.poisson.ply -nfaces 20000 -toply >nefertiti.nf20000.ply
```
The result is similar to that of
`MeshSimplify demos/data/nefertiti_100k.poisson.ply -nfaces 20000 -minqem -simplify`
but is computed 2 to 3 times faster.
Rather than a number of faces, `-maxqemdist 1e-4` stops at an estimated rms distance of 1e-4 of the bounding box
diagonal (`MeshDistance` measures the actual distance).
The weights of the normals and colors (`-norfac .02`, `-colfac .05`) are fractions of the largest side of the bounding
box.
Instead, `-anorfac 1.5` gives the normals an adaptive weight, proportional to the typical edge length of the current
mesh, which favors geometric accuracy in detailed results (e.g., over 100,000 faces).
For flat shading, `-norfac .002 -facenorfac .005` also reduces the error of the face normals.
The normal weights assume that any creases are sharp edges or have distinct corner normals; otherwise use `-norfac 0`.

A progressive <em>outer hull</em>, whose every level of detail encloses the original mesh, is created using:
```shell
bin/mesh_to_pm demos/data/bunny.orig.m -hull -minvolume >bunny.outer_hull.pm
```

Given a progressive mesh, we can interactively traverse its continuous levels of detail:
```shell
PM_LOD_LEVEL=0.05 G3dOGL 57chevy.pm -st demos/data/57chevy.s3d -lightambient .4 -key De
```
- starting at the level of detail `0.05` (set using the environment variable `PM_LOD_LEVEL`),
- with mesh edges shown (toggled using the <kbd>De</kbd> key sequence), and
- by dragging the left vertical slider using the left mouse button (where the slider position is logarithmic in
  the number of vertices, with tick marks at powers of ten).

We can also define geomorphs between discrete levels of detail, for example:
```shell
FilterPM 57chevy.pm -nfaces 2000 -geom_nfaces 3300 -geom_nfaces 5000 -geom_nfaces 8000 |
  G3dOGL -st demos/data/57chevy.s3d -key SPDeN -lightambient .5 -thickboundary 1 -video 101 - |
  VideoViewer - -key m
```
- creates a geomorph between 2000 and 3300 faces, another between 3300 and 5000 faces,
  and a third between 5000 and 8000 faces,
- shows these in a viewer with the level-of-detail slider enabled (<kbd>S</kbd>),
- selects all three geomorph meshes (<kbd>P</kbd>), enables mesh edges (<kbd>De</kbd>),
  selects the first mesh (<kbd>N</kbd>),
- records a video of 101 frames while moving the LOD slider, and
- shows the resulting video with mirror looping enabled (<kbd>m</kbd>).

This example displays a progressive mesh after truncating all detail below 300 faces and above 10000 faces:
```shell
FilterPM demos/data/standingblob.pm -nf 300 -truncate_prior -nf 10000 -truncate_beyond |
  G3dOGL -st demos/data/standingblob.s3d
```

As an example of simplifying meshes with appearance attributes,
<!-- MeshSimplify - -nfaces 4000 -minqem -norfac 0 -neptfac 1e5 -simplify | \ -->
```shell
Filterimage demos/data/gaudipark.png -scaletox 200 -tomesh |
  MeshSimplify - -nfaces 4000 -simplify |
  G3dOGL -st demos/data/imageup.s3d -key De -lightambient 1 -lightsource 0
```
- forms a planar grid mesh whose 200&times;200 vertices have colors sampled from a downsampled image,
- simplifies the mesh to 4000 faces while minimizing color differences,
  <!-- - ignoring surface normals and giving high weight to boundary accuracy, and-->
- shows the result with mesh edges (<kbd>De</kbd>) and only ambient lighting.


## Selective view-dependent mesh refinement

Within `demos/create_selectively_refined_office`, the script call
```shell
mesh_to_pm demos/results/office.nf80000.orig.m -vsgeom >office.sr.pm
```
creates a progressive mesh in which the simplified vertices are constrained to lie
at their original positions (`-vsgeom`).
This enables selective refinement, demonstrated by
```shell
G3dOGL -eyeob demos/data/unit_frustum.a3d -sr_mode office.sr.pm -st demos/data/office_srfig.s3d \
  -key DeDoDb -lightambient .4 -sr_screen_thresh .002 -frustum_frac 2
```

The mesh is adaptively refined within the view frustum, shown as the inset rectangle (key <kbd>Do</kbd>)
or in the top view (key <kbd>Dr</kbd>).  Drag the mouse buttons to rotate, pan, and dolly the object.


## Terrain level-of-detail control

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../.github/images/terrain_dark.jpg">
  <img src="../.github/images/terrain.jpg" alt="View-dependent refinement of a Grand Canyon terrain, textured and as a mesh.">
</picture>

<em>View-dependent refinement of a Grand Canyon terrain, textured and as a mesh.</em>

The commands
```shell
Filterimage demos/data/gcanyon_elev_crop.bw.png -tobw -elevation -step 6 -scalez 0.000194522 \
    -removekinks -tomesh |
  Filtermesh -assign_normals >gcanyon_sq200.orig.m
mesh_to_pm gcanyon_sq200.orig.m -vsgeom -terrain >gcanyon_sq200.pm
```
- convert an elevation image to a smoothed terrain grid mesh, and
- simplify it to create a selectively refinable mesh.

Then, the command
```shell
(common="-eyeob demos/data/unit_frustum.a3d -sr_mode gcanyon_sq200.pm -st demos/data/gcanyon_fly_v98.s3d \
   -texturemap demos/data/gcanyon_color.1024.png -key DeDtDG -sr_screen_thresh .02292 -sr_gtime 64 \
   -texturelit 0 -lightambient .5"
 export G3D_REV_AUTO=1
 G3dOGL $common -geom 800x820+150+10 -key "&O" -key o----J |
   G3dOGL $common -geom 800x820+970+10 -async -killeof -input -key Dg)
```

- opens two synchronized side-by-side windows of the same texture-mapped terrain (shown without lighting),
- in which the first window shows the temporal pops resulting from instantaneous mesh operations,
- whereas the second window shows the smooth appearance provided by runtime geomorphs (<kbd>Dg</kbd>).

For large terrain meshes, we form a hierarchical progressive mesh by partitioning the terrain mesh into tiles,
simplifying each tile independently to form a progressive mesh,
stitching the progressive meshes together 2-by-2,
and recursively simplifying and merging at coarser pyramid levels.

An example is presented in `demos/create_terrain_hierarchy`.  It makes use of <a id="prog_StitchPM"></a>
```shell
StitchPM -rootname terrain.level0 -blockx 2 -blocky 2 -blocks 32 -stitch >terrain.level0.stitched.pm
```
to assemble each 2-by-2 set of progressive mesh tiles `terrain.level0.x{0,1}.y{0,1}.pm` at the finest level.

The script `demos/view_gcanyon_interactive` launches an interactive flythrough over a Grand Canyon terrain model,
using a progressive mesh precomputed from an original 4096&times;2048 height field.

Alternatively, `demos/view_gcanyon_frames` shows a real-time flythrough using a pre-recorded flight path,
whereby keystroke commands embedded within the input stream automatically change viewing modes.


## Topology simplification

The program **`MinCycles`** removes topological noise from a mesh
by iteratively pinching off the smallest nonseparating cycle of edges until a
specified criterion (cycle length, number of cycle edges, number of cycles, or mesh genus) is reached.

For example, within `demos/create_topologically_simplified.{sh,bat}`, <a id="prog_MinCycles"></a>
```shell
FilterPM demos/data/office.pm -nf 200000 -outmesh |
  MinCycles - -frac_cycle_length 1.2 -max_cycle_length 0.10 |
  G3dOGL -st demos/data/office.s3d -key DeDEJ---- -thickboundary 0 -lightambient .9
```
- extracts a mesh of 200000 faces from a progressive mesh,
- closes 46 nonseparating cycles (a mix of handles and tunnels), reducing the mesh genus from 50 to 4,
- stops when every remaining nonseparating cycle has a length greater than `0.10`,
- speeds up the process by identifying approximately shortest nonseparating cycles
  within a factor 1.2 of optimal, and
- shows the resulting closed edge cycles (tagged as sharp) in blue.


## <a id="prog_MeshReorder"></a>Optimized mesh traversal

The program **`MeshReorder`** reorders the triangle faces (and optionally vertices) within a mesh
to exploit GPU vertex caching and thereby minimize memory bandwidth and shading cost.

For example, within `demos/create_vertex_cached_bunny`,
```shell
MeshReorder demos/data/bunny.orig.m -fifo -cache_size 16 -analyze -meshify5 -color_corners 1 -analyze \
    >bunny.vertexcache.m
```
- simulates traversal using a FIFO cache of 16 vertices and reports cache miss rates,
- optimizes the triangle face ordering,
- reports the updated cache miss rate, and
- writes the mesh with corner colors that identify cache misses.

Then, within `demos/view_vertex_cached_bunny`,
```shell
G3dOGL bunny.vertexcache.m -st demos/data/bunny.s3d -key DmDTDC
```
visualizes the resulting sequence of triangle strips and cache misses.


## <a id="prog_SphereParam"></a>Spherical parameterization

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../.github/images/spherical_dark.jpg">
  <img src="../.github/images/spherical.jpg" alt="The original bunny mesh, its parameterization on the sphere, the remesh obtained by resampling the parameterization, the remesh with a normal map, and the normal map itself.">
</picture>

<em>The original bunny mesh; its spherical parameterization, shaded using the original surface normals;
the remesh obtained by resampling the parameterization over a flat-octahedron domain;
the remesh rendered with a normal map; and the normal map itself.</em>

The program **`SphereParam`** computes spherical coordinates `sph` at the mesh vertices
so as to minimize parametric stretch from the sphere to the surface mesh.

For example, within `demos/create_spherical_param_bunny`,
```shell
MeshToPm demos/data/bunny.orig.m -dihallow |
  SphereParam - -rot demos/data/bunny.s3d -split_meridian >bunny.sphparam.m
```
- creates a progressive mesh (`*.pm`) stream minimizing a quadric error metric (`qem`),
- runs a coarse-to-fine spherical parameterization optimization,
- aligning the spherical coordinates to the model's default view (`bunny.s3d`), and
- writes the spherically parameterized mesh.

Then, within `demos/view_spherical_param_bunny`,
```shell
MeshToPm demos/data/bunny.orig.m -dihallow |
  SphereParam - -visualize -wait_on_visualizer -nooutput
```
- reruns the same spherical parameterization, piping its progress to an interactive `G3dOGL` viewer, and
- exits after the viewer window is closed, without writing the parameterized mesh.

Alternatively, to view the parameterization as a triangulated sphere,
```shell
Filtermesh bunny.sphparam.m -renamekey v sph P |
  G3dOGL - -st demos/data/unitsphere_ang.s3d -key DeoJ
```
- transfers each vertex's spherical coordinates `sph` to its position `P`,
- visualizes the resulting triangulated sphere domain,
- showing mesh edges (`De`) and rotating slowly (`J`) about the object axis (`o`).


## <a id="prog_SphereSample"></a>Spherical resampling

The program **`SphereSample`** computes uniform samplings of a spherically parameterized mesh.

For example, within `demos/create_spherical_param_bunny`,
```shell
SphereSample -domain octaflat -egrid 128 -sample_map demos/results/octaflat_eg128.uv.sphparam.m \
    -param bunny.sphparam.m -rot demos/data/bunny.s3d -keys imageuv -remesh |
  Filtermesh -renamekey v imageuv uv >bunny.spheresample.remesh.m
```
- defines an effective 128&times;128 regular grid on a flat-octahedron domain,
- maps it onto the sphere using a domain-to-sphere map computed earlier in the script,
- maps these samples onto the bunny mesh using its spherical parameterization,
- generates a remesh where vertices include image-space coordinates (`imageuv`),
- renames those coordinates to `uv` coordinates, and
- writes the final remesh.

Also,
```shell
SphereSample -domain octaflat -grid 1024 -domain_file demos/results/octaflat_eg128.uv.sphparam.m \
    -param bunny.sphparam.m -signal normal -write_texture \
    bunny.spheresample.octaflat.unrotated.normalmap.png
```
- defines a 1024&times;1024 grid over the same flat-octahedron domain and domain-to-sphere map,
- maps these samples onto the bunny mesh using its spherical parameterization,
- samples the surface normal (`N`) field, and
- writes these sampled normal vectors as RGB colors in a normal-map `png` image.

Then, within `demos/view_spherical_param_bunny`,
```shell
G3dOGL bunny.spheresample.remesh.m -st demos/data/bunny.s3d \
    -texturemap bunny.spheresample.octaflat.unrotated.normalmap.png \
    -texturenormal 1 -key DmDe -hwkey '(DtDe)' -hwdelay 1.0
```
- renders the remesh using flat shading (`Dm`) and mesh edges (`De`), and
- after 1 second, enables normal mapping using the normals stored in the `png` image.


## <a id="prog_MeshChartify"></a>Texture atlases

The following three programs, together with `MeshToPm`, create a texture atlas for a mesh and all its levels of detail.
<a id="prog_AtlasParam"></a><a id="prog_AtlasSample"></a>For example,
```shell
MeshChartify demos/data/bunny.orig.m -num_charts 50 >bunny.charts.m
MeshToPm bunny.charts.m -strict_sharp 2 >bunny.charts.pm
AtlasParam bunny.charts.pm -texture_size 1024 >bunny.atlas.m
AtlasSample bunny.atlas.m -signal normal -texture_size 1024 -write_texture bunny.atlas.normalmap.png
```
- **`MeshChartify`** partitions the mesh into 50 charts (recorded as face materials), each a topological disk that is
  nearly planar and compact,
- `MeshToPm` creates a progressive mesh whose edge collapses preserve the topology of the chart boundaries,
- **`AtlasParam`** parameterizes each chart onto the plane while minimizing geometric stretch, using a coarse-to-fine
  optimization over the progressive mesh, and packs the charts into a square, with enough space between them for a
  1024&times;1024 texture, and
- **`AtlasSample`** samples the surface normals into this texture.

To create a normal map for a simplified mesh,
```shell
FilterPM bunny.charts.pm -nfaces 1500 -truncate_beyond |
  AtlasParam - -texture_size 1024 >bunny.lod.atlas.m
AtlasSample bunny.lod.atlas.m -signal normal -signal_mesh bunny.atlas.m -texture_size 1024 \
    -write_texture bunny.lod.normalmap.png
G3dOGL bunny.lod.atlas.m -st demos/data/bunny.s3d -texturemap bunny.lod.normalmap.png \
    -texturenormal 1 -key DmDe -hwkey '(DtDe)' -hwdelay 1.0
```
- extracts and parameterizes a mesh of 1500 faces,
- samples the normals of the original mesh, by shooting a ray along the surface normal at each texture sample,
- shows the simplified mesh using flat shading (`Dm`) and mesh edges (`De`), and
- after 1 second, enables normal mapping.

Similarly, `AtlasSample -signal texture -signal_mesh original.obj -texture_file original.jpg` transfers the colors of a
textured original mesh, looked up using its own `uv` coordinates, so the simplified mesh need not preserve them.

Among other options, `AtlasParam -straight_boundaries` creates a parameterization that is valid for all the meshes of
the progressive mesh, so that they can share one texture
\[[Sander et al. 2001](https://hhoppe.com/proj/tmpm/)\], and `AtlasParam -signal` allocates more texture area to the
regions with more detail in the given signal (e.g., colors or normals)
\[[Sander et al. 2002](https://hhoppe.com/proj/ssp/)\].

Some limitations: a chart may fail to be parameterized (with an error message) if a mesh is very irregular and has
many charts, or, with `-straight_boundaries`, if a large part of the chart boundary lies on the mesh boundary.


## <a id="prog_G3dOGL"></a>Geometry viewer

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="../.github/images/simplicial_complex_dark.jpg">
  <img src="../.github/images/simplicial_complex.jpg" alt="A progressive simplicial complex of a drum set, at a coarse and at its full resolution.">
</picture>

<em>A progressive simplicial complex of a drum set, at a coarse and at its full resolution.</em>

The **`G3dOGL`** program shows interactive rasterized renderings of 3D (and 2D) geometry,
represented as

- streams of polygons/polylines/points (`*.a3d` format),
- triangle meshes including geomorphs (`*.m`),
- progressive meshes (`*.pm`),
- encoded selectively refinable meshes (`*.srm`),
- progressive simplicial complexes (`*.psc`), or
- polygon meshes or point sets in Stanford `*.ply` files (ASCII or binary), shown with their vertex normals, colors,
  and texture coordinates, and with their face colors if the vertices have none (see
  [the PLY format](#stanford-ply-ply)).

The keys <kbd>Dt</kbd> show the texture maps of a mesh with texture coordinates: a color texture `X.colors.png` or
`X.rgb.png`, and an object-space normal map `X.normals.png`, `X.normalmap.png`, or `X.nor.png`, for a mesh `X.ply`,
`X.atlas.ply`, `X.pm`, or `X.m`.
Otherwise, the options `-texturemap` and `-normalmap` name these files; if several meshes are shown, the options
are repeated in the same order, with `none` for a missing map.
The keys <kbd>Dd</kbd> and <kbd>Dn</kbd> toggle the color (diffuse) textures and the normal maps separately.
A color texture is lit, unless `-texturelit 0`.

A Wavefront `*.obj` file is not read by the viewer itself, but `Filtermesh` converts it (see
[the OBJ format](#wavefront-obj-obj)), e.g. `Filtermesh model.obj | G3dOGL`.

Please see the many examples presented earlier.
The viewer can also read `*.frame` elements to position the viewer and the objects in world space.
Elements of `*.a3d`, `*.m`, `*.pm`, `*.ply`, and `*.frame` streams can all be interleaved in a single input stream.
Each object (e.g., each file named on the command line) can thus hold any mix of polygons, a mesh, a progressive
mesh, and a PLY mesh; the level-of-detail slider is shown whenever the current object holds a progressive mesh.
A progressive mesh is initially shown at full resolution but with at most 500'000 faces (a limit set by the
environment variable `PM_LOD_MAX_INITIAL_NFACES`, or none if it is -1), unless an environment variable sets its
initial level of detail: `PM_LOD_LEVEL` (the fraction in [0, 1] of the vertex splits applied), `PM_LOD_LOG_LEVEL`
(the position in [0, 1] of the slider, whose scale is logarithmic in the number of vertices), or `PM_LOD_NUM_FACES`.
Once a slider is moved, the progressive meshes of all objects share its position, so that models of different sizes
show the same relative level of detail, unless the environment variable `G3D_PER_OBJECT_LOD` is set.
When the current object is not the first one and no state file was given using `-st` or `D/`, the `,` key reads the
viewpoint from the `*.s3d` state file of that object's file (as found by a locally installed `s3dname` script); the
`.` key always saves all frames to the main state file.

The viewer can also render images and record videos (see the examples below).

The mouse/keyboard UI controls include:
<pre>
 Mouse movements:
 left mouse:          rotate about the orbit pivot (see 'x' below)
 right mouse:         pan
 middle mouse:        dolly
 mouse wheel:         dolly along the 3D ray under the cursor
 shift-left:          pan
 shift-right mouse:   roll
 shift-middle mouse:  dolly-zoom
 control-left:        dolly (control-left acts as the middle mouse button)
 control-shift-left:  dolly-zoom
 (mouse movements are with respect to current object; see '0-9' below)
 (the depth of the orbit pivot scales pan and dolly movements;
  for the wheel, the depth of the surface under the cursor)

 Important key strokes:
 ? : print complete list of keys
 D?: print list of keys prefixed by 'D'
 De: toggle edges
 Ds: toggle shading of faces
 Db: toggle backface culling
 Dm: toggle Gouraud/flat shading
 DP: save current window as an image file
 DS: toggle show some sliders
 S : toggle show some other sliders
 j : jump to a default viewpoint
 J : automatically rotate object
 x : set the explicit orbit pivot at the surface under the cursor (shown as a circled X);
     without it, a left drag rotates about the object centroid (or origin; see 'C')
 X : clear the explicit orbit pivot
 A : pan to bring the explicit orbit pivot (or the object center) to the window center
 D/: edit viewpoint filename
 , : read the viewpoint
 . : save the viewpoint
 0-9: select object (0=eye_frame, 1=first object, 2=second object...)
 u : display/hide current object
 N : select next object
 P : select previous object
 -=: decrease/increase the magnitude of all movements
 f : toggle flying (usually with '0' eye selected)
</pre>

To render an 800&times;600 image of a mesh (without any window) and then view the resulting image:

```shell
G3dOGL demos/data/standingblob.orig.m -st demos/data/standingblob.s3d -key ii -geom 800x600 \
  -offscreen output_image.png
VideoViewer output_image.png
```

Alternatively, the environment variable `G3D_IMAGE` makes any command that runs `G3dOGL` (including scripts) render
a picture into the named file instead of showing a window, without changing the command's arguments, e.g.
`G3D_IMAGE=output_image.png G3dOGL demos/results/cessna.pm -st demos/data/cessna.s3d`.
With `G3D_IMAGE=-`, the picture is written to stdout as a png image.
Setting `G3D_IGNORE_IMAGE=1` instead shows the window as usual.

To record a 6-second (360-frame) video of a rotating mesh and then view the resulting video:

```shell
G3dOGL demos/data/standingblob.orig.m -st demos/data/standingblob.s3d -key iioJ \
  -hidden -video 360 output_video.mp4
VideoViewer output_video.mp4
```

<img src="../.github/images/spheretext.svg" alt="Hidden-line-removed rendering of text on a sphere" align="right" width="240" hspace="12">

The related program **`G3dVec`** shows wireframe hidden-line-removed renderings of `*.a3d` streams, `*.m` meshes,
and `*.ply` files.
It can write vector-based figures as SVG or PostScript files (see `demos/view_hidden_line_removed`):
```shell
FilterPM demos/data/spheretext.pm -nf 4000 -outmesh |
  Filtermesh -proc sharp_from_wid -mark |
  G3dVec -st demos/data/spheretext_closeup.s3d -thicksharp 3 \
    -plotfile spheretext.svg -key hDP  # 'DP' saves the svg file.
```

The option `-plot` instead writes the plot of the first frame and exits (without any window if also `-hidden`).

In both programs, the keys <kbd>?</kbd> and <kbd>D?</kbd> show a list of available keyboard commands.
<br clear="all">

## <a id="prog_VideoViewer"></a>Image/video viewer

The **`VideoViewer`** program enables interactive viewing and simple editing of both images and videos.
Again, the key <kbd>?</kbd> shows a list of available keyboard commands.
Press <kbd>pageup</kbd>/<kbd>pagedown</kbd> to quickly browse through the videos and/or images in a directory.
Audio is not currently supported.


## Diagnostics

The programs (other than the viewers) report their progress and execution times on `stderr`, and also at the start of
their output file if its format allows comments.  Each timer line shows the CPU time of a single thread, the effective
number of cores (if more than one), and the elapsed time, in seconds.  The total time of a program generally excludes
writing its output.  These environment variables select what is shown:

| Variable            | Value | Effect                                                                |
| ------------------- | ----- | --------------------------------------------------------------------- |
| `SHOW_TIMES`        | -2    | no times                                                              |
|                     | -1    | only the total time of each program                                   |
|                     | 0     | (default) also the main steps, and a summary if any step is repeated  |
|                     | 1     | also more detailed steps, and always a summary                        |
|                     | 2     | every start and end of every timer (possibly many thousands of lines) |
| `SHOW_STATS`        | -2    | no statistics                                                         |
|                     | -1    | statistics only in the output file                                    |
| `HH_HIDE_SUMMARIES` | 1     | summaries of times, statistics, and warnings only in the output file  |


## Other programs

### <a id="prog_Filterply"></a>Filterply

Applies some operations of `Filtermesh` (e.g., `-removekey`, `-rmcomp`, `-genus`) directly to a PLY, OBJ, or `*.m`
file, much faster and with much less memory on large meshes, with the same output as `Filtermesh ... -toply`, e.g.
`Filterply mesh.ply -removekey normal >geometry.ply` (see [PLY files](../libHh/PLY.md#filterply)).
`Filterply mesh.ply.gz -header` writes just the text header, without its last line `end_header` and without reading the
rest of the file; similarly, `FilterPM mesh.pm -header` writes the text header of a progressive mesh.


## File formats

### Mesh (`*.m`)

See the documentation at the end of [`libHh/GMesh.h`](../libHh/GMesh.h).

A mesh is a set of vertices and faces.  These in turn also define edges and corners.
Arbitrary string tuples can be associated with vertices, faces, edges, and corners.
Examples of string tuples:
`{normal=(.1 .2 .3) rgb=(1 1 1) matid=5 material="string"}`.
See the several `demos/data/*.m` files for examples of the mesh format.
`Filterply mesh.m >mesh.ply` converts such a file to PLY, much faster and with much less memory than `Filtermesh`.
Note that the indices of vertices and faces start at 1 instead of 0;
in hindsight that was a poor choice.

### Stanford PLY (`*.ply`)

The programs that read a mesh (e.g., `Filtermesh`, `MeshSimplify`, `MinCycles`, `Meshfit`) also accept a Stanford
`*.ply` file (ASCII or binary, possibly `*.gz`), recognized by its first line.  Its vertex normals, colors, and uv
become the attributes `normal`, `rgb`, and `uv`, and its face colors the face attribute `rgb`.

In `Filtermesh`, `Recon`, `Meshfit`, `Subdivfit`, `MinCycles`, `SphereParam`, `MeshChartify`, `AtlasParam`, `MeshToPm`,
and `FilterPM`, the option `-toply` makes the final output on stdout a PLY file rather than a `*.m` mesh (or a `*.pm` progressive mesh), e.g.
`MeshToPm mesh.ply -nfaces 10000 -toply >mesh.nf10000.ply`;
`MeshToPm` and `FilterPM` also write the current mesh at any point with `-outply file.ply`, and
`SphereParam -to ply` writes the mesh with its spherical parameterization as lat-lon uv coordinates.
Such a file has one PLY vertex per wedge, followed by trailing elements (which other PLY readers can ignore) that
record the mesh vertices, materials, labels, and other numeric or flag attributes of the wedges, edges, and faces, so
that reading it reproduces the mesh (other vertex, corner, and edge keys are dropped with a warning).
Its `comment` header lines record its provenance, like the `#` header lines of a `*.m` mesh file.
See [PLY files](../libHh/PLY.md) for the details.

### Wavefront OBJ (`*.obj`)

The programs that read a mesh (except `MeshToPm`) also accept a Wavefront `*.obj` file (possibly `*.gz`), recognized
by its first line that is neither blank nor a comment.  The result matches that of the former Perl script
`obj_to_mesh` (`uv`, `normal`, and `rgb` on vertices or corners, `mat` and `groups` on faces, and sharp edges between
smoothing groups when the file has no normals), except that the material colors of an `mtllib` file are not read.
`Filterply mesh.obj >mesh.ply` converts such a file to PLY, much faster and with much less memory.
Conversely, `Filtermesh mesh.m -to_obj mesh.mtl >mesh.obj` writes an OBJ file with the vertex normals and uv (as
`vn` and `vt`) that refers to the material file `mesh.mtl`.

### Geometry stream (`*.a3d`, `*.pts`)

See the documentation at the end of [`libHh/A3dStream.h`](../libHh/A3dStream.h).

The stream contains polygons, polylines, points, and control codes
(like end-of-frame, end-of-input, change-of-object).
Unlike in a mesh, these primitives do not share vertices.  The stream can be either text or binary.
`Recon`, `Meshfit`, `Polyfit`, and `Subdivfit` read their points either from such a stream (`*.pts`) or directly
from a `*.ply` file (its vertices, with their normals if present); the input must contain only points, so a mesh
given by mistake is an error.  `Filtermesh mesh.m -orderedvertexpts >points.pts` converts the vertices of a mesh
into a stream of points.

### Frame stream (`*.frame`, `*.s3d`)

See the documentation at the end of [`libHh/FrameIO.h`](../libHh/FrameIO.h).

This text or binary format encodes a 4&times;3 affine transformation
(plus an object id and a scalar field-of-view zoom).
It is used to record default viewing configurations, and sequences of frames for flythroughs.
It usually represents the linear transform from object space (or eye space) to world space.
The stream can be either text or binary.

### Progressive mesh (`*.pm`)

This is a binary representation that consists of a coarse base mesh and a sequence of vertex split records.

### Edge collapse / vertex split records (`*.prog`)

This is a temporary text file containing verbose information for a sequence of edge collapse / vertex split records,
written by `MeshSimplify` and read by `Filterprog` (in reverse line order) to create a progressive mesh.
