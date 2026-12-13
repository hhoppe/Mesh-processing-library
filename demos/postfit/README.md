# Postfit: refitting reconstructions using mesh optimization

Surface reconstruction from points, as by [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/), robustly
infers the topological type of the surface,
but its surface can be slightly bumpy or blurry where the points are noisy,
and its discretization and meshing over an octree can lead to axis-aligned artifacts.
*Postfit*, as implemented by `Meshfit -postfit`, refits such a mesh directly to the points using
[mesh optimization](https://hhoppe.com/proj/meshopt/).
It moves the mesh vertices to minimize the squared distances from the points to the surface,
regularized by springs whose weights are derived from the data.
The result is more accurate and visibly cleaner, with only half as many faces.

<!-- The thumbnail images link to full-resolution renderings stored as release assets. -->

| Points | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/washington.points.jpg" width="250" alt="washington points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.points.png) | [<img src="images/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="images/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| 100k points (simulated scans) | 57.7 dB; SSIM 0.657 | **58.3 dB**; **SSIM 0.723** |
| [<img src="images/fangyilid.points.jpg" width="250" alt="fangyilid points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.points.png) | [<img src="images/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="images/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| 100k points (simulated scans) | 48.3 dB; SSIM 0.331 | **49.2 dB**; **SSIM 0.363** |
| [<img src="images/bunny.points.jpg" width="250" alt="bunny points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.points.png) | [<img src="images/bunny.poisson.jpg" width="250" alt="bunny poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.poisson.png) | [<img src="images/bunny.postfit.jpg" width="250" alt="bunny postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.png) |
| 362k points (Stanford range scans) | (no ground truth) | (no ground truth) |

For the simulated scans, whose ground truth is known, we quantify accuracy:
1. Geometrically, using the PSNR (in dB) of the distances between each surface and the ground-truth surface,
   relative to the diagonal of its bounding box, and
2. Visually, using the structural similarity (SSIM) between the shown shaded rendering and a
   rendering of the ground-truth surface.

## Overview

Our processing pipeline is as follows:
1. **[PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/)** reconstructs a surface from oriented
   points, solving the difficult problem of inferring its topological type (e.g., its genus): it solves for an
   indicator function whose gradient matches the point normals, and extracts an isosurface.
2. **[MeshToPm](../../progs/README.md#prog_MeshToPm)** simplifies that mesh to half its faces, which yields
   better-shaped triangles.
3. **estimate_postfit_params.py** measures the noise of the points, the curvature of the mesh, and the number
   of points per vertex, and from these derives the spring weights for Meshfit.
4. **[Meshfit -postfit](../../progs/README.md#prog_Meshfit)** optimizes the vertex positions (holding
   connectivity fixed) to minimize
   - the squared distances from the points to the surface,
   - *vertex springs* (`-vspring`): for each vertex, its squared distance from the average of its neighbors,
     which penalizes bending, and
   - *normal springs* (`-nspring`): for each face, the squared components of its edges along the average
     normal of the points projecting onto it, which flattens the surface only along the data normals.

## Running example

Here we refit a reconstruction of the bust of Nefertiti from 100k points sampled by simulated range scans
(16 views, with Gaussian sensor noise and misregistration), which lets us measure the accuracy against the
ground truth.
The commands run in `bash`, in a working directory of your choice, with the
[executables of this library](../../README.md) and the scripts of this directory (`demos/postfit/`) in the
`PATH`, e.g.:
```bash
repo=/path/to/Mesh-processing-library  # The root of your clone of this repository.
export PATH="$repo/bin/unix:$repo/bin/msbuild:$repo/demos/postfit:$PATH"
```

Download the points, the PoissonRecon triangle mesh, the ground-truth mesh, and view parameters:
```bash
url=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data
for f in nefertiti.{points.ply,poisson.ply,truth.ply,s3d}; do curl -fsSLO $url/$f; done
```

Optionally, recreate the PoissonRecon mesh (using [PoissonRecon](https://github.com/mkazhdan/PoissonRecon)
version 18.76):
```bash
PoissonRecon --in nefertiti.points.ply --out nefertiti.poisson.ply --depth 10 --degree 2 \
  --samplesPerNode 1 --pointWeight 1
```

View the points and the PoissonRecon surface (keys `Dm` for flat shading and `Db` to show backfaces in green):
```bash
G3dOGL nefertiti.points.ply -st nefertiti.s3d -thickpoint 1
G3dOGL nefertiti.poisson.ply -st nefertiti.s3d -key DmDb
```

| Points | PoissonRecon |
| --- | --- |
| [<img src="images/nefertiti.points.jpg" width="300" alt="nefertiti points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.points.png) | [<img src="images/nefertiti.poisson.jpg" width="300" alt="nefertiti poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.png) |

Simplify the PoissonRecon mesh to half its faces to obtain better-shaped triangles:
```bash
nfaces=$(head -c 4000 nefertiti.poisson.ply | grep -a -m1 '^element face' | cut -d' ' -f3)
MeshToPm nefertiti.poisson.ply -trishapeafac 10 -nfaces $((nfaces / 2)) -toply >nefertiti.half.ply
```

Derive the spring weights from the points and the simplified mesh:
```bash
params=$(estimate_postfit_params.py -v nefertiti.points.ply nefertiti.half.ply)
echo $params  # -vspring 6.302 -nspring 11.59
```

Refit the mesh to the points:
```bash
Meshfit -fi nefertiti.points.ply -mf nefertiti.half.ply $params -postfit -toply >nefertiti.postfit.ply
G3dOGL nefertiti.postfit.ply -st nefertiti.s3d -key DmDb
```

Compare both surfaces with the ground truth, geometrically (`PSNR` of the distances and `nPSNR` of the
normals):
```bash
G3dOGL nefertiti.truth.ply -st nefertiti.s3d -key DmDb
for f in poisson postfit; do
  MeshDistance -mfile nefertiti.truth.ply -mfile nefertiti.$f.ply -distance 2>&1 | grep PSNR
done
```

and visually, by saving the renderings and measuring the SSIM of a close-up (`x0,y0,x1,y1` as fractions of the
image) with the script [`postfit_tools.py`](postfit_tools.py):
```bash
for f in truth poisson postfit; do
  G3D_IMAGE=nefertiti.$f.png G3dOGL nefertiti.$f.ply -st nefertiti.s3d -key DmDb -geom 2000x2000
done
for f in poisson postfit; do
  postfit_tools.py ssim nefertiti.truth.png nefertiti.$f.png .39,.38,.735,.75
done
```

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/nefertiti.truth.jpg" width="250" alt="nefertiti truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.truth.png) | [<img src="images/nefertiti.poisson.jpg" width="250" alt="nefertiti poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.png) | [<img src="images/nefertiti.postfit.jpg" width="250" alt="nefertiti postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.png) |
| | distance 67.5 dB; normals 22.4 dB | **distance 68.4 dB**; **normals 24.1 dB** |
| | SSIM 0.671 | **SSIM 0.843** |

We visualize geometric accuracy by measuring the signed distance of each surface to the ground truth (blue
inside, red outside, saturated at 0.2% of the diagonal).
We see that Postfit removes noise from the PoissonRecon surface.
Errors remain in the recesses of the eyes and ears, which are largely occluded in the simulated scans:
```bash
for f in poisson postfit; do
  postfit_tools.py errors nefertiti.truth.ply nefertiti.$f.ply .002 nefertiti.$f.errors.ply
  G3dOGL nefertiti.$f.errors.ply -st nefertiti.s3d -key DmDb -lightambient .6 -lightsource .4
done
```

| PoissonRecon error | Postfit error |
| --- | --- |
| [<img src="images/nefertiti.poisson.errors.jpg" width="300" alt="nefertiti poisson errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.errors.png) | [<img src="images/nefertiti.postfit.errors.jpg" width="300" alt="nefertiti postfit errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.errors.png) |

The script [`run_postfit.sh`](run_postfit.sh) performs all the above pipeline steps for a model;
it saves all the views rather than opening interactive windows by using `G3D_IMAGE=<file.png> G3dOGL <args>`:
```bash
run_postfit.sh nefertiti . results .39,.38,.735,.75 .002
```

## Point sets

- **Simulated scans** (nefertiti, washington, fangyilid): 100k points from 16 orthographic range scans of a
  ground-truth mesh, each sampling a grid of spacing h, with Gaussian sensor noise (0.1 h) along its view
  direction, a random rigid misregistration (Gaussian, 0.15 h rms), and the usual preprocessing (discarding
  grazing samples and samples next to depth discontinuities).
  The point normals are those of the ground truth (rotated with each scan), i.e., free of noise.
  The ground truths are detailed scanned models simplified to 1.5M faces.
- **Real scans**, from the [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/) page: the Stanford
  bunny (merged range scans, 362k points), an eagle statue (797k points), and a skeletal torso (merged range
  scans, 3.5M points), all with normals.

## PoissonRecon settings

Each PoissonRecon surface was reconstructed with
`PoissonRecon --in X.points.ply --out X.poisson.ply <args>`, using:

| Model | `<args>` |
| --- | --- |
| nefertiti, washington, fangyilid | `--depth 10 --degree 2 --samplesPerNode 1 --pointWeight 1` |
| bunny | `--depth 10 --pointWeight 0` |
| eagle | `--depth 10 --density`, then `SurfaceTrimmer --in X.poisson.ply --trim 7 --out X.poisson.ply` |
| torso | `--depth 10 --pointWeight 0 --confidence` |

For the simulated scans, these settings were the most accurate ones found (with `--pointWeight 16` for
noise-free points).

## Meshfit optimization

`Meshfit -postfit` minimizes its energy over all the vertex coordinates jointly, with L-BFGS, a
limited-memory quasi-Newton method with a backtracking line search
([`libHh/NonlinearOptimization.h`](../../libHh/NonlinearOptimization.h)).
(The 1993 paper instead alternated between projecting the points and solving a linear least-squares problem.)
At each evaluation, every point is projected anew onto the surface, by a local search from its previous
closest face, and the gradient treats the closest points as fixed, which is exact because the distance is
stationary with respect to the position of its closest point on the surface.
The normal springs act only on the faces onto which points project.
Each such face has a *data normal*, the sum of the normals of its points, excluding those that point away from
the face; its edges are penalized along the direction of that sum, with a weight proportional to its length,
i.e., roughly to the number of points.
The data normals are computed once, at the start, and then held fixed.
With fewer points than faces, as for the simulated scans, many faces have no normal spring.
The optimization stops when the energy has decreased by less than 1% over the last 10 iterations
(after 60 to 90 iterations on the models below), and it shows its progress on the console.

## Detailed results

All the data files, including the Postfit meshes (e.g., `nefertiti.postfit.ply`), can be downloaded from the
page https://github.com/hhoppe/Mesh-processing-library/releases/tag/postfit-data.

Simulated scans (all thumbnails link to full-size images, the small ones to the signed-error maps):

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/washington.truth.jpg" width="250" alt="washington truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.truth.png) | [<img src="images/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="images/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| | 57.7 dB; SSIM 0.657 [<img src="images/washington.poisson.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.errors.png) | **58.3 dB**; **SSIM 0.723** [<img src="images/washington.postfit.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.errors.png) |
| [<img src="images/fangyilid.truth.jpg" width="250" alt="fangyilid truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.truth.png) | [<img src="images/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="images/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| | 48.3 dB; SSIM 0.331 [<img src="images/fangyilid.poisson.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.errors.png) | **49.2 dB**; **SSIM 0.363** [<img src="images/fangyilid.postfit.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.errors.png) |

Real scans:

| PoissonRecon | Postfit |
| --- | --- |
| [<img src="images/eagle.poisson.jpg" width="380" alt="eagle poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.poisson.png) | [<img src="images/eagle.postfit.jpg" width="380" alt="eagle postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.png) |
| eagle (797k points) | `-vspring 3 -nspring 3` |
| [<img src="images/torso.poisson.jpg" width="380" alt="torso poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.poisson.png) | [<img src="images/torso.postfit.jpg" width="380" alt="torso postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.png) |
| torso (3.5M points) | `-vspring 100 -nspring 3` |

For the real scans, including the bunny (`-vspring 10 -nspring 3`), the spring weights from
`estimate_postfit_params.py` are not yet reliable (see [Limitations](#limitations)), and the spring weights
shown were chosen visually.

With `-v`, `estimate_postfit_params.py` also prints the statistics from which it derives the spring weights:
```bash
estimate_postfit_params.py -v nefertiti.points.ply nefertiti.half.ply
# points: 100006
# mesh vertices: 227219
# point spacing s (median nearest-neighbor distance): 1.104
# point noise sigma (along the normals): 0.4079
# relative noise sigma/s: 0.3695
# relative mesh curvature kappa*s: 0.06393
# points per vertex n_p: 0.4401
-vspring 6.302 -nspring 11.59
```

| Model | Points | Vertices | σ/s | κs | n<sub>p</sub> | `-vspring` | `-nspring` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| nefertiti | 100k | 227k | 0.370 | 0.064 | 0.44 | 6.30 | 11.6 |
| washington | 100k | 267k | 0.349 | 0.077 | 0.37 | 4.75 | 9.09 |
| fangyilid | 100k | 265k | 0.350 | 0.086 | 0.38 | 3.89 | 7.58 |
| bunny | 362k | 346k | 0.352 | 0.029 | 1.05 | 9.89 (used 10) | 16.0 (used 3) |
| eagle | 797k | 994k | 0.161 | 0.128 | 0.80 | 0.19 (used 3) | 0.44 (used 3) |
| torso | 3.49M | 695k | 0.602 | 0.052 | 5.02 | 2.11 (used 100) | 3.52 (used 3) |

The script [`run_postfit_all.sh`](run_postfit_all.sh) downloads the data and reproduces all these results, listing
the crop, error scale, and any tuned spring weights of each model.

## Limitations

- For real scans, the spring weights of `estimate_postfit_params.py` are not yet reliable.
  Their formula was fitted to simulated scans whose point normals are exact, whereas real point normals are noisy:
  it overestimates the useful normal-spring weight (bunny: 16 instead of 3, which imprints the scan seams as
  creases), and it underestimates the noise where errors are correlated across scans (eagle and torso:
  vertex-spring weights 0.19 and 2.1 instead of 3 and 100).
- Regions that the scans barely see, such as the recesses of the eyes and ears of the Nefertiti, have few
  points, so the refit does not improve them.
- The eagle is an abstract, stylized carving, so without seeing the statue it is difficult to judge which of
  its fine wrinkles are noise and which are detail; for a realistic face, in contrast, we expect a surface that
  is smooth except at particular features.

## Using postfit on your own data

- The points must have normals, consistently oriented (e.g., outward), as PoissonRecon requires anyway.
- `estimate_postfit_params.py` and `postfit_tools.py` read only binary PLY files, whereas Meshfit also reads
  ASCII PLY files and the other formats of this library;
  `Filtermesh file.ply -toply >binary.ply` converts an ASCII PLY file (of points or of a mesh) to binary.
- The mesh must consist of triangles; it may have boundaries, as a trimmed PoissonRecon mesh does (e.g., the
  eagle).
- To tune the spring weights, start from those of `estimate_postfit_params.py` (or, for real scans, from
  `-vspring 10 -nspring 3`), and adjust them by factors of about 3:
  - remaining noise or bumps call for a larger `-vspring`;
  - thin creases, e.g., along the seams between scans, call for a smaller `-nspring`;
  - lost detail, or thin parts that become thinner, call for a smaller `-vspring`.

## Requirements

- The executables of this library, [built](../../make/README.md) on Linux, macOS, or Windows.
- `bash` (on Windows, e.g., Git Bash: `winget install Git.Git`, or Cygwin).
- Python 3, as the command `python3`, with NumPy, SciPy, and Pillow (`pip install numpy scipy pillow`).
  On Windows, the python.org installer provides only the command `python`, whereas a virtual environment
  created with [uv](https://docs.astral.sh/uv/) also provides `python3`
  (`winget install astral-sh.uv`, then `uv venv` and `uv pip install numpy scipy pillow`).
- For the renderings by `G3dOGL`, OpenGL (a GPU driver or Mesa's software renderer) and a window system,
  which on a Linux machine without a display can be the virtual X server `Xvfb`
  (e.g., `xvfb-run -a run_postfit.sh ...`).

## Data credits

- Nefertiti: the 3D scan of the Bust of Nefertiti by the Staatliche Museen zu Berlin (Ägyptisches Museum und
  Papyrussammlung), released by Cosmo Wenman on [Thingiverse](https://www.thingiverse.com/thing:3974391),
  [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
  The files derived from it here (ground truth, points, and meshes) are shared under the same license.
- George Washington (after Giuseppe Ceracchi):
  [Smithsonian](https://www.si.edu/object/3d/george-washington:d8c63fde-4ebc-11ea-b77f-2e728ce88125), CC0.
- Ritual wine container (fangyi):
  [Smithsonian](https://www.si.edu/object/3d/ritual-wine-container-fangyi-maskstaotie-serpents-and-birds:d8c62f94-4ebc-11ea-b77f-2e728ce88125),
  CC0.
- Bunny: [Stanford 3D Scanning Repository](https://graphics.stanford.edu/data/3Dscanrep/).
- Eagle: EPFL Geometric Computing Laboratory ([Scanning 3D Statues from Photos](https://lgg.epfl.ch/statues.php)),
  via the [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/) page.
- Torso: point set from the [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/) page.

## References

- H. Hoppe, T. DeRose, T. Duchamp, J. McDonald, W. Stuetzle.
  [Mesh optimization](https://hhoppe.com/proj/meshopt/). ACM SIGGRAPH 1993.
- M. Kazhdan, M. Bolitho, H. Hoppe. [Poisson surface reconstruction](https://hhoppe.com/proj/poissonrecon/).
  Symposium on Geometry Processing 2006.
- M. Kazhdan, H. Hoppe. [Screened Poisson surface reconstruction](https://hhoppe.com/proj/screenedpoisson/).
  ACM Transactions on Graphics 32(3), 2013.
- Z. Wang, A. C. Bovik, H. R. Sheikh, E. P. Simoncelli.
  [Image quality assessment: from error visibility to structural similarity](https://doi.org/10.1109/TIP.2003.819861).
  IEEE Transactions on Image Processing 13(4), 2004.
- D. C. Liu, J. Nocedal.
  [On the limited memory BFGS method for large scale optimization](https://doi.org/10.1007/BF01589116).
  Mathematical Programming 45, 1989.
