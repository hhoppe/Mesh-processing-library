# Postfit: refitting reconstructions using mesh optimization

Surface reconstruction from points, as by [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/), robustly
infers the topological type of the surface,
but its surface can be slightly bumpy or blurry where the points are noisy,
and its discretization and meshing over an octree can lead to axis-aligned artifacts.
*Postfit*, as implemented by `Meshfit -postfit`, refits such a mesh directly to the points using
[mesh optimization](https://hhoppe.com/proj/meshopt/).
It moves the mesh vertices to minimize the squared distances from the points to the surface,
regularized by springs whose weights are derived from the data.
The result is visibly cleaner and at least as accurate geometrically, with only half as many faces.

<!-- The thumbnail images link to full-resolution renderings stored as release assets. -->

| Points | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/washington.points.jpg" width="250" alt="washington points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.points.png) | [<img src="images/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="images/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| 100k points (simulated scans) | 56.4 dB; SSIM 0.621 | **56.6 dB**; **SSIM 0.707** |
| [<img src="images/fangyilid.points.jpg" width="250" alt="fangyilid points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.points.png) | [<img src="images/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="images/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| 100k points (simulated scans) | 47.5 dB; SSIM 0.285 | **52.5 dB**; **SSIM 0.338** |
| [<img src="images/bunny.points.jpg" width="250" alt="bunny points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.points.png) | [<img src="images/bunny.poisson.jpg" width="250" alt="bunny poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.poisson.png) | [<img src="images/bunny.postfit.jpg" width="250" alt="bunny postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.png) |
| 362k points (Stanford range scans) | (no ground truth) | (no ground truth) |

For the simulated scans, whose ground truth is known, we quantify accuracy:
1. Geometrically, using the PSNR (in dB) of the symmetric distance between each surface and the ground-truth
   surface, relative to the diagonal of its bounding box, and
2. Visually, using the structural similarity (SSIM) between the shown shaded rendering and a
   rendering of the ground-truth surface.

The large geometric gain for the fangyi lid comes mostly from regions that no scan saw (mainly the inside of
the rim on the underside of the lid), where the PoissonRecon surface strays far from the truth; the SSIM,
measured over the view shown, which consists mostly of regions seen by the scans, is also much improved.

## Overview

Our processing pipeline is as follows:
1. **[PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/)** reconstructs a surface from oriented
   points, solving the difficult problem of inferring its topological type (e.g., its genus): it solves for an
   indicator function whose gradient matches the point normals, and extracts an isosurface.
2. **[MeshToPm](../../progs/README.md#prog_MeshToPm)** simplifies that mesh to half as many faces, which yields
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

Here we refit a reconstruction of the bust of Nefertiti from 100k points sampled from a ground-truth surface
using simulated range scans (16 views, with Gaussian sensor noise, misregistration, and normals estimated in each
scanned grid), which lets us quantify reconstruction accuracy.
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

Optionally, recreate the PoissonRecon mesh (we used [PoissonRecon](https://github.com/mkazhdan/PoissonRecon)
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

Simplify the PoissonRecon mesh to half as many faces to obtain better-shaped triangles:
```bash
nfaces=$(head -c 8000 nefertiti.poisson.ply | grep -a -m1 '^element face' | cut -d' ' -f3)
MeshToPm nefertiti.poisson.ply -trishapeafac 10 -nfaces $((nfaces / 2)) -toply >nefertiti.half.ply
```

Derive the spring weights from the points and the simplified mesh:
```bash
params=$(estimate_postfit_params.py -v nefertiti.points.ply nefertiti.half.ply)
echo $params  # -vspring 26.99 -nspring 0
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
done  # PSNR=66.2 nPSNR=21.5 (poisson); PSNR=66.2 nPSNR=22.4 (postfit)
```

and visually, by saving the renderings and measuring the SSIM of a close-up (`x0,y0,x1,y1` as fractions of the
image) with the script [`postfit_tools.py`](postfit_tools.py):
```bash
for f in truth poisson postfit; do
  G3D_IMAGE=nefertiti.$f.png G3dOGL nefertiti.$f.ply -st nefertiti.s3d -key DmDb -geom 2000x2000
done
for f in poisson postfit; do
  postfit_tools.py ssim nefertiti.truth.png nefertiti.$f.png .39,.38,.735,.75
done  # 0.6563 (poisson); 0.8474 (postfit)
```

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/nefertiti.truth.jpg" width="250" alt="nefertiti truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.truth.png) | [<img src="images/nefertiti.poisson.jpg" width="250" alt="nefertiti poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.png) | [<img src="images/nefertiti.postfit.jpg" width="250" alt="nefertiti postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.png) |
| | distance 66.2 dB; normals 21.5 dB | **distance 66.2 dB**; **normals 22.4 dB** |
| | SSIM 0.656 | **SSIM 0.847** |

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

## Input point sets

- **Simulated scans** (nefertiti, washington, fangyilid): 100k points from 16 orthographic range scans of a
  ground-truth mesh, each sampling a grid of spacing h, with Gaussian sensor noise (0.1 h) along its view
  direction, a random rigid misregistration (a rotation about the scan's centroid and a translation, with
  Gaussian parameters scaled so that the points move by 0.15 h rms), and the usual preprocessing (discarding
  grazing samples and samples next to depth discontinuities).
  As for real scans, the normals are estimated from the points: within each scan, by a plane fit (PCA) to each
  point and its 8 nearest neighbors, oriented toward the scanner.
  The ground truths are detailed scanned models simplified to 1.5M faces.
- **Real scans**, from the [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/) page: the Stanford
  bunny (merged range scans, 362k points), an eagle statue (797k points), and a skeletal torso (merged range
  scans, 3.5M points), all with normals.

## PoissonRecon settings

Each surface was reconstructed by `PoissonRecon --in X.points.ply --out X.poisson.ply <args>` with:

| Model | `<args>` |
| --- | --- |
| nefertiti, washington, fangyilid | `--depth 10 --degree 2 --samplesPerNode 1 --pointWeight 1` |
| bunny | `--depth 10 --pointWeight 0` |
| eagle | `--depth 10 --density`, then `SurfaceTrimmer --in X.poisson.ply --trim 7 --out X.poisson.ply` |
| torso | `--depth 11 --degree 2 --samplesPerNode 5 --pointWeight 1 --confidence` |

For the simulated scans, these settings were among the most accurate ones found; after the refit,
`--pointWeight` 0, 1, or 4 gives nearly the same result.
For the torso, `--samplesPerNode 5` avoids the noise that depth 11 otherwise resolves.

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
With normals estimated from the points, as for real scans, the normal springs do not improve the result
(`-nspring 0`), except to hold flat the folds that strong misregistration can create (e.g., the torso).
The optimization stops when the energy has decreased by less than 1% over the last 10 iterations
(after 35 to 85 iterations on the models below), and it shows its progress on the console.

## Detailed results

All the data files, including the Postfit meshes (e.g., `nefertiti.postfit.ply`), can be downloaded from the
page https://github.com/hhoppe/Mesh-processing-library/releases/tag/postfit-data.

Simulated scans (all thumbnails link to full-size images, the small ones to the signed-error maps):

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="images/washington.truth.jpg" width="250" alt="washington truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.truth.png) | [<img src="images/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="images/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| | 56.4 dB; SSIM 0.621 [<img src="images/washington.poisson.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.errors.png) | **56.6 dB**; **SSIM 0.707** [<img src="images/washington.postfit.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.errors.png) |
| [<img src="images/fangyilid.truth.jpg" width="250" alt="fangyilid truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.truth.png) | [<img src="images/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="images/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| | 47.5 dB; SSIM 0.285 [<img src="images/fangyilid.poisson.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.errors.png) | **52.5 dB**; **SSIM 0.338** [<img src="images/fangyilid.postfit.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.errors.png) |

Real scans:

| PoissonRecon | Postfit |
| --- | --- |
| [<img src="images/eagle.poisson.jpg" width="380" alt="eagle poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.poisson.png) | [<img src="images/eagle.postfit.jpg" width="380" alt="eagle postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.png) |
| eagle (797k points) | `-vspring 3 -nspring 3` |
| [<img src="images/torso.poisson.jpg" width="380" alt="torso poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.poisson.png) | [<img src="images/torso.postfit.jpg" width="380" alt="torso postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.png) |
| torso (3.5M points) | `-vspring 100 -nspring 3` |

The spring weights for the fangyi lid (`-vspring 11 -nspring 0`) and of the real scans, including the bunny
(`-vspring 20 -nspring 0`), were chosen visually (see [Limitations](#limitations)).

With `-v`, `estimate_postfit_params.py` also prints the statistics from which it derives the spring weights:
```bash
estimate_postfit_params.py -v nefertiti.points.ply nefertiti.half.ply
# points: 100006
# mesh vertices: 226670
# point spacing s (median nearest-neighbor distance): 1.104
# point noise sigma (along the normals): 0.4087
# relative noise sigma/s: 0.3703
# relative mesh curvature kappa*s: 0.06159
# points per vertex n_p: 0.4412
-vspring 26.99 -nspring 0
```

| Model | Points | Vertices | σ/s | κs | n<sub>p</sub> | `-vspring` | `-nspring` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| nefertiti | 100k | 227k | 0.370 | 0.062 | 0.44 | 27.0 | 0 |
| washington | 100k | 265k | 0.360 | 0.072 | 0.38 | 22.8 | 0 |
| fangyilid | 100k | 262k | 0.347 | 0.069 | 0.38 | 22.1 (used 11) | 0 |
| bunny | 362k | 346k | 0.352 | 0.029 | 1.05 | 39.5 (used 20) | 0 |
| eagle | 797k | 994k | 0.161 | 0.128 | 0.80 | 0.76 (used 3) | 0 (used 3) |
| torso | 3.49M | 544k | 0.602 | 0.043 | 6.41 | 9.47 (used 100) | 0 (used 3) |

The script [`run_postfit_all.sh`](run_postfit_all.sh) downloads the data and reproduces all these results, listing
the crop, error scale, and any tuned spring weights of each model.

## Limitations

- The spring weights of `estimate_postfit_params.py` are only a starting point.
  Its noise estimate, from neighboring points, misses errors that are correlated over whole scans, so it
  underestimates the vertex-spring weight for strongly misregistered scans (eagle and torso: 0.76 and 9.5
  instead of 3 and 100); conversely, it overestimates it for the fangyi lid and the bunny (22 and 40 instead of
  11 and 20).
- Misregistered scans can leave thin creases along their seams (e.g., on the neck of the bunny).
- Regions that the scans barely see, such as the recesses of the eyes and ears of Nefertiti, have few
  points, so the refit does not improve them.
- Evaluating the reconstruction quality of a real scan can be difficult, even subjectively, for some models.
  The eagle is an abstract, stylized carving, so without seeing the statue it is difficult to judge which of its
  fine wrinkles are noise and which are detail; for a realistic face, in contrast, we expect a surface that is
  smooth except at particular features.

## Using postfit on your own data

- The points must have normals, consistently oriented (e.g., outward), as PoissonRecon requires anyway.
- `estimate_postfit_params.py` and `postfit_tools.py` read only binary PLY files, whereas Meshfit also reads
  ASCII PLY files; `Filtermesh file.ply -toply >binary.ply` converts an ASCII PLY file (points or mesh) to
  binary.
- The mesh must consist of triangles; it may have boundaries, as a trimmed PoissonRecon mesh does (e.g., the
  eagle).
- To tune the spring weights, start from `estimate_postfit_params.py` and adjust by factors of about 2:
  - remaining noise or bumps, or thin creases along the seams between scans, call for a larger `-vspring`;
  - lost detail, or thin parts that become thinner, call for a smaller `-vspring`;
  - crack-like folds on flat regions of strongly misregistered scans call for adding normal springs (e.g.,
    `-nspring 3`).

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
