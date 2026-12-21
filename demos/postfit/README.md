# Postfit: refitting reconstructions using mesh optimization

Poisson surface reconstruction ([PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/)) reliably infers
the topology of a surface from points, but noisy points and misaligned scans leave bumps and ripples in its geometry.
*Postfit*, as implemented by `Meshfit -postfit`, refits the reconstructed mesh to the points using
[mesh optimization](https://hhoppe.com/proj/meshopt/).
It keeps the topology of the mesh and moves its vertices to minimize the squared distances from the points to the
surface, regularized by springs whose weights are derived automatically from the data.
The result is visibly cleaner, with comparable geometric accuracy and half as many faces.
Because the refitted surface is smooth, it can optionally be [simplified](#optional-simplification) to a much smaller
number of faces with hardly any visible change.

Here are close-ups of example results for three models (`washington`, `fangyilid`, and `bunny`):

<!-- The thumbnail images link to full-resolution renderings stored as release assets. -->

| Points | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.points.jpg" width="250" alt="washington points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.points.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| 100k points (simulated scans) | 56.4 dB; SSIM 0.627 | **56.9 dB**; **SSIM 0.689** |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.points.jpg" width="250" alt="fangyilid points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.points.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| 100k points (simulated scans) | 47.5 dB; SSIM 0.387 | **52.8 dB**; **SSIM 0.424** |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.points.jpg" width="250" alt="bunny points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.points.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.poisson.jpg" width="250" alt="bunny poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.jpg" width="250" alt="bunny postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.png) |
| 362k points (Stanford range scans) | (no ground truth) | (no ground truth) |

For the simulated scans, whose ground truth is known, we quantify accuracy:
1. Geometrically, using the PSNR (in dB) of the symmetric distance between each surface and the ground-truth
   surface, relative to the diagonal of its bounding box, and
2. Visually, using the structural similarity (SSIM) between the shown shaded rendering and a
   rendering of the ground-truth surface.

The large geometric gain for the second example (`fangyilid`) comes mostly from regions that no scan saw
(mainly the inside of the rim on the underside of the lid), where the PoissonRecon surface strays far from
the truth; the SSIM, measured over the view shown, which consists mostly of regions seen by the scans, is also
much improved.

## Overview

Our processing pipeline is as follows:
1. **[PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/)** reconstructs a surface from oriented
   points, solving the difficult problem of inferring its topological type (e.g., its genus): it solves for an
   indicator function whose gradient matches the point normals, and extracts an isosurface.
2. **[MeshToPm](../../progs/README.md#prog_MeshToPm)** simplifies that mesh to half as many faces, which yields
   better-shaped triangles.
3. **[Meshfit -estimatevspring](#automatic-parameter-estimation)** derives the spring weight for the refit
   from two statistics: the noise of the points (their scatter about the surface, averaged over the few points
   near each mesh vertex), and the curvature of the surface (measured on a simplified copy of the mesh, so that
   the noise does not inflate it).
4. **[Meshfit -postfit](../../progs/README.md#prog_Meshfit)** removes the
   [outlier points](#rejection-of-outlier-points) and optimizes the vertex positions (holding connectivity fixed)
   to minimize
   - the squared distances from the points to the surface, and
   - *vertex springs* (`-vspring`): for each vertex, its squared distance from the average of its neighbors,
     which penalizes bending.
5. Optionally, **[MeshToPm](../../progs/README.md#prog_MeshToPm)** simplifies the refitted mesh,
   preserving not only the surface geometry but also the interpolated normal field.

## Running example

Here we refit a reconstruction of the bust of Nefertiti from 100k points sampled from a ground-truth surface
using simulated range scans (16 views, with Gaussian sensor noise, misregistration, and normals estimated in each
scanned grid), which lets us quantify reconstruction accuracy.
(The demo [`create_postfit_nefertiti`](../create_postfit_nefertiti.sh) runs a smaller version of this example on
data in [`demos/data`](../data), without downloads, with less noisy points and a smaller ground-truth surface.)
The commands run in `bash`, in a working directory of your choice, with the
[executables of this library](../../README.md) and the scripts of this directory (`demos/postfit/`) in the
`PATH`, e.g.:
```bash
repo=/path/to/Mesh-processing-library  # The root of your clone of this repository.
export PATH="$repo/bin:$repo/bin/msbuild:$repo/bin/unix:$repo/demos/postfit:$PATH"
```

Download the points, the PoissonRecon triangle mesh, the ground-truth mesh, and view parameters:
```bash
url=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data
for f in nefertiti.{points.ply,poisson.ply,truth.ply,s3d,veryclose.s3d}; do curl -fsSLO $url/$f; done
```

**Step 1:** Optionally, recreate the PoissonRecon mesh
(we used [PoissonRecon](https://github.com/mkazhdan/PoissonRecon) version 18.76):
```bash
PoissonRecon --in nefertiti.points.ply --out nefertiti.poisson.ply --depth 10 --degree 2 \
  --samplesPerNode 1 --pointWeight 1
```

View the points and the PoissonRecon surface (key `Db` shows backfaces in green):
```bash
G3dOGL nefertiti.points.ply -st nefertiti.s3d -thickpoint 1
G3dOGL nefertiti.poisson.ply -st nefertiti.s3d -key Db
```

| Points | PoissonRecon |
| --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.points.jpg" width="300" alt="nefertiti points">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.points.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.jpg" width="300" alt="nefertiti poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.png) |

**Step 2:** Simplify the PoissonRecon mesh to half as many faces to obtain better-shaped triangles:
```bash
nfaces=$(head -c 8000 nefertiti.poisson.ply | grep -a -m1 '^element face' | cut -d' ' -f3)
MeshToPm nefertiti.poisson.ply -fit 0 -trishapeafac 10 -nfaces $((nfaces / 2)) -toply >nefertiti.half.ply
g3d_cmp nefertiti.{poisson,half}.ply -key DmDe -st nefertiti.veryclose.s3d
```

| PoissonRecon mesh (close-up of the nose) | Simplified to half as many faces |
| --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.mesh.jpg" width="400" alt="nefertiti poisson mesh">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.mesh.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.half.mesh.jpg" width="400" alt="nefertiti half mesh">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.half.mesh.png) |

**Step 3:** Derive the spring weight from the points and the simplified mesh:
```bash
params=$(Meshfit -fi nefertiti.points.ply -mf nefertiti.half.ply -estimatevspring)  # -vspring 61.13
```

**Step 4:** Refit the mesh to the points:
```bash
Meshfit -fi nefertiti.points.ply -mf nefertiti.half.ply $params -postfit -toply >nefertiti.postfit.ply
G3dOGL nefertiti.postfit.ply -st nefertiti.s3d -key Db
```

Compare both surfaces with the ground truth geometrically (`PSNR` of the distances and `nPSNR` of the
normals):
```bash
G3dOGL nefertiti.truth.ply -st nefertiti.s3d -key Db
for f in poisson postfit; do
  MeshDistance -mfile nefertiti.truth.ply -mfile nefertiti.$f.ply -distance 2>&1 | grep PSNR
done  # PSNR=66.2 nPSNR=21.5 (poisson); PSNR=65.4 nPSNR=22.0 (postfit).
```

Also compare visually, by saving the renderings and measuring the SSIM of a close-up
with the script [`postfit_tools.py`](postfit_tools.py):
```bash
for f in truth poisson postfit; do
  G3D_IMAGE=nefertiti.$f.png G3dOGL nefertiti.$f.ply -st nefertiti.s3d -key Db -geom 2000x2000
done
for f in poisson postfit; do
  postfit_tools.py ssim nefertiti.truth.png nefertiti.$f.png .39,.38,.735,.75  # Close-up crop x0,y0,x1,y1.
done  # 0.7370 (poisson); 0.8897 (postfit).
```

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.truth.jpg" width="250" alt="nefertiti truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.truth.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.jpg" width="250" alt="nefertiti poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.jpg" width="250" alt="nefertiti postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.png) |
| | **distance 66.2 dB**; normals 21.5 dB | distance 65.4 dB; **normals 22.0 dB** |
| | SSIM 0.737 | **SSIM 0.890** |

The slightly lower distance PSNR of Postfit, despite its visibly better surface, is a weakness of that measure
(see [Accuracy measures](#accuracy-measures)).

Visualize the geometric accuracy by measuring the signed distance of each surface to the ground truth (blue
inside, red outside, saturated at 0.2% of the diagonal):
```bash
for f in poisson postfit; do
  postfit_tools.py errors nefertiti.truth.ply nefertiti.$f.ply .002 nefertiti.$f.errors.ply
done
g3d_cmp nefertiti.{poisson,postfit}.errors.ply -st nefertiti.s3d -key Db -lightambient .5 -lightsource .3
```

| PoissonRecon error | Postfit error |
| --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.errors.jpg" width="300" alt="nefertiti poisson errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.poisson.errors.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.errors.jpg" width="300" alt="nefertiti postfit errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.errors.png) |

Postfit removes the noise of the PoissonRecon surface.
Errors remain in the recesses of the eyes and ears, which are largely occluded in the simulated scans.

<a id="optional-simplification"></a>**Step 5:** Optional simplification

The refitted mesh is uniformly dense, with many more faces than its smooth surface requires.
We simplify it until its estimated rms distance from the refitted mesh reaches 6e-5 of the bounding box diagonal,
with an increased weight on the normals (`-norfac 6`), since the shading of the smooth surface reveals their errors:
```bash
MeshToPm nefertiti.postfit.ply -norfac 6 -maxqemdist 6e-5 -toply >nefertiti.simplified.ply
g3d_cmp nefertiti.{postfit,simplified}.ply -st nefertiti.s3d -key DbDmDe  # 'De' shows the edges.
```

| Postfit | Simplified |
| --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.edges.jpg" width="300" alt="nefertiti postfit, bottom third with edges">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.simplified.edges.jpg" width="300" alt="nefertiti simplified, bottom third with edges">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.simplified.png) |
| 453,336 faces | **23,450 faces** (5.2%) |
| distance 65.4 dB; normals 22.0 dB; SSIM 0.890 | distance 65.4 dB; normals 22.0 dB; SSIM 0.888 |

The simplification hardly affects the accuracy with respect to the ground truth, because the distance that it adds is
much smaller than that between the refitted surface and the truth.

The script [`run_postfit.sh`](run_postfit.sh) performs all the above pipeline steps for a model;
it saves all the views rather than opening interactive windows by using `G3D_IMAGE=<file.png> G3dOGL <args>`:
```bash
run_postfit.sh nefertiti . results .39,.38,.735,.75 .002  # Close-up crop x0,y0,x1,y1; error-map scale.
```

## Input point sets

- **Simulated scans** (nefertiti, washington, fangyilid): 100k points from 16 orthographic range scans of a
  ground-truth mesh, each sampling a grid of spacing h, with Gaussian sensor noise (0.1 h) along its view
  direction, a random rigid misregistration (a rotation about the scan's centroid and a translation, with
  Gaussian parameters scaled so that the points move by 0.15 h rms), and the usual preprocessing (discarding
  grazing samples and samples next to depth discontinuities).
  As for real scans, the normals are estimated from the points: within each scan, by a plane fit (PCA) to each
  point and its 8 nearest neighbors, oriented toward the scanner.

  The ground truth meshes are detailed scanned models simplified to 1.5M faces
  (`Filtermesh -inscribedc -normalized_maxcrit .02 -reduce | MeshToPm - -norfac 0 -nfaces 1500000`; see
  provenance comments in the PLY file headers).
  The script [`simulate_scans.py`](simulate_scans.py) generates scans from a mesh, and
  [`simulate_all.sh`](simulate_all.sh) regenerates the three point sets (in about 4 minutes each),
  together with the scan label of each point (`X.scans.npy`, also in the release), which allows
  validating a reconstruction using points of an excluded scan.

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

For the simulated scans, these settings were among the most accurate ones found, and the refit gives nearly
the same result whether PoissonRecon uses `--pointWeight` 0, 1, or 4.
For the torso, depth 11 is fine enough to reconstruct the noise, which `--samplesPerNode 5` averages away.

## Meshfit optimization

`Meshfit -postfit` differs from the 1993 paper in three ways:
- Its regularization is the vertex springs, which penalize bending, rather than the edge springs of the paper
  (`Meshfit -spring`), which penalize squared edge lengths and so pull the surface toward minimal area.
- It minimizes the energy with L-BFGS, a limited-memory quasi-Newton method with a backtracking line search
  ([`libHh/NonlinearOptimization.h`](../../libHh/NonlinearOptimization.h)), rather than by alternating between
  projecting the points and solving a linear least-squares problem.
- It holds the mesh connectivity fixed, whereas the paper also optimized it by edge collapses, splits, and swaps.

At each evaluation, every point is projected anew onto the surface, by a local search from its previous
closest face, and the gradient treats the closest points as fixed, which is exact because the distance is
stationary with respect to the position of its closest point on the surface.
The optimization stops when the energy has decreased by less than 1% over the last 10 iterations
(after 40 to 90 iterations on the models below).

## Rejection of outlier points

An elegant aspect of Poisson surface reconstruction is that it considers all the input points together, in a
single global linear solution.
That same global coupling becomes a weakness on real scans, whose points are both incomplete and inconsistent.
Where the surface is occluded, the reconstruction is underdetermined and may balloon outward, away from the data,
potentially leaving isolated islands of points with no surface through them.
And, misregistered scans can introduce parallel layers of points, which no single surface can interpolate;
the reconstruction follows one layer or passes between them.

The refit, in contrast, is local: each point pulls on the surface at its closest point.
So a point that lies off the layer of data around its closest point pulls the surface toward data that belongs
elsewhere.
For the torso, which is shown in cross-section below with its points (gray) and PoissonRecon surface (blue), the
scapula (at left) is a thin plate whose back side is such an island: PoissonRecon reconstructs only its front
sheet, and the points of the back side (red), which could pull that sheet into narrow folds, should be
classified as outliers.

To detect such outliers before the refit, `Meshfit -postfit` tests each point against the local layer of points
where it projects onto the mesh.
For each point, the 32 points nearest its closest point on the mesh, among those whose normals are within 60° of
the face normal there, define a local layer through their principal components.
The point is removed if its offset along the layer normal exceeds 5 times the layer thickness (the standard
deviation along that normal), i.e., if it lies outside a tubular neighborhood of the layer.
The test uses only local statistics, so it adapts to nonuniform sampling and noise;
`-outlierlayer f` sets the factor, which defaults to 5, and `-outlierlayer 0` disables the rejection.
The default setting removes 1.2% of the points of the torso, and at most 0.1% of the points of the other models:

<img src="images/torso.slab_outliers.png" width="500" alt="torso cross-section with rejected points">

## Accuracy measures

The PSNR of the symmetric distance favors surfaces that are slightly wiggly.
With weak springs, the refit *overfits*: it follows the noise of the points, so its surface wiggles about the true one.
Each distance is measured to the closest point of the other surface, a minimum that discards the direction of
the offset: a surface that oscillates around the truth crosses it often, so it lies close to the truth
everywhere, even though its normals are badly wrong.
(Similarly, in nonparametric regression, the amount of smoothing that best estimates a function may differ from that
which best estimates its derivatives; see [Dai et al. 2016](#references).)
Smoothing removes the oscillations, but it also slightly rounds the true detail, a systematic offset that the
distance penalizes over whole regions.
Hence the distance PSNR peaks at weaker springs than look best: for Nefertiti, it is highest (67.0 dB) at
`-vspring 4.8`, where the surface is visibly noisy, and it is 65.4 dB at the default `-vspring 61.1`.
The PSNR of the normals and the SSIM of the renderings, which depend on the orientation of the surface,
penalize the wiggles; the default spring weight aims at the best visual quality.

## Detailed results

All the data files, including the Postfit meshes (e.g., `nefertiti.postfit.ply`) and their simplified versions,
can be downloaded from the page https://github.com/hhoppe/Mesh-processing-library/releases/tag/postfit-data.
All thumbnails link to full-size images in this same directory;
the small thumbnails link to signed-error maps.
The script [`run_postfit_all.sh`](run_postfit_all.sh) downloads the data (into `data/`) and reproduces all the
results of this page (in `results/`).
The script [`create_readme_images.py`](create_readme_images.py) then creates the thumbnails of this page from them
(in `results/images/`); these are also stored in the release rather than in the repository.
`make -C demos postfit` runs `run_postfit_all.sh` and checks the results against
[`results_reference.txt`](results_reference.txt);
the nightly CI runs `POSTFIT_QUICK=1 make -C demos postfit`, which processes only nefertiti and bunny.

### Simulated scans

| Ground truth | PoissonRecon | Postfit |
| --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.truth.full.jpg" width="250" alt="washington truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.truth.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.full.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.full.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| | 56.4 dB; SSIM 0.627 [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.errors.full.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.errors.png) | **56.9 dB**; **SSIM 0.689** [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.errors.full.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.errors.png) |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.truth.jpg" width="250" alt="fangyilid truth">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.truth.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.jpg" width="250" alt="fangyilid poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.jpg" width="250" alt="fangyilid postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) |
| | 47.5 dB; SSIM 0.387 [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.poisson.errors.png) | **52.8 dB**; **SSIM 0.424** [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.errors.jpg" width="40" alt="errors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.errors.png) |

### Real scans

| PoissonRecon | Postfit |
| --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.poisson.jpg" width="380" alt="eagle poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.jpg" width="380" alt="eagle postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.png) |
| eagle (797k points) | `-vspring 2.59` |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.poisson.jpg" width="380" alt="torso poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.jpg" width="380" alt="torso postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.png) |
| torso (3.5M points) | `-vspring 29.4` |

The trimmed PoissonRecon surface of the eagle has boundaries, which let us see through to its backfacing side,
shown in green.

The torso with its default and stronger vertex springs:

| `-vspring 29.4` (default) | `-vspring 50` | `-vspring 100` |
| --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.jpg" width="250" alt="torso postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit_v50.jpg" width="250" alt="torso postfit v50">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit_v50.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit_v100.jpg" width="250" alt="torso postfit v100">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit_v100.png) |

### Simplified meshes

Here are the results of the [optional simplification](#optional-simplification) for all the models, using the same
setting, `-norfac 6 -maxqemdist 6e-5`:

| Postfit | Simplified | &emsp; | Postfit | Simplified |
| --- | --- | --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.detail.jpg" width="190" alt="nefertiti postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.simplified.detail.jpg" width="190" alt="nefertiti simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/nefertiti.simplified.png) | | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.detail.jpg" width="190" alt="washington postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.simplified.detail.jpg" width="190" alt="washington simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.simplified.png) |
| nefertiti: 453,336 faces | 23,450 faces | | washington: 530,230 faces | 71,186 faces |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.detail.jpg" width="190" alt="fangyilid postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.simplified.detail.jpg" width="190" alt="fangyilid simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/fangyilid.simplified.png) | | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.detail.jpg" width="190" alt="bunny postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.simplified.detail.jpg" width="190" alt="bunny simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.simplified.png) |
| fangyilid: 524,318 faces | 90,518 faces | | bunny: 691,212 faces | 54,520 faces |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.detail.jpg" width="190" alt="eagle postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.simplified.detail.jpg" width="190" alt="eagle simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/eagle.simplified.png) | | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.detail.jpg" width="190" alt="torso postfit detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.postfit.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.simplified.detail.jpg" width="190" alt="torso simplified detail">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/torso.simplified.png) |
| eagle: 1,985,518 faces | 419,896 faces | | torso: 1,089,150 faces | 208,710 faces |

| Model | Postfit faces | Simplified faces | PoissonRecon accuracy | Postfit accuracy | Simplified accuracy |
| --- | ---: | ---: | --- | --- | --- |
| nefertiti | 453,336 | 23,450 (5.2%) | 66.2 dB; SSIM 0.737 | 65.4 dB; SSIM 0.890 | 65.4 dB; SSIM 0.888 |
| washington | 530,230 | 71,186 (13%) | 56.4 dB; SSIM 0.627 | 56.9 dB; SSIM 0.689 | 56.9 dB; SSIM 0.686 |
| fangyilid | 524,318 | 90,518 (17%) | 47.5 dB; SSIM 0.387 | 52.8 dB; SSIM 0.424 | 52.8 dB; SSIM 0.422 |
| bunny | 691,212 | 54,520 (7.9%) | | | |
| eagle | 1,985,518 | 419,896 (21%) | | | |
| torso | 1,089,150 | 208,710 (19%) | | | |

### Automatic parameter estimation

`Meshfit -fi points.ply -mf mesh.ply -estimatevspring` prints the spring weight as `-vspring v` on stdout and exits,
so the refit is a second run of Meshfit with that option.
It must follow `-fi` and `-mf` and precede any other operation, and it requires point normals and a triangle mesh.
The weight is
<var>v</var> = 0.297 (σ<sub>v</sub>/<var>s</var>)<sup>2</sup> (κ<sub>c</sub><var>s</var>)<sup>−1.78</sup>,
where <var>s</var> is the median distance from a point to its nearest neighbor.
Both other statistics are measured against a coarse copy of the mesh, simplified (as by
`MeshToPm -fit 0 -norfac 8`) to about 7 points per vertex, whose shape is little affected by the noise:
- κ<sub>c</sub>, its curvature: the median over its vertices of the mean change of the vertex normal per edge
  length;
- σ<sub>v</sub>, the noise at the scale of a vertex of the mesh: at 50k random points, the signed distance to the
  coarse mesh averaged over the max(1, round(n<sub>p</sub>)) nearest points on the same side (n<sub>p</sub> is the
  number of points per vertex of the mesh), minus its average over the 256 nearest, which removes the coarse mesh's
  own deviation from the shape; the robust standard deviation (1.4826 times the median absolute value) ignores the
  heavy tail of bad regions such as misregistered seams.

Averaging over a vertex's points measures the noise that the vertex sees, including noise that is correlated among
neighboring points.
The constant was fitted to the visually best refits (by SSIM over six views) of simulated scans with estimated
normals.

Among its diagnostics (on stderr), Meshfit reports these statistics:
```bash
Meshfit -fi nefertiti.points.ply -mf nefertiti.half.ply -estimatevspring
# Estimate of -vspring:
#  points: 100006
#  mesh vertices: 226670
#  points per vertex n_p: 0.4412
#  point spacing s (median nearest-neighbor distance): 1.104
#  coarse mesh faces: 28572
#  relative coarse-mesh curvature kappa_c*s: 0.01728
#  relative vertex-scale noise sigma_v/s: 0.3873
-vspring 61.13
```

| Model | Points | Vertices | n<sub>p</sub> | σ<sub>v</sub>/s | κ<sub>c</sub>s | `-vspring` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| nefertiti | 100k | 227k | 0.44 | 0.387 | 0.017 | 61.1 |
| washington | 100k | 265k | 0.38 | 0.417 | 0.041 | 15.2 |
| fangyilid | 100k | 262k | 0.38 | 0.428 | 0.045 | 13.4 |
| bunny | 362k | 346k | 1.05 | 0.372 | 0.024 | 31.9 |
| eagle | 797k | 994k | 0.80 | 0.276 | 0.070 | 2.59 |
| torso | 3.49M | 544k | 6.41 | 0.594 | 0.042 | 29.4 |

### Run times

Wall-clock times in seconds of the five steps of the [Overview](#overview), on an AMD Ryzen 9 5900X
(12 cores, 24 threads) under Ubuntu 26.04 in WSL, with this library built in release mode by clang 21.1
(`CONFIG=unix`) and the Windows executable of PoissonRecon 18.76 (followed by SurfaceTrimmer for the eagle);
Faces counts the PoissonRecon mesh, which postfit simplifies to half
(the script [`time_postfit.py`](time_postfit.py) measures them):

| Model | Points | Faces | 1. PoissonRecon | 2. MeshToPm | 3. Estimate | 4. Meshfit | 5. MeshToPm | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| nefertiti | 100k | 907k | 43 | 1.7 | 2.2 | 2.3 | 2.0 | 51 |
| washington | 100k | 1.06M | 23 | 2.1 | 2.6 | 2.6 | 2.1 | 33 |
| fangyilid | 100k | 1.05M | 49 | 2.4 | 2.7 | 3.0 | 2.1 | 59 |
| bunny | 362k | 1.38M | 8.2 | 2.7 | 3.4 | 3.2 | 2.9 | 20 |
| eagle | 797k | 3.97M | 32 | 7.8 | 9.5 | 10 | 7.5 | 67 |
| torso | 3.49M | 2.18M | 79 | 4.1 | 4.8 | 13 | 4.1 | 105 |

## Comparison with mesh smoothing

Postfit is not merely a smoothing of the PoissonRecon surface.
Taubin smoothing is a standard low-pass filter that avoids shrinkage.
Applied to the same simplified mesh (`Filtermesh washington.half.ply -taubinsmooth 100`),
it removes the fine noise but not the larger bumps:
it ignores the points, so it cannot distinguish noise from shape, whereas Postfit pulls the surface onto the points.

| PoissonRecon | Taubin smoothing (100 iterations) | Postfit |
| --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.jpg" width="250" alt="washington poisson">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.poisson.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.taubin.jpg" width="250" alt="washington taubin">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.taubin.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.jpg" width="250" alt="washington postfit">](https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/washington.postfit.png) |
| 56.4 dB; SSIM 0.627 | 56.3 dB; SSIM 0.684 | **56.9 dB**; **SSIM 0.689** |

When Taubin smoothing is applied to the three simulated scans, with 1 to 300 iterations, it never changes the PSNR of
the distance by more than 0.1 dB.
It does improve the appearance: its best SSIM is 0.886, 0.684, and 0.418 on `nefertiti`, `washington`, and `fangyilid`,
which is close to but below that of Postfit (0.890, 0.689, and 0.424).
It improves the PSNR of the normals on `nefertiti` (by 0.5 dB, to 22.4 dB, slightly above that of Postfit), but not on
the other two models.

## Limitations

- The spring weight of `Meshfit -estimatevspring` was fitted to the visually best refits of simulated
  scans of three models.
  For scans so noisy that the noise masks the fine detail, the estimated weight can be up to 3 times too
  low, especially for models with large smooth regions; a larger `-vspring` then gives a smoother,
  better-looking result.
  For the torso, whose noise is correlated over neighboring points, the estimated weight is about 2 times
  too low (see the torso with `-vspring 50` above).
- Misregistered scans can leave thin creases along their seams (e.g., on the neck of the bunny).
- Regions that the scans barely see, such as the recesses of the eyes and ears of Nefertiti, have few
  points, so the refit does not improve them.
- Evaluating the reconstruction quality of a real scan can be difficult, even subjectively, for some models.
  The eagle is an abstract, stylized carving, so without seeing the statue it is difficult to judge which of its
  fine wrinkles are noise and which are detail; for a realistic face, in contrast, we expect a surface that is
  smooth except at particular features.

## Using postfit on your own data

- The points must have normals, consistently oriented (e.g., outward), as PoissonRecon requires anyway.
- `postfit_tools.py`, which `run_postfit.sh` uses for the evaluation, reads only binary PLY files, whereas
  Meshfit also reads ASCII PLY files; `Filtermesh file.ply -toply >binary.ply` converts an ASCII PLY file (points
  or mesh) to binary.
- The mesh must consist of triangles; it may have boundaries, as a trimmed PoissonRecon mesh does (e.g., the
  eagle).
- To adjust the smoothness of the result, scale the `-vspring` weight printed by `Meshfit -estimatevspring` by
  factors of about 2:
  - remaining noise or bumps, or thin creases along the seams between scans, call for a larger `-vspring`;
  - lost detail, or thin parts that become thinner, call for a smaller `-vspring`.
- Folds where the surface misses parts of the data call for a smaller `-outlierlayer` factor (e.g., 3), which
  rejects more of the points that lie off the local layer.

## Requirements

- The executables of this library, [built](../../make/README.md) on Linux, macOS, or Windows.
- `bash` (on Windows, e.g., Git Bash: `winget install Git.Git`, or Cygwin).
- `python3`, with NumPy, SciPy, and Pillow (`pip install numpy scipy pillow`).
  On Windows, the python.org installer provides only the command `python`, whereas a virtual environment
  created with [uv](https://docs.astral.sh/uv/) also provides `python3`
  (`winget install astral-sh.uv`, then `uv venv` and `uv pip install numpy scipy pillow`).
- For the renderings by `G3dOGL`, OpenGL (a GPU driver or Mesa's software renderer) and a window system,
  which on a Linux machine without a display can be the virtual X server `Xvfb`
  (e.g., `xvfb-run -a run_postfit.sh ...`).
- To run postfit on your own points, [PoissonRecon](https://www.cs.jhu.edu/~misha/Code/PoissonRecon/);
  the demo downloads precomputed PoissonRecon meshes.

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
- G. Taubin. [A signal processing approach to fair surface design](https://doi.org/10.1145/218380.218473).
  ACM SIGGRAPH 1995.
- M. Garland, P. S. Heckbert.
  [Surface simplification using quadric error metrics](https://doi.org/10.1145/258734.258849). ACM SIGGRAPH 1997.
- H. Hoppe. [New quadric metric for simplifying meshes with appearance attributes](https://hhoppe.com/proj/newqem/).
  IEEE Visualization 1999.
- Z. Wang, A. C. Bovik, H. R. Sheikh, E. P. Simoncelli.
  [Image quality assessment: from error visibility to structural similarity](https://doi.org/10.1109/TIP.2003.819861).
  IEEE Transactions on Image Processing 13(4), 2004.
- W. Dai, T. Tong, M. G. Genton.
  [Optimal estimation of derivatives in nonparametric regression](https://jmlr.org/papers/v17/15-640.html).
  Journal of Machine Learning Research 17, 2016.
- D. C. Liu, J. Nocedal.
  [On the limited memory BFGS method for large scale optimization](https://doi.org/10.1007/BF01589116).
  Mathematical Programming 45, 1989.
