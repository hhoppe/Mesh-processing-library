# Atlas: simplified models with texture atlases

These scripts convert a detailed scanned model, with up to tens of millions of faces, into
- a much simpler mesh,
- a texture atlas of it (a partition into charts, uv-parameterized and packed into a domain square), and
- textures containing the surface normals and colors of the original model,

so that the simple mesh looks nearly like the original one.  They demonstrate the programs
[`MeshChartify`, `AtlasParam`, and `AtlasSample`](../../progs/README.md#prog_MeshChartify).

## Steps

[`create_atlas.sh`](create_atlas.sh) processes one model:
1. `Filterply` and `Filtermesh` repair the original mesh, fill its small holes, and keep its largest component.
   For a model with much topological noise, `MinCycles` closes its tiny handles and tunnels.
2. [`MeshToPm`](../../progs/README.md#prog_MeshToPm) simplifies it, to a given number of faces.  It ignores the
   vertex normals (`-norfac 0`), because the normal map replaces them.
   The original texture coordinates are not kept, because the many charts of a typical scan would hinder this.
3. `MeshChartify` partitions the simplified mesh into about 50 charts.  Each chart must be a topological disk, so a
   mesh with many handles may need more.
4. `MeshToPm -strict_sharp 2` creates a progressive mesh that preserves the charts, and `AtlasParam` uses it to
   parameterize them.
5. `AtlasSample` samples the normals (from the repaired original mesh, or its normal map if it has one) and the
   colors into the atlas.  It finds the corresponding point of the original mesh by shooting a ray along the
   surface normal.

## Running the scripts

[`create_atlas_all.sh`](create_atlas_all.sh) runs these steps on 11 models.  It also gives the provenance and
license of each model, which are recorded in the headers of the resulting meshes.

To process a single model, e.g. the Stanford bunny (in about 20 seconds):
```bash
demos/atlas/create_atlas_all.sh bunny_postfit
```
This reads the original mesh, of 691k faces, directly from the web.  (It was refitted to the scanned points by the
[postfit](../postfit/README.md) demo.)  To view the result with its normal map:
```bash
G3dOGL demos/atlas/results/bunny_postfit.atlas.ply -st demos/atlas/views/bunny_postfit.s3d -key Dt \
  -texturemap demos/atlas/results/bunny_postfit.normals.png -texturenormal 1
```

The other original models are larger, so they are downloaded (into `demos/atlas/original/`) only if requested:
```bash
demos/atlas/create_atlas_all.sh --download nefertiti
G3dOGL demos/atlas/results/nefertiti.atlas.ply -st demos/atlas/views/nefertiti.s3d -key Dt \
  -texturemap demos/atlas/results/nefertiti.colors.png
```
Three of the models (`hydria`, `loewenfeld`, and `transmission`) are on Sketchfab, which requires a free account.
Download their OBJ versions by hand, from the URLs given in the script.

Without arguments, the script processes all the models that are present.  The largest ones take several minutes and
about 16 GB of memory.  Then, [`create_readme_images.py`](create_readme_images.py) creates images of the results.

## Results

The table shows, for each model:
- the simplified mesh, with each face colored according to its chart,
- its renderings with the normal map and with the color texture (if the original model has colors), and
- these two textures, in which the space between the charts is left white here to show the shapes of the charts.

The normals are those of the original mesh, or of its normal map for `hydria` and `loewenfeld`.
The thumbnails link to full-size renderings and to the actual textures, in which the space between the charts is
filled with nearby values.

These images, the meshes (`X.simplified.ply`, and `X.atlas.ply` with texture coordinates), and the textures
(`X.normals.png` and `X.colors.png`) are in the release
[atlas-data](https://github.com/hhoppe/Mesh-processing-library/releases/tag/atlas-data), which also credits the
sources of the models.

| Charts | Normal mapped | Color mapped | Normal texture | Color texture |
| --- | --- | --- | --- | --- |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.charts.jpg" width="142" alt="bunny_postfit charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.normal_mapped.jpg" width="142" alt="bunny_postfit normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.normal_mapped.png) |  | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.normals.jpg" width="170" alt="bunny_postfit normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/bunny_postfit.normals.png) |  |
| **bunny_postfit** | 691k → 12k faces | 50 charts | 2048×2048 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.charts.jpg" width="121" alt="hydria charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.normal_mapped.jpg" width="121" alt="hydria normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.color_mapped.jpg" width="121" alt="hydria color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.normals.jpg" width="170" alt="hydria normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.colors.jpg" width="170" alt="hydria colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/hydria.colors.png) |
| **hydria** | 60k → 10k faces | 50 charts | 2048×2048 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.charts.jpg" width="88" alt="loewenfeld charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.normal_mapped.jpg" width="88" alt="loewenfeld normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.color_mapped.jpg" width="88" alt="loewenfeld color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.normals.jpg" width="170" alt="loewenfeld normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.colors.jpg" width="170" alt="loewenfeld colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/loewenfeld.colors.png) |
| **loewenfeld** | 60k → 20k faces | 50 charts | 2048×2048 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.charts.jpg" width="144" alt="armadillo charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.normal_mapped.jpg" width="144" alt="armadillo normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.normal_mapped.png) |  | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.normals.jpg" width="170" alt="armadillo normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/armadillo.normals.png) |  |
| **armadillo** | 346k → 30k faces | 50 charts | 2048×2048 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.charts.jpg" width="69" alt="happy_vrip charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.normal_mapped.jpg" width="69" alt="happy_vrip normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.normal_mapped.png) |  | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.normals.jpg" width="170" alt="happy_vrip normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/happy_vrip.normals.png) |  |
| **happy_vrip** | 1.1M → 25k faces | 50 charts | 2048×2048 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.charts.jpg" width="88" alt="nefertiti charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.normal_mapped.jpg" width="88" alt="nefertiti normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.color_mapped.jpg" width="88" alt="nefertiti color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.normals.jpg" width="170" alt="nefertiti normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.colors.jpg" width="170" alt="nefertiti colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/nefertiti.colors.png) |
| **nefertiti** | 6.4M → 80k faces | 50 charts | 4096×4096 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.charts.jpg" width="170" alt="xyzdragon charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.normal_mapped.jpg" width="170" alt="xyzdragon normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.normal_mapped.png) |  | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.normals.jpg" width="170" alt="xyzdragon normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/xyzdragon.normals.png) |  |
| **xyzdragon** | 7.2M → 70k faces | 50 charts | 4096×4096 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.charts.jpg" width="49" alt="womanchild charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.normal_mapped.jpg" width="49" alt="womanchild normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.color_mapped.jpg" width="49" alt="womanchild color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.normals.jpg" width="170" alt="womanchild normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.colors.jpg" width="170" alt="womanchild colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/womanchild.colors.png) |
| **womanchild** | 10.0M → 60k faces | 50 charts | 4096×4096 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.charts.jpg" width="165" alt="transmission charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.normal_mapped.jpg" width="165" alt="transmission normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.normal_mapped.png) |  | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.normals.jpg" width="170" alt="transmission normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/transmission.normals.png) |  |
| **transmission** | 9.1M → 120k faces | 300 charts | 4096×4096 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.charts.jpg" width="148" alt="washington charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.normal_mapped.jpg" width="148" alt="washington normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.color_mapped.jpg" width="148" alt="washington color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.normals.jpg" width="170" alt="washington normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.colors.jpg" width="170" alt="washington colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/washington.colors.png) |
| **washington** | 26.1M → 100k faces | 50 charts | 4096×4096 | |
| [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.charts.jpg" width="170" alt="fangyibase charts">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.charts.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.normal_mapped.jpg" width="170" alt="fangyibase normal mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.normal_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.color_mapped.jpg" width="170" alt="fangyibase color mapped">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.color_mapped.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.normals.jpg" width="170" alt="fangyibase normals">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.normals.png) | [<img src="https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.colors.jpg" width="170" alt="fangyibase colors">](https://github.com/hhoppe/Mesh-processing-library/releases/download/atlas-data/fangyibase.colors.png) |
| **fangyibase** | 33.7M → 250k faces | 103 charts | 4096×4096 | |
