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
2. [`MeshToPm`](../../progs/README.md#prog_MeshToPm) simplifies it, to an rms distance of 5e-5 of its diagonal.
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
[postfit](../postfit/README.md) demo; it is not the well-known mesh of 69k faces.)  To view the result with its
normal map:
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
