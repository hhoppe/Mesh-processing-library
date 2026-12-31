# Demos

The scripts in this directory demonstrate the programs of the [Mesh Processing Library](../README.md).
Each `create_*` script processes inputs from `data/` and writes outputs to `results/`,
and each `view_*` script shows results interactively.
Every demo exists both as a `bash` script (`*.sh`) and as a Windows batch file (`*.bat`).
The directory [`recon/`](recon/README.md) holds point sets and scripts for surface reconstruction.
The directory [`postfit/`](postfit/README.md) refits PoissonRecon reconstructions to their points using
mesh optimization; its data is downloaded from a release.
The demo `create_postfit_nefertiti` runs a smaller version of its running example on data included in `data/`.
The directory [`atlas/`](atlas/README.md) creates simplified models with texture atlases from detailed scans.
The demo `create_atlas_bunny` runs it on its smallest model, whose original mesh is downloaded.

See [Demos](../make/README.md#demos) for how to run them, and the
[list of publications](../README.md#publications) for the demos associated with each paper.
