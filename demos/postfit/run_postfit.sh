#!/bin/bash

read -r -d '' usage << 'END_USAGE_EXAMPLES' || true
Usage: run_postfit.sh model data_dir out_dir [crop [error_scale [spring_weights]]]

Refit the PoissonRecon surface data_dir/model.poisson.ply to the points data_dir/model.points.ply with
"Meshfit -postfit", after simplifying it to half as many faces.  Render the points and both surfaces from the view
data_dir/model.s3d (2000x2000 images, and JPEG close-ups of the crop x0,y0,x1,y1, in fractions of the image).
If the ground truth data_dir/model.truth.ply exists, also compare both surfaces with it: accuracy (MeshDistance
PSNR), SSIM of the crop of the renderings, and signed-error maps (saturated at error_scale, a fraction of the
diagonal of the truth's bounding box).  The Meshfit spring weights are those of estimate_postfit_params.py
unless given as spring_weights, e.g. "-vspring 3 -nspring 3".  All outputs are written to out_dir.

Examples:
run_postfit.sh nefertiti data results .39,.38,.735,.75 .002
run_postfit.sh torso data results .3,.15,.62,.47 .002 '-vspring 100 -nspring 3'
END_USAGE_EXAMPLES

if [[ $1 == --help || $# -lt 3 ]]; then echo "$usage"; exit 0; fi

set -e -o pipefail

model=$1 data=$2 out=$3 crop=${4:-0,0,1,1} scale=${5:-.002} spring_weights=$6
points=$data/$model.points.ply truth=$data/$model.truth.ply view=$data/$model.s3d
dir=$(dirname "$0")
tools=$dir/postfit_tools.py
python=$(command -v python3 || command -v python)  # Windows installations of Python provide only "python".
mkdir -p "$out"

render() {  # render mesh.ply image.png [G3dOGL_args]: a flat-shaded 2000x2000 image from the model's view.
  G3D_IMAGE="$2" G3dOGL "$1" -st "$view" -key DmDb -geom 2000x2000 "${@:3}" >&/dev/null
}

image() {  # image mesh.ply name [G3dOGL_args]: the rendering out/model.name.png and close-up out/model.name.jpg.
  render "$1" "$out/$model.$2.png" "${@:3}"
  "$python" "$tools" crop "$out/$model.$2.png" "$crop" "$out/$model.$2.jpg"
}

# Simplify the PoissonRecon surface to half as many faces, which yields better-shaped triangles.
nfaces=$(head -c 8000 "$data/$model.poisson.ply" | grep -a -m1 '^element face' | cut -d' ' -f3)
MeshToPm "$data/$model.poisson.ply" -trishapeafac 10 -nfaces $((nfaces / 2)) -toply >"$out/$model.half.ply" \
  2>"$out/$model.half.log"

# Refit it to the points, with the given spring weights or else those derived from the points and the mesh.
params=${spring_weights:-$("$python" "$dir/estimate_postfit_params.py" -v "$points" "$out/$model.half.ply")}
echo "$model: $params"
Meshfit -fi "$points" -mf "$out/$model.half.ply" $params -postfit -toply >"$out/$model.postfit.ply" \
  2>"$out/$model.postfit.log"

# Render the points, the ground truth (if any), and both surfaces, and compare the surfaces with the ground truth.
image "$points" points -thickpoint 1  # Single-pixel points.
if [[ -f $truth ]]; then image "$truth" truth; fi

for name in poisson postfit; do
  mesh=$out/$model.$name.ply
  [[ $name == poisson ]] && mesh=$data/$model.poisson.ply
  image "$mesh" $name
  if [[ ! -f $truth ]]; then continue; fi

  # The PSNR of the distances (and nPSNR of the normals), from the line "# PSNR=... nPSNR=...".
  psnr=$(MeshDistance -mfile "$truth" -mfile "$mesh" -maxerror 1 -distance 2>&1 |
    sed -n 's/^# PSNR=\([0-9.]*\) *nPSNR=\([0-9.]*\).*/PSNR=\1 nPSNR=\2/p')
  ssim=$("$python" "$tools" ssim "$out/$model.truth.png" "$out/$model.$name.png" "$crop")
  echo "$model $name: $psnr SSIM=$ssim"

  # The signed-error map.
  "$python" "$tools" errors "$truth" "$mesh" "$scale" "$out/$model.$name.errors.ply"
  image "$out/$model.$name.errors.ply" $name.errors -lightambient .6 -lightsource .4  # Softer shading.
done
