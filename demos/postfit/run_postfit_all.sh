#!/bin/bash

read -r -d '' usage << 'END_USAGE_EXAMPLES' || true
Usage: run_postfit_all.sh [data_dir [out_dir]]

Download the data of all the postfit models (unless already present) into data_dir (default "data"), and
reproduce all the results of README.md into out_dir (default "results").  Each model's line below gives its
close-up crop and its error scale; all spring weights come from estimate_postfit_params.py.

Examples:
run_postfit_all.sh
END_USAGE_EXAMPLES

if [[ $1 == --help ]]; then echo "$usage"; exit 0; fi

set -e -o pipefail

data=${1:-data} out=${2:-results}
dir=$(dirname "$0")
url=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data
mkdir -p "$data"

for f in {nefertiti,washington,fangyilid}{.points.ply,.poisson.ply,.truth.ply,.s3d} \
  {bunny,eagle,torso}{.points.ply,.poisson.ply,.s3d}; do
  [[ -f $data/$f ]] || curl -sSLf -o "$data/$f" "$url/$f"
done

# Simulated scans of known surfaces.
"$dir/run_postfit.sh" nefertiti "$data" "$out" .39,.38,.735,.75 .002
"$dir/run_postfit.sh" washington "$data" "$out" .34,.02,.66,.42 .002
"$dir/run_postfit.sh" fangyilid "$data" "$out" .19,.40,.53,.80 .002

# For comparison, Taubin smoothing of the simplified PoissonRecon mesh of washington (see README.md).
python=$(command -v python3 || command -v python)  # Windows installations of Python provide only "python".
Filtermesh "$out/washington.half.ply" -taubinsmooth 100 -toply >"$out/washington.taubin.ply" \
  2>"$out/washington.taubin.log"
G3D_IMAGE="$out/washington.taubin.png" G3dOGL "$out/washington.taubin.ply" -st "$data/washington.s3d" -key DmDb \
  -geom 2000x2000 >&/dev/null
"$python" "$dir/postfit_tools.py" crop "$out/washington.taubin.png" .34,.02,.66,.42 "$out/washington.taubin.jpg"
echo "washington taubin: $(MeshDistance -mfile "$data/washington.truth.ply" -mfile "$out/washington.taubin.ply" \
  -maxerror 1 -distance 2>&1 | sed -n 's/^# PSNR=\([0-9.]*\) *nPSNR=\([0-9.]*\).*/PSNR=\1 nPSNR=\2/p')" \
  "SSIM=$("$python" "$dir/postfit_tools.py" ssim "$out/washington.truth.png" "$out/washington.taubin.png" \
  .34,.02,.66,.42)"

# Real scans (without ground truth).
"$dir/run_postfit.sh" bunny "$data" "$out" .09,.15,.43,.55 .002
"$dir/run_postfit.sh" eagle "$data" "$out" .28,.05,.544,.46 .002
"$dir/run_postfit.sh" torso "$data" "$out" .308,.15,.55,.47 .002
