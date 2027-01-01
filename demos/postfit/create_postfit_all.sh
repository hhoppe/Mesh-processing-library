#!/bin/bash

read -r -d '' usage << 'END_USAGE_EXAMPLES' || true
Usage: create_postfit_all.sh [data_dir [out_dir]]

Download the data of all the postfit models (unless already present) into data_dir (default: data/ next to this
script), and reproduce all the results of README.md into out_dir (default: results/ next to this script).  Each
model's line below gives its close-up crop and its error scale; all spring weights come from
"Meshfit -estimatevspring".  With POSTFIT_QUICK set (as by "make -C demos postfit" in the nightly CI), only nefertiti
and bunny are processed.

Examples:
create_postfit_all.sh
POSTFIT_QUICK=1 create_postfit_all.sh
END_USAGE_EXAMPLES

if [[ $1 == --help ]]; then echo "$usage"; exit 0; fi

log=${2:-$(dirname "${BASH_SOURCE[0]}")/results}/create_postfit_all.log

if [[ ${TIMED_MODE-} != "$(basename "${BASH_SOURCE[0]}")" ]]; then
  # Rerun the script under `time` to report the total execution time at the end, and copy its output to a log file.
  # (Compare only the base name, because _initdemos.sh may itself rerun the script using a different path.)
  export TIMED_MODE=$(basename "${BASH_SOURCE[0]}")
  mkdir -p "$(dirname "$log")"
  echo "Writing to $log"
  { time bash "${BASH_SOURCE[0]}" "$@"; } 2>&1 | tee "$log"
  exit ${PIPESTATUS[0]}
fi

source "$(dirname "${BASH_SOURCE[0]}")/../_initdemos.sh"  # Set PATH to use the programs of this repository.

set -e -o pipefail

dir=$(dirname "$0")
data=${1:-$dir/data} out=${2:-$dir/results}
url=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data
mkdir -p "$data"

# A simulated scan of a known surface and a real scan, which the nightly CI checks against results_reference.txt.
for f in nefertiti{.points.ply,.poisson.ply,.truth.ply,.s3d} bunny{.points.ply,.poisson.ply,.s3d}; do
  [[ -f $data/$f ]] || curl -sSLf -o "$data/$f" "$url/$f"
done
"$dir/create_postfit.sh" nefertiti "$data" "$out" .39,.38,.735,.75 .002
"$dir/create_postfit.sh" bunny "$data" "$out" .09,.15,.43,.55 .002
if [[ -n $POSTFIT_QUICK ]]; then exit 0; fi

for f in {washington,fangyilid}{.points.ply,.poisson.ply,.truth.ply,.s3d} \
  {eagle,torso}{.points.ply,.poisson.ply,.s3d}; do
  [[ -f $data/$f ]] || curl -sSLf -o "$data/$f" "$url/$f"
done

# More simulated scans of known surfaces.
"$dir/create_postfit.sh" washington "$data" "$out" .34,.02,.66,.42 .002
"$dir/create_postfit.sh" fangyilid "$data" "$out" .19,.40,.53,.80 .002

# For comparison, Taubin smoothing of the simplified PoissonRecon mesh of washington (see README.md).
python=$(command -v python3 || command -v python)  # Windows installations of Python provide only "python".
Filtermesh "$out/washington.half.ply" -taubinsmooth 100 -toply >"$out/washington.taubin.ply" \
  2>"$out/washington.taubin.log"
G3D_IMAGE="$out/washington.taubin.png" G3dOGL "$out/washington.taubin.ply" -st "$data/washington.s3d" -key Db \
  -geom 2000x2000 >&/dev/null
"$python" "$dir/postfit_tools.py" crop "$out/washington.taubin.png" .34,.02,.66,.42 "$out/washington.taubin.jpg"
echo "washington taubin: $(MeshDistance -mfile "$data/washington.truth.ply" -mfile "$out/washington.taubin.ply" \
  -maxerror 1 -distance 2>&1 | sed -n 's/^# PSNR=\([0-9.]*\) *nPSNR=\([0-9.]*\).*/PSNR=\1 nPSNR=\2/p')" \
  "SSIM=$("$python" "$dir/postfit_tools.py" ssim "$out/washington.truth.png" "$out/washington.taubin.png" \
  .34,.02,.66,.42)"

# More real scans (without ground truth).
"$dir/create_postfit.sh" eagle "$data" "$out" .28,.05,.544,.46 .002
"$dir/create_postfit.sh" torso "$data" "$out" .308,.15,.55,.47 .002
