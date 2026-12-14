#!/bin/bash

read -r -d '' usage << 'END_USAGE_EXAMPLES' || true
Usage: run_postfit_all.sh [data_dir [out_dir]]

Download the data of all the postfit models (unless already present) into data_dir (default "data"), and
reproduce all the results of README.md into out_dir (default "results").  Each model's line below gives its
close-up crop, its error scale, and any manually tuned spring weights.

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

# Simulated scans of known surfaces, with spring weights from estimate_postfit_params.py (except fangyilid).
"$dir/run_postfit.sh" nefertiti "$data" "$out" .39,.38,.735,.75 .002
"$dir/run_postfit.sh" washington "$data" "$out" .33,0,.67,.4 .002
"$dir/run_postfit.sh" fangyilid "$data" "$out" .19,.40,.53,.80 .002 '-vspring 11 -nspring 0'

# Real scans, with spring weights chosen visually (see README.md).
"$dir/run_postfit.sh" bunny "$data" "$out" .09,.15,.43,.55 .002 '-vspring 20 -nspring 0'
"$dir/run_postfit.sh" eagle "$data" "$out" .28,.05,.544,.46 .002 '-vspring 3 -nspring 3'
"$dir/run_postfit.sh" torso "$data" "$out" .308,.15,.55,.47 .002 '-vspring 100 -nspring 3'
