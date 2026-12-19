#!/bin/bash

read -r -d '' usage << 'END_USAGE_EXAMPLES' || true
Usage: simulate_all.sh [data_dir [out_dir]]

Download the ground truths of the simulated scans (unless already present) into data_dir (default: data/ next to
this script), and regenerate the simulated point sets of the release from them, writing model.points.ply and
model.scans.npy into out_dir (default: results/ next to this script).  The points equal those of the release
(only the comments in the header differ).  Each model takes about 4 minutes and 4 GB of memory.

Examples:
simulate_all.sh
END_USAGE_EXAMPLES

if [[ $1 == --help ]]; then echo "$usage"; exit 0; fi

set -e -o pipefail

dir=$(dirname "$0")
data=${1:-$dir/data} out=${2:-$dir/results}
url=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data
python=$(command -v python3 || command -v python)  # Windows installations of Python provide only "python".
mkdir -p "$data" "$out"

for f in {nefertiti,washington,fangyilid}.truth.ply; do
  [[ -f $data/$f ]] || curl -sSLf -o "$data/$f" "$url/$f"
done

# 100k points, sensor noise 0.1 h, misregistration 0.15 h, seed 1, and 16 views (the defaults).
"$python" "$dir/simulate_scans.py" "$data/nefertiti.truth.ply" "$out/nefertiti.points.ply"
"$python" "$dir/simulate_scans.py" "$data/washington.truth.ply" "$out/washington.points.ply"
"$python" "$dir/simulate_scans.py" "$data/fangyilid.truth.ply" "$out/fangyilid.points.ply"
