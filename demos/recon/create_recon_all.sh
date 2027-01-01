#!/bin/bash

: << 'END_USAGE_EXAMPLES'
Reconstruct the surfaces of all the point sets in this directory, using create_recon.sh, which writes the results
into results/.  "make -C demos recon" (run by the nightly CI) runs it and checks the results against
results_reference.txt.  Each command below may also be run by itself in this directory.

./create_recon_all.sh
END_USAGE_EXAMPLES

log=$(dirname "${BASH_SOURCE[0]}")/results/create_recon_all.log

if [[ ${TIMED_MODE-} != "$(basename "${BASH_SOURCE[0]}")" ]]; then
  # Rerun the script under `time` to report the total execution time at the end, and copy its output to a log file.
  # (Compare only the base name, because _initdemos.sh may itself rerun the script using a different path.)
  export TIMED_MODE=$(basename "${BASH_SOURCE[0]}")
  mkdir -p "$(dirname "$log")"
  echo "Writing to $log"
  { time bash "${BASH_SOURCE[0]}" "$@"; } 2>&1 | tee "$log"
  exit ${PIPESTATUS[0]}
fi

# The parameters and comments come from the "dorecon" invocations in the author's notes (Recon.Notes.txt) on the
# reconstructions of 1993-1994, whose arguments were: name npoints samplingd grid fillholes crep angle
# [subdivfit_crep], where a grid of 0 used the default of Recon.  Parameters equal to the defaults of
# create_recon.sh are omitted.

cd "$(dirname "${BASH_SOURCE[0]}")"
source ../_initdemos.sh

# Inner sheet spacing: .040.
RECON_ROOT=mechpart RECON_SAMPLINGD=.035 RECON_GRID=60 RECON_ANGLE=50 ./create_recon.sh

# Tube diameter is .07.
RECON_ROOT=cactus RECON_SAMPLINGD=.04 RECON_GRID=30 RECON_FILLHOLES=0 RECON_ANGLE=55 ./create_recon.sh

# Tube diameter is .06; inter-tube spacing is .026.  Removed RECON_ANGLE=180.
RECON_ROOT=knot108s RECON_SAMPLINGD=.025 RECON_GRID=50 RECON_CREP=1e-4 ./create_recon.sh

RECON_ROOT=club71 RECON_SAMPLINGD=.02 RECON_GRID=60 RECON_FILLHOLES=10 ./create_recon.sh

# The sampling density was 1.0, then 4.0 to reduce the grid size.
RECON_ROOT=moeller RECON_SAMPLINGD=4.0 ./create_recon.sh

# Largest spacing between contours is .01076.
RECON_ROOT=oilpmp RECON_SAMPLINGD=.0109 RECON_GRID=100 ./create_recon.sh
