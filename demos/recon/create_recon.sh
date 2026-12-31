#!/bin/bash

: << 'END_USAGE_EXAMPLES'
Reconstruct a surface from a set of points in three phases: Recon (with Filtermesh removing small components and
filling holes), Meshfit, and Subdivfit.  The parameters are environment variables, listed below; the results are
written into $RECON_RESULTS/$RECON_ROOT.*, as *.m meshes or (with RECON_MESH_EXT=ply) as *.ply files.  Relative
paths are relative to the current directory; under Cygwin, an absolute path must have the Windows form (e.g.,
c:/data/points.pts) for the native programs.  See create_recon_all.sh for the parameters of each point set in this
directory, and ../create_reconstruction_*.sh for other uses.  The script create_recon.bat does the same in the
Windows command prompt.

RECON_ROOT=mechpart RECON_SAMPLINGD=.035 RECON_GRID=60 RECON_FILLHOLES=0 RECON_ANGLE=50 ./create_recon.sh

G3dOGL -st mechpart.s3d results/mechpart.sub2limit.m

RECON_ROOT=cactus RECON_SAMPLINGD=.04 RECON_GRID=30 RECON_FILLHOLES=0 RECON_ANGLE=55 RECON_MESH_EXT=ply \
  ./create_recon.sh

g3d_cmp -win1 "-key o---J" -winl "-key DmDe" \
        mechpart.pts results/mechpart.{recon,opt,sub0,sub2limit}.m -st mechpart.s3d -key DmDe

RECON_ROOT=mechpart RECON_SAMPLINGD=.035 RECON_GRID=60 RECON_FILLHOLES=0 RECON_ANGLE=50 RECON_RECORD=1 \
  ./create_recon.sh
RECON_PTS=recon/mechpart.pts RECON_OUT=recon/results/mechpart RECON_S3D=recon/mechpart.s3d \
  ../view_reconstruction_animated.sh
END_USAGE_EXAMPLES

source "$(dirname "${BASH_SOURCE[0]}")/../_initdemos.sh"  # Set PATH to use the programs of this repository.

# Variables and their default values.
: ${RECON_ROOT:=''}              # Required: the name of the point set, and of its results $RECON_ROOT.*.
: ${RECON_PTS:=$RECON_ROOT.pts}  # The points: an A3d stream (text or binary, e.g., *.pts) or a PLY file.
: ${RECON_RESULTS:=results}      # The directory of the results.
: ${RECON_MESH_EXT:=m}           # The format of the result meshes: m or ply.
: ${RECON_SAMPLINGD:=''}         # Required: the Recon sampling density (-samplingd).
: ${RECON_GRID:=''}              # The Recon contouring grid size (-gridsize); by default, chosen by Recon.
: ${RECON_RECON_PARAMS:=''}      # Additional Recon arguments (e.g., '-maxk 30').
: ${RECON_RMCOMP:=100}           # Remove the mesh components with fewer faces than this.
: ${RECON_FILLHOLES:=40}         # Fill the holes with at most this number of edges (0 fills none).
: ${RECON_CREP:=1e-5}            # The representation constant of Meshfit, and by default of Subdivfit.
: ${RECON_SUBDIVFIT_CREP:=$RECON_CREP}  # The representation constant of Subdivfit; its -csharp is a fifth of it.
: ${RECON_ANGLE:=40.0}           # Mark sharp the edges whose dihedral angle exceeds this, for Subdivfit.
: ${RECON_MESHFIT_PARAMS:=''}    # Additional Meshfit arguments.
: ${RECON_SUBDIVFIT_PARAMS:=''}  # Additional Subdivfit arguments (e.g., '-csharp 8e-6' to override the fifth).
: ${RECON_RECORD:=0}             # Also write the Recon *.a3d stages and the fitting *.record streams, for animation
                                 # (by ../view_reconstruction_animated.sh, which expects RECON_MESH_EXT=m).

known_variables=(RECON_ROOT RECON_PTS RECON_RESULTS RECON_MESH_EXT RECON_SAMPLINGD RECON_GRID RECON_RECON_PARAMS
  RECON_RMCOMP RECON_FILLHOLES RECON_CREP RECON_SUBDIVFIT_CREP RECON_ANGLE RECON_MESHFIT_PARAMS RECON_SUBDIVFIT_PARAMS
  RECON_RECORD)

if [[ $# -gt 0 ]]; then echo "Error: Expects no arguments." >&2; exit 1; fi

# Catch a misspelled variable, which would otherwise be silently ignored.
for v in $(compgen -v RECON_); do
  if [[ " ${known_variables[*]} " != *" $v "* ]]; then echo "Error: Unknown variable $v." >&2; exit 1; fi
done
if [[ -z $RECON_ROOT ]]; then echo "Error: RECON_ROOT not set." >&2; exit 1; fi
if [[ -z $RECON_SAMPLINGD ]]; then echo "Error: RECON_SAMPLINGD not set." >&2; exit 1; fi
if [[ $RECON_MESH_EXT != m && $RECON_MESH_EXT != ply ]]; then
  echo "Error: RECON_MESH_EXT must be m or ply." >&2; exit 1
fi

if [[ ! -f $RECON_PTS ]]; then echo "Error: $RECON_PTS not found." >&2; exit 1; fi
pts=$RECON_PTS
out=$RECON_RESULTS/$RECON_ROOT
mkdir -p "$RECON_RESULTS"
ext=$RECON_MESH_EXT
toply=()
if [[ $ext == ply ]]; then toply=(-toply); fi

recon_args=(-samplingd "$RECON_SAMPLINGD")
if [[ -n $RECON_GRID ]]; then recon_args+=(-gridsize "$RECON_GRID"); fi
meshfit_args=(-crep "$RECON_CREP")
subdivfit_args=(-crep "$RECON_SUBDIVFIT_CREP" -csharp "$(awk "BEGIN {print $RECON_SUBDIVFIT_CREP / 5}")")
if ((RECON_RECORD)); then
  recon_args+=(-rootname "$out" -what ugpoclm)
  meshfit_args+=(-record "$out.opt.record")
  subdivfit_args+=(-record "$out.sub0.record")
fi

echo
echo "== $RECON_ROOT: Phase 1 - Recon"
echo
Recon "$pts" "${recon_args[@]}" $RECON_RECON_PARAMS "${toply[@]}" >"$out.$ext"

echo
echo "== $RECON_ROOT: Filling small reconstruction holes" \
  "(Filtermesh -rmcomp $RECON_RMCOMP -fillholes $RECON_FILLHOLES)"
echo
Filtermesh "$out.$ext" -genus -rmcomp "$RECON_RMCOMP" -fillholes "$RECON_FILLHOLES" -fairtriangulate -fixvertices \
  -genus "${toply[@]}" >"$out.recon.$ext"

echo
echo "== $RECON_ROOT: Phase 2 - Meshfit"
echo
Meshfit -mfile "$out.recon.$ext" -file "$pts" "${meshfit_args[@]}" $RECON_MESHFIT_PARAMS -reconstruct "${toply[@]}" \
  >"$out.opt.$ext"

echo
echo "== $RECON_ROOT: Phase 3 - Subdivfit"
echo
Filtermesh "$out.opt.$ext" -angle "$RECON_ANGLE" -mark -genus |
  Subdivfit -mfile - -file "$pts" "${subdivfit_args[@]}" $RECON_SUBDIVFIT_PARAMS -reconstruct "${toply[@]}" \
    >"$out.sub0.$ext"

echo
echo "== $RECON_ROOT: Computing the final subdivided surface (Subdivfit -nsub 2 -outn)"
echo
if [[ $ext == ply ]]; then
  # A PLY mesh is drawn using the normals of its vertices, so give it normals that are discontinuous across the sharp
  # edges (as corner normals, which become distinct PLY vertices).
  Subdivfit -mfile "$out.sub0.$ext" -nsub 2 -outn | Filterply -assign_normals >"$out.sub2limit.$ext"
else
  Subdivfit -mfile "$out.sub0.$ext" -nsub 2 -outn >"$out.sub2limit.$ext"
fi

echo
echo "== $RECON_ROOT: done in $SECONDS s"
echo

# Suggest a command to compare the points with the successive meshes, using the state file next to the points if any
# (e.g., x.s3d for x.pts or x.points.ply).
s3d=${pts%.*}
s3d=${s3d%.points}.s3d
st_args=''
if [[ -f $s3d ]]; then st_args=" -st $s3d"; fi
meshes="$out.recon.$ext $out.opt.$ext $out.sub0.$ext $out.sub2limit.$ext"
echo
echo "== To view the results:"
echo
echo "g3d_cmp -win1 '-key o--J' -winl '-key DmDe' $pts $meshes$st_args -key DmDeDb"
