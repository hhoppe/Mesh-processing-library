#!/bin/bash

cd "$(dirname "${BASH_SOURCE[0]}")"
source ./_initdemos.sh

echo
echo 'The windows show the original mesh (691k faces), its simplification (12k faces), the charts of its texture'
echo 'atlas, the mesh edges in the texture domain, the simplified mesh with its normal map, and this normal map.'
echo 'To take interactive control, drag in the first window using any of the mouse buttons.'
echo

r=bunny_postfit

# The normal map is shown on a square, which keeps its own viewpoint.  So, as in view_spherical_param_bunny.sh, the
# window before it writes a single frame ('!'), which the last one awaits, and then turns off its output ('O').
g3d_cmp -win2 '-key De' -win4 '-key DU' -win5 '-key Dt!O' \
        -win6 "-texturemap results/$r.normals.png -texturenormal 0 -texturelit 0 -key Dt -st data/imagesquare.s3d" \
        -win1 "-st atlas/views/$r.s3d" -wino "-st atlas/views/$r.s3d" \
        results/bunny.postfit.ply results/$r.{simplified,charts,atlas,atlas}.ply data/imagesquare.pm $G3D_ARGS
