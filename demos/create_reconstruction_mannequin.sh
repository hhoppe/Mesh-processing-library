#!/bin/bash

cd "$(dirname "${BASH_SOURCE[0]}")"
source ./_initdemos.sh

# Reconstruct the surface in three phases (Recon, Meshfit, and Subdivfit), reading the points from a PLY file and
# writing the meshes as PLY files (whereas create_reconstruction_animated.sh uses *.pts points and *.m meshes).
RECON_ROOT=mannequin RECON_PTS=data/mannequin.points.ply RECON_RESULTS=results RECON_MESH_EXT=ply RECON_SAMPLINGD=5.5 \
  RECON_SUBDIVFIT_PARAMS='-csharp 8e-6' recon/create_recon.sh

echo
echo 'Use view_reconstruction_mannequin.sh to view the results.'
echo
