#!/bin/bash

read -r -d '' usage << 'END_USAGE' || true
Usage: set the environment variables below (whose defaults are shown in brackets), and run create_atlas.sh without
arguments (see create_atlas_all.sh).

Create a simplified mesh from a detailed original model (e.g., a scan), together with a texture atlas containing
the normals and colors of the original:
- repair the mesh, fill its small holes (of at most 100 edges), keep its largest component, and simplify it;
- partition it into charts, create a progressive mesh that preserves them, and parameterize them;
- sample the normals and colors of the original mesh into the atlas.

Input:
  MODEL              name of the results
  ORIGINAL           original mesh (*.ply or *.obj, possibly compressed as *.gz), in $ORIGINAL_DIR, or a URL
                     (not read if $ORIGINAL_DIR contains a file of that name)
  TEXTURE_NORMAL     tangent-space normal map of the original mesh, in $ORIGINAL_DIR [none]
  TEXTURE_COLOR      color texture of the original mesh, in $ORIGINAL_DIR [none]
  INFO, URL, LICENSE provenance, recorded in the headers of the resulting meshes [unknown]
  ORIGINAL_DIR       directory of the original models [original/ beside this script]
Parameters:
  MAX_CYCLE_FRAC     if nonempty, close the handles and tunnels shorter than this fraction of the diagonal [none]
  NUM_FACES          number of faces of the simplified mesh [determined by MAXQEMDIST]
  MAXQEMDIST         error of the simplification, as a fraction of the diagonal of the bounding box [5e-5]
  NUM_CHARTS         desired number of charts [50]
  TEXTURE_SIZE       size of the square textures [4096]
Output, in the directory OUT [results/ beside this script]:
  $MODEL.simplified.ply  simplified mesh, without texture coordinates
  $MODEL.charts.pm       its progressive mesh, which preserves the charts
  $MODEL.atlas.ply       simplified mesh with the texture coordinates of the atlas
  $MODEL.normals.png     object-space normals of the original mesh (or of TEXTURE_NORMAL)
  $MODEL.colors.png      colors of the original mesh (if TEXTURE_COLOR)
END_USAGE

if [[ $# -gt 0 ]]; then echo "$usage"; exit 0; fi

source "$(dirname "${BASH_SOURCE[0]}")/../_initdemos.sh"  # Set PATH to use the programs of this repository.

set -e -o pipefail
: "${MODEL:?}" "${ORIGINAL:?}" "${INFO:=unknown}" "${URL:=unknown}" "${LICENSE:=unknown}"
cd "$(dirname "${BASH_SOURCE[0]}")"
original_dir=${ORIGINAL_DIR:-original} out=${OUT:-results}
original=$original_dir/$ORIGINAL
if [[ $ORIGINAL == http* ]]; then
  original=$original_dir/${ORIGINAL##*/}
  if [[ ! -e $original ]]; then original=$ORIGINAL; fi
fi
mkdir -p "$out"
tmp=$(mktemp -d "$out/$MODEL.tmp.XXXXXX")
trap 'rm -rf "$tmp"' EXIT
export INFO URL LICENSE ORIGINAL_DIR=$original_dir SHOW_TIMES=-1

# Insert the provenance at the start of the comments of a PLY file.
add_provenance() {
  perl -e 'use Text::Wrap; $Text::Wrap::columns = 110; $Text::Wrap::huge = "overflow"; $Text::Wrap::unexpand = 0;
    binmode(STDIN); binmode(STDOUT);
    print scalar(<STDIN>), scalar(<STDIN>);  # "ply" and "format".
    print wrap("comment ", "comment   ", "Provenance: $ENV{INFO}"), "\n", "comment Source: $ENV{URL}\n",
      wrap("comment ", "comment   ", "License: $ENV{LICENSE}"), "\n",
      "comment The mesh was repaired and simplified, and its texture coordinates (if any) were removed, using:\n";
    while (<STDIN>) { s{\Q$ENV{ORIGINAL_DIR}\E/}{original/}g; print; last if /^end_header/; }
    local $/ = \65536; print while <STDIN>;'
}

echo "** $MODEL"

# Repair the mesh.  (The steps communicate through files rather than pipes, so that only one program at a time has
# a large mesh in memory.  Filterply is given the name of the original file so that it appears in the headers.)
Filterply "$original" -removekey uv -removekey mat -removekey groups -removekey sharp -removekey normal \
  -removekey rgb >"$tmp/original.ply"
Filtermesh - -removekey wid -genus -fillholes 100 -fairtriangulate -genus -rmcompn 1 -fixvertices -fixfaces -nice \
  -genus -inscribedc -normalized_maxcrit .02 -reduce -genus -renumber -assign_normals -toply <"$tmp/original.ply" \
  >"$tmp/repaired.ply"
rm "$tmp/original.ply"
if [[ -n $MAX_CYCLE_FRAC ]]; then
  MinCycles - -max_cycle_frac "$MAX_CYCLE_FRAC" -frac_cycle_length 1.2 -frac_offset .0003 -mark_edges_sharp 0 \
    -mark_faces_filled 0 -toply <"$tmp/repaired.ply" >"$tmp/closed.ply"
  mv "$tmp/closed.ply" "$tmp/repaired.ply"
fi

# Simplify it.  (Ignoring its normals, which the normal map replaces, makes the geometry more accurate.)
if [[ -n $NUM_FACES ]]; then limit=(-nfaces "$NUM_FACES"); else limit=(-maxqemdist "${MAXQEMDIST:-5e-5}"); fi
MeshToPm - -norfac 0 "${limit[@]}" -simplify -toply <"$tmp/repaired.ply" |
  add_provenance >"$out/$MODEL.simplified.ply"

# Create the texture atlas.  (This runs in the output directory so that the headers of the files omit its path.)
(
  cd "$out"
  tmp_name=$(basename "$tmp")
  MeshChartify "$MODEL.simplified.ply" -num_charts "${NUM_CHARTS:-50}" -toply >"$tmp_name/charts.ply"
  MeshToPm "$tmp_name/charts.ply" -strict_sharp 2 >"$MODEL.charts.pm"
  AtlasParam "$MODEL.charts.pm" -texture_size "${TEXTURE_SIZE:-4096}" -toply >"$MODEL.atlas.ply"
)

# Sample the normals and colors of the original mesh.
sample=(AtlasSample "$out/$MODEL.atlas.ply" -texture_size "${TEXTURE_SIZE:-4096}" -sae)
if [[ -n $TEXTURE_NORMAL ]]; then
  # Convert the normal map from tangent space to object space, using the tangent frames of the original mesh.
  Filterply "$original" -genus -triangulate -assign_normals -renumber -assign_tangents -splitcorners \
    -renamekey v uv P >"$tmp/tangents.ply"
  Filterimage "$original_dir/$TEXTURE_NORMAL" -tangent_to_object_normals "$tmp/tangents.ply" -color 0 0 0 0 \
    -voronoidilate >"$tmp/object_normals.png"
  sample+=(-signal texture -unit_normals 1 -signal_mesh "$original" -texture_file "$tmp/object_normals.png")
else
  sample+=(-signal normal -signal_mesh "$tmp/repaired.ply")
fi
sample+=(-write_texture "$out/$MODEL.normals.png")
if [[ -n $TEXTURE_COLOR ]]; then
  sample+=(-signal texture -signal_mesh "$original" -texture_file "$original_dir/$TEXTURE_COLOR")
  sample+=(-write_texture "$out/$MODEL.colors.png")
fi
"${sample[@]}"
