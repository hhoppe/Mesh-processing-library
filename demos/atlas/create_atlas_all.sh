#!/bin/bash

read -r -d '' usage << 'END_USAGE' || true
Usage: create_atlas_all.sh [--download] [model...]

Run create_atlas.sh on the listed models, or on all of them, one after the other.  A model is skipped if its
original is not in the directory $ORIGINAL_DIR (by default, original/ beside this script).  With --download, the
missing originals are first downloaded (3.2 GB for all of them, or 13 GB on disk), except for those on Sketchfab,
which requires a (free) account.  The original of bunny_postfit is read from its URL, unless $ORIGINAL_DIR
contains bunny.postfit.ply.
END_USAGE

if [[ $1 == --help ]]; then echo "$usage"; exit 0; fi

# (A relative path $OUT is relative to the directory of this script, as in create_atlas.sh.)
out=${OUT:-results}
log=$(cd "$(dirname "${BASH_SOURCE[0]}")" && mkdir -p "$out" && cd "$out" && pwd)/create_atlas_all.log

if [[ ${TIMED_MODE-} != "$(basename "${BASH_SOURCE[0]}")" ]]; then
  # Rerun the script under `time` to report the total execution time at the end, and copy its output to a log file.
  # (Compare only the base name, because _initdemos.sh may itself rerun the script using a different path.)
  export TIMED_MODE=$(basename "${BASH_SOURCE[0]}")
  mkdir -p "$(dirname "$log")"
  echo "Writing to $log"
  { time bash "${BASH_SOURCE[0]}" "$@"; } 2>&1 | tee "$log"
  exit ${PIPESTATUS[0]}
fi

set -e -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
original_dir=${ORIGINAL_DIR:-original}
download=
if [[ $1 == --download ]]; then download=1; shift; fi
models=" $* "

# Download the archive $DOWNLOAD, and extract the original mesh and its textures from it.
download_original() {
  local archive=$original_dir/${DOWNLOAD##*/}
  mkdir -p "$original_dir"
  curl -fL -o "$archive" "$DOWNLOAD"
  case $archive in
    *.zip)
      "$(command -v python3 || command -v python)" -c 'import os, shutil, sys, zipfile
archive = zipfile.ZipFile(sys.argv[1])
for name in archive.namelist():
  if os.path.basename(name) in sys.argv[3:]:
    with archive.open(name) as source, open(os.path.join(sys.argv[2], os.path.basename(name)), "wb") as target:
      shutil.copyfileobj(source, target)' "$archive" "$original_dir" "$ORIGINAL" \
        "$TEXTURE_NORMAL" "$TEXTURE_COLOR"
      rm "$archive" ;;
    *.tar.gz)
      tar -xzf "$archive" -C "$original_dir" --strip-components 1
      rm "$archive" ;;
    *.gz) mv "$archive" "$original_dir/$ORIGINAL.gz" ;;
  esac
}

# Usage: VARIABLE=value... create_atlas   Run create_atlas.sh if the model is requested and available.
create_atlas() {
  if [[ $models != "  " && $models != *" $MODEL "* ]]; then return; fi
  local original=$original_dir/$ORIGINAL
  if [[ $ORIGINAL != http* && ! -e $original && ! -e $original.gz ]]; then
    if [[ -n $download && -n $DOWNLOAD ]]; then
      download_original
    else
      echo "** $MODEL: skipped, because $original is missing."
      if [[ -n $DOWNLOAD ]]; then
        echo "   Rerun with --download, or extract it from $DOWNLOAD"
      else
        echo "   Download its OBJ version (and textures) from $URL"
      fi
      return
    fi
  fi
  ./create_atlas.sh
}

# The text must be ASCII, since a binary PLY file (whose header records it) has no text encoding.
stanford_license='See https://graphics.stanford.edu/data/3Dscanrep/; "Please be sure to acknowledge the source of the data and models you take from this repository. In each of the listings below, we have cited the source of the range data and reconstructed models. You are welcome to use the data and models for research purposes. You are also welcome to mirror or redistribute them for free. Finally, you may publish images made using these models, or the images on this web site, in a scholarly article or book - as long as credit is given to the Stanford Computer Graphics Laboratory. However, such models or images are not to be used for commercial purposes, nor should they appear in a product for sale (with the exception of scholarly journals or books), without our permission."'

# (This result from the postfit demo is less noisy than the direct output of PoissonRecon.)
MODEL=bunny_postfit \
  ORIGINAL=https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data/bunny.postfit.ply \
  TEXTURE_SIZE=2048 \
  NUM_FACES=12000 \
  INFO='Stanford Bunny, Stanford University Computer Graphics Laboratory.  Reconstruction from the points of the range scans: PoissonRecon (https://www.cs.jhu.edu/~misha/Code/PoissonRecon), then refitting with Meshfit -postfit (https://github.com/hhoppe/Mesh-processing-library/tree/main/demos/postfit).' \
  URL='https://graphics.stanford.edu/data/3Dscanrep/' \
  LICENSE="$stanford_license" \
  create_atlas

MODEL=hydria \
  ORIGINAL=KGZ_5919_Waza_typu_hydria_.obj \
  TEXTURE_NORMAL=KGZ_5919_Waza_typu_hydria_normal_map.png \
  TEXTURE_COLOR=KGZ_5919_Waza_typu_hydria_4K.jpg \
  TEXTURE_SIZE=2048 \
  NUM_FACES=10000 \
  INFO='Hydria apothecary vase; Virtual Museums of Malopolska; Pharmacy Museum, Krakow, Poland.' \
  URL='https://sketchfab.com/3d-models/hydria-apothecary-vase-7d6938c0c0b54b06a0210a982a73023e' \
  LICENSE='CC0 public domain' \
  create_atlas

MODEL=loewenfeld \
  ORIGINAL=MCh_S_12_Rzezba_Popiersie_Rozy_Loewenfeld.obj \
  TEXTURE_NORMAL=MCh_S_12_Rzezba_Popiersie_Rozy_Loewenfeld_.png \
  TEXTURE_COLOR=MCh_S_12_Rzezba_Popiersie_Rozy_Loewenfeld.jpg \
  TEXTURE_SIZE=2048 \
  NUM_FACES=20000 \
  INFO='Sculpture "Bust of Roza Loewenfeld"; Virtual Museums of Malopolska; Irena and Mieczyslaw Mazaraki Museum in Chrzanow.' \
  URL='https://sketchfab.com/3d-models/sculpture-bust-of-roza-loewenfeld-fc6e731a0131471ba8e45511c7ea9996' \
  LICENSE='CC0 public domain' \
  create_atlas

MODEL=armadillo \
  ORIGINAL=armadillo.ply \
  DOWNLOAD='https://graphics.stanford.edu/pub/3Dscanrep/armadillo/Armadillo.ply.gz' \
  TEXTURE_SIZE=2048 \
  NUM_FACES=30000 \
  INFO='Stanford University Computer Graphics Laboratory.  Reconstruction: vrip.  http://graphics.stanford.edu/pub/3Dscanrep/armadillo/Armadillo.ply.gz' \
  URL='https://graphics.stanford.edu/data/3Dscanrep/' \
  LICENSE="$stanford_license" \
  create_atlas

# (Only this model has much topological noise: its 94 smallest handles and tunnels, of up to 7 edges, are shorter
# than .0036 of the diagonal, and the next one is .0053.)
MODEL=happy_vrip \
  ORIGINAL=happy_vrip.ply \
  DOWNLOAD='https://graphics.stanford.edu/pub/3Dscanrep/happy/happy_recon.tar.gz' \
  MAX_CYCLE_FRAC=.004 \
  TEXTURE_SIZE=2048 \
  NUM_FACES=25000 \
  INFO='Stanford University Computer Graphics Laboratory.  Reconstruction: vrip.  http://graphics.stanford.edu/pub/3Dscanrep/happy/happy_recon.tar.gz' \
  URL='https://graphics.stanford.edu/data/3Dscanrep/' \
  LICENSE="$stanford_license" \
  create_atlas

MODEL=nefertiti \
  ORIGINAL=aem_aem21300_3dsl01_mo08-03_p.obj \
  TEXTURE_COLOR=aem_aem21300_3dsl01_mo08-03_p_img.png \
  DOWNLOAD='https://www.smb.museum/fileadmin/website/Museen_und_Sammlungen/Aegyptisches_Museum_Papyrussammlung/02_Sammeln_Forschen/Sammlung/Nofretete/Scan/Nofretete_3D_Modell.zip' \
  NUM_FACES=80000 \
  INFO='BUST OF NEFERTITI, FOIA Results, by CosmoWenman.  This is the Berlin Egyptian Museum and Papyrus Collection'\''s full-color, 6.4 million-triangle 3D scan of the Bust of Nefertiti.  Original scan: Staatliche Museen zu Berlin; Preussischer Kulturbesitz.  Bust of Queen Nefertiti, Aegyptisches Museum und Papyrussammlung, Ident. Nr. AeM 21300. Statue | Armana | dat. Amenhotep IV / Akhenaten, 1351 BC / 1334 BC | limestone, painted; gypsum plaster, rock crystal, wax; 49,0 x 24,5 x 35,0 cm | Donation James Simon, 1920.' \
  URL='https://www.thingiverse.com/thing:3974391' \
  LICENSE="https://creativecommons.org/licenses/by-nc-sa/4.0/  Attribution-NonCommercial-ShareAlike 4.0 International" \
  create_atlas

MODEL=xyzdragon \
  ORIGINAL=xyzrgb_dragon.ply \
  DOWNLOAD='https://graphics.stanford.edu/data/3Dscanrep/xyzrgb/xyzrgb_dragon.ply.gz' \
  NUM_FACES=70000 \
  INFO='Stanford University Computer Graphics Laboratory.  Scan data of a dragon sculpture constructed from wood pulp resin. Approx. 20cm x 8cm x 9cm.  Source: XYZ RGB Inc.  Reconstruction: vrip.  https://graphics.stanford.edu/data/3Dscanrep/xyzrgb/xyzrgb_dragon.ply.gz' \
  URL='https://graphics.stanford.edu/data/3Dscanrep/' \
  LICENSE="$stanford_license" \
  create_atlas

MODEL=womanchild \
  ORIGINAL=saam_2004_02-woman_and_child-polish-meshdr.obj \
  TEXTURE_COLOR=saam_2004_02-woman_and_child-polish-meshdrsaam_2004_02-woman_and_child-polish_u1_v1.png \
  DOWNLOAD='https://3d-api.si.edu/content/document/3d_package:d8768395-1664-4695-aba8-8b4b80580722/resources/Untitled_-Woman_and_Child-full_resolution-obj_std.zip' \
  NUM_FACES=60000 \
  INFO='Untitled (Woman and Child), by Selma Burke.  GUID: http://n2t.net/ark:/65665/vk749d4d9d5-905b-448e-8748-9311d559efb5 Object Number: 2004.20.  https://3d-api.si.edu/content/document/3d_package:d8768395-1664-4695-aba8-8b4b80580722/resources/Untitled_-Woman_and_Child-full_resolution-obj_std.zip' \
  URL='https://www.si.edu/object/3d/untitled-woman-and-child:d8768395-1664-4695-aba8-8b4b80580722' \
  LICENSE='CC0 public domain' \
  create_atlas

# (Because of its 64 handles, this mesh needs many charts.  Requesting 300 of them, rather than 50, makes the charts
# simpler and thus the texture more efficient.)
MODEL=transmission \
  ORIGINAL=sketchfab_CC4_Transmission_9ml.obj \
  NUM_CHARTS=300 \
  NUM_FACES=120000 \
  INFO='Also https://www.artec3d.com/3d-models/transmission-point; "Transmission" (https://skfb.ly/p8s7s) by Artec3D Team.' \
  URL='https://sketchfab.com/3d-models/transmission-034c29fff408424ea6365bd7dcc954bb' \
  LICENSE='Creative Commons Attribution (http://creativecommons.org/licenses/by/4.0/).' \
  create_atlas

MODEL=washington \
  ORIGINAL=npg_70_4_bust-hires_unwrapped.obj \
  TEXTURE_COLOR=npg_70_4_bust-hires_unwrappedimage1.png \
  DOWNLOAD='https://3d-api.si.edu/content/document/3d_package:d8c63fde-4ebc-11ea-b77f-2e728ce88125/resources/gw_bust-full_resolution-obj.zip' \
  NUM_FACES=100000 \
  INFO='George Washington.  c. 1819, after 1792 original.  Attribution: Massimiliano Ravenna.  Copy after: Giuseppe Ceracchi, 4 Jul 1751 - 31 Jan 1801.  Sitter: George Washington, 22 Feb 1732 - 14 Dec 1799.  National Portrait Gallery, Smithsonian Institution.  https://npg.si.edu/object/npg_NPG.70.4  https://3d-api.si.edu/content/document/3d_package:d8c63fde-4ebc-11ea-b77f-2e728ce88125/resources/gw_bust-full_resolution-obj.zip' \
  URL='https://www.si.edu/object/3d/george-washington:d8c63fde-4ebc-11ea-b77f-2e728ce88125' \
  LICENSE='CC0 public domain' \
  create_atlas

MODEL=fangyibase \
  ORIGINAL=f1930_54-part_01-smartscan-fixed-textured.obj \
  TEXTURE_COLOR=f1930_54-part_01-smartscan-fixed-texturedImage1-cc.png \
  DOWNLOAD='https://3d-api.si.edu/content/document/3d_package:d8c62f94-4ebc-11ea-b77f-2e728ce88125/resources/f1930_54-part_01-smartscan-fixed-textured-full_resolution-obj_std.zip' \
  NUM_FACES=250000 \
  INFO='Ritual wine container (fangyi) with masks (taotie), serpents, and birds.  From Western Zhou dynasty, ca. 1100 BCE.  GUID: http://n2t.net/ark:/65665/ye335879a27-d65c-4ae1-a94e-ee0429770c86.  https://3d-api.si.edu/content/document/3d_package:d8c62f94-4ebc-11ea-b77f-2e728ce88125/resources/f1930_54-part_01-smartscan-fixed-textured-full_resolution-obj_std.zip' \
  URL='https://www.si.edu/object/3d/ritual-wine-container-fangyi-maskstaotie-serpents-and-birds:d8c62f94-4ebc-11ea-b77f-2e728ce88125' \
  LICENSE='CC0 public domain' \
  create_atlas
