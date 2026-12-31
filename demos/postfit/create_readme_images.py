#!/usr/bin/env python3
r"""Usage: create_readme_images.py [data_dir [results_dir [images_dir]]]

Create the thumbnails of README.md in images_dir (default: results_dir/images/), from the outputs of
create_postfit_all.sh in results_dir (default: results/ next to this script) and its inputs in
data_dir (default: data/).  README.md shows them from the postfit-data release, so updating them
needs no commit.  Every *.jpg image that it shows is created (but not
images/torso.slab_outliers.png, a plot of a cross-section of the torso, which does not depend on
these outputs):
- X.Y.jpg: the close-up X.Y.jpg written by create_postfit.sh, reduced to a height of 800 pixels if
  taller;
- X.Y.detail.jpg: a fixed square of the rendering X.Y.png, at 400x400;
- washington.Y.full.jpg: the rendering washington.Y.png, cropped to the bust (that of the ground
  truth);
- nefertiti.Y.mesh.jpg: the meshes before and after the initial simplification, from a very close
  view (also written as results_dir/nefertiti.Y.mesh.png);
- nefertiti.Y.edges.jpg: the close-up nefertiti.Y.jpg, with its bottom third taken from a rendering
  that also shows the edges of the mesh (written as results_dir/nefertiti.Y.edges.png);
- torso.postfit_vW.jpg: the torso refitted with "-vspring W" (also written as
  results_dir/torso.postfit_vW.png and .ply).
The executables Meshfit and G3dOGL of this library must be in the PATH.

Examples:
create_readme_images.py

To publish the new thumbnails, full-size renderings, and meshes together (maintainer only; run in
this directory after create_postfit_all.sh and this script; immediately replaces the files on
GitHub):
gh release upload postfit-data --clobber results/images/*.jpg results/*.{postfit,simplified}.ply \
  results/*.{points,truth,poisson,postfit,simplified,taubin,mesh}.png \
  results/*.{poisson,postfit}.errors.png results/*.postfit_v*.png
The inputs (X.points.ply, X.scans.npy, X.poisson.ply, X.truth.ply, and *.s3d) are fixed.
"""

import os
import pathlib
import re
import shutil
import subprocess
import sys
import urllib.request

import numpy as np
import PIL.Image

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import postfit_tools  # noqa: E402

URL = 'https://github.com/hhoppe/Mesh-processing-library/releases/download/postfit-data'
# Square regions (x, y, size) of the 2000x2000 renderings, for the *.detail.jpg images.
DETAIL = {
    'nefertiti': (900, 800, 420),
    'washington': (800, 330, 420),
    'fangyilid': (600, 950, 420),
    'bunny': (320, 480, 420),
    'eagle': (640, 480, 400),
    'torso': (700, 540, 380),
}
TORSO_CROP = '.308,.15,.55,.47'  # As in create_postfit_all.sh.
NEFERTITI_CROP = '.39,.38,.735,.75'  # As in create_postfit_all.sh.


def save(image, path):
  image.save(path, quality=90)


def reduce(image, height):
  return image.resize((round(image.width * height / image.height), height), PIL.Image.LANCZOS)


def read_crop(path, rect):
  """Returns the part of an image file within the rectangle "x0,y0,x1,y1" (in fractions)."""
  return postfit_tools.crop_box(np.asarray(PIL.Image.open(path).convert('RGB')), rect).copy()


def content_box(image, margin=6):
  """Returns the bounding box of the non-white pixels of the image, with a margin."""
  mask = np.asarray(image).min(axis=2) < 250
  ys, xs = np.nonzero(mask.any(axis=1))[0], np.nonzero(mask.any(axis=0))[0]
  w, h = image.size
  return (
      max(xs[0] - margin, 0),
      max(ys[0] - margin, 0),
      min(xs[-1] + margin + 1, w),
      min(ys[-1] + margin + 1, h),
  )


def render(mesh, view, png, geometry, keys):
  args = ['G3dOGL', str(mesh), '-st', str(view), '-key', keys, '-geom', geometry]
  subprocess.run(
      args,
      env={**os.environ, 'G3D_IMAGE': str(png)},
      stdin=subprocess.DEVNULL,
      stdout=subprocess.DEVNULL,
      stderr=subprocess.DEVNULL,
      check=True,
  )


def main():
  if sys.argv[1:2] == ['--help']:
    print(__doc__)
    return
  here = pathlib.Path(__file__).resolve().parent
  data = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else here / 'data'
  results = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else here / 'results'
  images = pathlib.Path(sys.argv[3]) if len(sys.argv) > 3 else results / 'images'
  images.mkdir(parents=True, exist_ok=True)
  names = sorted(
      set(re.findall(rf'{re.escape(URL)}/([\w.]+)\.jpg', (here / 'README.md').read_text()))
  )
  truth_box = None

  for name in names:
    out = images / f'{name}.jpg'
    model, kind = name.split('.', 1)
    if kind.endswith('.detail'):
      x, y, size = DETAIL[model]
      image = PIL.Image.open(results / f'{model}.{kind[:-7]}.png').convert('RGB')
      save(image.crop((x, y, x + size, y + size)).resize((400, 400), PIL.Image.LANCZOS), out)
    elif kind.endswith('.full'):
      if truth_box is None:
        truth_box = content_box(PIL.Image.open(results / 'washington.truth.png').convert('RGB'))
      image = PIL.Image.open(results / f'{model}.{kind[:-5]}.png').convert('RGB')
      save(reduce(image.crop(truth_box), 800), out)
    elif kind.endswith('.mesh'):
      view = data / 'nefertiti.veryclose.s3d'
      if not view.exists():
        urllib.request.urlretrieve(f'{URL}/{view.name}', view)
      mesh = (data if kind == 'poisson.mesh' else results) / f'{model}.{kind[:-5]}.ply'
      png = results / f'{name}.png'
      render(mesh, view, png, '1000x1000', 'DmDe')  # Flat shading, with the edges.
      image = PIL.Image.open(png).convert('RGB')
      save(image.crop((0, 400, 1000, 1000)).resize((800, 480), PIL.Image.LANCZOS), out)
    elif kind.endswith('.edges'):
      base, png = results / f'{model}.{kind[:-6]}', results / f'{name}.png'
      render(f'{base}.ply', data / f'{model}.s3d', png, '2000x2000', 'DbDmDe')
      # The top two thirds without the edges, and the bottom third with them.
      image, edges = read_crop(f'{base}.png', NEFERTITI_CROP), read_crop(png, NEFERTITI_CROP)
      y = len(image) * 2 // 3
      image[y:] = edges[y:]
      save(PIL.Image.fromarray(image), out)
    elif match := re.fullmatch(r'postfit_v(\d+)', kind):
      base = results / name
      with open(f'{base}.ply', 'wb') as f, open(f'{base}.log', 'wb') as log:
        args = [
            'Meshfit',
            '-fi',
            data / f'{model}.points.ply',
            '-mf',
            results / f'{model}.half.ply',
        ]
        args += ['-vspring', match[1], '-postfit', '-toply']
        subprocess.run(args, stdout=f, stderr=log, stdin=subprocess.DEVNULL, check=True)
      render(f'{base}.ply', data / f'{model}.s3d', f'{base}.png', '2000x2000', 'Db')
      image = np.asarray(PIL.Image.open(f'{base}.png').convert('RGB'))
      save(PIL.Image.fromarray(postfit_tools.crop_box(image, TORSO_CROP)), out)
    else:
      image = PIL.Image.open(results / f'{name}.jpg')
      if image.height > 800:
        save(reduce(image.convert('RGB'), 800), out)
      else:
        shutil.copyfile(results / f'{name}.jpg', out)
    print(out.name, flush=True)


if __name__ == '__main__':
  main()
