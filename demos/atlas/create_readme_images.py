#!/usr/bin/env python3
"""Usage: create_readme_images.py [model...]

Create images of the results of create_atlas_all.sh (in results/ next to this script, or in the
directory $OUT), for all the models or the given ones, in the subdirectory images/ of the results:
- X.charts.png: the simplified mesh, with each face colored according to its chart;
- X.normal_mapped.png, X.color_mapped.png: this mesh with the normal map or the color texture;
- X.charts.jpg, X.normal_mapped.jpg, X.color_mapped.jpg: thumbnails of these renderings;
- X.normals.jpg, X.colors.jpg: thumbnails of the textures, in which the space between the charts is
  white (rather than filled with nearby colors) to show the shapes of the charts.
The executables AtlasSample, Filtermesh, and G3dOGL of this library must be in the PATH.

README.md shows these images from the atlas-data release, which also contains the meshes and the
textures; to update them there:
gh release upload atlas-data --clobber results/images/* results/*.ply results/*.{normals,colors}.png
"""

import os
import pathlib
import subprocess
import sys
import tempfile

import numpy as np
import PIL.Image

SIZE = 2000  # Of the renderings.
THUMBNAIL_SIZE = 600
PIL.Image.MAX_IMAGE_PIXELS = None  # The textures are large.
DIR = pathlib.Path(__file__).resolve().parent
COLOR_LIGHTING = ['-lightambient', '.7', '-lightsource', '.5']


def run(args: list[str], **env: str) -> bytes:
  """Runs a program of this library, and returns its output."""
  return subprocess.run(
      args,
      env={**os.environ, **env},
      stdin=subprocess.DEVNULL,
      stdout=subprocess.PIPE,
      stderr=subprocess.DEVNULL,
      check=True,
  ).stdout


def create_images(model: str, results: pathlib.Path, images: pathlib.Path, tmp: str) -> None:
  """Creates the images of one model."""
  atlas = (results / f'{model}.atlas.ply').as_posix()
  textures = {
      kind: path
      for kind in ('normals', 'colors')
      if (path := results / f'{model}.{kind}.png').exists()
  }

  # Render the meshes, and crop their thumbnails identically.
  charts_mesh = pathlib.Path(tmp) / 'charts.m'
  charts_mesh.write_bytes(run(['Filtermesh', atlas, '-colormatid', '-removekey', 'uv']))
  view = ['-st', (DIR / f'views/{model}.s3d').as_posix(), '-geom', f'{SIZE}x{SIZE}']
  commands = {'charts': ['G3dOGL', charts_mesh.as_posix(), *view]}
  for kind, path in textures.items():
    name, args = {
        'normals': ('normal_mapped', ['-texturenormal', '1']),
        'colors': ('color_mapped', COLOR_LIGHTING),
    }[kind]
    texture = ['-texturemap', path.as_posix(), '-key', 'Dt']
    commands[name] = ['G3dOGL', atlas, *view, *texture, *args]
  renderings = {}
  for name, command in commands.items():
    png = (images / f'{model}.{name}.png').as_posix()
    run(command, G3D_IMAGE=png, G3D_TEXTURE_LIT='1')
    renderings[name] = PIL.Image.open(png).convert('RGB')
  is_drawn = np.asarray(renderings['charts']).min(axis=2) < 250
  ys, xs = np.nonzero(is_drawn.any(axis=1))[0], np.nonzero(is_drawn.any(axis=0))[0]
  width, height = renderings['charts'].size
  box = (max(xs[0] - 16, 0), max(ys[0] - 16, 0), min(xs[-1] + 17, width), min(ys[-1] + 17, height))
  for name, image in renderings.items():
    image = image.crop(box)
    image.thumbnail((THUMBNAIL_SIZE, THUMBNAIL_SIZE), PIL.Image.Resampling.LANCZOS)
    image.save(images / f'{model}.{name}.jpg', quality=90)

  # Show the textures on white, using the alpha channel of a texture with unfilled gutters.
  mask_png = (pathlib.Path(tmp) / 'mask.png').as_posix()
  size = str(PIL.Image.open(textures['normals']).size[0])
  args = ['-signal', 'position', '-texture_size', size, '-supersample', '1', '-fill_gutters', '0']
  run(['AtlasSample', atlas, *args, '-write_texture', mask_png])
  mask = PIL.Image.open(mask_png).getchannel('A')
  for kind, path in textures.items():
    white = PIL.Image.new('RGB', mask.size, 'white')
    image = PIL.Image.composite(PIL.Image.open(path).convert('RGB'), white, mask)
    image = image.resize((THUMBNAIL_SIZE, THUMBNAIL_SIZE), PIL.Image.Resampling.LANCZOS)
    image.save(images / f'{model}.{kind}.jpg', quality=90)


def main() -> None:
  """Creates the images of the requested models."""
  if sys.argv[1:2] == ['--help']:
    print(__doc__)
    return
  results = pathlib.Path(os.environ.get('OUT') or DIR / 'results').resolve()
  images = results / 'images'
  images.mkdir(exist_ok=True)
  suffix = '.atlas.ply'
  models = sys.argv[1:] or sorted(p.name.removesuffix(suffix) for p in results.glob(f'*{suffix}'))
  for model in models:
    print(model, flush=True)
    with tempfile.TemporaryDirectory(dir=results) as tmp:
      create_images(model, results, images, pathlib.Path(tmp).as_posix())


if __name__ == '__main__':
  main()
