#!/usr/bin/env python3
"""Usage: create_icons.py [--png DIR]

Create the window icons of the viewers (shown by Windows in the title bar and taskbar), as
the files progs/*/*.ico, which the resource scripts progs/*/*.rc include in the executables:
- G3dOGL: a rendering of the Nefertiti bust;
- G3dVec: the hidden-line-removed edges of the cathead mesh, simplified in the icons smaller than
  64 pixels, and with its jagged neck cut off by a plane;
- VideoViewer: two overlapping letters V.
With --png, also write the images as DIR/PROGRAM_SIZE.png, including a size of 256 for inspection.

The programs must be built (any CONFIG).  The renderings may differ slightly across OpenGL drivers;
on Linux, this script uses Mesa's llvmpipe.  It requires the Python packages numpy and pillow.

Example:
.github/scripts/create_icons.py --png /tmp/icons
"""

import argparse
import io
import os
import pathlib
import re
import struct
import subprocess
import tempfile

import numpy as np
import PIL.Image
import PIL.ImageChops
import PIL.ImageColor
import PIL.ImageDraw
import PIL.ImageFilter

ROOT = pathlib.Path(__file__).resolve().parents[2]
RES = 1024  # Resolution at which the images are composed.
# The sizes of small and large icons (16 and 32 pixels) for display scalings of 100% to 200%.
SIZES = [16, 20, 24, 28, 32, 40, 48, 56, 64]
LANCZOS = PIL.Image.Resampling.LANCZOS


def run(tmp, *args, **env):
  """Runs a program in directory tmp and returns its standard output."""
  args = [str(arg) for arg in args]
  env = {**os.environ, **env}
  result = subprocess.run(
      args, cwd=tmp, env=env, stdin=subprocess.DEVNULL, capture_output=True, check=False
  )
  if result.returncode:
    raise RuntimeError(f'{args} failed: {result.stderr.decode()}')
  return result.stdout


def write_view(path, center, distance, azimuth, elevation, zoom):
  """Writes an *.s3d file with a view of the center from a direction given in degrees."""
  a, e = np.radians([azimuth, elevation])
  x = -np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
  y = np.cross([0, 0, 1], x)
  y /= np.linalg.norm(y)
  rows = [x, y, np.cross(x, y), np.array(center) - distance * x]
  text = '  '.join(' '.join(f'{v:.9g}' for v in row) for row in rows)
  path.write_text(f'F 0  {text}  {zoom}\n', newline='\n')


def background(top, bottom):
  """Returns an image with a vertical gradient between two colors."""
  colors = [np.array(PIL.ImageColor.getrgb(c), float) for c in (top, bottom)]
  t = np.linspace(0, 1, RES)[:, None, None]
  pixels = (1 - t) * colors[0] + t * colors[1]
  pixels = np.broadcast_to(pixels, (RES, RES, 3)).round().astype(np.uint8)
  return PIL.Image.fromarray(pixels).convert('RGBA')


def draw_nefertiti(tmp):
  """Returns a function that creates the image for a given icon size."""
  write_view(tmp / 'nefertiti.s3d', (-413, 86, 22), 2600, -130, 3, 0.11)
  mesh = ROOT / 'demos/data/nefertiti_100k.truth.ply'
  # Renderings over both black and white backgrounds determine the opacity.
  images = []
  for name, color in ('black', '#000000'), ('white', '#FFFFFF'):
    args = '-key Db -lightambient .3 -lightsource .72 -geom 1600x1600 -back'.split()
    run(tmp, 'G3dOGL', mesh, '-st', 'nefertiti.s3d', *args, color, G3D_IMAGE=f'{name}.png')
    images.append(np.asarray(PIL.Image.open(tmp / f'{name}.png').convert('RGB'), float))
  black, white = images
  alpha = np.clip(255 - (white - black).mean(axis=2), 0, 255)
  color = np.clip(black / np.maximum(alpha, 1)[..., None] * 255, 0, 255)
  bust = PIL.Image.fromarray(np.dstack([color, alpha]).round().astype(np.uint8), 'RGBA')
  x, y, side = 0.51, 0.37, 0.68  # The head, as fractions of the rendering.
  box = (x - side / 2, y - side / 2, x + side / 2, y + side / 2)
  bust = bust.crop([round(v * bust.width) for v in box]).resize((RES, RES), LANCZOS)
  image = PIL.Image.alpha_composite(background('#3C86F0', '#123A8C'), bust)
  return lambda size: image


def cut_mesh(text, height, slope, snap):
  """Returns the part of a mesh (in *.m format) above the plane z = height + slope * (x - 0.43)."""
  points, faces = {}, []
  for line in text.splitlines():
    words = re.sub(r'\{.*', '', line).split()
    if words[:1] == ['Vertex']:
      points[int(words[1])] = np.array([float(word) for word in words[2:5]])
    elif words[:1] == ['Face']:
      faces.append([int(word) for word in words[2:]])
  normal = np.array([-slope, 0, 1]) / np.hypot(slope, 1)

  def signed_distance(v):
    return normal @ (points[v] - [0.43, 0, height])

  # Vertices near the plane are moved onto it, to avoid slivers.
  for v in points:
    if abs(signed_distance(v)) < snap:
      points[v] = points[v] - signed_distance(v) * normal
  side = {v: 0 if abs(signed_distance(v)) < 1e-6 else np.sign(signed_distance(v)) for v in points}
  splits = {}

  def split(v0, v1):
    key = min(v0, v1), max(v0, v1)
    if key not in splits:
      d0, d1 = signed_distance(v0), signed_distance(v1)
      splits[key] = max(points) + 1
      points[splits[key]] = points[v0] + (points[v1] - points[v0]) * d0 / (d0 - d1)
    return splits[key]

  new_faces = []
  for face in faces:
    if max(side[v] for v in face) <= 0:
      continue
    poly = []
    for v0, v1 in zip(face, face[1:] + face[:1]):
      if side[v0] >= 0:
        poly.append(v0)
      if side[v0] * side[v1] < 0:
        poly.append(split(v0, v1))
    if len(poly) == 4:  # Split a quadrilateral along its shorter diagonal.
      p = [points[v] for v in poly]
      if np.linalg.norm(p[0] - p[2]) > np.linalg.norm(p[1] - p[3]):
        poly = poly[1:] + poly[:1]
    new_faces += [[poly[0], poly[i], poly[i + 1]] for i in range(1, len(poly) - 1)]
  new_id = {v: i + 1 for i, v in enumerate(sorted({v for face in new_faces for v in face}))}
  lines = [f'Vertex {i} ' + ' '.join(f'{c:.6g}' for c in points[v]) for v, i in new_id.items()]
  for i, face in enumerate(new_faces):
    lines.append(f'Face {i + 1} ' + ' '.join(str(new_id[v]) for v in face))
  return '\n'.join(lines) + '\n'


def draw_cathead(tmp):
  """Returns a function that creates the image for a given icon size."""
  original = ROOT / 'progs/test/data/cathead.m'
  (tmp / 'simple.ply').write_bytes(run(tmp, 'MeshToPm', original, '-nfaces', 60, '-toply'))
  meshes = {
      'full': cut_mesh(original.read_text(), 0.65, 0.8, 0.012),
      'simple': cut_mesh(run(tmp, 'Filtermesh', 'simple.ply').decode(), 0.725, 0.8, 0.01),
  }
  write_view(tmp / 'cathead.s3d', (0.4884, 0.6664, 0.7603), 1.2, 172, 6, 0.16)
  drawings = {}
  for name, text in meshes.items():
    (tmp / f'{name}.m').write_text(text, newline='\n')
    args = f'{name}.m -st cathead.s3d -plotfile {name}.svg -plot -key Dh'.split()
    run(tmp, 'G3dVec', *args)
    paths = re.findall(r'<path d="M ([^"]*)"', (tmp / f'{name}.svg').read_text())
    lines = [np.array([p.split() for p in path.split(' L ')], float) for path in paths]
    low, high = (f(np.concatenate(lines), axis=0) for f in (np.min, np.max))
    scale = RES * 0.86 / (high - low).max()
    drawings[name] = [(line - (low + high) / 2) * scale + RES / 2 for line in lines]

  def make(size):
    image = background('#0E4A28', '#0E4A28')
    draw = PIL.ImageDraw.Draw(image)
    width = np.interp(size, [16, 28, 42, 64, 256], [58, 36, 28, 22, 13])
    for line in drawings['simple' if size < 64 else 'full']:
      draw.line([tuple(p) for p in line], fill='white', width=round(width))
      for x, y in line:  # Round joins and caps.
        r = width / 2
        draw.ellipse([x - r, y - r, x + r, y + r], fill='white')
    return image

  return make


def letter_v_mask(x, y, width, height, stroke):
  """Returns the mask of a letter V with horizontal stroke width and the given upper left corner."""
  middle, bottom = x + width / 2, y + height
  # The inner edges of the two strokes meet at the inner apex.
  apex = y + height * (width / 2 - stroke) / (width / 2 - stroke / 2)
  points = [(x, y), (x + stroke, y), (middle, apex), (x + width - stroke, y), (x + width, y)]
  points += [(middle + stroke / 2, bottom), (middle - stroke / 2, bottom)]
  mask = PIL.Image.new('L', (RES, RES))
  PIL.ImageDraw.Draw(mask).polygon(points, fill=255)
  return mask


def draw_letters(tmp):
  """Returns a function that creates the image for a given icon size."""
  del tmp

  def make(size):
    stroke = 172.5 if size <= 28 else 150
    mask1, mask2 = (letter_v_mask(x, y, 570, 594, stroke) for x, y in ((75, 150), (380, 275)))
    image = background('#1B2A6B', '#0E1740')
    image.paste(background('#4FD8FF', '#2B7BFF'), mask=mask1)
    image.paste(background('#FFB36B', '#FF4F7B'), mask=mask2)
    image.paste('white', mask=PIL.ImageChops.multiply(mask1, mask2))
    return image

  return make


def finish(image, size):
  """Reduces an image to an icon with rounded corners."""
  mask = PIL.Image.new('L', (RES, RES))
  PIL.ImageDraw.Draw(mask).rounded_rectangle([0, 0, RES - 1, RES - 1], RES * 0.16, fill=255)
  icon = image.convert('RGB').resize((size, size), LANCZOS)
  if size < 100:
    icon = icon.filter(PIL.ImageFilter.UnsharpMask(0.6, 50, 0))
  icon.putalpha(mask.resize((size, size), LANCZOS))
  return icon


def ico_bytes(icons):
  """Returns the contents of an *.ico file of PNG images, in order of increasing size."""
  pngs = []
  for icon in icons:
    buffer = io.BytesIO()
    icon.save(buffer, 'PNG', optimize=True)
    pngs.append(buffer.getvalue())
  header = struct.pack('<HHH', 0, 1, len(icons))
  offset = len(header) + 16 * len(icons)
  for icon, png in zip(icons, pngs):
    header += struct.pack('<BBBBHHII', icon.width, icon.height, 0, 0, 1, 32, len(png), offset)
    offset += len(png)
  return header + b''.join(pngs)


def main():
  parser = argparse.ArgumentParser(description='Create the window icons of the viewers.')
  parser.add_argument('--png', type=pathlib.Path, help='directory for PNG images of the icons')
  args = parser.parse_args()
  bins = [ROOT / 'bin' / name for name in 'msbuild win mingw clang cygwin unix'.split()]
  os.environ['PATH'] = os.pathsep.join([*map(str, bins), os.environ['PATH']])
  os.environ['GALLIUM_DRIVER'] = 'llvmpipe'
  if args.png:
    args.png.mkdir(parents=True, exist_ok=True)
  programs = {'G3dOGL': draw_nefertiti, 'G3dVec': draw_cathead, 'VideoViewer': draw_letters}
  with tempfile.TemporaryDirectory() as tmp:
    for program, draw in programs.items():
      make = draw(pathlib.Path(tmp))
      data = ico_bytes([finish(make(size), size) for size in SIZES])
      (ROOT / f'progs/{program}/{program}.ico').write_bytes(data)
      if args.png:
        for size in [*SIZES, 256]:
          finish(make(size), size).save(args.png / f'{program}_{size}.png')


if __name__ == '__main__':
  main()
