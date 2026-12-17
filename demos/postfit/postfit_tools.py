#!/usr/bin/env python3
"""Helpers for the postfit demo: error maps, rendering similarity, and close-up images.

Usage:
  postfit_tools.py errors truth.ply mesh.ply scale out.ply
      Write mesh.ply with vertex colors showing its signed distance to the surface truth.ply
      (blue inside, gray on, red outside; saturated at +-scale, a fraction of the diagonal of the
      bounding box of truth.ply), and print the rms distance relative to that diagonal.
  postfit_tools.py ssim reference.png image.png x0,y0,x1,y1
      Print the structural similarity (SSIM) of the two renderings within a crop rectangle given
      as fractions of the image size.
  postfit_tools.py crop image.png x0,y0,x1,y1 out.jpg
      Write the crop rectangle of a rendering as a JPEG image.
"""

import sys

import numpy as np
import PIL.Image
import scipy.ndimage
import scipy.spatial

PLY_TYPES = {
    'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1', 'short': 'i2', 'int16': 'i2',
    'ushort': 'u2', 'uint16': 'u2', 'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8',
}  # fmt: skip


def read_ply(path):
  """Returns (vertex positions, triangle indices) of a binary PLY mesh."""
  with open(path, 'rb') as f:
    data = f.read()
  end = data.index(b'end_header\n') + len(b'end_header\n')
  header = data[:end].decode('latin-1').splitlines()
  endian = '<' if 'format binary_little_endian 1.0' in header else '>'
  if endian == '>' and 'format binary_big_endian 1.0' not in header:
    sys.exit(f'{path}: only binary PLY is supported')
  elements = []
  for line in header:
    words = line.split()
    if words[:1] == ['element']:
      elements.append((words[1], int(words[2]), []))
    elif words[:1] == ['property']:
      t = (PLY_TYPES[words[2]], PLY_TYPES[words[3]]) if words[1] == 'list' else PLY_TYPES[words[1]]
      elements[-1][2].append((words[-1], t))
  offset, positions, faces = end, None, None
  for name, count, properties in elements:
    if isinstance(properties[0][1], tuple):
      count_type, index_type = properties[0][1]
      dtype = np.dtype([('n', endian + count_type), ('i', endian + index_type, 3)])
      records = np.frombuffer(data, dtype, count, offset)
      if np.any(records['n'] != 3):
        sys.exit(f'{path}: only triangle faces are supported')
      faces = records['i'].astype(np.int64)
    else:
      dtype = np.dtype([(prop, endian + t) for prop, t in properties])
      records = np.frombuffer(data, dtype, count, offset)
      if name == 'vertex':
        positions = np.stack([records[c].astype(np.float64) for c in 'xyz'], 1)
    offset += dtype.itemsize * count
  return positions, faces


def write_colored_ply(path, positions, faces, colors):
  """Writes a binary PLY mesh with per-vertex colors (uint8 RGB) and triangle faces."""
  header = (
      'ply\nformat binary_little_endian 1.0\n'
      f'element vertex {len(positions)}\nproperty float x\nproperty float y\nproperty float z\n'
      'property uchar red\nproperty uchar green\nproperty uchar blue\n'
      f'element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n'
  )
  vertices = np.empty(len(positions), [('p', '<f4', 3), ('c', 'u1', 3)])
  vertices['p'], vertices['c'] = positions, colors
  tris = np.empty(len(faces), [('n', 'u1'), ('i', '<i4', 3)])
  tris['n'], tris['i'] = 3, faces
  with open(path, 'wb') as f:
    f.write(header.encode())
    f.write(vertices.tobytes())
    f.write(tris.tobytes())


def closest_points_on_triangles(p, a, b, c):
  """Returns the closest point to each p on its triangle (a, b, c), by classifying p into the
  triangle's vertex, edge, or face region (Ericson, Real-Time Collision Detection, 2005)."""
  ab, ac = b - a, c - a
  dot = lambda u, v: np.einsum('ij,ij->i', u, v)  # noqa: E731
  d1, d2 = dot(ab, p - a), dot(ac, p - a)
  d3, d4 = dot(ab, p - b), dot(ac, p - b)
  d5, d6 = dot(ab, p - c), dot(ac, p - c)
  va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
  safe = lambda x: np.where(x == 0, 1e-300, x)  # noqa: E731
  denom = safe(va + vb + vc)
  q = a + ab * (vb / denom)[:, None] + ac * (vc / denom)[:, None]  # Face region.
  along = lambda t, e0, e1: e0 + (e1 - e0) * np.clip(t, 0, 1)[:, None]  # noqa: E731
  e_ab = along(d1 / safe(d1 - d3), a, b)
  e_ac = along(d2 / safe(d2 - d6), a, c)
  e_bc = along((d4 - d3) / safe((d4 - d3) + (d5 - d6)), b, c)
  q = np.where(((vc <= 0) & (d1 >= 0) & (d3 <= 0))[:, None], e_ab, q)
  q = np.where(((vb <= 0) & (d2 >= 0) & (d6 <= 0))[:, None], e_ac, q)
  q = np.where(((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0))[:, None], e_bc, q)
  q = np.where(((d1 <= 0) & (d2 <= 0))[:, None], a, q)
  q = np.where(((d3 >= 0) & (d4 <= d3))[:, None], b, q)
  return np.where(((d6 >= 0) & (d5 <= d6))[:, None], c, q)


def signed_distances(q, p, f, k=12, chunk=100_000):
  """Returns the signed distance from each point of q to the mesh (p, f) (positive on the side of
  the face normals), testing the k faces whose centroids are nearest."""
  tree = scipy.spatial.cKDTree(p[f].mean(1))
  normals = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
  out = np.empty(len(q))
  for i0 in range(0, len(q), chunk):
    qq = q[i0 : i0 + chunk]
    _, faces = tree.query(qq, k=k, workers=-1)
    rep = np.repeat(qq, k, axis=0)
    fl = faces.ravel()
    cp = closest_points_on_triangles(rep, p[f[fl, 0]], p[f[fl, 1]], p[f[fl, 2]])
    d2 = np.sum((cp - rep) ** 2, 1).reshape(-1, k)
    j = np.argmin(d2, 1)
    best = faces[np.arange(len(qq)), j]
    side = np.einsum('ij,ij->i', qq - cp.reshape(-1, k, 3)[np.arange(len(qq)), j], normals[best])
    out[i0 : i0 + chunk] = np.sqrt(d2[np.arange(len(qq)), j]) * np.where(side < 0, -1, 1)
  return out


def errors(truth_path, mesh_path, scale, out_path):
  """Writes mesh_path colored by the signed distance of its vertices to the surface truth_path
  (blue inside, gray on, red outside, saturated at +-scale times the diagonal of the truth's
  bounding box), and prints the rms of those distances relative to the diagonal."""
  pt, ft = read_ply(truth_path)
  pm, fm = read_ply(mesh_path)
  diag = float(np.linalg.norm(pt.max(0) - pt.min(0)))
  d = signed_distances(pm, pt, ft) / diag
  t = np.clip(d / scale, -1, 1)[:, None]
  # A white instead of gray would be saturated by the lighting, which would hide small errors.
  gray_rgb, red, blue = np.array([217, 217, 217]), np.array([255, 0, 0]), np.array([0, 0, 255])
  colors = np.where(t > 0, gray_rgb + (red - gray_rgb) * t, gray_rgb + (blue - gray_rgb) * -t)
  write_colored_ply(out_path, pm, fm, np.round(colors).astype(np.uint8))
  print(f'rms vertex distance / diagonal: {np.sqrt(np.mean(d**2)):.3g}')


def gray(path):
  """Returns an image as a grayscale array with values in [0, 1]."""
  return np.asarray(PIL.Image.open(path).convert('L'), dtype=np.float64) / 255


def crop_box(image, rect):
  """Returns the part of an image array within the rectangle "x0,y0,x1,y1", given in fractions of
  its width and height."""
  x0, y0, x1, y1 = (float(s) for s in rect.split(','))
  h, w = image.shape[:2]
  return image[round(y0 * h) : round(y1 * h), round(x0 * w) : round(x1 * w)]


def ssim(a, b, win=7):
  """Returns the mean structural similarity of two grayscale images in [0, 1], with a uniform
  win x win window, as in scikit-image's default structural_similarity()."""
  mean = lambda x: scipy.ndimage.uniform_filter(x, win)  # noqa: E731
  cov = win * win / (win * win - 1)  # Sample covariance.
  ma, mb = mean(a), mean(b)
  va, vb = cov * (mean(a * a) - ma * ma), cov * (mean(b * b) - mb * mb)
  vab = cov * (mean(a * b) - ma * mb)
  c1, c2 = 0.01**2, 0.03**2
  s = ((2 * ma * mb + c1) * (2 * vab + c2)) / ((ma * ma + mb * mb + c1) * (va + vb + c2))
  pad = (win - 1) // 2
  return float(s[pad:-pad, pad:-pad].mean())


def main():
  """Runs the subcommand given on the command line (see the usage above)."""
  sys.stdout.reconfigure(newline='\n')  # Write LF line endings, also from Windows-native Python.
  sys.stderr.reconfigure(newline='\n')
  args = sys.argv[1:]
  if args[:1] == ['errors'] and len(args) == 5:
    errors(args[1], args[2], float(args[3]), args[4])
  elif args[:1] == ['ssim'] and len(args) == 4:
    print(f'{ssim(crop_box(gray(args[1]), args[3]), crop_box(gray(args[2]), args[3])):.4f}')
  elif args[:1] == ['crop'] and len(args) == 4:
    image = np.asarray(PIL.Image.open(args[1]).convert('RGB'))
    PIL.Image.fromarray(crop_box(image, args[2])).save(args[3], quality=90)
  else:
    print(__doc__, end='')
    sys.exit(1)


if __name__ == '__main__':
  main()
