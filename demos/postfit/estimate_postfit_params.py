#!/usr/bin/env python3
"""Usage: estimate_postfit_params.py [-v] points.ply mesh.ply

Print the Meshfit spring weights, as the options "-vspring v -nspring n", suited to refitting
mesh.ply (e.g., a simplified PoissonRecon surface) to the oriented points of points.ply with
"Meshfit -postfit".

The spring weights follow the formula
  vspring = 0.608 (sigma/s)^2.00 (kappa*s)^-1.78 / n_p,   nspring = 0,
where s is the median distance from a point to its nearest neighbor, sigma/s estimates the noise
(from the offsets of the 3 nearest neighbors of each point along its normal), kappa*s estimates the
curvature of mesh.ply (the median over vertices of the mean normal change per edge length), and n_p
is the number of points per mesh vertex.  With -v, these statistics are also reported on stderr.

The form of the vspring formula was fitted to the most accurate refits of simulated point sets of
known surfaces (noise up to 0.8 point spacing, 50k to 400k points, simplification factors 1 to 4).
With normals estimated from the points (as in real scans) rather than exact, normal springs do not
help, and the visually best refits of simulated scans (by SSIM) have about 4 times its vspring.

Examples:
estimate_postfit_params.py -v bunny.points.ply bunny.half.ply
Meshfit -fi bunny.points.ply -mf bunny.half.ply \\
  $(estimate_postfit_params.py bunny.points.ply bunny.half.ply) -postfit -toply >bunny.postfit.ply
"""

import sys

import numpy as np
import scipy.spatial

PLY_TYPES = {
    'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1', 'short': 'i2', 'int16': 'i2',
    'ushort': 'u2', 'uint16': 'u2', 'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8',
}  # fmt: skip


def read_ply(path):
  """Returns (vertex fields as a dict of arrays, faces as an int array (or None)) of a binary PLY
  file whose faces, if any, are triangles."""
  with open(path, 'rb') as f:
    data = f.read()
  end = data.index(b'end_header\n') + len(b'end_header\n')
  header = data[:end].decode('latin-1').splitlines()
  if 'format binary_little_endian 1.0' in header:
    endian = '<'
  elif 'format binary_big_endian 1.0' in header:
    endian = '>'
  else:
    sys.exit(f'{path}: only binary PLY is supported')
  elements = []  # (name, count, [(property, dtype) or (property, (count dtype, index dtype))]).
  for line in header:
    words = line.split()
    if words[:1] == ['element']:
      elements.append((words[1], int(words[2]), []))
    elif words[:1] == ['property']:
      if words[1] == 'list':
        elements[-1][2].append((words[4], (PLY_TYPES[words[2]], PLY_TYPES[words[3]])))
      else:
        elements[-1][2].append((words[2], PLY_TYPES[words[1]]))
  offset, vertices, faces = end, None, None
  for name, count, properties in elements:
    if any(isinstance(t, tuple) for _, t in properties):
      ((prop, (count_type, index_type)),) = properties  # A single list property, as for faces.
      dtype = np.dtype([('n', endian + count_type), ('i', endian + index_type, 3)])
      records = np.frombuffer(data, dtype, count, offset)
      if np.any(records['n'] != 3):
        sys.exit(f'{path}: only triangle faces are supported')
      faces = records['i'].astype(np.int64)
    else:
      dtype = np.dtype([(prop, endian + t) for prop, t in properties])
      records = np.frombuffer(data, dtype, count, offset)
      if name == 'vertex':
        vertices = {prop: records[prop].astype(np.float64) for prop, _ in properties}
    offset += dtype.itemsize * count
  return vertices, faces


def unit(v):
  n = np.linalg.norm(v, axis=-1, keepdims=True)
  return v / np.where(n > 0, n, 1)


def noise_relative(pos, nor, k=3):
  """Returns (sigma/s, s): the noise estimated from the offsets of the k nearest neighbors of each
  point along its normal (a robust rms, 1.4826 times the median absolute offset, divided by sqrt 2
  since both points are noisy), relative to the median nearest-neighbor spacing s."""
  d, nb = scipy.spatial.cKDTree(pos).query(pos, k=k + 1)
  offsets = np.einsum('nkj,nj->nk', pos[nb[:, 1:]] - pos[:, None, :], nor)
  spacing = float(np.median(d[:, 1]))
  sigma = 1.4826 * np.median(np.abs(offsets)) / np.sqrt(2)
  return sigma / spacing, spacing


def mesh_curvature(p, faces):
  """Returns the median over vertices of the mean, over the vertex's edges, of the change of the
  (angle-weighted) vertex normal per edge length."""
  p = p.astype(np.float32).astype(np.float64)
  fn = unit(np.cross(p[faces[:, 1]] - p[faces[:, 0]], p[faces[:, 2]] - p[faces[:, 0]]))
  n = np.zeros_like(p)
  for k in range(3):
    a, b, c = p[faces[:, k]], p[faces[:, (k + 1) % 3]], p[faces[:, (k + 2) % 3]]
    u, w = unit(b - a), unit(c - a)
    angle = np.arctan2(np.linalg.norm(np.cross(u, w), axis=1), np.einsum('ij,ij->i', u, w))
    np.add.at(n, faces[:, k], fn * angle[:, None])
  n = unit(n)
  e = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
  k_edge = np.linalg.norm(n[e[:, 0]] - n[e[:, 1]], axis=1) / np.maximum(
      np.linalg.norm(p[e[:, 0]] - p[e[:, 1]], axis=1), 1e-30
  )
  total, count = np.zeros(len(p)), np.zeros(len(p))
  for k in (0, 1):
    np.add.at(total, e[:, k], k_edge)
    np.add.at(count, e[:, k], 1)
  return float(np.median(total / np.maximum(count, 1)))


def main():
  sys.stdout.reconfigure(newline='\n')  # Write LF line endings, also from Windows-native Python.
  sys.stderr.reconfigure(newline='\n')
  args = sys.argv[1:]
  if args[:1] == ['--help'] or len(args) not in (2, 3):
    print(__doc__, end='')
    sys.exit(0 if args[:1] == ['--help'] else 1)
  verbose = args[0] == '-v'
  points_path, mesh_path = args[-2:]
  v, _ = read_ply(points_path)
  if not all(c in v for c in ('nx', 'ny', 'nz')):
    sys.exit(f'{points_path}: the points must have normals (nx, ny, nz)')
  pos = np.stack([v['x'], v['y'], v['z']], 1)
  nor = unit(np.stack([v['nx'], v['ny'], v['nz']], 1))
  mv, faces = read_ply(mesh_path)
  if faces is None:
    sys.exit(f'{mesh_path}: no faces')
  mesh = np.stack([mv['x'], mv['y'], mv['z']], 1)
  sigma_rel, spacing = noise_relative(pos, nor)
  kappa_s = mesh_curvature(mesh, faces) * spacing
  n_p = len(pos) / len(mesh)
  vspring = 0.608 * sigma_rel**2.0 * kappa_s**-1.78 / n_p
  nspring = 0.0
  if verbose:
    for label, value in [
        ('points', len(pos)),
        ('mesh vertices', len(mesh)),
        ('point spacing s (median nearest-neighbor distance)', spacing),
        ('point noise sigma (along the normals)', sigma_rel * spacing),
        ('relative noise sigma/s', sigma_rel),
        ('relative mesh curvature kappa*s', kappa_s),
        ('points per vertex n_p', n_p),
    ]:
      print(f'# {label}: {value if isinstance(value, int) else f"{value:.4g}"}', file=sys.stderr)
  print(f'-vspring {vspring:.4g} -nspring {nspring:.4g}')


if __name__ == '__main__':
  main()
