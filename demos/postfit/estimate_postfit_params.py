#!/usr/bin/env python3
"""Usage: estimate_postfit_params.py [-v] points.ply mesh.ply

Print the Meshfit vertex-spring weight, as the option "-vspring v", suited to refitting
mesh.ply (e.g., a simplified PoissonRecon surface) to the oriented points of points.ply with
"Meshfit -postfit".

The weight follows the formula
  vspring = 0.297 (sigma_v/s)^2 (kappa_c*s)^-1.78,
where s is the median distance from a point to its nearest neighbor.  Both other statistics are
measured against a coarse version of mesh.ply, simplified by MeshToPm to about 7 points per vertex
with a strong weight on its normals ("-norfac 8"), whose shape is little affected by the noise:
- kappa_c*s, its curvature (the median over vertices of the mean normal change per edge length);
- sigma_v/s, the noise at the scale of a vertex of mesh.ply: at random points, the signed distance
  to the coarse mesh averaged over the max(1, round(n_p)) nearest points on the same side (n_p is
  the number of points per vertex of mesh.ply), minus its average over the 256 nearest, which
  removes the coarse mesh's own deviation from the shape.  The median (1.4826 times the median
  absolute value) ignores the heavy tail of bad regions such as misregistered seams.
Averaging over a vertex's points measures the noise that the vertex sees, including noise that is
correlated among neighboring points.  With -v, the statistics are also reported on stderr.

The constant was fitted to the visually best refits (by SSIM over six views) of simulated scans with
estimated normals (100k points, sensor noise 0.1 and misregistration 0.15 or 0.3 point spacings, and
coarser meshes with up to 7 points per vertex).  With stronger noise that erases fine detail, the
best weight is higher (up to 3 times), since then only smoothing helps.  A coarse mesh simplified
for its geometry only ("-norfac 0") follows the noise more closely and predicts the best weight
about half as accurately (mean |log2| error .48 versus .29 over the calibration scans).

Examples:
estimate_postfit_params.py -v bunny.points.ply bunny.half.ply
Meshfit -fi bunny.points.ply -mf bunny.half.ply \\
  $(estimate_postfit_params.py bunny.points.ply bunny.half.ply) -postfit -toply >bunny.postfit.ply
"""

import pathlib
import subprocess
import sys
import tempfile

import numpy as np
import scipy.spatial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import postfit_tools  # noqa: E402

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


def coarse_mesh(mesh_path, num_points):
  """Returns (positions, faces) of the mesh simplified by MeshToPm, with a strong weight on its
  normals, to about 7 points per vertex (num_points / 3.5 faces), or of the mesh itself if it is
  already that coarse."""
  mv, faces = read_ply(mesh_path)
  target = int(num_points / 3.5)
  if len(faces) > target:
    with tempfile.TemporaryDirectory() as tmp:
      out = pathlib.Path(tmp) / 'coarse.ply'
      with open(out, 'wb') as f:
        subprocess.run(
            [
                'MeshToPm',
                str(mesh_path),
                '-fit',
                '0',
                '-norfac',
                '8',
                '-nfaces',
                str(target),
                '-toply',
            ],
            stdout=f,
            stderr=subprocess.DEVNULL,
            stdin=subprocess.DEVNULL,
            check=True,
        )
      mv, faces = read_ply(out)
  return np.stack([mv['x'], mv['y'], mv['z']], 1).astype(np.float64), faces


def vertex_noise(pos, nor, tree, coarse, kv, num_queries=50_000, k_big=256, chunk=5_000):
  """Returns the median vertex-scale noise: at random points, the signed distance to the coarse mesh
  averaged over the kv nearest same-side points, minus its average over the k_big nearest.  The tree
  is a cKDTree of pos."""
  rng = np.random.default_rng(1)
  queries = rng.choice(len(pos), min(num_queries, len(pos)), replace=False)
  k = min(3 * k_big, len(pos))
  neighborhoods = []  # For each chunk of queries: (neighbor indices, same-side mask).
  for i0 in range(0, len(queries), chunk):
    q = queries[i0 : i0 + chunk]
    nb = tree.query(pos[q], k=k, workers=-1)[1].astype(np.int32)
    neighborhoods.append((nb, np.einsum('nkj,nj->nk', nor[nb], nor[q]) > 0.5))
  # The signed distance of each distinct neighbor, computed once (neighborhoods overlap).
  needed = np.zeros(len(pos), bool)
  for nb, _ in neighborhoods:
    needed[nb] = True
  idx = np.flatnonzero(needed)
  r = np.zeros(len(pos))
  r[idx] = postfit_tools.signed_distances(pos[idx], *coarse)
  values = []
  for nb, same in neighborhoods:
    count = np.cumsum(same, axis=1)
    small, big = same & (count <= kv), same & (count <= k_big)
    rn = r[nb]
    values.append(
        (rn * small).sum(1) / np.maximum(small.sum(1), 1)
        - (rn * big).sum(1) / np.maximum(big.sum(1), 1)
    )
  return float(1.4826 * np.median(np.abs(np.concatenate(values))))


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
  pos = pos.astype(np.float64)
  tree = scipy.spatial.cKDTree(pos)
  spacing = float(np.median(tree.query(pos, k=2, workers=-1)[0][:, 1]))
  n_p = len(pos) / len(mesh)
  coarse = coarse_mesh(mesh_path, len(pos))
  kappa_s = mesh_curvature(*coarse) * spacing
  sigma_v = vertex_noise(pos, nor, tree, coarse, max(1, round(n_p)))
  vspring = 0.297 * (sigma_v / spacing) ** 2 * kappa_s**-1.78
  if verbose:
    for label, value in [
        ('points', len(pos)),
        ('mesh vertices', len(mesh)),
        ('points per vertex n_p', n_p),
        ('point spacing s (median nearest-neighbor distance)', spacing),
        ('coarse mesh faces', len(coarse[1])),
        ('relative coarse-mesh curvature kappa_c*s', kappa_s),
        ('relative vertex-scale noise sigma_v/s', sigma_v / spacing),
    ]:
      print(f'# {label}: {value if isinstance(value, int) else f"{value:.4g}"}', file=sys.stderr)
  print(f'-vspring {vspring:.4g}')


if __name__ == '__main__':
  main()
