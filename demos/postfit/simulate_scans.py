#!/usr/bin/env python3
"""Usage: simulate_scans.py truth.ply out.points.ply [npts [sigma [m [seed [nviews]]]]]

Simulate merged range scans of the ground-truth mesh truth.ply, with sensor noise, rigid
misregistration, and estimated normals, and write them as the oriented points out.points.ply, with
the scan label (view index, as uint16) of each point in out.scans.npy.  The defaults (100000 points,
sigma 0.1, m 0.15, seed 1, 16 views) reproduce the simulated point sets of the postfit demo.

Each of the nviews views (directions spread evenly over the sphere by a Fibonacci lattice) is an
orthographic raster of pixel size h, chosen so that the scans total about npts points.  The truth
surface is densely sampled (20M samples); in each pixel the frontmost sample is the scanner's
point.  As in range-scan preprocessing, a pixel is discarded if its surface is more than 75 degrees
from the view direction or if it is next to a depth discontinuity (a 4-neighbor more than 3 h
deeper or shallower).  Each scan then gets Gaussian noise of sigma h along its view direction and
a random rigid motion about its centroid: a rotation vector and a translation with Gaussian
components, each contributing an expected mean-square displacement of (m h)^2 / 2, so that the
points move by m h rms.  Finally, as for real scans, each normal is estimated within its scan by a
plane fit (PCA) to the point and its 8 nearest neighbors (approximating a 3x3 neighborhood of the
range grid), oriented toward the scanner.  The points are written in scanner order (view by view,
row by row).  A model takes about 4 minutes and 4 GB of memory.

Examples:
simulate_scans.py nefertiti.truth.ply nefertiti.points.ply
simulate_scans.py washington.truth.ply washington_m0.3.points.ply 100000 0.1 0.3
"""

import pathlib
import sys

import numpy as np
import scipy.spatial
import scipy.spatial.transform

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import postfit_tools  # noqa: E402


def unit(v):
  n = np.linalg.norm(v, axis=-1, keepdims=True)
  return v / np.where(n > 0, n, 1)


def angle_weighted_normals(p, faces):
  """Returns the vertex normals of the mesh, averaging the normals of the adjacent faces weighted by
  their angles at the vertex (computed from the float32 positions, as stored in a PLY file)."""
  p = p.astype(np.float32).astype(np.float64)
  fn = unit(np.cross(p[faces[:, 1]] - p[faces[:, 0]], p[faces[:, 2]] - p[faces[:, 0]]))
  out = np.zeros_like(p)
  for k in range(3):
    a, b, c = p[faces[:, k]], p[faces[:, (k + 1) % 3]], p[faces[:, (k + 2) % 3]]
    u, w = unit(b - a), unit(c - a)
    d = np.einsum('ij,ij->i', u, w)
    s = np.linalg.norm(np.cross(u, w), axis=1)
    np.add.at(out, faces[:, k], fn * np.arctan2(s, d)[:, None])
  return unit(out)


def views(n):
  """Returns n unit view directions spread evenly over the sphere (a Fibonacci lattice)."""
  i = np.arange(n) + 0.5
  z = 1 - 2 * i / n
  phi = np.pi * (3 - np.sqrt(5)) * i
  r = np.sqrt(1 - z * z)
  return np.stack([r * np.cos(phi), r * np.sin(phi), z], 1)


def sample(p, faces, vnor, count, rng):
  """Returns (positions, normals) of count random points on the mesh, uniform over its area, with
  normals interpolated from the vertex normals."""
  a, b, c = p[faces[:, 0]], p[faces[:, 1]], p[faces[:, 2]]
  area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
  fi = rng.choice(len(faces), count, p=area / area.sum())
  s, r2 = np.sqrt(rng.random(count)), rng.random(count)
  w = np.stack([1 - s, s * (1 - r2), s * r2], 1)
  pos = np.einsum('nk,nkj->nj', w, p[faces[fi]])
  nor = np.einsum('nk,nkj->nj', w, vnor[faces[fi]])
  return pos, nor / np.linalg.norm(nor, axis=1, keepdims=True)


def scan(pos, nor, view, h, max_angle=75, max_jump=3):
  """Returns the indices of the frontmost samples per pixel, in row-major pixel order, for a view
  direction (toward the scanner), discarding pixels whose surface is more than max_angle degrees
  from the view direction and pixels next to a depth discontinuity (a 4-neighbor pixel whose depth
  differs by more than max_jump * h)."""
  up = np.array([0, 0, 1.0]) if abs(view[1]) > 0.9 else np.array([0, 1.0, 0])
  u = np.cross(up, view)
  u /= np.linalg.norm(u)
  v = np.cross(view, u)
  facing = np.flatnonzero(nor @ view > 0.05)
  q, depth = pos[facing], -(pos[facing] @ view)
  iu, iv = np.floor(q @ u / h).astype(np.int64), np.floor(q @ v / h).astype(np.int64)
  iu -= iu.min()
  iv -= iv.min()
  width = iu.max() + 1
  key = iv * width + iu
  order = np.lexsort((depth, key))  # By pixel, then by depth.
  first = order[np.concatenate([[True], key[order][1:] != key[order][:-1]])]
  # A pixel whose frontmost surface is too oblique is dropped rather than replaced by a hidden
  # surface behind it.
  keep = nor[facing[first]] @ view >= np.cos(np.radians(max_angle))
  grid = np.full((iv.max() + 3, width + 2), np.nan)  # With a margin of empty pixels.
  gv, gu = iv[first] + 1, iu[first] + 1
  grid[gv, gu] = depth[first]
  for dv, du in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
    jump = np.abs(grid[gv + dv, gu + du] - depth[first])
    keep &= ~(jump > max_jump * h)  # Empty neighbors (nan) are not discontinuities.
  return facing[first[keep]]


def estimate_normals(pos, labels, view_dirs, k=8):
  """Returns the normal of each point estimated by PCA of it and its k nearest neighbors in the same
  scan, oriented toward that scan's view direction."""
  est = np.empty_like(pos, dtype=np.float64)
  for label, view in enumerate(view_dirs):
    idx = np.flatnonzero(labels == label)
    p = pos[idx].astype(np.float64)
    _, nbr = scipy.spatial.cKDTree(p).query(p, k=k + 1)
    q = p[nbr] - p[nbr].mean(1, keepdims=True)
    _, vecs = np.linalg.eigh(np.einsum('nki,nkj->nij', q, q))
    n = vecs[:, :, 0]  # The eigenvector of the smallest eigenvalue.
    est[idx] = n * np.where(n @ view < 0, -1, 1)[:, None]
  return est


def main():
  if len(sys.argv) < 3 or sys.argv[1] == '--help':
    print(__doc__)
    sys.exit(0 if sys.argv[1:2] == ['--help'] else 2)
  truth_path, out = sys.argv[1], pathlib.Path(sys.argv[2])
  npts = int(sys.argv[3]) if len(sys.argv) > 3 else 100_000
  sigma = float(sys.argv[4]) if len(sys.argv) > 4 else 0.1
  m = float(sys.argv[5]) if len(sys.argv) > 5 else 0.15
  seed = int(sys.argv[6]) if len(sys.argv) > 6 else 1
  nviews = int(sys.argv[7]) if len(sys.argv) > 7 else 16

  rng = np.random.default_rng(seed)
  p, faces = postfit_tools.read_ply(truth_path)
  pos, nor = sample(p, faces, angle_weighted_normals(p, faces), 20_000_000, rng)
  view_dirs = views(nviews)
  # Choose h so that the scans total about npts points (each scan covers about a fifth of the area),
  # then refine it from the actual counts.
  area = np.linalg.norm(
      np.cross(p[faces[:, 1]] - p[faces[:, 0]], p[faces[:, 2]] - p[faces[:, 0]]), axis=1
  )
  h = np.sqrt(area.sum() / 2 * nviews / 5 / npts)
  for _ in range(3):
    counts = [len(scan(pos, nor, view, h)) for view in view_dirs]
    h *= np.sqrt(sum(counts) / npts)

  scans = []
  for view in view_dirs:
    i = scan(pos, nor, view, h)
    q = pos[i] + rng.normal(0, sigma * h, len(i))[:, None] * view
    if m:
      c = q.mean(0)
      r_rms = np.sqrt(np.mean(np.sum((q - c) ** 2, 1)))
      # A rotation vector w with N(0, sr^2) components moves a point at distance r by |w x r|, whose
      # mean square is 2 sr^2 r^2; a translation with N(0, st^2) components has mean square 3 st^2.
      rot = scipy.spatial.transform.Rotation.from_rotvec(rng.normal(0, m * h / (2 * r_rms), 3))
      q = rot.apply(q - c) + c + rng.normal(0, m * h / np.sqrt(6), 3)
    scans.append(q)
  q = np.concatenate(scans).astype(np.float32)
  labels = np.concatenate([np.full(len(s), k, np.uint16) for k, s in enumerate(scans)])
  nq = estimate_normals(q, labels, view_dirs).astype(np.float32)

  header = (
      'ply\nformat binary_little_endian 1.0\n'
      f'comment simulate_scans.py {pathlib.Path(truth_path).name} {out.name} {npts} {sigma} {m}'
      f' {seed} {nviews}: h = {h:.6g}\n'
      f'element vertex {len(q)}\nproperty float x\nproperty float y\nproperty float z\n'
      'property float nx\nproperty float ny\nproperty float nz\nend_header\n'
  )
  with open(out, 'wb') as f:
    f.write(header.encode())
    f.write(np.concatenate([q, nq], 1).astype('<f4').tobytes())
  np.save(
      out.parent / (out.name.removesuffix('.ply').removesuffix('.points') + '.scans.npy'), labels
  )
  print(f'{out.name}: {len(q)} points, h {h:.6g}, per view {[len(s) for s in scans]}')


if __name__ == '__main__':
  main()
