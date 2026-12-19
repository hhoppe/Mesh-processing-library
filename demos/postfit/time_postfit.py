#!/usr/bin/env python3
"""Usage: time_postfit.py [data_dir [out_dir [model...]]]

Time the five steps of the postfit pipeline (see README.md) for each model (default: all six), one
step at a time, and print the rows of the table "Run times" of README.md.  The input files are those
of the release, as downloaded into data_dir (default: data/ next to this script) by
run_postfit_all.sh, and the intermediate files are written into out_dir (default: results/timing/
next to this script).  Step 1 runs PoissonRecon (and SurfaceTrimmer for the eagle), found in the
PATH (under WSL, possibly as Windows executables), with the arguments of README.md; as in the README
example, the later steps continue from the PoissonRecon mesh of the release rather than from that
output.  The other executables are those of this library, found in the PATH.

Examples:
time_postfit.py
time_postfit.py data results/timing nefertiti bunny
"""

import os
import pathlib
import shutil
import subprocess
import sys
import time

POISSON_ARGS = {
    'nefertiti': '--depth 10 --degree 2 --samplesPerNode 1 --pointWeight 1',
    'washington': '--depth 10 --degree 2 --samplesPerNode 1 --pointWeight 1',
    'fangyilid': '--depth 10 --degree 2 --samplesPerNode 1 --pointWeight 1',
    'bunny': '--depth 10 --pointWeight 0',
    'eagle': '--depth 10 --density',
    'torso': '--depth 11 --degree 2 --samplesPerNode 5 --pointWeight 1 --confidence',
}


def program(name):
  """Returns the path of the first executable name or name.exe in the PATH."""
  for directory in os.environ['PATH'].split(os.pathsep):
    for candidate in [name, f'{name}.exe']:
      if path := shutil.which(candidate, path=directory):
        return path
  sys.exit(f'Cannot find {name} in the PATH.')


def native(exe, path):
  """Returns the path as the executable expects it (a Windows path for a Windows executable under
  WSL)."""
  if exe.endswith('.exe') and sys.platform == 'linux':
    return subprocess.run(
        ['wslpath', '-m', str(path)], capture_output=True, text=True, check=True
    ).stdout.strip()
  return pathlib.Path(path).as_posix()


def count(path, element):
  """Returns the count of the element (vertex or face) in the header of a PLY file."""
  with open(path, 'rb') as f:
    header = f.read(8000).decode('latin-1')
  return int(next(l.split()[2] for l in header.splitlines() if l.startswith(f'element {element} ')))


def timed(args, out=None):
  """Runs the command, with stdout written to the file out (if any), and returns its wall-clock
  time."""
  start = time.perf_counter()
  with open(out or os.devnull, 'wb') as f:
    subprocess.run(args, stdout=f, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL, check=True)
  return time.perf_counter() - start


def size(n):
  return f'{n / 1e6:.3g}M' if n >= 1e6 else f'{round(n / 1e3)}k'


def seconds(t):
  return f'{t:.0f}' if t >= 10 else f'{t:.1f}'


def main():
  sys.stdout.reconfigure(newline='\n')
  if sys.argv[1:2] == ['--help']:
    print(__doc__)
    return
  here = pathlib.Path(__file__).resolve().parent
  data = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else here / 'data'
  out = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else here / 'results' / 'timing'
  models = sys.argv[3:] or list(POISSON_ARGS)
  out.mkdir(parents=True, exist_ok=True)
  python = sys.executable
  poisson_recon, meshtopm, meshfit = (
      program('PoissonRecon'),
      program('MeshToPm'),
      program('Meshfit'),
  )

  print(
      '| Model | Points | Faces | 1. PoissonRecon | 2. MeshToPm | 3. Estimate | 4. Meshfit'
      ' | 5. MeshToPm | Total |'
  )
  print('| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |')
  for model in models:
    points, poisson = data / f'{model}.points.ply', data / f'{model}.poisson.ply'
    half, postfit = out / f'{model}.half.ply', out / f'{model}.postfit.ply'
    raw = out / f'{model}.poisson.raw.ply'
    io = lambda path: native(poisson_recon, path)  # noqa: E731
    t = [timed([poisson_recon, '--in', io(points), '--out', io(raw), *POISSON_ARGS[model].split()])]
    if model == 'eagle':
      trimmer = program('SurfaceTrimmer')
      trimmed = native(trimmer, out / f'{model}.poisson.trimmed.ply')
      t[0] += timed([trimmer, '--in', native(trimmer, raw), '--trim', '7', '--out', trimmed])
    nfaces = count(poisson, 'face')
    t.append(
        timed(
            [meshtopm, poisson, '-trishapeafac', '10', '-nfaces', str(nfaces // 2), '-toply'], half
        )
    )
    start = time.perf_counter()
    estimate = here / 'estimate_postfit_params.py'
    params = subprocess.run(
        [python, estimate, points, half],
        capture_output=True,
        text=True,
        check=True,
        stdin=subprocess.DEVNULL,
    ).stdout.split()
    t.append(time.perf_counter() - start)
    t.append(timed([meshfit, '-fi', points, '-mf', half, *params, '-postfit', '-toply'], postfit))
    simplified = out / f'{model}.simplified.ply'
    t.append(timed([meshtopm, postfit, '-fit', '1', '-maxqemdist', '6e-5', '-toply'], simplified))
    cells = [model, size(count(points, 'vertex')), size(nfaces), *map(seconds, t), seconds(sum(t))]
    print(f'| {" | ".join(cells)} |', flush=True)


if __name__ == '__main__':
  main()
