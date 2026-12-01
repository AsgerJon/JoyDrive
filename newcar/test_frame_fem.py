"""
The frame stiffness against textbook cases. Run:
  python3 -B newcar/test_frame_fem.py
"""
from __future__ import annotations

import sys

import numpy as np

import frame_fem as fem

ALL = (0, 1, 2, 3, 4, 5)


def _expect(what: str, got: float, want: float, within: float = 1e-6) -> int:
  ok = abs(got - want) <= within * abs(want)
  print(f"{'ok ' if ok else 'BAD'} {what}: {got:.6e}, expected {want:.6e}")
  return 0 if ok else 1


def main() -> int:
  """Run every case; return how many failed."""
  bad = 0
  section = fem.tube(0.025, 0.0012)
  area, second, polar, young, shear = section
  long = 0.8
  # a cantilever along a slanting line, so that every axis is mixed
  x = np.array((0.48, 0.36, 0.8))
  y = np.array((-0.6, 0.8, 0.0))
  z = np.cross(x, y)
  nodes = [np.zeros(3), long * x]
  beam = [(0, 1, section)]
  for name, way in (("y", y), ("z", z)):
    moved = fem.solve(nodes, beam, {0: ALL}, {1: tuple(100.0 * way)})
    bad += _expect(f"cantilever tip, load along {name}", moved[1][:3] @ way,
                   100.0 * long ** 3 / (3 * young * second))
    # the end turns about the axis that carries it toward the load
    bad += _expect(f"cantilever tip slope, load along {name}",
                   moved[1][3:] @ np.cross(x, way),
                   100.0 * long ** 2 / (2 * young * second))
  moved = fem.solve(nodes, beam, {0: ALL}, {1: tuple(1000.0 * x)})
  bad += _expect("bar stretched", moved[1][:3] @ x,
                 1000.0 * long / (young * area))
  moved = fem.solve(nodes, beam, {0: ALL},
                    {1: (0, 0, 0) + tuple(50.0 * x)})
  bad += _expect("tube twisted", moved[1][3:] @ x,
                 50.0 * long / (shear * polar))
  # two members in a line behave as one twice as long
  nodes = [np.zeros(3), long * x, 2 * long * x]
  moved = fem.solve(nodes, [(0, 1, section), (1, 2, section)], {0: ALL},
                    {2: tuple(100.0 * y)})
  bad += _expect("two members as one cantilever", moved[2][:3] @ y,
                 100.0 * (2 * long) ** 3 / (3 * young * second))
  # a square held at two corners and pushed: with a diagonal it carries the
  # load by stretching, far stiffer than without
  square = [np.array(p, float) for p in
            ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1))]
  rim = [(i, (i + 1) % 4, section) for i in range(4)]
  hold = {0: ALL, 1: ALL}
  push = {3: (100.0, 0, 0)}
  open_ = fem.solve(square, rim, hold, push)[3][0]
  braced = rim + [(0, 2, section)]
  moved = fem.solve(square, braced, hold, push)
  if moved[3][0] < open_ / 20.0:
    print(f"ok  a diagonal makes a square {open_ / moved[3][0]:.0f} times "
          "stiffer")
  else:
    print("BAD a diagonal should stiffen a square greatly")
    bad += 1
  shares = fem.energy_shares(square, braced, moved)
  axial = sum(a for a, _ in shares)
  rest = sum(r for _, r in shares)
  if axial / (axial + rest) > 0.95:
    print(f"ok  and it works by stretching: {axial / (axial + rest):.3f}")
  else:
    print("BAD the braced square should work by stretching")
    bad += 1
  work = 0.5 * 100.0 * moved[3][0]
  bad += _expect("the energy in the members is the work of the load",
                 axial + rest, work, 1e-8)
  try:
    fem.solve([np.zeros(3), long * x], beam, {0: (0, 1, 2)},
              {1: tuple(y)})
    print("BAD a member free to swing was accepted")
    bad += 1
  except ValueError:
    print("ok  a member free to swing is refused")
  print(f"--- problems: {bad}")
  return bad


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
