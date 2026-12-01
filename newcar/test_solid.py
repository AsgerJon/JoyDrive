"""
The solids against figures worked out by hand. Run:
  python3 -B newcar/test_solid.py
"""
from __future__ import annotations

import math
import sys

import numpy as np

import solid as sd

P = np.array
FAILED = []


def near(what: str, got: float, want: float, within: float) -> None:
  """Record a miss of more than within."""
  if not abs(got - want) <= within:
    FAILED.append(f"{what}: {got:.6f}, not {want:.6f}")


def main() -> int:
  """Run every case; return how many failed."""
  x, o = P((0.1, 0.0, 0.0)), P((0.0, 0.0, 0.0))
  rod = sd.Solid(o, x, 0.02)
  pts = P(((0.05, 0.05, 0.0), (0.13, 0.0, 0.0), (0.05, 0.0, 0.0),
           (0.13, 0.05, 0.0), (0.095, 0.0, 0.0)))
  for got, want, name in zip(rod.distance(pts),
                             (0.03, 0.03, -0.02, math.hypot(0.03, 0.03),
                              -0.005),
                             ("side", "end", "middle", "rim", "inside end")):
    near(f"rod distance, {name}", got, want, 1e-12)
  tube = sd.Solid(o, x, 0.02, 0.01)
  for got, want, name in zip(
      tube.distance(P(((0.05, 0.004, 0.0), (0.05, 0.015, 0.0)))),
      (0.006, -0.005), ("in the bore", "in the wall")):
    near(f"tube distance, {name}", got, want, 1e-12)
  near("rod mass", rod.mass(), math.pi * 0.02 ** 2 * 0.1 * 7850.0, 1e-9)
  near("tube mass", tube.mass(),
       math.pi * (0.02 ** 2 - 0.01 ** 2) * 0.1 * 7850.0, 1e-9)
  ball = sd.Solid(o, o, 0.02)
  near("ball mass", ball.mass(), 4 / 3 * math.pi * 0.02 ** 3 * 7850.0, 1e-9)
  # two parallel rods 50 mm apart: the flat to flat gap is 10 mm
  beside = sd.Solid(o + (0, 0.05, 0), x + (0, 0.05, 0), 0.02)
  near("parallel rods", sd.gap(rod, beside), 0.010, 2e-4)
  # end to end, 15 mm apart, flat ends: rounded envelopes would overlap
  ahead = sd.Solid(x + (0.015, 0, 0), x + (0.115, 0, 0), 0.02)
  near("end to end", sd.gap(rod, ahead), 0.015, 2e-4)
  # crossing at right angles and 5 mm into one another
  cross = sd.Solid((0.05, -0.05, 0.025), (0.05, 0.05, 0.025), 0.01)
  near("crossing", sd.gap(rod, cross), -0.005, 6e-4)
  # a thin rod down the bore of the tube, then one poking the wall
  inside = sd.Solid((-0.05, 0.0, 0.0), (0.15, 0.0, 0.0), 0.006)
  near("rod down a bore", sd.gap(tube, inside), 0.004, 3e-4)
  poke = sd.Solid((-0.05, 0.007, 0.0), (0.15, 0.007, 0.0), 0.006)
  got = sd.gap(tube, poke)
  if not got < -0.002:
    FAILED.append(f"a rod through a tube's wall reads {got:.4f}")
  # a spare ball where two parts join hides only what is inside it
  stub = sd.Solid((0.0, 0.0, 0.0), (-0.1, 0.0, 0.0), 0.02)
  # what is left of each starts where its rim leaves the ball
  near("joined end to end", sd.gap(rod, stub, [(o, 0.03)]),
       math.sqrt(0.03 ** 2 - 0.02 ** 2), 0.003)
  got = sd.gap(rod, stub, [(o, 0.001)])
  if not got < 0.001:
    FAILED.append(f"a spare ball too small hid a contact: {got:.4f}")
  low, high = P((0.0, 0.0, 0.0)), P((0.1, 0.1, 0.1))
  near("box", sd.box_gap(sd.Solid((0.05, 0.13, 0.05), (0.05, 0.2, 0.05),
                                  0.02), low, high), 0.030, 2e-4)
  near("box edge", sd.box_gap(sd.Solid((0.12, 0.12, 0.0), (0.12, 0.12, 0.1),
                                       0.01), low, high),
       math.hypot(0.02, 0.02) - 0.01, 3e-4)
  big = sd.Solid((-0.3, 0.1, 0.1), (0.3, 0.1, 0.1), 0.02)
  got = sd.box_gap(big, low, high)
  if not got < -0.015:
    FAILED.append(f"a bar along a box's edge reads {got:.4f}")
  turn = P(((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
  gone = rod.moved(turn, P((1.0, 2.0, 3.0)))
  near("moved", float(np.linalg.norm(gone.b - (1.0, 2.1, 3.0))), 0.0, 1e-12)
  near("segment to point", sd.segment_distance(o, x, P((0.2, 0.0, 0.0)),
                                               P((0.2, 0.0, 0.0))),
       0.1, 1e-12)
  for line in FAILED:
    print("FAIL " + line)
  print(f"--- solid tests failed: {len(FAILED)}")
  return len(FAILED)


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
