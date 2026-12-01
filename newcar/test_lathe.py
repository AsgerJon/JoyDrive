"""
The turned shape against figures worked out by hand and against the plain
cylinder it must match. Run: python3 -B newcar/test_lathe.py
"""
from __future__ import annotations

import math
import sys

import numpy as np

import lathe
import solid as sd

FAILED = []


def near(what: str, got: float, want: float, within: float) -> None:
  """Record a miss of more than within."""
  if not abs(got - want) <= within:
    FAILED.append(f"{what}: {got:.9f}, not {want:.9f}")


def main() -> int:
  """Run every case; return how many failed."""
  a, b = np.array((0.1, 0.2, 0.3)), np.array((0.1, 0.25, 0.3))
  tube = sd.Solid(a, b, 0.03, 0.02)
  same = lathe.Lathe(a, b, [(0.0, 0.02), (0.05, 0.02), (0.05, 0.03),
                            (0.0, 0.03)])
  rng = np.random.default_rng(1)
  pts = a + rng.uniform(-0.05, 0.09, (4000, 3))
  near("tube distance, worst miss",
       float(np.abs(tube.distance(pts) - same.distance(pts)).max()), 0.0,
       1e-12)
  near("tube mass", same.mass(), tube.mass(), 1e-12)
  near("tube centre", float(np.linalg.norm(same.centre() - tube.centre())),
       0.0, 1e-12)
  rod = sd.Solid(a, b, 0.03)
  solid_ = lathe.Lathe(a, b, [(0.0, 0.0), (0.05, 0.0), (0.05, 0.03),
                              (0.0, 0.03)])
  near("solid rod distance, worst miss",
       float(np.abs(rod.distance(pts) - solid_.distance(pts)).max()), 0.0,
       1e-12)
  near("solid rod mass", solid_.mass(), rod.mass(), 1e-12)
  # a cone, base radius 0.04, height 0.06
  o, top = np.zeros(3), np.array((0.0, 0.0, 0.06))
  cone = lathe.Lathe(o, top, [(0.0, 0.0), (0.06, 0.0), (0.0, 0.04)])
  near("cone volume", cone.volume(), math.pi * 0.04 ** 2 * 0.06 / 3, 1e-12)
  near("cone centre, a quarter up", float(cone.centre()[2]), 0.015, 1e-12)
  far = np.array(((0.04, 0.0, 0.06), (0.0, 0.0, 0.07), (0.0, 0.0, 0.02)))
  slant = math.hypot(0.04, 0.06)
  # on the axis a third of the way up, the base is 0.02 away and the
  # slant face 0.04 x 2/3 x 0.06 / slant
  wants = (0.04 * 0.06 / slant, 0.01,
           -min(0.02, 0.04 * 2.0 / 3.0 * 0.06 / slant))
  for got, want, what in zip(cone.distance(far), wants,
                             ("beside the slant", "above the tip",
                              "inside")):
    near("cone distance, " + what, float(got), want, 1e-12)
  surf = cone.surface()
  near("cone surface points lie on it",
       float(np.abs(cone.distance(surf)).max()), 0.0, 1e-9)
  r = cone.reach()
  if not float(np.linalg.norm(surf - cone.centre(), axis=1).max()) <= r:
    FAILED.append("the cone reaches beyond its reach")
  turn = np.array(((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)))
  gone = cone.moved(turn, np.array((1.0, 2.0, 3.0)))
  near("moved cone", float(np.abs(gone.distance(far @ turn.T + (1, 2, 3))
                                  - cone.distance(far)).max()), 0.0, 1e-12)
  for line in FAILED:
    print("FAIL " + line)
  print(f"--- turned shape tests failed: {len(FAILED)}")
  return len(FAILED)


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
