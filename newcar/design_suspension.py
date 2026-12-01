"""
Fit the few suspension numbers that are marked FIT in geometry.py. Front:
the rack's end, for the least self steering over the travel. Rear: the
strut's top, the height of the differential's output and the radius arm's
frame joint, for little self steering, a roll centre near REAR_ROLL that
stays put, and no outward lean in bump. Run:
  python3 -B newcar/design_suspension.py
"""
from __future__ import annotations

import sys
from typing import Callable, Dict, List, Tuple

import numpy as np

import geometry as geo
import kinematics as kin

# the rear roll centre aimed at, higher than the front's
REAR_ROLL = 0.115
RISES = np.linspace(-geo.TRAVEL, geo.TRAVEL, 7)


def nelder_mead(cost: Callable, start: np.ndarray, step: float,
                rounds: int) -> np.ndarray:
  """The smallest cost found by a simplex search from start."""
  pts = [start] + [start + step * np.eye(start.size)[i]
                   for i in range(start.size)]
  val = [cost(p) for p in pts]
  for _ in range(rounds):
    order = np.argsort(val)
    pts, val = [pts[i] for i in order], [val[i] for i in order]
    middle = np.mean(pts[:-1], axis=0)
    flip = 2.0 * middle - pts[-1]
    got = cost(flip)
    if got < val[0]:
      far = 3.0 * middle - 2.0 * pts[-1]
      farther = cost(far)
      pts[-1], val[-1] = (far, farther) if farther < got else (flip, got)
    elif got < val[-2]:
      pts[-1], val[-1] = flip, got
    else:
      half = 0.5 * (middle + pts[-1])
      near = cost(half)
      if near < val[-1]:
        pts[-1], val[-1] = half, near
      else:
        pts = [pts[0]] + [0.5 * (pts[0] + p) for p in pts[1:]]
        val = [val[0]] + [cost(p) for p in pts[1:]]
  return pts[int(np.argmin(val))]


Moves = List[Tuple[str, int]]
PAIRS = {"arm_pins": ("arm_in", "arm_out")}


def _with(base: Dict[str, np.ndarray], moves: Moves,
          values: np.ndarray) -> Dict[str, np.ndarray]:
  p = {k: v.copy() for k, v in base.items()}
  for (name, axis), value in zip(moves, values):
    for each in PAIRS.get(name, (name,)):
      p[each][axis] = value
  return p


FRONT_MOVES: Moves = [("rack_end", 1), ("rack_end", 2)]
# "arm_pins" moves both of the radius arm's pins on the carrier together
REAR_MOVES: Moves = [("strut_top", 1), ("diff_flange", 2),
                     ("arm_frame", 1), ("arm_frame", 2), ("arm_pins", 2),
                     ("strut_foot", 1), ("arm_pins", 0)]
# the least and most each may be, metres: the strut within its tower and the
# wheel, the half shaft near level, the arm's joint within the frame's rails
# and its pins within the hub carrier
REAR_LEAST = np.array((0.405, 0.335, 0.300, 0.230, 0.215, 0.490,
                       geo.X_REAR + 0.050))
REAR_MOST = np.array((0.505, 0.362, 0.385, 0.340, 0.300, 0.530,
                      geo.X_REAR + 0.180))
# toe in as the rear wheel rises 50 mm, degrees: slightly in, so that the
# loaded outer wheel in a corner steers into it, which steadies the tail.
# In droop it may toe out, which does the same on the inner wheel
REAR_TOE_AT_50 = 0.05
TOE_RISES = np.array((-0.050, -0.025, 0.025, 0.050, 0.070))
# the roll centre may move sideways this far for each degree of roll
ACROSS_MOST = 0.045


def front_cost(values: np.ndarray) -> float:
  """Self steering over the travel, degrees squared."""
  p = _with(geo.FRONT, FRONT_MOVES, values)
  try:
    got = kin.sweep(geo.front_links(p), geo.WHEEL_FRONT, RISES)
  except (ValueError, np.linalg.LinAlgError):
    return 1.0e9
  return float(sum(g["toe"] ** 2 for g in got))


def rear_cost(values: np.ndarray) -> float:
  """
  Toe against its aim, the roll centre's height, wander and sideways
  movement in roll, and outward lean in bump.
  """
  over = np.maximum(values - REAR_MOST, 0.0) + np.maximum(
    REAR_LEAST - values, 0.0)
  p = _with(geo.REAR, REAR_MOVES, values)
  links = geo.rear_links(p)
  try:
    got = kin.sweep(links, geo.WHEEL_REAR, RISES)
    steer = kin.sweep(links, geo.WHEEL_REAR, TOE_RISES)
    rolled = kin.in_roll(links, geo.WHEEL_REAR, geo.WHEEL_REAR[2], 2.0)
  except (ValueError, np.linalg.LinAlgError):
    return 1.0e9
  rest = got[len(got) // 2]
  wander = np.ptp([g["roll_centre"] for g in got])
  outward = sum(max(g["camber"], 0.0) for g in got if g["rise"] > 0.0)
  at = {round(1000 * g["rise"]): g["toe"] for g in steer}
  toe = (((at[50] - REAR_TOE_AT_50) / 0.015) ** 2
         + ((at[25] - REAR_TOE_AT_50 / 2) / 0.015) ** 2
         + (at[70] / 0.10) ** 2
         # in droop: out is welcome, in is not, and not too far out
         + sum((max(at[k], 0.0) / 0.02) ** 2
               + (max(-at[k] - 0.30, 0.0) / 0.02) ** 2 for k in (-50, -25)))
  across = abs(rolled["roll_centre_across"]) / 2.0
  if not np.isfinite(across):
    return 1.0e9
  return float(toe + ((rest["roll_centre"] - REAR_ROLL) / 0.010) ** 2
               + (wander / 0.100) ** 2 + 100.0 * outward ** 2
               + (max(across - ACROSS_MOST, 0.0) / 0.003) ** 2
               + 1.0e6 * float(over @ over))


def main() -> None:
  """Fit both ends and print the numbers for geometry.py."""
  only = sys.argv[1:] or ["front", "rear"]
  for name, cost, moves, base in (
      ("front", front_cost, FRONT_MOVES, geo.FRONT),
      ("rear", rear_cost, REAR_MOVES, geo.REAR)):
    if name not in only:
      continue
    start = np.array([base[PAIRS.get(n, (n,))[0]][a] for n, a in moves])
    best = start
    for step, rounds in ((0.02, 220), (0.008, 160), (0.003, 140),
                         (0.012, 160)):
      best = nelder_mead(cost, best, step, rounds)
    print(f"{name}: cost {cost(start):.3f} -> {cost(best):.3f}")
    for (point, axis), value in zip(moves, best):
      first = base[PAIRS.get(point, (point,))[0]][axis]
      print(f"  FIT {point}.{'xyz'[axis]} = {value:.4f}  "
            f"(started {first:.4f})")


if __name__ == "__main__":
  main()
