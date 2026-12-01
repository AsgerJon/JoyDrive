"""
The front anti roll bar: a torsion spring between two arms. Why it is there:
the rear roll centre stands well above the front one, so on its springs
alone the front axle takes too little of the load moved across in a corner,
and the tail would give way first. A bar stiffens the front in roll without
stiffening either end over bumps.

The bar also bends: its arms' drop links pull just outboard of its
bearings. What the bar does at the wheels counts its twist, the bending of
its overhangs and the bending of its arms. Frame as in geometry.py.
"""
from __future__ import annotations

import math
from typing import Dict, List

import numpy as np

import frame as frm
import geometry as geo
import kinematics as kin
import solid as sd
from part import Part

P = kin.point
# the bar's spring steel: shear and Young's moduli, pascals
SHEAR = 79.3e9
YOUNG = 206.0e9
BAR_R = frm.ARB_BAR_R
# the arm's holes for the drop link, distances from the bar, and which is
# used
HOLES = (0.158, 0.146, 0.134)
HOLE = 1
LUG = geo.ARB["lug"]
BAR = geo.ARB["bar"]
# the arm's offset beside its drop link, outboard, and its own radius
BESIDE = 0.021
ARM_R = 0.0085
BOSS_R, BOSS_HALF = 0.0150, 0.008
END_R = 0.0105
# the collars either side of each bearing: how far from its middle they
# begin, how long they are and their radius
COLLAR = (0.0145, 0.006, 0.012)


def length_in_twist() -> float:
  """The bar's length between its arms."""
  return 2.0 * (float(BAR[1]) + BESIDE)


def spring_rate() -> float:
  """The bar's own stiffness in twist, Nm a radian: G J / length."""
  return SHEAR * math.pi * (2.0 * BAR_R) ** 4 / 32.0 / length_in_twist()


def spans() -> tuple:
  """
  From the middle to a bearing, and from the bearing out to where the drop
  link pulls.
  """
  bearing = float(geo.ARB["bearing"][1])
  return bearing, float(BAR[1]) - bearing


def give(hole: int = HOLE) -> Dict[str, float]:
  """
  How far the two arm ends move apart, up and down, for each newton the
  drop links pull with, opposite ways: from the bar's twist, from the
  bending of its overhangs, and from the bending of its arms.
  """
  arm = HOLES[hole]
  half, over = spans()
  second = math.pi * BAR_R ** 4 / 4.0
  arm_second = math.pi * ARM_R ** 4 / 4.0
  return {
    "twist": arm ** 2 / spring_rate(),
    "bending": 2.0 * over ** 2 * (half + over) / (3.0 * YOUNG * second),
    "arms": 2.0 * arm ** 3 / (3.0 * YOUNG * arm_second),
  }


def roll_stiffness(ratio: float, hole: int = HOLE) -> float:
  """
  What the bar adds to the front's roll stiffness, Nm a radian, when the
  drop link's lug moves ratio for each metre the wheel does.
  """
  return (ratio * geo.TRACK_FRONT) ** 2 / sum(give(hole).values())


def pull(twist: float, hole: int = HOLE) -> float:
  """
  The drop links' force when the lugs would turn the two arms twist radians
  apart, were everything rigid.
  """
  return HOLES[hole] * twist / sum(give(hole).values())


def stress(twist: float, hole: int = HOLE) -> Dict[str, float]:
  """
  The bar's stresses at its bearings, pascals: shear from its twist,
  bending from the overhang, and von Mises' sum of the two.
  """
  force = abs(pull(twist, hole))
  section = math.pi * (2.0 * BAR_R) ** 3
  shear = 16.0 * force * HOLES[hole] / section
  bend = 32.0 * force * spans()[1] / section
  return {"shear": shear, "bending": bend,
          "together": math.sqrt(bend ** 2 + 3.0 * shear ** 2)}


def end_of_arm(angle: float, hole: int, side: float) -> np.ndarray:
  """Where an arm holds its drop link, the arm raised by angle."""
  arm = HOLES[hole]
  return P(BAR[0] - arm * math.cos(angle), side * BAR[1],
           BAR[2] + arm * math.sin(angle))


def arm_angle(lug: np.ndarray, hole: int, side: float) -> float:
  """
  The arm's angle with the lug at lug: the one that leaves the drop link
  its length. A link to another hole than the middle is set to length with
  the car standing, so that the bar is not twisted as it stands.
  """
  rest = end_of_arm(0.0, hole, side) - LUG * np.array((1.0, side, 1.0))
  long = float(np.linalg.norm(rest))
  angle = 0.0
  for _ in range(60):
    miss = np.linalg.norm(end_of_arm(angle, hole, side) - lug) - long
    if abs(miss) < 1.0e-12:
      return angle
    step = 1.0e-7
    slope = (np.linalg.norm(end_of_arm(angle + step, hole, side) - lug)
             - long - miss) / step
    angle -= miss / slope
  raise ValueError("the drop link cannot reach its arm")


def bar_solids() -> List[sd.Solid]:
  """The bar through its arms' bosses, with a collar each side of each
  bearing that keeps it from sliding."""
  across = P(0.0, 1.0, 0.0)
  middle = P(BAR[0], 0.0, BAR[2])
  half = float(BAR[1]) + BESIDE + BOSS_HALF
  out = [sd.Solid(middle - across * half, middle + across * half, BAR_R,
                  look="bright", fit=("arb_clamp", "arb_bearing"))]
  start, long, radius = COLLAR
  for side in (1.0, -1.0):
    centre = middle + across * side * spans()[0]
    for way in (1.0, -1.0):
      out.append(sd.Solid(centre + across * way * start,
                          centre + across * way * (start + long), radius,
                          BAR_R, look="bright", fit="arb_bearing"))
  return out


def pose(lug_left: np.ndarray, lug_right: np.ndarray, hole: int = HOLE
         ) -> Dict[str, object]:
  """
  The bar, arms and links with the lugs where the lower arms carry them,
  drawn unbent. The twist is the left arm's angle less the right's.
  """
  parts: List[Part] = [Part("arb_bar", "", bar_solids())]
  angles: Dict[str, float] = {}
  joints: Dict[str, np.ndarray] = {}
  across = P(0.0, 1.0, 0.0)
  for tag, side, lug in (("L", 1.0, lug_left), ("R", -1.0, lug_right)):
    angle = arm_angle(lug, hole, side)
    angles[tag] = angle
    end = end_of_arm(angle, hole, side)
    out = across * side * BESIDE
    hub = P(BAR[0], side * BAR[1], BAR[2])
    way = (end - hub) / np.linalg.norm(end - hub)
    parts.append(Part("arb_arm", tag, [
      sd.Solid(hub + out - across * BOSS_HALF,
               hub + out + across * BOSS_HALF, BOSS_R, BAR_R,
               fit="arb_clamp"),
      sd.Solid(hub + out + way * 0.012, end + out, ARM_R),
      sd.Solid(end - across * side * 0.010, end + out, 0.0045,
               fit="arb_end"),
    ]))
    link = (end - lug) / np.linalg.norm(end - lug)
    parts.append(Part("arb_link", tag, [
      sd.Solid(lug, lug, END_R, look="socket", fit="arb_lug"),
      sd.Solid(lug + link * 0.008, end - link * 0.008, 0.0055),
      sd.Solid(end, end, END_R, look="socket", fit="arb_end"),
    ]))
    joints["arb_end_" + tag] = end
  twist = angles["L"] - angles["R"]
  return {"parts": parts, "angles": angles, "joints": joints,
          "twist": float(twist),
          "torque": float(pull(twist, hole) * HOLES[hole])}
