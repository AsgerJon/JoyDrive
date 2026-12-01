"""
The final drive and differential: a cast aluminium case holding a spiral
bevel crown wheel and pinion and a bevel differential, with an output
flange on each side whose universal joint centres are the rear suspension's
inner points, and an input flange on its nose for the propeller shaft. Four
lugs bolt it into the frame, where it also braces the bay the half shafts
cross. Frame as in geometry.py.
"""
from __future__ import annotations

import math

import numpy as np

import geometry as geo
import kinematics as kin
import solid as sd
import ujoint

P = kin.point

AXIS_X = geo.X_REAR
AXIS_Z = float(geo.REAR["diff_flange"][2])
# the universal joint centres on the outputs, either side
FLANGE_Y = float(geo.REAR["diff_flange"][1])
# the pinion's axis runs fore and aft this far left of the middle, toward
# the propeller shaft
PINION_Y = 0.045
# crown wheel: outer radius, inner radius, width of the toothed ring
CROWN = (0.095, 0.062, 0.032)
CROWN_Y = PINION_Y - 0.028
# the output's flange, from and to, along the output from the middle; the
# inner universal joint's flange yoke bolts to it
OUTPUT_FLANGE = (0.088, 0.096)
# the case: its drum about the output axis, half length along it, wall
DRUM_R = CROWN[0] + 0.020
DRUM_HALF = 0.085
WALL = 0.006
NECK_R = 0.055
NECK_END = FLANGE_Y - 0.016
NOSE_R = 0.060
NOSE_END = AXIS_X + 0.200
INPUT_FLANGE = AXIS_X + 0.220
FLANGE_R = 0.045
# where along the output, from the middle, its bearing in the neck sits
OUTPUT_BEARING = (0.070, 0.082)

# the lugs, each bolted to a frame node of the same name
LUGS = {
  "diff_nose_high": P(AXIS_X + 0.170, PINION_Y, AXIS_Z + 0.085),
  "diff_nose_low": P(AXIS_X + 0.170, PINION_Y, AXIS_Z - 0.085),
  "diff_back_left": P(AXIS_X - 0.130, 0.065, AXIS_Z),
  "diff_back_right": P(AXIS_X - 0.130, -0.065, AXIS_Z),
}

ALUMINIUM = 2700.0
STEEL = 7850.0


def _tube_mass(radius: float, long: float, wall: float,
               density: float) -> float:
  return 2.0 * math.pi * radius * long * wall * density


def masses() -> list:
  """
  The unit's parts as (name, mass, centre), from their sizes. Bearings,
  bolts and oil are estimates and are named as such.
  """
  centre = P(AXIS_X, 0.0, AXIS_Z)
  crown = (math.pi * (CROWN[0] ** 2 - CROWN[1] ** 2) * CROWN[2] * STEEL)
  case = (_tube_mass(DRUM_R, 2 * DRUM_HALF, WALL, ALUMINIUM)
          + 2 * math.pi * DRUM_R ** 2 * WALL * ALUMINIUM
          + 2 * _tube_mass(NECK_R, NECK_END - DRUM_HALF, WALL, ALUMINIUM))
  nose = _tube_mass(NOSE_R, NOSE_END - AXIS_X - DRUM_R, WALL, ALUMINIUM)
  turning = [s for side in (1.0, -1.0) for s in output_solids(side)]
  intake = input_solids()
  return [
    ("case", case, centre),
    ("nose", nose, P((NOSE_END + AXIS_X + DRUM_R) / 2, PINION_Y, AXIS_Z)),
    ("crown wheel", crown, P(AXIS_X, CROWN_Y, AXIS_Z)),
    ("differential carrier and gears (estimate)", 4.5, centre),
    ("pinion and its shaft (estimate)", 1.8,
     P(AXIS_X + 0.130, PINION_Y, AXIS_Z)),
    ("output shafts, flanges and yokes",
     sum(s.mass() for s in turning), centre),
    ("input shaft and flange", sum(s.mass() for s in intake),
     P(INPUT_FLANGE - 0.016, PINION_Y, AXIS_Z)),
    ("bearings, bolts, lugs (estimate)", 2.6, centre),
    ("oil (estimate)", 1.0, centre - P(0.0, 0.0, 0.07)),
  ]


def total_mass() -> float:
  """The whole unit's mass, kg."""
  return float(sum(m for _, m, _ in masses()))


def mass_centre() -> np.ndarray:
  """The whole unit's centre of mass."""
  parts = masses()
  return sum(m * c for _, m, c in parts) / sum(m for _, m, _ in parts)


def input_solids() -> list:
  """The pinion's end that shows: its shaft and the input flange."""
  tip = P(INPUT_FLANGE, PINION_Y, AXIS_Z)
  back = P(1.0, 0.0, 0.0)
  return [
    sd.Solid(P(NOSE_END - 0.030, PINION_Y, AXIS_Z), tip - back * 0.016,
             0.016, look="bright", fit="diff_input"),
    sd.Solid(tip - back * 0.016, tip, FLANGE_R, look="bright"),
  ]


def case_solids() -> list:
  """
  The case's outside as it is drawn and kept clear of, with the bearings
  the shafts that show turn in.
  """
  centre = P(AXIS_X, 0.0, AXIS_Z)
  y = P(0.0, 1.0, 0.0)
  alu = {"density": ALUMINIUM, "look": "case"}
  # the drum ends at the faces of its two end plates
  drum = y * (DRUM_HALF - WALL / 2)
  out = [sd.Solid(centre - drum, centre + drum, DRUM_R, DRUM_R - WALL,
                  **alu)]
  for side in (1.0, -1.0):
    end = centre + y * side * DRUM_HALF
    out.append(sd.Solid(end - y * side * WALL / 2, end + y * side * WALL / 2,
                        DRUM_R, NECK_R - WALL, **alu))
    out.append(sd.Solid(end + y * side * WALL / 2,
                        centre + y * side * NECK_END, NECK_R,
                        NECK_R - WALL, **alu))
  out.append(sd.Solid(P(AXIS_X + DRUM_R - 0.025, PINION_Y, AXIS_Z),
                      P(NOSE_END, PINION_Y, AXIS_Z), NOSE_R, NOSE_R - WALL,
                      **alu))
  for name, lug in LUGS.items():
    root = P(lug[0], PINION_Y if "nose" in name else lug[1] * 0.8,
             AXIS_Z + (lug[2] - AXIS_Z) * 0.62)
    if "back" in name:
      root = P(AXIS_X - DRUM_R * 0.82, lug[1], AXIS_Z)
    out.append(sd.Solid(root, lug, 0.017, **alu))
    out.append(sd.Solid(lug - y * 0.022, lug + y * 0.022, 0.021, **alu))
  for side in (1.0, -1.0):
    out.append(sd.Solid(centre + y * side * OUTPUT_BEARING[0],
                        centre + y * side * OUTPUT_BEARING[1],
                        NECK_R - WALL, 0.0191, look="bright",
                        fit="diff_output_bearing"))
  out.append(sd.Solid(P(NOSE_END - 0.022, PINION_Y, AXIS_Z),
                      P(NOSE_END - 0.006, PINION_Y, AXIS_Z), NOSE_R - WALL,
                      0.0161, look="bright", fit="diff_input"))
  return out + input_solids()


def output_solids(side: float) -> list:
  """
  One side's output shaft in its bearing, held by the shoulder and collar
  either side of it, its flange, and bolted to it the inner universal
  joint's yoke with its eyes, caps and circlips. The joint's cross is
  centred where the rear suspension's inner point is.
  """
  centre = P(AXIS_X, 0.0, AXIS_Z)
  y = P(0.0, 1.0, 0.0) * side
  cross = centre + y * FLANGE_Y
  up = P(0.0, 0.0, 1.0)
  inner, outer = OUTPUT_BEARING
  flange_from, flange_to = OUTPUT_FLANGE
  held = {"look": "bright", "fit": "diff_output_bearing"}
  out = [sd.Solid(centre + y * 0.030, centre + y * (flange_from + 0.002),
                  0.019, **held)]
  for a, b in ((inner - 0.006, inner), (outer, flange_from)):
    out.append(sd.Solid(centre + y * a, centre + y * b, 0.026, 0.019,
                        **held))
  out.append(sd.Solid(centre + y * flange_from, centre + y * flange_to,
                      FLANGE_R, look="bright"))
  # the yoke's own flange, its four bolts, and the eyes
  out.append(sd.Solid(centre + y * flange_to, cross - y * 0.026, 0.030,
                      look="bright"))
  along = P(1.0, 0.0, 0.0)
  for k in range(4):
    turn = math.pi / 4.0 + math.pi / 2.0 * k
    off = (along * math.cos(turn) + up * math.sin(turn)) * 0.022
    out.append(sd.Solid(centre + off + y * flange_from,
                        centre + off + y * (FLANGE_Y - 0.026), 0.0040))
    out.append(sd.Solid(centre + off + y * (FLANGE_Y - 0.026),
                        centre + off + y * (FLANGE_Y - 0.021), 0.0062))
  return out + ujoint.yoke(cross, up, -y, "diff_flange", "y")
