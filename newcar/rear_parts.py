"""
The rear corner, left side, posed, built as it would be made.

The hub carrier is a casting: the housing of the axle's two tapered roller
bearings, with the rib between them that their cups seat against and a seal
at each end; the split clamp round the foot of the strut tube, drawn up by
two pinch bolts; two lugs for the brake caliper; and a bracket that carries
the radius arm on two clevises, each a bolt in double shear through the
arm's bush.

The axle runs in the bearings, set back to back: the inboard cone against
the shoulder of the yoke that is forged on its inner end, the outboard one
pressed on by the hub, which slides onto the axle's spline and is drawn up
by a washer and a split pinned castle nut. Their preload holds both. The
hub carries the disc's four bolts and the wheel's four M12 studs with their
nuts (108 mm circle).

At each end of the half shaft, which is fixed in length, a universal joint:
a yoke splined onto the shaft and pinned, through the shaft's waist, so it
cannot slide, a cross, four needle caps and circlips.

Holes are not drawn: a bolt shares room with each part it passes through,
named "through:...". Frame as in geometry.py; fits and bodies as in
front_parts.py.
"""
from __future__ import annotations

import math
from typing import Dict, List

import numpy as np

import bearing
import front_parts as front
import geometry as geo
import kinematics as kin
import lathe
import package as pkg
import solid as sd
import springs
import ujoint
from part import Part

P = kin.point
R = geo.REAR
X, Y, Z = P(1.0, 0.0, 0.0), P(0.0, 1.0, 0.0), P(0.0, 0.0, 1.0)
WZ = float(geo.WHEEL_REAR[2])
WY = float(geo.WHEEL_REAR[1])
AXLE = P(geo.X_REAR, 0.0, WZ)
CROSS_Y = float(R["hub_joint"][1])

# the bearings: the type, and where along the axle each cone's back face is,
# the inboard one against the yoke's shoulder, the outboard against the hub
BEARING = bearing.TaperBearing("32006 X")
INNER_BACK, OUTER_BACK = 0.556, 0.629
SEAT_R = BEARING.outside / 2.0
SHAFT_R = BEARING.bore / 2.0
# the housing: from, to, its skin and the rib's bore between the cups
HOUSING = (0.5525, 0.632)
HOUSING_R, RIB_R = 0.040, 0.0245
# the land the inboard seal runs on, outside the yoke's arms
LAND_R = 0.0254
# the wheel's face against the hub flange
WHEEL_FACE = 0.650
STUD_CIRCLE, STUD_R, STUDS = 0.054, 0.006, 4
DISC_CIRCLE = 0.0625

# the strut: its tube from the foot, its rod from the top bearing
TUBE_R, TUBE_BORE = 0.030, 0.027
ROD_R, ROD_LONG = 0.011, 0.300
PISTON_R, PISTON_LONG = 0.0266, 0.020
FOOT_THICK = 0.012
AXIS = (R["strut_top"] - R["strut_foot"]) / np.linalg.norm(
  R["strut_top"] - R["strut_foot"])
# the clamp round the tube's foot: from, to, up the tube
CLAMP = (0.004, 0.060)
CLAMP_R = 0.037
# the half shaft: its tube, and the splined ends
SHAFT = (0.0220, 0.0195)
SPLINE_CORE, SPLINE_TOOTH, SPLINE_TEETH = 0.0135, 0.0017, 16
SPLINE_TIP = SPLINE_CORE + SPLINE_TOOTH
BOSS = (0.030, 0.050, 0.022)
# a rear wheel's barrel, inside radius
REAR_RIM = 0.185
# the radius arm: its legs, the shank of the rod end they are welded to,
# and the bushes on the carrier's bolts
ARM_TUBE = (0.0127, 0.0111)
ROD_END_BALL = 0.0095
SHANK_R = 0.0080
BUSH_HALF, BUSH_R, BUSH_BORE = 0.016, 0.017, 0.0057
# half the room between a clevis's ears, and the ears
EAR_HALF, EAR_THICK, EAR_R = 0.0175, 0.005, 0.013
# where the bracket's leg comes down between the two clevises, and the rail
# behind them that carries them
BRACKET_Y = 0.497
RAIL_BACK = 0.031


def _along(y: float) -> np.ndarray:
  """The point y along the axle's line."""
  return AXLE + Y * y


def _ring(a: float, b: float, outer: float, inner: float,
          **more: object) -> sd.Solid:
  return sd.Solid(_along(a), _along(b), outer, inner, **more)


def bearing_sets() -> Dict[str, dict]:
  """Both bearings' cups, cones and rollers, at rest."""
  return {
    "in": BEARING.solids(_along(INNER_BACK), Y, "brg_in", "", "",
                         "cage in"),
    "out": BEARING.solids(_along(OUTER_BACK), -Y, "brg_out", "", "",
                          "cage out"),
  }


def pressure_centres() -> tuple:
  """Where along the axle each bearing's reaction acts."""
  half = BEARING.width / 2.0
  return (INNER_BACK + half - BEARING.offset(),
          OUTER_BACK - half + BEARING.offset())


def _housing() -> sd.Solid:
  a, b = HOUSING
  lip = INNER_BACK + BEARING.width - a
  far = OUTER_BACK - BEARING.width - a
  return lathe.Lathe(_along(a), _along(b), [
    (0.0, SEAT_R), (lip, SEAT_R), (lip, RIB_R), (far, RIB_R),
    (far, SEAT_R), (b - a, SEAT_R), (b - a, HOUSING_R), (0.0, HOUSING_R)],
    density=sd.ALUMINIUM, look="case",
    fit=("brg_in seat", "brg_out seat", "seal_in", "seal_out"))


def _clamp() -> List[sd.Solid]:
  """The split clamp round the strut tube's foot, its ears and bolts."""
  foot = R["strut_foot"]
  low, high = (foot + AXIS * d for d in CLAMP)
  # square to the tube, toward the front of the car, and to that
  ahead = X - AXIS * (X @ AXIS)
  ahead /= np.linalg.norm(ahead)
  aside = np.cross(AXIS, ahead)
  out = [sd.Solid(low, high, CLAMP_R, TUBE_R, sd.ALUMINIUM, look="case",
                  fit="strut_clamp")]
  for side in (1.0, -1.0):
    off = ahead * 0.041 + aside * side * 0.0075
    out.append(sd.Solid(foot + AXIS * 0.008 + off,
                        foot + AXIS * 0.056 + off, 0.0055, 0.0,
                        sd.ALUMINIUM, look="case",
                        fit="through:pinch"))
  for d in (0.018, 0.046):
    mid = foot + AXIS * d + ahead * 0.043
    out.append(sd.Solid(mid - aside * 0.0150, mid + aside * 0.0150, 0.0040,
                        look="steel", fit="through:pinch"))
    for side in (1.0, -1.0):
      end = mid + aside * side * 0.0130
      out.append(sd.Solid(end, end + aside * side * 0.0040, 0.0065,
                          look="steel", fit="through:pinch"))
  return out


def _arm_bracket() -> List[sd.Solid]:
  """
  The radius arm's pickup: a leg down from the housing, a rail behind the
  two clevises, and in each a bolt in double shear through the bush.
  """
  inner, outer = R["arm_in"], R["arm_out"]
  rail_x = inner[0] - RAIL_BACK
  low = float(inner[2])
  foot = P(geo.X_REAR, BRACKET_Y, low)
  cast = {"density": sd.ALUMINIUM, "look": "case"}
  out = [
    sd.Solid(P(geo.X_REAR, 0.575, WZ - 0.050), foot, 0.014, **cast),
    sd.Solid(foot, P(rail_x, BRACKET_Y, low), 0.014, **cast),
    sd.Solid(P(rail_x, inner[1] - 0.022, low),
             P(rail_x, outer[1] + 0.022, low), 0.0095, **cast),
  ]
  for pin, name in ((inner, "arm_in"), (outer, "arm_out")):
    for side in (1.0, -1.0):
      a = pin + Y * side * EAR_HALF
      b = pin + Y * side * (EAR_HALF + EAR_THICK)
      out.append(sd.Solid(a, b, EAR_R, 0.0055, sd.ALUMINIUM, look="case",
                          fit=name))
      back = pin + Y * side * (EAR_HALF + EAR_THICK + 0.0003)
      out.append(sd.Solid(P(rail_x, back[1], low),
                          P(pin[0] - 0.010, back[1], low), 0.0050, **cast))
      cap = pin + Y * side * (EAR_HALF + EAR_THICK)
      out.append(sd.Solid(cap, cap + Y * side * 0.0045, 0.0090,
                          look="steel", fit=name))
    reach = EAR_HALF + EAR_THICK + 0.0040
    out.append(sd.Solid(pin - Y * reach, pin + Y * reach, 0.0055,
                        look="steel", fit=name))
  return out


def carrier_rest(perch: float) -> List[sd.Solid]:
  """The hub carrier and what is fixed in it."""
  foot = R["strut_foot"]
  seat = foot + AXIS * perch
  mouth = foot + AXIS * springs.REAR.body_top
  gland = mouth - AXIS * front.GLAND_LONG
  sets = bearing_sets()
  out = [_housing()]
  for name in ("in", "out"):
    out += sets[name]["cup"] + sets[name]["rollers"]
  out += [
    _ring(0.5528, 0.5558, SEAT_R, LAND_R + 0.0001, density=sd.RUBBER,
          look="rubber", fit=("seal_in", "brg_in")),
    _ring(0.6295, 0.632, SEAT_R, 0.0221, density=sd.RUBBER,
          look="rubber", fit=("seal_out", "brg_out")),
  ]
  # the web up to the clamp, meeting its skin
  start = P(geo.X_REAR, 0.574, WZ + 0.042)
  onto = foot + AXIS * 0.030
  away = start - onto
  away -= AXIS * (away @ AXIS)
  away /= np.linalg.norm(away)
  out.append(sd.Solid(start, onto + away * 0.035, 0.015, 0.0,
                      sd.ALUMINIUM, look="case"))
  out += _clamp()
  out += [
    sd.Solid(foot, foot + AXIS * FOOT_THICK, TUBE_R,
             fit=("damper_floor", "strut_clamp")),
    sd.Solid(foot + AXIS * FOOT_THICK, mouth, TUBE_R, TUBE_BORE,
             look="damper", fit=("piston", "bump_stop", "strut_clamp")),
    sd.Solid(gland, mouth, TUBE_BORE, ROD_R + 0.0002, sd.ALUMINIUM,
             look="seat", fit=("rod_gland", "bump_stop", "droop_stop")),
    sd.Solid(seat - AXIS * 0.008, seat, 0.0460, TUBE_R, sd.ALUMINIUM,
             look="seat", fit="spring_seat_low"),
  ]
  # the caliper's two lugs, back from the housing, and their bolts into it
  inboard = WY - pkg.BRAKE_REAR[1] - 0.0268
  for up in (1.0, -1.0):
    root = P(geo.X_REAR - 0.037, 0.590, WZ + up * 0.015)
    boss = P(geo.X_REAR - 0.081, inboard - 0.0130, WZ + up * 0.028)
    out.append(sd.Solid(root, boss, 0.0090, 0.0, sd.ALUMINIUM, look="case"))
    out.append(sd.Solid(boss - Y * 0.0066, P(boss[0], inboard, boss[2]),
                        0.0100, 0.0, sd.ALUMINIUM, look="case",
                        fit="through:caliper"))
    out.append(sd.Solid(boss - Y * 0.0105, P(boss[0], inboard + 0.016,
                                             boss[2]), 0.0040,
                        look="steel", fit="through:caliper"))
  return out + _arm_bracket()


def _hub() -> List[sd.Solid]:
  """
  The hub on the axle's spline: its boss pressing the outboard cone, its
  flange, and the wheel's spigot, one turned piece, then what holds it and
  the disc's bolts and wheel's studs.
  """
  hub = lathe.Lathe(_along(OUTER_BACK), _along(0.656), [
    (0.0, SPLINE_TIP), (0.0, 0.022), (0.011, 0.022), (0.011, 0.068),
    (0.021, 0.068), (0.021, 0.028), (0.027, 0.028), (0.027, SPLINE_TIP)],
    look="bright",
    fit=("hub_spline", "brg_out shaft", "seal_out", "axle_nut",
         "through:disc", "through:wheel"))
  out = [
    hub,
    _ring(0.656, 0.659, 0.021, 0.0115, look="steel", fit="axle_nut"),
    _ring(0.659, 0.671, 0.019, 0.0115, look="steel", fit="axle_nut"),
    sd.Solid(_along(0.668) - Z * 0.022, _along(0.668) + Z * 0.022, 0.0016,
             look="steel", fit="axle_nut"),
  ]
  for k in range(STUDS):
    turn = math.pi / 4.0 + 2.0 * math.pi * k / STUDS
    off = P(math.cos(turn), 0.0, math.sin(turn)) * STUD_CIRCLE

    def stud(a: float, b: float, outer: float, inner: float = 0.0
             ) -> sd.Solid:
      return sd.Solid(_along(a) + off, _along(b) + off, outer, inner,
                      look="steel", fit="through:wheel")

    out += [stud(0.638, 0.670, STUD_R), stud(0.636, 0.640, 0.0080),
            stud(WHEEL_FACE + 0.008, 0.668, 0.0095, STUD_R)]
    turn = 2.0 * math.pi * k / STUDS
    off = P(math.cos(turn), 0.0, math.sin(turn)) * DISC_CIRCLE
    out += [
      sd.Solid(_along(0.633) + off, _along(0.6465) + off, 0.0040,
               look="steel", fit="through:disc"),
      sd.Solid(_along(0.630) + off, _along(0.636) + off, 0.0065,
               look="steel", fit="through:disc"),
    ]
  return out


def _spline(at: np.ndarray, way: np.ndarray, start: float, end: float,
            core: float, fit: str) -> List[sd.Solid]:
  """A splined length along way from at: its core and its teeth."""
  first = np.cross(way, Z)
  first /= np.linalg.norm(first)
  second = np.cross(way, first)
  out = [sd.Solid(at + way * start, at + way * end, core, look="bright",
                  fit=fit)]
  for k in range(SPLINE_TEETH):
    turn = 2.0 * math.pi * k / SPLINE_TEETH
    off = (first * math.cos(turn) + second * math.sin(turn)) * core
    out.append(sd.Solid(at + way * (start + 0.0003) + off,
                        at + way * (end - 0.0003) + off, SPLINE_TOOTH,
                        look="bright", fit=fit))
  return out


def rear_hub_rest() -> List[sd.Solid]:
  """
  The rear axle at rest: the outer joint's yoke forged on its inner end,
  whose face is the inboard cone's shoulder, the two bearings' cones, the
  shaft with its spline and thread, and the hub.
  """
  cross = _along(CROSS_Y)
  sets = bearing_sets()
  out = ujoint.yoke(cross, Z, Y, "hub_joint", "y")
  out += [
    _ring(CROSS_Y + 0.026, INNER_BACK, 0.020, 0.0, look="bright",
          fit=("seal_in", "brg_in shaft")),
    _ring(0.5528, 0.5558, LAND_R, 0.0, look="bright",
          fit=("seal_in", "brg_in shaft")),
    sd.Solid(_along(INNER_BACK), _along(OUTER_BACK), SHAFT_R,
             look="bright", fit=("brg_in shaft", "brg_out shaft",
                                 "hub_spline")),
  ]
  out += sets["in"]["cone"] + sets["out"]["cone"]
  out += _spline(_along(0.0), Y, OUTER_BACK, 0.652, SPLINE_CORE,
                 "hub_spline")
  out.append(sd.Solid(_along(0.652), _along(0.672), 0.0115, look="bright",
                      fit="axle_nut"))
  return out + _hub()


def rear_disc_rest() -> List[sd.Solid]:
  """
  The brake disc and its bell to the hub flange: room and a guessed mass;
  its stage is later.
  """
  radius, inboard = pkg.BRAKE_REAR
  middle = WY - inboard
  half = pkg.BRAKE_THICK / 2.0
  guide = {"look": "guide_brake"}
  return [
    _ring(middle - half, middle + half, radius, 0.062, mass=3.4,
          fit="caliper_straddle", **guide),
    _ring(middle + half, 0.636, 0.070, 0.066, mass=0.35,
          fit="through:disc", **guide),
    _ring(0.636, 0.640, 0.070, 0.056, mass=0.25,
          fit=("through:disc", "through:wheel"), **guide),
  ]


def rear_caliper_rest() -> List[sd.Solid]:
  """The caliper's room, behind the axle on the carrier, guessed mass."""
  at = P(geo.X_REAR - 0.1002, WY - pkg.BRAKE_REAR[1], WZ)
  return [sd.Solid(at - Y * 0.0268, at + Y * 0.0268, 0.027, mass=2.8,
                   look="guide_brake",
                   fit=("caliper_straddle", "through:caliper"))]


def _shaft_end(at: np.ndarray, way: np.ndarray, pin: np.ndarray,
               joint: str) -> List[sd.Solid]:
  """
  The half shaft's end at a joint: the yoke and its splined boss; in it the
  shaft's tip, waisted for the pinch bolt that keeps the yoke from sliding,
  then its spline; and the full plug the tube is welded to. The torque goes
  from the tube through the plug and the spline into the yoke, and none of
  it through the waist beyond.
  """
  out = ujoint.yoke(at, pin, way, joint, "s")
  grip = "spline " + joint
  start, end, outer = BOSS
  out.append(sd.Solid(at + way * start, at + way * end, outer, SPLINE_TIP,
                      look="bright", fit=(grip, "pinch " + joint)))
  out += _spline(at, way, 0.039, 0.050, SPLINE_CORE, grip)
  out.append(sd.Solid(at + way * 0.030, at + way * 0.039, 0.0095,
                      look="bright", fit=(grip, "pinch " + joint)))
  # the pinch bolt, across the boss, lying in the waist
  aside = np.cross(way, pin)
  aside /= np.linalg.norm(aside)
  mid = at + way * 0.0345 + aside * 0.0137
  out.append(sd.Solid(mid - pin * 0.020, mid + pin * 0.020, 0.0040,
                      look="steel", fit="pinch " + joint))
  out.append(sd.Solid(at + way * 0.050, at + way * 0.059, SHAFT[0],
                      look="bright"))
  return out


def half_shaft_axes(inner: np.ndarray, outer: np.ndarray,
                    axle_up: np.ndarray) -> Dict[str, np.ndarray]:
  """
  The two crosses' pins. The yoke on the differential's output and the one
  on the axle keep their pins where they stand (the output's upright, the
  axle's as the carrier holds it, the axles not turned); the shaft's pin
  is square to its yoke's pin and to the shaft.
  """
  way = (outer - inner) / np.linalg.norm(outer - inner)
  out = {"way": way}
  for joint, other in (("diff_flange", Z), ("hub_joint", axle_up)):
    pin = np.cross(other, way)
    out[joint] = pin / np.linalg.norm(pin)
    out[joint + " other"] = other
  return out


def half_shaft_solids(inner: np.ndarray, outer: np.ndarray,
                      axle_up: np.ndarray) -> List[sd.Solid]:
  """The half shaft and its two splined yokes."""
  axes = half_shaft_axes(inner, outer, axle_up)
  way = axes["way"]
  out = _shaft_end(inner, way, axes["diff_flange"], "diff_flange")
  out += _shaft_end(outer, -way, axes["hub_joint"], "hub_joint")
  # the tube, butted to the plugs at its two ends
  out.append(sd.Solid(inner + way * 0.059, outer - way * 0.059, *SHAFT))
  return out


def cross_solids(inner: np.ndarray, outer: np.ndarray,
                 axle_up: np.ndarray) -> Dict[str, List[sd.Solid]]:
  """The two crosses, each pin where its yoke holds it."""
  axes = half_shaft_axes(inner, outer, axle_up)
  out = {}
  for name, at, joint in (("cross_in", inner, "diff_flange"),
                          ("cross_out", outer, "hub_joint")):
    pin = axes[joint]
    other = axes[joint + " other"]
    out[name] = ujoint.cross(at, pin, other, joint)
  return out


def radius_arm_rest() -> List[sd.Solid]:
  """
  The V: one rod end at the frame, its shank, the two legs welded to the
  shank, and two bushes on the carrier's bolts.
  """
  eye = R["arm_frame"]
  pins = (R["arm_in"], R["arm_out"])
  along = (pins[1] - pins[0]) / np.linalg.norm(pins[1] - pins[0])
  back = (pins[0] + pins[1]) / 2.0 - eye
  back /= np.linalg.norm(back)
  neck = eye + back * 0.040
  # the rod end's outer ring, about the ball that sits on the frame's bolt
  out = [sd.Solid(eye - Y * 0.008, eye + Y * 0.008, 0.0160,
                  ROD_END_BALL + 0.0001, look="joint", fit="arm_frame"),
         sd.Solid(eye + back * 0.015, neck, SHANK_R),
         # the boss on the shank's end, to which both legs are welded
         sd.Solid(neck - back * 0.005, neck + back * 0.005, 0.0125)]
  stations = []
  for pin, name in zip(pins, ("arm_in", "arm_out")):
    way = (pin - neck) / np.linalg.norm(pin - neck)
    out.append(sd.Solid(neck - way * 0.004, pin - way * 0.0155, *ARM_TUBE))
    out.append(sd.Solid(pin - along * BUSH_HALF, pin + along * BUSH_HALF,
                        BUSH_R, BUSH_BORE, look="joint", fit=name))
    stations.append(neck + (pin - neck) * 0.70)
  out.append(sd.Solid(stations[0], stations[1], 0.0095, 0.0083))
  return out


def droop_spacer() -> float:
  """
  How long the spacer over the piston must be, for the droop rubber to meet
  the gland just as the unit reaches the length droop begins at.
  """
  unit = springs.REAR
  piston_top = unit.droop_at - ROD_LONG + PISTON_LONG
  return (unit.body_top - front.GLAND_LONG - piston_top
          - front.DROOP_RUBBER)


def damper_solids(foot: np.ndarray, top: np.ndarray, perch: float
                  ) -> List[sd.Solid]:
  """
  What hangs from the top bearing: the ball in its cup, the rod and piston
  inside the tube, the upper seat held by a sleeve, the two rubbers with
  the droop rubber's spacer, and the spring down to the carrier's collar.
  """
  unit = springs.REAR
  d = (foot - top) / np.linalg.norm(foot - top)
  long = float(np.linalg.norm(foot - top))
  cap = top + d * unit.seat_top
  collar = foot - d * perch
  tip = top + d * ROD_LONG
  gland = foot - d * (unit.body_top - front.GLAND_LONG)
  bumper = min(unit.bump_free, unit.stop_gap(long))
  spacer_top = tip - d * (PISTON_LONG + droop_spacer())
  droop = min(front.DROOP_RUBBER, float((spacer_top - gland) @ d))
  rod = {"body": "rod"}
  return [
    sd.Solid(top, top, 0.0205, look="joint", fit="strut_top", **rod),
    sd.Solid(top + d * 0.012, tip - d * 0.004, ROD_R, look="bright",
             fit="rod_gland", **rod),
    sd.Solid(tip - d * PISTON_LONG, tip, PISTON_R, mass=0.45, look="bright",
             fit="piston", **rod),
    sd.Solid(top + d * 0.019, cap - d * 0.008, 0.0135, ROD_R, sd.ALUMINIUM,
             look="seat", **rod),
    sd.Solid(cap - d * 0.008, cap, 0.0460, ROD_R, sd.ALUMINIUM, look="seat",
             fit="spring_seat_top", **rod),
    sd.Solid(cap, cap + d * bumper, 0.0240, ROD_R, sd.RUBBER, look="rubber",
             fit="bump_stop", **rod),
    sd.Solid(spacer_top, tip - d * PISTON_LONG, 0.0180, ROD_R, sd.ALUMINIUM,
             look="seat", **rod),
    sd.Solid(spacer_top - d * droop, spacer_top, 0.0240, ROD_R, sd.RUBBER,
             look="rubber", fit="droop_stop", **rod),
    sd.Solid(cap, collar, unit.outer(), unit.inner(), look="spring",
             coil=(unit.wire, unit.turns()),
             fit=("spring_seat_low", "spring_seat_top"), body="spring"),
  ]


def pose(rise: float, perch: float) -> Dict[str, object]:
  """The left rear corner with the wheel risen by rise."""
  turn, shift = kin.motion(geo.rear_links(R), geo.WHEEL_REAR, rise)

  def carried(p: np.ndarray) -> np.ndarray:
    return turn @ p + shift

  joints = {n: carried(R[n]) for n in ("hub_joint", "arm_in", "arm_out",
                                       "strut_foot")}
  joints["diff_flange"] = R["diff_flange"]
  joints["arm_frame"] = R["arm_frame"]
  joints["strut_top"] = R["strut_top"]
  # the radius arm, a rigid V through its three joints
  names = ("arm_frame", "arm_in", "arm_out")
  arm = kin.fit([R[n] for n in names], [joints[n] for n in names])
  for n in names:
    joints["arm_has_" + n] = arm[0] @ R[n] + arm[1]
  ends = (R["diff_flange"], joints["hub_joint"], turn @ Z)
  parts: List[Part] = [
    Part("radius_arm", "L", [s.moved(*arm) for s in radius_arm_rest()]),
    Part("half_shaft", "L", half_shaft_solids(*ends)),
    Part("damper", "L", damper_solids(joints["strut_foot"], R["strut_top"],
                                      perch)),
  ]
  for name, solids in cross_solids(*ends).items():
    parts.append(Part(name, "L", solids))
  for name, rest, fitted in (
      ("carrier", carrier_rest(perch), True),
      ("axle", rear_hub_rest(), True),
      ("disc", rear_disc_rest(), False),
      ("caliper", rear_caliper_rest(), False),
      ("wheel", front.wheel_rest(geo.WHEEL_REAR, geo.TYRE_REAR, REAR_RIM,
                                 (9.5, 6.0, 3.0), WHEEL_FACE), False)):
    parts.append(Part(name, "L", [s.moved(turn, shift) for s in rest],
                      fitted))
  return {"parts": parts, "joints": joints, "carrier": (turn, shift),
          "arm": arm,
          "length": float(np.linalg.norm(
            R["strut_top"] - joints["strut_foot"]))}
