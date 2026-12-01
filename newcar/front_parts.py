"""
The front suspension's parts, left side, posed. Each part is built from the
solids that are drawn and weighed; a pose moves them as their joints let
them move. The right side is the left one mirrored. Frame as in
geometry.py.

A solid's fit names the bearing, seat or bolted face it is one side of: see
clearance.py for what may touch. A solid's body names the rigid body of its
part it belongs to, where a part has more than one.
"""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

import geometry as geo
import kinematics as kin
import package as pkg
import solid as sd
import springs
from part import Part

P = kin.point
F = geo.FRONT
X, Y, Z = P(1.0, 0.0, 0.0), P(0.0, 1.0, 0.0), P(0.0, 0.0, 1.0)
WZ = float(geo.WHEEL_FRONT[2])
WY = float(geo.WHEEL_FRONT[1])
# the upright's axle boss, on the line between the ball joints
_T = (WZ - F["lower_ball"][2]) / (F["upper_ball"][2] - F["lower_ball"][2])
KINGPIN_AT_AXLE = F["lower_ball"] + _T * (F["upper_ball"] - F["lower_ball"])
ARM_ROOT_Z = 0.262
_S = ((ARM_ROOT_Z - F["lower_ball"][2])
      / (KINGPIN_AT_AXLE[2] - F["lower_ball"][2]))
ARM_ROOT = F["lower_ball"] + _S * (KINGPIN_AT_AXLE - F["lower_ball"])

# wishbone tubes: outer radius, inner radius
LOWER_TUBE = (0.0127, 0.0111)
UPPER_TUBE = (0.0111, 0.0099)
# how far from its bush's bolt a wishbone leg begins, welded to the bush
LEG_FROM = 0.0155
# the bolt through a bush or an eye, and the bore of what turns on it
BOLT_R, BORE_R = 0.0055, 0.0057
BUSH_R, BUSH_HALF = 0.0135, 0.028
# a ball joint's socket, and a rod end's
BALL_R = 0.019
ROD_END_R = 0.013
# the cross tube that carries the coil over's lug, inboard of its eye
LUG_TUBE_Y = 0.410
# the steering rack: its housing's half length, the bar's radius, and the
# bushes the bar slides in
RACK_HOUSING_HALF = 0.135
RACK_BAR_R = 0.011
# the front damper: its rod, the rod's length from the top eye, its body,
# its piston, and the rubbers
ROD_R, ROD_LONG = 0.0064, 0.310
BODY_R, BODY_BORE = 0.0225, 0.0205
PISTON_R, PISTON_LONG = 0.0201, 0.018
GLAND_LONG = 0.015
DROOP_RUBBER = 0.020
# a rubber's squeeze is drawn as a shorter rubber of the same section


def _on_leg(pivot: np.ndarray, ball: np.ndarray, y: float) -> np.ndarray:
  return pivot + (ball - pivot) * (y - pivot[1]) / (ball[1] - pivot[1])


def _wishbone(inner: Tuple[str, str], outer: str,
              tube: Tuple[float, float]) -> List[sd.Solid]:
  ball = F[outer]
  out = [sd.Solid(ball, ball, BALL_R, look="socket", fit=outer)]
  for name in inner:
    pivot = F[name]
    way = (ball - pivot) / np.linalg.norm(ball - pivot)
    sine = float(np.linalg.norm(np.cross(way, X)))
    # each leg starts on the bush's side and ends within the socket
    out.append(sd.Solid(pivot + way * (LEG_FROM / sine), ball - way * 0.015,
                        tube[0], tube[1]))
    # the bush's sleeve, round the bracket's bolt
    out.append(sd.Solid(pivot - X * BUSH_HALF, pivot + X * BUSH_HALF, BUSH_R,
                        BORE_R, look="bush", fit=name))
  return out


def lower_wishbone_rest() -> List[sd.Solid]:
  """
  The lower arm, with the lug the spring unit stands on and the one the
  anti roll bar's drop link stands on.
  """
  out = _wishbone(("lower_front", "lower_rear"), "lower_ball", LOWER_TUBE)
  ahead = _on_leg(F["lower_front"], F["lower_ball"], LUG_TUBE_Y)
  behind = _on_leg(F["lower_rear"], F["lower_ball"], LUG_TUBE_Y)
  out.append(sd.Solid(ahead, behind, 0.0127, 0.0111))
  eye = F["spring_low"]
  for side in (1.0, -1.0):
    # the two cheeks of the lug, either side of the unit's eye
    off = X * side * 0.020
    root = P(eye[0], LUG_TUBE_Y, ahead[2]) + off
    out.append(sd.Solid(root, eye + off, 0.0030, fit="spring_low"))
  out.append(sd.Solid(eye - X * 0.024, eye + X * 0.024, BOLT_R,
                      fit="spring_low"))
  # the drop link's lug: a post off the front leg, and its bolt
  lug = geo.ARB["lug"]
  leg = _on_leg(F["lower_front"], F["lower_ball"], float(lug[1]))
  post = lug + Y * 0.019
  out.append(sd.Solid(P(post[0], post[1], leg[2]), post, 0.0055))
  out.append(sd.Solid(lug - Y * 0.010, lug + Y * 0.023, 0.0045,
                      fit="arb_lug"))
  return out


def upper_wishbone_rest() -> List[sd.Solid]:
  """The upper arm."""
  return _wishbone(("upper_front", "upper_rear"), "upper_ball", UPPER_TUBE)


def upright_rest() -> List[sd.Solid]:
  """
  The upright: a forged post between the ball joints with the axle's boss,
  the stub with its shoulder and nut that hold the hub, and the steering
  arm reaching forward to the tie rod.
  """
  low, high, mid = F["lower_ball"], F["upper_ball"], KINGPIN_AT_AXLE
  up_low = (mid - low) / np.linalg.norm(mid - low)
  up_high = (high - mid) / np.linalg.norm(high - mid)
  axle = P(geo.X_FRONT, 0.0, WZ)
  end = F["steering_arm"]
  return [
    # the studs into the sockets, then the post
    sd.Solid(low, low + up_low * 0.030, 0.0085, fit="lower_ball"),
    sd.Solid(low + up_low * 0.024, mid, 0.0165),
    sd.Solid(mid, high - up_high * 0.024, 0.0145),
    sd.Solid(high - up_high * 0.030, high, 0.0085, fit="upper_ball"),
    sd.Solid(axle + Y * 0.536, axle + Y * 0.574, 0.034),
    sd.Solid(axle + Y * 0.556, axle + Y * 0.668, 0.0175, look="bright",
             fit="front_bearing"),
    sd.Solid(axle + Y * 0.574, axle + Y * 0.578, 0.024, 0.0175,
             fit="front_bearing"),
    sd.Solid(axle + Y * 0.650, axle + Y * 0.662, 0.024, 0.0175,
             fit="front_bearing"),
    sd.Solid(ARM_ROOT, end - Z * 0.027, 0.0115),
    # the arm's eye, under the tie rod's end, and the bolt up through it
    sd.Solid(end - Z * 0.030, end - Z * 0.018, 0.0135),
    sd.Solid(end - Z * 0.026, end + Z * 0.016, 0.0050, fit="steering_arm"),
  ]


def hub_rest() -> List[sd.Solid]:
  """
  The hub on its bearing on the stub, with the disc's and the wheel's
  flanges.
  """
  axle = P(geo.X_FRONT, 0.0, WZ)
  face = WY - pkg.BRAKE_FRONT[1] + pkg.BRAKE_THICK / 2.0
  return [
    sd.Solid(axle + Y * 0.5775, axle + Y * 0.652, 0.040, 0.026,
             sd.ALUMINIUM, look="case", fit="front_bearing"),
    sd.Solid(axle + Y * 0.578, axle + Y * 0.650, 0.026, 0.0176,
             look="bright", fit="front_bearing"),
    sd.Solid(axle + Y * face, axle + Y * (face + 0.007), 0.062, 0.040,
             sd.ALUMINIUM, look="case", fit="disc_bolt"),
    sd.Solid(axle + Y * 0.651, axle + Y * 0.659, 0.060, 0.025,
             look="bright", fit=("wheel_bolt", "front_bearing")),
  ]


def disc_rest() -> List[sd.Solid]:
  """The brake disc: room and a guessed mass; its stage is later."""
  radius, inboard = pkg.BRAKE_FRONT
  middle = P(geo.X_FRONT, WY - inboard, WZ)
  half = Y * pkg.BRAKE_THICK / 2.0
  return [sd.Solid(middle - half, middle + half, radius, 0.055, mass=4.5,
                   look="guide_brake",
                   fit=("disc_bolt", "caliper_straddle"))]


def caliper_rest() -> List[sd.Solid]:
  """The caliper's room, behind the axle on the upright, guessed mass."""
  at = P(geo.X_FRONT - 0.103, WY - pkg.BRAKE_FRONT[1], WZ)
  return [sd.Solid(at - Y * 0.030, at + Y * 0.030, 0.028, mass=3.0,
                   look="guide_brake", fit="caliper_straddle")]


def wheel_rest(wheel: np.ndarray, tyre: Tuple[float, float], rim: float,
               masses: Tuple[float, float, float],
               face: float) -> List[sd.Solid]:
  """
  A wheel and tyre: their room and guessed masses; later. face is where
  along the axle the wheel's centre bolts to its flange.
  """
  radius, width = tyre
  half = Y * width / 2.0
  centre = P(wheel[0], face, wheel[2])
  return [
    sd.Solid(wheel - half, wheel + half, radius, rim + 0.012,
             mass=masses[0], look="guide_tyre"),
    sd.Solid(wheel - half * 0.9, wheel + half * 0.9, rim + 0.012, rim,
             mass=masses[1], look="guide_wheel"),
    sd.Solid(centre, centre + Y * 0.008, rim, 0.045, mass=masses[2],
             look="guide_wheel", fit=("wheel_bolt", "through:wheel")),
  ]


# the inside radius of a 15 inch wheel's barrel, taken for both ends
FRONT_RIM = 0.183


def _unit(a: np.ndarray, b: np.ndarray) -> np.ndarray:
  return (b - a) / np.linalg.norm(b - a)


def tie_rod_solids(inner: np.ndarray, outer: np.ndarray) -> List[sd.Solid]:
  """A tie rod between its two rod ends."""
  way = _unit(inner, outer)
  return [
    sd.Solid(inner, inner, ROD_END_R, look="socket", fit="rack_end"),
    sd.Solid(inner + way * 0.010, outer - way * 0.010, 0.0080, 0.0065),
    sd.Solid(outer, outer, ROD_END_R, look="socket", fit="steering_arm"),
  ]


def droop_spacer() -> float:
  """
  How long the spacer under the droop rubber must be, for the rubber to
  meet the gland just as the unit reaches the length droop begins at.
  """
  unit = springs.FRONT
  piston_top = unit.droop_at - ROD_LONG + PISTON_LONG
  return unit.body_top - GLAND_LONG - piston_top - DROOP_RUBBER


def coilover_solids(low: np.ndarray, top: np.ndarray,
                    perch: float) -> List[sd.Solid]:
  """
  The front spring and damper between its two eyes: the body (eye, closed
  foot, tube, the gland that guides the rod, and the spring's collar), the
  rod (top eye, piston, the upper seat held by a sleeve, and the two
  rubbers), and the spring.
  """
  unit = springs.FRONT
  d = _unit(low, top)
  long = float(np.linalg.norm(top - low))
  seat = low + d * perch
  cap = top - d * unit.seat_top
  tip = top - d * ROD_LONG
  mouth = low + d * unit.body_top
  gland = mouth - d * GLAND_LONG
  bumper = min(unit.bump_free, unit.stop_gap(long))
  spacer_top = tip + d * (PISTON_LONG + droop_spacer())
  droop = min(DROOP_RUBBER, float((gland - spacer_top) @ d))
  body = {"body": "body"}
  rod = {"body": "rod"}
  return [
    sd.Solid(low - X * 0.016, low + X * 0.016, 0.0140, BORE_R,
             fit="spring_low", **body),
    sd.Solid(low + d * 0.012, low + d * 0.024, 0.0140, **body),
    sd.Solid(low + d * 0.022, low + d * 0.030, BODY_R, density=sd.ALUMINIUM,
             look="damper", fit="damper_floor", **body),
    sd.Solid(low + d * 0.030, mouth, BODY_R, BODY_BORE, sd.ALUMINIUM,
             look="damper", fit=("piston", "bump_stop"), **body),
    sd.Solid(gland, mouth, BODY_BORE, ROD_R + 0.0002, sd.ALUMINIUM,
             look="seat", fit=("rod_gland", "bump_stop", "droop_stop"),
             **body),
    sd.Solid(seat - d * 0.008, seat, 0.0420, BODY_R, sd.ALUMINIUM,
             look="seat", fit="spring_seat_low", **body),
    sd.Solid(top - X * 0.018, top + X * 0.018, 0.0140, BORE_R,
             fit="spring_top", **rod),
    sd.Solid(top - d * 0.012, tip + d * 0.004, ROD_R, look="bright",
             fit="rod_gland", **rod),
    sd.Solid(tip, tip + d * PISTON_LONG, PISTON_R, mass=0.35, look="bright",
             fit="piston", **rod),
    sd.Solid(cap, cap + d * 0.007, 0.0420, ROD_R, sd.ALUMINIUM, look="seat",
             fit="spring_seat_top", **rod),
    sd.Solid(cap + d * 0.007, top - d * 0.012, 0.0110, ROD_R, sd.ALUMINIUM,
             look="seat", **rod),
    sd.Solid(cap - d * bumper, cap, 0.0225, ROD_R, sd.RUBBER, look="rubber",
             fit="bump_stop", **rod),
    sd.Solid(tip + d * PISTON_LONG, spacer_top, 0.0120, ROD_R, sd.ALUMINIUM,
             look="seat", **rod),
    sd.Solid(spacer_top, spacer_top + d * droop, 0.0180, ROD_R, sd.RUBBER,
             look="rubber", fit="droop_stop", **rod),
    sd.Solid(seat, cap, unit.outer(), unit.inner(), look="spring",
             coil=(unit.wire, unit.turns()),
             fit=("spring_seat_low", "spring_seat_top"), body="spring"),
  ]


def pose(rise: float, rack: float, perch: float) -> Dict[str, object]:
  """
  The left front corner with the wheel risen by rise and the rack moved
  rack to the left. Returns its parts and its joints' places.
  """
  turn, shift = kin.motion(geo.front_links(F, rack), geo.WHEEL_FRONT, rise)

  def carried(p: np.ndarray) -> np.ndarray:
    return turn @ p + shift

  joints = {n: carried(F[n]) for n in ("lower_ball", "upper_ball",
                                       "steering_arm")}
  joints["rack_end"] = F["rack_end"] + P(0.0, rack, 0.0)
  for n in ("lower_front", "lower_rear", "upper_front", "upper_rear"):
    joints[n] = F[n]
  parts: List[Part] = []
  arms = {}
  for name, rest, pivot, ball in (
      ("lower_wishbone", lower_wishbone_rest(), F["lower_front"],
       "lower_ball"),
      ("upper_wishbone", upper_wishbone_rest(), F["upper_front"],
       "upper_ball")):
    before = F[ball][1:] - pivot[1:]
    now = joints[ball][1:] - pivot[1:]
    angle = (np.arctan2(now[1], now[0]) - np.arctan2(before[1], before[0]))
    swing = kin.turn_between(Y, P(0.0, np.cos(angle), np.sin(angle)))
    move = kin.about(swing, pivot, pivot)
    arms[name] = move
    parts.append(Part(name, "L", [s.moved(*move) for s in rest]))
    joints[name + "_ball"] = move[0] @ F[ball] + move[1]
  low = arms["lower_wishbone"][0] @ F["spring_low"] + arms[
    "lower_wishbone"][1]
  joints["spring_low"] = low
  move = arms["lower_wishbone"]
  joints["arb_lug"] = move[0] @ geo.ARB["lug"] + move[1]
  joints["spring_top"] = F["spring_top"]
  parts.append(Part("coilover", "L",
                    coilover_solids(low, F["spring_top"], perch)))
  parts.append(Part("tie_rod", "L", tie_rod_solids(joints["rack_end"],
                                                   joints["steering_arm"])))
  for name, rest, fitted in (
      ("upright", upright_rest(), True), ("hub", hub_rest(), True),
      ("disc", disc_rest(), False), ("caliper", caliper_rest(), False),
      ("wheel", wheel_rest(geo.WHEEL_FRONT, geo.TYRE_FRONT, FRONT_RIM,
                           (7.0, 5.5, 2.5), 0.659), False)):
    parts.append(Part(name, "L", [s.moved(turn, shift) for s in rest],
                      fitted))
  return {"parts": parts, "joints": joints, "carrier": (turn, shift),
          "arms": arms,
          "length": float(np.linalg.norm(F["spring_top"] - low))}


def rack_part(rack: float) -> Part:
  """
  The rack: its housing and the two bushes in it, on the frame, and the bar
  slid rack to the left.
  """
  end = F["rack_end"]
  at = P(end[0], 0.0, end[2])
  slid = at + Y * rack
  out = [sd.Solid(at - Y * RACK_HOUSING_HALF, at + Y * RACK_HOUSING_HALF,
                  0.0220, 0.0165, sd.ALUMINIUM, look="case",
                  fit="rack_clamp", body="case")]
  for side in (1.0, -1.0):
    out.append(sd.Solid(at + Y * side * (RACK_HOUSING_HALF - 0.012),
                        at + Y * side * RACK_HOUSING_HALF, 0.0165,
                        RACK_BAR_R + 0.0001, look="bright", fit="rack_bush",
                        body="case"))
  out.append(sd.Solid(slid - Y * end[1], slid + Y * end[1], RACK_BAR_R,
                      look="bright", fit=("rack_end", "rack_bush"),
                      body="bar"))
  return Part("rack", "", out)
