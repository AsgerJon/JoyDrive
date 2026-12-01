"""
What the wheel bearings bear, from the stated load cases, by statics on the
two pressure centres, and SKF's formulas for a back to back taper pair.

Load cases (the reviewer's, message 97 of the review), at the tyre's
contact, for the heavier wheel of the axle: a 3 g bump; braking at 1.5 g;
cornering at 1.5 g on the outer wheel, its share of the load moved across
included; that cornering with a further 1 g of bump at once; and, driving
the rear, 1 g. Life is figured over a duty at 150 km/h: half straight, a
fifth each way cornering at 1 g and a tenth braking at 1 g (driving, at the
rear).
"""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

import bearing
import geometry as geo
import rates

Force = Tuple[float, float, float]
# metres a second, for the life in hours
SPEED = 150.0 / 3.6


def cases(axle: str) -> Dict[str, Force]:
  """The load cases: (fore and aft, inward, up) at the contact, newtons."""
  w = rates.weights()
  g = rates.G
  front = axle == "F"
  stand = max(v for k, v in w["ground"].items() if k[0] == axle) * g
  pitch = w["total"] * g * w["centre"][2] / geo.WHEELBASE / 2.0
  moved = rates.cornering(rates.bar_stiffness(), pull=1.5)[
    "front_moved" if front else "rear_moved"]
  braking = stand + (1.5 if front else -1.5) * pitch
  outer = stand + moved
  out = {
    "3 g bump": (0.0, 0.0, 3.0 * stand),
    "braking 1.5 g": (1.5 * braking, 0.0, braking),
    "cornering 1.5 g": (0.0, 1.5 * outer, outer),
    "cornering 1.5 g with 1 g of bump": (0.0, 1.5 * (outer + stand),
                                         outer + stand),
  }
  if not front:
    drive = stand + pitch
    out["driving 1 g"] = (drive, 0.0, drive)
  return out


def duty(axle: str) -> List[Tuple[float, Force]]:
  """The shares of the running time and the loads at the contact."""
  w = rates.weights()
  front = axle == "F"
  stand = max(v for k, v in w["ground"].items() if k[0] == axle) * rates.G
  pitch = w["total"] * rates.G * w["centre"][2] / geo.WHEELBASE / 2.0
  moved = rates.cornering(rates.bar_stiffness(), pull=1.0)[
    "front_moved" if front else "rear_moved"]
  outer, inner = stand + moved, max(stand - moved, 0.0)
  slow = stand + (pitch if front else pitch)
  return [(0.5, (0.0, 0.0, stand)), (0.2, (0.0, outer, outer)),
          (0.2, (0.0, -inner, inner)), (0.1, (slow, 0.0, slow))]


def radial(force: Force, centres: Tuple[float, float], plane: float,
           reach: float) -> Tuple[float, float, float]:
  """
  The two bearings' radial loads, inner then outer, and the thrust, from a
  force at the contact: reach below the axle, in the wheel's middle plane
  at plane along it, on bearings whose pressure centres are at centres.
  """
  ahead, inward, up = force
  inner, outer = centres
  apart = outer - inner
  lean = (up * (plane - inner) - inward * reach) / apart
  push = ahead * (plane - inner) / apart
  return (float(np.hypot(ahead - push, up - lean)),
          float(np.hypot(push, lean)), abs(inward))


def pair(first: float, second: float, thrust: float,
         a: bearing.TaperBearing, b: bearing.TaperBearing
         ) -> Tuple[Tuple[float, float], Tuple[float, float]]:
  """
  Each of a back to back pair's equivalent loads (dynamic, static), the
  second one taking the outside thrust. first and second are radial.
  """
  own = 0.5 * first / a.axial
  if own + thrust >= 0.5 * second / b.axial:
    axial_a, axial_b = own, own + thrust
  else:
    axial_b = 0.5 * second / b.axial
    axial_a = axial_b - thrust
  return a.equivalent(first, axial_a), b.equivalent(second, axial_b)


def both_ways(force: Force, centres: tuple, plane: float, reach: float,
              inner: bearing.TaperBearing, outer: bearing.TaperBearing
              ) -> Tuple[Tuple[float, float], Tuple[float, float]]:
  """
  The worst equivalent loads on the inner and the outer bearing, whichever
  of the two takes the thrust.
  """
  near, far, thrust = radial(force, centres, plane, reach)
  out_a, in_a = pair(far, near, thrust, outer, inner)
  in_b, out_b = pair(near, far, thrust, inner, outer)
  return (tuple(max(p, q) for p, q in zip(in_a, in_b)),
          tuple(max(p, q) for p, q in zip(out_a, out_b)))


def figures(axle: str, centres: tuple, plane: float,
            inner: bearing.TaperBearing, outer: bearing.TaperBearing
            ) -> Dict[str, object]:
  """
  Each case's static safety, C0 over the equivalent load, for the inner and
  the outer bearing, and each bearing's life in hours over the duty.
  """
  wheel = geo.WHEEL_FRONT if axle == "F" else geo.WHEEL_REAR
  reach = float(wheel[2])
  safety = {}
  for name, force in cases(axle).items():
    got = both_ways(force, centres, plane, reach, inner, outer)
    safety[name] = (inner.static / got[0][1], outer.static / got[1][1])
  sums = [0.0, 0.0]
  for share, force in duty(axle):
    got = both_ways(force, centres, plane, reach, inner, outer)
    for k in range(2):
      sums[k] += share * got[k][0] ** (10.0 / 3.0)
  turns = SPEED / (2.0 * np.pi * reach) * 3600.0
  life = [float((b.dynamic ** (10.0 / 3.0) / s) * 1.0e6 / turns)
          for b, s in zip((inner, outer), sums)]
  return {"safety": safety, "hours": tuple(life)}
