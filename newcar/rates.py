"""
What the springs do at the wheels, worked out from the parts as drawn: by
virtual work, with the body held and one wheel moved. Heights are of the
tyre's lowest point, so that a wheel's leaning as it travels is counted.
"""
from __future__ import annotations

from functools import lru_cache
from typing import Dict, List, Tuple

import numpy as np

import arb
import assembly
import budget
import front_parts as front
import geometry as geo
import kinematics as kin
import springs

G = 9.82
# the step either way for slopes, metres of rise
H = 1.0e-4
# pieces each solid's mass is spread over along its length
PIECES = 7
UNITS = {"F": springs.FRONT, "R": springs.REAR}
WHEELS = {"F": geo.WHEEL_FRONT, "R": geo.WHEEL_REAR}
TYRES = {"F": geo.TYRE_FRONT, "R": geo.TYRE_REAR}
# the seat the lower collar is given before the weights are known
TRIAL_PERCH = {"F": 0.120, "R": 0.110}


def contact_height(axle: str, got: Dict[str, object]) -> float:
  """The height of the tyre's lowest point, the body standing still."""
  turn, shift = got["carrier"]
  centre = turn @ WHEELS[axle] + shift
  lean = (turn @ np.array((0.0, 1.0, 0.0)))[2]
  return float(centre[2] - TYRES[axle][0] * np.sqrt(1.0 - lean ** 2))


def _points(got: Dict[str, object]) -> Tuple[np.ndarray, np.ndarray]:
  """Every moving piece's mass and place, in a fixed order."""
  masses, places = [], []
  for part in got["parts"]:
    for s in part.solids:
      for k in range(PIECES):
        t = (k + 0.5) / PIECES
        masses.append(s.mass() / PIECES)
        places.append(s.a + (s.b - s.a) * t)
  return np.array(masses), np.array(places)


@lru_cache(maxsize=None)
def motion(corner: str, rise: float, perch: float) -> Dict[str, object]:
  """
  At a rise: the unit's length and its motion ratio (how much it shortens
  for each metre the contact rises), the contact height, what the corner's
  moving parts weigh at the wheel, and how much of their weight goes
  straight to the ground.
  """
  axle = corner[0]
  low, now, high = (assembly.corner(corner, rise + d, 0.0, perch)
                    for d in (-H, 0.0, H))
  zl, z, zh = (contact_height(axle, p) for p in (low, now, high))
  step = zh - zl
  masses, before = _points(low)
  _, after = _points(high)
  speed = (after - before) / step
  return {
    "length": now["length"],
    "ratio": (low["length"] - high["length"]) / step,
    "contact": z,
    # the mass that, at the wheel's speed, moves with the same energy
    "unsprung": float(np.sum(masses * np.sum(speed ** 2, axis=1))),
    # kg of the moving parts' weight the ground carries without the spring
    "lifted": float(np.sum(masses * speed[:, 2])),
    "moving": float(masses.sum()),
    "centre": (masses[:, None] * _points(now)[1]).sum(0) / masses.sum(),
  }


def _middle() -> List[Tuple[float, np.ndarray]]:
  """
  The parts across the middle, taken as riding on the frame: the rack and
  the anti roll bar with its arms and links.
  """
  still = arb.pose(geo.ARB["lug"], geo.ARB["lug"] * np.array((1, -1, 1)))
  parts = [front.rack_part(0.0)] + still["parts"]
  return [(p.mass(), p.centre()) for p in parts]


def lug_ratio() -> float:
  """How far the anti roll bar's lug moves for each metre of wheel."""
  low, high = (assembly.corner("FL", d, 0.0, TRIAL_PERCH["F"])
               for d in (-H, H))
  return float((high["joints"]["arb_lug"][2] - low["joints"]["arb_lug"][2])
               / (contact_height("F", high) - contact_height("F", low)))


def bar_stiffness(hole: int = arb.HOLE) -> float:
  """What the anti roll bar adds at the front, Nm a radian."""
  return arb.roll_stiffness(lug_ratio(), hole)


@lru_cache(maxsize=None)
def weights() -> Dict[str, object]:
  """
  The whole car as it stands, driver aboard: its mass and centre, and what
  each wheel puts on the ground. Each axle's load is shared left and right
  alike by the centre of mass, which leaves no cross weight.
  """
  pieces = [(m, c) for _, m, c in budget.fixed()]
  pieces += _middle()
  still = {}
  for name in assembly.CORNERS:
    still[name] = motion(name, 0.0, TRIAL_PERCH[name[0]])
    pieces.append((still[name]["moving"], still[name]["centre"]))
  total = sum(m for m, _ in pieces)
  centre = sum(m * c for m, c in pieces) / total
  ahead = (centre[0] - geo.X_REAR) / geo.WHEELBASE
  track = (geo.TRACK_FRONT + geo.TRACK_REAR) / 2.0
  leftward = 0.5 + centre[1] / track
  ground = {}
  for name in assembly.CORNERS:
    along = ahead if name[0] == "F" else 1.0 - ahead
    across = leftward if name[1] == "L" else 1.0 - leftward
    ground[name] = total * along * across
  return {"total": float(total), "centre": centre, "front": float(ahead),
          "ground": ground}


@lru_cache(maxsize=None)
def static(corner: str) -> Dict[str, float]:
  """
  The corner as it stands: the spring's force, the seat it needs, the
  sprung mass it carries (as felt at the wheel), and the wheel rate.
  """
  unit = UNITS[corner[0]]
  got = motion(corner, 0.0, TRIAL_PERCH[corner[0]])
  ground = weights()["ground"][corner]
  wheel_force = (ground - got["lifted"]) * G
  force = wheel_force / got["ratio"]
  perch = unit.perch(got["length"], force)
  return {"force": float(force), "perch": float(perch),
          "length": float(got["length"]), "ratio": float(got["ratio"]),
          "wheel_force": float(wheel_force), "ground": float(ground),
          "sprung": float(wheel_force / G),
          "unsprung": float(got["unsprung"]),
          "moving": float(got["moving"])}


def perches() -> Dict[str, float]:
  """The lower seat of each unit, set to its corner's weight."""
  return {n: static(n)["perch"] for n in assembly.CORNERS}


def wheel_force(corner: str, rise: float) -> float:
  """
  The push of spring and stops at the tyre's contact, newtons, with the
  wheel risen by rise and nothing moving.
  """
  unit = UNITS[corner[0]]
  perch = static(corner)["perch"]
  got = motion(corner, rise, TRIAL_PERCH[corner[0]])
  force = (unit.spring_force(got["length"], perch)
           + unit.stop_force(got["length"])
           + unit.droop_force(got["length"]))
  return float(force * got["ratio"])


def curve(corner: str, rises: List[float]) -> List[Dict[str, float]]:
  """Motion ratio, length, wheel force and wheel rate at each rise."""
  out = []
  step = 2.0e-3
  for rise in rises:
    got = motion(corner, rise, TRIAL_PERCH[corner[0]])
    below = motion(corner, rise - step, TRIAL_PERCH[corner[0]])
    above = motion(corner, rise + step, TRIAL_PERCH[corner[0]])
    rate = ((wheel_force(corner, rise + step)
             - wheel_force(corner, rise - step))
            / (above["contact"] - below["contact"]))
    out.append({"rise": rise, "length": got["length"],
                "ratio": got["ratio"], "force": wheel_force(corner, rise),
                "rate": float(rate)})
  return out


def ride(corner: str) -> Dict[str, float]:
  """
  Ride frequency of the sprung mass on the wheel rate, tyre not counted,
  and the damping ratios in bump and in rebound.
  """
  s = static(corner)
  unit = UNITS[corner[0]]
  rate = curve(corner, [0.0])[0]["rate"]
  critical = 2.0 * np.sqrt(rate * s["sprung"])
  at_wheel = s["ratio"] ** 2
  return {"rate": float(rate),
          "frequency": float(np.sqrt(rate / s["sprung"]) / (2.0 * np.pi)),
          "bump": float(unit.bump * at_wheel / critical),
          "rebound": float(unit.rebound * at_wheel / critical),
          "sag": float(G / (2.0 * np.pi) ** 2
                       / (rate / s["sprung"] / (2.0 * np.pi) ** 2))}


def sprung_body() -> Dict[str, object]:
  """The sprung mass, its centre and the unsprung mass at each axle."""
  w = weights()
  pieces = [(m, c) for _, m, c in budget.fixed()]
  pieces += _middle()
  unsprung = {"F": 0.0, "R": 0.0}
  for name in assembly.CORNERS:
    unsprung[name[0]] += static(name)["unsprung"]
  total = sum(m for m, _ in pieces)
  centre = sum(m * c for m, c in pieces) / total
  return {"mass": float(w["total"] - sum(unsprung.values())),
          "height": float(centre[2]), "ahead": float(centre[0]),
          "unsprung": unsprung}


def cornering(extra_front: float = 0.0, extra_rear: float = 0.0,
              pull: float = 1.0) -> Dict[str, float]:
  """
  Steady cornering at pull g, springs and links only (the tyres taken as
  rigid): the roll angle, degrees, each axle's roll stiffness, Nm a degree,
  each axle's load transfer, N, and the front's share of it. extra is any
  anti roll bar's stiffness, Nm a radian.
  """
  body = sprung_body()
  front_share = (body["ahead"] - geo.X_REAR) / geo.WHEELBASE
  shares = {"F": front_share, "R": 1.0 - front_share}
  centres = {
    "F": kin.roll_centre(geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
    "R": kin.roll_centre(geo.rear_links(geo.REAR), geo.WHEEL_REAR)}
  tracks = {"F": geo.TRACK_FRONT, "R": geo.TRACK_REAR}
  stiff = {}
  for axle, extra in (("F", extra_front), ("R", extra_rear)):
    rate = (ride(axle + "L")["rate"] + ride(axle + "R")["rate"]) / 2.0
    stiff[axle] = rate * tracks[axle] ** 2 / 2.0 + extra
  axis = sum(shares[a] * centres[a] for a in "FR")
  arm = body["height"] - axis
  mass = body["mass"]
  roll = (mass * pull * G * arm
          / (stiff["F"] + stiff["R"] - mass * G * arm))
  moved = {}
  for axle in "FR":
    wheel = float(WHEELS[axle][2])
    loose = body["unsprung"][axle] * pull * G * wheel
    moved[axle] = (stiff[axle] * roll + loose
                   + mass * shares[axle] * pull * G * centres[axle]
                   ) / tracks[axle]
  return {"roll": float(np.degrees(roll)),
          "front_stiffness": float(np.radians(stiff["F"])),
          "rear_stiffness": float(np.radians(stiff["R"])),
          "front_moved": float(moved["F"]), "rear_moved": float(moved["R"]),
          "front_share": float(moved["F"] / (moved["F"] + moved["R"])),
          "weight_front": float(weights()["front"]),
          "arm": float(arm)}
