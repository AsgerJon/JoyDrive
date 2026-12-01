"""
How a wheel carrier moves on its links, in three dimensions. The frame is
the car's: x forward, y left, z up from the ground, metres. The carrier
(upright or hub carrier) is one rigid body. Five constraints from its
links leave it one freedom, the rise of the wheel; the sixth equation sets
that rise. All points are given as the car stands.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Sequence, Tuple

import numpy as np

Place = Callable[[np.ndarray], np.ndarray]
Constraint = Callable[[Place], np.ndarray]


def point(x: float, y: float, z: float) -> np.ndarray:
  """A point of the car."""
  return np.array((x, y, z), dtype=float)


def rod(on_frame: np.ndarray, on_carrier: np.ndarray) -> Constraint:
  """A link of fixed length from a point of the frame to the carrier."""
  long = np.linalg.norm(on_carrier - on_frame)

  def miss(place: Place) -> np.ndarray:
    return np.array([np.linalg.norm(place(on_carrier) - on_frame) - long])

  return miss


def strut(top: np.ndarray, low: np.ndarray) -> Constraint:
  """
  A strut tube fixed in the carrier, from low toward top, that slides and
  turns freely in the frame's joint at top: top stays on the tube's line.
  """
  axis = (top - low) / np.linalg.norm(top - low)
  across = np.cross(axis, (1.0, 0.0, 0.0))
  across /= np.linalg.norm(across)
  other = np.cross(axis, across)

  def miss(place: Place) -> np.ndarray:
    base = place(low)
    off = top - base
    return np.array([off @ (place(low + across) - base),
                     off @ (place(low + other) - base)])

  return miss


def _rotation(turn: np.ndarray) -> np.ndarray:
  angle = np.linalg.norm(turn)
  if angle < 1.0e-12:
    return np.eye(3)
  k = turn / angle
  cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]],
                    [-k[1], k[0], 0.0]])
  return (np.eye(3) + np.sin(angle) * cross
          + (1.0 - np.cos(angle)) * cross @ cross)


def _placer(centre: np.ndarray, state: np.ndarray) -> Place:
  turned = _rotation(state[3:])
  return lambda p: centre + state[:3] + turned @ (p - centre)


def pose(links: Sequence[Constraint], centre: np.ndarray, rise: float,
         start: np.ndarray = np.zeros(6)) -> np.ndarray:
  """
  The carrier with the wheel centre risen by rise: its move and turn about
  the wheel centre, six numbers. Raises if the links cannot reach there.
  """
  state = start.copy()

  def misses(s: np.ndarray) -> np.ndarray:
    place = _placer(centre, s)
    found = [f(place) for f in links]
    found.append(np.array([place(centre)[2] - centre[2] - rise]))
    return np.concatenate(found)

  for _ in range(80):
    miss = misses(state)
    if miss.size != 6:
      raise ValueError(f"the links make {miss.size - 1} constraints, not 5")
    if np.abs(miss).max() < 1.0e-11:
      return state
    slope = np.empty((6, 6))
    for k in range(6):
      step = np.zeros(6)
      step[k] = 1.0e-7
      slope[:, k] = (misses(state + step) - misses(state - step)) / 2.0e-7
    state = state - np.linalg.solve(slope, miss)
  raise ValueError(f"the suspension cannot reach a rise of {rise} m")


def placer(links: Sequence[Constraint], centre: np.ndarray,
           rise: float) -> Place:
  """Where each point of the carrier is with the wheel risen by rise."""
  return _placer(centre, pose(links, centre, rise))


Move = Tuple[np.ndarray, np.ndarray]


def motion(links: Sequence[Constraint], centre: np.ndarray,
           rise: float) -> Move:
  """The carrier's rigid motion at a rise, as p -> turn @ p + shift."""
  state = pose(links, centre, rise)
  turn = _rotation(state[3:])
  return turn, centre + state[:3] - turn @ centre


def turn_between(before: np.ndarray, after: np.ndarray) -> np.ndarray:
  """The smallest rotation that turns one direction into another."""
  u = before / np.linalg.norm(before)
  v = after / np.linalg.norm(after)
  axis = np.cross(u, v)
  sine = np.linalg.norm(axis)
  if sine < 1.0e-15:
    if u @ v < 0.0:
      raise ValueError("no smallest rotation between opposite directions")
    return np.eye(3)
  return _rotation(axis / sine * np.arctan2(sine, u @ v))


def about(turn: np.ndarray, held: np.ndarray,
          gone: np.ndarray) -> Move:
  """The motion that turns by turn and takes the point held to gone."""
  return turn, gone - turn @ held


def fit(before: Sequence[np.ndarray], after: Sequence[np.ndarray]) -> Move:
  """
  The rigid motion best taking three or more points to where they have gone.
  The caller checks the miss: for a rigid part it is nothing.
  """
  a, b = np.array(before), np.array(after)
  ma, mb = a.mean(axis=0), b.mean(axis=0)
  left, _, right = np.linalg.svd((a - ma).T @ (b - mb))
  flip = np.diag((1.0, 1.0, np.linalg.det(right.T @ left.T)))
  turn = right.T @ flip @ left.T
  return turn, mb - turn @ ma


def wheel_angles(place: Place, centre: np.ndarray) -> Dict[str, float]:
  """
  Camber and toe of a left wheel, degrees, from how its carrier has turned
  from the way it stands: camber negative with the top leaning in, toe
  positive with the front pointing in.
  """
  axle = place(centre + point(0.0, 1.0, 0.0)) - place(centre)
  up = point(0.0, 0.0, 1.0) - axle * axle[2]
  ahead = np.cross(axle, point(0.0, 0.0, 1.0))
  return {"camber": float(np.degrees(np.arctan2(up[1], up[2]))),
          "toe": float(-np.degrees(np.arctan2(ahead[1], ahead[0])))}


def roll_centre(links: Sequence[Constraint], centre: np.ndarray,
                rise: float = 0.0) -> float:
  """
  Height of the roll centre in the front view: where the line from the
  tyre's contact patch, square to the way the patch moves, crosses the
  car's middle. The patch is the ground point under the standing wheel.
  """
  patch = point(centre[0], centre[1], 0.0)
  h = 1.0e-5
  low = placer(links, centre, rise - h)(patch)
  high = placer(links, centre, rise + h)(patch)
  now = placer(links, centre, rise)(patch)
  go = high - low
  return float(now[2] + now[1] * go[1] / go[2])


def angle_between(a: np.ndarray, b: np.ndarray) -> float:
  """The angle between two directions, degrees, ignoring their sense."""
  c = abs(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
  return float(np.degrees(np.arccos(min(c, 1.0))))


def sweep(links: Sequence[Constraint], centre: np.ndarray,
          rises: Sequence[float]) -> List[Dict[str, float]]:
  """Camber, toe and roll centre at each rise."""
  out = []
  for rise in rises:
    got = wheel_angles(placer(links, centre, rise), centre)
    got["rise"] = rise
    got["roll_centre"] = roll_centre(links, centre, rise)
    out.append(got)
  return out


def _on_ground(links: Sequence[Constraint], centre: np.ndarray,
               radius: float, slope: float) -> Tuple[float, np.ndarray,
                                                      np.ndarray]:
  """
  The left wheel's rise at which its tyre touches the ground line
  z = slope * y in the car's frame; with it the contact point there and the
  way that point moves as the wheel rises.
  """
  up = point(0.0, -slope, 1.0) / np.hypot(1.0, slope)

  def touch(rise: float) -> Tuple[np.ndarray, Place, np.ndarray]:
    place = placer(links, centre, rise)
    c = place(centre)
    axle = place(centre + point(0.0, 1.0, 0.0)) - c
    down = -(up - axle * (up @ axle))
    spot = c + down / np.linalg.norm(down) * radius
    return spot, place, c

  def gap(rise: float) -> float:
    spot = touch(rise)[0]
    return float(spot[2] - slope * spot[1])

  a, b = 0.0, 0.01
  fa, fb = gap(a), gap(b)
  for _ in range(40):
    if abs(fb) < 1.0e-10:
      break
    a, b, fa = b, b - fb * (b - a) / (fb - fa), fb
    fb = gap(b)
  spot, place, _ = touch(b)
  # the point of the carrier that is at the contact now, and its motion
  turned = _rotation(pose(links, centre, b)[3:])
  own = centre + turned.T @ (spot - place(centre))
  h = 1.0e-5
  go = (placer(links, centre, b + h)(own)
        - placer(links, centre, b - h)(own))
  return float(b), spot, go


def in_roll(links: Sequence[Constraint], centre: np.ndarray, radius: float,
            roll: float) -> Dict[str, float]:
  """
  The axle with the body rolled by roll degrees about its middle line at
  ride height, the left wheel rising: each wheel's rise, camber to the
  ground and toe, and the roll centre, where the lines from the two contact
  patches square to the way they move cross. Height is above the ground,
  across is from the car's middle line, positive left. Where the two lines
  run side by side there is no roll centre, and both are nan.
  """
  slope = float(np.tan(np.radians(roll)))
  out: Dict[str, float] = {"roll": roll}
  lines = []
  for side, tag in ((1.0, "left"), (-1.0, "right")):
    # the right wheel is a left one with the ground tipped the other way
    rise, spot, go = _on_ground(links, centre, radius, slope * side)
    angles = wheel_angles(placer(links, centre, rise), centre)
    out[tag + "_rise"] = rise
    out[tag + "_camber"] = angles["camber"] + side * roll
    out[tag + "_toe"] = angles["toe"]
    mirror = np.array((1.0, side, 1.0))
    lines.append((spot * mirror, go * mirror))
  rows = np.array([[v[1], v[2]] for _, v in lines])
  rhs = np.array([v[1] * p[1] + v[2] * p[2] for p, v in lines])
  if abs(np.linalg.det(rows)) < 1.0e-9 * np.prod(
      np.linalg.norm(rows, axis=1)):
    y, z = np.nan, np.nan
  else:
    y, z = np.linalg.solve(rows, rhs)
  out["roll_centre"] = float((z - slope * y) / np.hypot(1.0, slope))
  out["roll_centre_across"] = float(y)
  return out
