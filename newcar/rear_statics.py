"""
The forces on the left rear corner's moving end under a load at the tyre,
by statics of the carrier with its axle, hub and wheel as one body.

It is held in three ways. The strut: its rod hangs from the top bearing,
which takes no moment, so the strut's whole push (the spring's along it,
the guides' across it) acts through the bearing's middle. The radius arm:
a rod end at the frame and a hinge on the carrier, so its force acts
through the rod end and has no moment about the hinge. The half shaft:
with a joint at each end it pulls or pushes only along the line of its two
crosses. That is six unknowns for six equations.

Driving, the half shaft also turns the axle: a couple about the axle that
balances the tyre's pull. Braking, the caliper is on the carrier, so the
pull's moment about the axle goes into the three holders. The small couple a
bent universal joint adds is left out, as are the parts' own weights.
"""
from __future__ import annotations

from typing import Dict

import numpy as np

import geometry as geo
import kinematics as kin
import rear_parts as rear

P = kin.point


def solve(force: tuple, rise: float = 0.0, drive: bool = False
          ) -> Dict[str, object]:
  """
  The holders' forces on the carrier's body, newtons, for a force at the
  left rear tyre's contact given as (ahead, inward, up), with the wheel
  risen by rise. Also each holder's point of action, and the contact.
  """
  turn, shift = kin.motion(geo.rear_links(geo.REAR), geo.WHEEL_REAR, rise)

  def carried(p: np.ndarray) -> np.ndarray:
    return turn @ p + shift

  wheel = carried(geo.WHEEL_REAR)
  contact = P(wheel[0], wheel[1], wheel[2] - float(geo.WHEEL_REAR[2]))
  load = P(force[0], -force[1], force[2])
  top = geo.REAR["strut_top"]
  eye = geo.REAR["arm_frame"]
  pin_in, pin_out = carried(geo.REAR["arm_in"]), carried(geo.REAR["arm_out"])
  hinge = (pin_out - pin_in) / np.linalg.norm(pin_out - pin_in)
  # the directions the arm's force may have: none that turns it about the
  # hinge
  barred = np.cross(hinge, eye - pin_in)
  barred /= np.linalg.norm(barred)
  first = np.cross(barred, (0.0, 1.0, 0.0))
  first /= np.linalg.norm(first)
  second = np.cross(barred, first)
  outer = carried(geo.REAR["hub_joint"])
  along = geo.REAR["diff_flange"] - outer
  along /= np.linalg.norm(along)
  axle = turn @ P(0.0, 1.0, 0.0)
  columns = [(top, P(1.0, 0.0, 0.0)), (top, P(0.0, 1.0, 0.0)),
             (top, P(0.0, 0.0, 1.0)), (eye, first), (eye, second),
             (outer, along)]
  held = np.array([np.concatenate((way, np.cross(at - wheel, way)))
                   for at, way in columns]).T
  outside = np.concatenate((load, np.cross(contact - wheel, load)))
  torque = 0.0
  if drive:
    torque = -float(np.cross(contact - wheel, load) @ axle)
    outside[3:] += torque * axle
  got = np.linalg.solve(held, -outside)
  left = float(np.abs(held @ got + outside).max())
  strut = got[:3]
  strut_axis = turn @ (geo.REAR["strut_top"] - geo.REAR["strut_foot"])
  strut_axis /= np.linalg.norm(strut_axis)
  push = float(-strut @ strut_axis)
  return {
    "strut": strut, "arm": got[3] * first + got[4] * second,
    "shaft": got[5] * along, "tension": float(got[5]),
    "strut_push": push,
    "strut_side": float(np.linalg.norm(strut + push * strut_axis)),
    "strut_axis": strut_axis, "torque": torque, "left": left,
    "at": {"strut": top, "arm": eye, "shaft": outer, "contact": contact,
           "wheel": wheel, "arm_in": pin_in, "arm_out": pin_out,
           "foot": carried(geo.REAR["strut_foot"])},
    "axle": axle, "load": load, "carry": (turn, shift),
    "axis_length": float(np.linalg.norm(rear.AXIS)),
  }
