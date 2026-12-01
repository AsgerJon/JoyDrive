"""
The suspension against its targets, over the travel and in roll. Run:
  python3 -B newcar/check_suspension.py
Exits non zero on any miss. The rear's targets are the reviewer's
(messages 88 and 97 of the review), the front's the design's own.
"""
from __future__ import annotations

import sys
from typing import List

import numpy as np

import geometry as geo
import kinematics as kin

RISES = np.linspace(-geo.TRAVEL, geo.TRAVEL, 9)
# most the contact roll centre may move sideways, metres a degree of roll
ACROSS_MOST = 0.050
# most either universal joint of a half shaft may bend, degrees
JOINT_MOST = 12.0


def faults() -> List[str]:
  """Every target missed, with the figure found."""
  out: List[str] = []
  front = geo.front_links(geo.FRONT)
  rear = geo.rear_links(geo.REAR)
  for got in kin.sweep(front, geo.WHEEL_FRONT, RISES):
    if abs(got["toe"]) > 0.05:
      out.append(f"front toe {got['toe']:+.3f} deg at "
                 f"{1000 * got['rise']:+.0f} mm")
  rest_front = kin.roll_centre(front, geo.WHEEL_FRONT)
  rest_rear = kin.roll_centre(rear, geo.WHEEL_REAR)
  if not 0.100 <= rest_rear <= 0.150:
    out.append(f"rear roll centre at {1000 * rest_rear:.0f} mm, not 100-150")
  if not rest_rear > rest_front > 0.0:
    out.append("the rear roll centre should be above the front, and both "
               "above ground")
  bump = kin.sweep(rear, geo.WHEEL_REAR, np.linspace(0.005, geo.TRAVEL, 7))
  if max(g["camber"] for g in bump) > 0.0:
    out.append("the rear wheel leans out somewhere in bump")
  toe = kin.wheel_angles(kin.placer(rear, geo.WHEEL_REAR, 0.050),
                         geo.WHEEL_REAR)["toe"]
  if not 0.0 <= toe <= 0.1:
    out.append(f"rear toe {toe:+.3f} deg at 50 mm bump, not 0 to +0.1")
  for rise in (-geo.TRAVEL, geo.TRAVEL):
    a = geo.shaft_angles(geo.REAR, rise)
    if max(a.values()) > JOINT_MOST:
      out.append(f"a half shaft joint bends {max(a.values()):.1f} deg")
  if max(geo.shaft_angles(geo.REAR, 0.0).values()) > 1.0:
    out.append("the half shaft is not level as the car stands")
  for name, links, centre in (("front", front, geo.WHEEL_FRONT),
                              ("rear", rear, geo.WHEEL_REAR)):
    for roll in (1.0, 2.0, 3.0):
      got = kin.in_roll(links, centre, centre[2], roll)
      rate = abs(got["roll_centre_across"]) / roll
      if not rate <= ACROSS_MOST:
        out.append(f"{name} roll centre moves {1000 * rate:.0f} mm a degree "
                   f"sideways at {roll:.0f} deg of roll")
  outer = kin.in_roll(rear, geo.WHEEL_REAR, geo.WHEEL_REAR[2], 2.0)
  # the left wheel is the outer one: both rear wheels must steer into the
  # turn, the outer toeing in and the inner out
  if not (outer["left_toe"] >= 0.0 >= outer["right_toe"]):
    out.append("in roll the rear wheels steer the tail out of the turn")
  return out


def main() -> int:
  """Print the misses; return how many."""
  found = faults()
  for line in found:
    print("FAIL " + line)
  print(f"--- problems: {len(found)}")
  return len(found)


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
