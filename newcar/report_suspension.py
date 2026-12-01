"""
The suspension's behaviour over its travel, for both axles. Run:
  python3 -B newcar/report_suspension.py
"""
from __future__ import annotations

import numpy as np

import geometry as geo
import kinematics as kin


def table() -> None:
  """Print camber, toe, roll centre and shaft angles over the travel."""
  rises = (-geo.TRAVEL, -0.050, -0.035, -0.018, 0.0, 0.018, 0.035, 0.050,
           geo.TRAVEL)
  for name, links, centre in (
      ("front", geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
      ("rear", geo.rear_links(geo.REAR), geo.WHEEL_REAR)):
    print(f"{name}: wheel travel mm | camber deg | toe-in deg | roll centre "
          "mm" + (" | shaft joints inner, outer deg" if name == "rear"
                  else ""))
    for got in kin.sweep(links, centre, rises):
      line = (f"  {1000 * got['rise']:+5.0f} | {got['camber']:+6.2f} | "
              f"{got['toe']:+6.3f} | {1000 * got['roll_centre']:+6.0f}")
      if name == "rear":
        a = geo.shaft_angles(geo.REAR, got["rise"])
        line += f" | {a['inner']:5.1f}, {a['outer']:5.1f}"
      print(line)


def roll_table() -> None:
  """Print both axles with the body rolled at ride height."""
  for name, links, centre in (
      ("front", geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
      ("rear", geo.rear_links(geo.REAR), geo.WHEEL_REAR)):
    print(f"{name} in roll (left wheel rising): roll deg | roll centre "
          "height mm | across mm, per degree | toe-in outer, inner deg | "
          "camber to ground outer, inner deg")
    for roll in (0.001, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
      got = kin.in_roll(links, centre, centre[2], roll)
      rate = got["roll_centre_across"] / roll
      print(f"  {roll:4.1f} | {1000 * got['roll_centre']:+6.1f} | "
            f"{1000 * got['roll_centre_across']:+7.1f}, "
            f"{1000 * rate:+6.1f} | {got['left_toe']:+.3f}, "
            f"{got['right_toe']:+.3f} | {got['left_camber']:+.2f}, "
            f"{got['right_camber']:+.2f}")


if __name__ == "__main__":
  table()
  roll_table()
