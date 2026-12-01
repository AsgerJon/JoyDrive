"""
The suspension calculator against cases with known answers. Run:
  python3 -B newcar/test_kinematics.py
"""
from __future__ import annotations

import sys
from typing import List

import numpy as np

import kinematics as kin

P = kin.point
CENTRE = P(0.0, 0.65, 0.35)


def _expect(what: str, got: float, want: float, within: float) -> int:
  ok = abs(got - want) <= within
  print(f"{'ok ' if ok else 'BAD'} {what}: {got:.5f}, expected {want:.5f}")
  return 0 if ok else 1


def _wishbones(lower_in: tuple, lower_out: tuple, upper_in: tuple,
               upper_out: tuple, tie_in: tuple, tie_out: tuple
               ) -> List[kin.Constraint]:
  """Arms pivoting about axes along x, and a tie rod beside them."""
  links = []
  for (yi, zi), (yo, zo) in ((lower_in, lower_out), (upper_in, upper_out)):
    out = P(0.0, yo, zo)
    links += [kin.rod(P(0.2, yi, zi), out), kin.rod(P(-0.2, yi, zi), out)]
  links.append(kin.rod(P(0.15, *tie_in), P(0.15, *tie_out)))
  return links


def _strut(top: tuple, low: tuple, link_in: tuple, link_out: tuple
           ) -> List[kin.Constraint]:
  """
  A strut and one lateral link, held fore and aft by a long link along x
  and in toe by a second link beside the first.
  """
  return [kin.strut(P(0.0, *top), P(0.0, *low)),
          kin.rod(P(0.0, *link_in), P(0.0, *link_out)),
          kin.rod(P(0.2, *link_in), P(0.2, *link_out)),
          kin.rod(P(40.0, *link_out), P(0.0, *link_out))]


def main() -> int:
  """Run every case; return how many failed."""
  bad = 0
  # level arms of one length: the wheel never leans or steers, and the
  # roll centre lies on the ground
  level = _wishbones((0.2, 0.2), (0.6, 0.2), (0.2, 0.5), (0.6, 0.5),
                     (0.2, 0.35), (0.6, 0.35))
  for rise in (-0.08, 0.05, 0.1):
    got = kin.wheel_angles(kin.placer(level, CENTRE, rise), CENTRE)
    bad += _expect(f"level arms, camber at {rise:+.2f}", got["camber"], 0.0,
                   1e-6)
    bad += _expect(f"level arms, toe at {rise:+.2f}", got["toe"], 0.0, 1e-6)
  bad += _expect("level arms, roll centre", kin.roll_centre(level, CENTRE),
                 0.0, 1e-4)
  # arms and tie rod whose lines all meet at (-0.5, 0.2) in the front view
  meet = (-0.5, 0.2)

  def inner(out: tuple) -> tuple:
    f = (0.2 - meet[0]) / (out[0] - meet[0])
    return (0.2, meet[1] + (out[1] - meet[1]) * f)

  aimed = _wishbones((0.2, 0.2), (0.6, 0.2), inner((0.6, 0.45)), (0.6, 0.45),
                     inner((0.6, 0.325)), (0.6, 0.325))
  want = meet[1] * 0.65 / (0.65 - meet[0])
  bad += _expect("arms meeting at a point, roll centre",
                 kin.roll_centre(aimed, CENTRE), want, 1e-4)
  # about that pole the wheel leans in by one radian for each pole length
  # of rise
  small = kin.wheel_angles(kin.placer(aimed, CENTRE, 1e-4), CENTRE)
  bad += _expect("arms meeting at a point, camber rate, deg/m",
                 small["camber"] / 1e-4,
                 -float(np.degrees(1.0 / (0.65 - meet[0]))), 0.05)
  # an upright strut and a level link: the contact patch moves straight up
  plain = _strut((0.5, 0.9), (0.5, 0.4), (0.1, 0.35), (0.55, 0.35))
  bad += _expect("upright strut, level link, roll centre",
                 kin.roll_centre(plain, CENTRE), 0.0, 1e-3)
  # a link falling toward the wheel lifts the roll centre: the pole is where
  # the link's line meets the level line through the strut's top
  falls = _strut((0.5, 0.9), (0.5, 0.4), (0.1, 0.45), (0.55, 0.35))
  slope = (0.35 - 0.45) / (0.55 - 0.1)
  pole = 0.1 + (0.9 - 0.45) / slope
  bad += _expect("upright strut, falling link, roll centre",
                 kin.roll_centre(falls, CENTRE), 0.9 * 0.65 / (0.65 - pole),
                 1e-3)
  # a tie rod too short steers the wheel as it rises
  steers = _wishbones((0.2, 0.2), (0.6, 0.2), (0.2, 0.5), (0.6, 0.5),
                      (0.4, 0.35), (0.6, 0.35))
  turned = kin.wheel_angles(kin.placer(steers, CENTRE, 0.08), CENTRE)
  if abs(turned["toe"]) > 0.2:
    print(f"ok  a short tie rod steers the wheel: {turned['toe']:+.2f} deg")
  else:
    print("BAD a short tie rod should steer the wheel as it rises")
    bad += 1
  # in roll: level arms of one length keep each wheel square to the body, so
  # the wheel leans to the ground by the body's roll; the roll centre stays
  # on the ground in the middle
  got = kin.in_roll(level, CENTRE, 0.35, 2.0)
  bad += _expect("level arms in roll, left camber to ground",
                 got["left_camber"], 2.0, 1e-6)
  if np.isnan(got["roll_centre"]):
    print("ok  level arms in roll have no roll centre: the lines are level")
  else:
    print(f"BAD level arms in roll: a roll centre {got['roll_centre']}")
    bad += 1
  # arms meeting at a point: at no roll the roll centre in roll is the one
  # found from heave, on the middle line
  still = kin.in_roll(aimed, CENTRE, 0.35, 1.0e-4)
  bad += _expect("roll centre at no roll matches heave, height",
                 still["roll_centre"], want, 1e-4)
  if abs(still["roll_centre_across"]) > 5e-3:
    print(f"BAD at no roll the roll centre should be on the middle line: "
          f"{still['roll_centre_across']:.4f}")
    bad += 1
  else:
    print(f"ok  at no roll it is on the middle line: "
          f"{1000 * still['roll_centre_across']:+.2f} mm")
  # links that do not hold the carrier fully are refused
  try:
    kin.pose(level[:-1], CENTRE, 0.0)
    print("BAD a carrier held by four links was accepted")
    bad += 1
  except ValueError:
    print("ok  a carrier held by four links is refused")
  print(f"--- problems: {bad}")
  return bad


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
