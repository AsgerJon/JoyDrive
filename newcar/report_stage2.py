"""
Stage 2's figures: the curves over travel and lock from the parts, and what
everything weighs. Run:
  python3 -B newcar/report_stage2.py
"""
from __future__ import annotations

import numpy as np

import arb
import assembly
import check_stage2 as chk
import geometry as geo
import kinematics as kin
import rates
import report_suspension

RISES = (-0.070, -0.0525, -0.035, -0.0175, 0.0, 0.0175, 0.035, 0.0525,
         0.070)


def curves() -> None:
  """Camber, toe, roll centre, motion ratio and wheel rate over travel."""
  for corner, links, centre in (
      ("FL", geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
      ("RL", geo.rear_links(geo.REAR), geo.WHEEL_REAR)):
    print(f"{corner}: travel mm | camber | toe-in | roll centre mm | unit "
          "mm | motion ratio | wheel force N | wheel rate N/mm")
    moved = kin.sweep(links, centre, RISES)
    for got, spring in zip(moved, rates.curve(corner, list(RISES))):
      print(f"  {1000 * got['rise']:+6.1f} | {got['camber']:+5.2f} | "
            f"{got['toe']:+6.3f} | {1000 * got['roll_centre']:+5.0f} | "
            f"{1000 * spring['length']:5.1f} | {spring['ratio']:.3f} | "
            f"{spring['force']:+6.0f} | {spring['rate'] / 1000:6.1f}")


def lock() -> None:
  """The front wheels over the rack's travel and, at lock, over bump."""
  print("steering: rack mm | left wheel angle (left positive) | camber | "
        "toe change from -70 to +70 mm of travel")
  links = geo.FRONT
  for rack in np.linspace(-geo.RACK_LOCK, geo.RACK_LOCK, 7):
    place = kin.placer(geo.front_links(links, rack), geo.WHEEL_FRONT, 0.0)
    got = kin.wheel_angles(place, geo.WHEEL_FRONT)
    spread = [chk.steer(rack, r) - chk.steer(rack)
              for r in (-geo.TRAVEL, geo.TRAVEL)]
    print(f"  {1000 * rack:+4.0f} | {chk.steer(rack):+6.2f} | "
          f"{got['camber']:+5.2f} | {spread[0]:+.3f}, {spread[1]:+.3f}")


def masses() -> None:
  """Each part's mass, and each corner's sprung and unsprung mass."""
  perch = rates.perches()
  posed = assembly.car({}, 0.0, perch)
  print("masses, kg (* guessed, for a later stage)")
  for corner in ("FL", "RL"):
    print(f"  {corner}:")
    for part in posed["corners"][corner]["parts"]:
      mark = "" if part.fitted else " *"
      print(f"    {part.name:16s} {part.mass():6.2f}{mark}")
  middle = [posed["rack"]] + posed["arb"]["parts"]
  print("  across the middle: " + ", ".join(
    f"{p.key()} {p.mass():.2f}" for p in middle))
  w = rates.weights()
  print(f"car with driver and half a tank: {w['total']:.0f} kg, "
        f"{100 * w['front']:.1f}% on the front, centre of mass x "
        f"{w['centre'][0]:+.3f} y {w['centre'][1]:+.3f} z "
        f"{w['centre'][2]:.3f}")
  print("per corner: on the ground | sprung (carried by the spring, as felt"
        " at the wheel) | unsprung (moving mass as felt at the wheel), of "
        "which guessed | spring force N | collar from low eye mm")
  for name in assembly.CORNERS:
    s = rates.static(name)
    guessed = sum(p.mass() for p in posed["corners"][name]["parts"]
                  if not p.fitted)
    print(f"  {name}: {s['ground']:.1f} | {s['sprung']:.1f} | "
          f"{s['unsprung']:.1f}, {guessed:.1f} | {s['force']:.0f} | "
          f"{1000 * s['perch']:.0f}")


def bar() -> None:
  """The anti roll bar's figures."""
  give = arb.give()
  total = sum(give.values())
  print(f"anti roll bar: {2000 * arb.BAR_R:.1f} mm solid, "
        f"{arb.length_in_twist():.3f} m between arms, "
        f"{arb.spring_rate():.0f} Nm a radian in twist; its give is "
        + ", ".join(f"{100 * v / total:.1f}% {k}" for k, v in give.items())
        + "; arm holes "
        + ", ".join(f"{1000 * h:.0f}" for h in arb.HOLES)
        + f" mm; lug moves {rates.lug_ratio():.3f} of the wheel; bearings "
        f"{1000 * arb.spans()[1]:.0f} mm inboard of the drop links")


def main() -> None:
  """Print everything."""
  curves()
  lock()
  report_suspension.roll_table()
  masses()
  bar()
  chk.balance()


if __name__ == "__main__":
  main()
