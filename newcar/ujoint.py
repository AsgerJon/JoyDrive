"""
A universal joint's pieces: a yoke's two eyes with the needle bearing cap
pressed into each and the circlip that keeps it, the arms back to the
yoke's boss, and the cross whose four trunnions run in the caps. The caps
are 23.8 mm across, as the Spicer 1000 series cross's are listed. Its
torque rating was not found and is not claimed. Distances are from the
joint's middle.

Fits are named joint:s+ and so on: s the shaft's yoke, y the other one,
and + or - which end of its pin.
"""
from __future__ import annotations

from typing import List

import numpy as np

import solid as sd

# the trunnion's radius and half length
TRUNNION_R, TRUNNION_END = 0.0070, 0.0295
# the cap: from, to (its closed end), skin and bore, and the end's thickness
CAP_FROM, CAP_TO, CAP_R, CAP_BORE, CAP_END = (0.0178, 0.0295, 0.0119,
                                              0.0071, 0.0015)
# the eye: from, to, skin and bore; the circlip in its outer end
EYE_FROM, EYE_TO, EYE_R, EYE_BORE = 0.0200, 0.0322, 0.0180, 0.0120
CLIP_BORE = 0.0095
# the arms: where they leave the eyes and where they reach the boss
ARM_R = 0.0065
ARM_FROM = (0.026, 0.019)
ARM_TO = (0.016, 0.0288)


def yoke(centre: np.ndarray, axis: np.ndarray, back: np.ndarray,
         joint: str, who: str, body: str = "") -> List[sd.Solid]:
  """
  A yoke: its pin along axis, its boss lying back from the joint. The boss
  itself is the caller's, and reaches to ARM_TO.
  """
  out = []
  for k, tag in ((1.0, "+"), (-1.0, "-")):
    name = f"{joint}:{who}{tag}"
    a = axis * k

    def at(d: float, aside: float = 0.0) -> np.ndarray:
      return centre + a * d + back * aside

    out += [
      sd.Solid(at(EYE_FROM), at(EYE_TO), EYE_R, EYE_BORE, look="bright",
               fit=name, body=body),
      sd.Solid(at(CAP_FROM), at(CAP_TO), CAP_R, CAP_BORE, look="bearing",
               fit=name, body=body),
      sd.Solid(at(CAP_TO), at(CAP_TO + CAP_END), CAP_R, look="bearing",
               fit=name, body=body),
      sd.Solid(at(CAP_TO + CAP_END), at(EYE_TO), EYE_BORE, CLIP_BORE,
               look="spider", fit=name, body=body),
      sd.Solid(at(ARM_FROM[0], ARM_FROM[1]), at(ARM_TO[0], ARM_TO[1]),
               ARM_R, look="bright", body=body),
    ]
  return out


def cross(centre: np.ndarray, shaft_axis: np.ndarray,
          other_axis: np.ndarray, joint: str) -> List[sd.Solid]:
  """The cross: the shaft yoke's pin and the other yoke's, square."""
  return [
    sd.Solid(centre - axis * TRUNNION_END, centre + axis * TRUNNION_END,
             TRUNNION_R, look="steel",
             fit=(f"{joint}:{who}+", f"{joint}:{who}-"))
    for axis, who in ((shaft_axis, "s"), (other_axis, "y"))]
