"""
A single row tapered roller bearing, drawn from its catalogue boundary
sizes, with its catalogue load ratings. The inside is drawn to those
sizes (the raceways, the rollers on their angle, the cage), not copied from
a maker's drawing, which is not published.
"""
from __future__ import annotations

import math
from typing import Dict, List, Tuple

import numpy as np

import lathe
import solid as sd

# SKF's product pages (read 2026-11-29): bore, outside diameter and width in
# metres; dynamic and static ratings, newtons; the load factors e, Y, Y0
CATALOGUE: Dict[str, tuple] = {
  "32006 X": (0.030, 0.055, 0.017, 43900.0, 44000.0, 0.43, 1.4, 0.8),
  "32007 X": (0.035, 0.062, 0.018, 52300.0, 54000.0, 0.46, 1.3, 0.7),
}
# how far in from the cone's back face the bearing's reaction acts on the
# shaft, metres, where a maker publishes it: NTN lists 3.5 mm for its
# 4T-32006X (Timken 3.3 mm for its own); SKF's page gave none. The larger
# figure brings a back to back pair's points closer, the harder case
EFFECTIVE: Dict[str, float] = {"32006 X": 0.0035}
# the angle of the rollers' axes to the bearing's, as drawn; e = 0.43 puts
# the contact angle near 16 degrees (e = 1.5 tan of it)
ROLLER_ANGLE = math.radians(14.0)
# play left between the rollers and the raceways
ROLL_PLAY = 0.00005


class TaperBearing:
  """
  A bearing named in CATALOGUE. Its solids are placed from the middle of its
  cone's back face (the end the rollers are wider at), toward the other
  end.
  """

  def __init__(self, name: str) -> None:
    if name not in CATALOGUE:
      raise ValueError(f"no bearing {name!r} in the catalogue")
    self.name = name
    (self.bore, self.outside, self.width, self.dynamic, self.static,
     self.limit, self.axial, self.axial_static) = CATALOGUE[name]
    section = (self.outside - self.bore) / 2.0
    self.pitch = (self.outside + self.bore) / 4.0
    self.roller = 0.25 * section
    self.rib = 0.0030
    self.cone_wide = 0.94 * self.width
    # the cup is shorter than the bearing and stands toward the far end
    self.cup_from = 0.24 * self.width
    self.roller_long = 0.58 * self.width

  def axis_radius(self, z: float) -> float:
    """How far out the rollers' axes are, z from the back face."""
    return self.pitch - (z - self.width / 2.0) * math.tan(ROLLER_ANGLE)

  def _race(self, z: float, side: float) -> float:
    off = self.roller / math.cos(ROLLER_ANGLE) + ROLL_PLAY
    return self.axis_radius(z) + side * off

  def offset(self) -> float:
    """
    From the bearing's middle toward its cone's back face: where its
    reaction acts on the shaft (the pressure centre), from the maker's
    published figure.
    """
    if self.name not in EFFECTIVE:
      raise ValueError(f"no published load centre for {self.name}")
    return self.width / 2.0 - EFFECTIVE[self.name]

  def rollers(self) -> int:
    """How many rollers fit round it."""
    start, end = self.roller_span()
    round_ = 2.0 * math.pi * self.axis_radius((start + end) / 2.0)
    return int(round_ / (2.0 * self.roller + 0.0006))

  def roller_span(self) -> Tuple[float, float]:
    """Where along the bearing the rollers' axes run."""
    start = (self.rib + self.roller * math.sin(ROLLER_ANGLE) + 0.0001)
    return start, start + self.roller_long

  def solids(self, back: np.ndarray, toward: np.ndarray, fit: str,
             cup_body: str, cone_body: str, cage_body: str
             ) -> Dict[str, List[sd.Solid]]:
    """
    The cup, the cone and the rollers with their cage, as three lists. fit
    names the bearing: its own parts bear on one another, the cup on its
    seat fit + " seat" and the cone on the shaft fit + " shaft".
    """
    u = toward / np.linalg.norm(toward)

    def at(z: float) -> np.ndarray:
      return back + u * z

    zc, wide = self.cup_from, self.width
    cup = lathe.Lathe(at(zc), at(wide), [
      (0.0, self._race(zc, 1.0)), (wide - zc, self._race(wide, 1.0)),
      (wide - zc, self.outside / 2.0), (0.0, self.outside / 2.0)],
      look="bearing", fit=(fit, fit + " seat"), body=cup_body)
    rib_r = self._race(self.rib, -1.0) + 0.55 * self.roller
    b = self.cone_wide
    cone = lathe.Lathe(at(0.0), at(b), [
      (0.0, self.bore / 2.0), (0.0, rib_r), (self.rib, rib_r),
      (self.rib, self._race(self.rib, -1.0)), (b, self._race(b, -1.0)),
      (b, self.bore / 2.0)],
      look="bearing", fit=(fit, fit + " shaft"), body=cone_body)
    first = np.cross(u, (0.0, 0.0, 1.0))
    if np.linalg.norm(first) < 0.1:
      first = np.cross(u, (1.0, 0.0, 0.0))
    first /= np.linalg.norm(first)
    second = np.cross(u, first)
    start, end = self.roller_span()
    # the rollers and cage are within the bearing, and share its fits
    inside = (fit, fit + " seat", fit + " shaft")
    rolls: List[sd.Solid] = []
    for k in range(self.rollers()):
      turn = 2.0 * math.pi * k / self.rollers()
      out = first * math.cos(turn) + second * math.sin(turn)
      rolls.append(sd.Solid(at(start) + out * self.axis_radius(start),
                            at(end) + out * self.axis_radius(end),
                            self.roller, look="bright", fit=inside,
                            body=cage_body))
    mid = end + 0.0006
    r = self.axis_radius(mid)
    rolls.append(sd.Solid(at(end), at(end + 0.0012), r + 0.35 * self.roller,
                          r - 0.35 * self.roller, look="cage", fit=inside,
                          body=cage_body))
    return {"cup": [cup], "cone": [cone], "rollers": rolls}

  def equivalent(self, radial: float, axial: float) -> Tuple[float, float]:
    """The dynamic and static equivalent loads, SKF's formulas."""
    ratio = axial / radial if radial > 0.0 else float("inf")
    dynamic = (radial if ratio <= self.limit
               else 0.4 * radial + self.axial * axial)
    static = max(radial, 0.5 * radial + self.axial_static * axial)
    return dynamic, static
