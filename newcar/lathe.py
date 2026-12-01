"""
A turned shape: a flat profile spun round an axis, as a bearing ring or a
bored casting is. It stands in every way as a Solid does: weighed, judged
for room and drawn from the same profile.
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple, Union

import numpy as np

import solid as sd

Profile = Sequence[Tuple[float, float]]


class Lathe(sd.Solid):
  """
  The profile is a simple closed polygon of (z, r): z along the axis from a
  toward b, r out from it, its z spanning from 0 to the distance a to b.
  Edges lying on the axis are no surface.
  """

  def __init__(self, a: np.ndarray, b: np.ndarray, profile: Profile,
               density: float = sd.STEEL, mass: Optional[float] = None,
               look: str = "steel",
               fit: Union[str, Tuple[str, ...]] = (),
               body: str = "") -> None:
    self.profile = np.array(profile, dtype=float)
    if len(self.profile) < 3 or self.profile[:, 1].min() < 0.0:
      raise ValueError("a profile needs three points, none below the axis")
    long = float(np.linalg.norm(np.array(b) - np.array(a)))
    if (abs(self.profile[:, 0].min()) > 1.0e-9
        or abs(self.profile[:, 0].max() - long) > 1.0e-9):
      raise ValueError("a profile spans its axis from end to end")
    low = float(self.profile[:, 1].min())
    super().__init__(a, b, float(self.profile[:, 1].max()), low, density,
                     mass, look, None, fit, body)
    self._area, self._first, self._moment = self._integrals()
    if self._area <= 0.0:
      raise ValueError("a profile with no area")

  def _integrals(self) -> Tuple[float, float, float]:
    """The profile's area, its integral of r, and of z r."""
    pts = self.profile
    area = first = moment = 0.0
    z0, r0 = pts[0]
    for (z1, r1), (z2, r2) in zip(pts[1:-1], pts[2:]):
      signed = ((z1 - z0) * (r2 - r0) - (z2 - z0) * (r1 - r0)) / 2.0
      zs, rs = (z0, z1, z2), (r0, r1, r2)
      area += signed
      first += signed * sum(rs) / 3.0
      moment += signed / 12.0 * (sum(z * r for z, r in zip(zs, rs))
                                 + sum(zs) * sum(rs))
    flip = 1.0 if area >= 0.0 else -1.0
    return flip * area, flip * first, flip * moment

  def volume(self) -> float:
    """By Pappus: the area times the way its centre goes round."""
    return 2.0 * math.pi * self._first

  def mass(self) -> float:
    """Its mass: given, or from its volume and density."""
    if self.given is not None:
      return float(self.given)
    return self.volume() * self.density

  def centre(self) -> np.ndarray:
    """Its centre of mass, on the axis."""
    return self.a + self.axis() * (self._moment / self._first)

  def reach(self) -> float:
    """The radius of a ball about its centre that holds all of it."""
    along = self._moment / self._first
    return float(math.hypot(max(along, self.long() - along), self.outer))

  def moved(self, turn: np.ndarray, shift: np.ndarray) -> Lathe:
    """The same shape after p -> turn @ p + shift."""
    return Lathe(turn @ self.a + shift, turn @ self.b + shift, self.profile,
                 self.density, self.given, self.look, tuple(self.fit),
                 self.body)

  def between(self, a: np.ndarray, b: np.ndarray) -> Lathe:
    """A turned shape does not stretch."""
    raise TypeError("a turned shape does not change its length")

  def edges(self) -> List[Tuple[np.ndarray, np.ndarray]]:
    """The profile's edges that are surface."""
    pts = self.profile
    out = []
    for i, p in enumerate(pts):
      q = pts[(i + 1) % len(pts)]
      if p[1] > 1.0e-12 or q[1] > 1.0e-12:
        out.append((p, q))
    return out

  def distance(self, points: np.ndarray) -> np.ndarray:
    """Signed distance from each point to the shape, negative inside."""
    u = self.axis()
    rel = points - self.a
    z = rel @ u
    r = np.linalg.norm(rel - np.outer(z, u), axis=1)
    flat = np.stack((z, r), axis=1)
    least = np.full(len(flat), np.inf)
    for p, q in self.edges():
      way = q - p
      t = np.clip((flat - p) @ way / max(way @ way, 1.0e-30), 0.0, 1.0)
      miss = flat - p - np.outer(t, way)
      least = np.minimum(least, np.hypot(miss[:, 0], miss[:, 1]))
    inside = np.zeros(len(flat), dtype=bool)
    pts = self.profile
    for i, (z1, r1) in enumerate(pts):
      z2, r2 = pts[(i + 1) % len(pts)]
      if z1 == z2:
        continue
      # a ray from the point out, away from the axis
      spans = (z1 > z) != (z2 > z)
      at = r1 + (z - z1) / (z2 - z1) * (r2 - r1)
      inside ^= spans & (at > r)
    return np.where(inside, -least, least)

  def surface(self, step: float = sd.STEP) -> np.ndarray:
    """Points spread over every face, about step apart."""
    u = self.axis()
    first = np.cross(u, (1.0, 0.0, 0.0))
    if np.linalg.norm(first) < 0.1:
      first = np.cross(u, (0.0, 1.0, 0.0))
    first /= np.linalg.norm(first)
    second = np.cross(u, first)
    parts = []
    for p, q in self.edges():
      count = max(2, int(np.linalg.norm(q - p) / step) + 1)
      for t in np.linspace(0.0, 1.0, count):
        z, radius = p + (q - p) * t
        if radius <= 1.0e-12:
          parts.append((self.a + u * z)[None, :])
          continue
        n = max(12, int(2.0 * math.pi * radius / step) + 1)
        turn = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
        ring = radius * (np.outer(np.cos(turn), first)
                         + np.outer(np.sin(turn), second))
        parts.append(self.a + u * z + ring)
    return np.concatenate(parts)
