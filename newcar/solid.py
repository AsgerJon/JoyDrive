"""
The one shape every part is made of: a round solid between two points,
solid or bored, or a ball. The same solids are drawn, weighed and checked
for room, so that what is drawn is what is judged.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple, Union

import numpy as np

STEEL = 7850.0
ALUMINIUM = 2700.0
RUBBER = 1100.0
# spacing of the points sampled on a surface when two solids are close
STEP = 0.003


class Solid:
  """A cylinder from a to b, bored if inner > 0; a ball where a is b."""

  def __init__(self, a: np.ndarray, b: np.ndarray, outer: float,
               inner: float = 0.0, density: float = STEEL,
               mass: Optional[float] = None, look: str = "steel",
               coil: Optional[Tuple[float, float]] = None,
               fit: Union[str, Tuple[str, ...]] = (),
               body: str = "") -> None:
    self.a = np.array(a, dtype=float)
    self.b = np.array(b, dtype=float)
    self.outer = float(outer)
    self.inner = float(inner)
    self.density = float(density)
    self.given = mass
    self.look = look
    # a coil spring: (wire diameter, turns). Its room is the bored
    # cylinder the wire winds within
    self.coil = coil
    # the fits this solid is one side of: only two solids naming the same
    # fit may bear on one another
    self.fit = frozenset((fit,) if isinstance(fit, str) else fit)
    # which rigid body of its part it belongs to
    self.body = body
    if not 0.0 <= self.inner < self.outer:
      raise ValueError(f"a solid needs 0 <= inner < outer, not "
                       f"{inner}, {outer}")
    if self.long() == 0.0 and self.inner > 0.0:
      raise ValueError("a ball cannot be bored")

  def long(self) -> float:
    """The length between the ends; zero for a ball."""
    return float(np.linalg.norm(self.b - self.a))

  def axis(self) -> np.ndarray:
    """The unit vector from a to b."""
    return (self.b - self.a) / self.long()

  def mass(self) -> float:
    """Its mass: given, or from its volume and density."""
    if self.given is not None:
      return float(self.given)
    if self.coil is not None:
      wire, turns = self.coil
      mean = self.outer + self.inner
      length = math.pi * mean * turns
      return math.pi * wire ** 2 / 4.0 * length * self.density
    if self.long() == 0.0:
      return 4.0 / 3.0 * math.pi * self.outer ** 3 * self.density
    area = math.pi * (self.outer ** 2 - self.inner ** 2)
    return area * self.long() * self.density

  def centre(self) -> np.ndarray:
    """Its centre of mass."""
    return (self.a + self.b) / 2.0

  def reach(self) -> float:
    """The radius of a ball about its centre that holds all of it."""
    return float(math.hypot(self.long() / 2.0, self.outer))

  def moved(self, turn: np.ndarray, shift: np.ndarray) -> Solid:
    """The same solid after p -> turn @ p + shift."""
    return Solid(turn @ self.a + shift, turn @ self.b + shift, self.outer,
                 self.inner, self.density, self.given, self.look, self.coil,
                 tuple(self.fit), self.body)

  def between(self, a: np.ndarray, b: np.ndarray) -> Solid:
    """The same section between other ends, as a spring that has moved."""
    return Solid(a, b, self.outer, self.inner, self.density, self.mass()
                 if self.coil else self.given, self.look, self.coil,
                 tuple(self.fit), self.body)

  def mirrored(self) -> Solid:
    """Its image on the other side of the car."""
    flip = np.diag((1.0, -1.0, 1.0))
    return self.moved(flip, np.zeros(3))

  def distance(self, pts: np.ndarray) -> np.ndarray:
    """Signed distance from each point to the solid, negative inside."""
    if self.long() == 0.0:
      return np.linalg.norm(pts - self.a, axis=1) - self.outer
    u = self.axis()
    rel = pts - self.centre()
    along = rel @ u
    radial = np.linalg.norm(rel - np.outer(along, u), axis=1)
    end = np.abs(along) - self.long() / 2.0
    side = radial - self.outer
    if self.inner > 0.0:
      side = np.maximum(side, self.inner - radial)
    outside = np.hypot(np.maximum(end, 0.0), np.maximum(side, 0.0))
    return np.where((end <= 0.0) & (side <= 0.0), np.maximum(end, side),
                    outside)

  def surface(self, step: float = STEP) -> np.ndarray:
    """Points spread over every face, about step apart."""
    if self.long() == 0.0:
      count = max(24, int(4.0 * math.pi * self.outer ** 2 / step ** 2))
      k = np.arange(count) + 0.5
      polar = np.arccos(1.0 - 2.0 * k / count)
      turn = math.pi * (1.0 + 5.0 ** 0.5) * k
      out = np.stack((np.sin(polar) * np.cos(turn),
                      np.sin(polar) * np.sin(turn), np.cos(polar)), axis=1)
      return self.a + self.outer * out
    u = self.axis()
    first = np.cross(u, (1.0, 0.0, 0.0))
    if np.linalg.norm(first) < 0.1:
      first = np.cross(u, (0.0, 1.0, 0.0))
    first /= np.linalg.norm(first)
    second = np.cross(u, first)

    def circles(radius: float, along: np.ndarray) -> np.ndarray:
      n = max(12, int(2.0 * math.pi * radius / step) + 1)
      t = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
      ring = radius * (np.outer(np.cos(t), first)
                       + np.outer(np.sin(t), second))
      line = self.a + np.outer(along, u)
      return (line[:, None, :] + ring[None, :, :]).reshape(-1, 3)

    long = self.long()
    along = np.linspace(0.0, long, max(2, int(long / step) + 1))
    parts = [circles(self.outer, along)]
    if self.inner > 0.0:
      parts.append(circles(self.inner, along))
    ends = np.array((0.0, long))
    radii = np.arange(self.inner, self.outer, step)
    for radius in radii:
      if radius > 0.0:
        parts.append(circles(radius, ends))
    if self.inner == 0.0:
      parts.append(self.a + np.outer(ends, u))
    return np.concatenate(parts)


def segment_distance(a: np.ndarray, b: np.ndarray, c: np.ndarray,
                     d: np.ndarray) -> float:
  """The least distance between segments ab and cd; either may be a point."""
  u, v, w = b - a, d - c, a - c
  aa, bb, cc, dd, ee = u @ u, u @ v, v @ v, u @ w, v @ w
  den = aa * cc - bb * bb
  s = min(max((bb * ee - cc * dd) / den, 0.0), 1.0) if den > 1e-14 else 0.0
  t = (bb * s + ee) / cc if cc > 1e-14 else 0.0
  if t < 0.0 or t > 1.0 or cc <= 1e-14:
    t = min(max(t, 0.0), 1.0)
    s = min(max((bb * t - dd) / aa, 0.0), 1.0) if aa > 1e-14 else 0.0
  return float(np.linalg.norm(a + u * s - c - v * t))


Spots = Sequence[Tuple[np.ndarray, float]]


def _outside(pts: np.ndarray, spare: Spots) -> np.ndarray:
  for centre, radius in spare:
    pts = pts[np.linalg.norm(pts - centre, axis=1) >= radius]
  return pts


def gap(one: Solid, two: Solid, spare: Spots = (),
        near: float = 0.030) -> float:
  """
  The least distance between two solids, negative where they overlap.
  Points of either within a spare ball (centre, radius), where the two are
  joined, are not counted. Where even the rounded envelopes of the two stay
  more than near apart, that lower figure is returned without looking
  closer.
  """
  axes = segment_distance(one.a, one.b, two.a, two.b)
  rough = axes - one.outer - two.outer
  if rough > near:
    return rough
  least = 9.0
  for mine, other in ((one, two), (two, one)):
    pts = _outside(mine.surface(), spare)
    if len(pts):
      pts = pts[np.linalg.norm(pts - other.centre(), axis=1)
                <= other.reach() + near]
    if len(pts):
      least = min(least, float(other.distance(pts).min()))
    else:
      least = min(least, near)
  return least


def box_gap(one: Solid, low: np.ndarray, high: np.ndarray,
            near: float = 0.030) -> float:
  """The least distance from a solid to an axis aligned box."""
  mid = one.centre()
  rough = float(np.linalg.norm(np.maximum(np.maximum(
    low - mid, mid - high), 0.0))) - one.reach()
  if rough > near:
    return rough
  pts = one.surface()
  out = np.linalg.norm(np.maximum(np.maximum(low - pts, pts - high), 0.0),
                       axis=1)
  deep = np.minimum(pts - low, high - pts).min(axis=1)
  least = float(np.where(deep > 0.0, -deep, out).min())
  # the box's corners may reach into the solid without a face point inside
  corners = np.array([(x, y, z) for x in (low[0], high[0])
                      for y in (low[1], high[1]) for z in (low[2], high[2])])
  return min(least, float(one.distance(corners).min()))
