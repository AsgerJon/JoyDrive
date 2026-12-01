"""
Where two solids put a face on the same surface, facing the same way, in
the open: the two fight to be seen and are drawn black or flickering. Flat
faces and the curved skins of round solids on one axis are both looked at.
"""
from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import numpy as np

import lathe
import solid as sd

# how close two surfaces must lie to count as one, and how far off it the
# open air is looked for, metres
SAME = 2.0e-5
OFF = 1.0e-4

Named = Sequence[Tuple[str, sd.Solid]]
# a flat face: the solid's number, its middle, the way it faces, and the
# ring it covers from low to high radius
Flat = Tuple[int, np.ndarray, np.ndarray, float, float]


def _flats(number: int, s: sd.Solid) -> List[Flat]:
  u = s.axis()
  if not isinstance(s, lathe.Lathe):
    return [(number, s.a, -u, s.inner, s.outer),
            (number, s.b, u, s.inner, s.outer)]
  out = []
  first, _ = _square(u)
  for p, q in s.edges():
    if abs(q[0] - p[0]) > 1.0e-9:
      continue
    low, high = sorted((float(p[1]), float(q[1])))
    middle = s.a + u * p[0]
    probe = middle + first * (low + high) / 2.0 + u * 1.0e-6
    way = -u if s.distance(probe[None, :])[0] < 0.0 else u
    out.append((number, middle, way, low, high))
  return out


def _square(u: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
  first = np.cross(u, (1.0, 0.0, 0.0))
  if np.linalg.norm(first) < 0.1:
    first = np.cross(u, (0.0, 1.0, 0.0))
  first /= np.linalg.norm(first)
  return first, np.cross(u, first)


def _ring(middle: np.ndarray, u: np.ndarray, radii: np.ndarray
          ) -> np.ndarray:
  first, second = _square(u)
  turn = np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False) + 0.013
  ways = np.outer(np.cos(turn), first) + np.outer(np.sin(turn), second)
  return np.concatenate([middle + ways * r for r in radii])


class _Air:
  """Whether points are clear of every solid."""

  def __init__(self, solids: List[sd.Solid]) -> None:
    self.solids = solids
    self.centres = np.array([s.centre() for s in solids])
    self.reach = np.array([s.reach() for s in solids])

  def open(self, pts: np.ndarray) -> np.ndarray:
    """True for each point outside all of them."""
    middle = pts.mean(axis=0)
    span = float(np.linalg.norm(pts - middle, axis=1).max())
    near = np.nonzero(np.linalg.norm(self.centres - middle, axis=1)
                      <= self.reach + span)[0]
    free = np.ones(len(pts), dtype=bool)
    for i in near:
      free &= self.solids[i].distance(pts) > 0.0
    return free


def doubled(named: Named) -> List[str]:
  """Each pair of solids that doubles a face in the open."""
  solids = [s for _, s in named if s.coil is None]
  names = [n for n, s in named if s.coil is None]
  air = _Air(solids)
  found = {}

  def note(i: int, j: int, what: str, spot: np.ndarray) -> None:
    key = (names[i], names[j], what)
    found.setdefault(key, np.round(spot, 4))

  flats = [f for i, s in enumerate(solids) if s.long() > 0.0
           for f in _flats(i, s)]
  middles = np.array([f[1] for f in flats])
  ways = np.array([f[2] for f in flats])
  highs = np.array([f[4] for f in flats])
  for k, (i, middle, way, low, high) in enumerate(flats):
    rel = middles - middle
    mask = ((ways @ way > 0.99999) & (np.abs(rel @ way) < SAME)
            & (np.linalg.norm(rel, axis=1) < highs + high))
    for m in np.nonzero(mask)[0]:
      if m <= k or flats[m][0] == i:
        continue
      j, other, _, low2, high2 = flats[m]
      width = high - low
      radii = low + width * (np.arange(12) + 0.5) / 12.0
      pts = _ring(middle, way, radii)
      away = pts - other
      away -= np.outer(away @ way, way)
      across = np.linalg.norm(away, axis=1)
      both = pts[(across > low2 + 5.0e-5) & (across < high2 - 5.0e-5)]
      if len(both):
        clear = both[air.open(both + way * OFF)]
        if len(clear):
          note(i, j, "flat", clear[0])
  round_ = [i for i, s in enumerate(solids)
            if s.long() > 0.0 and not isinstance(s, lathe.Lathe)]
  for k, i in enumerate(round_):
    one = solids[i]
    u = one.axis()
    for j in round_[k + 1:]:
      two = solids[j]
      if abs(abs(u @ two.axis()) - 1.0) > 1.0e-6:
        continue
      off = two.a - one.a
      if np.linalg.norm(off - u * (off @ u)) > SAME:
        continue
      ends = sorted((float((two.a - one.a) @ u),
                     float((two.b - one.a) @ u)))
      start, stop = max(0.0, ends[0]), min(one.long(), ends[1])
      if stop - start < 2.0e-4:
        continue
      along = start + (stop - start) * (np.arange(8) + 0.5) / 8.0
      for radius, other, sign in ((one.outer, two.outer, 1.0),
                                  (one.inner, two.inner, -1.0)):
        if radius <= 0.0 or abs(radius - other) > SAME:
          continue
        pts = np.concatenate([_ring(one.a + u * t, u, np.array((radius,)))
                              for t in along])
        rel = pts - one.a
        out = rel - np.outer(rel @ u, u)
        out /= np.linalg.norm(out, axis=1)[:, None]
        clear = pts[air.open(pts + out * sign * OFF)]
        if len(clear):
          note(i, j, "curved", clear[0])
  return [f"{a} and {b} double a {what} face at {tuple(spot)}"
          for (a, b, what), spot in found.items()]
