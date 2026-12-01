"""
Stiffness of a welded tube frame: straight members of constant section as
Euler-Bernoulli beams, six freedoms at each node, joints rigid. Loads and
holds are given at nodes. Units: metres, newtons, radians.
"""
from __future__ import annotations

from typing import Dict, List, Sequence, Tuple

import numpy as np

# a section: area, second moment of area (both ways), torsion constant,
# Young's modulus, shear modulus
Section = Tuple[float, float, float, float, float]
Member = Tuple[int, int, Section]


def tube(outer: float, wall: float, young: float = 205.0e9,
         shear: float = 80.0e9) -> Section:
  """A round tube of outer diameter and wall."""
  ro, ri = outer / 2.0, outer / 2.0 - wall
  area = np.pi * (ro ** 2 - ri ** 2)
  second = np.pi / 4.0 * (ro ** 4 - ri ** 4)
  return (float(area), float(second), float(2.0 * second), young, shear)


def element(a: np.ndarray, b: np.ndarray, section: Section) -> np.ndarray:
  """The 12 by 12 stiffness of one member, in the car's axes."""
  area, second, polar, young, shear = section
  span = b - a
  long = np.linalg.norm(span)
  k = np.zeros((12, 12))

  def put(rows: Sequence[int], block: np.ndarray) -> None:
    for i, r in enumerate(rows):
      for j, c in enumerate(rows):
        k[r, c] += block[i, j]

  pair = np.array([[1.0, -1.0], [-1.0, 1.0]])
  put((0, 6), young * area / long * pair)
  put((3, 9), shear * polar / long * pair)
  bend = young * second / long ** 3 * np.array([
    [12.0, 6.0 * long, -12.0, 6.0 * long],
    [6.0 * long, 4.0 * long ** 2, -6.0 * long, 2.0 * long ** 2],
    [-12.0, -6.0 * long, 12.0, -6.0 * long],
    [6.0 * long, 2.0 * long ** 2, -6.0 * long, 4.0 * long ** 2]])
  # bending in the x-y plane, then in x-z, where a turn about y lowers z
  put((1, 5, 7, 11), bend)
  flip = np.diag((1.0, -1.0, 1.0, -1.0))
  put((2, 4, 8, 10), flip @ bend @ flip)
  x = span / long
  help_ = np.array((0.0, 0.0, 1.0)) if abs(x[2]) < 0.9 else np.array(
    (0.0, 1.0, 0.0))
  y = np.cross(help_, x)
  y /= np.linalg.norm(y)
  rows = np.vstack((x, y, np.cross(x, y)))
  turn = np.zeros((12, 12))
  for i in range(4):
    turn[3 * i:3 * i + 3, 3 * i:3 * i + 3] = rows
  return turn.T @ k @ turn


def assemble(nodes: Sequence[np.ndarray],
             members: Sequence[Member]) -> np.ndarray:
  """The stiffness of the whole frame."""
  size = 6 * len(nodes)
  total = np.zeros((size, size))
  for i, j, section in members:
    local = element(nodes[i], nodes[j], section)
    at = list(range(6 * i, 6 * i + 6)) + list(range(6 * j, 6 * j + 6))
    total[np.ix_(at, at)] += local
  return total


def solve(nodes: Sequence[np.ndarray], members: Sequence[Member],
          held: Dict[int, Sequence[int]], loads: Dict[int, Sequence[float]]
          ) -> np.ndarray:
  """
  How each node moves and turns under the loads, with the listed freedoms of
  the held nodes fixed. loads give force and moment at a node, six numbers.
  Returns an array of (nodes, 6). Raises if the frame can move without
  straining.
  """
  size = 6 * len(nodes)
  stiff = assemble(nodes, members)
  force = np.zeros(size)
  for node, load in loads.items():
    force[6 * node:6 * node + len(load)] += load
  fixed = {6 * n + d for n, dofs in held.items() for d in dofs}
  free = [i for i in range(size) if i not in fixed]
  part = stiff[np.ix_(free, free)]
  # scaled, so that a small number means a loose frame whatever the units
  scale = 1.0 / np.sqrt(np.abs(np.diag(part)) + 1.0e-30)
  least = np.linalg.eigvalsh(part * np.outer(scale, scale))[0]
  if least < 1.0e-10:
    raise ValueError(f"the frame can move without straining ({least:.1e})")
  moved = np.zeros(size)
  moved[free] = np.linalg.solve(part, force[free])
  return moved.reshape(len(nodes), 6)


def energy_shares(nodes: Sequence[np.ndarray], members: Sequence[Member],
                  moved: np.ndarray) -> List[Tuple[float, float]]:
  """
  For each member, the strain energy from stretching it and from all else
  (bending and twisting it), joules.
  """
  out = []
  for i, j, section in members:
    a, b = nodes[i], nodes[j]
    local = element(a, b, section)
    both = np.concatenate((moved[i], moved[j]))
    total = 0.5 * both @ local @ both
    along = (b - a) / np.linalg.norm(b - a)
    stretch = (moved[j][:3] - moved[i][:3]) @ along
    axial = 0.5 * section[3] * section[0] / np.linalg.norm(b - a) * (
      stretch ** 2)
    out.append((float(axial), float(total - axial)))
  return out
