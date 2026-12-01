"""A part of the car: its solids as they sit in one pose."""
from __future__ import annotations

from typing import List

import numpy as np

import solid as sd


class Part:
  """
  A named part on one side of the car (side "L", "R", or "" for a part
  that spans the middle). fitted is False for what is only given room, with
  a guessed mass, and drawn as a guide.
  """

  def __init__(self, name: str, side: str, solids: List[sd.Solid],
               fitted: bool = True) -> None:
    self.name = name
    self.side = side
    self.solids = list(solids)
    self.fitted = fitted

  def key(self) -> str:
    """The name with its side."""
    return self.name + ("_" + self.side if self.side else "")

  def mass(self) -> float:
    """The mass of all its solids, kg."""
    return float(sum(s.mass() for s in self.solids))

  def centre(self) -> np.ndarray:
    """Its centre of mass."""
    total = self.mass()
    return sum(s.mass() * s.centre() for s in self.solids) / total

  def moved(self, turn: np.ndarray, shift: np.ndarray) -> Part:
    """The same part after p -> turn @ p + shift."""
    return Part(self.name, self.side,
                [s.moved(turn, shift) for s in self.solids], self.fitted)

  def mirrored(self) -> Part:
    """Its twin on the right side."""
    return Part(self.name, "R" if self.side == "L" else self.side,
                [s.mirrored() for s in self.solids], self.fitted)
