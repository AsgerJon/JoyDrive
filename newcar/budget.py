"""
What the car will weigh. The frame, the differential and the suspension are
weighed from their solids. Everything for a later stage is a GUESS, listed
here with where it will sit, and replaced when that part is designed. The
springs are chosen against this list: check_stage2.py fails if a later
change moves the ride frequencies out of their range. Frame as in
geometry.py; kilograms and metres.

The car is weighed as it is driven: the driver aboard and the fuel tank
half full.
"""
from __future__ import annotations

from typing import List, Tuple

import numpy as np

import diff_unit as diff
import frame as frm
import kinematics as kin
import package as pkg

P = kin.point

# name, mass, centre. Every one is a guess
LATER: List[Tuple[str, float, np.ndarray]] = [
  ("driver, 1.85 m", 80.0, P(-0.450, -0.150, 0.450)),
  ("engine with its ancillaries, a 2 litre four", 135.0,
   P(0.790, 0.000, 0.400)),
  ("flywheel and clutch", 12.0, P(0.470, 0.000, 0.360)),
  ("gearbox", 35.0, P(0.340, 0.110, 0.320)),
  ("propeller shaft", 6.0, P(-0.370, 0.090, 0.320)),
  ("radiator with water and pipes", 20.0, P(1.440, 0.000, 0.340)),
  ("fuel tank", 8.0, P(-1.190, 0.000, 0.660)),
  ("fuel, half a tank", 22.0, P(-1.190, 0.000, 0.630)),
  ("exhaust", 12.0, P(0.100, 0.300, 0.300)),
  ("battery", 12.0, P(0.250, -0.200, 0.250)),
  ("pedals, cylinders and brake pipes", 7.0, P(0.360, -0.160, 0.280)),
  ("steering column, wheel and pinion", 6.0, P(0.300, -0.150, 0.500)),
  ("seat and belts", 6.0, P(-0.580, -0.150, 0.340)),
  ("body panels", 35.0, P(-0.050, 0.000, 0.430)),
  ("instruments, wiring and the rest", 15.0, P(0.100, 0.000, 0.420)),
]


def fixed() -> List[Tuple[str, float, np.ndarray]]:
  """Everything that rides on the frame and does not move on it."""
  pieces = frm.tube_masses()
  total = sum(m for m, _ in pieces)
  out = [("frame with brackets", total,
          sum(m * c for m, c in pieces) / total),
         ("differential unit", diff.total_mass(), diff.mass_centre())]
  return out + LATER


# the driver's own figures, so that a change of the package is noticed
assert abs(pkg.HIP[1] + 0.150) < 1.0e-9, "the budget assumes the seat"
