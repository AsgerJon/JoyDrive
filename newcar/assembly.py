"""
The whole suspension in one pose: each corner's wheel risen by its own
amount, the rack slid. Also what stands still on the frame and must be
kept clear of.
"""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

import arb
import diff_unit as diff
import frame as frm
import front_parts as front
import rear_parts as rear
import solid as sd
from part import Part

CORNERS = ("FL", "FR", "RL", "RR")
Perches = Dict[str, float]
FLIP = np.array((1.0, -1.0, 1.0))


def corner(name: str, rise: float, rack: float,
           perch: float) -> Dict[str, object]:
  """
  One corner posed. Its parts and joints are in the car's frame; the
  rigid motions it also returns (carrier, arm, arms) stay those of the
  left corner it mirrors. rack is the rack's slide to the left, which for a
  right corner is a slide the other way when mirrored.
  """
  right = name[1] == "R"
  if name[0] == "F":
    got = front.pose(rise, -rack if right else rack, perch)
  else:
    got = rear.pose(rise, perch)
  if right:
    got["parts"] = [p.mirrored() for p in got["parts"]]
    got["joints"] = {k: v * FLIP for k, v in got["joints"].items()}
  return got


def car(rises: Dict[str, float], rack: float, perches: Perches,
        hole: int = arb.HOLE) -> Dict[str, object]:
  """All four corners, the rack and the anti roll bar."""
  out = {n: corner(n, rises.get(n, 0.0), rack, perches[n]) for n in CORNERS}
  bar = arb.pose(out["FL"]["joints"]["arb_lug"],
                 out["FR"]["joints"]["arb_lug"], hole)
  return {"corners": out, "rack": front.rack_part(rack), "arb": bar}


def standing() -> List[Tuple[str, sd.Solid]]:
  """The frame's tubes, brackets and the differential, by name."""
  out = [(f"tube {a} - {b}", s) for a, b, s in frm.tube_solids()]
  for node, solids in frm.fittings().items():
    out += [(f"bracket {node}", s) for s in solids]
  out += [("differential case", s) for s in diff.case_solids()]
  for side, tag in ((1.0, "L"), (-1.0, "R")):
    out += [(f"differential output {tag}", s)
            for s in diff.output_solids(side)]
  return out


def parts_of(posed: Dict[str, object]) -> List[Part]:
  """Every moving part of a posed car, rack and anti roll bar included."""
  out = [posed["rack"]] + posed["arb"]["parts"]
  for got in posed["corners"].values():
    out += got["parts"]
  return out
