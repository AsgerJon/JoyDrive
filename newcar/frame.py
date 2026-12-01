"""
The new car's frame: a welded space frame of round steel tubes. Frame as in
geometry.py. Nodes are named; those on the left (y > 0) are mirrored to the
right as name + "~". A node on the middle line is not mirrored.

How it is built:
- Every suspension point on the frame is held by a bracket from a node, so
  that the suspension's forces go into tube ends, never into the middle of a
  tube. A joint cannot sit where tubes meet, so each node stands back from
  its joint and a short bracket reaches out to it.
- Side and floor bays are triangulated. The cockpit's top is open, as the
  driver needs it, and the engine bay's top is open so the engine can go in.
- The bay the half shafts cross (stations H to J) has no side diagonal; the
  differential's case, bolted at its four lugs, braces it.
"""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

import diff_unit as diff
import frame_fem as fem
import geometry as geo
import kinematics as kin
import solid as sd

P = kin.point
F, R = geo.FRONT, geo.REAR

# tube sizes: outer diameter and wall, metres
SIZES = {
  # the rails and the members that carry the suspension and the diff
  "main": (0.0286, 0.0012),
  # triangulation
  "brace": (0.0222, 0.0009),
  # cross members that carry the differential's lugs mid span
  "mount": (0.0381, 0.0022),
}
STEEL_DENSITY = 7850.0
# how far a node stands back from the joint its bracket carries
REACH = 0.036
# and how far the front pivots' nodes stand below or above them
RISE = 0.025
# the lower pivots' nodes stand further in and down, clear of the uprights
# that pass them
LOW_REACH, LOW_RISE = 0.045, 0.028
UP_REACH = 0.034
ARM_NODE_RISE = 0.030
# the front spring tops' nodes, further up their units' line
SPRING_REACH = 0.052
# the strut's top bearing sits in a cup, its node further up the strut's line
CUP_REACH = 0.070
# how far behind its anti roll bar bearing the outrigger's node sits
BAR_BEARING_REACH = 0.045


def _back(point: np.ndarray, low: np.ndarray, far: float) -> np.ndarray:
  """far beyond point, on the line from low through it."""
  up = point - low
  return point + far * up / np.linalg.norm(up)


# stations along the car, x
STATION = {
  "A": 1.470, "B": float(F["lower_front"][0]), "C": geo.X_FRONT,
  "D": float(F["lower_rear"][0]), "E": 0.400,
  "F": float(R["arm_frame"][0]) + REACH, "G": -0.830,
  "H": float(diff.LUGS["diff_nose_high"][0]), "I": geo.X_REAR,
  "J": float(diff.LUGS["diff_back_left"][0]), "K": -1.500,
}

LEFT: Dict[str, np.ndarray] = {}


def _node(name: str, y: float, z: float) -> None:
  LEFT[name] = P(STATION[name[0]], y, z)


# radiator hoop
_node("A_low", 0.190, 0.155)
_node("A_up", 0.200, 0.450)
# the front wishbones' pivots, each outboard of its node, which is also
# below it for the lower arms and above it for the upper, so that the rails
# leave the arms room to swing
for _name, _pivot, _back_y, _up in (
    ("B_low", "lower_front", LOW_REACH, -LOW_RISE),
    ("B_up", "upper_front", UP_REACH, RISE),
    ("D_low", "lower_rear", LOW_REACH, -LOW_RISE),
    ("D_up", "upper_rear", UP_REACH, RISE)):
  LEFT[_name] = F[_pivot] + P(0.0, -_back_y, _up)
# a node on the upright level with the anti roll bar, and from it, the
# radiator hoop's two corners, a small outrigger out to the bar's bearing
_t = ((geo.ARB["bar"][2] - LEFT["B_low"][2])
      / (LEFT["B_up"][2] - LEFT["B_low"][2]))
LEFT["B_arb"] = LEFT["B_low"] + _t * (LEFT["B_up"] - LEFT["B_low"])
LEFT["W_arb"] = geo.ARB["bearing"] - P(BAR_BEARING_REACH, 0.0, 0.0)
# the steering rack's clamps, under it, inboard of where the rack's ends
# travel; low enough that their tubes clear the engine's sump
RACK_CLAMP_Y = 0.105
LEFT["B_rack"] = P(float(F["rack_end"][0]), RACK_CLAMP_Y,
                   float(F["rack_end"][2]) - 0.056)
# the front springs' tops, on towers above the upper rail
LEFT["C_spring"] = _back(F["spring_top"], F["spring_low"], SPRING_REACH)
# firewall, ahead of the pedals' pivots
_node("E_low", 0.380, 0.140)
_node("E_up", 0.400, 0.540)
# beside the driver: the radius arm's joint, just behind a node in the side
# and below it, so that the diagonal up to behind the seat passes over the
# arm
_node("F_low", 0.400, 0.140)
LEFT["F_arm"] = R["arm_frame"] + P(REACH, 0.0, ARM_NODE_RISE)
_node("F_up", 0.400, 0.510)
# behind the seat
_node("G_low", 0.320, 0.145)
_node("G_up", 0.360, 0.540)
# the differential's nose: cross members above and below it carry its lugs
_node("H_low", 0.215, 0.180)
_node("H_diffl", 0.235, float(diff.LUGS["diff_nose_low"][2]))
_node("H_diffh", 0.250, float(diff.LUGS["diff_nose_high"][2]))
_node("H_up", 0.265, 0.540)
# over the half shafts: the strut towers
_node("I_up", 0.255, 0.540)
LEFT["I_strut"] = _back(R["strut_top"], R["strut_foot"], CUP_REACH)
# behind the differential: a cross member carries its rear lugs
_node("J_low", 0.185, 0.190)
_node("J_diff", 0.200, float(diff.LUGS["diff_back_left"][2]))
_node("J_up", 0.235, 0.540)
# tail
_node("K_low", 0.130, 0.280)
_node("K_up", 0.170, 0.500)

# nodes on the middle line
MIDDLE: Dict[str, np.ndarray] = {
  # scuttle hoop over the legs, and the member behind the driver's back
  "E_top": P(STATION["E"], 0.0, 0.655),
  "G_top": P(STATION["G"] - 0.010, 0.0, 0.560),
  # the nose's two middle nodes, on the floor at stations A and B, where
  # the front's floor and bulkhead braces meet
  "A_mid": P(STATION["A"], 0.0, 0.155),
  "B_mid": P(STATION["B"], 0.0, float(F["lower_front"][2]) - LOW_RISE),
}
# the differential's lugs, split into the cross members that carry them;
# a lug right of the middle is given as it stands
LUG_NODES = dict(diff.LUGS)
LUG_SPANS = {
  "diff_nose_high": ("H_diffh", "H_diffh~"),
  "diff_nose_low": ("H_diffl", "H_diffl~"),
  "diff_back_left": ("J_diff", "diff_back_right"),
  "diff_back_right": ("diff_back_left", "J_diff~"),
}


# the braces over the engine: members of the frame, not of the engine,
# bolted so that the engine can be lifted out past them, and refitted before
# the car moves. Their bolts are to be in double shear, tight in reamed
# holes, and are taken as rigid joints, the same as welds
BOLTED = (("C_spring", "E_up"), ("C_spring~", "E_up~"),
          ("C_spring", "E_top"), ("C_spring~", "E_top"))


# what each tube of the front, from station D forward, is there to carry.
# The left one of each pair, or the one across the middle. check_frame.py
# holds this list and the tubes to one another
FRONT_PATHS = {
  ("A_low", "B_low"): "lower rail: crush from the nose, and the lower "
                      "front pivot's fore and aft load back to the frame",
  ("B_low", "D_low"): "lower rail: braking and cornering loads between the "
                      "lower arm's two pivots",
  ("A_up", "B_up"): "upper rail: crush from the nose, back to the upper "
                    "front pivot",
  ("B_up", "D_up"): "upper rail: braking and cornering loads between the "
                    "upper arm's two pivots",
  ("A_low", "A_up"): "nose bulkhead's post: radiator mount and crush face",
  ("D_low", "D_up"): "rear pivots' post: both arms' rear pivots",
  ("B_low", "B_arb"): "front pivots' post, lower half: lower arm's front "
                      "pivot, anti roll bar's load down",
  ("B_arb", "B_up"): "front pivots' post, upper half: upper arm's front "
                     "pivot, anti roll bar's load up",
  ("A_up", "A_up~"): "nose bulkhead's top: radiator's top mount, crush face",
  ("A_low", "A_mid"): "nose bulkhead's foot, half: crush face, floor braces",
  ("A_up", "A_mid"): "nose bulkhead's brace: keeps the crush face square, "
                     "radiator's side loads",
  ("B_up", "B_up~"): "across at the front pivots: the upper arms' side "
                     "loads against one another",
  ("B_low", "B_mid"): "across at the front pivots, half: the lower arms' "
                      "side loads against one another",
  ("B_up", "B_mid"): "front pivots' bulkhead brace: keeps the pivots square "
                     "in cornering",
  ("B_arb", "B_mid"): "front pivots' bulkhead brace: holds the anti roll "
                      "bar's node in the bulkhead's plane",
  ("D_low", "D_low~"): "across at the rear pivots, lower: the lower arms' "
                       "side loads against one another",
  ("A_up", "B_arb"): "nose side bay, upper brace: shear, and the "
                     "outrigger's node",
  ("A_low", "B_arb"): "nose side bay, lower brace: shear, and the "
                      "outrigger's node",
  ("B_up", "D_low"): "side bay between the pivots: the arms' vertical loads "
                     "as shear",
  ("B_low", "A_mid"): "nose floor V: floor shear from the lower front "
                      "pivots, crush load spread to both rails",
  ("D_low", "B_mid"): "floor V between the pivots: floor shear and the "
                      "lower arms' side loads",
  ("W_arb", "B_arb"): "anti roll bar outrigger: the bearing's side load",
  ("W_arb", "A_up"): "anti roll bar outrigger: the bearing's up and down "
                     "and fore and aft load",
  ("W_arb", "A_low"): "anti roll bar outrigger: the bearing's up and down "
                      "and fore and aft load",
  ("B_rack", "B_low"): "steering rack mount: one of the clamp's three legs",
  ("B_rack", "D_low"): "steering rack mount: one of the clamp's three legs",
  ("B_rack", "B_mid"): "steering rack mount: one of the clamp's three legs",
  ("B_rack", "B_rack~"): "steering rack mount: holds the two clamps apart "
                         "against the tie rods' push and pull",
  ("C_spring", "B_up"): "front spring tower: the spring's load into the "
                        "upper front pivot's node",
  ("C_spring", "D_up"): "front spring tower: the spring's load into the "
                        "upper rear pivot's node",
  ("C_spring", "C_spring~"): "across the spring towers: the two springs' "
                             "side loads against one another",
}


def _both(a: str, b: str, size: str) -> List[Tuple[str, str, str]]:
  """The tube on the left and its mirror."""
  def mirror(n: str) -> str:
    if n in MIDDLE or n in LUG_NODES:
      return n
    return n[:-1] if n.endswith("~") else n + "~"

  return [(a, b, size), (mirror(a), mirror(b), size)]


def _cross(name: str, size: str) -> Tuple[str, str, str]:
  return (name, name + "~", size)


def tubes() -> List[Tuple[str, str, str]]:
  """Every tube as (node, node, size)."""
  out: List[Tuple[str, str, str]] = []
  # lower rails, nose to tail, and upper rails
  for a, b in zip("ABDEFGHJK", "BDEFGHJK"):
    out += _both(a + "_low", b + "_low", "main")
  for a, b in (("A", "B"), ("B", "D"), ("D", "E"), ("E", "F"),
               ("F", "G"), ("G", "H"), ("H", "I"), ("I", "J"), ("J", "K")):
    out += _both(a + "_up", b + "_up", "main")
  # uprights at the stations; the front pivots' one has the anti roll bar's
  # node part way up
  for s in "AD":
    out += _both(s + "_low", s + "_up", "main")
  out += _both("B_low", "B_arb", "main")
  out += _both("B_arb", "B_up", "main")
  out += _both("E_low", "E_up", "main")
  out += _both("F_low", "F_arm", "main")
  out += _both("F_arm", "F_up", "main")
  out += _both("G_low", "G_up", "main")
  for a, b in (("H_low", "H_diffl"), ("H_diffl", "H_diffh"),
               ("H_diffh", "H_up"), ("J_low", "J_diff"),
               ("J_diff", "J_up"), ("K_low", "K_up")):
    out += _both(a, b, "main")
  # cross members
  for n in ("A_up", "B_up", "D_low", "E_low", "F_low", "G_low", "H_low",
            "H_up", "I_up", "J_low", "J_up", "K_low", "K_up"):
    out.append(_cross(n, "main"))
  # the nose's floor cross members, each in two halves meeting at its
  # middle node
  out += _both("A_low", "A_mid", "main")
  out += _both("B_low", "B_mid", "main")
  # the differential's cross members, in two parts about each lug
  for lug, (left, right) in LUG_SPANS.items():
    if lug.startswith("diff_nose"):
      out += [(left, lug, "mount"), (lug, right, "mount")]
  out += [("J_diff", "diff_back_left", "mount"),
          ("diff_back_left", "diff_back_right", "mount"),
          ("diff_back_right", "J_diff~", "mount")]
  # the nose lugs also run down and up to the cross members beyond them,
  # so that the pitching load of the drive does not bend one tube alone
  out += _both("H_up", "diff_nose_high", "brace")
  out += _both("H_low", "diff_nose_low", "brace")
  # the nose, each face braced once and the same on both sides. Its side
  # bay: two braces meeting at the node level with the anti roll bar
  out += _both("A_up", "B_arb", "brace")
  out += _both("A_low", "B_arb", "brace")
  # the next side bay; this way round it passes above the steering rack
  out += _both("B_up", "D_low", "brace")
  # the front bulkhead, a V down to the floor's middle
  out += _both("A_up", "A_mid", "brace")
  # the bulkhead at the front pivots: braces from the floor's middle to the
  # upper node and to the one level with the anti roll bar
  out += _both("B_up", "B_mid", "brace")
  out += _both("B_arb", "B_mid", "brace")
  # the floor: a V in each bay, its point on a middle node
  out += _both("B_low", "A_mid", "brace")
  out += _both("D_low", "B_mid", "brace")
  for to in ("B_arb", "A_up", "A_low"):
    out += _both("W_arb", to, "brace")
  # each of the steering rack's clamps on three tubes, and a tube across
  # between them
  for to in ("B_low", "D_low", "B_mid"):
    out += _both("B_rack", to, "main")
  out.append(_cross("B_rack", "main"))
  out += _both("D_low", "E_up", "brace")
  # the front springs' towers
  for to in ("B_up", "D_up"):
    out += _both("C_spring", to, "main")
  out.append(_cross("C_spring", "main"))
  # over the engine, from the towers back to the scuttle: bolted, so that
  # they come off for the engine to go in. They close the open top of the
  # engine bay, which would otherwise twist like an open box
  out += _both("C_spring", "E_up", "main")
  out += _both("C_spring", "E_top", "brace")
  # cockpit sides: the radius arm's node is held from four corners
  out += _both("E_low", "F_arm", "main")
  out += _both("E_up", "F_arm", "main")
  # the one brace of the side bay beside the seat: it rises from behind the
  # seat, clear above the radius arm
  out += _both("G_low", "F_up", "main")
  # scuttle hoop and the member behind the seat
  out += _both("E_up", "E_top", "main")
  out += _both("G_low", "G_top", "brace")
  out += _both("G_up", "G_top", "main")
  # the bay behind the seat
  out += _both("G_low", "H_diffh", "main")
  out += _both("G_up", "H_diffh", "brace")
  # strut towers; the long tube down to the foot of the bay behind the seat
  # holds them, and through them the differential, against side forces
  for to in ("H_up", "I_up", "J_up"):
    out += _both("I_strut", to, "main")
  out += _both("I_strut", "G_up", "main")
  out += _both("I_strut", "G_low", "main")
  out.append(_cross("I_strut", "mount"))
  # tail side bays
  out += _both("J_low", "K_up", "brace")
  out += _both("J_diff", "K_up", "brace")
  # floor bays, each with one diagonal, alternating
  for k, (a, b) in enumerate(zip("ABDEFGHJ", "BDEFGHJK")):
    if k < 2:
      # the nose's floor is braced with its Vs, above
      continue
    first, second = (a + "_low", b + "_low~")
    if k % 2:
      first, second = (a + "_low~", b + "_low")
    out.append((first, second, "brace"))
  # end and bulkhead diagonals
  out.append(("H_up", "I_up~", "brace"))
  out.append(("I_up", "J_up~", "brace"))
  out.append(("K_low", "K_up~", "brace"))
  return out


def nodes() -> Dict[str, np.ndarray]:
  """Every node by name, both sides."""
  out = dict(LEFT)
  for name, p in LEFT.items():
    out[name + "~"] = p * np.array((1.0, -1.0, 1.0))
  out.update(MIDDLE)
  out.update(LUG_NODES)
  return out


# what bolts to the frame at which node, for brackets and checks
FITTINGS = {
  "front lower wishbone": ("B_low", "D_low"),
  "front upper wishbone": ("B_up", "D_up"),
  "steering rack": ("B_rack",),
  "front spring top": ("C_spring",),
  "rear strut top": ("I_strut",),
  "rear radius arm": ("F_arm",),
  "anti roll bar bearing": ("W_arb",),
}
# the anti roll bar's radius
ARB_BAR_R = 0.0080

# fittings that are mounted but not on a mirrored pair
SINGLE_FITTINGS = {"differential": tuple(diff.LUGS)}


def fitting_nodes() -> List[str]:
  """Every node a part bolts to, both sides."""
  out = []
  for names in FITTINGS.values():
    for n in names:
      out += [n, n + "~"]
  for names in SINGLE_FITTINGS.values():
    out += list(names)
  return out


# the joint each bracket carries, the line its bolt lies on, half the
# room between its two ears (the part's bush is 2 mm narrower), and the
# name of the fit
PICKUPS = {
  "B_low": (F["lower_front"], P(1.0, 0.0, 0.0), 0.029, "lower_front"),
  "D_low": (F["lower_rear"], P(1.0, 0.0, 0.0), 0.029, "lower_rear"),
  "B_up": (F["upper_front"], P(1.0, 0.0, 0.0), 0.029, "upper_front"),
  "D_up": (F["upper_rear"], P(1.0, 0.0, 0.0), 0.029, "upper_rear"),
  "C_spring": (F["spring_top"], P(1.0, 0.0, 0.0), 0.019, "spring_top"),
  "F_arm": (R["arm_frame"], P(0.0, 1.0, 0.0), 0.012, "arm_frame"),
}
EAR_THICK, EAR_RADIUS, BOLT_RADIUS = 0.005, 0.014, 0.0055


def _clevis(node: np.ndarray, joint: np.ndarray, axis: np.ndarray,
            half: float, fit: str) -> List[sd.Solid]:
  """Two ears with their webs back to the node, and the bolt through."""
  out = [sd.Solid(joint - axis * (half + EAR_THICK),
                  joint + axis * (half + EAR_THICK), BOLT_RADIUS,
                  look="pivot", fit=fit)]
  for side in (1.0, -1.0):
    off = axis * side * (half + EAR_THICK / 2.0)
    thin = axis * side * EAR_THICK / 2.0
    out.append(sd.Solid(joint + off - thin, joint + off + thin, EAR_RADIUS,
                        BOLT_RADIUS, look="pivot", fit=fit))
    # the web stands outside the ear's inner face, clear of the part's bush
    web = axis * side * (half + 0.009)
    out.append(sd.Solid(joint + web + _toward(node, joint) * 0.010,
                        node + web, 0.0070, 0.0050))
  # the ears are tied across behind the joint
  tie = node - joint
  tie = joint + tie * (1.0 - 0.004 / np.linalg.norm(tie))
  span = axis * (half + 0.009)
  out.append(sd.Solid(tie - span, tie + span, 0.0080, 0.0060))
  return out


def _toward(node: np.ndarray, joint: np.ndarray) -> np.ndarray:
  way = node - joint
  return way / np.linalg.norm(way)


def left_fittings() -> Dict[str, List[sd.Solid]]:
  """The left side's brackets, by node."""
  out = {n: _clevis(LEFT[n], *PICKUPS[n]) for n in PICKUPS}
  # the radius arm's rod end: its ball sits on the bolt, and a spacer
  # either side leaves the ring about it room to tilt, and keeps it on
  joint, axis, half, fit = PICKUPS["F_arm"]
  out["F_arm"].append(sd.Solid(joint, joint, 0.0095, look="joint", fit=fit))
  for side in (1.0, -1.0):
    out["F_arm"].append(sd.Solid(joint + axis * side * 0.0095,
                                 joint + axis * side * half, 0.0115,
                                 BOLT_RADIUS, look="pivot", fit=fit))
  top, node = R["strut_top"], LEFT["I_strut"]
  up = _toward(node, top)
  # the strut's spherical bearing: a cup round the ball, closed above, with
  # a lip below that the ball cannot pass, and a neck to the node
  out["I_strut"] = [
    sd.Solid(top - up * 0.022, top + up * 0.022, 0.034, 0.0207,
             fit="strut_top"),
    sd.Solid(top + up * 0.022, top + up * 0.030, 0.034, fit="strut_top"),
    sd.Solid(top - up * 0.018, top - up * 0.0129, 0.0210, 0.016,
             fit="strut_top"),
    sd.Solid(top + up * 0.030, node, 0.018),
  ]
  eye = geo.ARB["bearing"]
  along = P(0.0, 0.014, 0.0)
  way = _toward(LEFT["W_arb"], eye)
  out["W_arb"] = [sd.Solid(eye - along, eye + along, 0.0170,
                           ARB_BAR_R + 0.0001, fit="arb_bearing"),
                  sd.Solid(eye + way * 0.0165, LEFT["W_arb"], 0.0100)]
  at = LEFT["B_rack"]
  seat = P(at[0], at[1], F["rack_end"][2])
  across = P(0.0, 0.014, 0.0)
  # a clamp round the rack's housing on a post
  out["B_rack"] = [sd.Solid(seat - across, seat + across, 0.0290, 0.0222,
                            fit="rack_clamp"),
                   sd.Solid(at, seat - P(0.0, 0.0, 0.029), 0.0110)]
  return out


def fittings() -> Dict[str, List[sd.Solid]]:
  """Every bracket by node name, both sides."""
  out = {}
  for name, solids in left_fittings().items():
    out[name] = solids
    out[name + "~"] = [s.mirrored() for s in solids]
  return out


def tube_solids() -> List[Tuple[str, str, sd.Solid]]:
  """Every tube as (node, node, solid)."""
  at = nodes()
  out = []
  for a, b, size in tubes():
    outer, wall = SIZES[size]
    out.append((a, b, sd.Solid(at[a], at[b], outer / 2.0,
                               outer / 2.0 - wall, STEEL_DENSITY)))
  return out


def tube_masses() -> List[Tuple[float, np.ndarray]]:
  """Each tube's and bracket's mass and centre."""
  at = nodes()
  out = []
  for a, b, size in tubes():
    outer, wall = SIZES[size]
    section = fem.tube(outer, wall)
    long = np.linalg.norm(at[b] - at[a])
    out.append((section[0] * long * STEEL_DENSITY, (at[a] + at[b]) / 2.0))
  for solids in fittings().values():
    out += [(s.mass(), s.centre()) for s in solids]
  return out
