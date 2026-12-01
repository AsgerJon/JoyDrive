"""
Room between everything that moves and everything else, over the whole
travel and lock, judged on the very solids that are drawn; and whether each
rigid body drawn is in one piece.

What may touch: only two solids that name the same fit (the two faces of a
bearing, a seat, a bolted face), and those may touch but not run into one
another. Only a ball joint's socket and what enters it, a brake's caliper
astride its disc, and a bolt and a part it passes through whose hole is not
drawn (a fit named "through:...") may share room. Nothing else is ever let
off. Near a joint that two parts share, they need only a small running
clearance; away from it, the full margin. Frame tubes get nothing at all.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import numpy as np

import assembly
import geometry as geo
import package as pkg
import solid as sd

# the poses judged: each wheel's rise, and for the front each rack slide
RISES = tuple(float(r) for r in np.linspace(-geo.TRAVEL, geo.TRAVEL, 9))
RACKS = tuple(float(k) for k in np.linspace(-geo.RACK_LOCK, geo.RACK_LOCK,
                                            5))
# the least room between two things that move against each other, between
# two that keep their places, and between a tyre and anything: metres
MOVING_LEAST = 0.008
STILL_LEAST = 0.003
TYRE_LEAST = 0.015
# running room anywhere at all, even beside a joint or inside a unit
NEAR_LEAST = 0.0015
# how far two faces that bear on each other may be drawn into one another
TOUCH = 0.0002
# how close two solids of one body must come to be joined
JOINED_WITHIN = 0.00025
# gaps that vary less than this over every pose count as keeping places
STILL_SPREAD = 0.0015

# parts that share a joint: (part, other, joint, how near the joint a pair
# of points need keep only the running room). "part" names are without
# side; others starting "bracket" take the part's side
JOINED = (
  ("lower_wishbone", "bracket B_low", "lower_front", 0.035),
  ("lower_wishbone", "bracket D_low", "lower_rear", 0.035),
  ("upper_wishbone", "bracket B_up", "upper_front", 0.035),
  ("upper_wishbone", "bracket D_up", "upper_rear", 0.035),
  ("lower_wishbone", "upright", "lower_ball", 0.034),
  ("upper_wishbone", "upright", "upper_ball", 0.034),
  ("tie_rod", "upright", "steering_arm", 0.034),
  ("tie_rod", "rack", "rack_end", 0.030),
  ("coilover", "lower_wishbone", "spring_low", 0.034),
  ("coilover", "bracket C_spring", "spring_top", 0.034),
  ("arb_link", "lower_wishbone", "arb_lug", 0.028),
  ("arb_link", "arb_arm", "arb_end", 0.028),
  ("radius_arm", "bracket F_arm", "arm_frame", 0.036),
  ("radius_arm", "carrier", "arm_in", 0.034),
  ("radius_arm", "carrier", "arm_out", 0.034),
  ("damper", "bracket I_strut", "strut_top", 0.040),
  ("half_shaft", "differential output", "diff_flange", 0.046),
  ("half_shaft", "axle", "hub_joint", 0.046),
  ("cross_in", "differential output", "diff_flange", 0.046),
  ("cross_in", "half_shaft", "diff_flange", 0.046),
  ("cross_out", "axle", "hub_joint", 0.046),
  ("cross_out", "half_shaft", "hub_joint", 0.046),
)
# one unit that slides on itself: running room is all they need
TELESCOPIC = (frozenset(("damper", "carrier")),)
# fits whose two solids occupy one another by their nature; and every fit
# named "through:..." is a bolt through a part drawn without its hole
SHARING = ("caliper_straddle",)

# by (one, other, which solid of each, rule): the least and greatest gap
Found = Dict[tuple, List[float]]


def rooms() -> List[Tuple[str, object]]:
  """
  What later parts and the driver need: boxes and round things. The rack's
  room is left out, the rack being fitted now.
  """
  out: List[Tuple[str, object]] = []
  for name, low, high in pkg.ROOMS:
    out.append(("room " + name, (low, high)))
  for name, a, b, r in pkg.BARS:
    if name != "steering rack":
      out.append(("room " + name, sd.Solid(a, b, r)))
  for name, a, b, r in pkg.DRIVER:
    if np.linalg.norm(b - a) > 1.0e-9:
      out.append(("driver " + name, sd.Solid(a, b, r)))
    for end in (a, b):
      out.append(("driver " + name, sd.Solid(end, end, r)))
  return out


def shares_room(s: sd.Solid, t: sd.Solid) -> bool:
  """Two solids of one fit that by their nature occupy one another."""
  fit = s.fit & t.fit
  if not fit:
    return False
  socket = any(x.look == "socket" and x.long() == 0.0 for x in (s, t))
  return socket or any(f in SHARING or f.startswith("through:")
                       for f in fit)


def _split(key: str) -> Tuple[str, str]:
  if key.endswith(("_L", "_R")):
    return key[:-2], key[-1]
  return key, ""


def _near(one: str, other: str, joints: Dict[str, np.ndarray]
          ) -> List[Tuple[np.ndarray, float]]:
  # a joint of two parts that a pose does not place is a mistake: raise
  return [(joints[at], radius) for a, b, at, radius in JOINED
          if {a, b} == {one, other}]


def _other_name(name: str, side: str) -> str:
  """An obstacle's name as JOINED knows it."""
  if name.startswith("bracket "):
    node = name[8:]
    mine = node.endswith("~") == (side == "R")
    return "bracket " + node.rstrip("~") if mine or not side else name
  if name.startswith("differential output "):
    return ("differential output" if name[-1] == side or not side
            else name)
  return name


def _keep(found: Found, key: tuple, gap: float) -> None:
  got = found.setdefault(key, [gap, gap])
  got[0] = min(got[0], gap)
  got[1] = max(got[1], gap)


def judge(found: Found, key: tuple, s: sd.Solid, t: sd.Solid, near: list,
          telescopic: bool) -> None:
  """One pair of solids under the rules above."""
  if shares_room(s, t):
    return
  if s.fit & t.fit:
    _keep(found, key + ("fit",), sd.gap(s, t))
  elif telescopic:
    _keep(found, key + ("near",), sd.gap(s, t))
  elif near:
    _keep(found, key + ("near",), sd.gap(s, t))
    _keep(found, key + ("free",), sd.gap(s, t, near))
  else:
    _keep(found, key + ("free",), sd.gap(s, t))


def _against_standing(found: Found, parts: list, joints: dict,
                      standing: list, around: list) -> None:
  """
  Each solid of each part against everything that stands still. The solids
  of one obstacle are told apart by their count under its name.
  """
  for part in parts:
    name, side = _split(part.key())
    count: Dict[str, int] = {}
    for other, thing in standing:
      nth = count.get(other, 0)
      count[other] = nth + 1
      near = _near(name, _other_name(other, side), joints)
      for i, s in enumerate(part.solids):
        judge(found, (part.key(), other, i, nth), s, thing, near, False)
    for other, thing in around:
      nth = count.get(other, 0)
      count[other] = nth + 1
      for i, s in enumerate(part.solids):
        if isinstance(thing, tuple):
          g = sd.box_gap(s, *thing)
        else:
          g = sd.gap(s, thing)
        _keep(found, (part.key(), other, i, nth, "free"), g)


def _between(found: Found, one: object, two: object, joints: dict) -> None:
  a, b = _split(one.key())[0], _split(two.key())[0]
  near = _near(a, b, joints)
  telescopic = frozenset((a, b)) in TELESCOPIC
  for i, s in enumerate(one.solids):
    for j, t in enumerate(two.solids):
      judge(found, (one.key(), two.key(), i, j), s, t, near, telescopic)


def _within(found: Found, one: object) -> None:
  """Between the bodies of one unit, as a spring about its damper."""
  for i, s in enumerate(one.solids):
    for j in range(i + 1, len(one.solids)):
      t = one.solids[j]
      if s.body != t.body:
        judge(found, (one.key(), one.key(), i, j), s, t, [], True)


def sweep(perches: Dict[str, float], rises: tuple = RISES,
          racks: tuple = RACKS, corners: tuple = assembly.CORNERS,
          standing: list = None, hole: Optional[int] = None,
          only: tuple = ()) -> Found:
  """
  For every pair of solids, the least and greatest gap found over the
  poses. A corner is posed with the anti roll bar's arm on its side and, in
  front, the rack. hole puts the bar's links in another of its holes; only
  keeps to pairs with one of the named parts.
  """
  standing = assembly.standing() if standing is None else standing
  around = rooms()
  everything: Found = {}
  for corner in corners:
    side = corner[1]
    found: Found = {}
    for rack in racks if corner[0] == "F" else (0.0,):
      for rise in rises:
        more = {} if hole is None else {"hole": hole}
        got = assembly.car({corner: rise}, rack, perches, **more)
        mine = got["corners"][corner]
        parts = list(mine["parts"])
        joints = dict(mine["joints"])
        if corner[0] == "F":
          bar = [p for p in got["arb"]["parts"] if p.side in (side, "")]
          parts += bar + [got["rack"]]
          joints["arb_end"] = got["arb"]["joints"]["arb_end_" + side]
        chosen = [p for p in parts if not only or p.name in only]
        _against_standing(found, chosen, joints, standing, around)
        for k, one in enumerate(parts):
          if one in chosen:
            _within(found, one)
          for two in parts[k + 1:]:
            if one in chosen or two in chosen:
              _between(found, one, two, joints)
    # the two ends' parts share names: each corner keeps its own figures
    moving = {p.key() for p in parts}
    for key, value in found.items():
      named = tuple(f"{corner} {k}" if k in moving else k for k in key[:2])
      everything[named + key[2:]] = value
  return everything


def need(key: tuple, least: float, most: float) -> float:
  """The room two solids must keep, from the rule they are under."""
  rule = key[4]
  if rule == "fit":
    return -TOUCH
  if rule == "near":
    return NEAR_LEAST
  if most - least < STILL_SPREAD:
    return STILL_LEAST
  if any(_split(k)[0].split()[-1] == "wheel" for k in key[:2]):
    return TYRE_LEAST
  return MOVING_LEAST


def by_pair(found: Found) -> Dict[Tuple[str, str], Tuple[float, float, str]]:
  """
  For each two things, the solids of theirs with the least room to spare:
  their least gap, the room they must keep, and the rule.
  """
  out: Dict[Tuple[str, str], Tuple[float, float, str]] = {}
  for key, (least, most) in found.items():
    wants = need(key, least, most)
    old = out.get(key[:2])
    if old is None or least - wants < old[0] - old[1]:
      out[key[:2]] = (least, wants, key[4])
  return out


def faults(found: Found) -> List[str]:
  """Every pair with too little room, the worst first."""
  short = sorted(by_pair(found).items(), key=lambda kv: kv[1][0] - kv[1][1])
  return [f"{a} and {b}: {1000 * least:+.1f} mm, needs {1000 * wants:.1f} "
          f"({rule})"
          for (a, b), (least, wants, rule) in short if least < wants]


def pieces(solids: List[sd.Solid]) -> List[List[int]]:
  """The solids gathered into groups that touch one another."""
  parent = list(range(len(solids)))

  def root(i: int) -> int:
    while parent[i] != i:
      parent[i] = parent[parent[i]]
      i = parent[i]
    return i

  for i, s in enumerate(solids):
    for j in range(i + 1, len(solids)):
      if root(i) != root(j):
        if sd.gap(s, solids[j], near=0.003) <= JOINED_WITHIN:
          parent[root(i)] = root(j)
  groups: Dict[int, List[int]] = {}
  for i in range(len(solids)):
    groups.setdefault(root(i), []).append(i)
  return sorted(groups.values())
