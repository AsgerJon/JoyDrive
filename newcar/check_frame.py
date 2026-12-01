"""
Stage 1 checked: the frame with the differential in it. Run:
  python3 -B newcar/check_frame.py
Structure: every member is joined, every bracket holds its joint from a
node close by, the frame cannot move without straining, its stiffness in
twist and in bending, how much of the twisting it carries by stretching its
tubes, and what the differential's case adds. Room: no tube in the room
kept for the driver or a later part. The suspension's own room, over its
travel and steering, is checked with its real parts by check_stage2.py.
Exits non zero on any failure.
"""
from __future__ import annotations

import itertools
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

import diff_unit as diff
import frame as frm
import frame_fem as fem
import geometry as geo
import kinematics as kin
import package as pkg
import solid as sd

P = kin.point
ALL = (0, 1, 2, 3, 4, 5)
# least gaps, metres
ROOM_GAP = 0.005
# the stiffness this frame is designed to reach, newton metres a degree
TWIST_LEAST = 1500.0
# most a differential lug may move under its own loads, millimetres
LUG_MOVE_MOST = 0.5
# design loads at the differential: the axles' torque in first gear (a
# placeholder until the engine and gearbox are chosen) and the half shafts'
# side force in hard cornering, newtons and newton metres
AXLE_TORQUE = 2900.0
SIDE_FORCE = 4000.0
# the differential's case, as members between its lugs: an aluminium tube of
# the drum's size stands for the stiffness between two lugs, which is far
# less than the case's own, so as not to count on it
CASE_SECTION = fem.tube(0.090, 0.006, 70.0e9, 26.0e9)


def model(drop: Optional[Tuple[str, str]] = None, case: bool = True
          ) -> Tuple[List[str], List[np.ndarray], list]:
  """Nodes and members for the stiffness, one tube left out if asked."""
  at = frm.nodes()
  names = list(at)
  index = {n: i for i, n in enumerate(names)}
  members = []
  for a, b, size in frm.tubes():
    if drop and {a, b} == set(drop):
      continue
    members.append((index[a], index[b], fem.tube(*frm.SIZES[size])))
  if case:
    for a, b in itertools.combinations(diff.LUGS, 2):
      members.append((index[a], index[b], CASE_SECTION))
  return names, [at[n] for n in names], members


def twist(drop: Optional[Tuple[str, str]] = None, case: bool = True
          ) -> Tuple[float, float]:
  """
  Stiffness in twist, newton metres a degree, between the front spring tops
  and the rear strut tops, and the share of the strain carried by stretching
  tubes. The rear strut tops and radius arm joints are held.
  """
  names, points, members = model(drop, case)
  index = {n: i for i, n in enumerate(names)}
  held = {index["I_strut"]: (0, 1, 2), index["I_strut~"]: (0, 1, 2)}
  span = 2.0 * frm.nodes()["C_spring"][1]
  push = 1000.0
  loads = {index["C_spring"]: (0.0, 0.0, push),
           index["C_spring~"]: (0.0, 0.0, -push)}
  # the front spring tops carry the couple; the rear tops react it. The car
  # cannot slide away: the rear lugs hold it fore and aft
  held[index["diff_back_left"]] = (0,)
  moved = fem.solve(points, members, held, loads)
  angle = (moved[index["C_spring"]][2] - moved[index["C_spring~"]][2]) / span
  shares = fem.energy_shares(points, members, moved)
  tubes_only = len(members) - (6 if case else 0)
  axial = sum(a for a, _ in shares[:tubes_only])
  rest = sum(r for _, r in shares[:tubes_only])
  share = axial / (axial + rest)
  return float(push * span / np.degrees(angle)), float(share)


def twist_engine_out() -> float:
  """
  Stiffness in twist with the bolted braces over the engine off, as when
  the engine goes in or out.
  """
  real = frm.tubes
  gone = [set(t) for t in frm.BOLTED]
  frm.tubes = lambda: [t for t in real() if set(t[:2]) not in gone]
  try:
    return twist()[0]
  finally:
    frm.tubes = real


def bending() -> float:
  """
  Largest sag, mm, with the driver, an engine and a full tank resting on
  the frame, which is held at the four spring tops.
  """
  names, points, members = model()
  index = {n: i for i, n in enumerate(names)}
  held = {index["C_spring"]: (0, 1, 2), index["C_spring~"]: (0, 2),
          index["I_strut"]: (1, 2), index["I_strut~"]: (2,)}
  g = 9.82
  loads: Dict[int, tuple] = {}

  def rest_on(mass: float, on: List[str]) -> None:
    for n in on:
      old = loads.get(index[n], (0.0, 0.0, 0.0))
      loads[index[n]] = (old[0], old[1], old[2] - mass * g / len(on))

  rest_on(75.0, ["F_low", "F_low~", "G_low", "G_low~"])
  rest_on(150.0, ["D_low", "D_low~", "E_low", "E_low~", "D_up", "D_up~"])
  rest_on(60.0, ["H_up", "H_up~", "J_up", "J_up~"])
  moved = fem.solve(points, members, held, loads)
  return float(-1000.0 * min(m[2] for m in moved))


def drive_loads() -> Dict[str, tuple]:
  """
  The drive torque's reaction at the lugs: it would pitch the case about
  the output axis, so the nose is pushed one way and the back the other.
  """
  nose = diff.LUGS["diff_nose_high"][0]
  back = diff.LUGS["diff_back_left"][0]
  push = AXLE_TORQUE / (nose - back) / 2.0
  return {"diff_nose_high": (0, 0, push), "diff_nose_low": (0, 0, push),
          "diff_back_left": (0, 0, -push), "diff_back_right": (0, 0, -push)}


def side_loads() -> Dict[str, tuple]:
  """The half shafts' side force, shared among the four lugs."""
  return {n: (0, SIDE_FORCE / 4.0, 0) for n in diff.LUGS}


def lug_move(loads: Dict[str, tuple], case: bool = True) -> float:
  """
  The most a differential lug moves, mm, under loads at the lugs, with the
  frame held at every suspension fitting.
  """
  names, points, members = model(case=case)
  index = {n: i for i, n in enumerate(names)}
  held = {index[n]: (0, 1, 2) for n in ("I_strut", "I_strut~", "F_arm",
                                        "F_arm~", "C_spring", "C_spring~")}
  moved = fem.solve(points, members, held,
                    {index[n]: v for n, v in loads.items()})
  return float(1000.0 * max(np.linalg.norm(moved[index[n]][:3])
                            for n in diff.LUGS))


def segment_gap(a: np.ndarray, b: np.ndarray, c: np.ndarray,
                d: np.ndarray) -> Tuple[float, float, float]:
  """The least distance between segments ab and cd, and where along each."""
  u, v, w = b - a, d - c, a - c
  aa, bb, cc, dd, ee = u @ u, u @ v, v @ v, u @ w, v @ w
  den = aa * cc - bb * bb
  s = np.clip((bb * ee - cc * dd) / den, 0.0, 1.0) if den > 1e-12 else 0.0
  t = (bb * s + ee) / cc if cc > 1e-12 else 0.0
  if t < 0.0 or t > 1.0:
    t = float(np.clip(t, 0.0, 1.0))
    s = np.clip((bb * t - dd) / aa, 0.0, 1.0) if aa > 1e-12 else 0.0
  gap = np.linalg.norm(a + u * s - c - v * t)
  return float(gap), float(s), float(t)


def box_gap(a: np.ndarray, b: np.ndarray, least: np.ndarray,
            most: np.ndarray) -> float:
  """The least distance from segment ab to a box, found by sampling."""
  s = np.linspace(0.0, 1.0, 600)[:, None]
  pts = a + (b - a) * s
  out = np.maximum(np.maximum(least - pts, pts - most), 0.0)
  inside = np.minimum(pts - least, most - pts).min(axis=1)
  dist = np.linalg.norm(out, axis=1)
  dist[inside > 0] = -inside[inside > 0]
  return float(dist.min())


def room_faults() -> Tuple[List[str], Dict[str, float]]:
  """Tubes too near the driver or the room kept for a later part."""
  at = frm.nodes()
  faults, least = [], {}
  for a, b, size in frm.tubes():
    radius = frm.SIZES[size][0] / 2.0
    pa, pb = at[a], at[b]
    for name, low, high in pkg.ROOMS:
      gap = box_gap(pa, pb, low, high) - radius
      least[name] = min(least.get(name, 9.0), gap)
      if gap < ROOM_GAP:
        faults.append(f"tube {a} - {b} is {1000 * gap:+.0f} mm from the "
                      f"room for the {name}")
    bars = [(n, c, d, r) for n, c, d, r in pkg.BARS]
    bars += [("driver " + n, c, d, r) for n, c, d, r in pkg.DRIVER]
    # the differential's case, except for the tubes that bolt to its lugs
    if a not in diff.LUGS and b not in diff.LUGS:
      bars += [c for c in _capsules() if c[0] == "differential"]
    for name, c, d, r in bars:
      gap = segment_gap(pa, pb, c, d)[0] - radius - r
      key = "driver" if name.startswith("driver") else name
      if name == "differential":
        key = "differential case"
      least[key] = min(least.get(key, 9.0), gap)
      if gap < ROOM_GAP:
        faults.append(f"tube {a} - {b} is {1000 * gap:+.0f} mm from the "
                      f"{name}")
  return faults, least


def bracket_faults() -> Tuple[List[str], Dict[str, float]]:
  """Brackets too near the driver or the room kept for a later part."""
  faults, least = [], {}
  for node, solids in frm.fittings().items():
    around = [("room for the " + n, (low, high))
              for n, low, high in pkg.ROOMS]
    around += [("room for the " + n, sd.Solid(a, b, r))
               for n, a, b, r in pkg.BARS
               # the rack's clamps are in its room by their purpose
               if not (n == "steering rack" and node.startswith("B_rack"))]
    for n, a, b, r in pkg.DRIVER:
      if np.linalg.norm(b - a) > 1.0e-9:
        around.append(("driver's " + n, sd.Solid(a, b, r)))
      around += [("driver's " + n, sd.Solid(e, e, r)) for e in (a, b)]
    for name, thing in around:
      for s in solids:
        gap = (sd.box_gap(s, *thing) if isinstance(thing, tuple)
               else sd.gap(s, thing))
        least[name] = min(least.get(name, 9.0), gap)
        if gap < ROOM_GAP:
          faults.append(f"bracket {node} is {1000 * gap:+.0f} mm from the "
                        f"{name}")
  return sorted(set(faults)), dict(sorted(least.items(),
                                          key=lambda kv: kv[1])[:5])


def _mirror(name: str, at: dict) -> str:
  if name in frm.MIDDLE:
    return name
  other = name[:-1] if name.endswith("~") else name + "~"
  return other if other in at else name


def layout_faults() -> Tuple[List[str], Dict[str, float]]:
  """
  The frame's layout. Anywhere: no two tubes pass through or touch one
  another except at a node they share, and no node lies part way along a
  tube. From station D forward: every tube has its mirror image; every tube
  has a stated load path, and every stated path a tube; and the front stays
  rigid even with every joint a pin, held at what lies behind it, so that
  it is braced by its tubes' pushing and pulling and not by its welds.
  """
  faults: List[str] = []
  at = frm.nodes()
  tubes = frm.tubes()
  clear = 9.0
  for (a, b, s), (c, d, t) in itertools.combinations(tubes, 2):
    if {a, b} & {c, d}:
      continue
    gap = (segment_gap(at[a], at[b], at[c], at[d])[0]
           - frm.SIZES[s][0] / 2.0 - frm.SIZES[t][0] / 2.0)
    clear = min(clear, gap)
    if gap < 0.001:
      faults.append(f"tubes {a} - {b} and {c} - {d} meet away from a node: "
                    f"{1000 * gap:+.0f} mm")
  for node in {n for a, b, _ in tubes for n in (a, b)}:
    for a, b, s in tubes:
      if node not in (a, b) and segment_gap(
          at[a], at[b], at[node], at[node])[0] < frm.SIZES[s][0] / 2.0:
        faults.append(f"node {node} lies part way along {a} - {b}")
  edge = frm.STATION["D"] + 0.001
  have = {frozenset((a, b)) for a, b, _ in tubes}
  front = [(a, b) for a, b, _ in tubes
           if min(at[a][0], at[b][0]) >= edge - 0.002]
  stated = set()
  for a, b in frm.FRONT_PATHS:
    both = (frozenset((a, b)),
            frozenset((_mirror(a, at), _mirror(b, at))))
    stated.update(both)
    for one in both:
      if one not in have:
        faults.append(f"a load path is stated for {sorted(one)}, which is "
                      f"no tube")
  for a, b in front:
    if frozenset((_mirror(a, at), _mirror(b, at))) not in have:
      faults.append(f"front tube {a} - {b} has no mirror image")
    if frozenset((a, b)) not in stated:
      faults.append(f"front tube {a} - {b} has no stated load path")
  free = sorted({n for pair in front for n in pair if at[n][0] > edge})
  index = {n: 3 * k for k, n in enumerate(free)}
  rows = []
  for a, b, _ in tubes:
    if a not in index and b not in index:
      continue
    row = np.zeros(3 * len(free))
    way = (at[b] - at[a]) / np.linalg.norm(at[b] - at[a])
    if a in index:
      row[index[a]:index[a] + 3] = -way
    if b in index:
      row[index[b]:index[b] + 3] = way
    rows.append(row)
  sizes = np.linalg.svd(np.array(rows), compute_uv=False)
  rank = int((sizes > 1.0e-6 * sizes[0]).sum())
  loose = 3 * len(free) - rank
  if loose:
    faults.append(f"with pinned joints the front could still move in "
                  f"{loose} ways")
  print(f"front: {len(front)} tubes from station D forward, {len(free)} "
        f"nodes; pinned, it has {loose} ways to move and {len(rows) - rank} "
        f"tubes more than it needs")
  return faults, {"any two tubes": clear}


def _capsules() -> List[Tuple[str, np.ndarray, np.ndarray, float]]:
  """The room's bars, the driver's limbs and the differential unit."""
  out = [(n, c, d, r) for n, c, d, r in pkg.BARS]
  out += [("driver", c, d, r) for _, c, d, r in pkg.DRIVER]
  side = P(0.0, 1.0, 0.0)
  centre = P(diff.AXIS_X, 0.0, diff.AXIS_Z)
  out.append(("differential", centre - side * diff.DRUM_HALF,
              centre + side * diff.DRUM_HALF, diff.DRUM_R))
  nose = P(diff.AXIS_X, diff.PINION_Y, diff.AXIS_Z)
  out.append(("differential", nose + P(0.09, 0.0, 0.0),
              P(diff.NOSE_END, diff.PINION_Y, diff.AXIS_Z), diff.NOSE_R))
  return out


def package_faults() -> Tuple[List[str], Dict[str, float]]:
  """Rooms and parts that get in each other's way."""
  faults: List[str] = []
  least: Dict[str, float] = {}
  capsules = _capsules()
  pairs = []
  for (n, low, high), (m, c, d, r) in itertools.product(pkg.ROOMS, capsules):
    pairs.append((n, m, box_gap(c, d, low, high) - r))
  for (n, a, b, ra), (m, c, d, r) in itertools.combinations(capsules, 2):
    if n != m:
      pairs.append((n, m, segment_gap(a, b, c, d)[0] - ra - r))
  for (n, low, high), (m, low2, high2) in itertools.combinations(
      pkg.ROOMS, 2):
    apart = np.maximum(low - high2, low2 - high)
    gap = (np.linalg.norm(np.maximum(apart, 0.0)) if apart.max() > 0
           else apart.max())
    pairs.append((n, m, float(gap)))
  allowed = pkg.MEANT_TO_TOUCH | {
    frozenset(("propeller shaft", "differential"))}
  for n, m, gap in pairs:
    if frozenset((n, m)) in allowed:
      continue
    key = " and ".join(sorted((n, m)))
    least[key] = min(least.get(key, 9.0), gap)
  for key, gap in sorted(least.items()):
    if gap < ROOM_GAP:
      faults.append(f"{key} overlap or touch: {1000 * gap:+.0f} mm")
  return faults, dict(sorted(least.items(), key=lambda kv: kv[1])[:6])


def main() -> int:
  """Run every check; return how many failed."""
  faults: List[str] = []
  at = frm.nodes()
  tubes = frm.tubes()
  used = {n for a, b, _ in tubes for n in (a, b)}
  for n in frm.fitting_nodes():
    if n not in used:
      faults.append(f"fitting node {n} has no tube")
  for n in at:
    if n not in used:
      faults.append(f"node {n} has no tube")
  if len({frozenset((a, b)) for a, b, _ in tubes}) != len(tubes):
    faults.append("a tube is listed twice")
  # each bracket holds its joint exactly where the geometry puts it, from a
  # node close by
  joints = (("B_low", geo.FRONT["lower_front"]),
            ("D_low", geo.FRONT["lower_rear"]),
            ("B_up", geo.FRONT["upper_front"]),
            ("D_up", geo.FRONT["upper_rear"]),
            ("C_spring", geo.FRONT["spring_top"]),
            ("I_strut", geo.REAR["strut_top"]),
            ("F_arm", geo.REAR["arm_frame"]))
  held = frm.fittings()
  for node, point in joints:
    for side, flip in (("", 1.0), ("~", -1.0)):
      want = point * np.array((1.0, flip, 1.0))
      ends = [(s.a + s.b) / 2.0 for s in held[node + side]]
      if min(np.linalg.norm(e - want) for e in ends) > 1.0e-9:
        faults.append(f"no bracket at {node}{side} is centred on its joint")
      if np.linalg.norm(at[node + side] - want) > frm.CUP_REACH + 1.0e-9:
        faults.append(f"{node}{side} is too far from its joint")
  try:
    stiff, stretched = twist()
    bare = twist(case=False)[0]
    sag = bending()
    print(f"twist: {stiff:.0f} Nm a degree, {100 * stretched:.0f}% of the "
          f"strain by stretching tubes; without the differential's case "
          f"{bare:.0f}")
    print(f"bending: {sag:.2f} mm at most under driver, engine and fuel")
    print(f"twist with the bolted engine braces off: "
          f"{twist_engine_out():.0f} Nm a degree")
    if stiff < TWIST_LEAST:
      faults.append(f"too soft in twist: {stiff:.0f} Nm a degree")
    for name, load in (("drive torque", drive_loads()),
                       ("cornering", side_loads())):
      held, bare_held = lug_move(load), lug_move(load, case=False)
      print(f"differential, {name}: a lug moves at most {held:.3f} mm; "
            f"without the case's own stiffness {bare_held:.3f} mm")
      if held > LUG_MOVE_MOST:
        faults.append(f"a differential lug moves {held:.2f} mm under {name}")
  except ValueError as why:
    faults.append(str(why))
  masses = frm.tube_masses()
  frame_mass = sum(m for m, _ in masses)
  centre = sum(m * c for m, c in masses) / frame_mass
  unit = diff.total_mass()
  both = (frame_mass * centre + unit * diff.mass_centre()) / (
    frame_mass + unit)
  length = sum(np.linalg.norm(at[b] - at[a]) for a, b, _ in tubes)
  print(f"frame: {len(tubes)} tubes, {length:.1f} m, {frame_mass:.1f} kg "
        f"with brackets, centre of mass x {centre[0]:+.3f} y "
        f"{centre[1]:+.3f} z {centre[2]:.3f}")
  print(f"differential unit: {unit:.1f} kg; together {frame_mass + unit:.1f}"
        f" kg at x {both[0]:+.3f} y {both[1]:+.3f} z {both[2]:.3f}")
  for title, check in (("tubes among themselves, away from nodes",
                        layout_faults),
                       ("rooms and parts among themselves",
                        package_faults),
                       ("room kept free of tubes", room_faults),
                       ("room kept free of brackets", bracket_faults)):
    found, least = check()
    print(f"{title}: least gaps mm: " + ", ".join(
      f"{k} {1000 * v:+.0f}" for k, v in sorted(least.items(),
                                                  key=lambda kv: kv[1])))
    faults += found
  for line in faults[:60]:
    print("FAIL " + line)
  print(f"--- problems: {len(faults)}")
  return len(faults)


if __name__ == "__main__":
  sys.exit(1 if main() else 0)
