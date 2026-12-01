"""
Stage 2, the suspension, checked on the parts as drawn. Run:
  python3 -B newcar/check_stage2.py            everything (some minutes)
  python3 -B newcar/check_stage2.py joints     only the named checks
The checks: pieces, fits, bearings, ujoints, hubs, joints, stage1,
steering, angles, springs, ride, balance, level, ground, faces, room. Each
prints its figures and what it missed. Exits non zero on any miss. Run
check_frame.py and check_suspension.py as well.
"""
from __future__ import annotations

import sys
from typing import Dict, List

import numpy as np

import arb
import assembly
import bearing
import clearance
import faces
import frame as frm
import front_parts as front
import hubloads
import lathe
import geometry as geo
import kinematics as kin
import package as pkg
import rates
import rear_parts as rear
import solid as sd
import springs
import ujoint

RISES = np.linspace(-geo.TRAVEL, geo.TRAVEL, 9)
RACKS = np.linspace(-geo.RACK_LOCK, geo.RACK_LOCK, 5)

# the wheel bearings: the least static safety, C0 over the equivalent
# load, in each stated case, and with cornering and a bump at once; and the
# least life, hours, over the stated duty
SAFETY_LEAST = 1.5
SAFETY_COMBINED = 1.2
LIFE_LEAST = 200.0

# how close two parts must draw the joint they share, metres
JOINT_TRUE = 1.0e-6

# the signed off stage 1 curves at these rises: they must not move
STAGE1_RISES = (-0.070, -0.035, 0.0, 0.035, 0.050, 0.070)
STAGE1 = {
  ("F", "camber"): (0.70, 0.51, 0.00, -0.82, -1.27, -1.98),
  ("F", "toe"): (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
  ("F", "roll_centre"): (28, 24, 20, 19, 20, 21),
  ("R", "camber"): (2.57, 1.22, 0.00, -1.08, -1.49, -1.98),
  ("R", "toe"): (-0.448, -0.173, 0.0, 0.055, 0.036, -0.036),
  ("R", "roll_centre"): (185, 161, 132, 99, 82, 57),
}
WITHIN = {"camber": 0.011, "toe": 0.003, "roll_centre": 1.0}

# steering: the inner wheel's angle at full lock, degrees, and the share of
# true Ackermann there
LOCK = (28.0, 32.0)
ACKERMANN = (0.10, 0.60)
# most a front wheel may steer itself over the travel, straight ahead
BUMP_STEER = 0.05

# most each joint may be bent from how it was built, degrees
BENT = {"front ball joints": 25.0, "tie rod ends": 22.0,
        "anti roll bar link ends": 22.0, "strut top bearing": 15.0,
        "radius arm's rod end": 12.0, "half shaft universal joints": 12.0}

# the ride this car is designed for
FREQUENCY = {"F": (1.55, 1.75), "R": (1.75, 1.95)}
# the rear's frequency over the front's, at least: pitching dies quickly
REAR_OVER_FRONT = 1.08
DAMPING = {"bump": (0.40, 0.60), "rebound": (0.70, 0.90)}
# the wheel's force at full bump over its force standing: a 3 g bump
FULL_BUMP = (2.80, 3.20)
# the front's share of the load moved across, over its share of the weight
BALANCE = (0.02, 0.06)
ROLL_MOST = 3.0
# von Mises' stress in the bar with the wheels full opposite: its steel,
# hardened and tempered spring steel, yields at about 1200 MPa
BAR_STRESS_MOST = 900.0e6
# fatigue: cornering one way then the other swings the bar's stress fully
# over, and it must stay under spring steel's endurance, about 500 MPa
# (the reviewer's figure), even at more grip than tyres of the period had
BAR_ENDURANCE = 500.0e6
CORNERINGS = (1.0, 1.3)
# the steering gear is a later stage; for what the wheel feels, its pinion
# is taken to turn this many times from lock to lock, on a rim this large
PINION_TURNS = 2.0
# springs and dampers: least room between coils at their shortest, rubber
# squeeze as a share of its height, least room between the gland and the
# piston (the two that hold the rod straight), the rod's end off the
# tube's floor
COIL_ROOM = 0.005
RUBBER_SQUEEZE = 0.55
SPREAD_LEAST = 0.050
FLOOR_ROOM = 0.010
# each unit's moving part and fixed part
UNIT_PARTS = {"F": ("coilover", "coilover"), "R": ("damper", "carrier")}
# least height off the road with every wheel at full bump
GROUND_LEAST = 0.025


def joints() -> List[str]:
  """
  Every joint drawn, by both parts that share it, at one place in every
  pose; and the rigid parts fit their three joints exactly.
  """
  out = []
  perch = rates.perches()
  standing = assembly.standing()
  worst = 0.0
  for corner in assembly.CORNERS:
    side = corner[1]
    for rack in (RACKS if corner[0] == "F" else (0.0,)):
      for rise in RISES:
        got = assembly.car({corner: rise}, rack, perch)
        mine = got["corners"][corner]
        places = dict(mine["joints"])
        named = {p.key(): p.solids for p in mine["parts"]}
        for p in got["arb"]["parts"]:
          named[p.key() if p.side else p.name] = p.solids
        named["rack"] = got["rack"].solids
        if corner[0] == "F":
          places["arb_end"] = got["arb"]["joints"]["arb_end_" + side]
        for one, two, at, _ in clearance.JOINED:
          front_only = at in ("lower_front", "lower_rear", "upper_front",
                              "upper_rear", "lower_ball", "upper_ball",
                              "steering_arm", "rack_end", "spring_low",
                              "spring_top", "arb_lug", "arb_end")
          if front_only != (corner[0] == "F"):
            continue
          for name in (one, two):
            if name.startswith("bracket "):
              node = name[8:] + ("~" if side == "R" else "")
              solids = [s for n, s in standing if n == "bracket " + node]
            elif name == "differential output":
              solids = [s for n, s in standing
                        if n == "differential output " + side]
            elif name == "rack":
              solids = named["rack"]
            else:
              solids = named[name + "_" + side]
            miss = min(sd.segment_distance(s.a, s.b, places[at], places[at])
                       for s in solids)
            if at in dict(JOINTS) and not name.startswith("cross"):
              # a universal joint's yoke has no metal at its middle: its
              # two eyes stand evenly either side of it
              eyes = [s.centre() for s in solids
                      if abs(s.inner - ujoint.EYE_BORE) < 1.0e-9
                      and any(f.startswith(at + ":") for f in s.fit)
                      and np.linalg.norm(s.centre() - places[at]) < 0.04]
              miss = (float(np.linalg.norm(np.mean(eyes, axis=0)
                                           - places[at]))
                      if len(eyes) == 2 else 1.0)
            worst = max(worst, miss)
            if miss > JOINT_TRUE:
              out.append(f"{corner} {name} draws no joint at {at} (rise "
                         f"{1000 * rise:+.0f}, rack {1000 * rack:+.0f}): "
                         f"{1000 * miss:.2f} mm off")
        if corner[0] == "R":
          for n in ("arm_frame", "arm_in", "arm_out"):
            miss = np.linalg.norm(places["arm_has_" + n] - places[n])
            worst = max(worst, miss)
            if miss > JOINT_TRUE:
              out.append(f"{corner} radius arm does not reach {n}: "
                         f"{1000 * miss:.3f} mm")
          # the strut's top stays on the carrier's tube
          turn, shift = mine["carrier"]
          axis = turn @ (geo.REAR["strut_top"] - geo.REAR["strut_foot"])
          if side == "R":
            axis = axis * assembly.FLIP
          axis /= np.linalg.norm(axis)
          top = places["strut_top"]
          foot = places["strut_foot"]
          off = np.linalg.norm(np.cross(top - foot, axis))
          worst = max(worst, off)
          if off > JOINT_TRUE:
            out.append(f"{corner} strut rod is off its tube by "
                       f"{1000 * off:.3f} mm")
  print(f"joints: worst miss {1000 * worst:.2e} mm")
  return sorted(set(out))[:20]


# every sliding or turning fit: (name, the part with the bore, the part
# with what goes in it, whose ends must be held, and by whose solids)
BORES = (
  ("lower_front", "lower_wishbone", "bracket B_low", "bore",
   "bracket B_low"),
  ("lower_rear", "lower_wishbone", "bracket D_low", "bore",
   "bracket D_low"),
  ("upper_front", "upper_wishbone", "bracket B_up", "bore",
   "bracket B_up"),
  ("upper_rear", "upper_wishbone", "bracket D_up", "bore", "bracket D_up"),
  ("spring_low", "coilover", "lower_wishbone", "bore", "lower_wishbone"),
  ("spring_top", "coilover", "bracket C_spring", "bore",
   "bracket C_spring"),
  ("arm_in", "radius_arm", "carrier", "bore", "carrier"),
  ("arm_out", "radius_arm", "carrier", "bore", "carrier"),
  ("front_bearing", "hub", "upright", "bore", "upright"),
  ("rack_bush", "rack", "rack", None, None),
  ("rack_clamp", "bracket B_rack", "rack", None, None),
  ("rod_gland", "coilover", "coilover", None, None),
  ("piston", "coilover", "coilover", None, None),
  ("rod_gland", "carrier", "damper", None, None),
  ("piston", "carrier", "damper", None, None),
  ("arb_bearing", "bracket W_arb", "arb_bar", "bore", "arb_bar"),
  ("arb_clamp", "arb_arm", "arb_bar", None, None),
  ("diff_output_bearing", "differential case", "differential output",
   "bore", "differential output"),
  ("diff_input", "differential case", "differential case", None, None),
)
# balls that turn any way in a ring: (name, the part with the ring, the
# part with the ball, which of the two must be kept from leaving the other,
# and by whose solids)
SPHERES = (
  ("strut_top", "bracket I_strut", "damper", "ball", "bracket I_strut"),
  ("arm_frame", "radius_arm", "bracket F_arm", "ring", "bracket F_arm"),
)
# ball joints: (name, the part with the socket, the part that enters it)
SOCKETS = (
  ("lower_ball", "lower_wishbone", "upright"),
  ("upper_ball", "upper_wishbone", "upright"),
  ("rack_end", "tie_rod", "rack"),
  ("steering_arm", "tie_rod", "upright"),
  ("arb_lug", "arb_link", "lower_wishbone"),
  ("arb_end", "arb_link", "arb_arm"),
)
# universal joints: (joint, the other yoke's part, besides the half shaft)
JOINTS = (("diff_flange", "differential output"), ("hub_joint", "axle"))
# the play a bore may have about what goes in it, and how far a held part
# may slide before something stops it
PLAY_MOST = 0.0006
SLIDE_MOST = 0.0016
# how near a face must be to bear, and how far in from a part's skin and
# bore a face is looked for
SEATED = 0.0001
EDGE = 0.0002


def _solids_of(posed: dict, corner: str) -> Dict[str, list]:
  """Each part's solids in a posed corner, by name without side."""
  side = corner[1]
  mine = posed["corners"][corner]
  out = {p.name: p.solids for p in mine["parts"]}
  for p in posed["arb"]["parts"]:
    if p.side in (side, ""):
      out[p.name] = p.solids
  out["rack"] = posed["rack"].solids
  for name, s in assembly.standing():
    if name.startswith("bracket "):
      node = name[8:]
      if node.endswith("~") == (side == "R"):
        out.setdefault("bracket " + node.rstrip("~"), []).append(s)
    elif name == "differential case":
      out.setdefault(name, []).append(s)
    elif name == "differential output " + side:
      out.setdefault("differential output", []).append(s)
  return out


def pieces() -> List[str]:
  """Every rigid body is in one piece, and every bracket is on the frame."""
  out = []
  posed = assembly.car({}, 0.0, rates.perches())
  bodies = []
  for part in assembly.parts_of(posed):
    if part.fitted:
      for body in sorted({s.body for s in part.solids}):
        bodies.append((part.key() + (" " + body if body else ""),
                       [s for s in part.solids if s.body == body]))
  standing = assembly.standing()
  tubes = [s for n, s in standing if n.startswith("tube ")]
  for node, solids in frm.fittings().items():
    bodies.append(("bracket " + node, solids))
    if min(sd.gap(s, t, near=0.003) for s in solids
           for t in tubes) > clearance.JOINED_WITHIN:
      out.append(f"bracket {node} is on no tube")
  for kind in ("differential case", "differential output L",
               "differential output R"):
    bodies.append((kind, [s for n, s in standing if n == kind]))
  bodies.append(("frame tubes", tubes))
  for name, solids in bodies:
    got = clearance.pieces(solids)
    if len(got) > 1:
      out.append(f"{name} is in {len(got)} pieces: {got}"[:200])
  print(f"pieces: {len(bodies)} rigid bodies looked at")
  return out


def _coaxial(bore: sd.Solid, rod: sd.Solid) -> bool:
  """rod runs within bore, on its line, with a bearing's play."""
  if bore.long() == 0.0 or rod.long() == 0.0:
    return False
  u, v = bore.axis(), rod.axis()
  if np.linalg.norm(np.cross(u, v)) > 0.01:
    return False
  off = rod.centre() - bore.centre()
  if np.linalg.norm(off - u * (off @ u)) > 2.0e-4:
    return False
  if not -1.0e-9 <= bore.inner - rod.outer <= PLAY_MOST:
    return False
  ends = sorted(((rod.a - bore.a) @ u, (rod.b - bore.a) @ u))
  return min(ends[1], bore.long()) - max(ends[0], 0.0) >= 0.005


def _held(part: sd.Solid, holders: list, partner: sd.Solid) -> List[str]:
  """The ends of part past which something stops it from sliding."""
  loose = []
  for end in (part.a, part.b):
    out = (end - part.centre()) / np.linalg.norm(end - part.centre())
    # the ring of space just past the end's face
    past = sd.Solid(end + out * 0.00005, end + out * SLIDE_MOST,
                    part.outer, part.inner)
    if not any(h is not partner and h is not part
               and sd.gap(past, h, near=0.003) <= 0.0 for h in holders):
      loose.append("one end")
  return loose


def fits() -> List[str]:
  """
  Every joint is really there on both its sides: a rod in a bore with a
  bearing's play and, where it could slide off, something to stop it; a
  stud or bolt through each ball joint's socket; two crossed pins in each
  universal joint; and each spring bearing on both its seats.
  """
  out = []
  perch = rates.perches()
  for corner in assembly.CORNERS:
    front_corner = corner[0] == "F"
    posed = assembly.car({}, 0.0, perch)
    parts = _solids_of(posed, corner)
    joints_at = posed["corners"][corner]["joints"]
    if front_corner:
      end = posed["arb"]["joints"]["arb_end_" + corner[1]]
      joints_at = dict(joints_at, arb_end=end)
    for name, a, b, held, holder in BORES:
      if a not in parts or b not in parts:
        continue
      pairs = [(s, t) for s in parts[a] for t in parts[b]
               if name in s.fit and name in t.fit and s.inner > 0.0
               and s is not t and _coaxial(s, t)]
      if not pairs:
        out.append(f"{corner} fit {name}: no bore of the {a} has the {b} in "
                   f"it")
        continue
      if held is None:
        continue
      stops = [h for h in parts[holder] if name in h.fit]
      good = [(s, t) for s, t in pairs
              if not _held(s if held == "bore" else t, stops,
                           t if held == "bore" else s)]
      if not good:
        out.append(f"{corner} fit {name}: the {a if held == 'bore' else b} "
                   f"can slide off")
    for name, a, b in SOCKETS:
      if a not in parts or b not in parts or name not in joints_at:
        continue
      at = joints_at[name]
      balls = [s for s in parts[a] if name in s.fit and s.look == "socket"
               and np.linalg.norm(s.a - at) < JOINT_TRUE]
      enters = [t for t in parts[b] if name in t.fit and balls
                and sd.segment_distance(t.a, t.b, at, at) < JOINT_TRUE
                and t.outer <= balls[0].outer - 0.002 + 1.0e-9]
      if not enters:
        out.append(f"{corner} ball joint {name}: nothing of the {b} enters "
                   f"the {a}'s socket")
    for name, ringed, balled, held, holder in SPHERES:
      if ringed not in parts or balled not in parts:
        continue
      balls = [s for s in parts[balled] if name in s.fit and s.long() == 0.0]
      rings = [r for r in parts[ringed] for x in balls
               if name in r.fit and r.long() > 0.0
               and 0.0 <= r.inner - x.outer <= PLAY_MOST
               and np.linalg.norm(r.centre() - x.a) < JOINT_TRUE]
      if not balls or not rings:
        out.append(f"{corner} {name}: no ring holds the ball")
        continue
      ring, ball = rings[0], balls[0]
      axis = ring.axis()
      stops = [h for h in parts[holder]
               if name in h.fit and h is not ring and h is not ball]
      for way in (1.0, -1.0):
        shift = axis * way * SLIDE_MOST
        moved = (sd.Solid(ball.a + shift, ball.a + shift, ball.outer)
                 if held == "ball" else
                 sd.Solid(ring.a + shift, ring.b + shift, ring.outer,
                          ring.inner))
        if not any(sd.gap(moved, h, near=0.003) < 0.0 for h in stops):
          out.append(f"{corner} {name}: the {held} can come off")
    unit = parts[UNIT_PARTS[corner[0]][0]]
    spring = [s for s in unit if s.coil is not None][0]
    around = unit + parts[UNIT_PARTS[corner[0]][1]]
    for seat in ("spring_seat_low", "spring_seat_top"):
      found = [sd.gap(spring, s, near=0.003) for s in around
               if seat in s.fit and s.coil is None]
      if not found or not -clearance.TOUCH <= min(found) <= 3.0e-4:
        out.append(f"{corner} spring does not bear on {seat}")
  print(f"fits: {len(BORES)} bores, {len(SPHERES)} balls in rings, "
        f"{len(SOCKETS)} ball joints and the spring seats")
  return sorted(set(out))


def _touching(a: sd.Solid, b: sd.Solid, loose: float = 1.0e-4) -> bool:
  """Two faces that bear on one another: no gap, and no overlap."""
  got = sd.gap(a, b, near=0.003)
  return -clearance.TOUCH <= got <= loose


def _beyond(s: sd.Solid, way: np.ndarray, reach: float) -> sd.Solid:
  """
  The slab of space just past the end of s that faces along way, drawn in
  from its skin and its bore: what lies round s or runs through it touches
  those, and holds nothing.
  """
  end = s.a if (s.a - s.b) @ way > 0.0 else s.b
  inner = s.inner + EDGE if s.inner > 0.0 else 0.0
  return sd.Solid(end + way * 0.00002, end + way * reach, s.outer - EDGE,
                  inner)


def _stopped(s: sd.Solid, way: np.ndarray, holders: list,
             reach: float = SEATED) -> bool:
  """Whether something bears on the end of s that faces along way."""
  past = _beyond(s, way, reach)
  return any(h is not s and sd.gap(past, h, near=0.003) < -1.0e-5
             for h in holders)


def bearings() -> List[str]:
  """
  The rear axle's two bearings are built in: each cup seated in the
  housing and held by its rib, each cone on the axle and held against its
  shoulder, every roller on both raceways, and the hub drawn up by its nut.
  """
  out = []
  posed = assembly.car({}, 0.0, rates.perches())
  for corner in ("RL", "RR"):
    parts = _solids_of(posed, corner)
    carrier, axle = parts["carrier"], parts["axle"]
    housing = [s for s in carrier if "brg_in seat" in s.fit
               and isinstance(s, lathe.Lathe) and s.look == "case"][0]
    for name in ("brg_in", "brg_out"):
      cup = [s for s in carrier if name in s.fit and s.look == "bearing"]
      cone = [s for s in axle if name in s.fit and s.look == "bearing"]
      rolls = [s for s in carrier if name in s.fit and s.look == "bright"]
      if len(cup) != 1 or len(cone) != 1 or len(rolls) < 12:
        out.append(f"{corner} {name}: not a cup, a cone and its rollers")
        continue
      cup, cone = cup[0], cone[0]
      toward = cone.b - cone.a
      toward /= np.linalg.norm(toward)
      seats = [s for s in axle if name + " shaft" in s.fit
               and s is not cone]
      if not _touching(cup, housing):
        out.append(f"{corner} {name}: its cup is not on its seat")
      if not _stopped(cup, toward, [housing]):
        out.append(f"{corner} {name}: nothing holds its cup against the "
                   f"load")
      if not any(_touching(cone, s) and s.inner < cone.inner + 1.0e-4
                 for s in seats):
        out.append(f"{corner} {name}: its cone is not on the axle")
      if not _stopped(cone, -toward, seats):
        out.append(f"{corner} {name}: nothing holds its cone's back face")
      loose = [r for r in rolls
               if not (_touching(r, cup, 4.0e-4)
                       and _touching(r, cone, 4.0e-4))]
      if loose:
        out.append(f"{corner} {name}: {len(loose)} rollers off a raceway")
    # the hub is drawn up by the washer and nut against its outer face
    hub = [s for s in axle if "hub_spline" in s.fit
           and isinstance(s, lathe.Lathe) and "axle_nut" in s.fit][0]
    nuts = [s for s in axle if "axle_nut" in s.fit and s.inner > 0.0
            and s is not hub]
    pins = [s for s in axle if "axle_nut" in s.fit and s.inner == 0.0
            and s.outer < 0.002]
    chain = sorted(nuts, key=lambda s: np.linalg.norm(s.a - hub.a))
    if len(chain) != 2 or not (_touching(chain[0], hub)
                               and _touching(chain[1], chain[0])):
      out.append(f"{corner}: the washer and nut do not draw up the hub")
    elif not (pins and sd.gap(pins[0], chain[1], near=0.003) < 0.0):
      out.append(f"{corner}: no split pin through the axle nut")
  print("bearings: two 32006 X in each rear carrier, their seats, rollers "
        "and preload")
  return out


def universal_joints() -> List[str]:
  """
  Each universal joint is a real one: two square pins crossing at its
  middle, a needle cap on each end pressed into its yoke's eye and kept by
  a circlip; and each of the half shaft's yokes splined to it, pinned.
  """
  out = []
  perch = rates.perches()
  for corner in ("RL", "RR"):
    for rise in (-geo.TRAVEL, 0.0, geo.TRAVEL):
      posed = assembly.car({corner: rise}, 0.0, perch)
      parts = _solids_of(posed, corner)
      places = posed["corners"][corner]["joints"]
      for joint, other in JOINTS:
        at = places[joint]
        cross = parts["cross_in" if joint == "diff_flange"
                      else "cross_out"]
        if len(cross) != 2 or any(
            sd.segment_distance(s.a, s.b, at, at) > JOINT_TRUE
            for s in cross) or abs(cross[0].axis() @ cross[1].axis()) > 1e-6:
          out.append(f"{corner} {joint}: its pins do not cross square")
          continue
        for who, yoke in (("s", "half_shaft"), ("y", other)):
          for end in "+-":
            tag = f"{joint}:{who}{end}"
            mine = [s for s in parts[yoke] if tag in s.fit]
            eye = [s for s in mine if abs(s.inner - ujoint.EYE_BORE) < 1e-9]
            cap = [s for s in mine if abs(s.inner - ujoint.CAP_BORE) < 1e-9]
            lid = [s for s in mine if s.inner == 0.0]
            clip = [s for s in mine
                    if abs(s.inner - ujoint.CLIP_BORE) < 1e-9]
            pin = [s for s in cross if tag in s.fit]
            if not (eye and cap and lid and clip and pin):
              out.append(f"{corner} {tag}: a piece of the joint is missing")
              continue
            if not _coaxial(eye[0], cap[0]):
              out.append(f"{corner} {tag}: the cap is not in its eye")
            if not _coaxial(cap[0], pin[0]):
              out.append(f"{corner} {tag}: the trunnion is not in its cap")
            way = lid[0].centre() - at
            way /= np.linalg.norm(way)
            if not _stopped(lid[0], way, clip):
              out.append(f"{corner} {tag}: no circlip keeps the cap in")
      for joint, _ in JOINTS:
        shaft = parts["half_shaft"]
        grip = "spline " + joint
        boss = [s for s in shaft if grip in s.fit and s.inner > 0.0]
        teeth = [s for s in shaft if grip in s.fit and s.inner == 0.0
                 and s.outer < 0.003]
        bolt = [s for s in shaft if "pinch " + joint in s.fit
                and s.outer < 0.0045]
        if not boss or len(teeth) < 12 or not bolt:
          out.append(f"{corner} {joint}: no splined, pinned yoke")
          continue
        on = [t for t in teeth if _touching(t, boss[0])]
        if len(on) < len(teeth):
          out.append(f"{corner} {joint}: only {len(on)} teeth in the bore")
        axis = boss[0].axis()
        # the torque runs from the tube through the spline into the yoke:
        # the groove the pinch bolt lies in must be on the spline's other
        # side, toward the joint, where it carries none
        at = places[joint]
        reach = axis * np.sign((boss[0].centre() - at) @ axis)
        groove = float((bolt[0].centre() - at) @ reach) + bolt[0].outer
        starts = min(min(float((t.a - at) @ reach),
                         float((t.b - at) @ reach)) for t in teeth)
        if groove > starts + 1.0e-9:
          out.append(f"{corner} {joint}: the pinch bolt's groove is in the "
                     f"torque's way")
        middle = bolt[0].centre() - boss[0].a
        near = np.linalg.norm(middle - axis * (middle @ axis))
        tip = float(np.linalg.norm(
          np.cross(teeth[0].centre() - boss[0].a, axis))) + teeth[0].outer
        if not (sd.gap(bolt[0], boss[0], near=0.003) < 0.0
                and near - bolt[0].outer < tip - 0.002):
          out.append(f"{corner} {joint}: the pinch bolt would not stop the "
                     f"shaft sliding")
  print("universal joints: four, two a side, and their splines")
  return sorted(set(out))[:20]


def hubs() -> List[str]:
  """The rear wheel bearings under the stated loads, and their life."""
  out = []
  pick = bearing.TaperBearing(rear.BEARING.name)
  got = hubloads.figures("R", rear.pressure_centres(), geo.TRACK_REAR / 2.0,
                         pick, pick)
  for name, (inner, outer) in got["safety"].items():
    least = SAFETY_COMBINED if "with" in name else SAFETY_LEAST
    print(f"hubs: rear, {name}: static safety {inner:.2f} inner, "
          f"{outer:.2f} outer (at least {least})")
    if min(inner, outer) < least:
      out.append(f"a rear bearing's static safety is "
                 f"{min(inner, outer):.2f} in {name}")
  print(f"hubs: rear bearing life over the duty: {got['hours'][0]:.0f} h "
        f"inner, {got['hours'][1]:.0f} h outer")
  if min(got["hours"]) < LIFE_LEAST:
    out.append(f"a rear bearing lasts {min(got['hours']):.0f} h")
  return out


def stage1() -> List[str]:
  """The wheels move as stage 1 was signed off."""
  out = []
  for axle, links, centre in (
      ("F", geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
      ("R", geo.rear_links(geo.REAR), geo.WHEEL_REAR)):
    got = kin.sweep(links, centre, STAGE1_RISES)
    for what, within in WITHIN.items():
      for row, want in zip(got, STAGE1[(axle, what)]):
        found = row[what] * (1000.0 if what == "roll_centre" else 1.0)
        if abs(found - want) > within:
          out.append(f"{axle} {what} at {1000 * row['rise']:+.0f} mm is "
                     f"{found:.3f}, stage 1 had {want}")
    # and sideways movement of the roll centre in roll
    for roll in (1.0, 2.0, 3.0):
      rolled = kin.in_roll(links, centre, centre[2], roll)
      across = 1000.0 * abs(rolled["roll_centre_across"]) / roll
      limits = (20.0, 26.0) if axle == "F" else (46.0, 49.0)
      if not limits[0] <= across <= limits[1]:
        out.append(f"{axle} roll centre moves {across:.1f} mm a degree "
                   f"sideways, stage 1 had {limits}")
  print("stage 1 curves: compared at", len(STAGE1_RISES), "rises")
  return out


def steer(rack: float, rise: float = 0.0) -> float:
  """The left front wheel's steering angle, degrees, positive leftward."""
  place = kin.placer(geo.front_links(geo.FRONT, rack), geo.WHEEL_FRONT,
                     rise)
  return -kin.wheel_angles(place, geo.WHEEL_FRONT)["toe"]


def lock_angles(rack: float) -> tuple:
  """
  The inner and outer wheels' angles with the rack slid rack to the left,
  and the share of true Ackermann, where the front wheels' lines would
  meet on the rear axle's line.
  """
  inner, outer = steer(rack), -steer(-rack)
  cot = 1.0 / np.tan(np.radians(inner)) + geo.TRACK_FRONT / geo.WHEELBASE
  true_outer = np.degrees(np.arctan(1.0 / cot))
  return inner, outer, float((inner - outer) / (inner - true_outer))


def steering() -> List[str]:
  """Full lock, Ackermann and the wheel steering itself over its travel."""
  out = []
  for rack in (0.25, 0.5, 0.75, 1.0):
    inner, outer, share = lock_angles(rack * geo.RACK_LOCK)
    print(f"steering: rack {1000 * rack * geo.RACK_LOCK:3.0f} mm: inner "
          f"{inner:5.2f}, outer {outer:5.2f} deg, {100 * share:+.0f}% "
          f"Ackermann")
  inner, outer, share = lock_angles(geo.RACK_LOCK)
  if not LOCK[0] <= inner <= LOCK[1]:
    out.append(f"inner wheel {inner:.1f} deg at lock, not {LOCK}")
  if not ACKERMANN[0] <= share <= ACKERMANN[1]:
    out.append(f"{100 * share:+.0f}% Ackermann at lock")
  worst = max(abs(steer(0.0, r) - steer(0.0)) for r in RISES)
  at_lock = max(abs(steer(k, r) - steer(k))
                for k in (-geo.RACK_LOCK, geo.RACK_LOCK) for r in RISES)
  print(f"steering: bump steer {worst:.4f} deg straight ahead, "
        f"{at_lock:.2f} deg at full lock")
  if worst > BUMP_STEER:
    out.append(f"the front wheels steer themselves {worst:.3f} deg")
  ball = geo.FRONT["lower_ball"]
  up = geo.FRONT["upper_ball"] - ball
  ground = ball - up * ball[2] / up[2]
  kickback()
  print(f"steering: caster {np.degrees(np.arctan2(-up[0], up[2])):.1f} deg,"
        f" trail {1000 * (ground[0] - geo.X_FRONT):.0f} mm, scrub radius "
        f"{1000 * (geo.WHEEL_FRONT[1] - ground[1]):.0f} mm, kingpin lean "
        f"{np.degrees(np.arctan2(-up[1], up[2])):.1f} deg")
  return out


def _angle(a: np.ndarray, b: np.ndarray) -> float:
  c = a @ b / (np.linalg.norm(a) * np.linalg.norm(b))
  return float(np.degrees(np.arccos(max(-1.0, min(1.0, c)))))


def joint_angles() -> Dict[str, float]:
  """The most each kind of joint is bent over travel and lock, degrees."""
  most = {k: 0.0 for k in BENT}

  def keep(kind: str, value: float) -> None:
    most[kind] = max(most[kind], abs(value))

  perch = rates.perches()
  up = np.array((0.0, 0.0, 1.0))
  side_on = np.array((0.0, 1.0, 0.0))
  rest = geo.FRONT["steering_arm"] - geo.FRONT["rack_end"]
  rest_lean = np.arcsin(rest[2] / np.linalg.norm(rest))
  for rack in RACKS:
    for rise in RISES:
      got = assembly.car({"FL": rise}, rack, perch)
      mine = got["corners"]["FL"]
      turn = mine["carrier"][0]
      for name in ("lower_wishbone", "upper_wishbone"):
        # the stud turns with the upright, the housing with the arm
        keep("front ball joints",
             _angle(turn @ up, mine["arms"][name][0] @ up))
      rod = mine["joints"]["steering_arm"] - mine["joints"]["rack_end"]
      rod = rod / np.linalg.norm(rod)
      # a rod end spins freely about the rod; what it cannot take up is the
      # change of the rod's lean to each end's bolt
      for bolt in (turn @ up, up):
        keep("tie rod ends",
             np.degrees(np.arcsin(rod @ bolt) - rest_lean))
      link = got["arb"]["joints"]["arb_end_L"] - mine["joints"]["arb_lug"]
      link = link / np.linalg.norm(link)
      # the lower end's bolt turns with the lower arm, the upper with the
      # bar's arm, about a line along the bar
      for bolt in (mine["arms"]["lower_wishbone"][0] @ side_on, side_on):
        keep("anti roll bar link ends", np.degrees(np.arcsin(link @ bolt)))
  for rise in RISES:
    mine = assembly.corner("RL", rise, 0.0, perch["RL"])
    line = mine["joints"]["strut_top"] - mine["joints"]["strut_foot"]
    keep("strut top bearing",
         _angle(line, geo.REAR["strut_top"] - geo.REAR["strut_foot"]))
    keep("radius arm's rod end", _angle(mine["arm"][0] @ side_on, side_on))
    keep("half shaft universal joints",
         max(geo.shaft_angles(geo.REAR, rise).values()))
  return most


def angles() -> List[str]:
  """No joint bent further than its kind allows."""
  out = []
  for kind, got in joint_angles().items():
    print(f"angles: {kind}: {got:.1f} deg of {BENT[kind]:.0f}")
    if got > BENT[kind]:
      out.append(f"{kind} bend {got:.1f} deg, over {BENT[kind]:.0f}")
  return out


def damper_inside(corner: str, rise: float) -> Dict[str, object]:
  """
  A damper's insides at a rise, read from the solids drawn: how far apart
  its gland and piston are, the rod's end off the floor, and how far each
  rubber is from the gland it must meet.
  """
  axle = corner[0]
  posed = assembly.corner(corner, rise, 0.0, rates.static(corner)["perch"])
  parts = {p.name: p.solids for p in posed["parts"]}
  moving, still = (parts[n] for n in UNIT_PARTS[axle])

  def one(solids: list, fit: str, test: object) -> sd.Solid:
    found = [s for s in solids if fit in s.fit and test(s)]
    if len(found) != 1:
      raise ValueError(f"{corner}: {len(found)} solids are the {fit}")
    return found[0]

  gland = one(still, "rod_gland", lambda s: s.inner > 0.0)
  floor = one(still, "damper_floor", lambda s: s.inner == 0.0)
  piston = one(moving, "piston", lambda s: s.inner == 0.0)
  bump = one(moving, "bump_stop", lambda s: s.look == "rubber")
  droop = one(moving, "droop_stop", lambda s: s.look == "rubber")
  return {
    "spread": sd.gap(gland, piston, near=0.5),
    "floor": sd.gap(floor, piston, near=0.5),
    "bump_gap": sd.gap(bump, gland, near=0.5),
    "bump_long": bump.long(), "droop_long": droop.long(),
    "droop_gap": sd.gap(droop, gland, near=0.5),
    "bump_lands": bump.outer > gland.inner + 0.002,
    "droop_lands": droop.outer > gland.inner + 0.002,
  }


def spring_units() -> List[str]:
  """The springs, damper rods and stops work over the whole travel."""
  out = []
  for corner in assembly.CORNERS:
    axle = corner[0]
    unit = rates.UNITS[axle]
    perch = rates.static(corner)["perch"]
    ends = {r: rates.motion(corner, r, rates.TRIAL_PERCH[axle])["length"]
            for r in (-geo.TRAVEL, -0.060, -0.050, 0.0, geo.TRAVEL)}
    short, long = ends[geo.TRAVEL], ends[-geo.TRAVEL]
    coil = unit.spring_length(short, perch)
    stress = unit.stress(unit.spring_force(short, perch))
    squeeze = max(unit.bump_free - unit.stop_gap(short), 0.0)
    top = damper_inside(corner, geo.TRAVEL)
    rest = damper_inside(corner, 0.0)
    bottom = damper_inside(corner, -geo.TRAVEL)
    spread = bottom["spread"]
    floor = top["floor"]
    print(f"springs {corner}: rate {unit.rate() / 1000:.1f} N/mm, seat "
          f"{1000 * perch:.0f} mm, coil {1000 * coil:.0f} mm at full bump "
          f"(solid {1000 * unit.solid_length():.0f}), "
          f"{stress / 1e6:.0f} MPa,"
          f" bump rubber squeezed {1000 * squeeze:.0f} of "
          f"{1000 * unit.bump_free:.0f}, gland to piston "
          f"{1000 * spread:.0f} mm at droop, rod end {1000 * floor:.0f} off "
          f"the floor at bump")
    if coil < unit.solid_length() + COIL_ROOM:
      out.append(f"{corner} coils bind: {1000 * coil:.0f} mm")
    if stress > 750.0e6:
      out.append(f"{corner} spring stressed {stress / 1e6:.0f} MPa")
    if squeeze > RUBBER_SQUEEZE * unit.bump_free:
      out.append(f"{corner} bump rubber squeezed {1000 * squeeze:.0f} mm")
    if spread < SPREAD_LEAST:
      out.append(f"{corner} gland and piston only {1000 * spread:.0f} mm "
                 f"apart at droop")
    if floor < FLOOR_ROOM:
      out.append(f"{corner} rod meets the floor of its tube")
    if unit.spring_length(ends[-0.060], perch) >= unit.free:
      out.append(f"{corner} spring leaves its seat before 60 mm of droop")
    if unit.stop_force(ends[0.0]) > 0.0 or unit.droop_force(ends[0.0]) < 0:
      out.append(f"{corner} a stop acts with the car standing")
    if unit.droop_force(ends[-0.050]) < 0.0:
      out.append(f"{corner} droop stop acts before 50 mm of droop")
    if not unit.droop_force(long) < 0.0:
      out.append(f"{corner} nothing stops the wheel dropping")
    # each stop is a drawn rubber that meets the gland exactly when its
    # force begins
    for kind, got in (("bump", top), ("droop", bottom)):
      drawn_touch = abs(got[kind + "_gap"]) <= 3.0e-4
      if not (drawn_touch and got[kind + "_lands"]):
        out.append(f"{corner} the {kind} rubber does not meet the gland at "
                   f"full {kind}: {1000 * got[kind + '_gap']:+.1f} mm")
      if not rest[kind + "_gap"] > 0.002:
        out.append(f"{corner} the {kind} rubber meets the gland standing")
    drawn = unit.bump_free - top["bump_long"]
    if abs(drawn - squeeze) > 5.0e-4:
      out.append(f"{corner} the bump rubber is drawn squeezed "
                 f"{1000 * drawn:.1f} mm, its force law "
                 f"{1000 * squeeze:.1f}")
    drawn = front.DROOP_RUBBER - bottom["droop_long"]
    law = max(long - unit.droop_at, 0.0)
    most = RUBBER_SQUEEZE * front.DROOP_RUBBER
    if abs(drawn - law) > 5.0e-4 or law > most:
      out.append(f"{corner} the droop rubber is drawn squeezed "
                 f"{1000 * drawn:.1f} mm, its force law {1000 * law:.1f}")
  return out


def ride() -> List[str]:
  """Wheel rates, ride frequencies, damping and the 3 g bump."""
  out = []
  found = {}
  rises = [float(r) for r in np.linspace(-geo.TRAVEL, geo.TRAVEL, 15)]
  for corner in assembly.CORNERS:
    got = rates.ride(corner)
    found[corner] = got
    curve = rates.curve(corner, rises)
    standing = rates.static(corner)["wheel_force"]
    bump = rates.wheel_force(corner, geo.TRAVEL) / standing
    forces = [c["force"] for c in curve]
    print(f"ride {corner}: wheel rate {got['rate'] / 1000:.1f} N/mm, "
          f"{got['frequency']:.2f} Hz, damping {got['bump']:.2f} bump "
          f"{got['rebound']:.2f} rebound, motion ratio "
          f"{min(c['ratio'] for c in curve):.3f} to "
          f"{max(c['ratio'] for c in curve):.3f}, full bump "
          f"{bump:.2f} x standing")
    low, high = FREQUENCY[corner[0]]
    if not low <= got["frequency"] <= high:
      out.append(f"{corner} rides at {got['frequency']:.2f} Hz")
    for what, (low, high) in DAMPING.items():
      if not low <= got[what] <= high:
        out.append(f"{corner} {what} damping ratio {got[what]:.2f}")
    if not FULL_BUMP[0] <= bump <= FULL_BUMP[1]:
      out.append(f"{corner} full bump is {bump:.2f} x standing")
    if any(b <= a for a, b in zip(forces, forces[1:])):
      out.append(f"{corner} wheel force does not rise all the way")
  for side in "LR":
    ratio = found["R" + side]["frequency"] / found["F" + side]["frequency"]
    if ratio < REAR_OVER_FRONT:
      out.append(f"{side}: rear over front frequency only {ratio:.2f}")
  return out


def balance() -> List[str]:
  """Roll, and which end gives way first, with the anti roll bar."""
  out = []
  bare = rates.cornering()
  print(f"balance: without the bar the front takes "
        f"{100 * bare['front_share']:.0f}% of the load moved across against "
        f"{100 * bare['weight_front']:.0f}% of the weight, roll "
        f"{bare['roll']:.1f} deg a g")
  for hole in range(len(arb.HOLES)):
    extra = rates.bar_stiffness(hole)
    got = rates.cornering(extra_front=extra)
    print(f"balance: hole {hole} adds {np.radians(extra):.0f} Nm/deg: "
          f"front takes {100 * got['front_share']:.1f}%, roll "
          f"{got['roll']:.2f} deg a g")
    if hole == arb.HOLE:
      over = got["front_share"] - got["weight_front"]
      if not BALANCE[0] <= over <= BALANCE[1]:
        out.append(f"front share is {100 * over:+.1f} points over its "
                   f"weight")
      if got["roll"] > ROLL_MOST:
        out.append(f"rolls {got['roll']:.1f} deg a g")
  perch = rates.perches()
  still = assembly.car({}, 0.0, perch)["arb"]["twist"]
  if abs(still) > 1.0e-9:
    out.append("the anti roll bar is twisted as the car stands")
  found = [arb.stress(assembly.car(
    {"FL": geo.TRAVEL, "FR": -geo.TRAVEL}, 0.0, perch, hole)["arb"]["twist"],
    hole) for hole in range(len(arb.HOLES))]
  top = max(found, key=lambda f: f["together"])
  worst = top["together"]
  print(f"balance: with the wheels full opposite, on its worst hole, the "
        f"bar is sheared {top['shear'] / 1e6:.0f} and bent "
        f"{top['bending'] / 1e6:.0f} MPa, {worst / 1e6:.0f} together")
  give = arb.give()
  twisting = give["twist"] / sum(give.values())
  print(f"balance: of the bar's give, {100 * twisting:.0f}% is twist")
  out += bar_fatigue()
  if worst > BAR_STRESS_MOST:
    out.append(f"the bar is stressed {worst / 1e6:.0f} MPa")
  return out


def bar_fatigue() -> List[str]:
  """
  The bar's stress amplitude, cornering steadily one way and then the
  other, on each hole: the front wheels rise as the body rolls.
  """
  out = []
  perch = rates.perches()
  links = geo.front_links(geo.FRONT)
  for pull in CORNERINGS:
    found = []
    for hole in range(len(arb.HOLES)):
      roll = rates.cornering(rates.bar_stiffness(hole), pull=pull)["roll"]
      got = kin.in_roll(links, geo.WHEEL_FRONT, geo.WHEEL_FRONT[2], roll)
      posed = assembly.car({"FL": got["left_rise"],
                            "FR": got["right_rise"]}, 0.0, perch, hole)
      found.append(arb.stress(posed["arb"]["twist"], hole)["together"])
    worst = max(found)
    print(f"balance: fatigue, cornering {pull:.1f} g each way, the bar's "
          f"stress swings {worst / 1e6:.0f} MPa either side of nothing, "
          f"{BAR_ENDURANCE / worst:.1f} times under endurance")
    if worst > BAR_ENDURANCE:
      out.append(f"the bar swings {worst / 1e6:.0f} MPa at {pull:.1f} g, "
                 f"over its endurance")
  return out


def kickback() -> None:
  """What the scrub radius sends to the steering wheel under braking."""
  low = geo.FRONT["lower_ball"]
  axis = geo.FRONT["upper_ball"] - low
  axis /= np.linalg.norm(axis)
  patch = np.array((geo.X_FRONT, geo.WHEEL_FRONT[1], 0.0))
  arm = abs(axis @ np.cross(patch - low, np.array((-1.0, 0.0, 0.0))))
  per_metre = np.radians(steer(0.005) - steer(-0.005)) / 0.010
  pinion = 2.0 * geo.RACK_LOCK / PINION_TURNS / (2.0 * np.pi)
  weights = rates.weights()
  # the front axle's load braking at 1 g
  axle = weights["total"] * rates.G * (
    weights["front"] + weights["centre"][2] / geo.WHEELBASE)
  rim = pkg.WHEEL_RADIUS
  ratio = 360.0 / np.degrees(per_metre * 2.0 * geo.RACK_LOCK
                             / PINION_TURNS)
  for grip, other in ((1.0, 0.4), (1.0, 0.0)):
    uneven = axle / 2.0 * (grip - other)
    force = uneven * arm * per_metre * pinion / rim
    print(f"steering: braking at 1 g with grip {grip:.1f} one side and "
          f"{other:.1f} the other, the {1000 * arm:.0f} mm scrub pulls "
          f"{force:.0f} N at the rim ({ratio:.1f} to 1, {PINION_TURNS:.0f} "
          f"turns lock to lock assumed, friction not counted)")


def level() -> List[str]:
  """
  The car stands level: every tyre reaches the same road, TYRE_SQUASH below
  its drawn radius, though the front and rear tyres differ in size.
  """
  perch = rates.perches()
  still = assembly.car({}, 0.0, perch)
  lows = {n: rates.contact_height(n[0], still["corners"][n])
          for n in assembly.CORNERS}
  for name, tyre, wheel in (("front", geo.TYRE_FRONT, geo.WHEEL_FRONT),
                            ("rear", geo.TYRE_REAR, geo.WHEEL_REAR)):
    print(f"level: {name} tyre {1000 * tyre[0]:.0f} mm radius, "
          f"{1000 * tyre[1]:.0f} wide, hub {1000 * wheel[2]:.0f} mm up")
  out = []
  road = -geo.TYRE_SQUASH
  for name, low in lows.items():
    if abs(low - road) > 1.0e-4:
      out.append(f"{name} tyre's foot is at {1000 * low:.1f} mm, not on the "
                 f"road at {1000 * road:.1f}")
  return out


def doubled_faces() -> List[str]:
  """
  What is drawn can be seen: no two solids put a face on the same surface
  in the open, at rest or at either end of the travel.
  """
  perch = rates.perches()
  out, count = [], 0
  for rise in (-geo.TRAVEL, 0.0, geo.TRAVEL):
    got = assembly.car({n: rise for n in assembly.CORNERS}, 0.0, perch)
    things = list(assembly.standing())
    for part in assembly.parts_of(got):
      if part.fitted:
        things += [(part.key(), s) for s in part.solids]
    count = len(things)
    out += [line for line in faces.doubled(things) if line not in out]
  print(f"faces: {count} solids looked at in three poses")
  return out


def ground() -> List[str]:
  """Nothing fitted strikes the road with every wheel at full bump."""
  perch = rates.perches()
  got = assembly.car({n: geo.TRAVEL for n in assembly.CORNERS}, 0.0, perch)
  # the body is held still: the road has come up to the wheels
  road = min(rates.contact_height(n[0], got["corners"][n])
             for n in assembly.CORNERS) + geo.TYRE_SQUASH
  things = list(assembly.standing())
  for part in assembly.parts_of(got):
    if part.fitted:
      things += [(part.key(), s) for s in part.solids]
  lows = []
  for name, s in things:
    lows.append((float(s.surface(0.006)[:, 2].min()) - road, name))
  lows.sort()
  print(f"ground: at full bump all round the lowest are "
        + ", ".join(f"{n} {1000 * h:.0f} mm" for h, n in lows[:3]))
  return [f"{n} is {1000 * h:.0f} mm off the road at full bump"
          for h, n in lows if h < GROUND_LEAST][:8]


def room() -> List[str]:
  """
  The clearance sweep over every travel and lock, and the anti roll bar's
  arms and links again in their other holes.
  """
  found = clearance.sweep(rates.perches())
  for hole in range(len(arb.HOLES)):
    if hole != arb.HOLE:
      more = clearance.sweep(rates.perches(), corners=("FL", "FR"),
                             hole=hole, only=("arb_arm", "arb_link"))
      found.update({(k[0], k[1] + f" (hole {hole})") + k[2:]: v
                    for k, v in more.items()})
  pairs = clearance.by_pair(found)
  close = sorted((kv for kv in pairs.items() if kv[1][2] != "fit"),
                 key=lambda kv: kv[1][0] - kv[1][1])
  print(f"room: {len(pairs)} pairs of things, {len(found)} pairs of solids "
        f"over {len(clearance.RISES)} rises and {len(clearance.RACKS)} rack "
        f"places; nearest their limits:")
  for (a, b), (least, wants, rule) in close[:14]:
    print(f"  {a} | {b}: {1000 * least:.1f} mm (needs "
          f"{1000 * wants:.1f}, {rule})")
  return clearance.faults(found)


CHECKS = {
  "pieces": pieces, "fits": fits, "bearings": bearings,
  "ujoints": universal_joints, "hubs": hubs, "joints": joints,
  "stage1": stage1,
  "steering": steering, "angles": angles, "springs": spring_units,
  "ride": ride, "balance": balance, "level": level, "ground": ground,
  "faces": doubled_faces, "room": room,
}


def main(names: List[str]) -> int:
  """Run the named checks, or all; return how many misses."""
  total = 0
  for name in names or list(CHECKS):
    try:
      found = CHECKS[name]()
    except (ValueError, KeyError, np.linalg.LinAlgError) as why:
      found = [f"{name} could not run: {why!r}"]
    for line in found:
      print("FAIL " + line)
    total += len(found)
  print(f"--- problems: {total}")
  return total


if __name__ == "__main__":
  sys.exit(1 if main(sys.argv[1:]) else 0)
