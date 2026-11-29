"""
Checks of the cockpit that check_car.py runs on the built car: the outer
skin is open only where it is meant to be, the lever and its gaiter sit
right, and the driver's arms, posed in every way the game can pose them,
stay clear of the car. The poses come from the game's own arm code, by
running godot/test_arms.gd headless.
"""
from __future__ import annotations

import functools
import json
import math
import os
import shutil
import subprocess
import tempfile
from typing import Callable, Dict, List, Optional, Tuple

import bpy  # noqa: E402  (before bmesh and mathutils)
from mathutils import Matrix, Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402

import make_car

GODOT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         os.pardir, "godot")
# least gap of an arm, glove, shoulder or lever to the shell: the clearance
# the cockpit openings and the lever bay were sized to
SHELL_GAP = make_car.ARM_CLEARANCE
# the part of the car the skin scan covers: the cockpit and well round it
SCAN_X = (-0.75, 1.0)
SCAN_STEP = 0.004
# the lowest the shell goes
BELLY = -0.10
# how far below the skin a ray must get before the skin counts as open
OPEN_DEPTH = 0.004
# an open point this near the edge of a designed opening is on its edge
EDGE = 0.008
# nearer the centre line than this only the pit and the seat pocket may open
# the deck: the notches for the arms are cut-aways in the sides
SIDE_FROM = 0.100
# most the cockpit edge may stand out of the padded rim
COAMING_COVER = 0.003
# faces this close, facing apart, make a wall of no thickness; faces smaller
# than SHEET_LEAST are slivers a boolean leaves, with no surface to draw
SHEET_THIN = 5.0e-5
SHEET_LEAST = 1.0e-6
# the legs and the torso are looked at this closely, and may press this far
# in; the torso leans this far at most, as godot/driver_arm.gd has it
LEG_SPACING = 0.008
TORSO_SPACING = 0.012
ROLL_MOST, PITCH_MOST = 0.09, 0.06
SUNK = 0.001
# the steering wheel as make_car draws it: radius of the rim and of its tube
WHEEL_R, WHEEL_TUBE = 0.185, 0.0125
# a reach this far along has let go of the rim
LET_GO = 0.2
# poses whose gloves come closest are looked at again with every vertex
GLOVE_AGAIN = 250
RAYS = [Vector(v).normalized() for v in (
  (0.0123, 0.1596, 0.9871), (0.5410, -0.3320, 0.7727),
  (-0.4140, 0.6090, 0.6764))]


def tree_of(names: List[str]) -> BVHTree:
  """One tree of the named body pieces."""
  verts: List[Vector] = []
  polys: List[List[int]] = []
  for name in names:
    for v, p in make_car.BODY_PIECES[name]:
      base = len(verts)
      verts += v
      polys += [[base + i for i in q] for q in p]
  return BVHTree.FromPolygons(verts, polys)


def _odd(tree: BVHTree, p: Vector, ray: Vector) -> bool:
  count, start = 0, p.copy()
  for _ in range(60):
    hit = tree.ray_cast(start, ray)[0]
    if hit is None:
      break
    count += 1
    start = hit + ray * 1e-5
  return count % 2 == 1


def inside(tree: BVHTree, p: Vector) -> bool:
  """Inside by two of three rays: one can graze an edge and miscount."""
  first = _odd(tree, p, RAYS[0])
  second = _odd(tree, p, RAYS[1])
  return first if first == second else _odd(tree, p, RAYS[2])


def designed(p: Vector) -> bool:
  """Is p, on the skin, within an opening that is meant to be there."""
  for c, s in (make_car.PIT_CUT, make_car.SEAT_CUT):
    if sum(((p[k] - c[k]) / s[k]) ** 2 for k in range(3)) <= 1.0:
      return True
  return any(make_car.in_notch(p, sy) for sy in (1.0, -1.0))


def in_middle_cut(p: Vector) -> bool:
  """Is p within the pit or the seat pocket."""
  return any(sum(((p[k] - c[k]) / s[k]) ** 2 for k in range(3)) <= 1.0
             for c, s in (make_car.PIT_CUT, make_car.SEAT_CUT))


def near(p: Vector, holds: Callable[[Vector], bool]) -> bool:
  """Does holds say yes anywhere within EDGE of p along each axis."""
  steps = (-EDGE, 0.0, EDGE)
  return any(holds(p + Vector((a, b, c)))
             for a in steps for b in steps for c in steps)


def uncut_shell() -> BVHTree:
  """The shell as lofted, before any opening, from the same facets."""
  o = make_car.loft("uncut_reference")
  verts = [v.co.copy() for v in o.data.vertices]
  polys = [list(q.vertices) for q in o.data.polygons]
  bpy.data.objects.remove(o, do_unlink=True)
  return BVHTree.FromPolygons(verts, polys)


def check_openings() -> List[str]:
  """
  Rays at the outer skin from above, from below and from both sides, down to
  the belly, at the cockpit and well round it, against the shell as it was
  before any opening: wherever a ray now gets further in, the skin must be
  open by design.
  """
  shell = tree_of(["shell"])
  whole = uncut_shell()
  bad: List[Tuple[str, Vector]] = []
  middle: List[Vector] = []
  opened = {1: 0.0, -1: 0.0}
  beyond = {1: 0.0, -1: 0.0}
  looked = 0

  def cast(origin: Vector, ray: Vector, how: str) -> None:
    nonlocal looked
    first, normal = whole.ray_cast(origin, ray)[:2]
    # a ray that only grazes the skin cannot say where it is open: the
    # other direction looks there squarely
    if first is None or abs(normal.dot(ray)) < 0.35:
      return
    looked += 1
    now = shell.ray_cast(origin, ray)[0]
    if now is not None and (now - first).length < OPEN_DEPTH:
      return
    if how == "above":
      side = 1 if first.y >= 0.0 else -1
      opened[side] += SCAN_STEP * SCAN_STEP
      if not in_middle_cut(first):
        beyond[side] += SCAN_STEP * SCAN_STEP
      if abs(first.y) < SIDE_FROM and not near(first, in_middle_cut):
        middle.append(first.copy())
    if not near(first, designed):
      bad.append((how, first.copy()))

  nx = int((SCAN_X[1] - SCAN_X[0]) / SCAN_STEP) + 1
  for i in range(nx):
    x = SCAN_X[0] + i * SCAN_STEP
    for j in range(-92, 93):
      cast(Vector((x, j * SCAN_STEP * 0.999, 1.0)), Vector((0, 0, -1)),
           "above")
      cast(Vector((x, j * SCAN_STEP * 0.999, -1.0)), Vector((0, 0, 1)),
           "below")
    for k in range(int((0.34 - BELLY) / SCAN_STEP) + 1):
      for sy in (1.0, -1.0):
        cast(Vector((x, sy * 1.0, BELLY + k * SCAN_STEP)),
             Vector((0, -sy, 0)), "the side")
  print(f"  {looked} rays met the skin as it was; deck open seen from above:"
        f" left {1e4 * opened[1]:.0f} cm^2, right {1e4 * opened[-1]:.0f} "
        f"cm^2; points open where no opening is meant: {len(bad)}; within "
        f"{100 * SIDE_FROM:.1f} cm of the centre line, opened by anything "
        f"but the pit and seat pocket: {len(middle)}")
  for side, name in ((1, "left"), (-1, "right")):
    pit = opened[side] - beyond[side]
    print(f"  {name} side: the pit and seat pocket open {1e4 * pit:.0f} "
          f"cm^2, the notch adds {1e4 * beyond[side]:.0f} cm^2, "
          f"{100 * beyond[side] / pit:.0f}% of that")
  found = []
  if middle:
    found.append(
      f"a side cut-away opens the deck near the centre line: {len(middle)} "
      f"points, x {min(p.x for p in middle):+.3f}.."
      f"{max(p.x for p in middle):+.3f}, nearest at |y| "
      f"{min(abs(p.y) for p in middle):.3f}")
  if not bad:
    return found
  xs = [p.x for _, p in bad]
  ys = [p.y for _, p in bad]
  zs = [p.z for _, p in bad]
  return found + [
    f"the skin is open where nothing is meant to open it: {len(bad)} "
    f"points, x {min(xs):+.3f}..{max(xs):+.3f}, y {min(ys):+.3f}.."
    f"{max(ys):+.3f}, z {min(zs):+.3f}..{max(zs):+.3f}, first from "
    f"{bad[0][0]}"]


def inset_of(p: Vector) -> float:
  """How far p is inside the shell's outer half width at its x."""
  return make_car.station_at(p.x)[0] - abs(p.y)


def check_beltline() -> List[str]:
  """
  The line of the car's side is whole: wherever the shell as lofted comes
  within NOTCH_INSET of its outer half width, the finished shell still has
  its skin, so every opening keeps that far in from the side.
  """
  shell = tree_of(["shell"])
  whole = uncut_shell()
  looked, gone = 0, []
  nx = int((SCAN_X[1] - SCAN_X[0]) / SCAN_STEP) + 1
  for i in range(nx):
    x = SCAN_X[0] + i * SCAN_STEP
    wide = make_car.station_at(x)[0]
    spots = []
    for k in range(int(make_car.NOTCH_INSET / SCAN_STEP)):
      y = wide - make_car.NOTCH_INSET + k * SCAN_STEP
      spots.append((y, make_car.skin_z(x, y)))
    low = make_car.skin_z(x, wide - make_car.NOTCH_INSET)
    for k in range(int((low - 0.05) / SCAN_STEP) + 1):
      z = 0.05 + k * SCAN_STEP
      spots.append((make_car.skin_y(x, z), z))
    for y, z in spots:
      for sy in (1.0, -1.0):
        on = whole.find_nearest(Vector((x, sy * y, z)))[0]
        # the facets of the loft: stay clear of the very edge of the limit
        if abs(on.y) < make_car.station_at(on.x)[0] - make_car.NOTCH_INSET \
            + 0.001:
          continue
        looked += 1
        if shell.find_nearest(on)[3] > 0.0015:
          gone.append(on.copy())
  print(f"  {looked} spots of skin within "
        f"{100 * make_car.NOTCH_INSET:.0f} cm of the outer half width; of "
        f"them gone: {len(gone)}")
  if looked < 5000:
    return [f"only {looked} spots of the side looked at: the check is blind"]
  if not gone:
    return []
  worst = min(gone, key=inset_of)
  return [f"the car's side is cut into: {len(gone)} spots, x "
          f"{min(p.x for p in gone):+.3f}..{max(p.x for p in gone):+.3f}, "
          f"the outermost {1000 * inset_of(worst):.0f} mm inside the half "
          "width"]


def check_coaming_edge() -> List[str]:
  """
  The padded rim covers the whole edge of the cockpit opening: every edge of
  the finished shell where skin meets a face left by a cut lies in the tube
  or within COAMING_COVER of it. Skin is told from cut faces by whether a
  face lies on the shell as it was before cutting.
  """
  whole = uncut_shell()
  coaming = tree_of(["coaming"])
  verts, polys = make_car.BODY_PIECES["shell"][0]

  def is_skin(poly: List[int]) -> bool:
    pts = [verts[i] for i in poly]
    mid = sum(pts, Vector()) / len(pts)
    normal = Vector()
    for i in range(len(pts)):
      a, b = pts[i - 1], pts[i]
      normal += Vector(((a.y - b.y) * (a.z + b.z),
                        (a.z - b.z) * (a.x + b.x),
                        (a.x - b.x) * (a.y + b.y)))
    near, facing, _, far = whole.find_nearest(mid)
    return far < 0.0015 and normal.normalized().dot(facing) > 0.95

  def key(i: int) -> Tuple[int, int, int]:
    v = verts[i]
    return (round(v.x * 2e4), round(v.y * 2e4), round(v.z * 2e4))

  sides: Dict[tuple, List[bool]] = {}
  ends: Dict[tuple, Tuple[Vector, Vector]] = {}
  for poly in polys:
    skin = is_skin(poly)
    for i in range(len(poly)):
      a, b = poly[i - 1], poly[i]
      edge = tuple(sorted((key(a), key(b))))
      sides.setdefault(edge, []).append(skin)
      ends[edge] = (verts[a], verts[b])
  total, bare, worst = 0.0, 0.0, 0.0
  for edge, kinds in sides.items():
    if len(kinds) != 2 or kinds[0] == kinds[1]:
      continue
    a, b = ends[edge]
    mid = (a + b) * 0.5
    if not (-0.75 < mid.x < 0.55 and mid.z > 0.04) \
        or whole.find_nearest(mid)[3] > 0.0015:
      continue
    long = (b - a).length
    total += long
    loc, _, _, far = coaming.find_nearest(mid)
    gap = 0.0 if inside(coaming, mid) else far
    worst = max(worst, gap)
    if gap > COAMING_COVER:
      bare += long
  print(f"  cockpit edge {total:.2f} m long; covered by the padded rim all "
        f"but {1000 * bare:.0f} mm; furthest the edge stands out of it "
        f"{1000 * worst:.1f} mm")
  if total < 2.0:
    return [f"only {total:.2f} m of cockpit edge found: the check is blind"]
  if bare > 0.0:
    return [f"{1000 * bare:.0f} mm of the cockpit edge is bare, the worst "
            f"{1000 * worst:.1f} mm from the padded rim"]
  return []


def pieces_of(verts: List[Vector], polys: List[List[int]]) -> int:
  """In how many pieces, touching nowhere, a mesh is."""
  same: Dict[tuple, int] = {}
  leads: List[int] = []

  def root(i: int) -> int:
    while leads[i] != i:
      leads[i] = leads[leads[i]]
      i = leads[i]
    return i

  ids = []
  for v in verts:
    key = (round(v.x * 2e4), round(v.y * 2e4), round(v.z * 2e4))
    if key not in same:
      same[key] = len(leads)
      leads.append(len(leads))
    ids.append(same[key])
  for poly in polys:
    for i in poly[1:]:
      leads[root(ids[i])] = root(ids[poly[0]])
  return len({root(ids[i]) for poly in polys for i in poly})


def check_sheets() -> List[str]:
  """
  No wall of no thickness in the shell: no face lies back to back on
  another. Two cuts that only touch leave one behind, and it is drawn.
  """
  verts, polys = make_car.BODY_PIECES["shell"][0]
  tree = BVHTree.FromPolygons(verts, polys)
  faces: List[Tuple[Vector, Vector, float]] = []
  for poly in polys:
    pts = [verts[i] for i in poly]
    normal = Vector()
    for i in range(len(pts)):
      a, b = pts[i - 1], pts[i]
      normal += Vector(((a.y - b.y) * (a.z + b.z),
                        (a.z - b.z) * (a.x + b.x),
                        (a.x - b.x) * (a.y + b.y)))
    faces.append((sum(pts, Vector()) / len(pts), normal.normalized(),
                  0.5 * normal.length))
  found: List[Tuple[float, Vector]] = []
  for mid, normal, area in faces:
    if area < SHEET_LEAST:
      continue
    for _, _, other, _ in tree.find_nearest_range(mid, SHEET_THIN):
      if normal.dot(faces[other][1]) < -0.999:
        found.append((area, mid))
        break
  area = sum(a for a, _ in found)
  pieces = pieces_of(verts, polys)
  print(f"  shell faces lying back to back: {len(found)}, "
        f"{1e4 * area:.1f} cm^2; the shell is in {pieces} piece(s)")
  loose = [] if pieces == 1 else [
    f"the shell is in {pieces} pieces: something floats loose"]
  if not found:
    return loose
  at = max(found, key=lambda f: f[0])[1]
  return loose + [
    f"the shell has a wall of no thickness: {len(found)} faces, "
    f"{1e4 * area:.1f} cm^2, the largest at ({at.x:+.3f}, {at.y:+.3f}, "
    f"{at.z:+.3f})"]


def _sunk(o: bpy.types.Object, turn: Matrix, spacing: float,
          solids: Dict[str, BVHTree], worst: Dict[str, tuple]
          ) -> Tuple[int, Dict[str, int]]:
  """Spots over o's whole surface, turned about the hip, sunk in solids."""
  hip = Vector(make_car.HIP_PIVOT)
  o.data.calc_loop_triangles()
  verts = [turn @ (o.matrix_world @ v.co - hip) + hip
           for v in o.data.vertices]
  count = {name: 0 for name in solids}
  samples = 0
  for tri in o.data.loop_triangles:
    a, b, c = (verts[i] for i in tri.vertices)
    long = max((b - a).length, (c - b).length, (a - c).length)
    n = max(1, int(math.ceil(long / spacing)))
    for i in range(n):
      for j in range(n - i):
        p = a + (b - a) * ((i + 1 / 3) / n) + (c - a) * ((j + 1 / 3) / n)
        samples += 1
        for name, tree in solids.items():
          deep = tree.find_nearest(p)[3]
          if deep <= SUNK or p.z >= 0.34 or not inside(tree, p):
            continue
          count[name] += 1
          if deep > worst[name][0]:
            worst[name] = (deep, p.copy())
  return samples, count


def check_legs() -> List[str]:
  """
  The driver's legs, and the torso at every lean the game gives it, over
  their whole surface and not only at their corners, lie outside the shell
  and the cockpit's lining.
  """
  solids = {"shell": tree_of(["shell"]), "lining": tree_of(["tub"])}
  worst = {name: (0.0, Vector()) for name in solids}
  total = {name: 0 for name in solids}
  samples = 0
  looks = [(bpy.data.objects["driver_legs"], Matrix.Identity(3),
            LEG_SPACING)]
  for roll in (-ROLL_MOST, 0.0, ROLL_MOST):
    for pitch in (-PITCH_MOST, 0.0, PITCH_MOST):
      turn = (Matrix.Rotation(pitch, 3, "Y")
              @ Matrix.Rotation(roll, 3, "X"))
      looks.append((bpy.data.objects["driver_torso"], turn, TORSO_SPACING))
  for o, turn, spacing in looks:
    seen, count = _sunk(o, turn, spacing, solids, worst)
    samples += seen
    for name in solids:
      total[name] += count[name]
  print(f"  {samples} spots on the legs and the torso at every lean; sunk "
        f"more than {1000 * SUNK:.0f} mm: " + ", ".join(
          f"in the {k} {total[k]}" for k in solids))
  return [f"{total[k]} spots of the legs or torso are sunk in the {k}, the "
          f"deepest {1000 * worst[k][0]:.1f} mm at ({worst[k][1].x:+.3f}, "
          f"{worst[k][1].y:+.3f}, {worst[k][1].z:+.3f})"
          for k in solids if total[k]]


def check_gaiter() -> List[str]:
  """The gear lever's gaiter, as drawn, stands on the floor of its bay."""
  shell = tree_of(["shell"])
  verts = [v for piece, _ in make_car.BODY_PIECES["gaiter"] for v in piece]
  low = min(v.z for v in verts)
  foot = [v for v in verts if v.z < low + 0.001]
  gaps = []
  for v in foot:
    hit = shell.ray_cast(v + Vector((0, 0, 0.001)), Vector((0, 0, -1)))[0]
    gaps.append(math.inf if hit is None else v.z - hit.z)
  most = max(abs(g) for g in gaps)
  base = Vector(make_car.LEVER_BASE)
  off = max(math.hypot(v.x - base.x, v.y - base.y) for v in verts)
  print(f"  gaiter's {len(foot)} foot corners off the floor under them by "
        f"at most {1000 * most:.2f} mm")
  if most > 0.0015 or off > 0.04:
    return [f"the gaiter does not stand on a floor round the lever: off "
            f"by {1000 * most:.1f} mm, {1000 * off:.0f} mm from its pivot"]
  return []


def in_wheel(p: Vector) -> float:
  """
  How deep p, in the wheel's own frame, is in the steering wheel at some
  turn of it: the rim, the hub, or anywhere a spoke can be. 0 or less: clear.
  """
  r = math.hypot(p.x, p.y)
  rim = WHEEL_TUBE - math.hypot(r - WHEEL_R, p.z)
  # a spoke runs from the hub, 30 mm behind the rim's plane, to the rim
  lies = -0.03 * (1.0 - min(r / WHEEL_R, 1.0))
  spoke = min(0.0075 - abs(p.z - lies), WHEEL_R - WHEEL_TUBE - 0.002 - r)
  hub = min(0.05 - r, p.z + 0.042, -0.010 - p.z)
  return max(rim, spoke, hub)


def check_wheel(poses: Optional[List[Dict[str, object]]] = None
                ) -> List[str]:
  """
  The forearms never touch the steering wheel, and a hand off the rim does
  not either, from a fifth of the way to the lever on: until then it is
  letting go of the rim it held.
  """
  poses = game_poses() if poses is None else poses
  back = Matrix.Rotation(-make_car.STEER_TILT, 3, "Y")
  org = Vector(make_car.STEER_POS)
  gloves = {s: [v.co.copy() for v in bpy.data.objects[n].data.vertices][::3]
            for s, n in ((1.0, "driver_glove_L"), (-1.0, "driver_glove_R"))}
  around = _sphere(48)
  worst = {"forearm": (0.0, ""), "glove off the rim": (0.0, "")}
  looked = 0
  for pose in poses:
    el, wr, hand, axis, cuff = (Vector(pose[k]) for k in (
      "elbow", "wrist", "hand", "grip", "cuff"))
    words = pose["label"].split()
    label = f"{'left' if pose['side'] > 0 else 'right'} {pose['label']}"
    parts = [("forearm", el.lerp(wr, i / 10) + d * (0.033 - 0.0007 * i))
             for i in range(11) for d in around]
    off = words[0] in ("gear", "shifting", "across") or (
      words[0] == "reach" and float(words[3]) > LET_GO)
    if off:
      looked += 1
      frame = Matrix((axis, cuff.cross(axis), cuff)).transposed()
      parts += [("glove off the rim", hand + frame @ v)
                for v in gloves[pose["side"]]]
    for what, p in parts:
      deep = in_wheel(back @ (p - org))
      if deep > worst[what][0]:
        worst[what] = (deep, label)
  print(f"  {len(poses)} poses, {looked} with a hand off the rim; deepest "
        "in the wheel: " + ", ".join(
          f"{k} {1000 * v[0]:.1f} mm" for k, v in worst.items()))
  if looked < 1000:
    return [f"only {looked} poses with a hand off the rim: it is blind"]
  return [f"the {k} goes {1000 * v[0]:.1f} mm into the steering wheel, at "
          f"{v[1]}" for k, v in worst.items() if v[0] > 0.0005]


@functools.lru_cache(maxsize=None)
def game_poses() -> List[Dict[str, object]]:
  """Every arm pose, from the game's own code run headless."""
  godot = shutil.which("godot")
  if godot is None:
    raise RuntimeError("godot is not installed: the arm poses come from it")
  with tempfile.TemporaryDirectory() as folder:
    dump = os.path.join(folder, "poses.json")
    done = subprocess.run(
      [godot, "--headless", "--path", GODOT_DIR, "--script",
       "res://test_arms.gd"], env=dict(os.environ, DUMP=dump),
      capture_output=True, text=True, timeout=600)
    if done.returncode != 0:
      raise RuntimeError("godot/test_arms.gd failed:\n"
                         + done.stdout[-1500:])
    with open(dump, encoding="utf-8") as f:
      return json.load(f)


def _sphere(n: int) -> List[Vector]:
  out = []
  for i in range(n):
    z = 1 - 2 * (i + 0.5) / n
    q = math.sqrt(1 - z * z)
    out.append(Vector((q * math.cos(i * 2.39996), q * math.sin(i * 2.39996),
                       z)))
  return out


def _tree_of_object(name: str) -> BVHTree:
  o = bpy.data.objects[name]
  return BVHTree.FromPolygons(
    [o.matrix_world @ v.co for v in o.data.vertices],
    [list(q.vertices) for q in o.data.polygons])


def check_arms(poses: Optional[List[Dict[str, object]]] = None
               ) -> List[str]:
  """
  Every pose of the arms, gloves and moving shoulders, and the lever on its
  way through the gate: SHELL_GAP clear of the shell, and into nothing
  else. The car file in godot/ must be the one this script builds.
  """
  shell = tree_of(["shell"])
  coaming = tree_of(["coaming"])
  others = tree_of([k for k in make_car.BODY_PIECES
                    if k not in ("shell", "coaming")])
  body, legs = (_tree_of_object(n)
                for n in ("driver_torso", "driver_legs"))
  gloves = {s: [v.co.copy() for v in bpy.data.objects[n].data.vertices]
            for s, n in ((1.0, "driver_glove_L"), (-1.0, "driver_glove_R"))}
  least: Dict[str, Tuple[float, str]] = {}

  def keep(what: str, gap: float, label: str) -> None:
    if gap < least.get(what, (math.inf, ""))[0]:
      least[what] = (gap, label)

  def to_solid(tree: BVHTree, p: Vector, r: float) -> float:
    dist = tree.find_nearest(p)[3]
    if p.z < 0.34 and inside(tree, p):
      return -dist - r
    return dist - r

  def to_loose(p: Vector, r: float) -> float:
    loc, normal, _, dist = others.find_nearest(p)
    if (p - loc).dot(normal) < 0.0 and dist < 0.02:
      return -dist - r
    return dist - r

  def into(tree: BVHTree, p: Vector, r: float) -> float:
    loc, normal, _, dist = tree.find_nearest(p)
    if (p - loc).dot(normal) < 0.0 and dist < 0.04:
      return -dist - r
    return dist - r

  poses = game_poses() if poses is None else poses
  hip = Vector(make_car.HIP_PIVOT)
  closest: List[Tuple[float, int]] = []
  nearest_legs: List[Tuple[float, int]] = []
  for count, pose in enumerate(poses):
    sh, el, wr, hand, axis, cuff, rest = (
      Vector(pose[k]) for k in ("shoulder", "elbow", "wrist", "hand",
                                "grip", "cuff", "rest"))
    sy = pose["side"]
    label = (f"{'left' if sy > 0 else 'right'} {pose['label']} lean "
             f"{pose['roll']:+.2f} {pose['pitch']:+.2f}")
    lean = (Matrix.Rotation(pose["pitch"], 3, "Y")
            @ Matrix.Rotation(pose["roll"], 3, "X"))
    back = lean.transposed()
    balls = []
    for i in range(11):
      u = i / 10
      balls.append((sh.lerp(el, u), 0.040 - 0.008 * u, "upper"))
      balls.append((el.lerp(wr, u), 0.033 - 0.007 * u, "fore"))
    balls.append((el, 0.041, "elbow"))
    for p, r, part in balls:
      keep("arm to shell", to_solid(shell, p, r), label)
      keep("arm to coaming", to_solid(coaming, p, r), label)
      keep("arm to other parts", to_loose(p, r), label)
      keep("arm to legs", into(legs, p, r), label)
      if part != "upper" or (p - sh).length >= 0.12:
        keep("arm to torso", into(body, hip + back @ (p - hip), r), label)
    off = lean @ Vector((0.0, -sy * 0.020, 0.010))
    for i in range(5):
      p = (rest + off).lerp(sh + off, i / 4)
      keep("shoulder to shell", to_solid(shell, p, 0.070), label)
      keep("shoulder to coaming", to_solid(coaming, p, 0.070), label)
    frame = Matrix((axis, cuff.cross(axis), cuff)).transposed()
    near = math.inf
    near_leg = math.inf
    for v in gloves[sy][::6]:
      p = hand + frame @ v
      gap = to_solid(shell, p, 0.0)
      near = min(near, gap)
      keep("glove to shell", gap, label)
      keep("glove to coaming", to_solid(coaming, p, 0.0), label)
      keep("glove to other parts", to_loose(p, 0.0), label)
      leg = into(legs, p, 0.0)
      near_leg = min(near_leg, leg)
      keep("glove to legs", leg, label)
      keep("glove to torso", into(body, hip + back @ (p - hip), 0.0), label)
    closest.append((near, count))
    nearest_legs.append((near_leg, count))
  for _, count in sorted(closest)[:GLOVE_AGAIN]:
    pose = poses[count]
    hand, axis, cuff = (Vector(pose[k]) for k in ("hand", "grip", "cuff"))
    sy = pose["side"]
    label = (f"{'left' if sy > 0 else 'right'} {pose['label']} lean "
             f"{pose['roll']:+.2f} {pose['pitch']:+.2f}")
    frame = Matrix((axis, cuff.cross(axis), cuff)).transposed()
    for v in gloves[sy]:
      p = hand + frame @ v
      keep("glove to shell", to_solid(shell, p, 0.0), label)
      keep("glove to other parts", to_loose(p, 0.0), label)
  for _, count in sorted(nearest_legs)[:GLOVE_AGAIN]:
    pose = poses[count]
    hand, axis, cuff = (Vector(pose[k]) for k in ("hand", "grip", "cuff"))
    sy = pose["side"]
    label = (f"{'left' if sy > 0 else 'right'} {pose['label']} lean "
             f"{pose['roll']:+.2f} {pose['pitch']:+.2f}")
    frame = Matrix((axis, cuff.cross(axis), cuff)).transposed()
    for v in gloves[sy]:
      keep("glove to legs", into(legs, hand + frame @ v, 0.0), label)
  base = Vector(make_car.LEVER_BASE)
  lever = [v.co.copy() for v in bpy.data.objects["gear_lever"].data.vertices
           if v.co.z > 0.055]
  paths = [(k * 0.27 / 6, roll) for roll in (-0.09, 0.0, 0.09)
           for k in range(-6, 7)]
  paths += [(0.0, -0.09 + k * 0.018) for k in range(11)]
  for pitch, roll in paths:
    turn = Matrix.Rotation(pitch, 3, "Y") @ Matrix.Rotation(roll, 3, "X")
    for v in lever:
      keep("lever to shell", to_solid(shell, base + turn @ v, 0.0),
           f"lever {pitch:+.2f} {roll:+.2f}")
  bad = []
  print(f"  {len(poses)} arm poses from the game, least gaps (mm):")
  for what, (gap, label) in sorted(least.items()):
    need = SHELL_GAP if what.endswith("to shell") else 0.0
    print(f"    {what:24} {1000 * gap:+6.1f}  ({label})")
    if gap < need:
      bad.append(f"{what}: {1000 * gap:+.1f} mm, needs {1000 * need:.0f}, "
                 f"at {label}")
  return bad
