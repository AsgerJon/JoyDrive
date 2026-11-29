"""
Geometric sanity checks on the car meshes. Exits non zero on any failure,
including a crash of the checks themselves.

Run with:
  blender -b --factory-startup --python-exit-code 1 -P assets/check_car.py
The exit code flag matters: without it Blender reports success even when a
script cannot be loaded.

Covers what a still picture hides: faces without a material, fixed parts of
an upright inside the volume swept by the spinning wheel and disc, the
leaning driver and the steering rim against the cockpit coaming, the front
wishbones against their chassis brackets, the rear outrigger legs against
the skin, the helmet band against the brow and the tail stripe against the
surface it is painted on. The game meets the ground with the chassis meshes
it draws (core/src/mesh_contact.rs), so here it checks what that does not
cover: that the visible tyres are the torus of the tyre model, that no
upright, brake disc or spinner is on the outer envelope of the car and that
every wishbone mesh is given contact of its own. check_cockpit.py adds: the
skin open only where meant, the lever gaiter on its floor, and the driver's
arms in every pose the game gives them, from godot/test_arms.gd, so godot
must be installed. It does not cover the other parts that only exist at run
time. What the suspension travel and the steering bring out is checked by
core/src/bin/hullcheck.rs, and the contact of each part by
core/src/bin/meshcheck.rs.
"""
from __future__ import annotations

import math
import os
import re
import sys
import traceback
from typing import Dict, List, Match, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# importing the model script must not leave a cache folder in assets/
sys.dont_write_bytecode = True
import make_car  # noqa: E402  (imports bpy first)
import check_cockpit  # noqa: E402
import bmesh  # noqa: E402
import bpy  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402
from mathutils.kdtree import KDTree  # noqa: E402

# least depth of a rear outrigger leg end under the skin
FOOT_DEPTH = 0.010
# smallest accepted gap between a spinning part and a fixed one
CLEARANCE = 0.0025
# spacing of the surface samples; gaps read at most this much high
STEP = 0.0008
# beyond the outer radius of either tyre
REACH = 0.45
# smallest accepted gap between the steering rim and the coaming
RIM_CLEARANCE = 0.003
# paint may stand at most this far off the surface under it
PAINT_LIFT = 0.003
# behind the cockpit, ahead of x = -0.80, paint may not run down a slope
# steeper than this: on the rounded fairing nose it looks like a loose flap
PAINT_TILT = math.radians(35.0)
# torso lean limits used by godot/main.gd, radians
ROLL = 0.0045 * 20.0
PITCH = 0.0030 * 20.0


def triangles(obj: bpy.types.Object, skip: Tuple[str, ...] = (),
              only: Tuple[str, ...] = ()) -> List[Tuple[Vector, ...]]:
  """World space triangles of obj, filtered by material name."""
  me = obj.data
  me.calc_loop_triangles()
  out = []
  for tri in me.loop_triangles:
    slot = me.materials[tri.material_index] if me.materials else None
    name = "" if slot is None else slot.name.split(".")[0]
    if name in skip or (only and name not in only):
      continue
    out.append(tuple(obj.matrix_world @ me.vertices[i].co
                     for i in tri.vertices))
  if not out:
    raise ValueError(f"{obj.name}: no faces to check, only={only}")
  return out


def meridian(tris: List[Tuple[Vector, ...]]
             ) -> List[Tuple[float, float]]:
  """Surface samples as (radius, axial) in a wheel frame, thinned."""
  cells: Dict[Tuple[int, int], Tuple[float, float]] = {}
  for a, b, c in tris:
    if min(math.hypot(p.x, p.y) for p in (a, b, c)) > REACH:
      continue
    longest = max((a - b).length, (b - c).length, (c - a).length)
    n = max(1, int(math.ceil(longest / STEP)))
    for i in range(n + 1):
      for j in range(n + 1 - i):
        p = a + (b - a) * (i / n) + (c - a) * (j / n)
        r = math.hypot(p.x, p.y)
        if r <= REACH:
          cells.setdefault((round(r / STEP), round(p.z / STEP)), (r, p.z))
  return list(cells.values())


def gap(spinning: List[Tuple[float, float]],
        fixed: List[Tuple[float, float]]
        ) -> Tuple[float, float, float]:
  """Smallest distance between two sample sets, and where it is."""
  tree = KDTree(len(spinning))
  for k, (r, z) in enumerate(spinning):
    tree.insert((r, z, 0.0), k)
  tree.balance()
  best = (math.inf, 0.0, 0.0)
  for r, z in fixed:
    dist = tree.find((r, z, 0.0))[2]
    if dist < best[0]:
      best = (dist, r, z)
  return best


def check_materials() -> List[str]:
  """Every face of every mesh must have a material."""
  bad = []
  for obj in bpy.data.objects:
    if obj.type != "MESH":
      continue
    mats = obj.data.materials
    bare = sum(1 for p in obj.data.polygons
               if not mats or mats[p.material_index] is None)
    if bare:
      bad.append(f"{obj.name}: {bare} faces without a material")
  return bad


def check_corners() -> List[str]:
  """Fixed upright parts must clear everything that spins with a wheel."""
  bad = []
  for name, sy in make_car.CORNERS:
    side = "L" if sy > 0 else "R"
    axle = "front" if name.startswith("F") else "rear"
    spinners = [f"wheel_{axle}", f"rotor_{side}", f"spinner_{side}"]
    # pads are meant to touch the disc faces
    fixed = meridian(triangles(bpy.data.objects["upright_" + name],
                               skip=("pad",)))
    for part in spinners:
      dist, r, z = gap(meridian(triangles(bpy.data.objects[part])), fixed)
      line = (f"upright_{name} / {part}: gap {1000 * dist:.1f} mm "
              f"at r {r:.3f}, axial {z:+.3f}")
      print("  " + line)
      if dist < CLEARANCE:
        bad.append(line)
  return bad


def tree_of(tris: List[Tuple[Vector, ...]]) -> BVHTree:
  """Search tree over a triangle soup."""
  return BVHTree.FromPolygons(
    [v for tri in tris for v in tri],
    [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(tris))])


def check_rim() -> List[str]:
  """The steering rim is round, so one pose covers every steering angle."""
  coaming = tree_of(triangles(bpy.data.objects["car_body"],
                              only=("coaming_leather",)))
  rim = triangles(bpy.data.objects["steer_rim"], only=("wood",))
  hits = len(coaming.overlap(tree_of(rim)))
  dist = min(coaming.find_nearest(v)[3] for tri in rim for v in tri)
  print(f"  rim to coaming: {1000 * dist:.1f} mm, {hits} triangle pairs cut")
  if hits or dist < RIM_CLEARANCE:
    return [f"steering rim too close to the coaming: {1000 * dist:.1f} mm, "
            f"{hits} triangle pairs cut"]
  return []


def check_wishbones() -> List[str]:
  """A wishbone may touch its chassis brackets only through the pin."""
  frame = tree_of(triangles(bpy.data.objects["car_body"],
                            only=("wb_gunmetal",)))
  bad = []
  for k in (0, 1):
    name = make_car.CORNERS[k][0]
    pts = make_car.corner_points(k)
    for arm, keys in (("arm_lo_", ("lp1", "lp2", "lb")),
                      ("arm_hi_", ("up1", "up2", "ub"))):
      obj = bpy.data.objects[arm + name]
      a, b, c = (pts[key] for key in keys)
      # the sim places the body at this weighted point, chassis frame
      shift = (a + b + 2 * c) * 0.25 - Vector((0.0, 0.0, make_car.Z0))
      placed = [tuple(v + shift for v in tri) for tri in triangles(obj)]
      hits = len(frame.overlap(tree_of(placed)))
      if hits:
        bad.append(
          f"{arm + name} cuts chassis tubing: {hits} triangle pairs")
  return bad


def check_helmet() -> List[str]:
  """The coloured band must not hang below the cut edge of the helmet."""
  head = bpy.data.objects["driver_head"]
  band = triangles(head, only=("helmet_band",))
  low = min(v.z for tri in band for v in tri)
  brow = min(v.z for tri in triangles(head, only=("helmet",)) for v in tri)
  print(f"  band lowest {low:.4f}, brow {brow:.4f}")
  if low < brow - 0.001:
    return [f"helmet band reaches {1000 * (brow - low):.0f} mm below brow"]
  return []


def check_stripe() -> List[str]:
  """The tail stripe must lie on the surface, not float or sink into it."""
  body = bpy.data.objects["car_body"]
  paint = [t for t in triangles(body, only=("white",))
           if max(v.x for v in t) < -0.55]
  if not paint:
    return ["no white paint found on the tail"]
  under = tree_of(triangles(body, skip=("white",)))
  worst, sunk = 0.0, 0
  for a, b, c in paint:
    for p in (a, b, c, (a + b) / 2, (b + c) / 2, (c + a) / 2,
              (a + b + c) / 3):
      # the filler cap deliberately sits on top of the stripe
      if math.hypot(p.x + 1.10, p.y) < 0.055:
        continue
      worst = max(worst, under.find_nearest(p)[3])
      hit = under.ray_cast(p + Vector((0, 0, 0.05)), Vector((0, 0, -1)))[0]
      if hit is not None and hit.z > p.z + 0.0002:
        sunk += 1
  print(f"  stripe stands up to {1000 * worst:.1f} mm off, "
        f"{sunk} points sunk")
  up = Vector((0.0, 0.0, 1.0))
  steepest = 0.0
  for a, b, c in paint:
    normal = (b - a).cross(c - a)
    if max(a.x, b.x, c.x) > -0.80 and normal.length > 1e-12:
      tilt = up.angle(normal)
      steepest = max(steepest, min(tilt, math.pi - tilt))
  print(f"  steepest paint near its front: {math.degrees(steepest):.0f} deg")
  bad = []
  if steepest > PAINT_TILT:
    deg = math.degrees(steepest)
    bad.append(f"tail stripe runs down a {deg:.0f} deg face")
  if worst > PAINT_LIFT:
    bad.append(f"tail stripe floats {1000 * worst:.1f} mm off the surface")
  if sunk:
    bad.append(f"tail stripe is under the surface at {sunk} points")
  return bad


def from_car_rs(pattern: str) -> Match[str]:
  """A definition read from core/src/car.rs, so there is only the one."""
  here = os.path.dirname(os.path.abspath(__file__))
  path = os.path.join(here, "..", "core", "src", "car.rs")
  with open(path, encoding="utf-8") as f:
    found = re.search(pattern, f.read())
  if found is None:
    raise ValueError(f"car.rs no longer matches {pattern!r}")
  return found


def chassis_meshes() -> List[str]:
  """The meshes the game uses for chassis ground contact."""
  body = from_car_rs(r"const CHASSIS_MESHES[^=]*=\s*\[([^\]]*)\]").group(1)
  return re.findall(r'"(\w+)"', body)


def wishbone_meshes() -> List[str]:
  """The wishbone meshes the game gives ground contact of their own."""
  body = from_car_rs(r"const WISHBONES[^=]*=\s*\[([^\]]*)\]").group(1)
  return re.findall(r'"(\w+)"', body)


def tyre_sizes() -> List[Tuple[str, float, float]]:
  """Axle, outer radius and width of the tyres as simulated."""
  m = from_car_rs(r"let \(rad, width\) = if front \{ \(([\d.]+), "
                  r"([\d.]+)\) \} else \{ \(([\d.]+), ([\d.]+)\) \};")
  a, b, c, d = (float(x) for x in m.groups())
  return [("front", a, b), ("rear", c, d)]


def check_roles() -> List[str]:
  """Every mesh of the model must be accounted for in ground contact."""
  known = ("wheel_", "spinner_", "rotor_", "upright_", "driver_glove_")
  on_chassis = chassis_meshes()
  arms = wishbone_meshes()
  bad = [f"{n} is in car.rs CHASSIS_MESHES but not in the model"
         for n in on_chassis if n not in bpy.data.objects]
  bad += [f"{n} is in car.rs WISHBONES but not in the model"
          for n in arms if n not in bpy.data.objects]
  for obj in bpy.data.objects:
    if obj.type == "MESH" and obj.name not in on_chassis \
        and obj.name not in arms and not obj.name.startswith(known):
      bad.append(f"{obj.name}: new mesh, neither in CHASSIS_MESHES or "
                 "WISHBONES nor of a known kind, so nothing says what it "
                 "can touch")
  return bad


def check_tyres() -> List[str]:
  """The visible tyre is the torus of the tyre model, nothing beyond it."""
  bad = []
  for axle, radius, width in tyre_sizes():
    half = 0.5 * width
    wheel = bpy.data.objects[f"wheel_{axle}"]
    envelope: Dict[int, Tuple[float, float]] = {}
    for tri in triangles(wheel, only=("tyre",)):
      for v in tri:
        rho = math.hypot(v.x, v.y)
        if rho < radius - half - 1e-4:
          continue
        key = round(v.z * 1e5)
        if rho > envelope.get(key, (0.0, 0.0))[0]:
          envelope[key] = (rho, v.z)
    beyond, short = 0.0, 0.0
    for rho, z in envelope.values():
      torus = radius - half + math.sqrt(max(half * half - z * z, 0.0))
      beyond = max(beyond, rho - torus)
      short = max(short, torus - rho)
    # how far wheel and spinners reach outside the convex hull of the
    # torus: only what is within it is covered by the tyre contact
    outside = 0.0
    for name in (f"wheel_{axle}", "spinner_L", "spinner_R"):
      for v in bpy.data.objects[name].data.vertices:
        out = max(math.hypot(v.co.x, v.co.y) - (radius - half), 0.0)
        far = math.hypot(out, v.co.z) if out > 0.0 else abs(v.co.z)
        outside = max(outside, far - half)
    print(f"  {axle}: visible beyond the torus {1000 * beyond:.2f} mm, "
          f"short of it {1000 * short:.2f} mm; wheel and spinners reach "
          f"{1000 * outside:.2f} mm outside its hull")
    if beyond > 0.0005 or short > 0.0005:
      bad.append(f"{axle} tyre differs from the tyre model")
    if outside > 0.0002:
      bad.append(f"{axle} wheel or spinner reaches {1000 * outside:.1f} mm "
                 "beyond what the tyre contact covers")
  return bad


def check_envelope() -> List[str]:
  """
  Uprights, brake discs and spinners have ground contact meant for when a
  tyre has given way. None of them may be on the convex hull of the whole
  car, or it could rest on steel with its tyres round. This looks at the
  drawn pose.
  """
  zv = Vector((0.0, 0.0, make_car.Z0))
  cloud: List[Tuple[str, Vector]] = []

  def put(name: str, turn: Matrix, shift: Vector) -> None:
    obj = bpy.data.objects[name]
    cloud.extend((name, turn @ (obj.matrix_world @ v.co) + shift)
                 for v in obj.data.vertices)

  same = Matrix.Identity(3)
  for name in chassis_meshes():
    put(name, same, Vector())
  to_wheel = Matrix.Rotation(-math.pi / 2, 3, "X")
  for k, (corner, sy) in enumerate(make_car.CORNERS):
    pts = make_car.corner_points(k)
    side = "L" if sy > 0 else "R"
    axle = "front" if k < 2 else "rear"
    for name in (f"upright_{corner}", f"wheel_{axle}", f"spinner_{side}",
                 f"rotor_{side}"):
      put(name, to_wheel, pts["hub"] - zv)
    if k < 2:
      for arm, keys in (("arm_lo_", ("lp1", "lp2", "lb")),
                        ("arm_hi_", ("up1", "up2", "ub"))):
        a, b, c = (pts[key] for key in keys)
        put(arm + corner, same, (a + b + 2 * c) * 0.25 - zv)
  hull = bmesh.new()
  for _, p in cloud:
    hull.verts.new(p)
  hull.verts.ensure_lookup_table()
  made = bmesh.ops.convex_hull(hull, input=hull.verts)
  inside = {e for e in made["geom_interior"] + made["geom_unused"]
            if isinstance(e, bmesh.types.BMVert)}
  outer = sorted({cloud[i][0] for i, v in enumerate(hull.verts)
                  if v not in inside and v.link_faces})
  hull.free()
  print("  on the outer envelope:", ", ".join(outer))
  steel = [n for n in outer
           if n.startswith(("upright_", "rotor_", "spinner_"))]
  return [f"{n} reaches the ground before any tyre does" for n in steel]


def check_outriggers() -> List[str]:
  """
  Each leg of a rear outrigger must end at least FOOT_DEPTH under the drawn
  red skin, and where it goes through must have a weld pad whose underside
  is under the skin all round, so that no gap shows beneath it.
  """
  body = bpy.data.objects["car_body"]
  skin = triangles(body, only=("racing_red",))
  tree = BVHTree.FromPolygons(
    [v for tri in skin for v in tri],
    [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(skin))])
  cloud = KDTree(len(body.data.vertices))
  for i, v in enumerate(body.data.vertices):
    cloud.insert(body.matrix_world @ v.co, i)
  cloud.balance()

  def depth(p: Vector) -> float:
    near, normal, _, far = tree.find_nearest(p)
    return far if (p - near).dot(normal) < 0.0 else -far

  around = [2.0 * math.pi * i / 32 for i in range(32)]
  bad = []
  shallowest, flush = math.inf, math.inf
  for k in (2, 3):
    for foot, top in make_car.tower_legs(k):
      axis = (top - foot).normalized()
      u = axis.orthogonal().normalized()
      cap = min(depth(foot + (u * math.cos(a) + axis.cross(u) * math.sin(a))
                      * 0.019) for a in around)
      shallowest = min(shallowest, cap)
      if cap < FOOT_DEPTH:
        bad.append(f"outrigger leg end at x {foot.x:+.2f}: only "
                   f"{1000 * cap:.1f} mm under the skin")
      at = make_car.skin_entry(foot, top)
      n = make_car.skin_side_normal(at)
      lean = (top - foot).normalized()
      lean = (lean - n * lean.dot(n)).normalized()
      ring = [lean * (make_car.PAD_LONG * math.cos(a))
              + n.cross(lean) * (make_car.PAD_WIDE * math.sin(a))
              for a in around]
      # the pad must be in the mesh, and its underside under the skin
      missing = max(cloud.find(at + n * make_car.PAD_ABOVE + q)[2]
                    for q in ring)
      under = min(depth(at - n * make_car.PAD_BELOW + q) for q in ring)
      flush = min(flush, under)
      if missing > 0.001:
        bad.append(f"outrigger leg to x {foot.x:+.2f} has no weld pad")
      if under < 0.0:
        bad.append(f"weld pad at x {at.x:+.2f} shows a gap beneath: "
                   f"{-1000 * under:.1f} mm")
  print(f"  leg ends at least {1000 * shallowest:.1f} mm under the skin, "
        f"pad undersides at least {1000 * flush:.1f} mm under it")
  return bad


def check_coaming() -> List[str]:
  """The torso must not cut the coaming at any lean the game allows."""
  rim = triangles(bpy.data.objects["car_body"], only=("coaming_leather",))
  verts = [v for tri in rim for v in tri]
  rim_tree = BVHTree.FromPolygons(
    verts, [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(rim))])
  torso = bpy.data.objects["driver_torso"]
  hip = Vector(make_car.HIP_PIVOT)
  body = [tuple(v - hip for v in tri) for tri in triangles(torso)]
  bad = []
  closest = math.inf
  rim_points = [v for tri in rim for v in tri]
  # the legs stay where they are while the torso leans
  legs = triangles(bpy.data.objects["driver_legs"])
  still = BVHTree.FromPolygons(
    [v for tri in legs for v in tri],
    [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(legs))])
  if rim_tree.overlap(still):
    bad.append("the legs cut the coaming")
  for roll in (-ROLL, 0.0, ROLL):
    for pitch in (-PITCH, 0.0, PITCH):
      turn = Matrix.Rotation(pitch, 3, "Y") @ Matrix.Rotation(roll, 3, "X")
      pts = [turn @ v + hip for tri in body for v in tri]
      tree = BVHTree.FromPolygons(
        pts, [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(body))])
      hits = len(rim_tree.overlap(tree))
      near = min(tree.find_nearest(v)[3] for v in rim_points)
      closest = min(closest, near)
      if hits:
        bad.append(f"torso cuts the coaming at roll {roll:+.2f}, pitch "
                   f"{pitch:+.2f}: {hits} triangle pairs")
  print(f"  closest torso comes to the coaming: {1000 * closest:.1f} mm")
  return bad


def main() -> None:
  """Build the car, run every check and report."""
  make_car.build_all()
  bpy.context.view_layer.update()
  bad: List[str] = []
  for title, check in (("materials", check_materials),
                       ("wheel corners", check_corners),
                       ("coaming and torso", check_coaming),
                       ("cockpit openings", check_cockpit.check_openings),
                       ("the line of the car's side",
                        check_cockpit.check_beltline),
                       ("padded rim on the cockpit edge",
                        check_cockpit.check_coaming_edge),
                       ("walls of no thickness", check_cockpit.check_sheets),
                       ("lever gaiter", check_cockpit.check_gaiter),
                       ("torso and legs in their room",
                        check_cockpit.check_legs),
                       ("driver's arms and lever", check_cockpit.check_arms),
                       ("arms and gloves off the steering wheel",
                        check_cockpit.check_wheel),
                       ("steering rim", check_rim),
                       ("front wishbones", check_wishbones),
                       ("rear outriggers", check_outriggers),
                       ("helmet band", check_helmet),
                       ("tail stripe", check_stripe),
                       ("tyres against the tyre model", check_tyres),
                       ("outer envelope", check_envelope),
                       ("every mesh accounted for", check_roles)):
    print(f"== {title}")
    found = check()
    for line in found:
      print("FAIL " + line)
    bad += found
  print(f"== {len(bad)} failure(s)")
  sys.stdout.flush()
  if bad:
    os._exit(1)


if __name__ == "__main__":
  try:
    main()
  except BaseException:
    # Blender exits 0 after an uncaught exception, so force the status
    traceback.print_exc()
    sys.stderr.flush()
    sys.stdout.flush()
    os._exit(1)
