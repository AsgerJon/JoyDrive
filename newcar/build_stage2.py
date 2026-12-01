"""
The new car as a Blender model, drawn from the very solids the checks use,
at the standard poses, and pictures of it. Run:
  blender -b --factory-startup --python-exit-code 1 \
    -P newcar/build_stage2.py -- OUTDIR [--stills]
Writes OUTDIR/stage2_<pose>.glb (what is fitted) for every pose, and
OUTDIR/stage2_rest_guides.glb with see through guides for what is only
given room. Z up, metres.
"""
from __future__ import annotations

import math
import os
import sys
from typing import List

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True

import bpy  # noqa: E402  (before mathutils)
import numpy as np  # noqa: E402
from mathutils import Vector  # noqa: E402

import assembly  # noqa: E402
import lathe  # noqa: E402
import geometry as geo  # noqa: E402
import kinematics as kin  # noqa: E402
import package as pkg  # noqa: E402
import rates  # noqa: E402
import solid as sd  # noqa: E402

SIDES = 24
# colour, metallic, roughness, alpha
LOOKS = {
  "frame": ((0.16, 0.19, 0.22), 0.7, 0.40, 1.0),
  "bracket": ((0.75, 0.55, 0.18), 0.8, 0.35, 1.0),
  "steel": ((0.34, 0.33, 0.31), 0.9, 0.35, 1.0),
  "bright": ((0.78, 0.79, 0.82), 0.95, 0.25, 1.0),
  "case": ((0.55, 0.57, 0.60), 0.9, 0.45, 1.0),
  "arm": ((0.52, 0.09, 0.05), 0.5, 0.40, 1.0),
  "joint": ((0.88, 0.80, 0.55), 0.9, 0.30, 1.0),
  "socket": ((0.88, 0.80, 0.55), 0.9, 0.30, 1.0),
  "spider": ((0.20, 0.20, 0.19), 0.9, 0.35, 1.0),
  "bearing": ((0.62, 0.64, 0.70), 1.0, 0.18, 1.0),
  "cage": ((0.72, 0.55, 0.22), 0.9, 0.35, 1.0),
  "pivot": ((0.80, 0.62, 0.25), 0.8, 0.30, 1.0),
  "bush": ((0.10, 0.10, 0.11), 0.1, 0.60, 1.0),
  "damper": ((0.30, 0.33, 0.40), 0.8, 0.35, 1.0),
  "seat": ((0.65, 0.67, 0.70), 0.9, 0.35, 1.0),
  "spring": ((0.05, 0.24, 0.50), 0.6, 0.35, 1.0),
  "rubber": ((0.55, 0.40, 0.05), 0.0, 0.75, 1.0),
  "guide_brake": ((0.95, 0.45, 0.10), 0.0, 0.6, 0.45),
  "guide_tyre": ((0.08, 0.08, 0.10), 0.0, 0.8, 0.22),
  "guide_wheel": ((0.40, 0.42, 0.45), 0.3, 0.6, 0.22),
  "guide_driver": ((0.85, 0.85, 0.80), 0.0, 0.8, 0.30),
  "guide_room": ((0.15, 0.50, 0.85), 0.0, 0.8, 0.14),
  "guide_bar": ((0.15, 0.70, 0.45), 0.0, 0.8, 0.38),
}
# the parts whose plain steel is painted as suspension links
ARMS = ("lower_wishbone", "upper_wishbone", "tie_rod", "radius_arm",
        "arb_arm", "arb_link")


def material(look: str) -> bpy.types.Material:
  """The plain material of a look."""
  found = bpy.data.materials.get(look)
  if found:
    return found
  colour, metal, rough, alpha = LOOKS[look]
  m = bpy.data.materials.new(look)
  m.use_nodes = True
  bsdf = m.node_tree.nodes["Principled BSDF"]
  bsdf.inputs["Base Color"].default_value = (*colour, 1.0)
  bsdf.inputs["Metallic"].default_value = metal
  bsdf.inputs["Roughness"].default_value = rough
  bsdf.inputs["Alpha"].default_value = alpha
  m.diffuse_color = (*colour, alpha)
  return m


def _frame_of(u: np.ndarray) -> tuple:
  first = np.cross(u, (1.0, 0.0, 0.0))
  if np.linalg.norm(first) < 0.1:
    first = np.cross(u, (0.0, 1.0, 0.0))
  first /= np.linalg.norm(first)
  return first, np.cross(u, first)


def _cylinder(s: sd.Solid, sides: int) -> tuple:
  first, second = _frame_of(s.axis())
  turns = [2.0 * math.pi * k / sides for k in range(sides)]
  ring = [first * math.cos(t) + second * math.sin(t) for t in turns]
  loops = [(s.a, s.outer), (s.b, s.outer), (s.b, s.inner), (s.a, s.inner)]
  if s.inner == 0.0:
    loops = loops[:2]
  verts = [c + r * radius for c, radius in loops for r in ring]
  faces = []
  count = len(loops)
  for q in range(count if count == 4 else 1):
    for k in range(sides):
      j = (k + 1) % sides
      a, b = q * sides, (q + 1) % count * sides
      faces.append((a + k, a + j, b + j, b + k))
  if count == 2:
    faces.append(tuple(reversed(range(sides))))
    faces.append(tuple(range(sides, 2 * sides)))
  return verts, faces


def _ball(s: sd.Solid, sides: int) -> tuple:
  rows = sides // 2
  verts, faces = [], []
  for i in range(rows + 1):
    polar = math.pi * i / rows
    for k in range(sides):
      turn = 2.0 * math.pi * k / sides
      verts.append(s.a + s.outer * np.array(
        (math.sin(polar) * math.cos(turn),
         math.sin(polar) * math.sin(turn), math.cos(polar))))
  for i in range(rows):
    for k in range(sides):
      j = (k + 1) % sides
      faces.append((i * sides + k, (i + 1) * sides + k,
                    (i + 1) * sides + j, i * sides + j))
  return verts, faces


def _turned(s: sd.Solid, sides: int) -> tuple:
  """A turned shape: its profile spun round, a ring at each corner."""
  first, second = _frame_of(s.axis())
  turns = [2.0 * math.pi * k / sides for k in range(sides)]
  ring = [first * math.cos(t) + second * math.sin(t) for t in turns]
  count = len(s.profile)
  verts = [s.a + s.axis() * z + r * radius for z, radius in s.profile
           for r in ring]
  faces = []
  for q in range(count):
    n = (q + 1) % count
    if s.profile[q][1] <= 1.0e-12 and s.profile[n][1] <= 1.0e-12:
      continue
    for k in range(sides):
      j = (k + 1) % sides
      faces.append((q * sides + k, q * sides + j, n * sides + j,
                    n * sides + k))
  return verts, faces


def _coil(s: sd.Solid) -> tuple:
  """The wire wound within the spring's bored envelope."""
  wire, turns = s.coil
  radius = (s.outer + s.inner) / 2.0
  first, second = _frame_of(s.axis())
  long = s.long()
  steps, round_ = int(turns * 36), 8
  lead = wire / 2.0
  verts, faces = [], []
  for i in range(steps + 1):
    t = i / steps
    turn = 2.0 * math.pi * turns * t
    out = first * math.cos(turn) + second * math.sin(turn)
    along = first * -math.sin(turn) + second * math.cos(turn)
    centre = (s.a + s.axis() * (lead + (long - 2 * lead) * t)
              + out * radius)
    go = along * radius * 2 * math.pi * turns + s.axis() * (long - 2 * lead)
    go /= np.linalg.norm(go)
    across = np.cross(go, out)
    for k in range(round_):
      a = 2.0 * math.pi * k / round_
      ring = out * math.cos(a) + across * math.sin(a)
      verts.append(centre + ring * lead)
  for i in range(steps):
    for k in range(round_):
      j = (k + 1) % round_
      faces.append((i * round_ + k, (i + 1) * round_ + k,
                    (i + 1) * round_ + j, i * round_ + j))
  faces.append(tuple(range(round_)))
  faces.append(tuple(reversed(range(steps * round_, (steps + 1) * round_))))
  return verts, faces


def _true_to(name: str, s: sd.Solid, verts: list, faces: list) -> None:
  """
  Stop if what is drawn is not the solid that was checked: every corner on
  the solid's surface (a coil's wire within its envelope), and the whole of
  the solid drawn, from end to end and from bore to skin, with every face.
  """
  pts = np.array(verts)
  out = s.distance(pts)
  if s.coil is not None:
    miss = float(out.max())
  else:
    miss = float(np.abs(out).max())
  if miss > 2.0e-5:
    raise ValueError(f"{name} is drawn {1000 * miss:.3f} mm from its solid")
  if isinstance(s, lathe.Lathe):
    rel = pts - s.a
    along = rel @ s.axis()
    radial = np.linalg.norm(rel - np.outer(along, s.axis()), axis=1)
    corners = np.stack((along, radial), axis=1)
    left = [p for p in s.profile
            if np.linalg.norm(corners - p, axis=1).min() > 2.0e-5]
    sides = len(verts) // len(s.profile)
    runs = sum(1 for _ in s.edges())
    whole = not left and len(faces) == runs * sides
  elif s.long() == 0.0:
    short = float(np.abs(np.ptp(pts, axis=0) - 2.0 * s.outer).max())
    whole = short < 0.02 * s.outer
  else:
    rel = pts - s.a
    along = rel @ s.axis()
    radial = np.linalg.norm(rel - np.outer(along, s.axis()), axis=1)
    reach = s.coil[0] if s.coil is not None else 2.0e-5
    ends = along.min() <= reach and along.max() >= s.long() - reach
    skin = radial.max() >= s.outer - reach
    bore = s.inner == 0.0 or radial.min() <= s.inner + reach
    whole = ends and skin and bore
    if s.coil is None:
      sides = len(verts) // (4 if s.inner > 0.0 else 2)
      whole = whole and len(faces) == (4 * sides if s.inner > 0.0
                                       else sides + 2)
  if not whole:
    raise ValueError(f"{name}: part of a solid is not drawn")


def draw(name: str, solids: List[sd.Solid], looks: List[str]
         ) -> bpy.types.Object:
  """One object holding the solids, each in its look."""
  verts, faces, slots = [], [], []
  used: List[str] = []
  for s, look in zip(solids, looks):
    if s.coil is not None:
      v, f = _coil(s)
    elif isinstance(s, lathe.Lathe):
      v, f = _turned(s, 64)
    elif s.long() == 0.0:
      v, f = _ball(s, SIDES)
    else:
      v, f = _cylinder(s, 48 if s.outer > 0.05 else SIDES)
    _true_to(name, s, v, f)
    if look not in used:
      used.append(look)
    base = len(verts)
    verts += [tuple(p) for p in v]
    faces += [tuple(base + i for i in face) for face in f]
    slots += [used.index(look)] * len(f)
  me = bpy.data.meshes.new(name)
  me.from_pydata(verts, [], faces)
  for look in used:
    me.materials.append(material(look))
  for poly, slot in zip(me.polygons, slots):
    poly.material_index = slot
  me.validate()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


def _look(part: str, s: sd.Solid) -> str:
  if s.look == "steel" and part in ARMS:
    return "arm"
  return s.look


def build(pose: tuple, guides: bool) -> None:
  """
  The car in a pose (rises, rack): the frame and differential, every
  fitted part, and if asked the guides.
  """
  rises, rack = pose
  perch = rates.perches()
  posed = assembly.car(rises, rack, perch)
  still = assembly.standing()
  tubes = [s for n, s in still if n.startswith("tube ")]
  draw("frame", tubes, ["frame"] * len(tubes))
  brackets = [s for n, s in still if n.startswith("bracket ")]
  draw("brackets", brackets,
       ["pivot" if s.look == "pivot" else "bracket" for s in brackets])
  for kind in ("differential case", "differential output L",
               "differential output R"):
    solids = [s for n, s in still if n == kind]
    draw(kind.replace(" ", "_"), solids, [s.look for s in solids])
  # both ends have parts of the same name: each says which end it is
  every = [("", p) for p in [posed["rack"]] + posed["arb"]["parts"]]
  for corner, got in posed["corners"].items():
    end = "front_" if corner[0] == "F" else "rear_"
    every += [(end, p) for p in got["parts"]]
  for end, part in every:
    if part.fitted:
      draw(end + part.key(), part.solids,
           [_look(part.name, s) for s in part.solids])
    elif guides:
      draw("ref_" + end + part.key(), part.solids,
           [s.look for s in part.solids])
  if guides:
    _guides()


def _guides() -> None:
  """See through stand ins for the driver and the rooms of later parts."""
  man = []
  for _, a, b, radius in pkg.DRIVER:
    if np.linalg.norm(b - a) > 1e-6:
      man.append(sd.Solid(a, b, radius))
    man += [sd.Solid(a, a, radius), sd.Solid(b, b, radius)]
  draw("ref_driver", man, ["guide_driver"] * len(man))
  bars = [sd.Solid(a, b, r) for n, a, b, r in pkg.BARS
          if n != "steering rack"]
  draw("ref_shafts", bars, ["guide_bar"] * len(bars))
  for name, low, high in pkg.ROOMS:
    bpy.ops.mesh.primitive_cube_add(size=1.0,
                                    location=Vector((low + high) / 2))
    o = bpy.context.active_object
    o.scale = Vector(high - low)
    o.name = "ref_room_" + name.replace(" ", "_")
    o.data.materials.append(material("guide_room"))


def poses() -> dict:
  """The standard poses: each wheel's rise and the rack's slide."""
  travel, lock = geo.TRAVEL, geo.RACK_LOCK
  rolled = {}
  for tag, links, centre in (
      ("F", geo.front_links(geo.FRONT), geo.WHEEL_FRONT),
      ("R", geo.rear_links(geo.REAR), geo.WHEEL_REAR)):
    got = kin.in_roll(links, centre, centre[2], 3.0)
    rolled[tag + "L"] = got["left_rise"]
    rolled[tag + "R"] = got["right_rise"]
  every = assembly.CORNERS
  return {
    "rest": ({}, 0.0),
    "bump": ({n: travel for n in every}, 0.0),
    "droop": ({n: -travel for n in every}, 0.0),
    "roll3": (rolled, 0.0),
    "twist": ({"FL": travel, "FR": -travel, "RL": -travel, "RR": travel},
              0.0),
    "lock_left": ({}, lock),
    "lock_right": ({}, -lock),
    # turning hard left: rolled to the right, steered to the left
    "lock_left_rolled": (
      {n: rolled[n[0] + ("L" if n[1] == "R" else "R")] for n in every},
      lock),
  }


VIEWS = {
  "front_left": ((3.3, 2.6, 2.0), (0.0, 0.0, 0.35), 50),
  "rear_left": ((-3.4, 2.4, 1.9), (-0.1, 0.0, 0.35), 50),
  "side": ((0.0, 6.5, 0.55), (0.0, 0.0, 0.45), 75),
  "top": ((0.001, 0.0, 6.5), (0.0, 0.0, 0.3), 75),
  "front": ((6.0, 0.0, 0.75), (0.0, 0.0, 0.42), 105),
  "front_corner": ((2.35, 1.35, 0.95), (1.22, 0.36, 0.32), 55),
  "front_inside": ((2.25, -0.45, 1.05), (1.27, 0.36, 0.30), 55),
  "rear_corner": ((-2.25, 1.55, 1.05), (-1.05, 0.38, 0.45), 55),
  "rear": ((-6.0, 0.0, 0.85), (0.0, 0.0, 0.45), 105),
}
STILLS = {
  "rest": ("front_left", "rear_left", "side", "top", "front", "rear",
           "front_corner", "front_inside", "rear_corner"),
  "bump": ("front_corner", "rear_corner"),
  "droop": ("front_corner", "rear_corner"),
  "roll3": ("front", "rear"),
  "lock_left": ("top", "front_corner"),
}


def _scene_for_stills() -> None:
  sc = bpy.context.scene
  sc.render.engine = "CYCLES"
  sc.cycles.samples = 20
  sc.cycles.device = "CPU"
  sc.render.threads_mode = "FIXED"
  sc.render.threads = 2
  sc.render.resolution_x, sc.render.resolution_y = 1600, 1000
  world = bpy.data.worlds.new("w")
  sc.world = world
  world.use_nodes = True
  back = world.node_tree.nodes["Background"]
  back.inputs["Color"].default_value = (0.78, 0.80, 0.84, 1.0)
  back.inputs["Strength"].default_value = 0.9
  sun = bpy.data.lights.new("sun", "SUN")
  sun.energy = 2.5
  o = bpy.data.objects.new("sun", sun)
  o.rotation_euler = (math.radians(35), math.radians(20), 0.3)
  sc.collection.objects.link(o)
  cam = bpy.data.cameras.new("cam")
  sc.camera = bpy.data.objects.new("cam", cam)
  sc.collection.objects.link(sc.camera)


def still(outdir: str, tag: str, name: str, hide_guides: bool) -> None:
  """One picture from a named view."""
  sc = bpy.context.scene
  for o in sc.objects:
    o.hide_render = hide_guides and o.name.startswith("ref_")
  where, at, lens = VIEWS[name]
  sc.camera.location = Vector(where)
  sc.camera.rotation_euler = (Vector(at) - Vector(where)).to_track_quat(
    "-Z", "Y").to_euler()
  sc.camera.data.lens = lens
  sc.render.filepath = os.path.join(outdir, f"{tag}_{name}.png")
  bpy.ops.render.render(write_still=True)
  print("STILL", sc.render.filepath)


def export(path: str, with_guides: bool) -> None:
  """Write the model."""
  bpy.ops.object.select_all(action="DESELECT")
  for o in bpy.context.scene.objects:
    if o.type == "MESH" and (with_guides or not o.name.startswith("ref_")):
      o.select_set(True)
  bpy.ops.export_scene.gltf(filepath=path, export_format="GLB",
                            export_yup=False, export_apply=True,
                            use_selection=True)
  print("WROTE", path)


def main() -> None:
  """Build and export every pose and, if asked, picture them."""
  args = sys.argv[sys.argv.index("--") + 1:]
  outdir = os.path.abspath(args[0])
  os.makedirs(outdir, exist_ok=True)
  for name, pose in poses().items():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    build(pose, True)
    export(os.path.join(outdir, f"stage2_{name}.glb"), False)
    if name == "rest":
      export(os.path.join(outdir, "stage2_rest_guides.glb"), True)
    if "--stills" in args and name in STILLS:
      _scene_for_stills()
      for view in STILLS[name]:
        still(outdir, name, view, True)
      if name == "rest":
        for view in ("front_left", "side", "top"):
          still(outdir, "guides", view, False)


if __name__ == "__main__":
  main()
