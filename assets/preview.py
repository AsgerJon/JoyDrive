"""
Render the car from several angles into tmp/views for design iteration.
Usage: blender -b --factory-startup -P assets/preview.py -- [view ...]
(default: all views). Springs, rear radius arms, rear strut tubes and half
shafts are stand-ins. The driver's arms, the front tie rods, the anti roll
bar links and the drive line are not drawn.
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_car  # noqa: E402  (imports bpy first)
import bpy  # noqa: E402
from mathutils import Vector  # noqa: E402

OUTDIR = os.path.join(os.path.dirname(os.path.dirname(
  os.path.abspath(__file__))), "tmp", "views")
# name: (camera location, look-at point, focal length)
VIEWS = {
  "front34": ((4.6, -3.6, 1.5), (0.4, 0.0, 0.05), 42),
  "side": ((0.0, -6.5, 0.35), (0.0, 0.0, 0.05), 50),
  "rear34": ((-4.6, 3.4, 1.5), (-0.3, 0.0, 0.05), 42),
  "top": ((0.0, 0.0, 6.0), (0.0, 0.0, 0.0), 45),
  "front": ((6.5, 0.0, 0.5), (0.0, 0.0, 0.05), 50),
  "cockpit": ((1.9, -1.9, 1.5), (0.0, 0.0, 0.4), 55),
  "wheelside": ((1.2, -1.9, 0.07), (1.2, -0.65, 0.065), 45),
  "wheel34": ((1.9, -1.5, 0.45), (1.2, -0.65, 0.05), 50),
  "tread": ((1.2, -0.65, 1.0), (1.2, -0.65, 0.0), 40),
  "corner_f": ((2.3, -1.9, 0.55), (1.2, -0.45, 0.1), 50),
  "corner_r": ((-2.4, -1.9, 0.55), (-1.3, -0.45, 0.1), 50),
  "front34w": ((4.0, -3.0, 1.2), (0.9, -0.3, 0.05), 40),
  "rear34w": ((-4.2, -3.0, 1.2), (-0.9, -0.3, 0.05), 40),
  "cornerw_f": ((2.0, -1.6, 0.6), (1.2, -0.45, 0.05), 55),
  "cornerw_r": ((-2.1, -1.6, 0.6), (-1.3, -0.45, 0.05), 55),
  "frontw": ((6.0, 0.0, 0.6), (0.0, 0.0, 0.05), 50),
  "under_f": ((2.4, -1.2, -0.28), (1.2, -0.2, -0.1), 55),
  "tower_w": ((2.3, -1.3, 0.55), (1.2, -0.25, 0.15), 50),
  "brake_f": ((2.3, 1.1, 0.25), (1.2, 0.58, 0.07), 50),
  "brake_s": ((1.2, 1.7, 0.12), (1.2, 0.58, 0.075), 50),
  "shaft_r": ((-3.2, -1.6, 0.6), (-1.3, -0.4, 0.1), 50),
  "shaft_top": ((-1.3, -0.1, 2.2), (-1.3, -0.4, 0.1), 50),
  "shaft_side": ((-0.5, 1.5, 0.45), (-1.3, 0.35, 0.05), 55),
  "strutw": ((-2.5, -1.9, 0.75), (-1.3, -0.4, 0.2), 48),
  "strut_back": ((-3.4, 0.2, 0.7), (-1.3, 0.35, 0.2), 48),
  "shaft_back": ((-3.0, 0.5, 0.35), (-1.3, 0.4, 0.1), 50),
  "above_f": ((1.9, -1.2, 1.3), (1.2, -0.4, 0.15), 50),
  "driver": ((1.3, -1.2, 1.05), (-0.2, 0.0, 0.55), 55),
}


def place(wf, wr) -> None:
  for name, src, x, z in (
      ("FL", wf, 1.20, 0.075), ("FR", wf, 1.20, 0.075),
      ("RL", wr, -1.30, 0.105), ("RR", wr, -1.30, 0.105)):
    d = src.copy()
    d.data = src.data
    bpy.context.collection.objects.link(d)
    sy = 1.0 if name.endswith("L") else -1.0
    d.location = (x, sy * 0.65, z)
    d.rotation_euler = (-math.pi / 2, 0, 0)
    for part in ("rotor_", "spinner_"):
      one = make_car.CORNER_MESHES[part + ("L" if sy > 0 else "R")]
      r = one.copy()
      r.data = one.data
      bpy.context.collection.objects.link(r)
      r.location = d.location
      r.rotation_euler = d.rotation_euler
  wf.hide_render = wr.hide_render = True
  place_corners()
  for nm in ("rotor_L", "rotor_R", "spinner_L", "spinner_R"):
    make_car.CORNER_MESHES[nm].hide_render = True


WHEELS: list = []


def place_corners() -> None:
  zv = Vector((0, 0, make_car.Z0))
  for k, (nm, sy) in enumerate(make_car.CORNERS):
    P = make_car.corner_points(k)
    lo = make_car.CORNER_MESHES.get("arm_lo_" + nm)
    hi = make_car.CORNER_MESHES.get("arm_hi_" + nm)
    up = make_car.CORNER_MESHES["upright_" + nm]
    if k < 2:
      lo.location = (P["lp1"] + P["lp2"] + 2 * P["lb"]) * 0.25 - zv
      hi.location = (P["up1"] + P["up2"] + 2 * P["ub"]) * 0.25 - zv
    up.location = P["hub"] - zv
    up.rotation_euler = (-math.pi / 2, 0, 0)
    # stand-ins for the links Godot draws between bodies
    if k < 2:
      lp1, lp2, lb = P["lp1"], P["lp2"], P["lb"]
      c1, c2 = lp1 + (lb - lp1) * 0.72, lp2 + (lb - lp2) * 0.72
      sa = (c1 + c2) * 0.5
    else:
      sa = P["sa"]
      rodm = make_car.mat("rod_g", (0.55, 0.57, 0.6), 0.9, 0.3)
      for a_, b_ in (("r_i", "r_o"),):
        make_car.create_tube_between(P[a_] - zv, P[b_] - zv, 0.012, rodm)
      dn = (P["ub"] - P["t_top"]).normalized()
      make_car.create_tube_between(P["t_top"] - zv, P["ub"] - dn * 0.03 - zv,
                                   0.016, rodm)
    org_ = make_car.mat("spring_o", (0.95, 0.55, 0.1), 0.6, 0.3)
    make_car.create_tube_between(sa - zv, P["sb"] - zv, 0.03, org_)
    if k >= 2:
      steel_ = make_car.mat("shaft_s", (0.72, 0.73, 0.76), 0.9, 0.3)
      pa = Vector((-1.30, sy * 0.12, 0.24))
      pb = Vector((-1.30, sy * 0.535, 0.405))
      make_car.create_tube_between(pa - zv, pb - zv, 0.018, steel_)
      make_car.create_tube_between(pa - zv, pa + (pb - pa) * 0.42 - zv,
                                   0.034, make_car.mat("pot_b", (0.16, 0.16, 0.18), 0.5, 0.4))


def stage(sc) -> None:
  floor = make_car.prim("cube", (0, 0, -0.31), (400, 400, 0.01))
  floor.data.materials.append(make_car.mat("floor", (0.30, 0.33, 0.3), 0, 0.9))
  sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
  sun.data.energy = 3.5
  sun.rotation_euler = (math.radians(50), math.radians(10), math.radians(35))
  sc.collection.objects.link(sun)
  sc.world = bpy.data.worlds.new("w")
  sc.world.use_nodes = True
  sc.world.node_tree.nodes["Background"].inputs[0].default_value = (
    0.6, 0.68, 0.8, 1.0)
  sc.world.node_tree.nodes["Background"].inputs[1].default_value = 1.0


def main() -> None:
  names = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
  names = names or list(VIEWS)
  body, wf, wr = make_car.build_all()
  place(wf, wr)
  sc = bpy.context.scene
  stage(sc)
  sc.render.engine = "CYCLES"
  sc.cycles.device = "CPU"
  sc.cycles.samples = 28
  sc.cycles.use_denoising = True
  sc.render.resolution_x = 800
  sc.render.resolution_y = 450
  cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
  sc.collection.objects.link(cam)
  sc.camera = cam
  os.makedirs(OUTDIR, exist_ok=True)
  for n in names:
    loc, tgt, lens = VIEWS[n]
    cam.location = loc
    up = "Y" if n != "top" else "Y"
    cam.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat(
      "-Z", up).to_euler()
    cam.data.lens = lens
    hide = n.endswith("w") or n.startswith(("above", "cornerw", "under", "tower", "brake", "shaft"))
    for o in bpy.data.objects:
      if o.data is wf.data or o.data is wr.data:
        o.hide_render = hide or o in (wf, wr)
      elif o.name.startswith("spinner_"):
        # the two originals have no place on the car, only their copies
        o.hide_render = hide or o.name in ("spinner_L", "spinner_R")
    sc.render.filepath = f"{OUTDIR}/{n}.png"
    bpy.ops.render.render(write_still=True)
    print("rendered", n)


if __name__ == "__main__":
  main()
