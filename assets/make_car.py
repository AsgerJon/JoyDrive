"""
Build the early Grand Prix style car meshes and export a glb
Frame: X forward, Y left, Z up, chassis origin as in the simulator.
Wheel meshes have their spin axis along local Z.
"""
from __future__ import annotations

import math
import sys
from typing import Callable, Optional, Sequence

import bpy  # must come before bmesh and mathutils
import bmesh
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree

OUT = sys.argv[-1] if sys.argv[-1].endswith(".glb") else "/tmp/car.glb"

# x, half width, z bottom, z top, squareness exponent
STATIONS: Sequence[tuple[float, float, float, float, float]] = (
  (2.05, 0.10, -0.04, 0.04, 2.0),
  (2.00, 0.17, -0.075, 0.095, 2.1),
  (1.90, 0.22, -0.095, 0.145, 2.3),
  (1.70, 0.26, -0.10, 0.185, 2.4),
  (1.40, 0.29, -0.10, 0.215, 2.5),
  (1.00, 0.32, -0.10, 0.245, 2.6),
  (0.60, 0.34, -0.10, 0.275, 3.0),
  (0.25, 0.35, -0.10, 0.290, 3.2),
  (-0.15, 0.35, -0.10, 0.295, 3.2),
  (-0.55, 0.34, -0.10, 0.305, 3.0),
  (-0.95, 0.31, -0.09, 0.305, 2.6),
  (-1.35, 0.25, -0.06, 0.265, 2.4),
  (-1.70, 0.17, -0.02, 0.195, 2.2),
  (-1.95, 0.09, 0.02, 0.125, 2.0),
  (-2.05, 0.04, 0.04, 0.085, 2.0),
)
RING = 40


_MATS: dict = {}


def mat(name: str, rgb: tuple[float, float, float], metal: float = 0.0,
        rough: float = 0.5) -> bpy.types.Material:
  """One shared material for each distinct name and look"""
  key = (name, tuple(rgb), metal, rough)
  if key in _MATS:
    return _MATS[key]
  m = bpy.data.materials.new(name)
  _MATS[key] = m
  m.use_nodes = True
  b = m.node_tree.nodes["Principled BSDF"]
  b.inputs["Base Color"].default_value = (*rgb, 1.0)
  b.inputs["Metallic"].default_value = metal
  b.inputs["Roughness"].default_value = rough
  return m


def finish(obj: bpy.types.Object, m: bpy.types.Material,
           smooth: bool = True) -> bpy.types.Object:
  obj.data.materials.append(m)
  if smooth:
    for p in obj.data.polygons:
      p.use_smooth = True
  return obj


def loft(name: str, shrink: float = 0.0) -> bpy.types.Object:
  me = bpy.data.meshes.new(name)
  bm = bmesh.new()
  rings = []
  for x, hw, zb, zt, n in STATIONS:
    hw, zb, zt = hw - shrink, zb + shrink, zt - shrink
    zc, hh = 0.5 * (zb + zt), 0.5 * (zt - zb)
    ring = []
    for i in range(RING):
      a = 2.0 * math.pi * i / RING
      c, s = math.cos(a), math.sin(a)
      y = hw * math.copysign(abs(c) ** (2.0 / n), c)
      z = zc + hh * math.copysign(abs(s) ** (2.0 / n), s)
      ring.append(bm.verts.new((x, y, z)))
    rings.append(ring)
  for r0, r1 in zip(rings[:-1], rings[1:]):
    for i in range(RING):
      j = (i + 1) % RING
      bm.faces.new((r0[i], r0[j], r1[j], r1[i]))
  bm.faces.new(rings[0][::-1])
  bm.faces.new(rings[-1])
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


def prim(kind: str, loc, scale=(1, 1, 1), rot=(0, 0, 0), **kw):
  if kind == "sphere":
    bpy.ops.mesh.primitive_uv_sphere_add(
      location=loc, rotation=rot, segments=24, ring_count=12, **kw)
  elif kind == "cyl":
    bpy.ops.mesh.primitive_cylinder_add(
      location=loc, rotation=rot, vertices=32, **kw)
  elif kind == "torus":
    bpy.ops.mesh.primitive_torus_add(
      location=loc, rotation=rot, major_segments=48, minor_segments=16,
      **kw)
  elif kind == "cone":
    bpy.ops.mesh.primitive_cone_add(
      location=loc, rotation=rot, vertices=32, **kw)
  elif kind == "cube":
    bpy.ops.mesh.primitive_cube_add(location=loc, rotation=rot, **kw)
  o = bpy.context.active_object
  o.scale = scale
  return o


def join(objs: list[bpy.types.Object], name: str) -> bpy.types.Object:
  bpy.ops.object.select_all(action="DESELECT")
  for o in objs:
    o.select_set(True)
  bpy.context.view_layer.objects.active = objs[0]
  bpy.ops.object.join()
  o = bpy.context.active_object
  o.name = name
  o.data.name = name
  bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
  return o


def station_at(x: float) -> tuple[float, float, float, float]:
  """Interpolated (half width, z bottom, z top, exponent) at x"""
  st = sorted(STATIONS, key=lambda t: t[0])
  for a, b in zip(st[:-1], st[1:]):
    if a[0] <= x <= b[0]:
      t = (x - a[0]) / (b[0] - a[0])
      return tuple(a[i] + (b[i] - a[i]) * t for i in range(1, 5))
  return st[0][1:] if x < st[0][0] else st[-1][1:]


def skin_y(x: float, z: float) -> float:
  """Half width of the shell skin at height z"""
  hw, zb, zt, n = station_at(x)
  zc, hh = 0.5 * (zb + zt), 0.5 * (zt - zb)
  u = min(abs((z - zc) / hh), 0.999)
  return hw * (1.0 - u ** n) ** (1.0 / n)


def skin_z(x: float, y: float) -> float:
  """Height of the upper skin at lateral offset y"""
  hw, zb, zt, n = station_at(x)
  zc, hh = 0.5 * (zb + zt), 0.5 * (zt - zb)
  r = min(abs(y) / hw, 0.999)
  return zc + hh * (1.0 - r ** n) ** (1.0 / n)


def ribbon(name: str, x0: float, x1: float, y0: float, y1: float,
           m: bpy.types.Material, steps: int = 40,
           height: Optional[Callable[[float, float], float]] = None,
           across: int = 2, breaks: Sequence[float] = ()
           ) -> bpy.types.Object:
  """Paint stripe following a surface, by default the upper skin"""
  height = height or skin_z
  me = bpy.data.meshes.new(name)
  bm = bmesh.new()
  cols = []
  # extra columns at the creases of the surface underneath
  xs = {x0 + (x1 - x0) * i / steps for i in range(steps + 1)}
  xs.update(x for x in breaks if min(x0, x1) < x < max(x0, x1))
  for x in sorted(xs, reverse=x1 < x0):
    ys = [y0 + (y1 - y0) * j / across for j in range(across + 1)]
    cols.append([bm.verts.new((x, y, height(x, y) + 0.0012)) for y in ys])
  for c0, c1 in zip(cols[:-1], cols[1:]):
    for k in range(across):
      bm.faces.new((c0[k], c0[k + 1], c1[k + 1], c1[k]))
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return finish(o, m)


def skin_line(x0: float, x1: float, z: float, r: float,
              m: bpy.types.Material) -> list[bpy.types.Object]:
  """Thin groove line along both sides of the skin at height z"""
  out = []
  n = 16
  for sy in (1, -1):
    pts = [(x0 + (x1 - x0) * i / n,) for i in range(n + 1)]
    for a, b in zip(pts[:-1], pts[1:]):
      p0 = (a[0], sy * (skin_y(a[0], z) + 0.001), z)
      p1 = (b[0], sy * (skin_y(b[0], z) + 0.001), z)
      out.append(strut(p0, p1, r, m))
  return out


def skin_top(x: float) -> float:
  return station_at(x)[2]


def strut(p0, p1, r: float, m: bpy.types.Material) -> bpy.types.Object:
  """Cylinder between two points"""
  a, b = Vector(p0), Vector(p1)
  d = b - a
  o = prim("cyl", tuple(0.5 * (a + b)), (r, r, 0.5 * d.length))
  o.rotation_mode = "QUATERNION"
  o.rotation_quaternion = d.to_track_quat("Z", "Y")
  return finish(o, m)


def cut(obj: bpy.types.Object, cutter: bpy.types.Object) -> None:
  """Subtract the cutter from the object and delete the cutter"""
  md = obj.modifiers.new("cut", "BOOLEAN")
  md.operation = "DIFFERENCE"
  md.object = cutter
  md.solver = "EXACT"
  bpy.context.view_layer.objects.active = obj
  bpy.ops.object.modifier_apply(modifier="cut")
  bpy.data.objects.remove(cutter, do_unlink=True)


def numeral(txt: str, loc, rot, size: float) -> bpy.types.Object:
  """Flat painted number as a mesh"""
  bpy.ops.object.text_add(location=loc, rotation=rot)
  o = bpy.context.active_object
  o.data.body = txt
  o.data.size = size
  o.data.align_x = "CENTER"
  o.data.align_y = "CENTER"
  o.data.extrude = 0.002
  bpy.ops.object.convert(target="MESH")
  return bpy.context.active_object


def assemble(local: list[bpy.types.Object], name: str, loc, rot
             ) -> bpy.types.Object:
  """Join parts built about the origin, then move them into place"""
  j = join(local, name)
  j.location = loc
  j.rotation_euler = rot
  bpy.ops.object.select_all(action="DESELECT")
  j.select_set(True)
  bpy.context.view_layer.objects.active = j
  bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
  return j


STEER_POS = (0.30, 0.0, 0.41)
# the wheel stands nearly upright, as in the cars of the time, which lets
# the driver steer with the elbows in
STEER_TILT = math.radians(-75)
# raised scuttle in front of the cockpit: the column enters its rear face
HUMP_C = (0.50, 0.0, 0.28)
HUMP_S = (0.17, 0.21, 0.13)
# how far the seated driver's pivots are below where he was first drawn:
# he sits low in the car, below the cowl rim
DRIVER_DZ = -0.16
HEAD_PIVOT = (-0.265, 0.0, 0.575 + DRIVER_DZ)
HIP_PIVOT = (-0.33, 0.0, 0.30 + DRIVER_DZ)
# the gear lever: its pivot on the floor of the lever bay, and the height of
# the middle of the knob above it. godot reads LEVER_BASE from the model
LEVER_BASE = (0.35, -0.16, 0.075)
LEVER_LEN = 0.10


# the left leg as it is drawn, in the car's frame: hip, knee, mid shin and
# ankle, and the radius from each joint to the next. The footwell is cut to
# these, so that is where the legs are set
LEG = ((-0.38, 0.060, 0.140), (0.05, 0.075, 0.170), (0.30, 0.075, 0.060),
       (0.50, 0.075, -0.020))
LEG_R = (0.050, 0.045, 0.042)
KNEE_R = 0.052
# how near the middle of a face of a thrice divided icosphere comes to its
# centre, as a part of its radius
ICO_INNER = 0.99
# room round the legs
LEG_CLEARANCE = 0.010


def black_mat() -> bpy.types.Material:
  return mat("grommet", (0.02, 0.02, 0.022), 0.0, 0.9)


def add_steering(parts: list[bpy.types.Object]) -> bpy.types.Object:
  """
  Three spoke wood rim wheel as its own mesh (it turns in the game), with
  the fixed column joining the body. The wheel's local Z is the column axis
  """
  wood = mat("wood", (0.30, 0.16, 0.07), 0.0, 0.35)
  alu = mat("aluminium", (0.75, 0.76, 0.78), 0.9, 0.3)
  r = 0.185
  loc: list[bpy.types.Object] = []
  loc.append(finish(prim("torus", (0, 0, 0), major_radius=r,
                         minor_radius=0.0125), wood))
  loc.append(finish(prim("cyl", (0, 0, -0.03), (0.05, 0.05, 0.012)), alu))
  loc.append(finish(prim("cyl", (0, 0, -0.012), (0.026, 0.026, 0.02)), alu))
  for a in (0.0, math.pi, 1.5 * math.pi):
    loc.append(strut((0, 0, -0.03),
                     (r * math.cos(a), r * math.sin(a), 0.0), 0.0075, alu))
  wheel = join(loc, "steer_rim")
  wheel.location = STEER_POS
  wheel.rotation_euler = (0.0, STEER_TILT, 0.0)
  rot = Euler((0.0, STEER_TILT, 0.0)).to_matrix()
  org = Vector(STEER_POS)
  # the column runs straight down to the pinion of the rack, which sits
  # behind the front axle line (x 1.06) under the bonnet, as on the real
  # front engined Lotus cars
  d = rot @ Vector((0, 0, -1.0))
  t_end = (1.06 - org.x) / d.x
  parts.append(strut(org + d * 0.03, org + d * t_end, 0.014, alu))
  # it enters the scuttle through a rubber grommet in its rear face
  def _hump(p: Vector) -> float:
    return sum(((p[i] - HUMP_C[i]) / HUMP_S[i]) ** 2 for i in range(3))

  t = 0.10
  while t < t_end and _hump(org + d * t) > 0.97:
    t += 0.004
  gp = org + d * t
  parts.append(strut(gp - d * 0.028, gp + d * 0.028, 0.034, black_mat()))
  parts.append(strut(gp - d * 0.030, gp - d * 0.020, 0.040, alu))
  return wheel


def add_driver() -> None:
  """
  Seated driver in white overalls, open face helmet and goggles, built as
  three meshes: the torso, which the game leans about the hip, the head,
  which it turns about the neck, and the legs, which stay where they are
  """
  head: list[bpy.types.Object] = []
  parts: list[bpy.types.Object] = []
  legs: list[bpy.types.Object] = []
  white = mat("overalls", (0.9, 0.9, 0.88), 0.0, 0.7)
  skin = mat("skin", (0.78, 0.55, 0.42), 0.0, 0.6)
  helmet = mat("helmet", (0.88, 0.85, 0.75), 0.0, 0.35)
  band = mat("helmet_band", (0.1, 0.2, 0.6), 0.0, 0.4)
  glove = mat("glove", (0.2, 0.11, 0.05), 0.0, 0.6)
  black = mat("goggle_black", (0.02, 0.02, 0.02), 0.0, 0.7)
  lens = mat("lens", (0.75, 0.8, 0.5), 0.2, 0.1)
  alu = mat("aluminium", (0.75, 0.76, 0.78), 0.9, 0.3)
  lean = math.radians(-20)
  # chest and a narrower belly, leaning back in the seat
  parts.append(finish(prim("sphere", (-0.335, 0.0, 0.43),
                           (0.15, 0.175, 0.15), rot=(0, lean, 0)), white))
  parts.append(finish(prim("sphere", (-0.30, 0.0, 0.31), (0.14, 0.16, 0.12),
                           rot=(0, lean, 0)), white))
  # collar of the overalls
  parts.append(finish(prim("torus", (-0.272, 0.0, 0.548), major_radius=0.056,
                           minor_radius=0.016, rot=(0, lean, 0)), white))
  # shoulder harness
  for sy in (1, -1):
    parts.append(strut((-0.325, sy * 0.11, 0.57), (-0.225, sy * 0.02, 0.38),
                       0.014, black))
  parts.append(finish(prim("cube", (-0.215, 0.0, 0.375),
                           (0.012, 0.03, 0.02)), alu))
  for sy in (1, -1):
    parts.append(finish(prim("sphere", (-0.30, sy * 0.185, 0.50),
                             (0.07, 0.07, 0.07)), white))
    # thighs under the cowl; shins drop so that they stay well below the
    # scuttle roof. The legs are not part of the torso: the hips, which
    # the torso leans about, stay in the seat
    hip, knee, shin, ankle = ((x, sy * y, z) for x, y, z in LEG)
    legs.append(strut(hip, knee, LEG_R[0], white))
    legs.append(finish(prim("sphere", knee, (KNEE_R,) * 3), white))
    legs.append(strut(knee, shin, LEG_R[1], white))
    legs.append(strut(shin, ankle, LEG_R[2], white))
    # shoulder pad of the overalls and a seam down the sleeve
    parts.append(finish(prim("sphere", (-0.30, sy * 0.19, 0.525),
                             (0.062, 0.05, 0.035), rot=(sy * 0.4, 0, 0)),
                        white))
  head.append(finish(prim("cyl", (-0.265, 0.0, 0.575), (0.04, 0.04, 0.03),
                           rot=(0, lean, 0)), skin))
  head.append(finish(prim("sphere", (-0.235, 0.0, 0.63), (0.09, 0.075, 0.10)),
                      skin))
  head.append(finish(prim("sphere", (-0.152, 0.0, 0.62), (0.02, 0.02, 0.025)),
                      skin))
  # helmet shell, cut off at the brow
  hel = finish(prim("sphere", (-0.245, 0.0, 0.655), (0.105, 0.092, 0.085)),
               helmet)
  cut(hel, prim("cube", (-0.245, 0.0, 0.635 - 0.2), (0.3, 0.3, 0.2)))
  head.append(hel)
  o = prim("torus", (-0.245, 0.0, 0.655), rot=(math.pi / 2, 0, 0),
           major_radius=0.1, minor_radius=0.005)
  o.scale = (1.05, 0.85, 1.0)
  finish(o, band)
  cut(o, prim("cube", (-0.245, 0.0, 0.635 - 0.2), (0.3, 0.3, 0.2)))
  head.append(o)
  # goggles: strap and two lenses
  o = prim("torus", (-0.235, 0.0, 0.645), major_radius=0.088,
           minor_radius=0.005)
  o.scale = (1.0, 0.86, 1.0)
  head.append(finish(o, black))
  for sy in (1, -1):
    head.append(finish(prim("cyl", (-0.153, sy * 0.034, 0.645),
                             (0.025, 0.025, 0.007), rot=(0, math.pi / 2, 0)),
                        black))
    head.append(finish(prim("cyl", (-0.148, sy * 0.034, 0.645),
                             (0.019, 0.019, 0.005), rot=(0, math.pi / 2, 0)),
                        lens))
  # ears, chin and a hint of a mouth
  for sy in (1, -1):
    head.append(finish(prim("sphere", (-0.243, sy * 0.080, 0.626),
                            (0.014, 0.008, 0.022)), skin))
  head.append(finish(prim("sphere", (-0.168, 0.0, 0.570),
                          (0.034, 0.044, 0.030)), skin))
  head.append(strut((-0.136, -0.018, 0.592), (-0.136, 0.018, 0.592), 0.0035,
                    mat("lips", (0.45, 0.2, 0.18), 0.0, 0.5)))
  # rubber bead along the helmet edge, chin strap, goggle frames
  o = prim("torus", (-0.245, 0.0, 0.642), major_radius=0.1,
           minor_radius=0.006)
  o.scale = (1.03, 0.9, 1.0)
  head.append(finish(o, black))
  for sy in (1, -1):
    head.append(strut((-0.245, sy * 0.086, 0.642), (-0.185, sy * 0.030, 0.560),
                      0.0045, black))
    head.append(strut((-0.185, sy * 0.030, 0.560), (-0.160, 0.0, 0.548),
                      0.0045, black))
    o = prim("torus", (-0.151, sy * 0.034, 0.645), major_radius=0.027,
             minor_radius=0.005, rot=(0, math.pi / 2, 0))
    head.append(finish(o, black))
  hd = join(head, "driver_head")
  dz = Vector((0.0, 0.0, DRIVER_DZ))
  piv = Vector(HEAD_PIVOT)
  hd.data.transform(Matrix.Translation(-(piv - dz)))
  hd.location = piv
  join(legs, "driver_legs")
  tr = join(parts, "driver_torso")
  hip = Vector(HIP_PIVOT)
  tr.data.transform(Matrix.Translation(-(hip - dz)))
  tr.location = hip


def build_lever() -> bpy.types.Object:
  """Gear lever with a bakelite knob, about its base pivot, rising along Z"""
  steel = wb_mat("steel")
  knob = mat("knob", (0.03, 0.03, 0.035), 0.1, 0.35)
  parts = [strut((0, 0, 0.0), (0, 0, LEVER_LEN - 0.025), 0.0065, steel),
           finish(prim("sphere", (0, 0, LEVER_LEN), (0.022, 0.022, 0.026)),
                  knob),
           finish(prim("sphere", (0, 0, 0.0), (0.016, 0.016, 0.016)), steel)]
  g = join(parts, "gear_lever")
  g.location = LEVER_BASE
  return g


def build_glove(side: float) -> bpy.types.Object:
  """
  Leather gauntlet glove closed around the rim. Local X runs along the rim
  (the fist axis), local Z points to the wrist; the game poses it
  """
  glove = mat("glove", (0.20, 0.11, 0.05), 0.0, 0.6)
  cuff = mat("glove_cuff", (0.12, 0.07, 0.04), 0.0, 0.7)
  parts: list[bpy.types.Object] = []
  parts.append(finish(prim("sphere", (0, 0, 0.004), (0.045, 0.029, 0.028)),
                      glove))
  for i in range(4):
    x = -0.027 + 0.018 * i
    parts.append(finish(prim("sphere", (x, 0.0, -0.022),
                             (0.0095, 0.016, 0.0125)), glove))
    parts.append(finish(prim("sphere", (x, 0.0, -0.030),
                             (0.0085, 0.012, 0.009)), glove))
  # the thumb, on the side of the fist that is uppermost on the wheel at
  # 9 and at 3 o'clock and on the lever: the game's grip axis runs down the
  # rim on the left, up it on the right
  up = -side
  parts.append(strut((up * 0.036, -0.004, 0.010),
                     (up * 0.052, -0.010, 0.032), 0.0105, glove))
  parts.append(finish(prim("sphere", (up * 0.054, -0.011, 0.035),
                           (0.0115, 0.0105, 0.0105)), glove))
  parts.append(strut((0, 0, 0.016), (0, 0, 0.095), 0.034, cuff))
  # stitched leather rim where the cuff opens over the sleeve
  parts.append(strut((0, 0, 0.088), (0, 0, 0.100), 0.039, cuff))
  parts.append(strut((0, 0, 0.099), (0, 0, 0.103), 0.036, glove))
  g = join(parts, "driver_glove_" + ("L" if side > 0 else "R"))
  return g


def shaft_apertures(shell: bpy.types.Object) -> list[bpy.types.Object]:
  """Cut the half-shaft openings in the shell and fit a flanged grommet"""
  alu, black = wb_mat("alu"), mat("grommet", (0.02, 0.02, 0.022), 0.0, 0.9)
  out: list[bpy.types.Object] = []
  for sy in (1.0, -1.0):
    pa = Vector((-1.30, sy * 0.12, 0.24 - Z0))
    pb = Vector((-1.30, sy * 0.535, 0.405 - Z0))
    d = (pb - pa).normalized()
    s = 0.0
    while s < (pb - pa).length and _inside(*(pa + d * s)):
      s += 0.002
    c = pa + d * s
    cut(shell, create_tube_between(c - d * 0.07, c + d * 0.07, 0.050, alu))
    for r_in, r_out, w_, col in ((0.034, 0.066, 0.010, alu),
                                 (0.030, 0.052, 0.020, black)):
      ring = finish(revolve("ap_ring", [(r_in, -w_), (r_out, -w_),
                                        (r_out, w_), (r_in, w_)], 40), col)
      ring.rotation_mode = "QUATERNION"
      ring.rotation_quaternion = d.to_track_quat("Z", "Y")
      ring.location = c + d * 0.006
      out.append(ring)
  return out


# the ellipsoids cut from the shell to open the cockpit: centre, semi axes
PIT_CUT = ((-0.02, 0.0, 0.31), (0.44, 0.20, 0.20))
# deepened 50 mm with the driver, its top where it was; and 15 mm longer,
# since the lower back, leaning, meets the deck further back
SEAT_CUT = ((-0.30, 0.0, 0.215), (0.235, 0.22, 0.245))
# thickness of the leather lining left over the wall of the seat pocket
LINING = 0.006
COAMING_R = 0.0125
# centre of the tube: this far from the cut edge over the skin, and this far
# out of it. The edge then lies well within the tube all the way round
COAMING_OUT = 0.004
COAMING_UP = -0.002
# spacing of the points the tube is drawn through
COAMING_STEP = 0.007


# least gap the openings and the rooms under the deck leave round the arms,
# gloves, moving shoulders and the lever, in every pose the game gives them
ARM_CLEARANCE = 0.015
# The cut-away in each side of the cockpit, for the driver's arms where they
# cross the skin: a notch cut straight down, seen from above running from
# NOTCH_IN out to a smooth edge, given for the left side as (x, y) and
# mirrored for the right. The edge keeps NOTCH_INSET inside the outer half
# width of the shell all the way, so that the line of the car's side is
# whole. It follows what godot/test_arms.gd's poses need near the skin
NOTCH = ((-0.470, 0.100), (-0.435, 0.205), (-0.395, 0.256),
         (-0.340, 0.2760), (-0.290, 0.2852), (-0.180, 0.2845),
         (-0.100, 0.2860), (-0.040, 0.2893), (0.020, 0.2862),
         (0.060, 0.2845), (0.095, 0.2764), (0.170, 0.2535), (0.250, 0.2270),
         (0.310, 0.2040), (0.338, 0.1620), (0.362, 0.0900))
NOTCH_INSET = 0.060
# the notch's inner side, within the pit, and its floor, under every part of
# the skin it opens
NOTCH_IN = 0.080
NOTCH_FLOOR = 0.200
# Under the deck, the room for each elbow and forearm, the left one and
# the right: convex solids like LEVER_BAY below, cut only inside the shell
# drawn BAY_WALL smaller
ELBOW_ROOM = (
  -0.0915, +0.0403, +0.1813, +0.0459, +0.3212, +0.4090, +0.1905, +0.4146,
  +0.4869, -0.1970, -0.1141, +0.0720, -0.0727, +0.2679, +0.1296, +0.2870,
  +0.3761, -0.0311, +0.1141, +0.2177, +0.0431, +0.2760, +0.3482, +0.1112,
  +0.3169, +0.4099, +0.3190, +0.4265, +0.1163, +0.4080, +0.3716, +0.2608,
  +0.4197, +0.0163, +0.3548, +0.4428, +0.0402, +0.2979, +0.1345, +0.2160,
  +0.3394, -0.1776, +0.1977, +0.1775, -0.0201, +0.1603, -0.1150, +0.0063,
  +0.0445, -0.1324,
)
RIGHT_ROOM = (
  +0.3030, +0.4229, +0.4930, +0.1932, +0.3397, +0.4201, +0.0347, +0.0846,
  +0.1938, +0.1878, +0.2969, +0.3762, +0.0170, +0.2626, -0.1290, -0.1164,
  +0.0452, +0.1665, +0.2964, +0.3878, +0.0595, +0.1710, +0.3027, -0.0449,
  +0.0380, +0.1336, +0.2980, +0.2601, +0.3696, +0.1396, +0.4552, +0.3693,
  -0.0079, +0.4544, +0.1662, +0.2685, +0.3268, -0.0530, +0.4118, +0.1987,
  +0.0072, +0.2984, -0.0041, +0.2424, +0.1767, -0.1331, +0.2612, +0.0216,
  +0.0545, +0.0708,
)
# Under the deck, on the right ahead of that, the room for the hand on the lever and the
# lever itself, with the same clearance: the convex solid bounded by one
# plane per direction of cut_directions(), at the distance listed, with a
# flat floor under the lever. It is cut only where it lies inside the shell
# drawn BAY_WALL smaller, so it can never break the outer skin
BAY_WALL = 0.008
LEVER_BAY = (
  -0.0055, +0.0895, +0.2182, -0.1532, -0.1290, +0.0896, -0.2134, -0.1840,
  -0.0429, +0.0936, +0.2565, +0.3609, -0.0750, +0.2705, -0.1327, -0.0993,
  +0.0842, +0.2897, +0.4439, +0.4837, +0.2280, +0.4454, +0.4581, +0.1050,
  +0.2231, +0.2971, +0.3602, +0.0991, +0.3651, +0.2629, +0.0943, +0.5032,
  -0.0556, +0.2478, +0.4107, -0.1298, +0.3844, +0.0293, +0.0063, +0.4446,
  -0.2052, +0.1754, +0.1751, -0.1615, +0.3025, -0.1474, -0.0095, +0.1686,
  -0.1721, +0.0088,
)


def cut_directions() -> list:
  """The 26 directions of a cube, then 24 spread between them"""
  out = [Vector((x, y, z)) for x in (-1, 0, 1) for y in (-1, 0, 1)
         for z in (-1, 0, 1) if x or y or z]
  golden = math.pi * (3.0 - math.sqrt(5.0))
  for i in range(24):
    z = 1.0 - 2.0 * (i + 0.5) / 24
    q = math.sqrt(1.0 - z * z)
    out.append(Vector((q * math.cos(i * golden), q * math.sin(i * golden),
                       z)))
  return [d.normalized() for d in out]


def slab_solid(far: Sequence[float], name: str) -> bpy.types.Object:
  """The solid inside every plane of cut_directions() at distance far"""
  planes = list(zip(cut_directions(), far))
  corners = []
  count = len(planes)
  for i in range(count):
    for j in range(i + 1, count):
      for k in range(j + 1, count):
        m = Matrix((planes[i][0], planes[j][0], planes[k][0]))
        if abs(m.determinant()) < 1.0e-6:
          continue
        p = m.inverted() @ Vector((planes[i][1], planes[j][1],
                                   planes[k][1]))
        if all(d.dot(p) <= h + 1.0e-6 for d, h in planes) \
            and all((p - q).length > 1.0e-5 for q in corners):
          corners.append(p)
  bm = bmesh.new()
  for p in corners:
    bm.verts.new(p)
  made = bmesh.ops.convex_hull(bm, input=bm.verts)
  loose = [e for e in made["geom_interior"] + made["geom_unused"]
           if isinstance(e, bmesh.types.BMVert)]
  bmesh.ops.delete(bm, geom=list(set(loose)), context="VERTS")
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  me = bpy.data.meshes.new(name)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


def drop_crumbs(obj: bpy.types.Object, most: float = 0.01) -> None:
  """
  Delete the loose slivers that cuts leave floating: pieces apart from the
  main one and no more than most across. A larger loose piece is a fault
  """
  bm = bmesh.new()
  bm.from_mesh(obj.data)
  bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=2.0e-5)
  seen: set = set()
  pieces = []
  for first in bm.faces:
    if first in seen:
      continue
    seen.add(first)
    piece, todo = [], [first]
    while todo:
      face = todo.pop()
      piece.append(face)
      for edge in face.edges:
        for other in edge.link_faces:
          if other not in seen:
            seen.add(other)
            todo.append(other)
    pieces.append(piece)
  pieces.sort(key=len, reverse=True)
  crumbs = []
  for piece in pieces[1:]:
    pts = [v.co for f in piece for v in f.verts]
    across = max((a - b).length for a in pts for b in pts)
    if across > most:
      raise ValueError(f"{obj.name} has a loose piece {1000 * across:.0f} "
                       "mm across")
    crumbs += piece
  if crumbs:
    bmesh.ops.delete(bm, geom=crumbs, context="FACES")
  bm.to_mesh(obj.data)
  bm.free()


def keep_only(obj: bpy.types.Object, keeper: bpy.types.Object) -> None:
  """Keep what of obj lies inside keeper, and delete the keeper"""
  md = obj.modifiers.new("keep", "BOOLEAN")
  md.operation = "INTERSECT"
  md.object = keeper
  md.solver = "EXACT"
  bpy.context.view_layer.objects.active = obj
  bpy.ops.object.modifier_apply(modifier="keep")
  bpy.data.objects.remove(keeper, do_unlink=True)


def notch_edge(x: float) -> float:
  """
  How far from the centre line the notch's edge is at x, 0 outside it: a
  smooth curve through NOTCH that does not overshoot its points
  """
  xs = [p[0] for p in NOTCH]
  ys = [p[1] for p in NOTCH]
  if not xs[0] <= x <= xs[-1]:
    return 0.0
  h = [b - a for a, b in zip(xs, xs[1:])]
  d = [(b - a) / w for a, b, w in zip(ys, ys[1:], h)]
  slope = [d[0]] + [0.0] * (len(xs) - 2) + [d[-1]]
  for k in range(1, len(xs) - 1):
    if d[k - 1] * d[k] > 0.0:
      first, second = 2 * h[k] + h[k - 1], h[k] + 2 * h[k - 1]
      slope[k] = (first + second) / (first / d[k - 1] + second / d[k])
  i = 0
  while i < len(h) - 1 and x > xs[i + 1]:
    i += 1
  t = (x - xs[i]) / h[i]
  t2, t3 = t * t, t * t * t
  return ((2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * h[i] * slope[i]
          + (3 * t2 - 2 * t3) * ys[i + 1] + (t3 - t2) * h[i] * slope[i + 1])


def in_notch(p: Vector, sy: float) -> bool:
  """Is p within the notch of side sy, +1 left"""
  return (p.z >= NOTCH_FLOOR
          and NOTCH_IN <= sy * p.y <= notch_edge(p.x))


def notch_cutter(sy: float, step: float = 0.005) -> bpy.types.Object:
  """The notch of side sy as a solid"""
  first, last = NOTCH[0][0], NOTCH[-1][0]
  count = int(math.ceil((last - first) / step))
  bm = bmesh.new()
  rings = []
  for k in range(count + 1):
    x = first + (last - first) * k / count
    out = notch_edge(min(x, last))
    if out > station_at(x)[0] - NOTCH_INSET:
      raise ValueError(
        f"the notch comes {1000 * (station_at(x)[0] - out):.1f} mm from the "
        f"shell's side at x {x:+.3f}, nearer than {1000 * NOTCH_INSET:.0f}")
    out = max(out, NOTCH_IN + 0.001)
    rings.append([bm.verts.new((x, sy * y, z)) for y, z in (
      (NOTCH_IN, NOTCH_FLOOR), (out, NOTCH_FLOOR), (out, 0.5),
      (NOTCH_IN, 0.5))])
  for a, b in zip(rings, rings[1:]):
    for i in range(4):
      bm.faces.new((a[i], a[i - 3], b[i - 3], b[i]))
  bm.faces.new(rings[0][::-1])
  bm.faces.new(rings[-1])
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  me = bpy.data.meshes.new("elbow_notch")
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new("elbow_notch", me)
  bpy.context.collection.objects.link(o)
  return o


def elbow_room_cutter(far: Sequence[float]) -> bpy.types.Object:
  """The room for an elbow, held within the inner shell"""
  room = slab_solid(far, "elbow_room")
  keep_only(room, loft("inner_shell", BAY_WALL))
  return room


def lever_bay_cutter() -> bpy.types.Object:
  """The lever bay, held within the shell drawn BAY_WALL smaller"""
  bay = slab_solid(LEVER_BAY, "lever_bay")
  keep_only(bay, loft("inner_shell", BAY_WALL))
  return bay


def footwell_cutter() -> bpy.types.Object:
  """
  The room for the legs: one solid round both of them, LEG_CLEARANCE out
  from what is drawn, held within the shell drawn BAY_WALL smaller
  """
  radii = (LEG_R[0], KNEE_R, LEG_R[1], LEG_R[2])
  bm = bmesh.new()
  for (x, y, z), r in zip(LEG, radii):
    for sy in (1.0, -1.0):
      # the corners of a faceted ball lie on it and its faces inside it
      made = bmesh.ops.create_icosphere(bm, subdivisions=3, radius=1.0)
      wide = (r + LEG_CLEARANCE) / ICO_INNER
      for v in made["verts"]:
        v.co = Vector((x, sy * y, z)) + v.co * wide
  made = bmesh.ops.convex_hull(bm, input=bm.verts)
  loose = [e for e in made["geom_interior"] + made["geom_unused"]
           if isinstance(e, bmesh.types.BMVert)]
  bmesh.ops.delete(bm, geom=list(set(loose)), context="VERTS")
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  me = bpy.data.meshes.new("footwell")
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new("footwell", me)
  bpy.context.collection.objects.link(o)
  keep_only(o, loft("inner_shell", BAY_WALL))
  return o


def opening_by_design(p: Vector) -> bool:
  """Is p, on the skin, within the pit, the seat pocket or a notch"""
  for c, s in (PIT_CUT, SEAT_CUT):
    if sum(((p[k] - c[k]) / s[k]) ** 2 for k in range(3)) <= 1.0:
      return True
  return in_notch(p, 1.0) or in_notch(p, -1.0)


# a face of the cut shell is skin if it lies this close to the shell as it
# was before cutting, and faces the same way
SKIN_NEAR = 0.0015
SKIN_FACING = 0.95


def uncut_skin() -> BVHTree:
  """The shell as lofted, before any cut"""
  ref = loft("uncut_reference")
  tree = BVHTree.FromPolygons([v.co.copy() for v in ref.data.vertices],
                              [list(f.vertices) for f in ref.data.polygons])
  bpy.data.objects.remove(ref, do_unlink=True)
  return tree


def cockpit_lip(shell: bpy.types.Object, skin: BVHTree) -> list:
  """
  The edge of the cockpit opening, taken from the cut shell itself: where
  skin meets a face that a cut has left. Returned as one closed run of
  points
  """
  bm = bmesh.new()
  bm.from_mesh(shell.data)
  bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1.0e-5)
  bm.normal_update()

  def is_skin(face: object) -> bool:
    near, normal, _, far = skin.find_nearest(face.calc_center_median())
    return far < SKIN_NEAR and face.normal.dot(normal) > SKIN_FACING

  kind = {f: is_skin(f) for f in bm.faces}
  links: dict = {}
  bm.verts.index_update()
  for e in bm.edges:
    if len(e.link_faces) != 2:
      continue
    mid = (e.verts[0].co + e.verts[1].co) * 0.5
    if kind[e.link_faces[0]] == kind[e.link_faces[1]] \
        or not (-0.75 < mid.x < 0.55 and mid.z > 0.04) \
        or skin.find_nearest(mid)[3] > SKIN_NEAR:
      continue
    a, b = e.verts[0].index, e.verts[1].index
    links.setdefault(a, []).append(b)
    links.setdefault(b, []).append(a)
  bm.verts.ensure_lookup_table()
  loops = []
  seen: set = set()
  for first in links:
    if first in seen:
      continue
    run, here, last = [], first, None
    while here not in seen:
      seen.add(here)
      run.append(bm.verts[here].co.copy())
      onward = [k for k in links[here] if k != last and k not in seen]
      if not onward:
        break
      here, last = onward[0], here
    loops.append(run)
  bm.free()

  def length(run: list) -> float:
    return sum((run[i] - run[i - 1]).length for i in range(len(run)))

  loops.sort(key=length, reverse=True)
  stray = sum(length(r) for r in loops[1:])
  if not loops or stray > 0.02 * length(loops[0]):
    raise ValueError(
      f"the cockpit edge is not one run: pieces of "
      f"{[round(length(r), 3) for r in loops[:6]]} m")
  return loops[0]


def evenly(run: list, step: float) -> list:
  """The closed run again as points about step apart"""
  lengths = [(run[(i + 1) % len(run)] - run[i]).length
             for i in range(len(run))]
  total = sum(lengths)
  count = max(int(round(total / step)), 3)
  out, i, passed = [], 0, 0.0
  for k in range(count):
    want = total * k / count
    while passed + lengths[i] < want:
      passed += lengths[i]
      i += 1
    a, b = run[i], run[(i + 1) % len(run)]
    out.append(a.lerp(b, (want - passed) / max(lengths[i], 1.0e-9)))
  return out


def smoothed(run: list, rounds: int) -> list:
  """The closed run with its corners rounded"""
  for _ in range(rounds):
    run = [run[i - 1] * 0.25 + run[i] * 0.5 + run[(i + 1) % len(run)] * 0.25
           for i in range(len(run))]
  return run


def coaming_path(lip: list, skin: BVHTree) -> list:
  """The middle of the padded rim: just outside the cut edge, on the skin"""
  edge = smoothed(evenly(lip, COAMING_STEP), 1)
  across = []
  votes = 0
  for i, p in enumerate(edge):
    normal = skin.find_nearest(p)[1]
    along = edge[(i + 1) % len(edge)] - edge[i - 1]
    side = normal.cross(along).normalized()
    across.append((side, normal))
    probe = skin.find_nearest(p + side * 0.008)[0]
    votes += -1 if opening_by_design(probe) else 1
  turn = 1.0 if votes > 0 else -1.0
  path = []
  for p, (side, _) in zip(edge, across):
    at, normal = skin.find_nearest(p + side * (turn * COAMING_OUT))[:2]
    path.append(at + normal * COAMING_UP)
  # the edge must lie within the tube all the way round
  for q in lip:
    gap = min(_to_segment(q, path[i - 1], path[i]) for i in range(len(path)))
    if gap > COAMING_R:
      raise ValueError(f"the padded rim leaves the cut edge by "
                       f"{1000 * gap:.1f} mm at {tuple(q)}")
  return [tuple(q) for q in path]


def _to_segment(p: Vector, a: Vector, b: Vector) -> float:
  ab = b - a
  s = max(0.0, min(1.0, (p - a).dot(ab) / max(ab.length_squared, 1.0e-12)))
  return (p - (a + ab * s)).length


def sweep(name: str, path: list, r: float,
          sides: int = 10) -> bpy.types.Object:
  """Round tube following a closed path"""
  me = bpy.data.meshes.new(name)
  bm = bmesh.new()
  pts = [Vector(p) for p in path]
  rings = []
  turns = [2.0 * math.pi * k / sides for k in range(sides)]
  for i, p in enumerate(pts):
    d = (pts[(i + 1) % len(pts)] - pts[i - 1]).normalized()
    u = d.cross(Vector((0, 0, 1))).normalized()
    v = d.cross(u)
    rings.append([bm.verts.new(
      p + u * (r * math.cos(a)) + v * (r * math.sin(a))) for a in turns])
  for i, r0 in enumerate(rings):
    r1 = rings[(i + 1) % len(rings)]
    for k in range(sides):
      j = (k + 1) % sides
      bm.faces.new((r0[k], r0[j], r1[j], r1[k]))
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


# tail fairing behind the driver's head: front, end, height at the front
FAIR_X0, FAIR_X1 = -0.60, -1.80
FAIR_H, FAIR_W, FAIR_SINK = 0.085, 0.115, 0.012
# length of the rounded nose, where the cross sections are packed closer
FAIR_NOSE = 0.05


def fairing_xs(nose: int = 12, rest: int = 46) -> list:
  """Positions of the cross sections of the tail fairing, front first"""
  back = FAIR_X0 - FAIR_NOSE
  front = [FAIR_X0 - FAIR_NOSE * (i / nose) ** 2 for i in range(nose)]
  step = (FAIR_X1 - back) / rest
  return front + [back + step * i for i in range(rest + 1)]


def fairing_section(x: float) -> tuple[float, float]:
  """Height above the deck and half width of the tail fairing at x"""
  u = min(max((FAIR_X0 - x) / (FAIR_X0 - FAIR_X1), 0.0), 1.0)
  nose = math.sqrt(min(max((FAIR_X0 - x) / FAIR_NOSE, 0.0), 1.0))
  h = FAIR_H * (1.0 - u) ** 0.8 * nose
  w = max(FAIR_W * math.sqrt(1.0 - u * u) * (0.35 + 0.65 * nose), 0.004)
  return h, w


def section_z(x: float, y: float) -> float:
  """Height of the fairing cross section at x, sunk into the deck"""
  h, w = fairing_section(x)
  arch = math.sqrt(max(1.0 - (y / w) ** 2, 0.0))
  return skin_z(x, y) - FAIR_SINK + (h + FAIR_SINK) * arch


def tail_surface(x: float, y: float) -> float:
  """Height of the deck or of the fairing on it, whichever is outermost"""
  xs = fairing_xs()
  for a, b in zip(xs[:-1], xs[1:]):
    if b <= x <= a:
      # linear between cross sections, as the faces of the mesh are
      t = (a - x) / (a - b)
      z = section_z(a, y) * (1.0 - t) + section_z(b, y) * t
      return max(skin_z(x, y), z)
  return skin_z(x, y)


def tail_fairing(m: int = 32) -> bpy.types.Object:
  """Loft whose flat side stays just under the curved deck"""
  me = bpy.data.meshes.new("tail_fairing")
  bm = bmesh.new()
  rings = []
  for x in fairing_xs():
    w = fairing_section(x)[1]
    ring = []
    for k in range(m + 1):
      a = math.pi * k / m
      y = w * math.cos(a)
      ring.append(bm.verts.new((x, y, section_z(x, y))))
    for k in range(1, m):
      y = -w + 2.0 * w * k / m
      ring.append(bm.verts.new((x, y, skin_z(x, y) - FAIR_SINK)))
    rings.append(ring)
  size = len(rings[0])
  for r0, r1 in zip(rings[:-1], rings[1:]):
    for k in range(size):
      j = (k + 1) % size
      bm.faces.new((r0[k], r0[j], r1[j], r1[k]))
  bm.faces.new(rings[0][::-1])
  bm.faces.new(rings[-1])
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new("tail_fairing", me)
  bpy.context.collection.objects.link(o)
  return o


# the body's pieces as they were before joining, kept for the checks: name to
# a list of (vertices, polygons) in the car's frame
BODY_PIECES: dict = {}


def keep_apart(parts: list) -> None:
  """Copy each piece of the body into BODY_PIECES under its name"""
  BODY_PIECES.clear()
  bpy.context.view_layer.update()
  for o in parts:
    m = o.matrix_world
    BODY_PIECES.setdefault(o.name.split(".")[0], []).append(
      ([m @ v.co for v in o.data.vertices],
       [list(q.vertices) for q in o.data.polygons]))


def build_body() -> bpy.types.Object:
  red = mat("racing_red", (0.55, 0.025, 0.03), 0.15, 0.3)
  alu = mat("aluminium", (0.75, 0.76, 0.78), 0.9, 0.3)
  black = mat("black", (0.03, 0.03, 0.035), 0.0, 0.8)
  white = mat("white", (0.92, 0.92, 0.9), 0.0, 0.5)
  leather = mat("leather", (0.20, 0.10, 0.045), 0.0, 0.6)
  parts: list[bpy.types.Object] = []
  shell = finish(loft("shell"), red)
  # a real radiator opening and a real cockpit pit, cut into the shell
  cut(shell, prim("sphere", (2.05, 0.0, 0.02), (0.20, 0.145, 0.075)))
  # the cockpit: the pit; a notch in each side where the arms cross the
  # skin; under the deck the room for the left elbow, and on the right for
  # the lever, the hand on it and the right elbow; the seat
  # pocket behind the pit, room for the hips and the lower back; and the
  # footwell, room for the legs
  for solid in (prim("sphere", *PIT_CUT), notch_cutter(1.0),
                notch_cutter(-1.0), elbow_room_cutter(ELBOW_ROOM),
                elbow_room_cutter(RIGHT_ROOM), lever_bay_cutter(),
                prim("sphere", *SEAT_CUT), footwell_cutter()):
    # the faces a cut leaves take the cutter's paint
    solid.data.materials.clear()
    solid.data.materials.append(red)
    for face in solid.data.polygons:
      face.material_index = 0
    cut(shell, solid)
  skin = uncut_skin()
  lip = cockpit_lip(shell, skin)
  parts += shaft_apertures(shell)
  drop_crumbs(shell)
  parts.append(shell)
  # radiator core and cockpit lining seen through the openings
  core = prim("sphere", (1.96, 0.0, 0.02), (0.06, 0.135, 0.068))
  parts.append(finish(core, black))
  tub = prim("sphere", (-0.02, 0.0, 0.02), (0.41, 0.18, 0.09))
  tub.name = "tub"
  tub = finish(tub, leather)
  # the legs and the hips pass through the lining as they do through the
  # shell; over the wall of the seat pocket it stays on, LINING thick
  centre, semi = SEAT_CUT
  seat = prim("sphere", centre, tuple(a - LINING for a in semi))
  for solid in (footwell_cutter(), seat):
    solid.data.materials.clear()
    solid.data.materials.append(leather)
    for face in solid.data.polygons:
      face.material_index = 0
    cut(tub, solid)
  parts.append(tub)
  # chrome ring around it
  o = prim("torus", (2.02, 0.0, 0.02), rot=(0, math.pi / 2, 0),
           major_radius=0.14, minor_radius=0.011)
  o.scale = (0.56, 1.0, 1.0)
  parts.append(finish(o, alu))
  # the leather gaiter stands on the floor of the lever bay and closes
  # round the lever, which moves within it
  gx, gy, gz = LEVER_BASE
  boot = prim("cone", (gx, gy, gz + 0.020), radius1=0.036, radius2=0.019,
              depth=0.04)
  boot.name = "gaiter"
  parts.append(finish(boot, mat("gaiter", (0.16, 0.09, 0.05), 0.0, 0.75)))
  # padded coaming on the edge of the cockpit opening. The material goes
  # on before the cut so that every face keeps it
  o = finish(sweep("coaming", coaming_path(lip, skin), COAMING_R),
             mat("coaming_leather", (0.20, 0.10, 0.045), 0.0, 0.6))
  parts.append(o)
  # headrest fairing running back along the deck toward the tail
  parts.append(finish(tail_fairing(), red))
  # chrome grille bars across the radiator opening
  for dz in (-0.04, 0.0, 0.04):
    o = prim("cyl", (1.985, 0.0, 0.02 + dz), (0.005, 0.005, 0.13),
             rot=(math.pi / 2, 0, 0))
    parts.append(finish(o, alu))
  # tail megaphone exhaust
  o = prim("cone", (-2.04, 0.0, 0.055), rot=(0, math.radians(-90), 0),
           radius1=0.07, radius2=0.025, depth=0.22)
  parts.append(finish(o, alu))
  hump = finish(prim("sphere", HUMP_C, HUMP_S), red)
  # its underside would hang into the lever bay
  room = lever_bay_cutter()
  room.data.materials.clear()
  room.data.materials.append(red)
  cut(hump, room)
  parts.append(hump)
  add_driver()
  build_lever()
  add_steering(parts)
  # curved aeroscreen: a slice of a tilted tube
  glass = mat("glass", (0.02, 0.035, 0.045), 0.0, 0.05)
  glass.node_tree.nodes["Principled BSDF"].inputs["Alpha"].default_value = 0.7
  zs = skin_top(0.90) + 0.059
  scr = finish(prim("cyl", (0.90, 0.0, zs), (0.10, 0.20, 0.045),
                    rot=(0, math.radians(-20), 0)), glass)
  cutter = prim("cube", (0.90 - 0.40, 0.0, zs), (0.4, 0.4, 0.2),
                rot=(0, math.radians(-20), 0))
  cut(scr, cutter)
  parts.append(scr)
  # chrome roll hoop behind the driver's head
  o = prim("torus", (-0.55, 0.0, 0.30), rot=(0, math.pi / 2, 0),
           major_radius=0.19, minor_radius=0.014)
  o.scale = (1.5, 1.0, 1.0)
  parts.append(finish(o, alu))
  # racing stripe along the nose and over the tail, beltline grooves
  parts.append(ribbon("stripe_nose", 1.98, 0.58, -0.055, 0.055, white))
  # the stripe starts behind the steep rounded nose of the fairing
  parts.append(ribbon("stripe_tail", FAIR_X0 - FAIR_NOSE - 0.01, -1.95,
                      -0.055, 0.055, white,
                      steps=80, height=tail_surface, across=16,
                      breaks=fairing_xs() + [s[0] for s in STATIONS]))
  parts += skin_line(1.9, -1.2, 0.075, 0.0025, black)
  # leather bonnet strap around the nose
  xb = 1.55
  hw, zb, zt, nn = station_at(xb)
  zc, hh = 0.5 * (zb + zt), 0.5 * (zt - zb)
  ring = []
  for i in range(33):
    a = 2.0 * math.pi * i / 32
    c, sn = math.cos(a), math.sin(a)
    y = (hw + 0.004) * math.copysign(abs(c) ** (2.0 / nn), c)
    z = zc + (hh + 0.004) * math.copysign(abs(sn) ** (2.0 / nn), sn)
    ring.append((xb, y, z))
  for p0, p1 in zip(ring[:-1], ring[1:]):
    parts.append(strut(p0, p1, 0.007, leather))
  # louvres behind the front wheel
  blk = black
  for k in range(6):
    xl = 0.30 - 0.055 * k
    for sy in (1, -1):
      y = skin_y(xl, 0.10) + 0.001
      parts.append(strut((xl, sy * y, 0.07), (xl, sy * y, 0.14), 0.0045, blk))
  # exhaust pipe brackets down to the skin
  for sy in (1, -1):
    for xk in (0.62, 0.15, -0.3):
      parts.append(strut((xk, sy * 0.375, 0.07),
                         (xk, sy * (skin_y(xk, 0.07) - 0.01), 0.07),
                         0.008, alu))
  # exposed side exhaust pipes
  for sy in (1, -1):
    o = prim("cyl", (0.05, sy * 0.375, 0.07), (0.028, 0.028, 0.70),
             rot=(0, math.pi / 2, 0))
    parts.append(finish(o, alu))
    o = prim("cyl", (-0.20, sy * 0.375, 0.07), (0.034, 0.034, 0.06),
             rot=(0, math.pi / 2, 0))
    parts.append(finish(o, black))
  # number roundels on the nose top and both sides, sitting on the skin
  xr = 1.25
  o = prim("cyl", (xr, 0.0, skin_top(xr) + 0.001), (0.13, 0.13, 0.004))
  parts.append(finish(o, white))
  parts.append(finish(numeral("7", (xr, 0.0, skin_top(xr) + 0.004),
                              (0, 0, 0), 0.17), black))
  zr = 0.13
  xs = 0.55
  for sy in (1, -1):
    y = skin_y(xs, zr) + 0.0005
    o = prim("cyl", (xs, sy * y, zr), (0.115, 0.115, 0.004),
             rot=(math.pi / 2, 0, 0))
    parts.append(finish(o, white))
    parts.append(finish(numeral("7", (xs, sy * (y + 0.004), zr),
                                (math.pi / 2, 0, 0 if sy < 0 else math.pi),
                                0.15), black))
  # tail fuel filler cap
  o = prim("cyl", (-1.10, 0.0, tail_surface(-1.10, 0.0) + 0.002),
           (0.045, 0.045, 0.012))
  parts.append(finish(o, alu))
  parts += chassis_mounts()
  keep_apart(parts)
  return join(parts, "car_body")


def _frac(x: float) -> float:
  return x - math.floor(x)


def _smooth(t: float) -> float:
  t = min(max(t, 0.0), 1.0)
  return t * t * (3.0 - 2.0 * t)


def revolve(name: str, profile, nphi: int, rho_fn=None) -> bpy.types.Object:
  """Surface of revolution about Z from a closed (rho, z) profile"""
  me = bpy.data.meshes.new(name)
  bm = bmesh.new()
  rings = []
  for i in range(nphi):
    phi = 2.0 * math.pi * i / nphi
    c, s = math.cos(phi), math.sin(phi)
    ring = []
    for rho, z in profile:
      if rho_fn is not None:
        rho = rho_fn(phi, rho, z)
      ring.append(bm.verts.new((rho * c, rho * s, z)))
    rings.append(ring)
  n = len(profile)
  for i in range(nphi):
    r0, r1 = rings[i], rings[(i + 1) % nphi]
    for k in range(n):
      j = (k + 1) % n
      bm.faces.new((r0[k], r0[j], r1[j], r1[k]))
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


def tubes(name: str, segs, r: float, sides: int = 6) -> bpy.types.Object:
  """Many thin straight tubes in one mesh, from exact endpoint pairs"""
  me = bpy.data.meshes.new(name)
  bm = bmesh.new()
  for p0, p1 in segs:
    a, b = Vector(p0), Vector(p1)
    d = (b - a).normalized()
    u = d.cross(Vector((0, 0, 1)))
    if u.length < 1e-6:
      u = d.cross(Vector((1, 0, 0)))
    u.normalize()
    v = d.cross(u)
    ra, rb = [], []
    for k in range(sides):
      t = 2.0 * math.pi * k / sides
      off = u * (r * math.cos(t)) + v * (r * math.sin(t))
      ra.append(bm.verts.new(a + off))
      rb.append(bm.verts.new(b + off))
    for k in range(sides):
      j = (k + 1) % sides
      bm.faces.new((ra[k], ra[j], rb[j], rb[k]))
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new(name, me)
  bpy.context.collection.objects.link(o)
  return o


def tread(phi: float, rho: float, z: float, r_out: float, hw: float) -> float:
  """Radial cut of a period all weather tread at (phi, z)"""
  w = min(abs(rho - r_out) / 0.03, 1.0)
  crown = 1.0 - _smooth(w)
  if crown <= 0.0 or abs(z) > hw * 0.97:
    return rho
  g = 0.0
  # two zigzag circumferential grooves
  zz = 0.10 * hw * (1.0 - 4.0 * abs(_frac(phi * 15.0 / (2.0 * math.pi)) - 0.5))
  for z0 in (-0.30 * hw, 0.30 * hw):
    g = max(g, min(max((0.09 * hw - abs(z - (z0 + zz))) / (0.03 * hw), 0.0),
                   1.0))
  # angled sipes and notched shoulder blocks
  if abs(z) > 0.55 * hw:
    u = _frac(phi * 30.0 / (2.0 * math.pi) + 1.2 * z / hw)
    g = max(g, min(max((0.20 - u) / 0.05, 0.0), 1.0))
  return rho - 0.0065 * g * crown


def build_wheel(name: str, radius: float, width: float) -> bpy.types.Object:
  """
  16 inch centre lock wire wheel with a cross ply all weather tyre.
  Layer order from the middle: hub, hub flanges, laced spokes, alloy rim
  barrel, tyre sidewall, tread. Symmetric about z = 0 because one mesh
  serves both sides of the car; the spinner is separate (build_spinner)
  """
  tyre_m = mat("tyre", (0.04, 0.04, 0.045), 0.0, 0.88)
  alloy = mat("rim", (0.80, 0.81, 0.83), 0.92, 0.2)
  chrome = mat("spoke", (0.85, 0.86, 0.88), 0.95, 0.15)
  brass = mat("nipple", (0.75, 0.55, 0.2), 0.9, 0.3)
  parts: list[bpy.types.Object] = []
  seat_r, flange_r, well_r = 0.2032, 0.2205, 0.185
  e = 0.0625 if width < 0.16 else 0.070
  # rim barrel: drop centre well, bead seats, rolled lips, 3 mm wall
  outer = [(flange_r, -e), (flange_r, -e + 0.008), (seat_r, -e + 0.016),
           (seat_r, -e + 0.030), (well_r, -e + 0.045), (well_r, e - 0.045),
           (seat_r, e - 0.030), (seat_r, e - 0.016), (flange_r, e - 0.008),
           (flange_r, e)]
  inner = [(rho - 0.003, z) for rho, z in reversed(outer)]
  parts.append(finish(revolve("rim_barrel", outer + inner, 96), alloy))
  # tyre: outward of its widest line the section is exactly the torus that
  # touches the road in core/src/tire.rs (tube radius half the width). The
  # side below it is a superellipse pinched into the bead. Tread cut in
  hw = 0.5 * width
  rc = radius - hw
  hh = rc - seat_r
  n = 2.8
  # profile sampled densely across the crown so the tread resolves
  prof = []
  nu = 72
  for k in range(nu + 1):
    u = -0.5 * math.pi + math.pi * k / nu
    z = hw * (0.7 * u / (0.5 * math.pi) + 0.3 * math.sin(u))
    prof.append((rc + math.sqrt(max(hw * hw - z * z, 0.0)), z))
  for k in range(1, 14):
    z = hw * (1.0 - k / 14.0)
    prof.append((rc - hh * (1.0 - min(abs(z / hw), 1.0) ** n) ** (1.0 / n),
                 z))
  for k in range(1, 14):
    z = -hw * (k / 14.0)
    prof.append((rc - hh * (1.0 - min(abs(z / hw), 1.0) ** n) ** (1.0 / n),
                 z))
  parts.append(finish(revolve(
    "tyre", prof, 480,
    lambda phi, rho, z: tread(phi, rho, z, radius, hw)), tyre_m))
  # hub barrel and flanges, no deeper than the flanges on either face
  parts.append(finish(prim("cyl", (0, 0, 0), (0.04, 0.04, 0.043)), chrome))
  for sg in (1, -1):
    parts.append(finish(prim("cyl", (0, 0, sg * 0.040), (0.06, 0.06, 0.003)),
                        chrome))
  # tangent laced spokes: 36 per row, exact hub flange to rim well anchors
  r_hub, r_end, dth = 0.058, well_r - 0.0035, math.radians(40.0)
  segs, nips = [], []
  for row, sg in ((0, -1), (1, 1)):
    for j in range(36):
      ah = 2.0 * math.pi * j / 36 + row * math.radians(5.0)
      ar = ah + (dth if j % 2 == 0 else -dth)
      p0 = (r_hub * math.cos(ah), r_hub * math.sin(ah), sg * 0.040)
      p1 = (r_end * math.cos(ar), r_end * math.sin(ar), sg * 0.022)
      segs.append((p0, p1))
      d = Vector(p1) - Vector(p0)
      d.normalize()
      nips.append((tuple(Vector(p1) - d * 0.012), p1))
  parts.append(finish(tubes("spokes", segs, 0.0022), chrome, False))
  parts.append(finish(tubes("nipples", nips, 0.0042, 8), brass, False))
  return join(parts, name)


def build_spinner(name: str, side: float) -> bpy.types.Object:
  """
  Eared knock off spinner for the outer face of a wheel, in the wheel
  frame. side = +1 puts it at positive z (outboard of a left wheel), -1
  outboard of a right wheel
  """
  chrome = mat("spoke", (0.85, 0.86, 0.88), 0.95, 0.15)
  spin = mat("spinner", (0.9, 0.9, 0.92), 1.0, 0.1)
  return join([
    finish(prim("cyl", (0, 0, side * 0.0465), (0.04, 0.04, 0.0035)), chrome),
    finish(prim("cyl", (0, 0, side * 0.056), (0.042, 0.042, 0.012)), spin),
    finish(prim("cube", (0, 0, side * 0.062), (0.052, 0.011, 0.008)), spin),
  ], name)


# ---------------------------------------------------------------------------
# Double wishbones. Hardpoints follow core/src/car.rs, car frame (x fwd,
# y left, z up). Chassis meshes live in model frame = car frame - (0,0,Z0).
# Arm meshes are in their sim body's local frame (origin = weighted point),
# upright meshes in the upright's frame (origin = hub, rotated -90 deg
# about x), so Godot moves them with the suspension.
# ---------------------------------------------------------------------------
Z0 = 0.30
HUB_F = (1.20, 0.65, 0.375)
HUB_R = (-1.30, 0.65, 0.405)
TYRE_W = {"F": 0.14, "R": 0.19}
CORNERS = (("FL", 1.0), ("FR", -1.0), ("RL", 1.0), ("RR", -1.0))
CORNER_MESHES: dict[str, bpy.types.Object] = {}
_WB_MATS: dict[str, bpy.types.Material] = {}


def wb_mat(kind: str) -> bpy.types.Material:
  """Shared wishbone materials"""
  if not _WB_MATS:
    _WB_MATS["tube"] = mat("wb_gunmetal", (0.045, 0.045, 0.05), 0.85, 0.32)
    _WB_MATS["steel"] = mat("wb_chrome", (0.85, 0.86, 0.88), 1.0, 0.10)
    _WB_MATS["alu"] = mat("wb_cast_alu", (0.72, 0.73, 0.75), 0.9, 0.35)
  return _WB_MATS[kind]


def create_tube_between(p1, p2, radius: float,
                        m: bpy.types.Material) -> bpy.types.Object:
  """Round tube whose axis runs from p1 to p2"""
  return strut(p1, p2, radius, m)


def prism(poly, offset, m: bpy.types.Material) -> bpy.types.Object:
  """Planar polygon extruded by offset, centred on the polygon plane"""
  off = Vector(offset)
  pts = [Vector(p) - off * 0.5 for p in poly]
  n = len(pts)
  verts = pts + [p + off for p in pts]
  faces = [tuple(range(n)), tuple(range(2 * n - 1, n - 1, -1))]
  for i in range(n):
    j = (i + 1) % n
    faces.append((i, j, n + j, n + i))
  me = bpy.data.meshes.new("prism")
  me.from_pydata([tuple(v) for v in verts], [], faces)
  bm = bmesh.new()
  bm.from_mesh(me)
  bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
  bm.to_mesh(me)
  bm.free()
  o = bpy.data.objects.new("prism", me)
  bpy.context.collection.objects.link(o)
  return finish(o, m, smooth=False)


def corner_points(k: int) -> dict[str, Vector]:
  """Car-frame hardpoints of corner k (matches car.rs)"""
  name, sy = CORNERS[k]
  hub = Vector(HUB_F if k < 2 else HUB_R)
  xw, rad = hub.x, hub.z
  yi = 0.65 - 0.5 * TYRE_W["F" if k < 2 else "R"] - 0.025
  v = lambda x, y, z: Vector((x, sy * y, z))
  P = {
    "hub": v(xw, 0.65, rad),
    "lb": v(xw, yi, rad - 0.20),
    "ub": v(xw, yi - 0.025, rad + 0.17),
    "hub_in": v(xw, 0.65 - 0.095, rad),
  }
  if k < 2:
    P.update({
      "lp1": v(xw + 0.24, 0.16, rad - 0.18),
      "lp2": v(xw - 0.24, 0.16, rad - 0.18),
      "up1": v(xw + 0.14, 0.30, rad + 0.14),
      "up2": v(xw - 0.14, 0.30, rad + 0.14),
      "tie": v(xw - 0.14, yi, rad - 0.10),
      "sb": v(xw, 0.26, rad + 0.18),
    })
  else:
    # Lotus 12 "Chapman strut": the strut top is hinged on an outrigger
    # above the shell, the half-shaft is the lateral link and one forward
    # radius arm takes the fore and aft loads (matches car.rs)
    P.update({
      "t_top": v(xw, 0.40, rad + 0.46),
      "h_end": v(xw, 0.535, rad),
      "p_in": v(xw, 0.12, 0.24),
      "r_o": v(xw + 0.28, yi, rad - 0.09),
      "r_i": v(xw + 0.78, 0.06, rad - 0.17),
    })
    P["sb"] = P["t_top"]
    P["sa"] = P["ub"]
  return P


def _inside(x: float, y: float, z: float) -> bool:
  return abs(y) < skin_y(x, z) - 0.012


def create_clevis_mount(pin, base, axis=(1.0, 0.0, 0.0), gap: float = 0.030,
                        pad_w: float = 0.07) -> list[bpy.types.Object]:
  """
  U-shaped clevis: base pad, two cheek plates, horizontal steel pin
  pin: pin centre, base: pad centre (towards the body)
  """
  tube, steel = wb_mat("tube"), wb_mat("steel")
  pin, base, ax = Vector(pin), Vector(base), Vector(axis).normalized()
  u = (base - pin)
  u -= ax * u.dot(ax)
  u.normalize()
  v = ax.cross(u)
  out: list[bpy.types.Object] = []
  t = 0.006
  # base pad flat against the body
  pad = [base + ax * sx + v * sv
         for sx, sv in ((-pad_w / 2, -0.032), (pad_w / 2, -0.032),
                        (pad_w / 2, 0.032), (-pad_w / 2, 0.032))]
  out.append(prism(pad, u * t, tube))
  for s in (-1.0, 1.0):
    c = ax * (s * (gap / 2 + t / 2))
    poly = [pin + v * -0.020, pin + v * 0.020,
            base + v * 0.030 - u * (t / 2), base + v * -0.030 - u * (t / 2)]
    out.append(prism([p + c for p in poly], ax * t, tube))
    # rounded eye at the pin end of each cheek
    out.append(create_tube_between(pin + c - ax * (t / 2),
                                   pin + c + ax * (t / 2), 0.020, tube))
  out.append(create_tube_between(pin - ax * 0.034, pin + ax * 0.034,
                                 0.0075, steel))
  for s in (-1.0, 1.0):
    h = ax * (s * 0.0365)
    out.append(create_tube_between(pin + h - ax * 0.003, pin + h + ax * 0.003,
                                   0.0125, steel))
  return out


# how far the aft leg of a rear outrigger runs on past its foot, so that
# its end is well under the skin where the tail narrows
AFT_RUN_ON = 0.022
# weld pad where an outrigger leg goes through the skin: half length along
# the lean of the leg, half width, and how far it stands above and sinks
# below the skin at its middle
PAD_LONG = 0.058
PAD_WIDE = 0.032
PAD_ABOVE = 0.004
PAD_BELOW = 0.007


def tower_legs(k: int) -> list[tuple[Vector, Vector]]:
  """End and top of the two legs of the shock tower at wheel k"""
  _, sy = CORNERS[k]
  P = corner_points(k)
  zv = Vector((0.0, 0.0, Z0))
  hub = P["hub"]
  sb = P["sb"] - zv
  legs = []
  for dx in (-0.11, 0.11):
    bx = sb.x + dx
    by = sy * 0.13
    if k < 2:
      foot = Vector((bx, by, skin_z(bx, abs(by)) - 0.035))
    else:
      foot = Vector((bx, sy * 0.17, hub.z + 0.10 - Z0))
      if dx < 0.0:
        foot += (foot - sb).normalized() * AFT_RUN_ON
    legs.append((foot, sb))
  return legs


def _outside_skin(p: Vector) -> float:
  """Lateral distance of p beyond the shell side, negative within it"""
  return abs(p.y) - skin_y(p.x, p.z)


def skin_entry(end: Vector, top: Vector) -> Vector:
  """Where the line from top down to end passes through the shell side"""
  if _outside_skin(top) <= 0.0 or _outside_skin(end) >= 0.0:
    raise ValueError("the leg does not pass through the side of the shell")
  lo, hi = 0.0, 1.0
  for _ in range(50):
    mid = 0.5 * (lo + hi)
    if _outside_skin(top.lerp(end, mid)) > 0.0:
      lo = mid
    else:
      hi = mid
  return top.lerp(end, hi)


def skin_side_normal(p: Vector) -> Vector:
  """Outward normal of the shell side at the point p on it"""
  h = 1.0e-4
  grad = [
    _outside_skin(p + Vector(d) * h) - _outside_skin(p - Vector(d) * h)
    for d in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
  ]
  return Vector(grad).normalized()


def weld_pad(end: Vector, top: Vector,
             m: bpy.types.Material) -> bpy.types.Object:
  """Oval plate on the skin around the leg that goes through it"""
  at = skin_entry(end, top)
  n = skin_side_normal(at)
  lean = (top - end).normalized()
  lean -= n * lean.dot(n)
  lean.normalize()
  across = n.cross(lean)
  middle = at + n * (0.5 * (PAD_ABOVE - PAD_BELOW))
  rim = [middle + lean * (PAD_LONG * math.cos(a))
         + across * (PAD_WIDE * math.sin(a))
         for a in (2.0 * math.pi * i / 32 for i in range(32))]
  return prism(rim, n * (PAD_ABOVE + PAD_BELOW), m)


def chassis_mounts() -> list[bpy.types.Object]:
  """Clevis brackets, standoff pylons and shock towers"""
  tube, steel = wb_mat("tube"), wb_mat("steel")
  out: list[bpy.types.Object] = []
  zv = Vector((0.0, 0.0, Z0))
  for k, (_, sy) in enumerate(CORNERS):
    P = corner_points(k)
    # shock tower: A-frame of gunmetal tubes from the shell up to a steel
    # eye where the damper top is held (car.rs: sb)
    sb = P["sb"] - zv
    ax = Vector((1.0, 0.0, 0.0))
    for foot, top in tower_legs(k):
      out.append(create_tube_between(foot, top, 0.019, tube))
      if k >= 2:
        out.append(weld_pad(foot, top, tube))
    out.append(create_tube_between(sb - ax * 0.032, sb + ax * 0.032,
                                   0.021, steel))
    if k < 2:
      picks = (("lp1", "lower"), ("lp2", "lower"), ("up1", "upper"),
               ("up2", "upper"))
    else:
      picks = (("r_i", "lower"),)
    for key, kind in picks:
      pin = P[key] - zv
      if kind == "upper":
        d = Vector((0.0, -sy * 0.7, -0.714))
      elif kind == "lower":
        d = Vector((0.0, 0.0, 1.0))
      else:
        d = Vector((0.0, -sy, 0.0))
      axis = (0.0, 0.0, 1.0) if kind == "side" else (1.0, 0.0, 0.0)
      if k >= 2:
        axis = (0.0, 1.0, 0.0)
      reach = 0.05
      if kind == "lower":
        # pad sits flush on the belly, cheeks hang down to the pin
        hw, zb, zt, n = station_at(pin.x)
        zc = 0.5 * (zb + zt)
        belly = zc - (skin_z(pin.x, pin.y) - zc)
        # at least far enough that the pad clears the 21 mm eye sleeve
        reach = min(0.08, max(0.026, belly - pin.z))
      base = pin + d * reach
      out += create_clevis_mount(pin, base, axis)
      s = reach
      while s < 0.9 and not _inside(*(pin + d * s)):
        s += 0.005
      if s > reach + 0.002:
        out.append(create_tube_between(base, pin + d * (s + 0.02), 0.016,
                                       tube))
  return out


# distance from the pivot pin to where a wishbone leg turns outward
ARM_NECK = 0.042


def _arm(name: str, k: int, inner: tuple[str, str], apex: str,
         lower: bool) -> bpy.types.Object:
  """One tubular A-arm in its body's local frame"""
  P = corner_points(k)
  tube, steel = wb_mat("tube"), wb_mat("steel")
  a, b, c = P[inner[0]], P[inner[1]], P[apex]
  org = (a + b + 2 * c) * 0.25
  la, lb_, lc = a - org, b - org, c - org
  r = 0.017 if lower else 0.015
  ax = Vector((1.0, 0.0, 0.0))
  parts: list[bpy.types.Object] = []
  knees = []
  for e in (la, lb_):
    # a slim neck leaves the eye square to the pin, between the cheeks,
    # and only beyond them does the leg turn toward the ball joint
    away = lc - e
    away.x = 0.0
    knee = e + away.normalized() * ARM_NECK
    knees.append(knee)
    parts.append(create_tube_between(e, knee, 0.012, tube))
    parts.append(prism_sphere(knee, r, tube))
    parts.append(create_tube_between(knee, lc, r, tube))
    # eye sleeve that rides between the clevis cheeks
    parts.append(create_tube_between(e - ax * 0.014, e + ax * 0.014, 0.021,
                                     tube))
  # weld gusset: flat triangle plus a short cross-brace near the apex
  ka, kb = knees
  ta, tb = lc + (ka - lc) * 0.30, lc + (kb - lc) * 0.30
  parts.append(create_tube_between(ta, tb, 0.011, tube))
  g1, g2 = lc + (ka - lc) * 0.46, lc + (kb - lc) * 0.46
  n = (g1 - lc).cross(g2 - lc).normalized()
  parts.append(prism([lc, g1, g2], n * 0.008, tube))
  # ball joint housing: steel cup around the outer tip
  parts.append(create_tube_between(lc - Vector((0, 0, 0.026)),
                                   lc + Vector((0, 0, 0.026)), 0.022, steel))
  parts.append(prism_sphere(lc + Vector((0, 0, 0.026)), 0.022, steel))
  if lower:
    # spring perch crossbar and coilover eye, as in car.rs. Front: eye at
    # the middle of the bar. Rear: eye on the aft leg, clear of the shaft.
    pt_ = 0.72 if k < 2 else 0.625
    c1, c2 = a + (c - a) * pt_ - org, b + (c - b) * pt_ - org
    parts.append(create_tube_between(c1, c2, 0.011, tube))
    mid = (c1 + c2) * 0.5 if k < 2 else c2
    parts.append(create_tube_between(mid - ax * 0.022, mid + ax * 0.022,
                                     0.012, steel))
  o = join(parts, name)
  return o


def prism_sphere(loc, r: float, m: bpy.types.Material) -> bpy.types.Object:
  o = prim("sphere", tuple(loc), (r, r, r))
  return finish(o, m)


def build_rotor(name: str, side: float) -> bpy.types.Object:
  """
  Cross drilled disc with its hat, in the wheel frame. side = -1 puts it at
  negative z (inboard of a left wheel), +1 inboard of a right wheel.
  """
  m = mat("rotor", (0.50, 0.51, 0.53), 1.0, 0.33)
  loop = [(0.057, -0.043), (0.065, -0.043), (0.065, -0.059),
          (0.150, -0.059), (0.150, -0.079), (0.057, -0.079)]
  prof = [(r, side * abs(z)) for r, z in loop]
  o = finish(revolve(name, prof, 96), m)
  # cross drilled holes, three staggered rings
  cutters = []
  zc = side * 0.069
  for ring, rho in enumerate((0.092, 0.111, 0.130)):
    for j in range(24):
      ph = 2.0 * math.pi * (j + 0.5 * (ring % 2)) / 24.0
      c = prim("cyl", (rho * math.cos(ph), rho * math.sin(ph), zc),
               (0.0042, 0.0042, 0.02))
      cutters.append(c)
  cut(o, join(cutters, "holes"))
  return o


def _caliper(P: dict[str, Vector], sy: float, L) -> list[bpy.types.Object]:
  """Gold monobloc caliper on the knuckle, rear of the hub"""
  gold = mat("caliper", (0.78, 0.55, 0.08), 0.6, 0.3)
  pad = mat("pad", (0.05, 0.05, 0.05), 0.0, 0.9)
  steel, alu = wb_mat("steel"), wb_mat("alu")
  hub = P["hub"]
  parts: list[bpy.types.Object] = []

  def pt(x: float, yin: float, z: float) -> Vector:
    # offsets from the hub, y measured inboard (towards the car centre)
    return L(Vector((hub.x + x, hub.y - sy * yin, hub.z + z)))

  def sector(r0, r1, a0, a1, y0, y1, m, n: int = 8) -> bpy.types.Object:
    """Ring sector about the axle, centred behind the hub"""
    ym = 0.5 * (y0 + y1)
    angs = [a0 + (a1 - a0) * i / n for i in range(n + 1)]
    outer = [pt(-r1 * math.cos(a), ym, r1 * math.sin(a)) for a in angs]
    inner = [pt(-r0 * math.cos(a), ym, r0 * math.sin(a))
             for a in reversed(angs)]
    return prism(outer + inner, pt(0, y1, 0) - pt(0, y0, 0), m)

  # axial positions measured inboard from the hub centre plane
  d0, d1 = 0.079, 0.059  # rotor faces, inboard then outboard
  g = 0.003
  y_in = (d0 + g, d0 + g + 0.024)
  # the outer half stops short of the inboard spoke row of the wheel
  y_out = (d1 - g - 0.018, d1 - g)
  A = 0.30
  parts.append(sector(0.110, 0.175, -A, A, *y_in, gold))
  parts.append(sector(0.110, 0.175, -A, A, *y_out, gold))
  # bridge over the outer edge of the disc
  parts.append(sector(0.156, 0.175, -A, A, y_out[0], y_in[1], gold))
  # pads either side of the disc
  parts.append(sector(0.112, 0.150, -0.22, 0.22, d0, d0 + g, pad))
  parts.append(sector(0.112, 0.150, -0.22, 0.22, d1 - g, d1, pad))
  # alloy mounting bracket from the knuckle web (plane y_in = 0.105)
  poly = [pt(x, 0.105, z) for x, z in ((-0.050, -0.028), (-0.125, -0.040),
                                       (-0.125, 0.040), (-0.050, 0.028))]
  parts.append(prism(poly, pt(0, 0.121, 0) - pt(0, 0.105, 0), alu))
  # bolts through the caliper and bracket
  for a in (-0.20, 0.20):
    x, z = -0.165 * math.cos(a), 0.165 * math.sin(a)
    parts.append(create_tube_between(pt(x, y_in[1] + 0.004, z),
                                     pt(x, y_in[0], z), 0.007, steel))
  return parts


def _upright(name: str, k: int) -> bpy.types.Object:
  """Cast aluminium knuckle in the upright's local frame"""
  P = corner_points(k)
  alu, steel = wb_mat("alu"), wb_mat("steel")
  hub, sy = P["hub"], CORNERS[k][1]

  def L(p: Vector) -> Vector:
    d = p - hub
    return Vector((d.x, -d.z, d.y))

  def Ld(dv: Vector) -> Vector:
    return Vector((dv.x, -dv.z, dv.y))

  parts: list[bpy.types.Object] = []
  yw = sy * 0.545
  web = [(-0.030, -0.20), (0.030, -0.20), (0.034, -0.12), (0.062, -0.055),
         (0.062, 0.055), (0.036, 0.12), (0.030, 0.17), (-0.030, 0.17),
         (-0.036, 0.12), (-0.062, 0.055), (-0.062, -0.055),
         (-0.034, -0.12)]
  poly = [L(Vector((hub.x + x, yw, hub.z + z))) for x, z in web]
  parts.append(prism(poly, Ld(Vector((0, sy * 0.016, 0))), alu))
  # hub carrier boss reaching into the wheel
  parts.append(create_tube_between(L(P["hub_in"] - Vector((0, sy * 0.02, 0))),
                                   L(hub + Vector((0, -sy * 0.046, 0))),
                                   0.044, alu))
  # sockets for the two ball joints
  if k < 2:
    for key in ("lb", "ub"):
      p = P[key]
      parts.append(create_tube_between(
        L(p - Vector((0, 0, 0.03))), L(p + Vector((0, 0, 0.03))), 0.029,
        alu))
    # steering arm to the tie rod end
    parts.append(create_tube_between(L(P["hub_in"]), L(P["tie"]), 0.011,
                                     alu))
    parts.append(prism_sphere(L(P["tie"]), 0.016, steel))
  else:
    # sleeve sliding on the strut, braced to the hub carrier
    up_d = (P["t_top"] - P["ub"]).normalized()
    ub = P["ub"]
    parts.append(create_tube_between(
      L(ub - up_d * 0.05), L(ub + up_d * 0.11), 0.034, alu))
    # chrome collar at the top of the sleeve
    parts.append(create_tube_between(L(ub + up_d * 0.105),
                                     L(ub + up_d * 0.125), 0.040, steel))
    parts.append(create_tube_between(L(P["hub_in"]), L(ub), 0.016, alu))
    # clevis: two cheek plates clamp the sleeve, a steel cross bolt is the
    # visible pivot between strut and hub carrier
    e = Vector((0.0, P["hub_in"].y - ub.y, P["hub_in"].z - ub.z))
    e.normalize()
    pr = Vector((0.0, -e.z, e.y))
    for sx in (-1.0, 1.0):
      x0 = sx * 0.040
      pts = []
      for a, b in ((0.0, -0.034), (0.0, 0.034), (0.085, 0.030),
                   (0.085, -0.030)):
        pts.append(L(ub + Vector((x0, 0.0, 0.0)) + e * a + pr * b))
      parts.append(prism(pts, Ld(Vector((sx * 0.009, 0.0, 0.0))), alu))
      parts.append(create_tube_between(
        L(ub + Vector((x0, 0, 0))),
        L(ub + Vector((x0 + sx * 0.009, 0, 0))), 0.036, alu))
      parts.append(create_tube_between(
        L(ub + Vector((sx * 0.049, 0, 0))),
        L(ub + Vector((sx * 0.058, 0, 0))), 0.017, steel))
    parts.append(create_tube_between(L(ub + Vector((-0.050, 0, 0))),
                                     L(ub + Vector((0.050, 0, 0))), 0.008,
                                     steel))
    # rubber boot ring under the sleeve
    parts.append(create_tube_between(L(ub - up_d * 0.05),
                                     L(ub - up_d * 0.075), 0.037, steel))
    # ear for the radius arm
    parts.append(create_tube_between(L(P["hub_in"]), L(P["r_o"]), 0.013,
                                     alu))
    parts.append(prism_sphere(L(P["r_o"]), 0.018, steel))
  parts += _caliper(P, sy, L)
  if k >= 2:
    # Hardy Spicer universal joint at the hub end of the half-shaft
    pj = hub + Vector((0.0, -sy * 0.115, 0.0))
    d = (Vector((0.0, sy * 0.415, 0.165))).normalized()
    parts.append(prism_sphere(L(pj), 0.030, steel))
    parts.append(create_tube_between(L(pj), L(pj - d * 0.055), 0.026, steel))
    for sx in (-1.0, 1.0):
      parts.append(create_tube_between(L(pj + Vector((sx * 0.026, 0, 0))),
                                       L(pj + Vector((sx * 0.044, 0, 0))),
                                       0.009, steel))
  return join(parts, name)


def build_wishbone_pair(k: int) -> tuple:
  """Lower arm, upper arm and upright of corner k"""
  nm = CORNERS[k][0]
  if k < 2:
    lo = _arm("arm_lo_" + nm, k, ("lp1", "lp2"), "lb", True)
    hi = _arm("arm_hi_" + nm, k, ("up1", "up2"), "ub", False)
  else:
    lo = None
    hi = None
  up = _upright("upright_" + nm, k)
  for o in (lo, hi, up):
    if o is not None:
      CORNER_MESHES[o.name] = o
  return lo, hi, up


def build_all() -> tuple[bpy.types.Object, bpy.types.Object, bpy.types.Object]:
  """Fresh scene with the body and the two wheel meshes"""
  bpy.ops.wm.read_factory_settings(use_empty=True)
  _MATS.clear()
  _WB_MATS.clear()
  body = build_body()
  wf = build_wheel("wheel_front", 0.375, 0.14)
  wr = build_wheel("wheel_rear", 0.405, 0.19)
  for k in range(4):
    build_wishbone_pair(k)
  build_glove(1.0).location = (0.0, 0.0, -0.6)
  build_glove(-1.0).location = (0.0, 0.0, -0.6)
  CORNER_MESHES["rotor_L"] = build_rotor("rotor_L", -1.0)
  CORNER_MESHES["rotor_R"] = build_rotor("rotor_R", 1.0)
  CORNER_MESHES["spinner_L"] = build_spinner("spinner_L", 1.0)
  CORNER_MESHES["spinner_R"] = build_spinner("spinner_R", -1.0)
  return body, wf, wr


def main() -> None:
  build_all()
  bpy.ops.export_scene.gltf(
    filepath=OUT, export_format="GLB", export_yup=False,
    export_apply=True, use_selection=False)
  print("wrote", OUT)


if __name__ == "__main__":
  main()
