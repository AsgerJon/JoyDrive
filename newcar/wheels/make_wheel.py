"""
A laced wire wheel with its cross ply racing tyre, as a Blender object:

  wheel = make_wheel(params)

params is FRONT or REAR below, or a copy with figures changed. Needs only
Blender. The wheel's own frame: the origin on the axle in the tyre's middle
plane, +Y along the axle toward the wheel's outer face, Z up, metres. For a
right hand wheel pass side="right": the whole wheel is turned half way
round Z (never mirrored, so the lettering reads true), and its outer face
looks along -Y.

Every part is a closed mesh, and masses and inertias are worked out from
those same meshes. The returned object is an empty with the parts as its
children; their mass figures are in its custom properties.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.geometry import tessellate_polygon

Profile = List[Tuple[float, float]]

# kg a cubic metre
ALLOY = 2700.0
STEEL = 7850.0
TYRE_RUBBER = 1150.0
TUBE_RUBBER = 1100.0

# what both wheels share
_BOTH = {
  # a 16 inch rim: the bead seats' radius at the flanges
  "bead_radius": 0.2032,
  # the well's depth under the bead seats, and the rim's wall
  "well_depth": 0.0150, "rim_wall": 0.0030,
  "flange_height": 0.0175,
  # the wheel's studs: their circle's radius and the holes for them
  "stud_circle": 0.054, "stud_hole": 0.0065, "studs": 4,
  "stud_phase": math.pi / 4.0,
  "spokes": 60, "cross": 4, "spoke_radius": 0.0020,
  # circumferential grooves and sipes
  "groove_depth": 0.0070, "groove_width": 0.0060,
  "sipe_depth": 0.0045, "sipe_width": 0.0018, "sipes": 96,
}
FRONT = dict(_BOTH, name="front", tyre_radius=0.330, tyre_width=0.130,
             rim_width=0.1016, face=0.009, bore=0.030, outer_flange=0.052,
             inner_flange=0.007, marked="5.00 - 16")
REAR = dict(_BOTH, name="rear", tyre_radius=0.355, tyre_width=0.170,
            rim_width=0.1270, face=0.010, bore=0.034, outer_flange=0.064,
            # far out, so that its spokes pass the rear caliper's room by
            # 8 mm and more
            inner_flange=0.0220, marked="6.50 - 16")

# colour, metallic, roughness
LOOKS = {
  "rubber": ((0.012, 0.012, 0.013), 0.0, 0.78),
  "tube": ((0.03, 0.03, 0.032), 0.0, 0.6),
  "alloy": ((0.72, 0.73, 0.75), 0.95, 0.28),
  "hub": ((0.58, 0.59, 0.62), 0.9, 0.35),
  "spoke": ((0.80, 0.81, 0.84), 1.0, 0.16),
  "nipple": ((0.62, 0.52, 0.30), 0.9, 0.30),
  "paint_white": ((0.82, 0.82, 0.80), 0.0, 0.55),
  "paint_gold": ((0.78, 0.50, 0.07), 0.0, 0.50),
  "paint_cream": ((0.85, 0.70, 0.42), 0.0, 0.55),
}


def material(look: str) -> bpy.types.Material:
  """The plain material of a look."""
  found = bpy.data.materials.get("wheel_" + look)
  if found:
    return found
  colour, metal, rough = LOOKS[look]
  made = bpy.data.materials.new("wheel_" + look)
  made.use_nodes = True
  bsdf = made.node_tree.nodes["Principled BSDF"]
  bsdf.inputs["Base Color"].default_value = (*colour, 1.0)
  bsdf.inputs["Metallic"].default_value = metal
  bsdf.inputs["Roughness"].default_value = rough
  made.diffuse_color = (*colour, 1.0)
  return made


def _object(name: str, verts: Sequence, faces: Sequence, look: str
            ) -> bpy.types.Object:
  mesh = bpy.data.meshes.new(name)
  mesh.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
  mesh.materials.append(material(look))
  mesh.validate()
  made = bpy.data.objects.new(name, mesh)
  bpy.context.collection.objects.link(made)
  return made


def triangles(obj: bpy.types.Object) -> np.ndarray:
  """The object's faces as triangles, n x 3 x 3."""
  mesh = obj.data
  mesh.calc_loop_triangles()
  points = np.array([v.co for v in mesh.vertices], dtype=float)
  return points[np.array([t.vertices for t in mesh.loop_triangles])]


def volume_figures(tris: np.ndarray) -> Tuple[float, np.ndarray,
                                              np.ndarray]:
  """
  Of a closed mesh: its volume, the integral of the position over it, and
  of the position's outer square, all about the origin.
  """
  a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
  vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
  whole = a + b + c
  first = (vol[:, None] * whole / 4.0).sum(axis=0)
  second = sum(np.einsum("i,ij,ik->jk", vol / 20.0, v, v)
               for v in (a, b, c, whole))
  return float(vol.sum()), first, second


def _outward(obj: bpy.types.Object) -> bpy.types.Object:
  """Turn the mesh's faces outward, and stop if it is not closed."""
  work = bmesh.new()
  work.from_mesh(obj.data)
  open_edges = sum(1 for e in work.edges if len(e.link_faces) != 2)
  if open_edges:
    raise ValueError(f"{obj.name}: {open_edges} edges not shared by two "
                     f"faces")
  bmesh.ops.recalc_face_normals(work, faces=work.faces)
  work.to_mesh(obj.data)
  work.free()
  if volume_figures(triangles(obj))[0] < 0.0:
    obj.data.flip_normals()
  return obj


def revolve(name: str, profile: Profile, look: str, turns: int = 120
            ) -> bpy.types.Object:
  """A closed profile of (y along the axle, radius) spun round the axle."""
  count = len(profile)
  verts = []
  for y, r in profile:
    for k in range(turns):
      a = 2.0 * math.pi * k / turns
      verts.append((-r * math.sin(a), y, r * math.cos(a)))
  faces = []
  for q in range(count):
    n = (q + 1) % count
    for k in range(turns):
      j = (k + 1) % turns
      faces.append((q * turns + k, q * turns + j, n * turns + j,
                    n * turns + k))
  return _outward(_object(name, verts, faces, look))


def rod(name: str, a: np.ndarray, b: np.ndarray, radius: float, look: str,
        sides: int = 12) -> bpy.types.Object:
  """A solid round bar from a to b."""
  way = (b - a) / np.linalg.norm(b - a)
  first = np.cross(way, (0.0, 1.0, 0.0))
  if np.linalg.norm(first) < 0.1:
    first = np.cross(way, (1.0, 0.0, 0.0))
  first /= np.linalg.norm(first)
  second = np.cross(way, first)
  ring = [first * math.cos(t) + second * math.sin(t)
          for t in (2.0 * math.pi * k / sides for k in range(sides))]
  verts = [end + radius * r for end in (a, b) for r in ring]
  faces = [(k, (k + 1) % sides, sides + (k + 1) % sides, sides + k)
           for k in range(sides)]
  faces.append(tuple(reversed(range(sides))))
  faces.append(tuple(range(sides, 2 * sides)))
  return _outward(_object(name, verts, faces, look))


# ------------------------------------------------------------------ rim
def rim_surface(p: Dict) -> Profile:
  """
  The rim's tyre side, inboard flange to outboard: (y, radius). A well
  base with 5 degree bead seats and J shaped flanges.
  """
  bead, wide = p["bead_radius"], p["rim_width"] / 2.0
  well = bead - p["well_depth"]
  seat = 0.018
  drop = seat * math.tan(math.radians(5.0))
  top = bead + p["flange_height"]
  half = [
    (0.0, well), (0.016, well), (0.022, well + 0.001),
    (wide - seat - 0.006, bead - drop - 0.001),
    # the hump that keeps a bead on its seat
    (wide - seat - 0.003, bead - drop + 0.0012),
    (wide - seat, bead - drop), (wide, bead),
    (wide + 0.0008, bead + 0.006), (wide + 0.0008, top - 0.006),
    (wide + 0.0030, top - 0.0015), (wide + 0.0070, top),
    (wide + 0.0110, top - 0.0020)]
  return [(-y, r) for y, r in reversed(half[1:])] + half


def _offset(path: Profile, far: float) -> Profile:
  """The path moved far to the right of its direction of travel."""
  pts = np.array(path, dtype=float)
  steps = pts[1:] - pts[:-1]
  steps /= np.linalg.norm(steps, axis=1)[:, None]
  normals = np.stack((steps[:, 1], -steps[:, 0]), axis=1)
  out = [pts[0] + normals[0] * far]
  for i in range(1, len(pts) - 1):
    mid = normals[i - 1] + normals[i]
    mid /= np.linalg.norm(mid)
    out.append(pts[i] + mid * far / max(mid @ normals[i], 0.5))
  out.append(pts[-1] + normals[-1] * far)
  return [(float(a), float(b)) for a, b in out]


def rim_profile(p: Dict) -> Profile:
  """The rim's closed section."""
  surface = rim_surface(p)
  return surface + list(reversed(_offset(surface, p["rim_wall"])))


# ----------------------------------------------------------------- tyre
def _smooth(points: Profile, each: int) -> Profile:
  """A Catmull Rom curve through the points."""
  pts = [np.array(q) for q in points]
  ends = [2 * pts[0] - pts[1]] + pts + [2 * pts[-1] - pts[-2]]
  out = []
  for i in range(len(pts) - 1):
    a, b, c, d = ends[i:i + 4]
    for t in np.linspace(0.0, 1.0, each, endpoint=False):
      q = 0.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t
                 + (3 * b - a - 3 * c + d) * t ** 3)
      out.append((float(q[0]), float(q[1])))
  out.append((float(pts[-1][0]), float(pts[-1][1])))
  return out


def tyre_sidewall(p: Dict) -> Profile:
  """
  The outer skin of the outboard half, from the bead's heel to the crown,
  without the tread cut into it: (y, radius). A round shouldered cross ply
  with its widest point a little under half way up the sidewall.
  """
  big, half = p["tyre_radius"], p["tyre_width"] / 2.0
  bead, rim = p["bead_radius"], p["rim_width"] / 2.0
  top = bead + p["flange_height"]
  high = big - bead
  return _smooth([
    (rim, bead), (rim, bead + 0.007), (rim + 0.0005, top - 0.006),
    (rim + 0.006, top + 0.003), (0.5 * (rim + half) + 0.004,
                                 bead + 0.30 * high),
    (half, bead + 0.47 * high), (half - 0.004, bead + 0.64 * high),
    (half * 0.86, big - 0.030), (half * 0.74, big - 0.014),
    (half * 0.55, big - 0.0050), (half * 0.30, big - 0.0013),
    (0.0, big)], 8)


def _crown_radius(side: Profile, y: float) -> float:
  """The skin's radius at y across the tread."""
  for (y0, r0), (y1, r1) in zip(side, side[1:]):
    if y1 <= y <= y0 and r0 >= side[-1][1] - 0.05:
      return r0 + (r1 - r0) * (y0 - y) / max(y0 - y1, 1.0e-12)
  raise ValueError(f"no tread at y {y}")


def groove_places(p: Dict) -> List[float]:
  """
  Where across the tread the four circumferential grooves run. A rib is
  left down the middle, whose face is the tyre's full radius.
  """
  w = p["tyre_width"]
  return [-0.205 * w, -0.075 * w, 0.075 * w, 0.205 * w]


def tread_half_width(p: Dict) -> float:
  """How far each side of the middle the tread pattern reaches."""
  return 0.335 * p["tyre_width"]


def _outer_skin(p: Dict) -> List[Tuple[float, float, float]]:
  """
  The whole outer skin, inboard bead heel to outboard, with the grooves
  cut: (y, radius, how much of a sipe's depth to cut there).
  """
  side = tyre_sidewall(p)
  edge = tread_half_width(p)
  half_groove = p["groove_width"] / 2.0
  deep = p["groove_depth"]
  grooves = groove_places(p)
  wanted = []
  for y, r in side:
    if y > edge + 0.002:
      wanted.append((y, r, 0.0))
  across = set(np.round(np.linspace(0.0, edge, 24), 6).tolist())
  across |= {round(edge, 6)}
  for g in grooves:
    if g >= 0.0:
      for d in (-half_groove - 0.0006, -half_groove + 0.0006, 0.0,
                half_groove - 0.0006, half_groove + 0.0006):
        if 0.0 <= g + d <= edge:
          across.add(round(g + d, 6))
  right = []
  for y in sorted(across, reverse=True):
    r = _crown_radius(side, y)
    miss = min(abs(y - abs(g)) for g in grooves)
    if miss < half_groove - 0.0001:
      right.append((y, r - deep, 0.0))
    else:
      right.append((y, r, 1.0 if y < edge - 0.0005 else 0.0))
  half = wanted + right
  # half runs from the outboard bead heel to the crown
  inboard = [(-y, r, s) for y, r, s in half]
  return inboard + list(reversed(half[:-1]))


def _casing(p: Dict) -> Profile:
  """
  The inside of the tyre, outboard bead toe to inboard: the skin moved
  inward by the casing's thickness there.
  """
  side = tyre_sidewall(p)
  rim = p["rim_width"] / 2.0
  bead = p["bead_radius"]
  smooth = np.array(side)
  steps = np.gradient(smooth, axis=0)
  steps /= np.linalg.norm(steps, axis=1)[:, None]
  # the way into the tyre, to the left of the way from bead to crown
  inward = np.stack((-steps[:, 1], steps[:, 0]), axis=1)
  high = p["tyre_radius"] - bead
  half = []
  for (y, r), n in zip(side, inward):
    up = (r - bead) / high
    thick = float(np.interp(up, (0.0, 0.10, 0.28, 0.68, 0.86, 1.0),
                            (0.016, 0.012, 0.0070, 0.0075, 0.0150,
                             0.0170)))
    q = np.array((y, r)) + n * thick
    half.append((float(q[0]), float(q[1])))
  seat = 0.018
  toe = (rim - seat, bead - seat * math.tan(math.radians(5.0)))
  keep = [q for q in half if q[1] > bead + 0.012 and q[0] >= 0.0]
  right = [toe, (rim - seat + 0.002, bead + 0.006)] + keep
  if right[-1][0] > 1.0e-4:
    right.append((0.0, right[-1][1]))
  else:
    right[-1] = (0.0, right[-1][1])
  return right + [(-y, r) for y, r in reversed(right[:-1])]


def tyre(p: Dict) -> bpy.types.Object:
  """
  The casing and tread: grooves round it, and across the ribs sipes that
  rake back from the middle.
  """
  skin = _outer_skin(p)
  # the casing runs from the outboard bead toe round to the inboard one,
  # so the section closes: heel to heel outside, toe to toe back inside
  inside = _casing(p)
  section = skin + [(y, r, 0.0) for y, r in inside]
  sipes = p["sipes"]
  pitch = 2.0 * math.pi / sipes
  share = p["sipe_width"] / (p["tyre_radius"] * pitch)
  soft = 0.0004 / (p["tyre_radius"] * pitch)
  places = [(0.0, 0.0), (soft, 1.0), (share, 1.0), (share + soft, 0.0),
            (0.36, 0.0), (0.68, 0.0)]
  turns = sipes * len(places)
  verts = []
  for y, r, cut in section:
    rake = 0.55 * abs(y) / p["tyre_radius"]
    for k in range(sipes):
      for u, down in places:
        a = (k + u) * pitch + rake
        radius = r - down * cut * p["sipe_depth"]
        verts.append((-radius * math.sin(a), y, radius * math.cos(a)))
  count = len(section)
  faces = []
  for q in range(count):
    n = (q + 1) % count
    for k in range(turns):
      j = (k + 1) % turns
      faces.append((q * turns + k, q * turns + j, n * turns + j,
                    n * turns + k))
  return _outward(_object("tyre", verts, faces, "rubber"))


def tube_loops(p: Dict) -> Tuple[Profile, Profile]:
  """
  The inner tube's section, 1.5 mm of rubber lying within the casing and
  over the nipples' heads: its outer loop and its inner one.
  """
  rim = rim_surface(p)
  # (raised clear of the nipples' heads, which lean with their spokes; a
  # real wheel has a tape over them, not modelled)
  floor = [(y, r + 0.0056) for y, r in rim
           if abs(y) <= p["rim_width"] / 2.0 - 0.019]
  top = [(y, r) for y, r in _casing(p)
         if abs(y) <= p["tyre_width"] and r > p["bead_radius"] + 0.007]
  skin = top + floor
  ring = np.array(skin)
  middle = ring.mean(axis=0)
  inner = []
  for q in ring:
    way = middle - q
    inner.append(tuple(q + way / np.linalg.norm(way) * 0.0015))
  return skin, [(float(a), float(b)) for a, b in inner]


def inner_tube(p: Dict) -> bpy.types.Object:
  """The tube a laced rim needs."""
  skin, inner = tube_loops(p)
  verts, turns = [], 120
  both = [skin, inner]
  count = len(skin)
  for path in both:
    for y, r in path:
      for k in range(turns):
        a = 2.0 * math.pi * k / turns
        verts.append((-r * math.sin(a), y, r * math.cos(a)))
  faces = []
  for layer in (0, 1):
    for q in range(count):
      n = (q + 1) % count
      for k in range(turns):
        j = (k + 1) % turns
        base = layer * count * turns
        faces.append((base + q * turns + k, base + q * turns + j,
                      base + n * turns + j, base + n * turns + k))
  made = _object("inner_tube", verts, faces, "tube")
  work = bmesh.new()
  work.from_mesh(made.data)
  bmesh.ops.recalc_face_normals(work, faces=work.faces)
  # the inner skin faces into the air within: turned the other way
  work.faces.ensure_lookup_table()
  half = count * turns
  outer_sum = sum(f.calc_center_median().dot(f.normal) * f.calc_area()
                  for f in work.faces[:half])
  inner_sum = sum(f.calc_center_median().dot(f.normal) * f.calc_area()
                  for f in work.faces[half:])
  if outer_sum < 0.0:
    bmesh.ops.reverse_faces(work, faces=work.faces[:half])
  if inner_sum * (1.0 if outer_sum >= 0.0 else 1.0) > 0.0:
    bmesh.ops.reverse_faces(work, faces=work.faces[half:])
  work.to_mesh(made.data)
  work.free()
  if volume_figures(triangles(made))[0] < 0.0:
    raise ValueError("the inner tube is inside out")
  return made


# ------------------------------------------------------------ hub shell
def hub_profile(p: Dict) -> Profile:
  """
  The shell's closed section: the 10 mm face that bolts to the hub, out to
  the inner spoke flange, a cone out to the outer spoke flange, and open
  within, so that a socket reaches the wheel nuts from in front.
  """
  face = p["face"]
  outer = p["outer_flange"]
  # the inner flange's two faces
  low = face + p["inner_flange"] - 0.005
  high = low + 0.010
  return [
    (face, p["bore"]), (face + 0.008, p["bore"]),
    # the inside, stepping out clear of the nuts' sockets
    (face + 0.008, 0.0665), (face + 0.012, 0.0680),
    (outer - 0.005, 0.0645), (outer + 0.005, 0.0645),
    # the outer spoke flange
    (outer + 0.005, 0.0775), (outer - 0.005, 0.0775),
    (outer - 0.005, 0.0715),
    # the cone's skin, down to the inner flange
    (high + 0.004, 0.0760),
    (high, 0.0905), (low, 0.0905),
    (low, 0.0720), (face, 0.0690),
  ]


def hub_shell(p: Dict, turns: int = 180, sides: int = 32
              ) -> bpy.types.Object:
  """The shell with its stud holes drawn."""
  shell = revolve("hub_shell", hub_profile(p), "hub", turns)
  drills = []
  for k in range(p["studs"]):
    a = p["stud_phase"] + 2.0 * math.pi * k / p["studs"]
    at = np.array((p["stud_circle"] * math.cos(a), 0.0,
                   p["stud_circle"] * math.sin(a)))
    drill = rod("drill", at + (0.0, p["face"] - 0.01, 0.0),
                at + (0.0, p["face"] + 0.013, 0.0), p["stud_hole"], "hub",
                sides)
    drills.append(drill)
    cut = shell.modifiers.new(f"hole{k}", "BOOLEAN")
    cut.operation = "DIFFERENCE"
    cut.solver = "EXACT"
    cut.object = drill
  ready = shell.evaluated_get(bpy.context.evaluated_depsgraph_get())
  mesh = bpy.data.meshes.new_from_object(ready)
  shell.modifiers.clear()
  shell.data = mesh
  for drill in drills:
    bpy.data.objects.remove(drill, do_unlink=True)
  return _outward(shell)


# ---------------------------------------------------------------- spokes
def lacing(p: Dict) -> List[Dict[str, object]]:
  """
  Every spoke as its two ends. Half go to each of the shell's flanges; on
  each flange they alternate leading and trailing, each crossing others of
  its own flange, and each flange's two ways leave from its two faces.
  The rim's holes alternate between the flanges, in four rows.
  """
  total = p["spokes"]
  if total % 4:
    raise ValueError("a wheel laced this way needs a fourfold spoke count")
  per = total // 2
  step = 2.0 * math.pi / per
  well_wall = p["bead_radius"] - p["well_depth"] - p["rim_wall"] / 2.0
  flanges = (
    # name, y, radius at the holes, phase, the rim rows of its two ways
    ("inner", p["face"] + p["inner_flange"], 0.0850, 0.0,
     (-0.0040, -0.0120)),
    ("outer", p["outer_flange"], 0.0730, step / 2.0, (0.0120, 0.0040)),
  )
  out = []
  for name, y, radius, phase, rows in flanges:
    for i in range(per):
      lead = i % 2 == 0
      at = phase + i * step
      to = at + (1 if lead else -1) * p["cross"] * step
      y_hub = y + (0.0027 if lead else -0.0027)
      y_rim = rows[0] if lead else rows[1]
      hub = np.array((-radius * math.sin(at), y_hub, radius * math.cos(at)))
      rim = np.array((-well_wall * math.sin(to), y_rim,
                      well_wall * math.cos(to)))
      out.append({"name": f"{name}_{i:02d}", "hub": hub, "rim": rim,
                  "flange": name, "lead": lead})
  return out


def spokes(p: Dict) -> List[bpy.types.Object]:
  """Each spoke, and its nipple through the rim's well."""
  out = []
  for s in lacing(p):
    hub, rim = s["hub"], s["rim"]
    way = (rim - hub) / np.linalg.norm(rim - hub)
    out.append(rod("spoke_" + s["name"], hub, rim, p["spoke_radius"],
                   "spoke", 10))
    out.append(rod("nipple_" + s["name"], rim - way * 0.0115,
                   rim + way * 0.0022, 0.0034, "nipple", 10))
    out.append(rod("head_" + s["name"], rim + way * 0.0018,
                   rim + way * 0.0036, 0.0046, "nipple", 12))
  return out


# ------------------------------------------------------------ decoration
def _side_y(p: Dict, radius: float) -> float:
  """How far out the sidewall's skin is at a radius."""
  side = tyre_sidewall(p)
  for (y0, r0), (y1, r1) in zip(side, side[1:]):
    if r0 <= radius <= r1:
      return y0 + (y1 - y0) * (radius - r0) / max(r1 - r0, 1.0e-12)
  raise ValueError(f"no sidewall at radius {radius}")


def _wrap(p: Dict, flat: Sequence, angle: float, radius: float,
          face: float, lift: float) -> List[Tuple[float, float, float]]:
  """
  Flat lettering (u along, v up, metres) bent onto a sidewall: centred at
  angle round from the top, its base on radius, up pointing outward, so it
  reads from that side. face is +1 for the outboard wall.
  """
  out = []
  for u, v in flat:
    a = angle + u / (radius + 0.4 * abs(v))
    r = radius + v
    y = _side_y(p, r) + lift
    out.append((-face * r * math.sin(a), face * y, r * math.cos(a)))
  return out


def _glyphs(words: str, size: float, bold: float) -> Tuple[list, list]:
  """Blender's own font as a flat mesh, finely cut so that it bends."""
  curve = bpy.data.curves.new("words", "FONT")
  curve.body = words
  curve.size = size
  curve.align_x = "CENTER"
  curve.offset = bold
  curve.resolution_u = 4
  holder = bpy.data.objects.new("words", curve)
  bpy.context.collection.objects.link(holder)
  ready = holder.evaluated_get(bpy.context.evaluated_depsgraph_get())
  mesh = bpy.data.meshes.new_from_object(ready)
  work = bmesh.new()
  work.from_mesh(mesh)
  bmesh.ops.triangulate(work, faces=work.faces)
  for _ in range(6):
    long = [e for e in work.edges if e.calc_length() > 0.0040]
    if not long:
      break
    bmesh.ops.subdivide_edges(work, edges=long, cuts=1)
    bmesh.ops.triangulate(work, faces=work.faces)
  work.verts.ensure_lookup_table()
  work.verts.index_update()
  verts = [(v.co.x, v.co.y) for v in work.verts]
  faces = [[v.index for v in f.verts] for f in work.faces]
  work.free()
  bpy.data.objects.remove(holder, do_unlink=True)
  return verts, faces


def _shape(outline: Sequence[Tuple[float, float]]) -> Tuple[list, list]:
  """A filled flat outline, finely cut."""
  made = tessellate_polygon([[Vector((u, v, 0.0)) for u, v in outline]])
  work = bmesh.new()
  seen = [work.verts.new((u, v, 0.0)) for u, v in outline]
  for tri in made:
    work.faces.new([seen[i] for i in tri])
  for _ in range(5):
    long = [e for e in work.edges if e.calc_length() > 0.0030]
    if not long:
      break
    bmesh.ops.subdivide_edges(work, edges=long, cuts=1)
    bmesh.ops.triangulate(work, faces=work.faces)
  work.verts.index_update()
  verts = [(v.co.x, v.co.y) for v in work.verts]
  faces = [[v.index for v in f.verts] for f in work.faces]
  work.free()
  return verts, faces


def _logo(high: float) -> List[Tuple[str, list]]:
  """A little souffle: the fluted dish and its risen top."""
  w = high * 1.05
  dish = [(-0.40 * w, 0.0), (0.40 * w, 0.0), (0.48 * w, 0.46 * high),
          (-0.48 * w, 0.46 * high)]
  puff = [(-0.46 * w, 0.52 * high)]
  for k in range(0, 19):
    t = math.pi * (1.0 - k / 18.0)
    bump = 1.0 + 0.07 * abs(math.sin(3.0 * t))
    puff.append((0.50 * w * math.cos(t) * bump,
                 0.62 * high + 0.40 * high * math.sin(t) * bump))
  puff.append((0.46 * w, 0.52 * high))
  out = [("paint_cream", dish), ("paint_gold", puff)]
  for k in (-0.24, 0.0, 0.24):
    out.append(("paint_gold", [
      (k * w - 0.03 * w, 0.06 * high), (k * w + 0.03 * w, 0.06 * high),
      (k * w * 1.15 + 0.03 * w, 0.40 * high),
      (k * w * 1.15 - 0.03 * w, 0.40 * high)]))
  return out


def decoration(p: Dict) -> List[bpy.types.Object]:
  """
  Paint on both sidewalls: the maker's name twice with its little souffle,
  the model and its boast between, and a gold line round. It weighs
  nothing here.
  """
  top = p["bead_radius"] + p["flange_height"]
  shoulder = p["tyre_radius"] - 0.036
  band = shoulder - top - 0.008
  big = min(0.40 * band, 0.026)
  small = 0.38 * big
  base = top + 0.008 + 0.38 * (band - big)
  out = []
  for face, tag in ((1.0, "out"), (-1.0, "in")):
    pieces: Dict[str, Tuple[list, list]] = {}

    def add(look: str, flat: tuple, angle: float, radius: float,
            lift: float) -> None:
      verts, faces = flat
      held = pieces.setdefault(look, ([], []))
      start = len(held[0])
      held[0].extend(_wrap(p, verts, angle, radius, face, lift))
      held[1].extend([[start + i for i in f] for f in faces])

    verts, faces = _glyphs("SOUFFLÉ", big * 1.30, big * 0.022)
    wide = max(v[0] for v in verts) - min(v[0] for v in verts)
    mark = _logo(big * 1.05)
    for turn in (0.0, math.pi):
      shift = 0.62 * big / base
      add("paint_white", (verts, faces), turn + shift, base, 0.0006)
      beside = turn + shift - (wide / 2.0 + 0.82 * big) / base
      for k, (look, outline) in enumerate(mark):
        flat = _shape(outline)
        add(look, flat, beside, base - 0.04 * big,
            0.0006 + 0.0001 * (k > 1))
    for turn, words, look in (
        (0.5 * math.pi, "MERINGUE RS", "paint_white"),
        (1.5 * math.pi, "SUPER FLUFFY", "paint_gold")):
      add(look, _glyphs(words, small * 1.45, small * 0.025), turn,
          base + 0.50 * big, 0.0006)
      size = p["marked"] + "   CROSS PLY"
      add("paint_white", _glyphs(size, small * 0.80, 0.0), turn,
          base - 0.04 * big, 0.0006)
    for look, (verts3, faces3) in pieces.items():
      out.append(_object(f"decor_{tag}_{look}", verts3, faces3, look))
    # the gold line, just above the lettering
    line = min(base + big * 1.18, shoulder - 0.001)
    strip = [(face * (_side_y(p, r) + 0.0005), r)
             for r in np.linspace(line, line + 0.0028, 5)]
    turns = 240
    ring = []
    for y, r in strip:
      for k in range(turns):
        a = 2.0 * math.pi * k / turns
        ring.append((-r * math.sin(a), y, r * math.cos(a)))
    quads = [(q * turns + k, q * turns + (k + 1) % turns,
              (q + 1) * turns + (k + 1) % turns, (q + 1) * turns + k)
             for q in range(len(strip) - 1) for k in range(turns)]
    out.append(_object(f"decor_{tag}_line", ring, quads, "paint_gold"))
  return out


# ------------------------------------------------------------- game mesh
# A light wheel for the game: the same outline, with the tread and the
# lettering in two textures. Its mass figures are the full wheel's.
GAME_TURNS = {"tyre": 180, "rim": 120, "hub": 72, "spoke": 6}
TEXTURE = (4096, 1024)
RUBBER_COLOUR = LOOKS["rubber"][0]


def game_half(p: Dict) -> Profile:
  """
  The outboard half of the smooth outline, bead heel to crown, thinned,
  keeping its widest point and its crown.
  """
  side = tyre_sidewall(p)
  widest = int(np.argmax([y for y, _ in side]))
  keep = sorted(set(range(0, len(side), 3)) | {widest, len(side) - 1})
  return [side[i] for i in keep]


def _arc(path: Profile) -> np.ndarray:
  steps = np.hypot(*np.diff(np.array(path), axis=0).T)
  return np.concatenate(((0.0,), np.cumsum(steps)))


def _skin_loop(half: Profile) -> Profile:
  """From the inboard bead heel over the crown to the outboard one."""
  inboard = [(-y, r) for y, r in half]
  return inboard + list(reversed(half[:-1]))


def _srgb(linear: np.ndarray) -> np.ndarray:
  linear = np.clip(linear, 0.0, 1.0)
  return np.where(linear <= 0.0031308, 12.92 * linear,
                  1.055 * linear ** (1.0 / 2.4) - 0.055)


def tread_depth(p: Dict, angle: np.ndarray, y: np.ndarray) -> np.ndarray:
  """
  How deep the full tyre is cut at an angle round it and a place across,
  by the very rules its mesh is made from, with the walls sloped 0.6 mm.
  """
  slope = 0.0006
  edge, half = tread_half_width(p), p["groove_width"] / 2.0
  miss = np.min([np.abs(y - g) for g in groove_places(p)], axis=0)
  groove = np.clip((half - miss) / slope + 0.5, 0.0, 1.0)
  pitch = 2.0 * math.pi / p["sipes"]
  along = angle - 0.55 * np.abs(y) / p["tyre_radius"]
  into = np.mod(along, pitch) * p["tyre_radius"]
  wide = p["sipe_width"]
  sipe = np.clip(np.minimum(into, wide - into) / 0.0004 + 0.5, 0.0, 1.0)
  sipe = np.where(into <= wide, sipe, 0.0)
  inside = np.abs(y) < edge - 0.0005
  return np.where(inside, np.maximum(groove * p["groove_depth"],
                                     sipe * p["sipe_depth"]), 0.0)


def _paint(image: np.ndarray, corners: np.ndarray,
           colour: np.ndarray) -> None:
  """Fill a triangle given in picture points, wrapping round across."""
  high, wide = image.shape[:2]
  pts = corners.copy()
  if np.ptp(pts[:, 0]) > wide / 2:
    pts[pts[:, 0] < wide / 2, 0] += wide
  low = np.floor(pts.min(axis=0)).astype(int)
  top = np.ceil(pts.max(axis=0)).astype(int) + 1
  xs, ys = np.meshgrid(np.arange(low[0], top[0]) + 0.5,
                       np.arange(max(low[1], 0), min(top[1], high)) + 0.5)
  a, b, c = pts
  den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
  if abs(den) < 1.0e-12 or not xs.size:
    return
  u = ((b[1] - c[1]) * (xs - c[0]) + (c[0] - b[0]) * (ys - c[1])) / den
  v = ((c[1] - a[1]) * (xs - c[0]) + (a[0] - c[0]) * (ys - c[1])) / den
  held = (u >= -1.0e-6) & (v >= -1.0e-6) & (u + v <= 1.0 + 1.0e-6)
  image[(ys[held]).astype(int), np.mod(xs[held].astype(int), wide)] = colour


def textures(p: Dict, paint: Sequence[bpy.types.Object]
             ) -> Tuple[bpy.types.Image, bpy.types.Image]:
  """
  The tyre's colour and its normal map, over (round, across). paint is the
  full wheel's sidewall lettering, laid down from its own triangles.
  """
  wide, high = TEXTURE
  half = game_half(p)
  loop = _skin_loop(half)
  along = _arc(loop)
  whole = along[-1]
  v = (np.arange(high) + 0.5) / high * whole
  y = np.interp(v, along, [q[0] for q in loop])
  r = np.interp(v, along, [q[1] for q in loop])
  angle = (np.arange(wide) + 0.5) / wide * 2.0 * math.pi
  deep = tread_depth(p, angle[None, :], y[:, None])
  # the slopes, in metres a metre, round and across
  round_ = (np.roll(deep, -1, 1) - np.roll(deep, 1, 1)) / (
    2.0 * (2.0 * math.pi / wide) * r[:, None])
  across = np.gradient(deep, axis=0) / (whole / high)
  # a normal map says which way a surface faces; depth falls as it rises
  normal = np.stack((np.clip(round_, -2.5, 2.5),
                     np.clip(across, -2.5, 2.5),
                     np.ones_like(deep)), axis=2)
  normal /= np.linalg.norm(normal, axis=2)[:, :, None]
  fine = 2
  colour = np.empty((high * fine, wide * fine, 3))
  colour[:] = RUBBER_COLOUR
  shade = 1.0 - 0.65 * np.clip(deep / p["groove_depth"], 0.0, 1.0)
  colour *= np.repeat(np.repeat(shade, fine, 0), fine, 1)[:, :, None]
  rim_to_crown = _arc(half)
  radii = [q[1] for q in half]
  # cream under white under gold: the dish's gold flutes lie on its cream
  layers = ("paint_cream", "paint_white", "paint_gold")
  for part in sorted(paint, key=lambda o: layers.index(
      o.data.materials[0].name.replace("wheel_", ""))):
    look = part.data.materials[0].name.replace("wheel_", "")
    tone = np.array(LOOKS[look][0])
    for tri in triangles(part):
      turn = np.mod(np.arctan2(-tri[:, 0], tri[:, 2]), 2.0 * math.pi)
      far = np.hypot(tri[:, 0], tri[:, 2])
      from_bead = np.interp(far, radii, rim_to_crown)
      outer = tri[:, 1].mean() > 0.0
      place = whole - from_bead if outer else from_bead
      corners = np.stack((turn / (2.0 * math.pi) * wide * fine,
                          place / whole * high * fine), axis=1)
      _paint(colour, corners, tone)
  colour = colour.reshape(high, fine, wide, fine, 3).mean(axis=(1, 3))

  def picture(name: str, rgb: np.ndarray, data: bool) -> bpy.types.Image:
    made = bpy.data.images.new(name, wide, high, alpha=False,
                               is_data=data)
    rgba = np.ones((high, wide, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb
    made.pixels.foreach_set(rgba.ravel())
    made.pack()
    return made

  return (picture(f"tyre_{p['name']}_colour", _srgb(colour), False),
          picture(f"tyre_{p['name']}_normal", normal * 0.5 + 0.5, True))


def _tyre_material(name: str, colour: bpy.types.Image,
                   normal: bpy.types.Image) -> bpy.types.Material:
  made = bpy.data.materials.new(name)
  made.use_nodes = True
  nodes, links = made.node_tree.nodes, made.node_tree.links
  bsdf = nodes["Principled BSDF"]
  bsdf.inputs["Roughness"].default_value = LOOKS["rubber"][2]
  skin = nodes.new("ShaderNodeTexImage")
  skin.image = colour
  links.new(skin.outputs["Color"], bsdf.inputs["Base Color"])
  bumps = nodes.new("ShaderNodeTexImage")
  bumps.image = normal
  turn = nodes.new("ShaderNodeNormalMap")
  links.new(bumps.outputs["Color"], turn.inputs["Color"])
  links.new(turn.outputs["Normal"], bsdf.inputs["Normal"])
  return made


def game_tyre(p: Dict, material_: bpy.types.Material) -> bpy.types.Object:
  """The smooth outline, bead to bead, with its place in the textures."""
  loop = _skin_loop(game_half(p))
  along = _arc(loop)
  turns = GAME_TURNS["tyre"]
  verts = [(-r * math.sin(2.0 * math.pi * k / turns), y,
            r * math.cos(2.0 * math.pi * k / turns))
           for y, r in loop for k in range(turns)]
  faces, places = [], []
  for q in range(len(loop) - 1):
    for k in range(turns):
      j = (k + 1) % turns
      faces.append((q * turns + k, (q + 1) * turns + k,
                    (q + 1) * turns + j, q * turns + j))
      u0, u1 = k / turns, (k + 1) / turns
      v0, v1 = along[q] / along[-1], along[q + 1] / along[-1]
      places.append(((u0, v0), (u0, v1), (u1, v1), (u1, v0)))
  mesh = bpy.data.meshes.new("tyre_game")
  mesh.from_pydata(verts, [], faces)
  layer = mesh.uv_layers.new(name="UVMap")
  flat = [c for four in places for uv in four for c in uv]
  layer.data.foreach_set("uv", flat)
  mesh.materials.append(material_)
  for face in mesh.polygons:
    face.use_smooth = True
  if mesh.polygons[0].normal.dot(Vector(verts[faces[0][0]])) < 0.0:
    mesh.flip_normals()
  made = bpy.data.objects.new("tyre_game", mesh)
  bpy.context.collection.objects.link(made)
  return made


def _joined(name: str, parts: List[bpy.types.Object]) -> bpy.types.Object:
  """Many small parts of one look as one object, to be drawn at once."""
  verts, faces = [], []
  for part in parts:
    base = len(verts)
    verts += [tuple(v.co) for v in part.data.vertices]
    faces += [[base + i for i in f.vertices] for f in part.data.polygons]
  look = parts[0].data.materials[0].name.replace("wheel_", "")
  for part in parts:
    bpy.data.objects.remove(part, do_unlink=True)
  return _object(name, verts, faces, look)


def game_parts(p: Dict) -> List[bpy.types.Object]:
  """The light wheel's parts. No tube: nothing of it is ever seen."""
  paint = decoration(p)
  colour, normal = textures(p, paint)
  for part in paint:
    bpy.data.objects.remove(part, do_unlink=True)
  rubber = _tyre_material(f"wheel_tyre_{p['name']}", colour, normal)
  rim = revolve("rim_game", rim_profile(p), "alloy", GAME_TURNS["rim"])
  shell = hub_shell(p, GAME_TURNS["hub"], 16)
  shell.name = "hub_shell_game"
  bars, nipples = [], []
  for s in lacing(p):
    way = (s["rim"] - s["hub"]) / np.linalg.norm(s["rim"] - s["hub"])
    bars.append(rod("s", s["hub"], s["rim"], p["spoke_radius"], "spoke",
                    GAME_TURNS["spoke"]))
    nipples.append(rod("n", s["rim"] - way * 0.0115,
                       s["rim"] + way * 0.0022, 0.0036, "nipple",
                       GAME_TURNS["spoke"]))
  return [game_tyre(p, rubber), rim, shell,
          _joined("spokes_game", bars), _joined("nipples_game", nipples)]


# ----------------------------------------------------------------- whole
DENSITY = (("tyre", TYRE_RUBBER), ("inner_tube", TUBE_RUBBER),
           ("rim", ALLOY), ("hub_shell", ALLOY), ("spoke_", STEEL),
           ("nipple_", STEEL), ("head_", STEEL), ("decor_", 0.0))


def density_of(name: str) -> float:
  """The density a part is weighed at, from its name."""
  for start, value in DENSITY:
    if name.startswith(start):
      return value
  raise ValueError(f"no density for {name}")


def mass_figures(parts: Sequence[bpy.types.Object]) -> Dict[str, object]:
  """
  The mass, centre, and inertia about that centre of the parts, kg and
  kg m^2: spin about the axle (Y), tilt about the two axes square to it.
  """
  mass = 0.0
  first = np.zeros(3)
  second = np.zeros((3, 3))
  groups: Dict[str, float] = {}
  for part in parts:
    base = part.name.split(".")[0]
    density = density_of(base)
    if density == 0.0:
      continue
    vol, one, two = volume_figures(triangles(part))
    mass += density * vol
    first += density * one
    second += density * two
    group = ("spokes and nipples" if base.startswith(("spoke_", "nipple_",
                                                      "head_")) else base)
    groups[group] = groups.get(group, 0.0) + density * vol
  centre = first / mass
  second = second - mass * np.outer(centre, centre)
  inertia = np.trace(second) * np.eye(3) - second
  return {"mass": float(mass), "centre": centre,
          "spin": float(inertia[1, 1]),
          "tilt": (float(inertia[0, 0]), float(inertia[2, 2])),
          "parts": groups}


def make_wheel(params: Optional[Dict] = None, side: str = "left",
               decorated: bool = True, detail: str = "full"
               ) -> bpy.types.Object:
  """
  The wheel as an empty with its parts as children. detail "game" gives the
  light mesh, with the full wheel's mass figures.
  """
  p = dict(params if params is not None else FRONT)
  if side not in ("left", "right"):
    raise ValueError(f"side is left or right, not {side!r}")
  if detail not in ("full", "game"):
    raise ValueError(f"detail is full or game, not {detail!r}")
  parts = [tyre(p), inner_tube(p),
           revolve("rim", rim_profile(p), "alloy", 180), hub_shell(p)]
  parts += spokes(p)
  figures = mass_figures(parts)
  if detail == "game":
    # weighed from the full parts, which then make way for the light ones
    for part in parts:
      bpy.data.objects.remove(part, do_unlink=True)
    parts = game_parts(p)
  elif decorated:
    parts += decoration(p)
  name = f"wheel_{p['name']}_{side}" + ("_game" if detail == "game" else "")
  holder = bpy.data.objects.new(name, None)
  bpy.context.collection.objects.link(holder)
  for part in parts:
    part.parent = holder
  if side == "right":
    holder.rotation_euler = (0.0, 0.0, math.pi)
  holder["mass_kg"] = figures["mass"]
  holder["spin_inertia_kg_m2"] = figures["spin"]
  holder["tilt_inertia_kg_m2"] = sum(figures["tilt"]) / 2.0
  holder["outer_radius_m"] = p["tyre_radius"]
  return holder
