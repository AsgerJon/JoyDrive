"""
Build both wheels, check them, report their masses, export a .glb of each
and picture them. Run:
  blender -b --factory-startup --python-exit-code 1 \\
    -P build_wheels.py -- OUTDIR [--stills]
Exits non zero if a check misses.
"""
from __future__ import annotations

import math
import os
import sys
from typing import Dict, List

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True

import bpy  # noqa: E402  (before mathutils)
from mathutils import Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402
from mathutils.geometry import tessellate_polygon  # noqa: E402

import make_wheel as mw  # noqa: E402

# parts nearer than this touch
TOUCH = 0.00025


def _tree(obj: bpy.types.Object) -> BVHTree:
  mesh = obj.data
  return BVHTree.FromPolygons([v.co for v in mesh.vertices],
                              [list(f.vertices) for f in mesh.polygons])


def _box(obj: bpy.types.Object) -> tuple:
  pts = np.array([v.co for v in obj.data.vertices])
  return pts.min(axis=0), pts.max(axis=0)


def _near(a: tuple, b: tuple) -> bool:
  return bool(np.all(a[0] <= b[1] + TOUCH) and np.all(b[0] <= a[1] + TOUCH))


def _meet(one: bpy.types.Object, two: bpy.types.Object, trees: dict
          ) -> bool:
  if trees[one.name].overlap(trees[two.name]):
    return True
  for mine, other in ((one, two), (two, one)):
    tree = trees[other.name]
    for v in mine.data.vertices:
      hit = tree.find_nearest(v.co, TOUCH)
      if hit[0] is not None:
        return True
  return False


def islands(parts: List[bpy.types.Object]) -> List[List[str]]:
  """The groups of parts that touch one another."""
  trees = {o.name: _tree(o) for o in parts}
  boxes = {o.name: _box(o) for o in parts}
  root = {o.name: o.name for o in parts}

  def find(n: str) -> str:
    while root[n] != n:
      root[n] = root[root[n]]
      n = root[n]
    return n

  for i, one in enumerate(parts):
    for two in parts[i + 1:]:
      if find(one.name) == find(two.name):
        continue
      if _near(boxes[one.name], boxes[two.name]) and _meet(one, two, trees):
        root[find(one.name)] = find(two.name)
  out: Dict[str, list] = {}
  for o in parts:
    out.setdefault(find(o.name), []).append(o.name)
  return sorted(out.values(), key=len, reverse=True)


def inside(tree: BVHTree, point: np.ndarray) -> bool:
  """Whether a point lies within a closed mesh: odd crossings, two ways."""
  votes = 0
  for way in ((0.5773, 0.5779, 0.5768), (-0.21, 0.93, -0.30),
              (0.89, -0.11, 0.44)):
    ray = Vector(way).normalized()
    at, count = Vector(point), 0
    while True:
      hit = tree.ray_cast(at, ray)
      if hit[0] is None:
        break
      count += 1
      at = hit[0] + ray * 1.0e-6
    votes += count % 2
  return votes >= 2


def segment_gap(a: np.ndarray, b: np.ndarray, c: np.ndarray,
                d: np.ndarray) -> float:
  """The least distance between segments ab and cd."""
  u, v, w = b - a, d - c, a - c
  aa, bb, cc, dd, ee = u @ u, u @ v, v @ v, u @ w, v @ w
  den = aa * cc - bb * bb
  s = min(max((bb * ee - cc * dd) / den, 0.0), 1.0) if den > 1e-14 else 0.0
  t = (bb * s + ee) / cc
  if t < 0.0 or t > 1.0:
    t = min(max(t, 0.0), 1.0)
    s = min(max((bb * t - dd) / aa, 0.0), 1.0)
  return float(np.linalg.norm(a + u * s - c - v * t))


def check(p: Dict, wheel: bpy.types.Object) -> List[str]:
  """Every miss, and print what was measured."""
  out = []
  named = {o.name.split(".")[0]: o for o in wheel.children}
  solid = [o for n, o in named.items() if not n.startswith("decor_")]
  groups = islands(solid)
  print(f"  connectivity: {len(solid)} parts in {len(groups)} island(s)")
  if len(groups) != 1:
    out.append(f"loose: {[g[:4] for g in groups[1:5]]}")
  hub, rim = _tree(named["hub_shell"]), _tree(named["rim"])
  laced = mw.lacing(p)
  for s in laced:
    way = (s["rim"] - s["hub"]) / np.linalg.norm(s["rim"] - s["hub"])
    if not inside(hub, s["hub"] + way * 0.0002):
      out.append(f"spoke {s['name']} does not end inside the hub shell")
    if not inside(rim, s["rim"]):
      out.append(f"spoke {s['name']} does not end inside the rim's wall")
  least, pair = 9.0, None
  for i, one in enumerate(laced):
    for two in laced[i + 1:]:
      got = segment_gap(one["hub"], one["rim"], two["hub"], two["rim"])
      got -= 2.0 * p["spoke_radius"]
      if got < least:
        least, pair = got, (one["name"], two["name"])
  print(f"  spokes: {len(laced)}, each in both parts; nearest two "
        f"{1000 * least:.2f} mm apart ({pair[0]}, {pair[1]})")
  if least < 0.0002:
    out.append(f"spokes {pair} run into one another: {1000 * least:.2f} mm")
  tyre = np.array([v.co for v in named["tyre"].data.vertices])
  outer = float(np.hypot(tyre[:, 0], tyre[:, 2]).max())
  wide = float(tyre[:, 1].max() - tyre[:, 1].min())
  print(f"  tyre: outer radius {1000 * outer:.2f} mm (simulation's "
        f"{1000 * p['tyre_radius']:.0f}), section width "
        f"{1000 * wide:.1f} mm")
  if abs(outer - p["tyre_radius"]) > 1.0e-5:
    out.append("the tyre's radius is not the simulation's")
  metal = np.array([v.co for v in named["rim"].data.vertices])
  clear = float(np.hypot(metal[:, 0], metal[:, 2]).min())
  tips = min(float(np.hypot(*(np.array([v.co for v in o.data.vertices])
                              [:, (0, 2)].T)).min())
             for n, o in named.items() if n.startswith("nipple_"))
  print(f"  inside the rim: {1000 * clear:.1f} mm radius at the rim, "
        f"{1000 * tips:.1f} mm at the nipples' tips")
  tube = _tree(named["inner_tube"])
  struck = [n for n, o in named.items() if n.startswith("head_")
            and _tree(o).overlap(tube)]
  if struck:
    out.append(f"{len(struck)} nipple heads cut the tube")
  return out


def report(p: Dict, wheel: bpy.types.Object) -> Dict[str, object]:
  """Print the masses and inertias."""
  solid = [o for o in wheel.children if not o.name.startswith("decor_")]
  got = mw.mass_figures(solid)
  print(f"  mass {got['mass']:.2f} kg: " + ", ".join(
    f"{n} {m:.2f}" for n, m in sorted(got["parts"].items(),
                                      key=lambda kv: -kv[1])))
  print(f"  inertia about the axle (spin) {got['spin']:.3f} kg m^2; about "
        f"the axes square to it (tilt) {got['tilt'][0]:.3f} and "
        f"{got['tilt'][1]:.3f}")
  print(f"  centre of mass from the tyre's middle: "
        f"{', '.join(f'{1000 * v:+.2f}' for v in got['centre'])} mm "
        f"(x, along the axle, z)")
  return got


# the most triangles a game wheel may have
GAME_MOST = 60000


def _outline(objects: list) -> tuple:
  """The greatest radius and the least and most along the axle."""
  pts = np.concatenate([np.array([v.co for v in o.data.vertices])
                        for o in objects])
  radius = np.hypot(pts[:, 0], pts[:, 2])
  return float(radius.max()), float(pts[:, 1].min()), float(pts[:, 1].max())


def check_game(p: Dict, light: bpy.types.Object, full: dict) -> List[str]:
  """The light wheel: few enough triangles, the full one's outline."""
  out = []
  parts = {o.name.split(".")[0]: o for o in light.children}
  count = 0
  for o in parts.values():
    o.data.calc_loop_triangles()
    count += len(o.data.loop_triangles)
  print(f"  game mesh: {count} triangles (at most {GAME_MOST})")
  if count > GAME_MOST:
    out.append(f"the game wheel has {count} triangles")
  for name in ("tyre", "rim"):
    got = _outline([parts[name + "_game"]])
    off = max(abs(a - b) for a, b in zip(got, full[name]))
    print(f"  game {name}: outline within {1000 * off:.3f} mm of the full "
          f"one (radius, and both ends along the axle)")
    if off > 0.0002:
      out.append(f"the game {name}'s outline is {1000 * off:.2f} mm off")
  # the flats between the corners round the tyre stand this far inside
  flat = p["tyre_radius"] * (1 - math.cos(math.pi / mw.GAME_TURNS["tyre"]))
  print(f"  game tyre: its flats lie {1000 * flat:.3f} mm inside the circle")
  return out


def _stage() -> None:
  scene = bpy.context.scene
  scene.render.engine = "CYCLES"
  scene.cycles.samples = 32
  scene.cycles.device = "CPU"
  scene.render.threads_mode = "FIXED"
  scene.render.threads = 2
  world = bpy.data.worlds.new("w")
  scene.world = world
  world.use_nodes = True
  back = world.node_tree.nodes["Background"]
  back.inputs["Color"].default_value = (0.55, 0.53, 0.50, 1.0)
  back.inputs["Strength"].default_value = 0.85
  for name, energy, turn in (("key", 3.0, (55, 0, 150)),
                             ("fill", 1.2, (70, 0, 215))):
    lamp = bpy.data.lights.new(name, "SUN")
    lamp.energy = energy
    held = bpy.data.objects.new(name, lamp)
    held.rotation_euler = tuple(math.radians(a) for a in turn)
    scene.collection.objects.link(held)
  camera = bpy.data.cameras.new("cam")
  scene.camera = bpy.data.objects.new("cam", camera)
  scene.collection.objects.link(scene.camera)


def _shoot(path: str, where: tuple, at: tuple, lens: float = 0.0,
           ortho: float = 0.0, size: tuple = (1400, 1400)) -> None:
  scene = bpy.context.scene
  camera = scene.camera
  camera.location = Vector(where)
  camera.rotation_euler = (Vector(at) - Vector(where)).to_track_quat(
    "-Z", "Y").to_euler()
  camera.data.type = "ORTHO" if ortho else "PERSP"
  if ortho:
    camera.data.ortho_scale = ortho
  else:
    camera.data.lens = lens
  scene.render.resolution_x, scene.render.resolution_y = size
  scene.render.filepath = path
  bpy.ops.render.render(write_still=True)
  print("STILL", path)


def _flat(name: str, colour: tuple) -> bpy.types.Material:
  made = bpy.data.materials.new(name)
  made.use_nodes = True
  nodes = made.node_tree.nodes
  nodes.clear()
  glow = nodes.new("ShaderNodeEmission")
  glow.inputs["Color"].default_value = (*colour, 1.0)
  out = nodes.new("ShaderNodeOutputMaterial")
  made.node_tree.links.new(glow.outputs[0], out.inputs[0])
  return made


def _slab(name: str, loops: list, depth: float,
          material: bpy.types.Material) -> None:
  """A flat filled section in the plane x = depth: loops of (y, z)."""
  flat = [[Vector((y, z, 0.0)) for y, z in loop] for loop in loops]
  made = tessellate_polygon(flat)
  verts = [(depth, y, z) for loop in loops for y, z in loop]
  mesh = bpy.data.meshes.new(name)
  mesh.from_pydata(verts, [], [list(t) for t in made])
  mesh.materials.append(material)
  held = bpy.data.objects.new(name, mesh)
  bpy.context.collection.objects.link(held)


def _words(text: str, y: float, z: float, size: float,
           material: bpy.types.Material, align: str = "LEFT") -> None:
  curve = bpy.data.curves.new("label", "FONT")
  curve.body = text
  curve.size = size
  curve.align_x = align
  curve.materials.append(material)
  held = bpy.data.objects.new("label", curve)
  bpy.context.collection.objects.link(held)
  # upright in the y, z plane, read from +x
  held.rotation_euler = (math.pi / 2.0, 0.0, math.pi / 2.0)
  held.location = (0.002, y, z)


def section(p: Dict, path: str) -> None:
  """The cut through the top of the tyre, tube and rim, drawn flat."""
  bpy.ops.wm.read_factory_settings(use_empty=True)
  _stage()
  scene = bpy.context.scene
  scene.view_settings.view_transform = "Standard"
  scene.world.node_tree.nodes["Background"].inputs[
    "Color"].default_value = (1.0, 1.0, 1.0, 1.0)
  scene.world.node_tree.nodes["Background"].inputs[
    "Strength"].default_value = 1.1
  ink = _flat("ink", (0.0, 0.0, 0.0))
  skin = [(y, r) for y, r, _ in mw._outer_skin(p)]
  casing = skin + mw._casing(p)
  _slab("tyre", [casing], 0.0, _flat("rubber", (0.035, 0.035, 0.04)))
  _slab("tube", list(mw.tube_loops(p)), 0.0002,
        _flat("tuberubber", (0.10, 0.10, 0.12)))
  _slab("rim", [mw.rim_profile(p)], 0.0004,
        _flat("alloy", (0.35, 0.38, 0.45)))
  _slab("hub", [mw.hub_profile(p)], 0.0008,
        _flat("hubm", (0.20, 0.23, 0.30)))
  red = _flat("spokem", (0.45, 0.05, 0.03))
  for s in (mw.lacing(p)[0], mw.lacing(p)[p["spokes"] // 2]):
    a = (s["hub"][1], math.hypot(s["hub"][0], s["hub"][2]))
    b = (s["rim"][1], math.hypot(s["rim"][0], s["rim"][2]))
    way = np.array((b[0] - a[0], b[1] - a[1]))
    way /= np.linalg.norm(way)
    n = np.array((-way[1], way[0])) * p["spoke_radius"]
    _slab("spoke", [[tuple(np.add(a, n)), tuple(np.add(b, n)),
                     tuple(np.subtract(b, n)), tuple(np.subtract(a, n))]],
          0.0012, red)
  big, half = p["tyre_radius"], p["tyre_width"] / 2.0
  bead = p["bead_radius"]
  left = half + 0.012
  grooves = (f"4 grooves {1000 * p['groove_depth']:.0f} deep, "
             f"{1000 * p['groove_width']:.0f} wide; sipes "
             f"{1000 * p['sipe_depth']:.1f} deep")
  notes = (
    (big, f"outer radius {1000 * big:.0f}"),
    (big - p["groove_depth"] - 0.012, grooves),
    (bead + 0.47 * (big - bead),
     f"section width {1000 * p['tyre_width']:.0f}"),
    (bead, f"bead seat radius {1000 * bead:.1f} (16 in), 5 deg"),
    (bead - p["well_depth"], f"well {1000 * p['well_depth']:.0f} deep; "
     f"rim wall {1000 * p['rim_wall']:.0f}; width between flanges "
     f"{1000 * p['rim_width']:.1f}"),
    (0.082, "hub shell: 4 holes on 108 mm, face "
     f"{1000 * p['face']:.0f} outboard of the tyre's middle"),
  )
  for z, text in notes:
    _slab("lead", [[(left - 0.004, z - 0.0004), (left + 0.012, z - 0.0004),
                    (left + 0.012, z + 0.0004), (left - 0.004,
                                                 z + 0.0004)]],
          0.0015, ink)
    _words(text, left + 0.016, z - 0.003, 0.0095, ink)
  _words(f"{p['name'].upper()} WHEEL: section: tyre, tube, rim and hub "
         f"shell (one spoke of each flange, as lengths). mm",
         -left - 0.01, big + 0.022, 0.011, ink)
  _words("inboard", -half, 0.035, 0.011, ink)
  _words("outboard", half, 0.035, 0.011, ink, "RIGHT")
  tall = big - 0.0
  middle_y = 0.115
  _shoot(path, (3.0, middle_y, tall / 2.0 + 0.03),
         (0.0, middle_y, tall / 2.0 + 0.03), ortho=0.52,
         size=(1800, 1400))


def main() -> int:
  """Build, check, export and picture both; return the number of misses."""
  args = sys.argv[sys.argv.index("--") + 1:]
  outdir = os.path.abspath(args[0])
  os.makedirs(outdir, exist_ok=True)
  misses = []
  for params in (mw.FRONT, mw.REAR):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    name = params["name"]
    print(f"{name} wheel")
    wheel = mw.make_wheel(params)
    bpy.context.view_layer.update()
    misses += [f"{name}: {m}" for m in check(params, wheel)]
    figures = report(params, wheel)
    named = {o.name.split(".")[0]: o for o in wheel.children}
    outlines = {n: _outline([named[n]]) for n in ("tyre", "rim")}
    bpy.ops.object.select_all(action="SELECT")
    glb = os.path.join(outdir, f"wheel_{name}.glb")
    bpy.ops.export_scene.gltf(filepath=glb, export_format="GLB",
                              export_yup=False, export_apply=True,
                              use_selection=True, export_extras=True)
    print("WROTE", glb)
    if "--stills" in args:
      _stage()
      _shoot(os.path.join(outdir, f"{name}_face.png"), (0.0, 3.0, 0.0),
             (0.0, 0.0, 0.0), ortho=2.15 * params["tyre_radius"])
      _shoot(os.path.join(outdir, f"{name}_three_quarter.png"),
             (-1.05, 1.15, 0.42), (0.0, 0.0, -0.01), lens=70)
      section(params, os.path.join(outdir, f"{name}_section.png"))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    light = mw.make_wheel(params, detail="game")
    bpy.context.view_layer.update()
    misses += [f"{name}: {m}"
               for m in check_game(params, light, outlines)]
    if abs(light["mass_kg"] - figures["mass"]) > 1.0e-6:
      misses.append(f"{name}: the game wheel's mass is not the full one's")
    bpy.ops.object.select_all(action="SELECT")
    glb = os.path.join(outdir, f"wheel_{name}_game.glb")
    bpy.ops.export_scene.gltf(filepath=glb, export_format="GLB",
                              export_yup=False, export_apply=True,
                              use_selection=True, export_extras=True,
                              export_tangents=True)
    print("WROTE", glb, os.path.getsize(glb) // 1024, "kB")
    if "--stills" in args:
      # pictured from the exported file, as the game would load it
      bpy.ops.wm.read_factory_settings(use_empty=True)
      bpy.ops.import_scene.gltf(filepath=glb)
      # written Z up, read as if Y up: turned back
      for root in [o for o in bpy.context.scene.objects if not o.parent]:
        root.rotation_mode = "XYZ"
        root.rotation_euler = (-math.pi / 2.0, 0.0, 0.0)
      _stage()
      _shoot(os.path.join(outdir, f"{name}_game_three_quarter.png"),
             (-1.05, 1.15, 0.42), (0.0, 0.0, -0.01), lens=70)
  for line in misses:
    print("FAIL " + line)
  print(f"--- problems: {len(misses)}")
  return len(misses)


if __name__ == "__main__":
  if main():
    sys.exit(1)
