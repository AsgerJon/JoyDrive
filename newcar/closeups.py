"""
Close pictures of the left rear corner, at rest. Run:
  blender -b --factory-startup -P newcar/closeups.py -- OUTDIR
The brake disc, caliper and wheel, which are rooms for later, are left out.
The inside views also leave out the frame's tubes, which would hide the
corner from there.
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True

import bpy  # noqa: E402  (before mathutils)
from mathutils import Vector  # noqa: E402

import build_stage2  # noqa: E402

# name: where the camera is, what it looks at, its lens, frame hidden
VIEWS = {
  "outside": ((-0.80, 1.35, 0.62), (-1.175, 0.56, 0.39), 85, False),
  "outside_rear": ((-1.75, 1.20, 0.60), (-1.17, 0.55, 0.37), 85, False),
  "inside": ((-0.78, 0.02, 0.60), (-1.16, 0.53, 0.35), 70, True),
  "inside_below": ((-0.92, 0.12, 0.06), (-1.16, 0.54, 0.34), 70, True),
}


def main() -> None:
  """Build the car at rest and picture the corner from each view."""
  outdir = os.path.abspath(sys.argv[sys.argv.index("--") + 1])
  os.makedirs(outdir, exist_ok=True)
  bpy.ops.wm.read_factory_settings(use_empty=True)
  build_stage2.build(build_stage2.poses()["rest"], False)
  build_stage2._scene_for_stills()
  sc = bpy.context.scene
  for name, (where, at, lens, open_) in VIEWS.items():
    for o in sc.objects:
      if o.type == "MESH":
        o.hide_render = open_ and o.name == "frame"
    sc.camera.location = Vector(where)
    sc.camera.rotation_euler = (Vector(at) - Vector(where)).to_track_quat(
      "-Z", "Y").to_euler()
    sc.camera.data.lens = lens
    sc.render.filepath = os.path.join(outdir, f"rear_{name}.png")
    bpy.ops.render.render(write_still=True)
    print("STILL", sc.render.filepath)


if __name__ == "__main__":
  main()
