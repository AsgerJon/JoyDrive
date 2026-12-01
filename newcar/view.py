"""
Open the new car in a Blender window, built from the parts as they are now:
  blender --factory-startup -P newcar/view.py -- [POSE] [guides]
POSE is one of build_stage2.poses(), "rest" if left out. "guides" adds see
through stand ins for the driver, the wheels and later parts.
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True

import bpy  # noqa: E402  (before mathutils)
from mathutils import Euler, Vector  # noqa: E402

import build_stage2  # noqa: E402


def main() -> None:
  """Build the pose asked for and turn the view on it."""
  args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
  guides = "guides" in args
  asked = [a for a in args if a != "guides"]
  name = asked[0] if asked else "rest"
  every = build_stage2.poses()
  if name not in every:
    raise ValueError(f"no pose {name!r}; there are {', '.join(every)}")
  for o in list(bpy.data.objects):
    bpy.data.objects.remove(o)
  build_stage2.build(every[name], guides)
  bpy.ops.object.select_all(action="DESELECT")
  turn = Euler((1.15, 0.0, 2.35)).to_quaternion()
  for screen in bpy.data.screens:
    for area in screen.areas:
      if area.type != "VIEW_3D":
        continue
      space = area.spaces.active
      space.shading.type = "SOLID"
      space.shading.color_type = "MATERIAL"
      space.region_3d.view_location = Vector((0.0, 0.0, 0.40))
      space.region_3d.view_rotation = turn
      space.region_3d.view_distance = 4.6
  print("VIEWING", name, "with guides" if guides else "")


if __name__ == "__main__":
  main()
