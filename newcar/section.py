"""
A section through the left rear corner, cut on the upright plane through
the axle's line, drawn from the very solids that are checked: each point of
the picture takes the part whose solid holds it, if any. Run:
  python3 -B newcar/section.py OUT.png
Needs numpy and Pillow. The brake disc, caliper and wheel are rooms for a
later stage and are drawn faintly.
"""
from __future__ import annotations

import sys
from typing import List, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import assembly
import geometry as geo
import rates
import rear_parts as rear
import solid as sd

# the window of the section: y along the axle, z up, metres; and the size
# of one picture point
LOW = (0.465, 0.255)
HIGH = (0.690, 0.440)
POINT = 0.0001
COLOURS = {
  "carrier": (150, 158, 168),
  "axle": (196, 150, 90),
  "half_shaft": (110, 140, 175),
  "cross_out": (60, 60, 60),
  "damper": (120, 120, 150),
  "radius_arm": (170, 80, 70),
}
LOOKS = {"bearing": (225, 70, 60), "cage": (230, 190, 40),
         "rubber": (60, 150, 90), "spider": (30, 30, 30)}
ROLLER = (245, 140, 40)
GUIDE = (205, 215, 225)
# label, the point it names (y, z above the axle), where its text goes
LABELS = (
  ("universal joint: cross", (0.520, 0.000), (0.468, -0.060)),
  ("needle cap", (0.5106, -0.020), (0.468, -0.072)),
  ("circlip", (0.5087, 0.0316), (0.505, 0.090)),
  ("yoke eye", (0.5058, -0.026), (0.468, -0.086)),
  ("half shaft yoke, splined", (0.480, 0.012), (0.468, 0.062)),
  ("pinch bolt", (0.4712, -0.0133), (0.468, -0.046)),
  ("yoke forged on the axle", (0.549, 0.012), (0.504, 0.076)),
  ("inboard seal", (0.5543, -0.026), (0.520, -0.074)),
  ("inner 32006 X: cup", (0.567, 0.0262), (0.540, 0.062)),
  ("cone and its rib", (0.558, 0.018), (0.545, -0.058)),
  ("roller and cage", (0.5635, -0.0215), (0.567, -0.072)),
  ("rib the cups seat on", (0.592, 0.026), (0.574, 0.076)),
  ("web to the strut clamp", (0.567, 0.075), (0.590, 0.084)),
  ("carrier casting", (0.600, -0.036), (0.592, -0.056)),
  ("radius arm bracket leg", (0.535, -0.062), (0.510, -0.090)),
  ("outer 32006 X", (0.6205, -0.0215), (0.607, -0.074)),
  ("hub on the axle's spline", (0.636, 0.019), (0.612, 0.060)),
  ("hub flange; disc bell and wheel bolt to it", (0.645, 0.045),
   (0.600, 0.070)),
  ("washer, castle nut, split pin", (0.665, -0.017), (0.640, -0.060)),
  ("disc bolt (the M12 studs lie 45 degrees off this cut)",
   (0.6325, -0.0622), (0.585, -0.088)),
)


def _inside(s: sd.Solid, ys: np.ndarray, zs: np.ndarray, x: float
            ) -> Tuple[tuple, np.ndarray]:
  """The picture's rows and columns near s, and which points it holds."""
  centre, reach = s.centre(), s.reach()
  if abs(centre[0] - x) > reach:
    return (), np.zeros(0)
  cols = np.nonzero(np.abs(ys - centre[1]) <= reach)[0]
  rows = np.nonzero(np.abs(zs - centre[2]) <= reach)[0]
  if not len(cols) or not len(rows):
    return (), np.zeros(0)
  yy, zz = np.meshgrid(ys[cols], zs[rows])
  pts = np.stack((np.full(yy.size, x), yy.ravel(), zz.ravel()), axis=1)
  held = (s.distance(pts) <= 0.0).reshape(yy.shape)
  return (rows[0], rows[-1] + 1, cols[0], cols[-1] + 1), held


def _colour(part: str, s: sd.Solid) -> Tuple[int, int, int]:
  if "brg" in "".join(s.fit) and s.look == "bright" and s.outer < 0.005:
    return ROLLER
  return LOOKS.get(s.look, COLOURS.get(part, (150, 150, 150)))


def picture(path: str) -> None:
  """Draw the section and write it to path."""
  posed = assembly.car({}, 0.0, rates.perches())
  parts = posed["corners"]["RL"]["parts"]
  wz = float(geo.WHEEL_REAR[2])
  low = (LOW[0], LOW[1])
  ys = np.arange(low[0], HIGH[0], POINT)
  zs = np.arange(HIGH[1], low[1], -POINT)
  x = geo.X_REAR
  label = np.zeros((len(zs), len(ys)), dtype=np.int32)
  image = np.full((len(zs), len(ys), 3), 255, dtype=np.uint8)
  count = 0
  order = sorted(parts, key=lambda p: p.fitted)
  for part in order:
    for s in part.solids:
      if s.coil is not None:
        continue
      window, held = _inside(s, ys, zs, x)
      if not window:
        continue
      r0, r1, c0, c1 = window
      count += 1
      colour = GUIDE if not part.fitted else _colour(part.name, s)
      image[r0:r1, c0:c1][held] = colour
      label[r0:r1, c0:c1][held] = count if part.fitted else -1
  edge = np.zeros(label.shape, dtype=bool)
  edge[:-1, :] |= label[:-1, :] != label[1:, :]
  edge[:, :-1] |= label[:, :-1] != label[:, 1:]
  image[edge & (label != -1)] = (35, 35, 35)
  scale = 1
  pic = Image.fromarray(image).resize(
    (len(ys) * scale, len(zs) * scale), Image.NEAREST)
  canvas = Image.new("RGB", (pic.width, pic.height + 120), "white")
  canvas.paste(pic, (0, 0))
  pen = ImageDraw.Draw(canvas)
  font = ImageFont.load_default(size=30)
  small = ImageFont.load_default(size=26)

  def at(y: float, up: float) -> Tuple[float, float]:
    return ((y - low[0]) / POINT * scale,
            (HIGH[1] - (wz + up)) / POINT * scale)

  for k in range(0, 2250, 24):
    pen.line([(k, at(0, 0)[1]), (k + 12, at(0, 0)[1])], fill=(90, 90, 90))
  for text, spot, where in LABELS:
    a, b = at(*spot), at(*where)
    pen.line([a, b], fill=(0, 0, 0), width=2)
    pen.ellipse([a[0] - 5, a[1] - 5, a[0] + 5, a[1] + 5], fill=(0, 0, 0))
    box = pen.textbbox(b, text, font=font)
    pen.rectangle([box[0] - 4, box[1] - 4, box[2] + 4, box[3] + 4],
                  fill="white", outline=(0, 0, 0))
    pen.text(b, text, fill="black", font=font)
  pen.text((20, pic.height + 20),
           "Left rear corner at rest, cut on the upright plane through the "
           "axle (x = -1.175 m). Left is inboard, right outboard.",
           fill="black", font=small)
  pen.text((20, pic.height + 64),
           "Red: bearing cups and cones. Orange: rollers. Yellow: cages. "
           "Pale: disc, caliper and wheel rooms (later stage).",
           fill="black", font=small)
  mm = 0.020 / POINT * scale
  pen.line([(canvas.width - 60 - mm, pic.height + 60),
            (canvas.width - 60, pic.height + 60)], fill="black", width=6)
  pen.text((canvas.width - 60 - mm, pic.height + 20), "20 mm",
           fill="black", font=font)
  canvas.save(path)
  print("WROTE", path, canvas.size)


if __name__ == "__main__":
  if len(sys.argv) != 2:
    raise SystemExit("give the picture to write")
  picture(sys.argv[1])
