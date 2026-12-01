"""
The Nordschleife's tarmac texture, cut out of aerial photos. Run:
  (cd core && cargo run --release --bin trackdump) > tmp/centre.csv
  python3 data/tarmac_photos.py tmp/centre.csv tmp/tarmac_photos
  python3 data/tarmac.py tmp/centre.csv tmp/tarmac_photos godot/tarmac
Needs numpy and Pillow. Pass a folder as a fourth argument for check
pictures of stretches of the lap.

1. The photos are unrolled along the very centre line the physics drives,
   a band 16 m wide.
2. The two white edge lines are followed round the lap: the way through
   (where the middle lies, how wide the road is) that lies best on thin
   bright lines with no grass between, and changes slowly.
3. The road between the lines is laid across the game's 9 m road, so that
   the real surface fills it whatever the real width there.
4. Tree shadows, and branches over the road, are taken out: those places
   get the colour the sunlit road has near there, keeping some of their own
   grain. What lay under them is not known.
5. The gantries, bridges and two cars (OVER) are patched over from the
   road either side.

The photos' licence asks for a credit wherever the picture goes (CREDIT,
below); it is written into tarmac.json, from which the game shows it.
"""
from __future__ import annotations

import json
import os
import sys
from typing import Dict, Tuple

import numpy as np
from PIL import Image, ImageDraw

# the unrolled band: metres a column along, a row across, and its half width
ALONG = 0.2
ACROSS = 0.1
HALF = 8.0
# the texture: texels across the road between the lines, and in each layer
# columns of the lap with so many more at each end, copied from the next
ROWS = 64
LAYER = 8192
PAD = 8
# the white line's middle stands this far inside the road's edge in the
# game, and the texture lies between the lines' inner sides, so far in
LINE_IN = 0.25
LINE_WIDE = 0.15
# the edge lines are looked for with the middle this far off the map line,
# and the road this wide, metres
MIDDLE = np.arange(-2.5, 2.51, 0.1)
WIDTH = np.arange(7.0, 11.61, 0.2)
# the usual width, and how much a metre off it counts against a way
USUAL, USUAL_PULL = 8.6, 1.5
# how much grass, or a kerb's red, just inside an edge counts against it
NEAR_PULL, KERB_PULL = 25.0, 45.0
# in deep shade a line counts for this share less, so that the way found in
# the sunlit road either side carries through: bright rails mislead there
SHADE_DOUBT = 0.8
# how hard the way is pulled to keep its middle and width, a step
KEEP = 6.0
# sunlit tarmac is brighter than this (0 to 255); darker is shadow
SHADE = 56.0
# near a shadow, road darker than this share of the sunlit road there is
# taken for the shadow's soft fringe
SOFT_SHADE = 0.86
# the photo's colours, brought down to a surface's own, and the share of
# the sky's blue that is taken back out
DIM = 0.74
BLUE_OUT = 0.4

# what hangs over the road or stood on it when the photos were taken, found
# by eye on the lap unrolled: metres from and to along the lap. The road
# there is not known, and is patched from either side
OVER = (
  (195.0, 203.5, "steel gantry"),
  (1919.5, 1932.5, "bridge and its shadow"),
  (2861.0, 2877.0, "slanting gantry and its shadow"),
  (6939.0, 6953.0, "bridge and its shadow"),
  (20170.0, 20179.5, "a car"),
  (20188.5, 20198.5, "a car"),
)

# the credit in the survey office's own wording (its map service's terms),
# whose "[Daten bearbeitet]" says the data has been changed, as the licence
# also asks; the licence's text; and the office's record of the dataset.
# All three go with the picture
CREDIT = ("\u00a9GeoBasis-DE / LVermGeoRP ({year}), dl-de/by-2-0, "
          "http://www.lvermgeo.rlp.de [Daten bearbeitet]")
LICENCE = "https://www.govdata.de/dl-de/by-2-0"
DATASET = ("https://geo4.service24.rlp.de/wms/rp_dop20.fcgi"
           "?request=GetMetadata&layer=rp_dop20")

Band = np.ndarray


def unroll(centre: np.ndarray, lap: float, photos: str) -> Band:
  """The photos along the lap: rows across, left first; columns along."""
  with open(os.path.join(photos, "index.json")) as f:
    index = json.load(f)
  count = int(round(lap / ALONG))
  along = (np.arange(count) + 0.5) * lap / count
  across = np.arange(HALF, -HALF - 1.0e-9, -ACROSS)
  closed = np.vstack([centre, centre[:1]])
  closed[-1, 0] = lap
  at = np.stack([np.interp(along, closed[:, 0], closed[:, k])
                 for k in (1, 2)], axis=1)
  left = np.stack([np.interp(along, closed[:, 0], closed[:, k])
                   for k in (3, 4)], axis=1)
  left /= np.linalg.norm(left, axis=1)[:, None]
  band = np.zeros((len(across), count, 3), np.float32)
  point = index["point"]
  for k, box in enumerate(index["boxes"]):
    cols = np.nonzero((along >= k * 100.0) & (along < (k + 1) * 100.0))[0]
    if not len(cols):
      continue
    photo = np.asarray(Image.open(os.path.join(photos, box["name"]))
                       .convert("RGB"), np.float32)
    x0, y1 = box["low"][0], box["high"][1]
    spots = at[cols][None] + left[cols][None] * across[:, None, None]
    px = (spots[..., 0] - x0) / point - 0.5
    py = (y1 - spots[..., 1]) / point - 0.5
    high, wide = photo.shape[:2]
    if (px.min() < -1 or py.min() < -1 or px.max() > wide
        or py.max() > high):
      raise ValueError(f"picture {box['name']} does not cover its road")
    px = np.clip(px, 0, wide - 1.001)
    py = np.clip(py, 0, high - 1.001)
    i, j = px.astype(int), py.astype(int)
    fx, fy = (px - i)[..., None], (py - j)[..., None]
    band[:, cols] = (photo[j, i] * (1 - fx) * (1 - fy)
                     + photo[j, i + 1] * fx * (1 - fy)
                     + photo[j + 1, i] * (1 - fx) * fy
                     + photo[j + 1, i + 1] * fx * fy)
  return band


def luminance(band: Band) -> np.ndarray:
  """How bright, 0 to 255."""
  return band @ np.array((0.2126, 0.7152, 0.0722), np.float32)


def greenness(band: Band) -> np.ndarray:
  """How much greener than red and blue: leaves and grass."""
  return band[..., 1] - (band[..., 0] + band[..., 2]) / 2.0


def edges(band: Band) -> Tuple[np.ndarray, np.ndarray]:
  """
  Where the road's middle lies off the map line, and how wide the road is,
  at every column of the band.
  """
  step = int(round(1.0 / ALONG))
  count = band.shape[1] // step
  # one column a metre, each the mean of 5 m about it
  small = band[:, :count * step].reshape(band.shape[0], count, step, 3)
  small = small.mean(axis=2)
  blur = sum(np.roll(small, k, 1) for k in range(-2, 3)) / 5.0
  bright = luminance(blur)
  # a thin bright line stands out from both sides 0.4 m off
  off = int(round(0.4 / ACROSS))
  line = bright - np.maximum(np.roll(bright, off, 0),
                             np.roll(bright, -off, 0))
  # and a line is not green
  line = np.clip(line, 0.0, 30.0) * (greenness(blur) < 9.0)
  rows = band.shape[0]

  def running(mask: np.ndarray) -> np.ndarray:
    return np.vstack([np.zeros(count),
                      np.cumsum(mask.astype(np.float32), axis=0)])

  # how much of the road about each column the sun misses
  core = np.abs(HALF - np.arange(rows) * ACROSS) < 3.0
  dim = (luminance(blur)[core] < SHADE).mean(axis=0)
  dim = sum(np.roll(dim, k) for k in range(-10, 11)) / 21.0
  trust = 1.0 - SHADE_DOUBT * np.clip((dim - 0.3) / 0.5, 0.0, 1.0)
  for start, end, _ in OVER:
    trust[int(start / step):int(end / step) + 1] = 0.0
  summed = running(greenness(blur) > 9.0)
  # kerbs are marked from the sharp band: their blocks blur away
  sharp = band[:, :count * step].reshape(rows, count, step, 3)
  red = running(((sharp[..., 0] - sharp[..., 1]) > 12.0).mean(axis=2))

  def row(t: np.ndarray) -> np.ndarray:
    return np.clip(np.round((HALF - t) / ACROSS).astype(int), 0, rows - 1)

  m, w = np.meshgrid(MIDDLE, WIDTH, indexing="ij")
  lefts, rights = row(m + w / 2.0), row(m - w / 2.0)
  first, last = row(m + w / 2.0 - 0.4), row(m - w / 2.0 + 0.4)
  # the metre just inside each edge, past the line itself
  strips = ((row(m + w / 2.0 - 0.2), row(m + w / 2.0 - 1.2)),
            (row(m - w / 2.0 + 1.2), row(m - w / 2.0 + 0.2)))
  # the line may lie a row either side of where this way puts it
  soft = np.maximum(line, np.maximum(np.roll(line, 1, 0),
                                     np.roll(line, -1, 0)))
  warm = 300
  order = np.concatenate([np.arange(count - warm, count),
                          np.arange(count), np.arange(warm)])
  total = np.zeros(m.shape)
  came = np.zeros((len(order),) + m.shape, np.int8)
  moves = [(a, b) for a in (0, 1, -1) for b in (0, 1, -1)]
  for n, c in enumerate(order):
    here = (trust[c] * (soft[lefts, c] + soft[rights, c])
            - 60.0 * (summed[last, c] - summed[first, c]) / (last - first)
            - USUAL_PULL * np.abs(w - USUAL))
    for a, b in strips:
      here -= (NEAR_PULL * (summed[b, c] - summed[a, c])
               + KERB_PULL * (red[b, c] - red[a, c])) / (b - a)
    options = []
    for a, b in moves:
      moved = np.full(m.shape, -1.0e12)
      src = total[max(0, -a):total.shape[0] - max(0, a),
                  max(0, -b):total.shape[1] - max(0, b)]
      moved[max(0, a):max(0, a) + src.shape[0],
            max(0, b):max(0, b) + src.shape[1]] = src
      options.append(moved - KEEP * (abs(a) + abs(b)))
    options = np.stack(options)
    came[n] = np.argmax(options, axis=0)
    total = options.max(axis=0) + here
  i, j = np.unravel_index(int(np.argmax(total)), total.shape)
  path = np.zeros((len(order), 2), int)
  for n in range(len(order) - 1, -1, -1):
    path[n] = i, j
    a, b = moves[came[n][i, j]]
    i, j = i - a, j - b
  path = path[warm:warm + count]
  middle, width = MIDDLE[path[:, 0]], WIDTH[path[:, 1]]

  def smooth(v: np.ndarray) -> np.ndarray:
    reach = 8
    return sum(np.roll(v, k) for k in range(-reach, reach + 1)) / (
      2 * reach + 1)

  metres = (np.arange(count) + 0.5) * step
  every = np.arange(band.shape[1]) + 0.5
  return (np.interp(every, metres, smooth(middle)),
          np.interp(every, metres, smooth(width)))


def lay(band: Band, middle: np.ndarray, width: np.ndarray) -> Band:
  """
  The road between the lines' inner sides, ROWS across, left first,
  whatever its real width: rows by columns.
  """
  inside = width - 2.0 * (LINE_WIDE / 2.0 + 0.15)
  share = 0.5 - (np.arange(ROWS) + 0.5) / ROWS
  t = middle[None, :] + share[:, None] * inside[None, :]
  place = (HALF - t) / ACROSS
  low = np.clip(place.astype(int), 0, band.shape[0] - 2)
  f = (place - low)[..., None].astype(np.float32)
  cols = np.arange(band.shape[1])[None, :]
  return band[low, cols] * (1 - f) + band[low + 1, cols] * f


def _box(v: np.ndarray, rows: int, cols: int) -> np.ndarray:
  """The mean over a window: columns wrap round the lap, rows do not."""
  out = v.astype(np.float64)
  if cols > 0:
    wrapped = np.concatenate([out[:, -cols - 1:], out, out[:, :cols]], 1)
    run = np.cumsum(wrapped, axis=1)
    out = (run[:, 2 * cols + 1:] - run[:, :-2 * cols - 1]) / (2 * cols + 1)
  if rows > 0:
    padded = np.pad(out, [(rows + 1, rows)] + [(0, 0)] * (out.ndim - 1),
                    mode="edge")
    run = np.cumsum(padded, axis=0)
    out = (run[2 * rows + 1:] - run[:-2 * rows - 1]) / (2 * rows + 1)
  return out


def sunlit(road: Band, hidden: np.ndarray) -> Tuple[Band, np.ndarray,
                                                  np.ndarray]:
  """
  What of the road a shadow covers, soft rim and all (0 to 1), the colour
  the sunlit road has at each place, and its mean across along the lap.
  """
  grown = _box(hidden.astype(float)[..., None], 3, 3)[..., 0] > 0.04
  cover = np.clip(_box(grown.astype(float)[..., None], 1, 1)[..., 0] * 1.5,
                  0.0, 1.0)
  sun = (~grown).astype(np.float64)
  # the sunlit road's colour along the lap: the mean of what the sun
  # reaches over a window, widened until it holds enough
  columns = sun.sum(axis=0)
  colour = (road * sun[..., None]).sum(axis=0)
  base = np.zeros((road.shape[1], 3))
  found = np.zeros(road.shape[1], bool)
  for reach in (100, 250, 750, 2500, 6000):
    held = _box(columns[None, :, None], 0, reach)[0, :, 0]
    summed = _box(colour[None], 0, reach)[0]
    # so many sunlit texels within the window, on the mean a column
    enough = (held * (2 * reach + 1) > 4000.0) & ~found
    base[enough] = summed[enough] / held[enough, None]
    found |= enough
  if not found.all():
    raise ValueError("a stretch of the lap has no sunlit road near it")
  base = _box(base[None], 0, 100)[0]
  # and place by place across the road, so that the darker driving line and
  # paler edges carry on under the trees; where a place has too little sun
  # near it, toward the whole road's colour there
  reach = 150
  held = _box(sun[..., None], 0, reach)[..., 0] * (2 * reach + 1)
  summed = _box(road * sun[..., None], 0, reach) * (2 * reach + 1)
  mine = summed / np.maximum(held, 1.0)[..., None]
  lean = np.clip(held / 80.0, 0.0, 1.0)[..., None]
  across = lean * mine + (1.0 - lean) * base[None, :, :]
  return cover, _box(across, 1, 25), base


def unshade(road: Band) -> Tuple[Band, np.ndarray, Dict[str, float]]:
  """
  The road without tree shadows and overhanging leaves. Returns it, how
  much of each texel was covered, and some figures.
  """
  bright = luminance(road)
  hidden = (bright < SHADE) | (greenness(road) > 7.0)
  _, across, _ = sunlit(road, hidden)
  # a shadow's thin tips and soft fringe only dim the road: near a shadow,
  # what is clearly darker than the sunlit road at its place goes too. Away
  # from shadows, darker surface is left as it is
  near = _box(hidden.astype(float)[..., None], 8, 8)[..., 0] > 0.02
  hidden |= near & (bright < SOFT_SHADE * luminance(across))
  cover, across, base = sunlit(road, hidden)
  # what little grain shows deep in the shade is kept, drawn up. Only where
  # all about is shade too: across a shadow's edge the step is not grain
  own = road - _box(road, 2, 2)
  deep = _box((hidden & (greenness(road) <= 7.0)).astype(float)[..., None],
              3, 3)[..., 0] > 0.99
  grain = np.clip(own * 1.4, -7.0, 7.0) * deep[..., None]
  filled = across + grain
  out = road * (1.0 - cover[..., None]) + filled * cover[..., None]
  figures = {"covered": float(cover.mean()),
             "mostly_covered": float((cover.mean(axis=0) > 0.8).mean()),
             "sunlit_colour": [float(v) for v in base.mean(axis=0)]}
  return out.astype(np.float32), cover, figures


def patch_over(road: Band, lap: float) -> Band:
  """
  Each span of OVER filled with the road just before it and just after it,
  each turned back about its end so that they meet it without a step, and
  faded from the one into the other.
  """
  out = road.copy()
  per = lap / road.shape[1]
  for start, end, _ in OVER:
    a, b = int(start / per), int(np.ceil(end / per))
    cols = np.arange(a, b)
    before = road[:, (2 * a - 1 - cols) % road.shape[1]]
    after = road[:, (2 * b - 1 - cols) % road.shape[1]]
    share = ((cols - a + 0.5) / (b - a))[None, :, None]
    share = share * share * (3.0 - 2.0 * share)
    out[:, a:b] = before * (1.0 - share) + after * share
  return out


def tone(road: Band) -> Band:
  """From a sunlit photo toward the surface's own colour."""
  out = road * DIM
  grey = luminance(out)[..., None]
  out[..., 2] -= BLUE_OUT * np.clip(out[..., 2] - grey[..., 0], 0.0, None)
  return np.clip(out, 0.0, 255.0)


def layers(road: Band) -> np.ndarray:
  """
  The lap cut into layers of LAYER columns, the first and last PAD of each
  copied from its neighbours, stacked one under another.
  """
  count = road.shape[1]
  held = LAYER - 2 * PAD
  # resampled so that the layers hold a whole number of columns of the lap
  parts = int(np.ceil(count / held))
  total = parts * held
  place = (np.arange(total) + 0.5) * count / total - 0.5
  low = np.floor(place).astype(int)
  f = (place - low)[None, :, None].astype(np.float32)
  even = road[:, low % count] * (1 - f) + road[:, (low + 1) % count] * f
  stack = []
  for k in range(parts):
    cols = np.arange(k * held - PAD, (k + 1) * held + PAD) % total
    stack.append(even[:, cols])
  return np.concatenate(stack, axis=0)


def check_pictures(folder: str, band: Band, middle: np.ndarray,
                   width: np.ndarray, road: Band) -> None:
  """Stretches of the lap: the photo with the lines found, and the result."""
  os.makedirs(folder, exist_ok=True)
  sheets = []
  for metres in (900, 3500, 6100, 8700, 11300, 13900, 16500, 19100):
    a = int(metres / ALONG)
    cols = slice(a, a + int(120 / ALONG))
    photo = Image.fromarray(band[:, cols].astype(np.uint8))
    photo = photo.resize((photo.width * 3, photo.height * 2), Image.LANCZOS)
    pen = ImageDraw.Draw(photo)
    for side in (0.5, -0.5):
      t = middle[cols] + side * width[cols]
      pts = [(3 * k + 1, (HALF - v) / ACROSS * 2) for k, v in enumerate(t)]
      pen.line(pts, fill=(255, 0, 255), width=1)
    pen.text((5, 5), f"{metres} m", fill=(255, 255, 0))
    made = Image.fromarray(road[:, cols].astype(np.uint8))
    made = made.resize((photo.width, int(ROWS * 2.8)), Image.LANCZOS)
    sheets += [photo, made]
  sheet = Image.new("RGB", (sheets[0].width,
                            sum(s.height + 8 for s in sheets)), "white")
  y = 0
  for k, s in enumerate(sheets):
    sheet.paste(s, (0, y))
    y += s.height + (3 if k % 2 == 0 else 14)
  sheet.crop((0, 0, sheet.width, y)).save(os.path.join(folder,
                                                       "stretches.png"))


def main() -> None:
  """Build the texture, and its figures beside it."""
  if len(sys.argv) not in (4, 5):
    raise SystemExit(__doc__)
  centre_file, photos, outdir = sys.argv[1:4]
  with open(centre_file) as f:
    lap = float(f.readline().split(",")[0])
  centre = np.loadtxt(centre_file, delimiter=",", skiprows=1)
  band = unroll(centre, lap, photos)
  middle, width = edges(band)
  road, _, figures = unshade(lay(band, middle, width))
  road = tone(patch_over(road, lap))
  if len(sys.argv) == 5:
    check_pictures(sys.argv[4], band, middle, width, road)
  os.makedirs(outdir, exist_ok=True)
  stack = layers(road)
  parts = stack.shape[0] // ROWS
  Image.fromarray(np.round(stack).astype(np.uint8)).save(
    os.path.join(outdir, "tarmac.png"), optimize=True)
  with open(os.path.join(photos, "index.json")) as f:
    year = json.load(f)["fetched"][:4]
  figures.update({
    "layers": parts, "rows": ROWS, "layer_columns": LAYER, "pad": PAD,
    "line_in": LINE_IN, "line_wide": LINE_WIDE,
    "road_width_found": {"least": float(width.min()),
                         "middle": float(np.median(width)),
                         "most": float(width.max())},
    "middle_off_map_line": {"least": float(middle.min()),
                            "most": float(middle.max())},
    "credit": CREDIT.format(year=year), "licence_url": LICENCE,
    "dataset_url": DATASET})
  with open(os.path.join(outdir, "tarmac.json"), "w") as f:
    json.dump(figures, f, indent=2)
  print(json.dumps(figures, indent=2))


if __name__ == "__main__":
  main()
