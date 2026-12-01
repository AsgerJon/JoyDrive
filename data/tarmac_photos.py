"""
Fetch aerial photos along the Nordschleife, for tarmac.py. Run:
  python3 data/tarmac_photos.py CENTRE.csv OUTDIR
CENTRE.csv is written by `cargo run --release --bin trackdump`.

The photos are the digital orthophotos, 20 cm a picture point, of the
survey office of Rhineland-Palatinate, served as open data under the Data
licence Germany, attribution, version 2.0 (dl-de/by-2-0). Their credit:
(c) GeoBasis-DE / LVermGeoRP (year of fetching), dl-de/by-2-0,
http://www.lvermgeo.rlp.de [data processed].

Each stretch of road is asked for as one picture in latitude and longitude.
The track's metres are a straight scaling of those (loop.py), so a picture
lies on them with no reprojection. Pictures already fetched are kept.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
import urllib.parse
import urllib.request
from typing import Dict, List, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
URL = "https://geo4.service24.rlp.de/wms/rp_dop20.fcgi"
LAYER = "rp_dop20"
# metres a picture point, the photos' own
POINT = 0.2
# the stretch of road in one picture, and the room beside it, metres
STRETCH = 100.0
MARGIN = 14.0
# the radius loop.py flattened the map with
EARTH = 6371000.0


def scales() -> Tuple[float, float, float, float]:
  """The flat origin's latitude and longitude, and metres a degree."""
  with open(os.path.join(HERE, "loop.json")) as f:
    loop = json.load(f)
  north = math.pi / 180.0 * EARTH
  return (loop["lat0"], loop["lon0"],
          north * math.cos(math.radians(loop["lat0"])), north)


def stretches(centre: np.ndarray) -> List[Dict[str, object]]:
  """Each stretch's name and the flat box its picture covers."""
  along, x, y = centre[:, 0], centre[:, 1], centre[:, 2]
  out = []
  for k in range(int(math.ceil(along[-1] / STRETCH))):
    mine = (along >= k * STRETCH - 3.0) & (along <= (k + 1) * STRETCH + 3.0)
    low = np.array((x[mine].min(), y[mine].min())) - MARGIN
    high = np.array((x[mine].max(), y[mine].max())) + MARGIN
    # whole picture points, so that the box maps onto them exactly
    size = np.ceil((high - low) / POINT).astype(int)
    high = low + size * POINT
    out.append({"name": f"t{k:03d}.png", "low": low.tolist(),
                "high": high.tolist(), "size": size.tolist()})
  return out


def fetch(box: Dict[str, object], path: str) -> None:
  """One picture from the service; raises on anything but a picture."""
  lat0, lon0, east, north = scales()
  (x0, y0), (x1, y1) = box["low"], box["high"]
  query = {
    "SERVICE": "WMS", "VERSION": "1.3.0", "REQUEST": "GetMap",
    "LAYERS": LAYER, "STYLES": "", "CRS": "EPSG:4326",
    "BBOX": (f"{lat0 + y0 / north:.8f},{lon0 + x0 / east:.8f},"
             f"{lat0 + y1 / north:.8f},{lon0 + x1 / east:.8f}"),
    "WIDTH": str(box["size"][0]), "HEIGHT": str(box["size"][1]),
    "FORMAT": "image/png"}
  ask = urllib.request.Request(URL + "?" + urllib.parse.urlencode(query),
                               headers={"User-Agent": "map-client"})
  with urllib.request.urlopen(ask, timeout=90) as reply:
    kind = reply.headers.get_content_type()
    data = reply.read()
  if not kind.startswith("image/"):
    raise RuntimeError(f"not a picture but {kind}: {data[:300]!r}")
  with open(path + ".part", "wb") as f:
    f.write(data)
  os.replace(path + ".part", path)


def main() -> None:
  """Fetch every stretch not yet held, and write where each lies."""
  if len(sys.argv) != 3:
    raise SystemExit("give the centre line file and a folder")
  centre = np.loadtxt(sys.argv[1], delimiter=",", skiprows=1)
  outdir = sys.argv[2]
  os.makedirs(outdir, exist_ok=True)
  boxes = stretches(centre)
  total = 0
  for k, box in enumerate(boxes):
    path = os.path.join(outdir, box["name"])
    if not os.path.exists(path):
      fetch(box, path)
      # one at a time, with a pause: it is a public service
      time.sleep(0.4)
    total += os.path.getsize(path)
    if k % 40 == 39:
      print(f"{k + 1} of {len(boxes)}, {total / 1e6:.0f} MB")
  index = {"fetched": time.strftime("%Y-%m-%d"), "url": URL,
           "layer": LAYER, "point": POINT, "boxes": boxes}
  with open(os.path.join(outdir, "index.json"), "w") as f:
    json.dump(index, f)
  print(f"{len(boxes)} pictures, {total / 1e6:.1f} MB, in {outdir}")


if __name__ == "__main__":
  main()
