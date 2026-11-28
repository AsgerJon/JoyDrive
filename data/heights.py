from __future__ import annotations
import json, math
import numpy as np

d = json.load(open("loop.json"))
tiles = {k: np.fromfile(f"N50E00{k}.hgt", dtype=">i2")
         .reshape(3601, 3601).astype(float) for k in (6, 7)}
# stitch two tiles side by side, dropping the duplicated shared column
raw = np.hstack([tiles[6][:, :-1], tiles[7]])

def sample(lat: float, lon: float) -> float:
  r = (51.0 - lat) * 3600.0
  c = (lon - 6.0) * 3600.0
  r0, c0 = int(r), int(c)
  fr, fc = r - r0, c - c0
  z = raw[r0:r0 + 2, c0:c0 + 2]
  return float(z[0, 0] * (1 - fr) * (1 - fc) + z[0, 1] * (1 - fr) * fc
               + z[1, 0] * fr * (1 - fc) + z[1, 1] * fr * fc)

h = [sample(p[0], p[1]) for p in d["ll"]]
print("min", min(h), "max", max(h), "range", max(h) - min(h))
d["h_raw"] = h
json.dump(d, open("loop.json", "w"))
