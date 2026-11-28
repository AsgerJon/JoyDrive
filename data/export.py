from __future__ import annotations
import json, math
import numpy as np

d = json.load(open("loop.json"))
xy = np.array(d["xy"])
h = np.array(d["h_raw"])
n = len(xy)
seg = np.hypot(*(np.roll(xy, -1, axis=0) - xy).T)
s = np.concatenate([[0.0], np.cumsum(seg)])
total = s[-1]
step = 5.0
m = int(total // step)
sg = np.arange(m) * (total / m)
hp = np.append(h, h[0])
hz = np.interp(sg, s, hp)
sigma = 30.0 / (total / m)
k = int(4 * sigma)
w = np.exp(-0.5 * (np.arange(-k, k + 1) / sigma) ** 2)
w /= w.sum()
ext = np.concatenate([hz[-k:], hz, hz[:k]])
sm = np.convolve(ext, w, mode="valid")
zn = np.interp(s[:-1], np.append(sg, total), np.append(sm, sm[0]))
zn -= zn[0]
g = np.gradient(sm, total / m)
print("length", total, "z range", zn.min(), zn.max())
print("max grade %", 100 * np.abs(g).max(), "mean abs %", 100 * np.abs(g).mean())
rows = []
for i in range(n):
  a, b = xy[i], xy[(i + 1) % n]
  za, zb = zn[i], zn[(i + 1) % n] if i + 1 < n else zn[0]
  L = float(np.hypot(*(b - a)))
  parts = max(1, int(math.ceil(L / 25.0)))
  for k in range(parts):
    t = k / parts
    rows.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                 za + (zb - za) * t))
with open("nordschleife.csv", "w") as f:
  for x, y, z in rows:
    f.write(f"{x:.2f},{y:.2f},{z:.2f}\n")
print("rows", len(rows))
