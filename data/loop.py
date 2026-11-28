from __future__ import annotations
import json, math
from ordering import load

nodes, ways = load()
sel = {i: w for i, w in ways.items()
       if w[0].get("highway") == "raceway" and w[0].get("access") == "private"}
start = {nd[0]: i for i, (t, nd) in sel.items()}
first = "41395652"
order, cur = [], first
while cur not in order:
  order.append(cur)
  cur = start[sel[cur][1][-1]]
print("loop ways", len(order), "of", len(sel), "closed", cur == first)
pts = []
for i in order:
  nd = sel[i][1]
  for k in nd[:-1]:
    pts.append(nodes[k])
lat0 = sum(p[0] for p in pts) / len(pts)
lon0 = sum(p[1] for p in pts) / len(pts)
R = 6371000.0
xy = [((p[1] - lon0) * math.pi / 180 * R * math.cos(math.radians(lat0)),
       (p[0] - lat0) * math.pi / 180 * R) for p in pts]
L = sum(math.dist(xy[i], xy[(i + 1) % len(xy)]) for i in range(len(xy)))
print("points", len(xy), "length m", round(L), "origin", lat0, lon0)
sig = sum(xy[i][0] * xy[(i + 1) % len(xy)][1] - xy[(i + 1) % len(xy)][0] * xy[i][1] for i in range(len(xy)))
print("signed area sign (positive = counter-clockwise):", sig > 0)
json.dump({"lat0": lat0, "lon0": lon0, "ll": pts, "xy": xy}, open("loop.json", "w"))
