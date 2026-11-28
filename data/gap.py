from ordering import load
nodes, ways = load()
for wid, end in (("414785756", -1), ("799394521", 0)):
  nid = ways[wid][1][end]
  print(wid, nid, nodes.get(nid))
  for i, (t, nd) in ways.items():
    if nid in nd and i != wid:
      print("  touches", i, t, nd.index(nid), len(nd))
