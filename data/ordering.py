from __future__ import annotations
import glob
import xml.etree.ElementTree as ET

def load():
  nodes, ways = {}, {}
  for f in glob.glob("osm_*.xml"):
    for el in ET.parse(f).getroot():
      if el.tag == "node":
        nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
      elif el.tag == "way":
        tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
        ways[el.get("id")] = (tags, [n.get("ref") for n in el.findall("nd")])
  return nodes, ways

if __name__ == "__main__":
  nodes, ways = load()
  sel = {i: w for i, w in ways.items()
         if w[0].get("highway") == "raceway" and w[0].get("access") == "private"}
  start = {}
  for i, (t, nd) in sel.items():
    start.setdefault(nd[0], []).append(i)
  ends = {nd[-1]: i for i, (t, nd) in sel.items()}
  print(len(sel), "ways")
  for i, (t, nd) in sel.items():
    outs = start.get(nd[-1], [])
    ins = [j for j, (_, n2) in sel.items() if n2[-1] == nd[0]]
    if len(outs) != 1 or len(ins) != 1:
      print(i, t.get("name"), "outs", outs, "ins", ins)
