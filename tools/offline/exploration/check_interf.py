"""Pairwise interference check: new parts vs everything (YUBI kept parts + OpenArm wrist context)."""
import sys, json, itertools
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
from design import rd

D = "/home/claude/work/dm"
parts = json.load(open(f"{D}/index.json"))
ctx = json.load(open(f"{D}/ctx_index.json"))
items = []
for p in parts:
    items.append((p["key"], p["name"], p["group"], rd(f"{D}/{p['key']}.brep")))
for p in ctx:
    items.append((p["key"], p["name"], "ctx:" + p["group"], rd(f"{D}/{p['key']}.brep")))
bbs = [C.bbox(s) for _, _, _, s in items]


def overlap(a, b, tol=0.0):
    return all(a[i] < b[i + 3] - tol and b[i] < a[i + 3] - tol for i in range(3))


EXPECT = set()
res = []
for i, j in itertools.combinations(range(len(items)), 2):
    gi, gj = items[i][2], items[j][2]
    if gi != "new" and gj != "new":
        continue
    if not overlap(bbs[i], bbs[j]):
        continue
    try:
        v = C.volume(C.common(items[i][3], items[j][3]))
    except Exception as e:
        v = -1
    if abs(v) > 0.02:
        res.append((v, items[i][0], items[i][1], items[j][0], items[j][1]))
for v, ki, ni, kj, nj in sorted(res, reverse=True):
    print(f"{v:9.2f} mm3  {ki:10s} {ni:32s} x {kj:10s} {nj}")
print("pairs with interference:", len(res))
