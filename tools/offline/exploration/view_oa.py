import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import render as R

comps = R.load_npz("/home/claude/work/oa_wrist.npz")
out = "/home/claude/work/"
skipc = lambda c: "cover" in c["name"]
# W frame: Y up, Z front, X: robot-left.  Side view from robot's right side (looking +X): image right = +Z (front), up = +Y
R.ortho(comps, right=(0, 0, 1), up=(0, 1, 0), scale=5, skip=skipc, out=out + "oa_side.png")
# Front view (looking from front toward -Z): image right = -X?  viewer looks along -Z: right = +X, up = +Y gives fwd = X x Y = +Z toward viewer
R.ortho(comps, right=(1, 0, 0), up=(0, 1, 0), scale=5, skip=skipc, out=out + "oa_front.png")
# Back view (viewer behind, looking +Z): right = -X
R.ortho(comps, right=(-1, 0, 0), up=(0, 1, 0), scale=5, skip=skipc, out=out + "oa_back.png")
print("ok")
