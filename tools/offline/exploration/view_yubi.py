import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import render as R

comps = R.load_npz("/home/claude/work/yubi_asm.npz")
out = "/home/claude/work/"
# A-frame: x lateral, y up (camera side), z forward (fingers)
# side view from -x looking +x : image right = +z, up = +y
R.ortho(comps, right=(0, 0, 1), up=(0, 1, 0), scale=5, out=out + "yubi_side.png")
# top view (looking down -y): image right = +x? keep right=-x so that forward is up
R.ortho(comps, right=(-1, 0, 0), up=(0, 0, 1), scale=5, out=out + "yubi_top.png")
# bottom view (looking up +y)
R.ortho(comps, right=(1, 0, 0), up=(0, 0, 1), scale=5, out=out + "yubi_bottom.png")
# back view (looking +z from behind)
R.ortho(comps, right=(-1, 0, 0), up=(0, 1, 0), scale=5, out=out + "yubi_back.png")
# fisheye from the camera
cam = np.array([854.07, 896.89, 1281.97])
fwd = np.array([0, -0.1736, 0.9848])
up = np.array([0, 0.9848, 0.1736])
skip = lambda c: "USB CAMERA" in c["name"]
R.fisheye(comps, cam, fwd, up, size=900, fov_deg=180, step=0.12, skip=skip, out=out + "yubi_fisheye.png")
print("done")
