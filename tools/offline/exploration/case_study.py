import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import render as R
import rc
import trimesh
from PIL import Image, ImageDraw

comps = R.load_npz("/home/claude/work/yubi_asm.npz")
case = [c for c in comps if c["name"] == "CASE"]
sc = rc.Scene(case)
b = (818, 890, 1246, 1290)
# top view: looking down -y. image right = +x? choose right=-x so that it's as seen from above with +z up: toward = right x up = (-x) x (+z) = +y OK
rc.ortho(sc, right=(-1, 0, 0), up=(0, 0, 1), bounds=(-890, -818, 1246, 1290), scale=10, out="/home/claude/work/case_top.png")
# bottom view: looking up +y: right = +x, up = +z -> toward = x x z = -y OK
rc.ortho(sc, right=(1, 0, 0), up=(0, 0, 1), bounds=(818, 890, 1246, 1290), scale=10, out="/home/claude/work/case_bottom.png")
# rear view (from -z looking +z): right=+x?, toward = right x up must be -z: (x) x (y) = +z -> use right=-x: (-x) x y = -z OK
rc.ortho(sc, right=(-1, 0, 0), up=(0, 1, 0), bounds=(-890, -818, 836, 864), scale=10, out="/home/claude/work/case_rear.png")
# sections at y levels
m = trimesh.Trimesh(case[0]["V"], case[0]["F"], process=True)
print("watertight", m.is_watertight, "volume", m.volume)
S = 10
for y in (840.2, 842.0, 844.5, 848.0, 852.0, 855.0, 858.0, 860.5):
    sec = m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
    im = Image.new("RGB", (int(72 * S), int(44 * S)), (255, 255, 255))
    dr = ImageDraw.Draw(im)
    if sec is not None:
        for ent in sec.entities:
            pts = sec.vertices[ent.points]
            xy = [((890 - p[0]) * S, (1290 - p[2]) * S) for p in pts]
            dr.line(xy, fill=(0, 0, 0), width=2)
    # mark shaft axes
    for (x, z, col) in ((839.07, 1270.57, (255, 0, 0)), (869.07, 1270.57, (0, 0, 255))):
        px, pz = (890 - x) * S, (1290 - z) * S
        dr.ellipse((px - 4, pz - 4, px + 4, pz + 4), outline=col)
    dr.text((5, 5), f"section y={y}  (view from above: +x left, +z up)", fill=(0, 0, 0))
    im.save(f"/home/claude/work/case_sec_{y}.png")
print("ok")
