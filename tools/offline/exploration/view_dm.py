import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import rc
import mk_mesh
from PIL import Image, ImageDraw

comps = mk_mesh.load()


def col(c, i):
    g = c["group"]
    k = c["inst"]
    if g.startswith("ctx"):
        return (170, 172, 178)
    if k == "CASE_DM":
        return (235, 140, 50)
    if k == "LINK":
        return (70, 130, 220)
    if k == "HUB":
        return (60, 190, 120)
    if k == "MOTOR":
        return (70, 70, 75)
    if k in ("GEAR3", "KEY3", "BRG_HUB", "WSH_HUB", "SHAFT_R", "BRG_R", "WSH_R"):
        return (210, 200, 60)
    if g == "new":
        return (200, 60, 60)
    return (120, 125, 135)


def view(name, right, up, bounds, skip=None, scale=5):
    sc = rc.Scene(comps, skip=skip)
    im, _ = rc.ortho(sc, right, up, bounds, scale=scale, colors=col)
    im.save(f"/home/claude/work/dm_{name}.png")
    return im


# side view from robot-right (-x side): right=+z (finger tips), up=+y (camera)
view("side", (0, 0, 1), (0, 1, 0), (1100, 1385, 785, 925))
# top view (from camera side, looking -y): right=+z, up=+x ; toward = z x x = +y
view("top", (0, 0, 1), (1, 0, 0), (1100, 1385, 800, 905))
# bottom view (looking +y): right=+z, up=-x ; toward = z x (-x) = -y
view("bottom", (0, 0, 1), (-1, 0, 0), (1100, 1385, -905, -800))
# top view without upper plate / link / fingers: show gear train
hide = lambda c: c["name"].startswith("UPPER PLATE") or c["inst"] == "LINK" or c["name"].startswith("FINGER ATT") or c["name"].startswith("FLAP") or c["name"].startswith("USB CAM") or c["name"].startswith("PAD") or c["name"].startswith("RUBBER") or c["group"].startswith("ctx") or c["name"].startswith("CB") or c["inst"] in ("BRG_HUB", "WSH_HUB", "NAUO16", "NAUO17", "NAUO18", "NAUO19")
view("gears", (0, 0, 1), (1, 0, 0), (1205, 1295, 805, 892), skip=hide, scale=10)
print("ok")
