"""Extract the right-arm wrist (J6, J7, stock end effector) solids from OpenArm_2.0.STEP into a BREP cache."""
import sys, os, json, pickle
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
from OCP.BRepTools import BRepTools

OUT = "/home/claude/work/oa_cache"
os.makedirs(OUT, exist_ok=True)
comps = C.load_named("/home/claude/dl/openarm_cad/OpenArm_2.0.STEP")
keep = ("OpenArm_2.0/openarm_v2.0/J6", "OpenArm_2.0/openarm_v2.0/J7", "OpenArm_2.0/openarm_v2.0/end-efector_v2.0", "OpenArm_2.0/openarm_v2.0/J3-J5")
index = []
k = 0
for (nm, inst, pth, sh) in comps:
    if not any(pth == p or pth.startswith(p + "/") for p in keep):
        continue
    grp = pth.split("/")[2]
    fn = f"{k:04d}.brep"
    BRepTools.Write_s(sh, os.path.join(OUT, fn))
    bb = C.bbox(sh).round(2).tolist()
    index.append({"file": fn, "name": nm, "inst": inst, "group": grp, "bbox": bb})
    k += 1
json.dump(index, open(os.path.join(OUT, "index.json"), "w"), indent=0)
print("saved", k)
