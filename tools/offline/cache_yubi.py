import sys, os, json
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
from OCP.BRepTools import BRepTools

OUT = "/home/claude/work/yubi_cache"
os.makedirs(OUT, exist_ok=True)
comps = C.load_named("/home/claude/dl/yubi-hw/STEP/gripper/YUBI Gripper Assy_Dynamixel_ver2.STEP")
index = []
for k, (nm, inst, pth, sh) in enumerate(comps):
    fn = f"{inst}.brep"
    BRepTools.Write_s(sh, os.path.join(OUT, fn))
    index.append({"file": fn, "name": nm, "inst": inst, "bbox": C.bbox(sh).round(2).tolist(), "vol": round(C.volume(sh), 1)})
json.dump(index, open(os.path.join(OUT, "index.json"), "w"), indent=0)
print("saved", len(index))
