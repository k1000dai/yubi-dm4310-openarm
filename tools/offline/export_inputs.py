"""Export the STEP inputs for the Fusion build (design frame D) + offline reference of the new parts."""
import sys, os, json
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
import verify as V
import recipe as RC
from build_ocp import yubiD, rd, OUT

DST = "/mnt/user-data/outputs/yubi_dm4310_openarm/src"
os.makedirs(DST, exist_ok=True)
parts = V.load_parts()


def grp(g):
    return [(p["name"], p["shape"], None) for p in parts if p["group"] == g]


C.write_step_assembly(grp("yubi_keep"), f"{DST}/YUBI_kept_parts.step", "YUBI_kept_parts (unchanged, from Toyota yubi-hw)")
C.write_step_assembly(grp("std_added"), f"{DST}/added_standard_parts.step", "added_standard_parts")
C.write_step_assembly([("DM-J4310-2EC V1.1", p["shape"], (0.12, 0.12, 0.13)) for p in parts if p["group"] == "motor"], f"{DST}/DM-J4310-2EC_placed.step", "DM-J4310-2EC")
ctx = [(p["name"], p["shape"], (0.72, 0.73, 0.76)) for p in parts if p["group"].startswith("ctx")]
C.write_step_assembly(ctx, f"{DST}/OpenArm2_wrist_context.step", "OpenArm2.0_wrist_context (J6,J7,joint_B - reference only)")
C.write_step(yubiD("NAUO4"), f"{DST}/CASE_original_placed.step")
ref = [(p["name"] + "_REF", p["shape"], None) for p in parts if p["group"] == "new"]
C.write_step_assembly(ref, f"{DST}/REF_new_parts_offline.step", "REF_new_parts_offline")
vols = {p["name"]: round(C.volume(p["shape"]), 2) for p in parts if p["group"] == "new"}
vols["MOTOR HUB_DM4310"] = round(C.volume(rd(f"{OUT}/HUB_unrotated.brep")), 2)
bbs = {p["name"]: [round(float(v), 3) for v in C.bbox(p["shape"])] for p in parts if p["group"] == "new"}
rec = json.load(open("/home/claude/work/recipe.json"))
rec["ref_volumes_mm3"] = vols
rec["ref_bbox_mm"] = bbs
json.dump(rec, open(f"{DST}/recipe.json", "w"), indent=1)
for f in sorted(os.listdir(DST)):
    print(f, os.path.getsize(f"{DST}/{f}"))
