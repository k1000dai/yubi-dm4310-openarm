"""Execute the neutral recipe with OCP and assemble the complete model in design frame D. Writes BREP cache + STEP files."""
import sys, os, json, math
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
import recipe as RC
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir

YC = "/home/claude/work/yubi_cache"
OC = "/home/claude/work/oa_cache"
OUT = "/home/claude/work/dmD"
P = RC.P
M = RC.M
A2D = RC.A2D


def rd(path):
    s = TopoDS_Shape()
    BRepTools.Read_s(s, path, BRep_Builder())
    return s


def yubiD(inst):
    return C.translate(rd(f"{YC}/{inst}.brep"), *A2D)


def region_solid(op):
    k = op["kind"]
    if k == "cyl_y":
        return C.cyl(op["x"], op["z"], op["r"], op["y0"], op["y1"])
    if k == "rect_y":
        return C.box(op["x0"], op["y0"], op["z0"], op["x1"], op["y1"], op["z1"])
    if k == "poly_y":
        return C.prism(op["pts"], op["y0"], op["y1"])
    if k == "cyl_z":
        return C.cyl_axis((op["x"], op["y"], op["z0"]), (0, 0, 1), op["r"], op["z1"] - op["z0"])
    if k == "cyl_x":
        return C.cyl_axis((op["x0"], op["y"], op["z"]), (1, 0, 0), op["r"], op["x1"] - op["x0"])
    if k == "circle_clip_y":
        c = C.cyl(op["x"], op["z"], op["r"], op["y0"], op["y1"])
        return C.common(c, C.box(op["x"] - op["r"] - 1, op["y0"] - 1, op["z"] - op["r"] - 1, op["x"] + op["r"] + 1, op["y1"] + 1, op["zmax"]))
    if k == "circle_strip_y":
        c = C.cyl(op["x"], op["z"], op["r"], op["y0"], op["y1"])
        return C.common(c, C.box(op["x0"], op["y0"] - 1, op["z"] - op["r"] - 1, op["x1"], op["y1"] + 1, op["z"] + op["r"] + 1))
    if k == "cone_y":
        ax = gp_Ax2(gp_Pnt(op["x"], op["y0"], op["z"]), gp_Dir(0, 1, 0))
        return BRepPrimAPI_MakeCone(ax, op["r0"], op["r1"], op["y1"] - op["y0"]).Shape()
    raise ValueError(k)


def run_ops(ops, base=None):
    body = base
    for op in ops:
        s = region_solid(op)
        if op["op"] == "new":
            body = s
        elif op["op"] == "join":
            body = C.fuse(body, s)
        elif op["op"] == "cut":
            body = C.cut(body, s)
        op["v"] = round(C.volume(body), 3)
    return C.clean(body)


def bolt_y(x, z, y_head_top, d, length, head_d, head_h):
    head = C.cyl(x, z, head_d / 2, y_head_top - head_h, y_head_top)
    shank = C.cyl(x, z, d / 2, y_head_top - head_h - length, y_head_top - head_h)
    return C.fuse(head, shank)


def w2d_trsf():
    """OpenArm right-arm CAD world -> D:  X_D = x_W + 152.5 ; Y_D = z_W + 95 ; Z_D = -y_W + 261"""
    return C.trsf_from_matrix([[1, 0, 0], [0, 0, 1], [0, -1, 0]], [152.5, 95.0, 261.0])


def motor():
    m = rd(f"{OC}/0138.brep")
    s = C.transformed(m, C.trsf_from_matrix([[1, 0, 0], [0, 0, -1], [0, 1, 0]], [M[0] + 134.5, P["y_rotor"] - 103.9, M[1] - 193.0]))
    return C.rotate_y(s, M[0], M[1], -(P["bolt_ang0"] - 30.0))


DROP = set(["NAUO1", "NAUO2", "NAUO3", "NAUO4"] + [f"NAUO{i}" for i in range(50, 63)] + [f"NAUO{i}" for i in range(69, 86)]
           + ["NAUO25", "NAUO27", "NAUO31", "NAUO32", "NAUO33", "NAUO34", "NAUO35", "NAUO36"])


def build(verbose=True):
    rec = RC.build_recipe()
    parts = []  # dict(name, key, group, shape)
    idx = json.load(open(f"{YC}/index.json"))
    for it in idx:
        if it["inst"] in DROP:
            continue
        parts.append(dict(name=it["name"], key=it["inst"], group="yubi_keep", shape=yubiD(it["inst"])))
    case = run_ops(rec["CASE_DM4310"], base=yubiD("NAUO4"))
    hub0 = run_ops(rec["MOTOR HUB_DM4310"])
    hub = C.rotate_y(hub0, M[0], M[1], P["gear_phase"])
    link = run_ops(rec["LINK_J7"])
    parts += [dict(name="CASE_DM4310", key="CASE_DM", group="new", shape=case),
              dict(name="MOTOR HUB_DM4310", key="HUB", group="new", shape=hub),
              dict(name="LINK_J7", key="LINK", group="new", shape=link),
              dict(name="DM-J4310-2EC", key="MOTOR", group="motor", shape=motor())]
    dR = (-30.0, 0.0, 0.0)
    parts.append(dict(name="SSFRHQ8-20-F6-P5-T6-Q5-KC8-A12", key="SHAFT_R", group="std_added", shape=C.rotate_y(C.translate(yubiD("NAUO7"), *dR), P["Rx"], P["Sz"], 30.0)))
    parts.append(dict(name="MTA05-13ZZ DBS", key="BRG_R", group="std_added", shape=C.translate(yubiD("NAUO5"), *dR)))
    parts.append(dict(name="WSSAB10-5-1", key="WSH_R", group="std_added", shape=C.translate(yubiD("NAUO6"), *dR)))
    dM = (M[0] - P["Rx"], 0.0, M[1] - P["Sz"])
    g3 = C.rotate_y(C.translate(yubiD("NAUO8"), dM[0], -P["gear_drop"], dM[2]), M[0], M[1], P["gear_phase"])
    # 3rd-gear key: KES3-8 (both ends round) lying on the floor of the closed keyway, centred in it.
    # JIS depth 1.8 in the shaft leaves 0.2 under the roof of the gear keyway.
    ky0 = P["y_key_slot0"] + (P["key_slot_len"] - P["key_len"]) / 2
    kx1 = M[0] - (4.0 - P["key_t1"]); kx0 = kx1 - 3.0
    k3 = C.box(kx0, ky0 + 1.5, M[1] - 1.5, kx1, ky0 + P["key_len"] - 1.5, M[1] + 1.5)
    for yc in (ky0 + 1.5, ky0 + P["key_len"] - 1.5):
        k3 = C.fuse(k3, C.cyl_axis((kx0, yc, M[1]), (1, 0, 0), 1.5, 3.0))
    k3 = C.rotate_y(C.clean(k3), M[0], M[1], P["gear_phase"])
    parts.append(dict(name="GEAKB1.0-30-6-B-8N-QFC17-M3-LL", key="GEAR3", group="std_added", shape=g3))
    parts.append(dict(name="KES3-8", key="KEY3", group="std_added", shape=k3))
    yb = P["y_link0"]
    parts.append(dict(name="MTA05-13ZZ DBS", key="BRG_HUB", group="std_added", shape=C.translate(yubiD("NAUO16"), dM[0], yb - (867.6 - 833.0), dM[2])))
    parts.append(dict(name="WSSAB10-5-1", key="WSH_HUB", group="std_added", shape=C.translate(yubiD("NAUO19"), dM[0], (yb - 1.0) - (866.5 - 833.0), dM[2])))
    sb = RC.stator_bolts()
    for i, (x, z) in enumerate(sb):
        if i < 2:
            parts.append(dict(name="CBSTNR3-8", key=f"SB{i+1}", group="std_added", shape=bolt_y(x, z, P["y_floor"] + 0.8, 3.0, 8.0, 6.0, 0.8)))
        else:
            parts.append(dict(name="CBE3-30", key=f"SB{i+1}", group="std_added", shape=bolt_y(x, z, yb + P["t_link"] - 0.3, 3.0, 30.0, 5.5, 3.0)))
    for i, (x, z) in enumerate(RC.hub_bolts_design()):
        b = C.rotate_y(bolt_y(x, z, P["y_hub_top"] - 0.2, 3.0, 8.0, 6.0, 0.8), M[0], M[1], P["gear_phase"])
        parts.append(dict(name="CBSTNR3-8", key=f"RB{i+1}", group="std_added", shape=b))
    for i, dz in enumerate((-10.0, 0.0, 10.0)):
        parts.append(dict(name="CBE3-10", key=f"JB{i+1}", group="std_added", shape=bolt_y(0.0, dz, yb + P["t_link"] - 0.5, 3.0, 10.0, 5.5, 3.0)))
    # OpenArm wrist context
    T = w2d_trsf()
    oidx = json.load(open(f"{OC}/index.json"))
    k = 0
    for it in oidx:
        g, nm, bb = it["group"], it["name"], it["bbox"]
        keep = None
        if g == "J6":
            keep = "ctx_J6"
        elif g == "J7":
            keep = "ctx_J7"
        elif g == "end-efector_v2.0" and (nm.startswith("end-efector_J7_joint_B") or (nm.startswith("CBE3-8") and bb[1] > 240)):
            keep = "ctx_jointB"
        if keep:
            parts.append(dict(name=nm, key=f"ctx{k:03d}", group=keep, shape=C.transformed(rd(f"{OC}/{it['file']}"), T)))
            k += 1
    if verbose:
        for p in parts:
            if p["group"] in ("new", "motor"):
                bb = C.bbox(p["shape"])
                print(f"{p['key']:8s} {p['name']:20s} vol={C.volume(p['shape']):9.1f} solids={C.nsolids(p['shape'])} X[{bb[0]:.2f},{bb[3]:.2f}] Y[{bb[1]:.2f},{bb[4]:.2f}] Z[{bb[2]:.2f},{bb[5]:.2f}]")
    return parts, dict(hub_unrotated=hub0)


if __name__ == "__main__":
    parts, extra = build()
    os.makedirs(OUT, exist_ok=True)
    for p in parts:
        BRepTools.Write_s(p["shape"], f"{OUT}/{p['key']}.brep")
    BRepTools.Write_s(extra["hub_unrotated"], f"{OUT}/HUB_unrotated.brep")
    json.dump([{k: v for k, v in p.items() if k != "shape"} for p in parts], open(f"{OUT}/index.json", "w"))
    print("parts", len(parts))
