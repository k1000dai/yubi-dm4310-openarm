"""YUBI gripper -> DM-J4310-2EC drive, direct mount on OpenArm 2.0 (J7 joint_B).  Offline reference model (OCP).

All geometry is expressed in the YUBI assembly frame "A" (x lateral, y toward camera, z toward finger tips).
"""
import sys, os, json, math
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir, gp_Trsf, gp_Ax1, gp_Vec

YC = "/home/claude/work/yubi_cache"
OC = "/home/claude/work/oa_cache"

# ------------------------------------------------------------------ parameters
P = dict(
    Rx=839.07, Lx=869.07, Sz=1270.57,           # finger shaft axes (x, z)
    CLx=854.07,                                  # symmetry plane
    y_bot=839.5, y_floor=843.5, y_case_top=861.5,
    Mx=838.17, Mz=1240.584,                      # motor / 3rd gear axis  (30.0 mm from R shaft)
    gear_drop=1.5,                               # 3rd gear sits 1.5 mm lower than the finger gears
    r_motor=28.5,
    r_well_lo=18.5, y_well_step=852.5, r_well_hi=16.6,
    y_link0=862.0, t_link=6.5,
    bolt_ang0=58.3,                              # stator bolt pattern angle (deg, atan2(z,x) about M)
    d_j7=96.5,                                   # finger shafts -> J7 axis distance along z
    Y0=833.0,                                    # y_A of the OpenArm wrist centre plane (x_U = y_A - Y0)
)
P["J7x"] = P["CLx"]
P["J7z"] = P["Sz"] - P["d_j7"]
M = (P["Mx"], P["Mz"])
R_ = (P["Rx"], P["Sz"])
L_ = (P["Lx"], P["Sz"])


def rd(path):
    s = TopoDS_Shape()
    BRepTools.Read_s(s, path, BRep_Builder())
    return s


def yubi(inst):
    return rd(f"{YC}/{inst}.brep")


def bolt_y(x, z, y_head_top, d, length, head_d, head_h, down=True):
    """Simple cap bolt along Y. Head top at y_head_top; shank goes down (-Y) if down else up."""
    if down:
        head = C.cyl(x, z, head_d / 2, y_head_top - head_h, y_head_top)
        shank = C.cyl(x, z, d / 2, y_head_top - head_h - length, y_head_top - head_h)
    else:
        head = C.cyl(x, z, head_d / 2, y_head_top, y_head_top + head_h)
        shank = C.cyl(x, z, d / 2, y_head_top + head_h, y_head_top + head_h + length)
    return C.fuse(head, shank)


def stator_bolts():
    out = []
    for k in range(6):
        a = math.radians(P["bolt_ang0"] + 60 * k)
        out.append((P["Mx"] + 25 * math.cos(a), P["Mz"] + 25 * math.sin(a)))
    return out


def rotor_bolts(ang0=0.0):
    out = []
    for k in range(6):
        a = math.radians(ang0 + 60 * k)
        out.append((P["Mx"] + 13.5 * math.cos(a), P["Mz"] + 13.5 * math.sin(a)))
    return out


# ------------------------------------------------------------------ CASE_DM
def half_disc(r, zmax, n=120):
    """Polygon: disc of radius r about M clipped to z <= zmax."""
    a = math.degrees(math.asin(min(1.0, (zmax - P["Mz"]) / r)))
    pts = C.circle_pts(P["Mx"], P["Mz"], r, n=n, a0=180 - a, a1=360 + a)
    return pts


def build_case():
    case = yubi("NAUO4")
    yb, yf, yt = P["y_bot"], P["y_floor"], P["y_case_top"]
    # (B) fill Dynamixel output hole, remove the two rear bracket-insert bosses, fill the remaining (left) rear insert hole
    case = C.fuse(case, C.cyl(R_[0], R_[1], 11.0, yb, yf))
    for xb in (832.07, 876.07):
        case = C.cut(case, C.box(xb - 4.2, 841.3, 1253.57, xb + 4.2, 849.7, 1258.3))
    case = C.fuse(case, C.cyl_axis((876.07, 845.5, 1250.57), (0, 0, 1), 2.3, 3.0))
    # (C) R shaft bearing seat (mirror of the L side)
    case = C.fuse(case, C.cyl(R_[0], R_[1], 8.5, yf, 845.5))
    case = C.cut(case, C.cyl(R_[0], R_[1], 6.5, 840.7, 845.6), C.cyl(R_[0], R_[1], 3.5, yb - 0.1, 840.8))
    # (D) rear extension: floor + housing wall (same diameter as the motor)
    ext_lo = C.prism(half_disc(P["r_motor"], 1251.0), yb, yt)
    ext_hi = C.prism(half_disc(P["r_motor"], 1250.4), yt, P["y_link0"])
    case = C.fuse(case, ext_lo, ext_hi)
    # (E) gear well (stepped), open down to the motor
    case = C.cut(case, C.cyl(M[0], M[1], P["r_well_lo"], yb - 0.1, P["y_well_step"]),
                 C.cyl(M[0], M[1], P["r_well_hi"], P["y_well_step"] - 0.01, P["y_link0"] + 0.1))
    # stator bolt holes: B1,B2 inside the finger-gear cavity (short), B3..B6 through the housing wall (long)
    sb = stator_bolts()
    for i, (x, z) in enumerate(sb):
        case = C.cut(case, C.cyl(x, z, 1.7, yb - 0.1, P["y_link0"] + 0.1 if i >= 2 else yf + 0.1))
    # head relief for B2 next to the diagonal corner fillet (ultra-low head dia 6)
    case = C.cut(case, C.cyl(sb[1][0], sb[1][1], 3.6, yf, yf + 4.0))
    # set-screw access for the 3rd gear hub (radial, from the rear)
    y_ss = 850.5 - P["gear_drop"]
    case = C.cut(case, C.cyl_axis((M[0], y_ss, M[1] - P["r_motor"] - 0.1), (0, 0, 1), 2.3, P["r_motor"] - P["r_well_lo"] + 0.3))
    return C.clean(case)


# ------------------------------------------------------------------ MOTOR HUB (replaces GEAR SHAFT)
def build_hub():
    y0 = 840.5                       # rotor face
    yfl = 845.0                      # flange top = 3rd gear hub seat
    y8 = 862.0 - P["gear_drop"] - 0.3   # top of dia-8 section (0.3 below gear top face)
    ytip = y8 + 6.1
    hub = C.fuse(C.cyl(M[0], M[1], 17.0, y0, yfl), C.cyl(M[0], M[1], 4.0, yfl, y8), C.cyl(M[0], M[1], 2.5, y8, ytip))
    for (x, z) in rotor_bolts():
        hub = C.cut(hub, C.cyl(x, z, 1.7, y0 - 0.1, yfl + 0.1), C.cyl(x, z, 3.25, yfl - 1.0, yfl + 0.1))
    for k in (0, 1):                 # 2 x dia 4 dowel holes on PCD 24.3 (rotor has 3 at 30/150/270 deg)
        a = math.radians(30 + 120 * k)
        hub = C.cut(hub, C.cyl(M[0] + 12.15 * math.cos(a), M[1] + 12.15 * math.sin(a), 2.0, y0 - 0.1, yfl + 0.1))
    # key slot 3 wide, bottom 2.4 from axis, on the -x side (same side as the gear set screw)
    yk0 = 854.5 - P["gear_drop"]
    slot = C.fuse(C.box(M[0] - 4.2, yk0 + 1.5, M[1] - 1.5, M[0] - 2.4, y8 + 0.1, M[1] + 1.5),
                  C.cyl_axis((M[0] - 4.2, yk0 + 1.5, M[1]), (1, 0, 0), 1.5, 1.8))
    hub = C.cut(hub, slot)
    return C.clean(hub)


# ------------------------------------------------------------------ LINK_J7 plate
def hull_two_circles(c1, r1, c2, r2, n=64):
    """Convex hull polygon of two circles (x,z)."""
    pts = np.array(C.circle_pts(c1[0], c1[1], r1, n=n) + C.circle_pts(c2[0], c2[1], r2, n=n))
    # monotone chain
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(tuple(p))
    upper = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(tuple(p))
    return lower[:-1] + upper[:-1]


def build_link():
    y0 = P["y_link0"]
    y1 = y0 + P["t_link"]
    j7 = (P["J7x"], P["J7z"])
    c1 = (j7[0], j7[1] - 5.5)
    plate = C.prism(hull_two_circles(c1, 12.0, M, P["r_motor"]), y0, y1)
    # front trims: behind the UPPER PLATE rear face, and behind its right ear
    plate = C.cut(plate, C.box(700, y0 - 1, 1250.4, 1000, y1 + 1, 1400), C.box(700, y0 - 1, 1245.3, 829.8, y1 + 1, 1400))
    # joint_B interface: 3 x M3 (CBE3-10) in line along z, dia 8 x 1 spigot recess
    for dz in (-10.0, 0.0, 10.0):
        plate = C.cut(plate, C.cyl(j7[0], j7[1] + dz, 1.7, y0 - 0.1, y1 + 0.1), C.cyl(j7[0], j7[1] + dz, 3.25, y1 - 3.5, y1 + 0.1))
    plate = C.cut(plate, C.cyl(j7[0], j7[1], 4.03, y0 - 0.1, y0 + 1.15))
    # 4 long stator bolts (CBE3-30)
    for (x, z) in stator_bolts()[2:]:
        plate = C.cut(plate, C.cyl(x, z, 1.7, y0 - 0.1, y1 + 0.1), C.cyl(x, z, 3.25, y1 - 3.3, y1 + 0.1))
    # outboard bearing pocket for the hub tip (MTA05-13ZZ) + inner race relief
    plate = C.cut(plate, C.cyl(M[0], M[1], 6.5, y0 - 0.1, y0 + 5.0), C.cyl(M[0], M[1], 3.5, y0 + 4.9, y0 + 5.4))
    return C.clean(plate)


# ------------------------------------------------------------------ assembly
def w2a_trsf():
    """OpenArm CAD (right arm) world -> YUBI frame A.  x_A = x_W + c1 ; y_A = z_W + c2 ; z_A = -y_W + c3"""
    Rm = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    t = [P["CLx"] + 152.5, P["Y0"] + 95.0, P["J7z"] + 261.0]
    return C.trsf_from_matrix(Rm, t)


def motor_shape():
    """DM4310 from the OpenArm stock gripper, re-posed: output up at M, rotor face y=840.5."""
    m = rd(f"{OC}/0138.brep")
    # W: axis z through (-134.5,193), rotor face z=-103.9, output towards -z.  base map: x_W->x_A, y_W->z_A, z_W->-y_A
    Rm = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    t = [P["Mx"] + 134.5, 840.5 - 103.9, P["Mz"] - 193.0]
    s = C.transformed(m, C.trsf_from_matrix(Rm, t))
    # clock so the stator holes (30deg+k60 in W) land on bolt_ang0 (angle = atan2(z,x)); rotation about +Y by -psi
    psi = P["bolt_ang0"] - 30.0
    return C.rotate_y(s, P["Mx"], P["Mz"], -psi)


def build_all(verbose=True):
    parts = []   # (name, shape, color, group)
    drop = set(["NAUO1", "NAUO2", "NAUO3", "NAUO4"] + [f"NAUO{i}" for i in range(50, 63)] + [f"NAUO{i}" for i in range(69, 86)]
               + ["NAUO25", "NAUO27", "NAUO31", "NAUO32", "NAUO33", "NAUO34", "NAUO35", "NAUO36"])
    idx = json.load(open(f"{YC}/index.json"))
    for it in idx:
        if it["inst"] in drop:
            continue
        parts.append((it["name"], yubi(it["inst"]), None, "yubi_keep", it["inst"]))
    case = build_case()
    hub = build_hub()
    link = build_link()
    parts.append(("CASE_DM4310", case, (0.25, 0.25, 0.28), "new", "CASE_DM"))
    parts.append(("MOTOR HUB_DM4310", hub, (0.75, 0.75, 0.8), "new", "HUB"))
    parts.append(("LINK_J7", link, (0.8, 0.8, 0.85), "new", "LINK"))
    parts.append(("DM-J4310-2EC", motor_shape(), (0.15, 0.15, 0.15), "new", "MOTOR"))
    # R side: shaft D8, bottom bearing + washer (copies of the L side parts)
    parts.append(("SSFRHQ8-20-F6-P5-T6-Q5-KC8-A12", C.translate(yubi("NAUO7"), -30, 0, 0), None, "new", "SHAFT_R"))
    parts.append(("MTA05-13ZZ DBS", C.translate(yubi("NAUO5"), -30, 0, 0), None, "new", "BRG_R"))
    parts.append(("WSSAB10-5-1", C.translate(yubi("NAUO6"), -30, 0, 0), None, "new", "WSH_R"))
    # 3rd gear (copy of R gear) at M, lowered; key
    g3 = C.translate(yubi("NAUO8"), M[0] - R_[0], -P["gear_drop"], M[1] - R_[1])
    k3 = C.translate(yubi("NAUO63"), M[0] - R_[0], -P["gear_drop"], M[1] - R_[1])
    parts.append(("GEAKB1.0-30-6-B-8N-QFC17-M3-LL", g3, None, "new", "GEAR3"))
    parts.append(("KEG3-8", k3, None, "new", "KEY3"))
    # hub outboard bearing + washer (copies of an upper bearing/washer of the R shaft)
    dyb = P["y_link0"] - 867.6
    parts.append(("MTA05-13ZZ DBS", C.translate(yubi("NAUO16"), M[0] - R_[0], dyb + 0.0, M[1] - R_[1]), None, "new", "BRG_HUB"))
    parts.append(("WSSAB10-5-1", C.translate(yubi("NAUO19"), M[0] - R_[0], (P["y_link0"] - 1.0) - 866.5, M[1] - R_[1]), None, "new", "WSH_HUB"))
    # bolts
    sb = stator_bolts()
    for i, (x, z) in enumerate(sb):
        if i < 2:
            parts.append(("CBSTNR3-8", bolt_y(x, z, P["y_floor"] + 0.8, 3.0, 8.0, 6.0, 0.8), None, "new", f"SB{i+1}"))
        else:
            parts.append(("CBE3-30", bolt_y(x, z, P["y_link0"] + P["t_link"] - 0.3, 3.0, 30.0, 5.5, 3.0), None, "new", f"SB{i+1}"))
    for i, (x, z) in enumerate(rotor_bolts()):
        parts.append(("CBSTNR3-8", bolt_y(x, z, 845.0 - 0.2, 3.0, 8.0, 6.0, 0.8), None, "new", f"RB{i+1}"))
    for i, dz in enumerate((-10.0, 0.0, 10.0)):
        parts.append(("CBE3-10", bolt_y(P["J7x"], P["J7z"] + dz, P["y_link0"] + P["t_link"] - 0.5, 3.0, 10.0, 5.5, 3.0), None, "new", f"JB{i+1}"))
    if verbose:
        for nm, sh, col, grp, key in parts:
            if grp == "new":
                bb = C.bbox(sh)
                print(f"{key:8s} {nm:34s} vol={C.volume(sh):9.1f} solids={C.nsolids(sh)} bbox x[{bb[0]:.1f},{bb[3]:.1f}] y[{bb[1]:.1f},{bb[4]:.1f}] z[{bb[2]:.1f},{bb[5]:.1f}]")
    return parts


def openarm_context():
    """Arm-side parts (J6, J7 groups + joint_B) in frame A. returns list of (name, shape, group)."""
    idx = json.load(open(f"{OC}/index.json"))
    T = w2a_trsf()
    out = []
    for it in idx:
        g = it["group"]
        if g in ("J6", "J7") or (g == "end-efector_v2.0" and it["name"].startswith("end-efector_J7_joint_B")) or \
           (g == "end-efector_v2.0" and it["name"].startswith("CBE3-8") and it["bbox"][1] > 240):
            out.append((it["name"], C.transformed(rd(f"{OC}/{it['file']}"), T), g if g != "end-efector_v2.0" else "HANDSIDE"))
    return out


if __name__ == "__main__":
    parts = build_all()
    os.makedirs("/home/claude/work/dm", exist_ok=True)
    import pickle
    for nm, sh, col, grp, key in parts:
        BRepTools.Write_s(sh, f"/home/claude/work/dm/{key}.brep")
    json.dump([{"name": nm, "group": grp, "key": key} for nm, sh, col, grp, key in parts], open("/home/claude/work/dm/index.json", "w"))
    ctx = openarm_context()
    for i, (nm, sh, g) in enumerate(ctx):
        BRepTools.Write_s(sh, f"/home/claude/work/dm/ctx_{i:03d}.brep")
    json.dump([{"name": nm, "group": g, "key": f"ctx_{i:03d}"} for i, (nm, sh, g) in enumerate(ctx)], open("/home/claude/work/dm/ctx_index.json", "w"))
    print("parts", len(parts), "ctx", len(ctx))
