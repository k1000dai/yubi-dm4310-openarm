"""Verification of the D-frame model (dmD/): interference, camera-view invariance, wrist sweep clearance."""
import sys, json, itertools, math
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
import recipe as RC
import rc
import trimesh
from trimesh.collision import CollisionManager
from PIL import Image
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder

D = "/home/claude/work/dmD"
YC = "/home/claude/work/yubi_cache"
OC = "/home/claude/work/oa_cache"
A2D = np.array(RC.A2D)
P = RC.P


def rd(path):
    s = TopoDS_Shape()
    BRepTools.Read_s(s, path, BRep_Builder())
    return s


def load_parts():
    idx = json.load(open(f"{D}/index.json"))
    for p in idx:
        p["shape"] = rd(f"{D}/{p['key']}.brep")
    return idx


# ---------------------------------------------------------------- 1. interference
def interference(parts, verbose=True):
    bbs = [C.bbox(p["shape"]) for p in parts]

    def ov(a, b):
        return all(a[i] < b[i + 3] and b[i] < a[i + 3] for i in range(3))
    res = []
    for i, j in itertools.combinations(range(len(parts)), 2):
        gi, gj = parts[i]["group"], parts[j]["group"]
        if gi.startswith("ctx") and gj.startswith("ctx"):
            continue
        if gi == "yubi_keep" and gj == "yubi_keep":
            continue
        if not ov(bbs[i], bbs[j]):
            continue
        v = C.volume(C.common(parts[i]["shape"], parts[j]["shape"]))
        if v > 0.02:
            res.append((v, parts[i]["key"], parts[i]["name"], parts[j]["key"], parts[j]["name"]))
    res.sort(reverse=True)

    def expected(r):
        v, ki, ni, kj, nj = r
        names = {ni, nj}
        keys = {ki, kj}
        if "DM-J4310-2EC" in names and (ki[:2] in ("RB", "SB") or kj[:2] in ("RB", "SB")):
            return "bolt in tapped hole"
        if (ki[:2] == "JB" or kj[:2] == "JB") and any("joint_B" in n for n in names):
            return "bolt in tapped hole"
        if "SB-264040" in names and "CASE_DM4310" in names:
            return "press-fit insert (same as original CASE)"
        if v < 0.5:
            return "zero-clearance fit (coincident faces)"
        return None
    bad = [r for r in res if expected(r) is None]
    if verbose:
        from collections import Counter
        cnt = Counter(expected(r) for r in res if expected(r))
        print("interference pairs:", len(res), "| expected:", dict(cnt), "| UNEXPECTED:", len(bad))
        for v, ki, ni, kj, nj in bad:
            print(f"   !! {v:8.2f} mm3  {ki} {ni}  x  {kj} {nj}")
    return res, bad


# ---------------------------------------------------------------- meshes
def meshes(parts, defl=0.05, ang=0.25):
    out = []
    for p in parts:
        V, F = C.mesh(p["shape"], defl, ang)
        out.append({"name": p["name"], "inst": p["key"], "group": p["group"], "V": V, "F": F})
    return out


def base_meshes():
    idx = json.load(open(f"{YC}/index.json"))
    out = []
    for it in idx:
        V, F = C.mesh(rd(f"{YC}/{it['file']}"), 0.05, 0.25)
        out.append({"name": it["name"], "inst": it["inst"], "group": "orig", "V": V + A2D, "F": F})
    return out


# ---------------------------------------------------------------- 2. camera view
CAM = np.array([854.07, 896.89, 1281.97]) + A2D
FWD = np.array([0, -0.17365, 0.98481])
UP = np.array([0, 0.98481, 0.17365])
RAX = np.array([P["Rx"], 0, P["Sz"]])
LAX = np.array([P["Lx"], 0, P["Sz"]])
MAX_ = np.array([P["Mx"], 0, P["Mz"]])
R_INST = {"NAUO3", "NAUO8", "NAUO10", "NAUO12", "NAUO14", "NAUO22", "NAUO42", "NAUO43", "NAUO46", "NAUO47", "NAUO63", "NAUO65", "NAUO66",
          "NAUO59", "NAUO60", "NAUO61", "NAUO62", "NAUO58", "SHAFT_R"}
L_INST = {"NAUO7", "NAUO9", "NAUO11", "NAUO13", "NAUO15", "NAUO23", "NAUO40", "NAUO41", "NAUO48", "NAUO49", "NAUO64", "NAUO67", "NAUO68"}
M_INST = {"GEAR3", "KEY3", "HUB", "RB1", "RB2", "RB3", "RB4", "RB5", "RB6"}


def roty(V, ax, deg):
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    Q = V - ax
    out = Q.copy()
    out[:, 0] = Q[:, 0] * c + Q[:, 2] * s
    out[:, 2] = -Q[:, 0] * s + Q[:, 2] * c
    return out + ax


def posed(comps, od):
    out = []
    for c in comps:
        V = c["V"]
        if c["inst"] in R_INST:
            V = roty(V, RAX, -od)
        elif c["inst"] in L_INST:
            V = roty(V, LAX, +od)
        elif c["inst"] in M_INST:
            V = roty(V, MAX_, +od)
        d = dict(c)
        d["V"] = V
        out.append(d)
    return out


def view_check(new, base, fov=200.0, size=900, angles=(0, 10, 20, 30, 39), tag="D", verbose=True):
    EQUIV = {"GEAR SHAFT": "SSFRHQ8-20-F6-P5-T6-Q5-KC8-A12"}
    for c in base:
        c["vname"] = EQUIV.get(c["name"], c["name"])
    for c in new:
        c["vname"] = c["name"]
    lut = {n: i for i, n in enumerate(sorted({c["vname"] for c in base} | {c["vname"] for c in new}))}
    skip = lambda c: "USB CAMERA" in c["name"]
    tot = 0
    total_px = 0
    keep = None
    allnew = set()
    for od in angles:
        pb, pn = posed(base, od), posed(new, od)
        imb, idb = rc.fisheye(rc.Scene(pb, skip=skip), CAM, FWD, UP, size=size, fov_deg=fov)
        imn, idn = rc.fisheye(rc.Scene(pn, skip=skip), CAM, FWD, UP, size=size, fov_deg=fov)
        nb = np.array([lut[c["vname"]] for c in pb] + [-1])[idb]
        nn = np.array([lut[c["vname"]] for c in pn] + [-1])[idn]
        diff = nb != nn
        n = int(diff.sum())
        tot += n
        r = size / 2
        yy, xx = np.mgrid[0:size, 0:size]
        total_px += int((((xx + 0.5 - r) ** 2 + (yy + 0.5 - r) ** 2) <= r * r).sum())
        seen_new = sorted({pn[i]["name"] for i in np.unique(idn[idn >= 0]) if pn[i]["group"] != "yubi_keep"})
        allnew |= set(seen_new)
        if verbose:
            print(f"   finger opening {od:2d} deg: {n} differing px ; non-original parts in view: {seen_new}")
        if keep is None or od == 30:
            keep = (imb, imn, diff, od)
    imb, imn, diff, od = keep
    w = imb.width
    canvas = Image.new("RGB", (3 * w, w), (255, 255, 255))
    canvas.paste(imb, (0, 0))
    canvas.paste(imn, (w, 0))
    d = np.array(imn).copy()
    d[diff] = (255, 0, 255)
    canvas.paste(Image.fromarray(d), (2 * w, 0))
    canvas.save(f"/home/claude/work/view_compare_{tag}.png")
    print(f"camera view: {tot} differing px of {total_px} ray-cast px ({100.0 * tot / total_px:.5f} %), FOV {fov} deg; new parts ever visible: {sorted(allnew)}")
    return tot, total_px


# ---------------------------------------------------------------- 3. wrist sweep
def tmesh(shape, defl=0.15):
    V, F = C.mesh(shape, defl, 0.35)
    return trimesh.Trimesh(V, F, process=False)


def rot_about(pt, ax, deg):
    return trimesh.transformations.rotation_matrix(np.radians(deg), ax, pt)


def arm_groups():
    T = C.trsf_from_matrix([[1, 0, 0], [0, 0, 1], [0, -1, 0]], [152.5, 95.0, 261.0])
    idx = json.load(open(f"{OC}/index.json"))
    G = {"forearm": [], "cradle": [], "crank": [], "coupler": [], "stock": []}
    for it in idx:
        g, nm, bb = it["group"], it["name"], it["bbox"]
        if g == "J3-J5":
            if bb[1] > 450:
                continue
            k = "forearm"
        elif g == "J6":
            k = "forearm"
        elif g == "J7":
            cy = 0.5 * (bb[1] + bb[4])
            k = "coupler" if nm == "J7_D" else ("crank" if (nm == "J7_E" or cy > 300) else "cradle")
        else:
            if nm.startswith("end-efector_J7_joint_B") or (nm.startswith("CBE3-8") and bb[1] > 240) or "cover" in nm:
                continue
            k = "stock"
        G[k].append((nm, tmesh(C.transformed(rd(f"{OC}/{it['file']}"), T))))
    return G


def sweep(hand, G, label, q6s, q7s, verbose=True):
    piv = [0, 0, 0]
    j6m = [0, 0, -75.0]
    low = []
    gmin = (9e9, None)
    for q6 in q6s:
        Tc = rot_about(piv, [1, 0, 0], q6)
        Tk = rot_about(j6m, [1, 0, 0], q6)
        pin0 = np.array([0, -33.0, -75.0, 1.0])
        Tcp = trimesh.transformations.translation_matrix((Tk @ pin0 - pin0)[:3])
        fixed = CollisionManager()
        for i, (nm, m) in enumerate(G["forearm"]):
            fixed.add_object(f"FOREARM:{nm}#{i}", m)
        for i, (nm, m) in enumerate(G["cradle"]):
            fixed.add_object(f"CRADLE:{nm}#{i}", m, transform=Tc)
        for i, (nm, m) in enumerate(G["crank"]):
            fixed.add_object(f"CRANK:{nm}#{i}", m, transform=Tk)
        for i, (nm, m) in enumerate(G["coupler"]):
            fixed.add_object(f"COUPLER:{nm}#{i}", m, transform=Tcp)
        for q7 in q7s:
            Th = Tc @ rot_about(piv, [0, 1, 0], q7)
            hm = CollisionManager()
            for k, m in hand.items():
                hm.add_object(k, m, transform=Th)
            d, names = fixed.min_distance_other(hm, return_names=True)
            if d < 0.95:
                low.append((round(d, 2), q6, q7, names[1], names[0].split("#")[0]))
            if d < gmin[0]:
                gmin = (d, q6, q7, names)
    if verbose:
        print(f"   {label}: min clearance {gmin[0]:.2f} mm at J6={gmin[1]} J7={gmin[2]} ; poses below 0.95 mm: {low}")
    return low


def hand_groups(parts, mirror=False):
    out = {}
    for p in parts:
        if p["group"].startswith("ctx"):
            continue
        k = p["key"] if p["key"] in ("MOTOR", "CASE_DM", "LINK") else ("YUBI_HEAD" if p["group"] == "yubi_keep" else "SMALL")
        out.setdefault(k, []).append(tmesh(p["shape"]))
    out = {k: trimesh.util.concatenate(v) for k, v in out.items()}
    if mirror:
        mir = np.eye(4)
        mir[0, 0] = -1
        for v in out.values():
            v.apply_transform(mir)
            v.invert()
    return out


if __name__ == "__main__":
    what = sys.argv[1:] or ["interf", "view", "sweep"]
    parts = load_parts()
    if "interf" in what:
        interference(parts)
    if "view" in what:
        view_check(meshes(parts), base_meshes())
    if "sweep" in what:
        G = arm_groups()
        q6s = [-45, -40, -35, -25, -15, 0, 15, 25, 35, 40, 45]
        q7s = list(range(-90, 91, 15))
        sweep({"STOCK": trimesh.util.concatenate([m for _, m in G["stock"]])}, G, "stock OpenArm gripper", q6s, q7s)
        sweep(hand_groups(parts), G, "YUBI-DM (as designed) on right arm", q6s, q7s)
        sweep(hand_groups(parts, mirror=True), G, "YUBI-DM mirrored on right arm (= as designed on left arm)", q6s, q7s)
