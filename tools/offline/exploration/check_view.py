"""Camera-view invariance check: original YUBI (Dynamixel) vs DM-J4310 conversion on the OpenArm wrist.
Ray-casts an equidistant fisheye from the ELP lens position and compares, pixel by pixel, WHICH part is seen."""
import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import rc, render as R, mk_mesh
from PIL import Image

CAM = np.array([854.07, 896.89, 1281.97])
FWD = np.array([0, -0.17365, 0.98481])
UP = np.array([0, 0.98481, 0.17365])
RAX = np.array([839.07, 0, 1270.57])
LAX = np.array([869.07, 0, 1270.57])
MAX_ = np.array([838.17, 0, 1240.584])
R_INST = {"NAUO3", "NAUO8", "NAUO10", "NAUO12", "NAUO14", "NAUO22", "NAUO42", "NAUO43", "NAUO46", "NAUO47", "NAUO63", "NAUO65", "NAUO66",
          "NAUO59", "NAUO60", "NAUO61", "NAUO62", "NAUO58", "SHAFT_R"}
L_INST = {"NAUO7", "NAUO9", "NAUO11", "NAUO13", "NAUO15", "NAUO23", "NAUO40", "NAUO41", "NAUO48", "NAUO49", "NAUO64", "NAUO67", "NAUO68"}
M_INST = {"GEAR3", "KEY3", "HUB", "RB1", "RB2", "RB3", "RB4", "RB5", "RB6"}


def roty(V, ax, deg):
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    P = V - ax
    out = P.copy()
    out[:, 0] = P[:, 0] * c + P[:, 2] * s
    out[:, 2] = -P[:, 0] * s + P[:, 2] * c
    return out + ax


def posed(comps, open_deg):
    out = []
    for c in comps:
        V = c["V"]
        if c["inst"] in R_INST:
            V = roty(V, RAX, -open_deg)
        elif c["inst"] in L_INST:
            V = roty(V, LAX, +open_deg)
        elif c["inst"] in M_INST:
            V = roty(V, MAX_, +open_deg)
        d = dict(c)
        d["V"] = V
        out.append(d)
    return out


def name_map(comps, ids):
    lut = {n: i for i, n in enumerate(sorted({c["name"] for c in comps}))}
    arr = np.array([lut[c["name"]] for c in comps] + [-1])
    return arr[ids], lut


def run(new_comps=None, fov=200.0, size=900, angles=(0, 15, 30, 45, 60), tag="dm", verbose=True):
    base = R.load_npz("/home/claude/work/yubi_asm.npz")
    for c in base:
        c["group"] = "orig"
    new = new_comps if new_comps is not None else mk_mesh.load()
    skip = lambda c: "USB CAMERA" in c["name"]
    allnames = sorted({c["name"] for c in base} | {c["name"] for c in new})
    lut = {n: i for i, n in enumerate(allnames)}
    total_diff = 0
    worst = None
    for od in angles:
        pb = posed(base, od)
        pn = posed(new, od)
        sb = rc.Scene(pb, skip=skip)
        sn = rc.Scene(pn, skip=skip)
        imb, idb = rc.fisheye(sb, CAM, FWD, UP, size=size, fov_deg=fov)
        imn, idn = rc.fisheye(sn, CAM, FWD, UP, size=size, fov_deg=fov)
        nb = np.array([lut[c["name"]] for c in pb] + [-1])[idb]
        nn = np.array([lut[c["name"]] for c in pn] + [-1])[idn]
        diff = nb != nn
        n = int(diff.sum())
        total_diff += n
        if verbose:
            seen_new = sorted({pn[i]["name"] + "/" + pn[i]["inst"] for i in np.unique(idn[idn >= 0]) if pn[i]["group"] != "yubi_keep"})
            print(f"open={od:2d} deg: differing pixels = {n} of {int((idb >= -1).sum())}; non-original parts visible: {seen_new}")
            if n:
                ys, xs = np.nonzero(diff)
                vals, cnt = np.unique(idn[diff], return_counts=True)
                print("   new-view parts at differing px:", [(pn[v]["name"] + "/" + pn[v]["inst"] if v >= 0 else "background", int(k)) for v, k in zip(vals, cnt)])
                vals, cnt = np.unique(idb[diff], return_counts=True)
                print("   orig-view parts at differing px:", [(pb[v]["name"] if v >= 0 else "background", int(k)) for v, k in zip(vals, cnt)])
        if worst is None or n >= worst[0]:
            worst = (n, od, imb, imn, diff)
    n, od, imb, imn, diff = worst
    w = imb.width
    canvas = Image.new("RGB", (3 * w, w), (255, 255, 255))
    canvas.paste(imb, (0, 0))
    canvas.paste(imn, (w, 0))
    d = np.array(imn).copy()
    d[diff] = (255, 0, 255)
    canvas.paste(Image.fromarray(d), (2 * w, 0))
    canvas.save(f"/home/claude/work/view_compare_{tag}.png")
    return total_diff


if __name__ == "__main__":
    t = run()
    print("TOTAL differing pixels:", t)
