"""Baseline camera visibility of the original YUBI gripper: which parts does the fisheye see, closed and open."""
import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import render as R

comps = R.load_npz("/home/claude/work/yubi_asm.npz")
CAM = np.array([854.07, 896.89, 1281.97])
FWD = np.array([0, -0.17365, 0.98481])
UP = np.array([0, 0.98481, 0.17365])
RAX = np.array([839.07, 0, 1270.57])
LAX = np.array([869.07, 0, 1270.57])

R_INST = {"NAUO3", "NAUO8", "NAUO10", "NAUO12", "NAUO14", "NAUO22", "NAUO42", "NAUO43", "NAUO46", "NAUO47", "NAUO63", "NAUO65", "NAUO66", "NAUO59", "NAUO60", "NAUO61", "NAUO62", "NAUO58"}
L_INST = {"NAUO7", "NAUO9", "NAUO11", "NAUO13", "NAUO15", "NAUO23", "NAUO40", "NAUO41", "NAUO48", "NAUO49", "NAUO64", "NAUO67", "NAUO68"}


def roty(V, ax, deg):
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    P = V - ax
    x = P[:, 0] * c + P[:, 2] * s
    z = -P[:, 0] * s + P[:, 2] * c
    out = P.copy()
    out[:, 0] = x
    out[:, 2] = z
    return out + ax


def posed(comps, open_deg):
    out = []
    for c in comps:
        V = c["V"]
        if c["inst"] in R_INST:
            V = roty(V, RAX, -open_deg)
        elif c["inst"] in L_INST:
            V = roty(V, LAX, +open_deg)
        out.append({"name": c["name"], "inst": c["inst"], "V": V, "F": c["F"]})
    return out


if __name__ == "__main__":
    skip = lambda c: "USB CAMERA" in c["name"]
    for od in (0, 25, 50):
        pc = posed(comps, od)
        im, ids = R.fisheye(pc, CAM, FWD, UP, size=900, fov_deg=190, step=0.12, skip=skip, out=f"/home/claude/work/base_fish_{od}.png", return_ids=True)
        names = {}
        vals, cnt = np.unique(ids[ids >= 0], return_counts=True)
        for v, n in zip(vals, cnt):
            names[pc[v]["name"]] = names.get(pc[v]["name"], 0) + int(n)
        print(f"open={od}deg visible parts (px):")
        for k, v in sorted(names.items(), key=lambda kv: -kv[1]):
            print(f"   {k:40s} {v}")
