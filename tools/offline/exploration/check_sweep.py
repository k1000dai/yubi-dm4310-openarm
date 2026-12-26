"""Wrist range-of-motion clearance: new YUBI-DM hand (and the stock gripper for reference) vs OpenArm J6/J7 structure.
J6: +-45 deg pitch about the X axis through the wrist centre; J7: +-90 deg about the Y_A axis (J7 motor axis)."""
import sys, json
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
import trimesh
from trimesh.collision import CollisionManager
from design import rd, P, w2a_trsf

D = "/home/claude/work/dm"
OC = "/home/claude/work/oa_cache"
J7x, J7z, Y0 = P["J7x"], P["J7z"], P["Y0"]


def tm(shape, defl=0.15):
    V, F = C.mesh(shape, defl, 0.35)
    return trimesh.Trimesh(V, F, process=False)


def rot_about(axis_point, axis_dir, deg):
    return trimesh.transformations.rotation_matrix(np.radians(deg), axis_dir, axis_point)


def load_groups():
    T = w2a_trsf()
    idx = json.load(open(f"{OC}/index.json"))
    forearm, cradle, crank, coupler, stock = [], [], [], [], []
    for it in idx:
        g, nm, bb = it["group"], it["name"], it["bbox"]
        sh = None
        if g == "J3-J5":
            if bb[1] > 450:
                continue
            forearm.append((nm, it["file"]))
        elif g == "J6":
            forearm.append((nm, it["file"]))
        elif g == "J7":
            cy = 0.5 * (bb[1] + bb[4])
            if nm == "J7_D":
                coupler.append((nm, it["file"]))
            elif nm == "J7_E" or (cy > 300):       # crank on the J6 output + its bolts / bearing
                crank.append((nm, it["file"]))
            else:
                cradle.append((nm, it["file"]))
        elif g == "end-efector_v2.0":
            if nm.startswith("end-efector_J7_joint_B") or (nm.startswith("CBE3-8") and bb[1] > 240):
                continue
            if "cover" in nm:
                continue
            stock.append((nm, it["file"]))

    def mk(lst):
        return [(nm, tm(C.transformed(rd(f"{OC}/{fn}"), T))) for nm, fn in lst]
    return mk(forearm), mk(cradle), mk(crank), mk(coupler), mk(stock)


def new_hand():
    parts = json.load(open(f"{D}/index.json"))
    out = {}
    for p in parts:
        k = p["key"]
        grp = k if k in ("MOTOR", "CASE_DM", "LINK") else ("YUBI_HEAD" if p["group"] == "yubi_keep" else "NEW_SMALL")
        out.setdefault(grp, []).append(tm(rd(f"{D}/{k}.brep")))
    ctx = json.load(open(f"{D}/ctx_index.json"))
    for p in ctx:
        if p["group"] == "HANDSIDE":
            out.setdefault("JOINT_B", []).append(tm(rd(f"{D}/{p['key']}.brep")))
    return {k: trimesh.util.concatenate(v) for k, v in out.items()}


def manager(named):
    m = CollisionManager()
    for i, (nm, mesh) in enumerate(named):
        m.add_object(f"{nm}#{i}", mesh)
    return m


def run(hand, label, forearm, cradle, crank, coupler, q6s, q7s):
    piv = [0, Y0, J7z]             # wrist centre: J6 axis is X through here
    j7p = [J7x, 0, J7z]            # J7 axis is Y through here
    j6m = [0, Y0, J7z - 75.0]      # J6 motor axis (X) 75 mm up the forearm (z_A = J7z - z_U, z_U = +75)
    worst = {}
    rows = []
    for q6 in q6s:
        Tc = rot_about(piv, [1, 0, 0], q6)
        Tk = rot_about(j6m, [1, 0, 0], q6)
        # coupler: pure translation following the crank pin (parallelogram)
        pin0 = np.array([0, Y0 - 33.0, J7z - 75.0, 1.0])
        dpin = (Tk @ pin0 - pin0)[:3]
        Tcp = trimesh.transformations.translation_matrix(dpin)
        fixed = CollisionManager()
        for i, (nm, mesh) in enumerate(forearm):
            fixed.add_object(f"FOREARM:{nm}#{i}", mesh)
        for i, (nm, mesh) in enumerate(cradle):
            fixed.add_object(f"CRADLE:{nm}#{i}", mesh, transform=Tc)
        for i, (nm, mesh) in enumerate(crank):
            fixed.add_object(f"CRANK:{nm}#{i}", mesh, transform=Tk)
        for i, (nm, mesh) in enumerate(coupler):
            fixed.add_object(f"COUPLER:{nm}#{i}", mesh, transform=Tcp)
        for q7 in q7s:
            Th = Tc @ rot_about(j7p, [0, 1, 0], q7)
            hm = CollisionManager()
            for k, mesh in hand.items():
                if k == "JOINT_B":
                    continue
                hm.add_object(k, mesh, transform=Th)
            dmin, names = fixed.min_distance_other(hm, return_names=True)
            rows.append((q6, q7, dmin, names))
            key = (names[1], names[0].split("#")[0])
            if key not in worst or dmin < worst[key][0]:
                worst[key] = (dmin, q6, q7)
    rows.sort(key=lambda r: r[2])
    print(f"=== {label}: global min clearance {rows[0][2]:.2f} mm at J6={rows[0][0]} J7={rows[0][1]}  ({rows[0][3][1]} vs {rows[0][3][0]})")
    for (hk, ak), (d, q6, q7) in sorted(worst.items(), key=lambda kv: kv[1][0])[:14]:
        print(f"   {d:7.2f} mm  {hk:10s} vs {ak:38s} at J6={q6:+.0f} J7={q7:+.0f}")
    return rows


if __name__ == "__main__":
    forearm, cradle, crank, coupler, stock = load_groups()
    print("forearm", len(forearm), "cradle", len(cradle), "crank", len(crank), "coupler", len(coupler), "stock", len(stock))
    q6s = [-45, -30, -15, 0, 15, 30, 45]
    q7s = list(range(-90, 91, 15))
    stock_hand = {"STOCK_EE": trimesh.util.concatenate([m for _, m in stock])}
    run(stock_hand, "STOCK gripper", forearm, cradle, crank, coupler, q6s, q7s)
    run(new_hand(), "YUBI DM-J4310", forearm, cradle, crank, coupler, q6s, q7s)
