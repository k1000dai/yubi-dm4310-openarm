"""Mesh the offline model (dm/*.brep) -> npz component lists for rendering / visibility / collision."""
import sys, json
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import cadlib as C
from design import rd

D = "/home/claude/work/dm"


def run(out="/home/claude/work/dm_mesh.npz"):
    parts = json.load(open(f"{D}/index.json"))
    ctx = json.load(open(f"{D}/ctx_index.json"))
    data = {}
    names = []
    k = 0
    for p in parts:
        V, F = C.mesh(rd(f"{D}/{p['key']}.brep"), 0.05, 0.25)
        data[f"v{k}"] = V
        data[f"f{k}"] = F
        names.append([p["name"], p["key"], p["group"]])
        k += 1
    for p in ctx:
        V, F = C.mesh(rd(f"{D}/{p['key']}.brep"), 0.1, 0.3)
        data[f"v{k}"] = V
        data[f"f{k}"] = F
        names.append([p["name"], p["key"], "ctx:" + p["group"]])
        k += 1
    data["names"] = np.array(json.dumps(names))
    np.savez_compressed(out, **data)
    print("meshed", k)


def load(path="/home/claude/work/dm_mesh.npz"):
    d = np.load(path, allow_pickle=False)
    names = json.loads(str(d["names"]))
    return [{"name": n[0], "inst": n[1], "group": n[2], "V": d[f"v{i}"], "F": d[f"f{i}"]} for i, n in enumerate(names)]


if __name__ == "__main__":
    run()
