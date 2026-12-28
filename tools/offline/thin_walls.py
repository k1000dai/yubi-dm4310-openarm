"""Wall-thickness check of the machined parts (MOTOR HUB_DM4310, LINK_J7).

From every triangle of a fine mesh a ray goes into the material along the inward normal; the distance to the
opposite surface is the local wall thickness. Thin spots are clustered and listed, thinnest first.

  python3 -I thin_walls.py [limit_mm] [recipe.py]     # default limit 1.5, default recipe = scripts/recipe.py
"""
import sys, importlib.util
sys.path.insert(0, '/home/claude/scripts')
import numpy as np, trimesh
import cadlib as C, build_ocp as B

limit = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
if len(sys.argv) > 2:
    spec = importlib.util.spec_from_file_location('rc_alt', sys.argv[2]); RC = importlib.util.module_from_spec(spec); spec.loader.exec_module(RC)
else:
    import recipe as RC


def thin_spots(shape, limit):
    V, F = C.mesh(shape, 0.02, 0.15)
    m = trimesh.Trimesh(np.asarray(V, float), np.asarray(F, int), process=False)
    # subdivide long triangles so that small features are sampled
    m = m.subdivide_to_size(0.6)
    n, c, a = m.face_normals, m.triangles_center, m.area_faces
    o = c - n * 1e-3
    hit = m.ray.intersects_first(o, -n)
    ok = hit >= 0
    idx = np.where(ok)[0]
    tri = m.triangles[hit[idx]]
    n2 = m.face_normals[hit[idx]]
    # distance along the ray to the plane of the hit triangle
    t = np.einsum('ij,ij->i', tri[:, 0] - o[idx], n2) / np.einsum('ij,ij->i', -n[idx], n2)
    opp = np.einsum('ij,ij->i', n[idx], n2) < -0.7          # roughly opposite faces only (not a grazing exit near an edge)
    sel = opp & (t > 1e-3) & (t < limit)
    pts, th, ar = c[idx][sel], t[sel], a[idx][sel]
    spots = []
    used = np.zeros(len(pts), bool)
    for i in np.argsort(th):
        if used[i]:
            continue
        near = (np.linalg.norm(pts - pts[i], axis=1) < 4.0) & ~used
        used |= near
        spots.append((float(th[near].min()), pts[near][np.argmin(th[near])], float(ar[near].sum())))
    return spots


rec = RC.build_recipe()
for name in ('MOTOR HUB_DM4310', 'LINK_J7'):
    shp = B.run_ops(rec[name])
    sp = [s for s in thin_spots(shp, limit) if s[2] > 0.15]
    print('%s: %d spot(s) thinner than %.2f mm' % (name, len(sp), limit))
    for th, p, ar in sp:
        print('   %.2f mm at X %.1f Y %.1f Z %.1f  (about %.1f mm2)' % (th, p[0], p[1], p[2], ar))
