"""Wrist-sweep clearance of LINK_J7 outline variants (LINK only; the other hand parts do not change)."""
import sys, json, copy
sys.path.insert(0, '/home/claude/scripts')
import numpy as np, trimesh
import cadlib as C, recipe as RC, build_ocp as B, verify as V
old = json.load(open('/mnt/user-data/outputs/yubi_dm4310_openarm/src/recipe.json'))['parts']['LINK_J7']
var = {'old (neck+taper+bosses)': B.run_ops(copy.deepcopy(old))}
for R in (28.5, 29.75):
    RC.P['r_link'] = R
    var['simple R=%.2f' % R] = B.run_ops(RC.build_recipe()['LINK_J7'])
G = V.arm_groups()
q6s = [-45, -42.5, -40, -35, -30, -20, -10, 0, 10, 20, 30, 35, 40, 42.5, 45]
q7s = list(range(-90, 91, 5))
for nm, sh in var.items():
    bb = C.bbox(sh)
    print(nm, 'vol %.1f' % C.volume(sh), 'solids', C.nsolids(sh), 'bbox', np.round(bb, 2))
    m = V.tmesh(sh)
    V.sweep({'LINK': m}, G, nm + ' on right arm', q6s, q7s)
    mm = m.copy(); T = np.eye(4); T[0, 0] = -1; mm.apply_transform(T); mm.invert()
    V.sweep({'LINK': mm}, G, nm + ' mirrored (= on left arm)', q6s, q7s)
