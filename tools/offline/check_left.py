"""Left-arm checks. (L1) as-designed parts on the left wrist; (L2) mirrored CASE_L/LINK_L set on the left wrist. Kept YUBI parts are never mirrored."""
import sys, itertools, numpy as np
sys.path.insert(0, '/home/claude/scripts')
import cadlib as C
import verify as V
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
parts = V.load_parts()
P = V.P
MIRSET = lambda p: p['group'] in ('new', 'motor') or (p['group'] == 'std_added' and p['key'] not in ('SHAFT_R', 'BRG_R', 'WSH_R'))
ROT = ('GEAR3', 'KEY3', 'HUB', 'RB1', 'RB2', 'RB3', 'RB4', 'RB5', 'RB6')
# gear phase for the mirrored 3rd gear (it meshes with the L finger gear NAUO9)
gl = [p for p in parts if p['key'] == 'NAUO9'][0]['shape']
g3m = C.mirror_x([p for p in parts if p['key'] == 'GEAR3'][0]['shape'], 0.0)
zero = [d for d in np.arange(0, 12, 0.25) if C.volume(C.common(C.rotate_y(g3m, -P['Mx'], P['Mz'], d), gl)) < 1e-6]
dphi = float(np.mean(zero))
print('mirrored 3rd gear: extra rotation for mesh with the L gear: zero-overlap window', (min(zero), max(zero)), '-> use %.2f deg' % dphi)
L2 = []
for p in parts:
    q = dict(p)
    if p['group'].startswith('ctx'):
        q['shape'] = C.mirror_x(p['shape'], 0.0)
    elif MIRSET(p):
        s = C.mirror_x(p['shape'], 0.0)
        if p['key'] in ROT:
            s = C.rotate_y(s, -P['Mx'], P['Mz'], dphi)
        q['shape'] = s
        q['key'] = p['key'] + '_m'
    L2.append(q)
L1 = [dict(p, shape=C.mirror_x(p['shape'], 0.0)) if p['group'].startswith('ctx') else dict(p) for p in parts]


def ov(a, b):
    return all(a[i] < b[i + 3] and b[i] < a[i + 3] for i in range(3))


bb = [C.bbox(p['shape']) for p in L2]
res = []
for i, j in itertools.combinations(range(len(L2)), 2):
    a, b = L2[i], L2[j]
    if a['key'].endswith('_m') == b['key'].endswith('_m'):
        continue      # mirrored-vs-mirrored and fixed-vs-fixed are covered by the right-arm check
    if not ov(bb[i], bb[j]):
        continue
    v = C.volume(C.common(a['shape'], b['shape']))
    if v > 0.02:
        res.append((round(v, 3), a['key'], a['name'], b['key'], b['name']))
print('L2 interference (mirrored set vs unmirrored parts and left wrist):')
for r in sorted(res, reverse=True):
    print('   ', r)
fixed = [p for p in L2 if p['group'] == 'yubi_keep' and p['key'] not in V.R_INST and p['key'] not in V.L_INST]
rows = []
for p in L2:
    if p['key'].replace('_m', '') in ROT and p['key'].endswith('_m'):
        bp = C.bbox(p['shape'])
        for f in fixed:
            bf = C.bbox(f['shape'])
            if all(bp[i] - 3 < bf[i + 3] and bf[i] - 3 < bp[i + 3] for i in range(3)):
                d = BRepExtrema_DistShapeShape(p['shape'], f['shape'])
                d.Perform()
                rows.append((round(d.Value(), 3), p['key'], f['name']))
print('closest fixed kept parts to mirrored rotating parts:', sorted(rows)[:4])
print('L1: as-designed parts, left wrist')
V.view_check(V.meshes(L1), V.base_meshes(), tag='L1')
print('L2: CASE_L/LINK_L set, left wrist')
V.view_check(V.meshes(L2), V.base_meshes(), tag='L2')
