"""Compare the parts Fusion exported (out/*.step, assembly STEP, mirrored STL) with the verified offline model (work/dmD)."""
import sys, json, os, collections
sys.path.insert(0, '/home/claude/scripts')
import cadlib as C
import numpy as np
import trimesh
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
U = sys.argv[1] if len(sys.argv) > 1 else '/mnt/user-data/uploads/Downloads/yubi_dm4310_openarm/out/'
D = '/home/claude/work/dmD/'


def brep(p):
    s = TopoDS_Shape(); BRepTools.Read_s(s, p, BRep_Builder()); return s


def symdiff(a, b):
    return C.volume(C.cut(a, b)) + C.volume(C.cut(b, a))


print('== single-part STEP exports from Fusion vs offline reference ==')
for fn, key in (('CASE_DM4310.step', 'CASE_DM'), ('MOTOR_HUB_DM4310.step', 'HUB_unrotated'), ('LINK_J7.step', 'LINK')):
    f = C.load_named(U + fn)[0][3]
    r = brep(D + key + '.brep')
    print(fn, 'vol fusion %.2f ref %.2f' % (C.volume(f), C.volume(r)), 'symdiff %.3f mm3' % symdiff(f, r), 'bbox', np.round(np.array(C.bbox(f)).ravel(), 2))
for fn, key in (('CASE_DM4310_L.step', 'CASE_DM'), ('LINK_J7_L.step', 'LINK')):
    f = C.load_named(U + fn)[0][3]
    r = C.mirror_x(brep(D + key + '.brep'), 0.0)
    print(fn, 'vol fusion %.2f' % C.volume(f), 'symdiff vs mirrored reference %.3f mm3' % symdiff(f, r))
print('== assembly STEP ==')
parts = C.load_named(U + 'YUBI_Gripper_DM-J4310_OpenArm2_assembly.step')
print('instances', len(parts))
for nm, key in (('MOTOR HUB_DM4310', 'HUB'), ('CASE_DM4310', 'CASE_DM'), ('LINK_J7', 'LINK')):
    for p in parts:
        if p[0] == nm:
            print('  in-assembly', nm, 'symdiff vs offline placed part %.3f mm3' % symdiff(p[3], brep(D + key + '.brep')))
for a in ('CASE_DM4310', 'LINK_J7', 'CASE_DM4310_L', 'LINK_J7_L', 'MOTOR_HUB_DM4310'):
    m = trimesh.load(U + a + '.stl')
    print(a + '.stl bounds', np.round(m.bounds.ravel(), 2), 'vol %.2f' % abs(m.volume), 'watertight', m.is_watertight)
