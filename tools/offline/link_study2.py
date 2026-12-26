import sys, json, copy
sys.path.insert(0, '/home/claude/scripts')
import numpy as np, trimesh
import cadlib as C, recipe as RC, build_ocp as B, verify as V
G = V.arm_groups()
stock = {"STOCK": trimesh.util.concatenate([m for _, m in G["stock"]])}
q6s = [-45, -44, -43, -42, -41, -40, -38, -35, -30, -20, 0, 20, 30, 35, 38, 40, 41, 42, 43, 44, 45]
q7s = list(range(-90, 91, 5))
V.sweep(stock, G, 'stock OpenArm gripper', q6s, q7s)
for R in (28.5, 29.0, 29.25):
    RC.P['r_link'] = R
    sh = B.run_ops(RC.build_recipe()['LINK_J7'])
    m = V.tmesh(sh)
    V.sweep({'LINK': m}, G, 'simple R=%.2f right' % R, q6s, q7s)
    mm = m.copy(); T = np.eye(4); T[0, 0] = -1; mm.apply_transform(T); mm.invert()
    V.sweep({'LINK': mm}, G, 'simple R=%.2f mirrored' % R, q6s, q7s)
