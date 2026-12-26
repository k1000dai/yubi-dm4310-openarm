"""Quick re-check after a LINK_J7 outline change: interference of the whole model + fine-grid wrist sweep of the LINK alone (right and mirrored) against the stock gripper."""
import sys
sys.path.insert(0, '/home/claude/scripts')
import numpy as np, trimesh
import cadlib as C, verify as V
parts = V.load_parts()
print('== interference'); V.interference(parts)
link = [p for p in parts if p['key'] == 'LINK'][0]['shape']
up = [p for p in parts if p['name'].startswith('UPPER PLATE')][0]['shape']
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
d = BRepExtrema_DistShapeShape(link, up); d.Perform(); print('LINK to UPPER PLATE: %.3f mm' % d.Value())
G = V.arm_groups()
q6s = [-45, -44, -43, -42, -41, -40, -38, -35, -30, -25, -15, 0, 15, 25, 30, 35, 38, 40, 41, 42, 43, 44, 45]
q7s = list(range(-90, 91, 5))
V.sweep({"STOCK": trimesh.util.concatenate([m for _, m in G["stock"]])}, G, "stock OpenArm gripper", q6s, q7s)
m = V.tmesh(link)
V.sweep({'LINK': m}, G, 'LINK_J7 on right arm', q6s, q7s)
mm = m.copy(); T = np.eye(4); T[0, 0] = -1; mm.apply_transform(T); mm.invert()
V.sweep({'LINK': mm}, G, 'LINK_J7 mirrored (= on left arm)', q6s, q7s)
