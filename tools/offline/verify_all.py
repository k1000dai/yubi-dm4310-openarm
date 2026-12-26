"""Full verification of the D-frame model: interference, camera view (right arm), wrist sweep vs the stock gripper on a fine grid."""
import sys
sys.path.insert(0, '/home/claude/scripts')
import numpy as np, trimesh
import verify as V
parts = V.load_parts()
print('== interference'); V.interference(parts)
print('== camera view'); V.view_check(V.meshes(parts), V.base_meshes())
print('== wrist sweep')
G = V.arm_groups()
q6s = [-45, -44, -43, -42, -41, -40, -38, -35, -30, -25, -15, 0, 15, 25, 30, 35, 38, 40, 41, 42, 43, 44, 45]
q7s = list(range(-90, 91, 5))
V.sweep({"STOCK": trimesh.util.concatenate([m for _, m in G["stock"]])}, G, "stock OpenArm gripper", q6s, q7s)
V.sweep(V.hand_groups(parts), G, "YUBI-DM (as designed) on right arm", q6s, q7s)
V.sweep(V.hand_groups(parts, mirror=True), G, "YUBI-DM mirrored on right arm (= as designed on left arm)", q6s, q7s)
