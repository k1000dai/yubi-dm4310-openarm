"""Composite side views: OpenArm 2.0 wrist + YUBI head in candidate orientations (forearm drawn horizontal)."""
import sys
import numpy as np
sys.path.insert(0, "/home/claude/scripts")
import render as R
from PIL import Image, ImageDraw

oa = R.load_npz("/home/claude/work/oa_wrist.npz")
yubi = R.load_npz("/home/claude/work/yubi_asm.npz")

# --- OpenArm parts to keep (arm side only): J6 group, J7 group, + joint_B ---
EE_KEEP = ("end-efector_J7_joint_B",)
def arm_only(c):
    n = c["name"]
    return True

# identify which comps belong to end-effector: names starting with end-efector / gears / camera etc.
def is_ee(c):
    n = c["name"]
    return n.startswith("end-efector") or n.startswith("GEAHS") or n.startswith("B0495") or n.startswith("camera_mount") or n.startswith("UGREEN") or n.startswith("B6802") or n.startswith("MSGS") or n.startswith("SCB2") or n.startswith("CBSTNR")

# Bolts are shared names (CBE3-..) so we split by position: EE bolts are at y_W < 232 (below J7 motor) -- approximate
def centroid(c):
    return c["V"].mean(axis=0) if len(c["V"]) else np.zeros(3)

arm = []
stock_ee = []
for c in oa:
    if "cover" in c["name"]:
        continue
    cy = centroid(c)[1]
    if is_ee(c) or (c["name"].startswith("CBE3") and cy < 232) or (c["name"].startswith("DM4310") and cy < 232):
        stock_ee.append(c)
    else:
        arm.append(c)
jointB = [c for c in stock_ee if c["name"].startswith("end-efector_J7_joint_B")]

# --- YUBI parts (drop UR flange stack and Dynamixel + its bracket) ---
drop_inst = {f"NAUO{i}" for i in range(69, 86)}
def keep_y(c):
    if c["inst"] in drop_inst:
        return False
    if c["name"].startswith("BRACKET_") or c["name"].startswith("DYNAMIXEL") or c["name"].startswith("UR5e"):
        return False
    if c["inst"] in {"NAUO50", "NAUO51", "NAUO52", "NAUO53", "NAUO54", "NAUO55", "NAUO56", "NAUO57"}:
        return False
    return True
ycomps = [c for c in yubi if keep_y(c)]

def cyl(center, axis, r, h0, h1, n=64):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis)
    a = np.cross(axis, [1, 0, 0])
    if np.linalg.norm(a) < 1e-6:
        a = np.cross(axis, [0, 1, 0])
    a /= np.linalg.norm(a); b = np.cross(axis, a)
    V = []; F = []
    c0 = np.asarray(center) + axis * h0; c1 = np.asarray(center) + axis * h1
    for i in range(n):
        t = 2 * np.pi * i / n
        d = np.cos(t) * a + np.sin(t) * b
        V.append(c0 + r * d); V.append(c1 + r * d)
    V.append(c0); V.append(c1)
    for i in range(n):
        j = (i + 1) % n
        F += [(2*i, 2*j, 2*i+1), (2*j, 2*j+1, 2*i+1), (2*n, 2*j, 2*i), (2*n+1, 2*i+1, 2*j+1)]
    return {"name": "DM4310_new", "inst": "new", "V": np.array(V), "F": np.array(F)}

O_A = np.array([854.07, 856.5, 1270.57])

def place(comps, Rm, O_W, extra=()):
    out = []
    for c in list(comps) + list(extra):
        V = (c["V"] - O_A) @ Rm.T + O_W
        out.append({"name": c["name"], "inst": c["inst"], "V": V, "F": c["F"]})
    return out

J7 = np.array([-152.5, 261.0, -95.0])

# gamma (stock-like direction, camera on J7-output side): x_A->+X_W, y_A->+Z_W, z_A->-Y_W
Rg = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)  # columns: images of x_A,y_A,z_A in W
Rg = np.column_stack([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
d = 89.0
# motor in A: axis along y_A at (x_G=-4, z_G=-27.9), top (stator face) y_A=839.5, bottom 793.5
motorA = cyl(O_A + np.array([-4.0, 0, -27.9]), [0, 1, 0], 28.5, 793.5 - 856.5, 839.5 - 856.5)
gam = place(ycomps, Rg, J7 + np.array([0, -d, 1.0]), extra=[motorA])

# alpha (motor at stock place, head on its output -> camera on far side from J7 link plates)
Ra = np.column_stack([[-1, 0, 0], [0, 0, -1], [0, -1, 0]])
# stock motor axis W (-134.5,193), output face z_W=-103.9 ; coaxial with one finger shaft would be the simplest picture:
# put YUBI motor-driven gear axis (x_G=-4,z_G=-27.9) on stock motor axis
mpos_A = O_A + np.array([-4.0, 840.5 - 856.5, -27.9])
Oa_W = np.array([-134.5, 193.0, -103.9]) - Ra @ (mpos_A - O_A)
alp = place(ycomps, Ra, Oa_W)
stock_motor = [c for c in stock_ee if c["name"].startswith("DM4310") or "J7_joint" in c["name"]]

# beta (tool along J7 axis, on joint_C underside like TOYOTA flange): z_A -> -Z_W, y_A -> +Y_W, x_A -> y x z = (+Y)x(-Z) = -X
Rb = np.column_stack([[-1, 0, 0], [0, 1, 0], [0, 0, -1]])
back_A = np.array([854.07, 837.5, 1242.6])
Ob_W = np.array([-134.5, 193.0, -59.5 - 24.5]) - Rb @ (back_A - O_A)
motorB = cyl(O_A + np.array([-4.0, 0, -27.9]), [0, 1, 0], 28.5, 793.5 - 856.5, 839.5 - 856.5)
bet = place(ycomps, Rb, Ob_W)
jointAC = [c for c in stock_ee if "J7_joint" in c["name"]]

def col_arm(c, i):
    return (150, 150, 155)
def colorize(group, rgb):
    for c in group:
        c["_rgb"] = rgb
    return group
def colors(c, i):
    return c.get("_rgb", (150, 150, 155))

def fig(parts, fname, title):
    # forearm horizontal: image right = -Y_W (toward finger tips), up = +Z_W
    im, b = R.ortho(parts, right=(0, -1, 0), up=(0, 0, 1), scale=3.2, step=0.3, colors=colors, bounds=(-380, -60, -235, 40))
    dr = ImageDraw.Draw(im)
    dr.text((12, 8), title, fill=(0, 0, 0))
    im.save(fname)
    return im

colorize(arm, (165, 165, 170))
colorize(jointB, (120, 120, 125))
a = fig(arm + colorize(list(stock_ee), (90, 140, 200)), "/home/claude/work/opt_stock.png", "STOCK OpenArm 2.0 gripper (forearm horizontal, up = robot front/top)")
g = fig(arm + jointB + colorize(gam, (220, 120, 60)), "/home/claude/work/opt_gamma.png", "A: forward-pointing, camera on top (gamma)")
al = fig(arm + colorize(stock_motor, (120, 120, 125)) + colorize(alp, (220, 120, 60)), "/home/claude/work/opt_alpha.png", "B: stock motor position, head swapped (alpha) -> camera underneath")
be = fig(arm + colorize(jointAC, (120, 120, 125)) + colorize(bet, (220, 120, 60)), "/home/claude/work/opt_beta.png", "C: tool axis parallel to J7 (beta, TOYOTA-flange style)")
W = max(i.width for i in (a, g, al, be)); H = sum(i.height for i in (a, g, al, be))
canvas = Image.new("RGB", (W, H), (255, 255, 255))
y = 0
for i in (a, g, al, be):
    canvas.paste(i, (0, y)); y += i.height
canvas.save("/home/claude/work/options_all.png")
print(canvas.size)
