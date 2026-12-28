"""Neutral build recipe for the three new parts (design frame D, millimetres).

Frame D (= YUBI assembly frame A shifted by a pure translation):
  origin  : OpenArm wrist centre (J6 axis x J7 axis)
  +X      : lateral (YUBI left finger side; on the right arm this is the robot's left)
  +Y      : along the J7 motor axis towards its output face / YUBI camera side
  +Z      : towards the finger tips
The same recipe is executed by the OCP backend (offline verification) and by the Fusion 360 script.
"""
import math, json

A2D = (-854.07, -833.0, -1172.07)      # d = 98.5 mm  (finger shafts at Z = 98.5)

P = dict(
    Rx=-15.0, Lx=15.0, Sz=98.5,
    Mx=-15.9, Mz=98.5 - 29.986,
    y_bot=6.5, y_floor=10.5, y_case_top=28.5,
    y_rotor=7.5, y_hub_top=12.0,
    # hub (rev D): bolt heads sit on a turned step instead of six pockets; closed keyway to JIS depth, clear of the shoulder
    hub_step=1.0, r_hub_boss=9.0, y_seat_top=27.7, y_tip_top=33.3,
    key_len=8.0, key_slot_len=8.2, key_t1=1.8, y_key_slot0=18.0,
    y_link0=29.0, t_link=6.5, r_link=29.0, r_link_fillet=2.0, r_dogbone=1.6, z_tongue_end=-15.8, r_cbore_stator=3.25, r_relief_through=3.5,
    r_motor=28.5, r_well_lo=18.5, r_well_hi=16.6, y_well_cham0=17.6, y_well_cham1=19.5,
    bolt_ang0=56.5, rotor_ang0=26.5, gear_phase=33.5, gear_drop=1.5,
    neck_hw=7.475, neck_len=41.0,
    z_case_rear=78.5, z_up_rear=78.33, z_ear=73.23, x_ear=-23.67, x_ear_out=-33.8,
)
M = (P["Mx"], P["Mz"])
Rr = (P["Rx"], P["Sz"])


def stator_bolts():
    return [(M[0] + 25 * math.cos(math.radians(P["bolt_ang0"] + 60 * k)), M[1] + 25 * math.sin(math.radians(P["bolt_ang0"] + 60 * k))) for k in range(6)]


def hub_bolts_design():
    """Hub modelled with its key slot on -X; bolt circle at 0deg + k*60."""
    return [(M[0] + 13.5 * math.cos(math.radians(60 * k)), M[1] + 13.5 * math.sin(math.radians(60 * k))) for k in range(6)]


def tangent_quad(c1, r1, c2, r2):
    dx, dz = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dz)
    base = math.atan2(dz, dx)
    phi = math.acos((r1 - r2) / d)
    pts = []
    for s in (+1, -1):
        a = base + s * phi
        pts.append(((c1[0] + r1 * math.cos(a), c1[1] + r1 * math.sin(a)), (c2[0] + r2 * math.cos(a), c2[1] + r2 * math.sin(a))))
    (a1, a2), (b1, b2) = pts
    return [a1, a2, b2, b1]


def cy(op, x, z, r, y0, y1, note=""):
    return {"op": op, "kind": "cyl_y", "x": x, "z": z, "r": r, "y0": y0, "y1": y1, "note": note}


def slot_quad(cx, cz, ux, uz, half, length):
    """Rectangle of half-width `half` running `length` from (cx, cz) along the unit vector (ux, uz)."""
    nx, nz = -uz, ux
    return [[cx + nx * half, cz + nz * half], [cx + ux * length + nx * half, cz + uz * length + nz * half],
            [cx + ux * length - nx * half, cz + uz * length - nz * half], [cx - nx * half, cz - nz * half]]


def key_slot_y():
    """(y of the lower end-radius centre, y of the upper end-radius centre) of the closed keyway."""
    return P["y_key_slot0"] + 1.5, P["y_key_slot0"] + P["key_slot_len"] - 1.5


def build_recipe():
    p = P
    sb = stator_bolts()
    case = [
        cy("join", Rr[0], Rr[1], 11.0, p["y_bot"], p["y_floor"], "fill the Dynamixel output hole"),
        {"op": "cut", "kind": "rect_y", "x0": -26.2, "z0": 81.5, "x1": -17.8, "z1": 86.23, "y0": 8.3, "y1": 16.7, "note": "remove rear bracket-insert boss (R)"},
        {"op": "cut", "kind": "rect_y", "x0": 17.8, "z0": 81.5, "x1": 26.2, "z1": 86.23, "y0": 8.3, "y1": 16.7, "note": "remove rear bracket-insert boss (L)"},
        {"op": "join", "kind": "cyl_z", "x": 22.0, "y": 12.5, "r": 2.3, "z0": 78.5, "z1": 81.5, "note": "fill unused rear M3 insert hole (L)"},
        cy("join", Rr[0], Rr[1], 8.5, p["y_floor"], 12.5, "R shaft bearing boss"),
        cy("cut", Rr[0], Rr[1], 6.5, 7.7, 12.6, "R shaft bearing pocket dia13 (MTA05-13ZZ)"),
        cy("cut", Rr[0], Rr[1], 3.5, p["y_bot"] - 0.1, 7.8, "inner race relief dia7"),
        {"op": "join", "kind": "circle_clip_y", "x": M[0], "z": M[1], "r": p["r_motor"], "zmax": 78.93, "y0": p["y_bot"], "y1": p["y_case_top"], "note": "motor housing (same OD as DM-J4310)"},
        {"op": "join", "kind": "circle_clip_y", "x": M[0], "z": M[1], "r": p["r_motor"], "zmax": p["z_up_rear"], "y0": p["y_case_top"], "y1": p["y_link0"], "note": "housing top = LINK_J7 landing"},
        cy("cut", M[0], M[1], p["r_well_lo"], p["y_bot"] - 0.1, p["y_well_cham0"], "gear well, lower (rotor boss + hub flange + gear hub)"),
        {"op": "cut", "kind": "cone_y", "x": M[0], "z": M[1], "r0": p["r_well_lo"], "r1": p["r_well_hi"], "y0": p["y_well_cham0"], "y1": p["y_well_cham1"], "note": "45deg transition (printable)"},
        cy("cut", M[0], M[1], p["r_well_hi"], p["y_well_cham1"] - 0.01, p["y_link0"] + 0.1, "gear well, upper (tooth tip dia32 + 0.6)"),
    ]
    for i, (x, z) in enumerate(sb):
        case.append(cy("cut", x, z, 1.7, p["y_bot"] - 0.1, (p["y_link0"] + 0.1) if i >= 2 else (p["y_floor"] + 0.1), f"stator bolt hole B{i+1} dia3.4"))
    case.append(cy("cut", sb[1][0], sb[1][1], 3.6, p["y_floor"], p["y_floor"] + 4.0, "B2 head relief"))
    case.append({"op": "cut", "kind": "cyl_z", "x": M[0], "y": 850.5 - 833.0 - p["gear_drop"], "r": 2.3, "z0": M[1] - p["r_motor"] - 0.1, "z1": M[1] - p["r_well_lo"] + 0.2, "note": "set-screw access for the 3rd gear"})

    y0, yf = p["y_rotor"], p["y_hub_top"]
    yr = yf - p["hub_step"]                 # bolt-head seat = top of the flange ring
    y8 = p["y_seat_top"]
    hub = [
        dict(cy("new", M[0], M[1], 17.0, y0, yr, "flange dia34 x 3.5 on the rotor (bolt heads sit on it)")),
        cy("join", M[0], M[1], p["r_hub_boss"], yr, yf, "turned boss dia18 x 1: the gear rests on it, clear of the bolt heads"),
        cy("join", M[0], M[1], 4.0, yf, y8, "dia8 gear seat"),
        cy("join", M[0], M[1], 2.5, y8, p["y_tip_top"], "dia5 tip for the outboard bearing"),
    ]
    for (x, z) in hub_bolts_design():
        hub.append(cy("cut", x, z, 1.7, y0 - 0.1, yr + 0.1, "M3 clearance, PCD27"))
    for a in (30.0, 150.0):
        hub.append(cy("cut", M[0] + 12.15 * math.cos(math.radians(a)), M[1] + 12.15 * math.sin(math.radians(a)), 2.0, y0 - 0.1, yr + 0.1, "dia4 dowel, PCD24.3"))
    ya, yb_ = key_slot_y()
    xk0, xk1 = M[0] - 4.2, M[0] - (4.0 - p["key_t1"])
    hub.append({"op": "cut", "kind": "rect_y", "x0": xk0, "z0": M[1] - 1.5, "x1": xk1, "z1": M[1] + 1.5, "y0": ya, "y1": yb_, "note": "closed keyway 3 wide, 1.8 deep (KEG3-8)"})
    hub.append({"op": "cut", "kind": "cyl_x", "y": ya, "z": M[1], "r": 1.5, "x0": xk0, "x1": xk1, "note": "keyway end radius (flange side)"})
    hub.append({"op": "cut", "kind": "cyl_x", "y": yb_, "z": M[1], "r": 1.5, "x0": xk0, "x1": xk1, "note": "keyway end radius (tip side), stops short of the shoulder"})

    l0, l1 = p["y_link0"], p["y_link0"] + p["t_link"]
    hw, nl = p["neck_hw"], p["neck_len"]
    zt = p["z_tongue_end"]
    link = [
        {"op": "new", "kind": "circle_clip_y", "x": M[0], "z": M[1], "r": p["r_link"], "zmax": p["z_up_rear"], "y0": l0, "y1": l1, "note": "motor-side disc with a flat front (0.17 behind the UPPER PLATE rear face)"},
        {"op": "join", "kind": "rect_y", "x0": -hw, "z0": zt, "x1": hw, "z1": M[1] - 12.0, "y0": l0, "y1": l1, "note": "straight tongue, 15 wide (sits in the channel of joint_B)"},
    ]
    # inside corners where the tongue meets the disc: fillet r_fillet (a filler polygon, then a tangent circular cut)
    R, rf = p["r_link"], p["r_link_fillet"]
    for sgn in (1.0, -1.0):
        xl = sgn * hw
        cx = xl + sgn * rf
        cz = M[1] - math.sqrt((R + rf) ** 2 - (cx - M[0]) ** 2)
        p0 = (xl, M[1] - math.sqrt(R ** 2 - (xl - M[0]) ** 2))
        t1 = (xl, cz)
        t2 = (M[0] + (cx - M[0]) * R / (R + rf), M[1] + (cz - M[1]) * R / (R + rf))
        link.append({"op": "join", "kind": "poly_y", "pts": [list(p0), list(t1), [cx, cz], list(t2)], "y0": l0, "y1": l1, "note": "corner filler, tongue to disc"})
        link.append(cy("cut", cx, cz, rf, l0 - 0.1, l1 + 0.1, "inside corner fillet R%g" % rf))
    # the ear of the UPPER PLATE spans X -33.5..-23.4 only: the notch is just that wide, so bolt B3 keeps solid material on its front side
    link.append({"op": "cut", "kind": "rect_y", "x0": p["x_ear_out"], "z0": p["z_ear"], "x1": p["x_ear"], "z1": 140.0, "y0": l0 - 1, "y1": l1 + 1, "note": "notch for the UPPER PLATE rear ear (0.3 clear on each side)"})
    link.append(cy("cut", p["x_ear_out"] + p["r_dogbone"], p["z_ear"], p["r_dogbone"], l0 - 0.1, l1 + 0.1, "corner relief (T-bone), outer corner of the notch"))
    link.append(cy("cut", p["x_ear"] - p["r_dogbone"], p["z_ear"], p["r_dogbone"], l0 - 0.1, l1 + 0.1, "corner relief (T-bone, away from the bearing pocket), inner corner of the notch"))
    for dz in (-10.0, 0.0, 10.0):
        link.append(cy("cut", 0.0, dz, 1.7, l0 - 0.1, l1 + 0.1, "joint_B bolt (CBE3-10)"))
        link.append(cy("cut", 0.0, dz, 3.25, l1 - 3.5, l1 + 0.1, "counterbore"))
    link.append(cy("cut", 0.0, 0.0, 4.03, l0 - 0.1, l0 + 1.15, "spigot recess dia8 x 1"))
    rc_ = p["r_cbore_stator"]
    for i, (x, z) in enumerate(sb[2:], start=3):
        link.append(cy("cut", x, z, 1.7, l0 - 0.1, l1 + 0.1, "stator bolt B%d (CBE3-30)" % i))
        link.append(cy("cut", x, z, rc_, l1 - 3.3, l1 + 0.1, "counterbore"))
        if i == 5:
            continue                        # B5 sits over the tongue root: plenty of material all round
        # B3, B4, B6 are 4 mm from the rim: open the counterbore to the rim instead of leaving a 0.75 mm wall
        ux, uz = (x - M[0]) / 25.0, (z - M[1]) / 25.0
        link.append({"op": "cut", "kind": "poly_y", "pts": slot_quad(x, z, ux, uz, rc_, p["r_link"] - 25.0 + 2.0), "y0": l1 - 3.3, "y1": l1 + 0.1, "note": "counterbore B%d opened to the rim" % i})
    link.append(cy("cut", M[0], M[1], 6.5, l0 - 0.1, l0 + 5.0, "outboard bearing pocket dia13 x 5 (MTA05-13ZZ)"))
    link.append(cy("cut", M[0], M[1], p["r_relief_through"], l0 + 4.9, l1 + 0.1, "inner race relief, through (also lets the bearing be pushed out)"))
    return {"CASE_DM4310": case, "MOTOR HUB_DM4310": hub, "LINK_J7": link}


if __name__ == "__main__":
    r = build_recipe()
    json.dump({"params": P, "parts": r, "A2D": A2D, "stator_bolts": stator_bolts()}, open("/home/claude/work/recipe.json", "w"), indent=1)
    print({k: len(v) for k, v in r.items()})
