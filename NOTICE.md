# NOTICE

## This design

`yubi-dm4310-openarm` is a modification of the YUBI gripper. It is licensed under the
**CERN Open Hardware Licence Version 2 - Weakly Reciprocal (CERN-OHL-W v2)**. See [LICENSE](LICENSE).

Source location: https://github.com/k1000dai/yubi-dm4310-openarm

This source describes Open Hardware and is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY,
INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
The design has been checked in CAD only and has not been built or tested.

## Based on YUBI

This product is based on the YUBI open-source hardware project.

- Copyright 2026 Toyota Motor Corporation
- Licence: CERN-OHL-W v2 ([LICENSES/CERN-OHL-W-2.0_yubi-hw.txt](LICENSES/CERN-OHL-W-2.0_yubi-hw.txt))
- Source location: https://github.com/Toyota/yubi-hw (commit dd8bd13d2fd8e5003057243576f88be333d95fc5)

Modifications (2026-11 to 2026-12):

- `CASE` modified into `CASE_DM4310`: the right-shaft through hole is closed and given a bearing pocket,
  two rear insert bosses are removed, and a housing for a DM-J4310-2EC V1.1 motor with a well for a third gear is added.
- New parts `MOTOR HUB_DM4310` and `LINK_J7`.
- Removed from the assembly: DYNAMIXEL XM430-W350-R, BRACKET_DYNAMIXEL, GEAR SHAFT, BRACKET_GRIPPER, UR5e_FLANGE and their fasteners.
- Added standard parts: one more spur gear, shaft, key, two bearings and washers, and M3 bolts.
- All other YUBI parts are unchanged. `src/YUBI_kept_parts.step` and `src/CASE_original_placed.step` contain them
  unmodified apart from a translation into this design's coordinate frame.
- Mirrored variants `CASE_DM4310_L` and `LINK_J7_L`.

## OpenArm reference geometry

`src/OpenArm2_wrist_context.step`, `src/DM-J4310-2EC_placed.step`, and the corresponding bodies inside
`out/YUBI_Gripper_DM-J4310_OpenArm2.f3d` and `out/YUBI_Gripper_DM-J4310_OpenArm2_assembly.step`
are excerpts of the OpenArm 2.0 CAD published by the OpenArm project (Enactic), unmodified apart from a change of coordinate frame.
They are included as reference geometry for fit and clearance checks.

- Licence: CERN Open Hardware Licence Version 2 - Strongly Reciprocal ([LICENSES/CERN-OHL-S-2.0_openarm_hardware.txt](LICENSES/CERN-OHL-S-2.0_openarm_hardware.txt))
- Source location: https://github.com/enactic/openarm_hardware (OpenArm_2.0.STEP from the linked CAD folder)

## Standard parts

CAD models of catalogue parts (MISUMI and others) come from the YUBI and OpenArm assemblies above and remain
subject to their suppliers' terms.

## Scripts

The scripts in `scripts/` and `tools/` are part of this design's source and are provided under the same CERN-OHL-W v2 terms.
