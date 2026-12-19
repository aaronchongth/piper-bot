"""Output-end wrist camera bracket for the SO-101 grinder wrist, M4 version (so101-grinder-wrist-m4).

Holds the same 32 x 32 mm UVC camera board as the upstream SO101 wrist camera mount (TheRobotStudio/SO-ARM100,
SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module): its 27 mm square of 2.0 mm holes for 4 M2 servo screws and its 4.2 mm
plate. It bolts to the block on the -x side of the frame's cradle end with 2 M3 socket-head bolts into M3 nuts in the
frame's slots, and holds the camera beside the grinder's output, turned YAW degrees in towards its axis, so it sees
the plate past the grinder's end instead of looking down the mechanism.

Built in the wrist's frame F (see so101-grinder-wrist-m4/part.py); printed standing on its bottom (F z up).
The window's top is a 45 degree point that takes in the upstream window's upper slot, so nothing bridges: the
slicer counts a flat top in the turned plate as floating.
"""
import math
import sys
from pathlib import Path

import numpy as np
from build123d import Box, Cylinder, GeomType, Plane, Polygon, Pos, Rot, chamfer, extrude, import_step

HERE = Path(sys._getframe().f_code.co_filename).resolve().parent
DESIGNS = HERE.parent
FRAME = DESIGNS / "so101-grinder-wrist-m4" / "part.py"
CAP = DESIGNS / "so101-grinder-clamp-m4" / "part.py"


def run(src_path, upto="# ================= measurements"):
    ns = {"__name__": "x", "__file__": str(src_path)}
    s = Path(src_path).read_text()
    exec(compile(s[:s.index(upto)], str(src_path), "exec"), ns)
    return ns


F = run(FRAME)
AX, AZ, Y_TIP, BED_X = F["AX"], F["AZ"], F["Y_TIP"], F["BED_X"]
BLOCK = F["CAMTIP_BLOCK"]                    # x0, x1, y inner, y end face, z0, z1
BOLTS = F["CAMTIP_BOLTS"]                    # (x, z)
M3_D = 3.35                                  # fit case clearance_m3
HEAD_D = 5.5                                 # ISO 4762 M3
FLANGE_T = 5.0                               # M3x20: 15 mm into the frame, through the nut at 4.5..6.9 (hole 17 deep)
BOLT_L = 20.0

# ---------- camera plate (upstream) ----------
YAW = 35.0                                   # camera turned in towards the grinder's axis
CAM_T = 4.2
CAM_PLATE = 36.0
CAM_HOLE_SQ = 27.0
CAM_HOLE_D = 2.0                             # upstream: M2 servo screws cut their own thread
WIN_A, WIN_B = (16.0, 16.0), (6.0, 25.0)
BOARD = 32.0
FLOOR_T = 3.0

x0, x1, _, _, z0, z1 = BLOCK
Y_FL = Y_TIP - FLANGE_T                      # the flange's front face
ZC = (z0 + z1) / 2                           # camera centre height
c, s_ = math.cos(math.radians(YAW)), math.sin(math.radians(YAW))
U = np.array([-c, -s_])                      # along the plate, away from the frame (xy)
N = np.array([s_, -c])                       # the plate's front normal: towards the grinder's axis, past its end
J = np.array([x0 + 1.0, Y_FL])               # where the plate's front face meets the flange
L_PLATE = CAM_PLATE + 6.0
CC = J + U * (3.0 + CAM_PLATE / 2)           # camera centre on the front face (xy)


def prism(pts_xy, za, zb):
    return extrude(Plane(origin=(0, 0, za)) * Polygon(*[tuple(p) for p in pts_xy], align=None), zb - za, dir=(0, 0, 1))


flange = prism([(x1, Y_TIP), (x0, Y_TIP), (x0, Y_FL), (x1, Y_FL)], z0, z1)
A, B = J - U * 1.0, J + U * L_PLATE           # A's back corner stays 1 mm short of the frame's end face
plate = prism([A, B, B - N * CAM_T, A - N * CAM_T], z0, z1)
# floor behind the plate (on its back side, beside the frame, x < x0), for grip on the bed and as a gusset
floor = prism([(x0, Y_TIP), (x0, Y_FL), tuple(B - N * CAM_T), (B[0] - N[0] * CAM_T, Y_TIP)], z0, z0 + FLOOR_T)
part_F = flange + plate + floor


def on_plate(sv, zv, n=0.0):
    p = CC + U * sv + N * n
    return (float(p[0]), float(p[1]), zv)


plate_plane = Plane(origin=on_plate(0, ZC, 1.0), x_dir=(U[0], U[1], 0), z_dir=(-N[0], -N[1], 0))   # local y = F z
hw, hh = WIN_A[0] / 2, WIN_A[1] / 2
sw, sh = WIN_B[0] / 2, WIN_B[1] / 2
# the 16 mm square's top is a 45 degree point at hh + hw (16 above the centre), which takes in the slot's upper end
# (12.5, 6 wide: the point is 7 wide there)
window = [(-hw, -hh), (-sw, -hh), (-sw, -sh), (sw, -sh), (sw, -hh), (hw, -hh), (hw, hh), (0.0, hh + hw), (-hw, hh)]
part_F -= extrude(plate_plane * Polygon(*window, align=None), CAM_T + 2)
CAM_HOLES = [(sx * CAM_HOLE_SQ / 2, sz * CAM_HOLE_SQ / 2) for sx in (-1, 1) for sz in (-1, 1)]
for sv, sz in CAM_HOLES:
    part_F -= Plane(origin=on_plate(sv, ZC + sz, 1.0), x_dir=(U[0], U[1], 0), z_dir=(-N[0], -N[1], 0)) * \
        Pos(0, 0, (CAM_T + 2) / 2) * Cylinder(CAM_HOLE_D / 2, CAM_T + 2)
for x, z in BOLTS:
    part_F -= Pos(x, Y_TIP - FLANGE_T / 2, z) * Rot(90, 0, 0) * Cylinder(M3_D / 2, FLANGE_T + 2)

# ---------- print pose: standing on its bottom ----------
P = Pos(0, 0, -z0)
part = P * part_F
bed_edges = [e for e in part.edges() if e.geom_type == GeomType.LINE and abs(e.start_point().Z) < 1e-6
             and abs(e.end_point().Z) < 1e-6]
part = chamfer(bed_edges, 0.4)
part_F = P.inverse() * part
if len(part.solids()) == 1:
    part = part.solids()[0]

# ================= measurements =================
def pp(x, y, z):
    return tuple((P * Pos(x, y, z)).position)


bb = part_F.bounding_box()
print(f"bracket F bbox x {bb.min.X:.1f}..{bb.max.X:.1f}, y {bb.min.Y:.1f}..{bb.max.Y:.1f}, z {bb.min.Z:.1f}..{bb.max.Z:.1f}; "
      f"volume {part.volume / 1000:.2f} cm3")
for f in part_F.faces():
    if f.geom_type == GeomType.CYLINDER:
        a = f.axis_of_rotation
        print(f"  cylinder d {2 * f.radius:.2f} through ({a.position.X:.2f}, {a.position.Y:.2f}, {a.position.Z:.2f}) "
              f"along ({a.direction.X:.2f}, {a.direction.Y:.2f}, {a.direction.Z:.2f})")
hp = [np.array(on_plate(sv, ZC + sz)) for sv, sz in CAM_HOLES]
print(f"camera holes: {np.linalg.norm(hp[0] - hp[2]):.2f} apart across, {np.linalg.norm(hp[0] - hp[1]):.2f} up "
      f"(square {CAM_HOLE_SQ})")
print(f"M3x{BOLT_L:.0f}: through the {FLANGE_T} mm flange, its tip {BOLT_L - FLANGE_T:.1f} mm into the frame "
      f"(nut at {F['CAMTIP_NUT_DEPTH']}..{F['CAMTIP_NUT_DEPTH'] + 2.4}, hole {F['CAMTIP_HOLE_DEPTH']} deep): M3x16 to M3x20 fit")
ax_hit = (AX - CC[0]) / N[0]
print(f"camera centre ({CC[0]:.1f}, {CC[1]:.1f}, {ZC:.1f}), facing ({N[0]:.3f}, {N[1]:.3f}, 0), turned {YAW} deg in: "
      f"{AX - CC[0]:.1f} mm beside the grinder's axis, {Y_TIP - CC[1]:.1f} past the cradle's end; its axis crosses the "
      f"grinder's {ax_hit * -N[1] + (Y_TIP - CC[1]) - 6:.0f} mm past the grinder's base (y {CC[1] + ax_hit * N[1]:.0f})")

# ---------- clearances in the assembly ----------
board = Plane(origin=on_plate(0, ZC, 0), x_dir=(U[0], U[1], 0), z_dir=(N[0], N[1], 0)) * Pos(0, 0, 2.5) * Box(BOARD, BOARD, 5)
lens = Plane(origin=on_plate(0, ZC, 5), x_dir=(U[0], U[1], 0), z_dir=(N[0], N[1], 0)) * Pos(0, 0, 13) * Cylinder(9, 26)
plug = Plane(origin=on_plate(0, ZC, -CAM_T), x_dir=(U[0], U[1], 0), z_dir=(-N[0], -N[1], 0)) * Pos(0, 0, 7.5) * \
    Box(WIN_A[0], WIN_B[1], 15)
cap = run(CAP)["cap"]
body = F["body_solid"](0.0)
things = {"so101-grinder-wrist-m4": F["frame_F"], "so101-grinder-clamp-m4": cap, "grinder body": body}
for name, s in things.items():
    for what, solid in (("bracket", part_F), ("camera board", board), ("lens", lens), ("USB plug", plug)):
        cc = solid & s
        print(f"{what} inside the {name}: {cc.volume if cc else 0.0:.3f} mm3")
# the grinder's base and the magnetic bottom piece (not modelled): a cylinder r 34 for 40 mm past the base
base_y = F["y_of_body_z"](0)
bottom = Pos(AX, base_y - 20, AZ) * Rot(90, 0, 0) * Cylinder(34.5, 40)
for what, solid in (("bracket", part_F), ("camera board", board), ("lens", lens)):
    cc = solid & bottom
    print(f"{what} inside a 69 mm x 40 mm allowance for the bottom piece: {cc.volume if cc else 0.0:.3f} mm3")
for what, solid in (("camera board", board), ("lens", lens), ("USB plug", plug)):
    cc = solid & part_F
    print(f"{what} inside the bracket itself: {cc.volume if cc else 0.0:.3f} mm3")
bed = [f for f in part.faces() if f.geom_type == GeomType.PLANE and abs(f.center().Z) < 1e-6]
print(f"on the bed: {sum(f.area for f in bed):.0f} mm2, height {part.bounding_box().size.Z:.1f}")

intent = {
    "material_at": {
        "flange": pp((x0 + x1) / 2, Y_TIP - 2.5, z1 - 3),
        "camera plate": pp(*on_plate(CAM_PLATE / 2 - 1, z1 - 2, -CAM_T / 2)[:2], z1 - 2),
        "floor": pp(x0 - 15, Y_TIP - 3, z0 + 1.5),
    },
    "empty_at": {
        **{f"M3 hole {i + 1}": pp(x, Y_TIP - 2.5, z) for i, (x, z) in enumerate(BOLTS)},
        "window": pp(*on_plate(0, ZC, -CAM_T / 2)[:2], ZC),
        **{f"camera hole {i + 1}": pp(*on_plate(sv, ZC, -CAM_T / 2)[:2], ZC + sz) for i, (sv, sz) in enumerate(CAM_HOLES)},
    },
    "tool_access": {
        **{f"M3 bolt head {i + 1}": {"from": pp(x, Y_FL, z), "to": pp(x, Y_FL - 70, z), "d": HEAD_D + 1}
           for i, (x, z) in enumerate(BOLTS)},
        **{f"M2 screw {i + 1}": {"from": pp(*on_plate(sv, ZC, 0)[:2], ZC + sz),
                                 "to": pp(*on_plate(sv, ZC, 65)[:2], ZC + sz), "d": 4.8}
           for i, (sv, sz) in enumerate(CAM_HOLES)},
    },
}
