"""Clamp cap for the Piper Oudo grinder in the SO-101 grinder wrist frame, M4 version (so101-grinder-wrist-m4).

Closes the frame's cradle around the grinder's body with 2 M4x20 socket-head bolts (ISO 4762) into 2 M4 nuts held in slots
in the frame's ears. Its bore follows the body from body z 6 to 60, so the clamped body cannot slide along its axis.

The frame's dimensions are read from its own script, so the two parts cannot disagree. Built in the frame's F frame,
then stood on its end face (F's y) for printing.
"""
import math
import sys
from pathlib import Path

from build123d import Axis, Box, Cylinder, GeomType, Pos, Rot, Vector, chamfer

HERE = Path(sys._getframe().f_code.co_filename).resolve().parent
FRAME = HERE.parent / "so101-grinder-wrist-m4" / "part.py"
src = FRAME.read_text()
head = src[:src.index("# ================= build")]
F: dict = {"__name__": "frame_head"}
exec(compile(head, str(FRAME), "exec"), F)

AX, AZ = F["AX"], F["AZ"]
SPLIT_GAP, EAR_DZ, EAR_HALF = F["SPLIT_GAP"], F["EAR_DZ"], F["EAR_HALF"]
BORE_CLEAR, RING_WALL = F["BORE_CLEAR"], F["RING_WALL"]
body_r, y_of_body_z, body_cutter = F["body_r"], F["y_of_body_z"], F["body_cutter"]

Y0, Y1 = y_of_body_z(F["RING_A"][1]), y_of_body_z(F["RING_B"][0])     # the frame's saddle span, y descending
X0 = AX + SPLIT_GAP / 2                                                 # the cap's split face
EAR_T = 10.0                                                            # along x, under the bolt head
M3_CLEAR = 4.45                                                         # fit case clearance_m4 (name kept from the M3 version)
BOLT_L, BOLT_HEAD_D = F["BOLT_L"], F["BOLT_HEAD_D"]                    # ISO 4762 M4x20


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


r_out = body_r(24.5) + BORE_CLEAR + RING_WALL
# a 16-sided outside, drawn round the circle so the wall is at least RING_WALL everywhere
from build123d import RegularPolygon, extrude, Plane
ring = extrude(Plane(origin=(AX, Y0, AZ), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) *
               RegularPolygon(r_out, 16, major_radius=False, rotation=11.25), Y0 - Y1)
cap = ring & box(X0, AX + r_out + 1, Y1 - 1, Y0 + 1, AZ - r_out - 1, AZ + r_out + 1)
# ears, joined to the ring by a web of the same thickness
cap += box(X0, X0 + EAR_T, Y1, Y0, AZ + r_out - 12, AZ + EAR_DZ + EAR_HALF)
cap += box(X0, X0 + EAR_T, Y1, Y0, AZ - EAR_DZ - EAR_HALF, AZ - r_out + 12)
# bore: the body through the cap's length, as cones through these body heights
BORE_ZS = [4.0, 6.0, 8.0, 10.0, 13.0, 16.0, 19.0, 22.0, 26.0, 30.0, 34.0, 40.0, 46.0, 52.0, 57.0, 62.0]
cap -= body_cutter(BORE_ZS, BORE_CLEAR)
# bolt holes along x through the ears
SAD_YC = (Y0 + Y1) / 2
SCREWS = [(SAD_YC, AZ + EAR_DZ), (SAD_YC, AZ - EAR_DZ)]
for y, z in SCREWS:
    cap -= Pos(X0 + EAR_T / 2, y, z) * Rot(0, 90, 0) * Cylinder(M3_CLEAR / 2, EAR_T + 2)
cap = cap.solids()[0] if len(cap.solids()) == 1 else cap

# print standing on its end face at y = Y1
PRINT_POSE = Pos(0, 0, 0) * Rot(-90, 0, 0) * Pos(-AX, -Y1, -AZ)
part = PRINT_POSE * cap
bb = part.bounding_box()
part = Pos(0, 0, -bb.min.Z) * part
part = part.solids()[0]
outer = [e for e in part.edges().filter_by_position(Axis.Z, -0.01, 0.01)
         if e.geom_type == GeomType.LINE]                                   # not the bore's edge
part = part.chamfer(0.4, None, outer)                                                    # first-layer chamfer

# ================= measurements =================
P = Pos(0, 0, -bb.min.Z) * PRINT_POSE
print(f"cap y {Y1:.2f}..{Y0:.2f} (length {Y0 - Y1:.2f}), split face x {X0:.2f}, gap to the frame {SPLIT_GAP:.2f}")
for z in BORE_ZS:
    print(f"body z {z:5.1f}: body r {body_r(z):.2f}, bore r {body_r(z) + BORE_CLEAR:.2f}")
body = F["body_solid"]()
c = cap & body
print(f"axial hold: the cap's bore is r {body_r(6) + BORE_CLEAR:.2f} at z 6 and {body_r(60) + BORE_CLEAR:.2f} at z 60, "
      f"the barrel r {body_r(26):.2f} at z 26 between them")
print(f"cap inside the body: {c.volume if c else 0.0:.3f} mm3; closing the {SPLIT_GAP} mm gap squeezes the body by "
      f"{SPLIT_GAP - 2 * BORE_CLEAR:.2f} mm across")
for y, z in SCREWS:
    fs = [f for f in cap.faces() if f.geom_type == GeomType.CYLINDER and (f.radius or 99) < 3
          and abs((f.bounding_box().min.Z + f.bounding_box().max.Z) / 2 - z) < 1
          and abs((f.bounding_box().min.Y + f.bounding_box().max.Y) / 2 - y) < 1]
    for f in fs:
        b = f.bounding_box()
        print(f"bolt hole z {z:.2f}: d {2 * f.radius:.2f}, x {b.min.X:.2f}..{b.max.X:.2f}")
print(f"M4x{BOLT_L:.0f}: through {EAR_T} ear + {SPLIT_GAP} gap, its tip {BOLT_L - EAR_T - SPLIT_GAP:.1f} mm into the frame's ear, "
      f"past the nut at {F['NUT_DEPTH']}..{F['NUT_DEPTH'] + F['NUT_T']} (hole {F['BOLT_HOLE_DEPTH']} deep)")
cb = cap.bounding_box()
print(f"cap F bbox x {cb.min.X:.1f}..{cb.max.X:.1f}, z {cb.min.Z:.1f}..{cb.max.Z:.1f}; volume {cap.volume / 1000:.1f} cm3")
bed = [f for f in part.faces() if f.geom_type == GeomType.PLANE and abs(f.center().Z) < 0.01]
print(f"on the bed: {sum(f.area for f in bed):.0f} mm2, height {part.bounding_box().size.Z:.1f}")


def pp(x, y, z):
    return tuple((P * Pos(x, y, z)).position)


intent = {
    "material_at": {
        "ring, middle": pp(AX + body_r(40) + 3, SAD_YC, AZ),
        "upper ear": pp(X0 + EAR_T / 2, SAD_YC, AZ + EAR_DZ + EAR_HALF - 1.5),
        "lower ear": pp(X0 + EAR_T / 2, SAD_YC, AZ - EAR_DZ - EAR_HALF + 1.5),
    },
    "empty_at": {
        "bore": pp(AX + 10, SAD_YC, AZ),
        "upper bolt hole": pp(X0 + EAR_T / 2, SAD_YC, AZ + EAR_DZ),
        "lower bolt hole": pp(X0 + EAR_T / 2, SAD_YC, AZ - EAR_DZ),
    },
    "tool_access": {
        f"{n} bolt head": {"from": pp(X0 + EAR_T, SAD_YC, z), "to": pp(X0 + EAR_T + 70, SAD_YC, z),
                                 "d": BOLT_HEAD_D + 1}
        for n, z in (("upper", AZ + EAR_DZ), ("lower", AZ - EAR_DZ))
    },
}
