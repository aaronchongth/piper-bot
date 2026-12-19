"""Drive fork v2 for the Piper Oudo grinder on the SO-101 follower's gripper motor (replaces so101-grinder-drive).

Same horn interface as v1: 4 M3x6 pan-head screws on the horn's 9.9 mm square plus the centre screw, through a 3.5 mm
plate, with key paths down the tube. The body above the tube is a solid 45 degree cone cut to a slab |v| <= V_OUT, and the
cavity the handle sits in is the handle's own outline: for every distance w from the horn, the handle's widest extent
across the jaws (v) over its whole length (u) and over every seat depth from 17 to 22 mm, plus 0.3 mm. That outline is
the same at every u, so the handle still slides out sideways along u; but each knob now meets both jaws at its widest
point, and the handle fits one way round only (its knobs are offset to opposite sides of the stem).

An M3x12 socket-head screw through the -v jaw, into an M3 nut in a slot open at the jaw's top, pushes a loose printed pad
(so101-grinder-drive-v2-pad) out of a pocket in the jaw onto the taller knob, which takes up the last of the play.

Frame (mm), as printed: z = w, the distance from the horn face (the hub plate on the bed); x = u, along the jaws;
y = v, across them. The motor axis is z.
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import (Axis, Box, Cylinder, Face, GeomType, Plane, Polygon, Pos, RegularPolygon, Rot, Vector, Wire,
                       chamfer, extrude, revolve)

HERE = Path(sys._getframe().f_code.co_filename).resolve().parent

# ---------- horn interface (as v1) ----------
HORN_SQ = 9.9
M3_CLEAR = 3.35                  # fit case clearance_m3
PLATE = 3.5
HEAD_D = 5.6                     # ISO 7045 M3 pan head
HUB_R = 10.0
HUB_STRAIGHT = 5.8
TUBE_R = 18.5                    # until w 21.5: the roll motor and its link sweep there
TOOL_R = 10.5
W_FUNNEL = 21.5
BORE_Z0 = 9.0
KEY_R = 3.4

# ---------- jaws ----------
FLOOR_TOP = 26.0                 # the handle's top sits 1 mm above at the shallowest seat (frame: W_HANDLE_TOP 27.0)
SWEEP_R = 46.3                   # the frame is clear of a sweep of this radius (so101-grinder-wrist(-m4) SWEEP_R)
V_OUT = 24.0                     # the jaws' outer faces
W_END = 60.0                     # both knobs are between the jaws for every seat (the taller knob ends at w 52)
CLEAR = 0.3                      # all round the handle's outline
OVERHANG_K = math.tan(math.radians(40))   # the cavity may narrow upwards at most 40 degrees from vertical
SEAT_RANGE = (17.0, 22.0)
HANDLE_TOP_Z = 89.8

# ---------- pinch screw and pad ----------
PAD_U = (-28.5, -19.5)           # on the -v jaw, facing the taller knob's widest part (its centre u -24)
PAD_W = (38.0, 44.0)             # the taller knob's widest band is w 36..48 over the seat range
PAD_T = 3.0
SCREW_U, SCREW_W = -24.0, 41.0
SCREW_L = 12.0                   # M3x12 ISO 4762: head on the outer face, tip up to 0.9 mm past the pocket's back
NUT_AF = 5.75                    # fit case nut_trap_m3
NUT_SLOT_T = 3.0                 # ISO 4032 M3 nut 2.4 thick
NUT_V = (-20.5, -17.5)
SCREW_HEAD_D = 5.5

# ---------- the handle's outline (piper-top.stl, the user's; it matches their calipers to 0.5 mm) ----------
top = trimesh.load(str(HERE / "ref" / "piper-top.stl"))
tv = top.vertices
low = tv[tv[:, 2] < 3]
cx, cy = (low[:, 0].min() + low[:, 0].max()) / 2, (low[:, 1].min() + low[:, 1].max()) / 2
pts = np.vstack([tv, trimesh.sample.sample_surface(top, 400000, seed=3)[0]])
# the top goes in handle first: turned end for end about the STL's y axis, so u = -x, v = y, w from -z (a proper
# rotation; u = x with w from -z would be the mirror image, whose taller knob is on the other side of the axis)
hu, hv, hz = -(pts[:, 0] - cx), pts[:, 1] - cy, pts[:, 2]
DW = 0.5
W_GRID = np.arange(FLOOR_TOP, W_END + 1.0 + DW / 2, DW)
vmax = np.full(len(W_GRID), -np.inf)
vmin = np.full(len(W_GRID), np.inf)
for seat in np.linspace(*SEAT_RANGE, 11):
    w = FLOOR_TOP + 1.0 + (seat - SEAT_RANGE[0]) + (HANDLE_TOP_Z - hz)
    idx = np.floor((w - FLOOR_TOP) / DW).astype(int)
    for k in (-1, 0, 1):                       # each bin takes its neighbours' points too
        j = idx + k
        ok = (j >= 0) & (j < len(W_GRID))
        np.maximum.at(vmax, j[ok], hv[ok])
        np.minimum.at(vmin, j[ok], hv[ok])
first = np.argmax(np.isfinite(vmax))
vmax[:first], vmin[:first] = vmax[first], vmin[first]
f_plus, f_minus = vmax + CLEAR, vmin - CLEAR
env_plus, env_minus = f_plus.copy(), f_minus.copy()
for i in range(1, len(W_GRID)):                # printable: no narrowing upwards faster than OVERHANG_K
    f_plus[i] = max(f_plus[i], f_plus[i - 1] - OVERHANG_K * DW)
    f_minus[i] = min(f_minus[i], f_minus[i - 1] + OVERHANG_K * DW)


def body():
    prof = [(0, 0), (HUB_R, 0), (HUB_R, HUB_STRAIGHT), (TUBE_R, HUB_STRAIGHT + (TUBE_R - HUB_R)), (TUBE_R, W_FUNNEL),
            (SWEEP_R, W_FUNNEL + SWEEP_R - TUBE_R), (SWEEP_R, W_END), (0, W_END)]
    solid = revolve(Face(Wire.make_polygon([(r, 0, z) for r, z in prof], close=True)), Axis.Z, 360)
    slab = Pos(0, 0, W_END / 2) * Box(200, 2 * V_OUT, W_END + 2)
    keep_round = Pos(0, 0, W_FUNNEL / 2) * Cylinder(TUBE_R + 0.01, W_FUNNEL)       # hub and tube stay round
    return (solid & slab) + (solid & keep_round)


part = body()
# cavity: the outline in (v, w), the same for every u
outline = [(f_minus[0], FLOOR_TOP)] + [(f_minus[i], W_GRID[i]) for i in range(len(W_GRID))] + \
          [(f_minus[-1], W_END + 2)] + [(f_plus[-1], W_END + 2)] + \
          [(f_plus[i], W_GRID[i]) for i in reversed(range(len(W_GRID)))] + [(f_plus[0], FLOOR_TOP)]
# Plane.YZ: local x = v (F y), local y = w (F z), normal +u; centred extrude both ways
cavity = extrude(Plane.YZ * Polygon(*outline, align=None), 60, both=True)
part -= cavity
# tool paths to the horn screws (as v1)
# the key bore runs up through the jaws: the cavity is narrow at the floor, where the handle's dome is
part -= Pos(0, 0, (BORE_Z0 + W_END + 1) / 2) * Cylinder(TOOL_R, W_END + 1 - BORE_Z0)
SCREWS = [(sx * HORN_SQ / 2, sy * HORN_SQ / 2) for sx in (-1, 1) for sy in (-1, 1)]
for x, y in SCREWS + [(0, 0)]:
    part -= Pos(x, y, (PLATE + BORE_Z0 + 0.5) / 2) * Cylinder(KEY_R if (x, y) != (0, 0) else 4.5, BORE_Z0 + 0.5 - PLATE)
    if (x, y) != (0, 0):
        ang = math.degrees(math.atan2(y, x))
        part -= Rot(0, 0, ang) * Pos(10.5, 0, (PLATE + BORE_Z0) / 2) * Box(7.0, 2 * KEY_R, BORE_Z0 - PLATE)
for x, y in SCREWS + [(0, 0)]:
    part -= Pos(x, y, PLATE / 2) * Cylinder(M3_CLEAR / 2, PLATE + 0.2)

# pad pocket in the -v jaw, its back PAD_T behind the jaw's face at its deepest point there
i0, i1 = np.searchsorted(W_GRID, PAD_W[0]), np.searchsorted(W_GRID, PAD_W[1])
face_at_pad = float(f_minus[i0:i1 + 1].min())
POCKET_BACK = face_at_pad - PAD_T
part -= Pos((PAD_U[0] + PAD_U[1]) / 2, (POCKET_BACK + face_at_pad + 2) / 2, (PAD_W[0] + PAD_W[1]) / 2) * \
    Box(PAD_U[1] - PAD_U[0], face_at_pad + 2 - POCKET_BACK, PAD_W[1] - PAD_W[0])
# pinch screw: clearance hole from the outer face to the pocket, nut slot open at the jaw's top
part -= Pos(SCREW_U, (-V_OUT - 1 + POCKET_BACK) / 2, SCREW_W) * Rot(90, 0, 0) * Cylinder(M3_CLEAR / 2,
                                                                                    POCKET_BACK + V_OUT + 1)
nut = extrude(Plane(origin=(SCREW_U, NUT_V[0], SCREW_W), x_dir=(1, 0, 0), z_dir=(0, 1, 0)) *
              RegularPolygon(NUT_AF / 2, 6, major_radius=False, rotation=30), NUT_SLOT_T)
nslot = Pos(SCREW_U, (NUT_V[0] + NUT_V[1]) / 2, (SCREW_W + W_END + 1) / 2) * Box(NUT_AF, NUT_SLOT_T, W_END + 1 - SCREW_W)
part -= nut + nslot
part = chamfer(part.edges().filter_by_position(Axis.Z, -0.01, 0.01).filter_by(GeomType.CIRCLE)
               .group_by(lambda e: -e.radius)[0], 0.4)
if len(part.solids()) == 1:
    part = part.solids()[0]

# ================= measurements =================
bb = part.bounding_box()
print(f"fork bbox u {bb.min.X:.1f}..{bb.max.X:.1f}, v {bb.min.Y:.1f}..{bb.max.Y:.1f}, w {bb.min.Z:.2f}..{bb.max.Z:.2f}; "
      f"volume {part.volume / 1000:.1f} cm3")
rad = []
for w in (2, 5.7, 8, 14, 20, 21.4, 25, 30, 40, 50, 59.9):
    sl = part & Pos(0, 0, w) * Box(200, 200, 0.05)
    rad.append((w, round(max(math.hypot(p.X, p.Y) for p in sl.vertices()), 2) if sl else 0))
print("largest radius at w:", rad, f"(frame clear of: hub/tube as v1 below w 21.5, r {SWEEP_R} beyond)")
for x, y in SCREWS + [(0, 0)]:
    f = [f for f in part.faces() if f.geom_type == GeomType.CYLINDER and (f.radius or 99) < 2
         and math.hypot((f.bounding_box().min.X + f.bounding_box().max.X) / 2 - x,
                        (f.bounding_box().min.Y + f.bounding_box().max.Y) / 2 - y) < 0.3 and f.bounding_box().max.Z < 4]
    for ff in f:
        print(f"horn screw hole at ({x:+.2f}, {y:+.2f}): d {2 * ff.radius:.2f}")
for wq in (27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60):
    i = min(np.searchsorted(W_GRID, wq), len(W_GRID) - 1)
    print(f"w {wq}: handle v {vmin[i]:6.2f}..{vmax[i]:6.2f} (all seats), jaws {f_minus[i]:6.2f}..{f_plus[i]:6.2f}; "
          f"jaw thickness +v {V_OUT - f_plus[i]:.1f}, -v {V_OUT + f_minus[i]:.1f}")
widen = max(float(np.max(f_plus - env_plus)), float(np.max(env_minus - f_minus)))
print(f"widened past outline + {CLEAR} for printing (40 degree limit): up to {widen:.2f} mm")

# the handle in the fork: points inside, closest approach, and rotational play, as drawn and turned 180
sample = pts[::5]
for flip in (1, -1):
    for seat in (SEAT_RANGE[0], sum(SEAT_RANGE) / 2, SEAT_RANGE[1]):
        su, sv = -(sample[:, 0] - cx) * flip, (sample[:, 1] - cy) * flip
        sw = FLOOR_TOP + 1.0 + (seat - SEAT_RANGE[0]) + (HANDLE_TOP_Z - sample[:, 2])
        jaw = (sw >= FLOOR_TOP) & (sw <= W_END)
        fp = np.interp(sw[jaw], W_GRID, f_plus)
        fm = np.interp(sw[jaw], W_GRID, f_minus)
        gp, gm = fp - sv[jaw], sv[jaw] - fm
        hits = int(np.sum((gp < 0) | (gm < 0)))
        uu = su[jaw]
        # turning by +theta moves v by u * theta: points at u > 0 close on the +v jaw, at u < 0 on the -v jaw
        # the key bore takes the jaws away within r TOOL_R of the axis: only points beyond |u| TOOL_R count
        far = np.abs(uu) > TOOL_R
        with np.errstate(divide="ignore", invalid="ignore"):
            tp = min(np.min(np.where(far & (uu > 0), gp / uu, np.inf)), np.min(np.where(far & (uu < 0), gm / -uu, np.inf)))
            tm = min(np.min(np.where(far & (uu > 0), gm / uu, np.inf)), np.min(np.where(far & (uu < 0), gp / -uu, np.inf)))
        play = math.degrees(tp + tm) if hits == 0 else float("nan")
        print(f"top {'as drawn' if flip > 0 else 'turned 180'}, seated {seat:.1f}: handle points inside the jaws {hits}, "
              f"closest {min(gp.min(), gm.min()):.2f} mm, free turn {math.degrees(tp):.2f} + {math.degrees(tm):.2f} = "
              f"{play:.2f} deg before the pad")
# the pad on the taller knob
for seat in (SEAT_RANGE[0], sum(SEAT_RANGE) / 2, SEAT_RANGE[1]):
    su, sv = -(sample[:, 0] - cx), sample[:, 1] - cy
    sw = FLOOR_TOP + 1.0 + (seat - SEAT_RANGE[0]) + (HANDLE_TOP_Z - sample[:, 2])
    m = (su >= PAD_U[0]) & (su <= PAD_U[1]) & (sw >= PAD_W[0]) & (sw <= PAD_W[1])
    gap = (sv[m] - face_at_pad).min() if m.any() else float("nan")
    print(f"seated {seat:.1f}: the knob is {gap:.2f} mm from the pad's face (pad travel {SCREW_L - (V_OUT + POCKET_BACK):.2f})")
print(f"pad pocket u {PAD_U[0]}..{PAD_U[1]}, w {PAD_W[0]}..{PAD_W[1]}, v {POCKET_BACK:.2f}..{face_at_pad:.2f} (depth {PAD_T})")
print(f"pinch screw M3x{SCREW_L:.0f}: hole d {M3_CLEAR} from v {-V_OUT} to {POCKET_BACK:.2f}; seated, its tip at v "
      f"{-V_OUT + SCREW_L:.2f}; nut slot v {NUT_V[0]}..{NUT_V[1]}, {NUT_AF} across flats, open at w {W_END}; "
      f"wall outside the nut {NUT_V[0] + V_OUT:.1f}, between nut and pocket {POCKET_BACK - NUT_V[1]:.1f}")
nf = sorted({round(f.center().X - SCREW_U, 3) for f in part.faces() if f.geom_type == GeomType.PLANE
             and abs(abs(f.normal_at().X) - 1) < 1e-6 and abs(f.center().X - SCREW_U) < 3.5
             and NUT_V[0] - 0.01 < f.center().Y < NUT_V[1] + 0.01})
print(f"nut slot flats at u {nf} from the screw")
print("fasteners: 4 M3x6 ISO 7045 pan head + the horn's centre screw (stock); 1 M3x12 ISO 4762 + 1 M3 ISO 4032 nut (pinch)")

intent = {
    "material_at": {
        "hub plate": (0, 7.0, 1.5),
        "hub between the key paths": (7.0, 0, PLATE + 3.0),
        "+v jaw": (0, V_OUT - 2, 45.0),
        "-v jaw": (0, -V_OUT + 2, 45.0),
        "+v jaw, far end": (30.0, V_OUT - 2, W_END - 2),
    },
    "empty_at": {
        **{f"screw hole {i + 1}": (x, y, 1.5) for i, (x, y) in enumerate(SCREWS)},
        "centre hole": (0, 0, 1.5),
        "tool bore": (0, 0, 15.0),
        "between the jaws": (30.0, 0, 50.0),
        "pad pocket": (SCREW_U + 3, POCKET_BACK + 1, SCREW_W + 2),
        "pinch screw hole": (SCREW_U, -V_OUT + 1, SCREW_W),
        "nut slot": (SCREW_U, (NUT_V[0] + NUT_V[1]) / 2, W_END - 2),
    },
    "tool_access": {
        **{f"hex key, horn screw {i + 1}": {"from": (x, y, PLATE + 1.8), "to": (x, y, PLATE + 1.8 + 80), "d": HEAD_D + 1}
           for i, (x, y) in enumerate(SCREWS)},
        "centre screw": {"from": (0, 0, PLATE + 1.8), "to": (0, 0, PLATE + 1.8 + 80), "d": HEAD_D + 1},
        "pinch screw head": {"from": (SCREW_U, -V_OUT, SCREW_W), "to": (SCREW_U, -V_OUT - 65, SCREW_W), "d": SCREW_HEAD_D + 1},
        "pinch nut, into its slot": {"from": (SCREW_U, (NUT_V[0] + NUT_V[1]) / 2, SCREW_W),
                                     "to": (SCREW_U, (NUT_V[0] + NUT_V[1]) / 2, SCREW_W + 65), "d": NUT_SLOT_T - 0.1},
        # the pad goes in by hand: along the cavity (u) to the pocket, then a short step across (v) into it
        "pad, along the cavity": {"from": (SCREW_U, 2.0, SCREW_W), "to": (SCREW_U - 70, 2.0, SCREW_W), "d": PAD_W[1] - PAD_W[0] - 0.1},
        "pad, into its pocket": {"from": (SCREW_U, POCKET_BACK + PAD_T / 2, SCREW_W), "to": (SCREW_U, 2.0, SCREW_W),
                                 "d": PAD_W[1] - PAD_W[0] - 0.1},
    },
}
