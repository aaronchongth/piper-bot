"""SO-101 follower wrist frame for a Piper Oudo pepper grinder (replaces Wrist_Roll_Follower_SO101).

Built on the stock part (ref/Wrist_Roll_Follower_SO101.step, TheRobotStudio/SO-ARM100): its roll-horn mount, motor pocket and motor screw
holes stay exactly as they are. The fixed jaw fin is cut off, and a spine carries a cradle that grips the grinder's body
coaxially with the gripper motor. A separate cap (so101-grinder-clamp-m4) closes the cradle with 2 M4x20 socket-head bolts
into 2 M4 nuts held in slots in this part's ears;
at the cradle's end, 2 M3 holes with nut slots take the output-end camera bracket (so101-grinder-cam-tip); the drive fork (so101-grinder-drive) on the gripper motor's horn turns the T-handle.

Frame F (mm), the stock part's own: the roll axis is z through x = y = 0, the roll horn is under z = 0; the gripper
motor's shaft runs along y through x = 20.0, z = 24.35 and its horn face is y = -18.78. The grinder lies along -y.
Printed with F's -x face down: bed z = x + 41.
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import (Axis, Box, Compound, Cylinder, Face, GeomType, Location, Plane, Polygon, Pos, RegularPolygon, Rot, Solid,
                       Vector, Wire, extrude, import_step, revolve)

HERE = Path(sys._getframe().f_code.co_filename).resolve().parent

# ---------- the stock wrist and gripper motor (F) ----------
AX, AZ = 20.0, 24.35            # gripper motor shaft axis, along y
Y_HORN = -18.78                 # horn face; the stock jaw's plate sits on it
BACK_X = -35.2                  # the stock part's back face
FIN_CUT_Z = 48.0                # the jaw fin is cut off above this
ROLL_KEEP_R = 40.0              # the roll motor and Wrist_Roll_Pitch sweep r <= 37.4 about the roll axis, below z 6
ROLL_KEEP_Z = 6.0

# ---------- the drive fork and grinder stack, as distances w = Y_HORN - y from the horn face ----------
W_HANDLE_TOP = 27.0             # top of the T-handle, 1 mm clear of the fork's floor (so101-grinder-drive)
SWEEP_R = 46.3                  # fork tine corners; the handle itself reaches 39.51
TOP_LEN = 89.17                 # piper-top.stl height
TOP_SEAT_RANGE = (17.0, 22.0)   # how far the top's skirt sits in the body's neck: about 20 (the user; the skirt is widest
                                # at 20-21 mm from its end, just inside the neck's r 16.5 bore)
W_BODY_TOP = W_HANDLE_TOP + TOP_LEN - TOP_SEAT_RANGE[0]     # body z 90.03 here; the handle top is at W_HANDLE_TOP at the
                                                            # shallowest seat, up to 5 mm further out at the deepest
W_FORK_END = 72.0               # the drive's tines end here (so101-grinder-drive W_END)
BODY_TOP_Z = 90.03


def y_of_body_z(z):
    return Y_HORN - (W_BODY_TOP + (BODY_TOP_Z - z))


# ---------- cradle ----------
RING_A = (52.0, 60.0)           # body z bands gripped by the two cheeks
RING_B = (6.0, 14.0)            # below the bulge (r 34.04 at z 26), r 30.75..32.91: with cheek A it traps the bulge both ways;
                                # the base face (z 0) stays clear for the magnetic bottom piece
BORE_CLEAR = 0.15
SPLIT_GAP = 1.0                 # between frame and cap at x = AX, closed by the thumbscrews
EAR_DZ = 52.0                   # thumbscrew axes at z = AZ +- EAR_DZ, along x
EAR_HALF = 7.0                  # 1 mm more than the M3 version: 2.8 mm beside the M4 nut's corners
BOLT_HOLE_D = 4.45              # fit case clearance_m4
BOLT_L = 20.0                   # M4x20 ISO 4762: 10 mm cap ear + 1 mm gap, its tip 9 mm into the frame's ear
BOLT_HOLE_DEPTH = 14.0          # from the split face: room for M4x25
BOLT_HEAD_D = 7.0               # ISO 4762 M4 head
NUT_AF = 7.25                   # ISO 4032 M4: 7.0 across flats, 3.2 thick; no fit case for it, so the 0.25 mm the
                                # nut_trap_m3 (5.5 -> 5.75) and nut_trap_m5 (8.0 -> 8.25) cases add
NUT_T = 3.2
NUT_POCKET_T = NUT_AF           # the nut's path in is round (d 5.65), so the slot is as tall as it is wide; the bolt
                                # pulls the nut against the slot's wall nearer the split face
NUT_DEPTH = 4.5                 # from the split face to the slot (the nut's near face); the nut ends at 7.7, the bolt tip at 9

# ---------- spine ----------
BED_X = -41.0
FLANGE_T = 6.0
RIB_T = 6.0
TOP_RIB = (AZ + EAR_DZ - RIB_T / 2, AZ + EAR_DZ + RIB_T / 2)     # z 73.35..79.35: 2.7 outside the fork sweep
BOT_RIB = (AZ - EAR_DZ - RIB_T / 2, AZ - EAR_DZ + RIB_T / 2)     # z -30.65..-24.65
RIB_TOP_X = -26.0
STRIP_W = 12.0                  # flange strips under the ribs
CHEEK_T = 6.0
RING_WALL = 6.0                 # around the bore
ROOT_Y = 15.5                   # behind the stock back wall


def bed_box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


# ---------- grinder profiles from the person's meshes ----------
def radius_profile(stl, axis_xy, zs):
    m = trimesh.load(str(stl))
    T = m.vertices[m.faces]
    out = []
    for z in zs:
        d = T[:, :, 2] - z
        sel = (d.min(1) < 0) & (d.max(1) > 0)
        best = 0.0
        for tri, dd in zip(T[sel], d[sel]):
            for i in range(3):
                a, b, da, db = tri[i], tri[(i + 1) % 3], dd[i], dd[(i + 1) % 3]
                if (da < 0) != (db < 0):
                    p = a + (b - a) * (da / (da - db))
                    best = max(best, math.hypot(p[0] - axis_xy[0], p[1] - axis_xy[1]))
        out.append(best)
    return out


body_mesh = trimesh.load(str(HERE / "ref" / "piper-body.stl"))
BODY_AXIS = ((body_mesh.bounds[0][0] + body_mesh.bounds[1][0]) / 2, (body_mesh.bounds[0][1] + body_mesh.bounds[1][1]) / 2)
BODY_ZS = [z * 1.0 for z in range(0, 91)]
BODY_ZS[0], BODY_ZS[-1] = 0.05, 89.98
BODY_R = radius_profile(HERE / "ref" / "piper-body.stl", BODY_AXIS, BODY_ZS)


def body_r(z):
    return float(np.interp(z, BODY_ZS, BODY_R))


def along_axis(profile, extra=0.0):
    """Solid of revolution about the motor axis from (y, r) pairs (y descending)."""
    face = Face(Wire.make_polygon([(x, 0, y) for x, y in [(0.0, profile[0][0])] +
                                   [(r + extra, y) for y, r in profile] + [(0.0, profile[-1][0])]], close=True))
    # revolved about local z (= F's y); a quarter turn about x puts local z on F's y, then onto the motor axis
    return Location((AX, 0, AZ), (1, 0, 0), -90) * revolve(face, Axis.Z, 360)


def body_solid(extra=0.0, z0=0.05, z1=89.98):
    prof = [(y_of_body_z(z), body_r(z)) for z in BODY_ZS if z0 <= z <= z1]
    return along_axis(prof, extra)


def body_cutter(zs, extra):
    """The body as a few cones through the given body heights (few faces keep the comparison with the original quick)."""
    zs = sorted(zs, reverse=True)
    return along_axis([(y_of_body_z(z), body_r(z)) for z in zs], extra)


# ================= build =================
PRINT_POSE = Pos(0, 0, -BED_X) * Rot(0, -90, 0)
stock = import_step(str(HERE / "ref" / "Wrist_Roll_Follower_SO101.step")).solids()[0]

fin = bed_box(-40, 35, -30, 32, FIN_CUT_Z, 110)
frame = stock - fin

y_a0, y_a1 = y_of_body_z(RING_A[1]), y_of_body_z(RING_A[0])     # cheek A, y descending
y_b0, y_b1 = y_of_body_z(RING_B[1]), y_of_body_z(RING_B[0])
Y_SAD0, Y_SAD1 = y_a0, y_b1                                      # saddle y span (y_a0 > y_b1)
Y_TIP = Y_SAD1
split_x = AX - SPLIT_GAP / 2
flange_x = (BED_X, BED_X + FLANGE_T)

adds = []
# root plate on the stock back wall (z >= 6 keeps it out of the roll motor's sweep)
adds.append(bed_box(*flange_x, -45, ROOT_Y, ROLL_KEEP_Z, TOP_RIB[1]))
# fill under what is left of the fin's sloping back face (it would print as a 20 degree overhang)
adds.append(bed_box(BED_X, -32.0, -16, 16, 36, FIN_CUT_Z))
# two flange strips under the ribs, and a Warren truss between them
adds.append(bed_box(*flange_x, Y_TIP, -40, TOP_RIB[1] - STRIP_W, TOP_RIB[1]))
adds.append(bed_box(*flange_x, Y_TIP, -45, BOT_RIB[0], BOT_RIB[0] + STRIP_W))
nodes_y = [-45 + (Y_SAD0 + 45) * i / 4 for i in range(5)]
for i in range(4):
    ya, yb = nodes_y[i], nodes_y[i + 1]
    za, zb = (TOP_RIB[1] - STRIP_W / 2, BOT_RIB[0] + STRIP_W / 2)
    if i % 2:
        za, zb = zb, za
    L = math.hypot(yb - ya, zb - za)
    ang = math.degrees(math.atan2(zb - za, yb - ya))
    adds.append(Pos(BED_X + FLANGE_T / 2, (ya + yb) / 2, (za + zb) / 2) * Rot(ang, 0, 0) * Box(FLANGE_T, L + 6, 7))
# ribs standing on the strips, outside the fork's sweep
adds.append(bed_box(BED_X, RIB_TOP_X, Y_TIP, ROOT_Y, *TOP_RIB))
adds.append(bed_box(BED_X, RIB_TOP_X, Y_TIP, -45, *BOT_RIB))
# at the cradle the ribs rise to the split plane (ear walls), reached by 45 degree ramps
for z0, z1 in (TOP_RIB, BOT_RIB):
    adds.append(bed_box(BED_X, split_x, Y_TIP, Y_SAD0, z0, z1))
    run = split_x - RIB_TOP_X
    ramp = [(Y_SAD0 - 1, RIB_TOP_X), (Y_SAD0 - 1, split_x), (Y_SAD0 - 1 + run, RIB_TOP_X)]
    # sketch plane: local x = F y, local y = -F x
    adds.append(extrude(Plane(origin=(0, 0, z0), x_dir=(0, 1, 0), z_dir=(0, 0, 1)) *
                        Polygon(*[(y, -x) for y, x in ramp], align=None), z1 - z0))
# insert bosses on top of the ear walls, 12 wide, flaring from the 6 mm wall at 45 degrees
for zc in (AZ + EAR_DZ, AZ - EAR_DZ):
    prof = [(zc - RIB_T / 2, split_x - 14), (zc - EAR_HALF, split_x - 14 + (EAR_HALF - RIB_T / 2)),
            (zc - EAR_HALF, split_x), (zc + EAR_HALF, split_x), (zc + EAR_HALF, split_x - 14 + (EAR_HALF - RIB_T / 2)),
            (zc + RIB_T / 2, split_x - 14)]
    # sketch plane: local x = F z, local y = -F x
    adds.append(extrude(Plane(origin=(0, Y_SAD0, 0), x_dir=(0, 0, 1), z_dir=(0, -1, 0)) *
                        Polygon(*[(z, -x) for z, x in prof], align=None), Y_SAD0 - Y_SAD1))
# cheeks: plates from the flange to the split plane, between the ear walls
for y0, y1 in ((y_a0, y_a1), (y_b0, y_b1)):
    mid = (y0 + y1) / 2
    adds.append(bed_box(BED_X, split_x, mid - CHEEK_T / 2, mid + CHEEK_T / 2, BOT_RIB[0], TOP_RIB[1]))

for a in adds:
    frame = frame + a

# cradle bore: the body, a little larger, through both cheeks
# cones through these heights, 2 mm past each cheek (the profile is convex: a few chords at cheek B)
bore = (body_cutter([RING_B[0] - 2, RING_B[0] + 1, (RING_B[0] + RING_B[1]) / 2, RING_B[1] - 1, RING_B[1] + 2], BORE_CLEAR)
        + body_cutter([RING_A[0] - 2, RING_A[1] + 2], BORE_CLEAR))
frame = frame - bore
frame = frame - bed_box(split_x, 200, Y_TIP - 1, Y_SAD0 + 1, -100, 200)
# windows in the cheeks, leaving a 6 mm ring around the bore, legs to the flange and webs to the ear walls;
# every window's top is a 45 degree roof
r_ring = body_r(24.5) + BORE_CLEAR + RING_WALL
fl = BED_X + FLANGE_T + 1.5                       # window floors, just above the flange
inner_top, inner_bot = TOP_RIB[0] - 1.5, BOT_RIB[1] + 1.5   # window sides, inside the ear walls
windows = [
    # under the bore, between two 45 degree legs
    [(AZ - 12, fl), (AZ + 12, fl), (AZ + 12, AX - r_ring - 12), (AZ, AX - r_ring), (AZ - 12, AX - r_ring - 12)],
]
for side in (inner_top, inner_bot):
    near = AZ + math.copysign(17.0, side - AZ)          # beside the leg under the bore
    rise = abs(side - near)
    # roof rises at 45 degrees away from the bore, staying under the ring
    windows.append([(near, fl), (side, fl), (side, fl + 4 + rise), (near, fl + 4)])
for y0, y1 in ((y_a0, y_a1), (y_b0, y_b1)):
    for tri in windows:
        # sketch plane: local x = F z, local y = -F x
        win = extrude(Plane(origin=(0, y0 + 1, 0), x_dir=(0, 0, 1), z_dir=(0, -1, 0)) *
                      Polygon(*[(z, -x) for z, x in tri], align=None), (y0 - y1) + 2)
        frame = frame - win

# a window in the root plate between the stock back wall and the top rib (a hole through a bed-level plate)
frame = frame - bed_box(BED_X - 1, BED_X + FLANGE_T + 1, -38, 10, FIN_CUT_Z + 4, TOP_RIB[0] - 5)

# The stock cable clip at y 24..27.8, z 5.95..11.95 has two prongs with 1.4 mm lips closing its mouth to 2.07 mm.
# Printed on its back, the +x prong's lip hangs over the mouth and starts in mid-air. Its inner face becomes a 45 degree
# slope rising from the notch bottom, and the retaining lip moves to the -x prong, where it grows up from the prong.
CLIP_Z = (5.95, 11.95)
CLIP_CEIL = (8.53, 24.2)                       # the +x prong's inner face at the notch bottom
CLIP_MOUTH = 2.07                              # as the stock clip
CLIP_LIP_Y = (26.6, 27.7)
lip_top = CLIP_CEIL[0] + (CLIP_LIP_Y[0] - CLIP_CEIL[1]) - CLIP_MOUTH * math.sqrt(2)


def clip_prism(pts):
    # sketch plane: local x = F x, local y = F y, extruded along +z
    return extrude(Plane(origin=(0, 0, CLIP_Z[0] - 0.05), x_dir=(1, 0, 0), z_dir=(0, 0, 1)) *
                   Polygon(*pts, align=None), CLIP_Z[1] - CLIP_Z[0] + 0.1, dir=(0, 0, 1))


clip_cut = clip_prism([(7.0, CLIP_CEIL[1]), CLIP_CEIL, (CLIP_CEIL[0] + 4.2, CLIP_CEIL[1] + 4.2), (7.0, CLIP_CEIL[1] + 4.2)])
clip_lip = bed_box(4.9, lip_top, CLIP_LIP_Y[0], CLIP_LIP_Y[1], CLIP_Z[0], CLIP_Z[1])
frame = frame - clip_cut + clip_lip

# M4 bolt holes in the ears, from the split face, and a nut slot in each, open to the ear's outer side (away from the
# grinder): the nut slides in before the cap goes on, its flats against the slot's sides, and seats on the bolt axis.
# Printed with x up, the slot's roof is a 5.75 mm bridge.
SAD_YC = (Y_SAD0 + Y_SAD1) / 2
BOLTS = [(split_x, SAD_YC, AZ + EAR_DZ), (split_x, SAD_YC, AZ - EAR_DZ)]
nut_x = (split_x - NUT_DEPTH - NUT_POCKET_T, split_x - NUT_DEPTH)
for x, y, z in BOLTS:
    frame = frame - Pos(x - BOLT_HOLE_DEPTH / 2 + 0.5, y, z) * Rot(0, 90, 0) * Cylinder(BOLT_HOLE_D / 2, BOLT_HOLE_DEPTH + 1)
    out = math.copysign(1, z - AZ)
    # a hexagon in the plane normal to x, flats facing +-y: rotate so that its corners point along z
    nut = extrude(Plane(origin=(nut_x[0], y, z), x_dir=(0, 0, 1), z_dir=(1, 0, 0)) *
                  RegularPolygon(NUT_AF / 2, 6, major_radius=False, rotation=0), NUT_POCKET_T)
    slot = bed_box(nut_x[0], nut_x[1], y - NUT_AF / 2, y + NUT_AF / 2, *sorted((z, z + out * (EAR_HALF + 2))))
    frame = frame - nut - slot

# ---------- output-end camera mount (so101-grinder-cam-tip) ----------
# A block on the -x side of cheek B, outside the grinder and its bore, with 2 M3 holes into its end face (y Y_TIP, the
# cradle's end) and a nut slot for each, open to the spine's outer face (x BED_X) like the ears' slots: an M3 nut slides
# in from outside, its flats against the slot's sides, and the bracket's M3x20 (or M3x16) bolts pull it home.
CAMTIP_BLOCK = (BED_X, -17.0, Y_TIP + 19.0, Y_TIP, 22.0, 68.0)    # x0, x1, y (inner), y (end face), z0, z1
CAMTIP_BOLTS = [(-27.0, 32.0), (-27.0, 58.0)]                     # (x, z), bolts along +y from the end face
CAMTIP_HOLE_D = 3.35                                              # fit case clearance_m3
CAMTIP_NUT_AF = 5.75                                              # fit case nut_trap_m3
CAMTIP_NUT_DEPTH = 4.5                                            # end face to the slot
CAMTIP_HOLE_DEPTH = 17.0                                          # M3x20 through a 5 mm flange reaches 15
bx0, bx1, by0, by1, bz0, bz1 = CAMTIP_BLOCK
frame = frame + bed_box(bx0, bx1, by1, by0, bz0, bz1)
camtip_ny = (Y_TIP + CAMTIP_NUT_DEPTH, Y_TIP + CAMTIP_NUT_DEPTH + CAMTIP_NUT_AF)
for x, z in CAMTIP_BOLTS:
    frame = frame - Pos(x, Y_TIP + (CAMTIP_HOLE_DEPTH - 1) / 2, z) * Rot(90, 0, 0) * Cylinder(CAMTIP_HOLE_D / 2,
                                                                                          CAMTIP_HOLE_DEPTH + 1)
    nut = extrude(Plane(origin=(x, camtip_ny[0], z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)) *
                  RegularPolygon(CAMTIP_NUT_AF / 2, 6, major_radius=False, rotation=0), CAMTIP_NUT_AF)
    slot = bed_box(BED_X - 1, x, camtip_ny[0], camtip_ny[1], z - CAMTIP_NUT_AF / 2, z + CAMTIP_NUT_AF / 2)
    frame = frame - nut - slot

frame_F = frame.solids()[0] if len(frame.solids()) == 1 else frame
part = PRINT_POSE * frame_F

# areas that change, in the bed frame
# ================= measurements =================
P = PRINT_POSE
print(f"motor axis x {AX} z {AZ}; horn face y {Y_HORN}")
print(f"handle top at y {Y_HORN - W_HANDLE_TOP:.2f}; body top (z 90.03) at y {y_of_body_z(BODY_TOP_Z):.2f}; "
      f"body bottom at y {y_of_body_z(0):.2f}")
print(f"cheek A y {y_a0:.2f}..{y_a1:.2f} (body z {RING_A}), r {body_r(RING_A[0]):.2f}..{body_r(RING_A[1]):.2f}")
print(f"cheek B y {y_b0:.2f}..{y_b1:.2f} (body z {RING_B}), r {body_r(RING_B[0]):.2f}..{body_r(RING_B[1]):.2f}")
cheek_b_z = ((RING_B[0] + RING_B[1]) / 2 - CHEEK_T / 2, (RING_B[0] + RING_B[1]) / 2 + CHEEK_T / 2)
cheek_a_z = ((RING_A[0] + RING_A[1]) / 2 - CHEEK_T / 2, (RING_A[0] + RING_A[1]) / 2 + CHEEK_T / 2)
widest = max(range(0, 91), key=body_r)
print(f"axial hold: widest at body z {widest} (r {body_r(widest):.2f}); cheek B at z {cheek_b_z[0]:.0f}..{cheek_b_z[1]:.0f}, bore r "
      f"<= {body_r(cheek_b_z[1]) + BORE_CLEAR:.2f} (step {body_r(widest) - body_r(cheek_b_z[1]) - BORE_CLEAR:.2f} towards the base); "
      f"cheek A at z {cheek_a_z[0]:.0f}..{cheek_a_z[1]:.0f}, bore r <= {body_r(cheek_a_z[0]) + BORE_CLEAR:.2f} "
      f"(step {body_r(widest) - body_r(cheek_a_z[0]) - BORE_CLEAR:.2f} towards the motor)")

# the stock part below the cut is all still there, and nothing is added inside its box except behind its back face
below = stock & bed_box(-50, 50, -50, 50, -5, FIN_CUT_Z)
# measured by sampling points (winding number on the tessellated solids): a boolean of the frame with the stock it
# contains, faces shared, is unreliable
rng = np.random.default_rng(1)
sb = stock.bounding_box()


def tris(shape, tol=0.05):
    vs, ts = shape.tessellate(tol, 0.2)
    v = np.array([[q.X, q.Y, q.Z] for q in vs])
    return v[np.array(ts)]


def inside(shape_tris, q):
    out = np.zeros(len(q))
    for i in range(0, len(q), 200):
        a = shape_tris[None, :, 0, :] - q[i:i + 200, None, :]
        b = shape_tris[None, :, 1, :] - q[i:i + 200, None, :]
        c = shape_tris[None, :, 2, :] - q[i:i + 200, None, :]
        la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        num = np.einsum("pti,pti->pt", a, np.cross(b, c))
        den = la * lb * lc + np.einsum("pti,pti->pt", a, b) * lc + np.einsum("pti,pti->pt", b, c) * la \
            + np.einsum("pti,pti->pt", c, a) * lb
        out[i:i + 200] = np.arctan2(num, den).sum(1) / (2 * np.pi)
    return np.abs(out) > 0.5


T_stock, T_frame = tris(stock), tris(frame_F)
T_cut, T_lip = tris(clip_cut), tris(clip_lip)
q = rng.uniform((sb.min.X, sb.min.Y, sb.min.Z), (sb.max.X, sb.max.Y, FIN_CUT_Z), (3000, 3))
q = q[inside(T_stock, q)]
lost = q[~inside(T_frame, q)]
lost_other = lost[~inside(T_cut, lost)] if len(lost) else lost
print(f"stock part below z {FIN_CUT_Z}: {below.volume / 1000:.3f} cm3; of {len(q)} sample points inside it, "
      f"{len(lost)} are not in the frame, {len(lost_other)} of them outside the cable clip's +x lip "
      f"(the lip taken off: {(below & clip_cut).volume:.1f} mm3)")
q = rng.uniform((-32.0 + 0.01, sb.min.Y, sb.min.Z), (sb.max.X, sb.max.Y, FIN_CUT_Z), (3000, 3))
q = q[~inside(T_stock, q)]
extra = q[inside(T_frame, q)]
extra_other = extra[~inside(T_lip, extra)] if len(extra) else extra
print(f"inside the stock part's box, more than 3.2 mm in front of its back face: of {len(q)} sample points outside "
      f"the stock part, {len(extra)} are in the frame, {len(extra_other)} of them outside the cable clip's new -x lip "
      f"({(clip_lip - stock).volume:.1f} mm3)")
print(f"triangles: stock {len(T_stock)}, frame {len(T_frame)}")
print(f"cable clip: lip top x {lip_top:.2f} at y {CLIP_LIP_Y[0]}..{CLIP_LIP_Y[1]}, 45 degree ceiling from x {CLIP_CEIL[0]} at y "
      f"{CLIP_CEIL[1]}; mouth {CLIP_MOUTH} square to the ceiling (stock 2.07)")
for y in (24.6, 25.5, 26.3):
    sec = frame_F & Pos(0, y, 9.0) * Box(30, 0.05, 1.0)
    xs = sorted({round(v.X, 2) for f in sec.faces() for v in f.vertices() if -2 < v.X < 14})
    print(f"  channel at y {y}: material edges at x {xs}")
fin_vol = (stock & bed_box(-40, 35, -30, 32, FIN_CUT_Z, 110)).volume
print(f"jaw fin removed: {fin_vol / 1000:.2f} cm3")

motor = import_step(str(HERE / "ref" / "motor6_in_follower.step"))
mclash = frame_F & motor
print(f"frame inside the gripper motor: {mclash.volume if mclash else 0.0:.3f} mm3")
orig_clash = stock & motor
print(f"  (the stock part inside the motor model, for comparison: {orig_clash.volume if orig_clash else 0.0:.3f} mm3)")

# what turns: fork envelope (radius SWEEP_R) and the handle, for every seat depth of the top
y_fork0, y_fork1 = Y_HORN - 21.5, Y_HORN - W_FORK_END
sweep = Pos(AX, (y_fork0 + y_fork1) / 2, AZ) * Rot(90, 0, 0) * Cylinder(SWEEP_R, y_fork0 - y_fork1)
y_top0 = Y_HORN - W_HANDLE_TOP
y_top1 = y_of_body_z(BODY_TOP_Z) - TOP_SEAT_RANGE[1]
hand = Pos(AX, (y_top0 + y_top1) / 2, AZ) * Rot(90, 0, 0) * Cylinder(39.6, y_top0 - y_top1)
for name, env in (("fork sweep", sweep), ("handle sweep", hand)):
    c = frame_F & env
    print(f"frame inside the {name}: {c.volume if c else 0.0:.3f} mm3")
# the drive's hub (r 10.0 for w 0..5.8, in the room the stock jaw's plate uses) and tube (r 18.5 to w 21.5)
hub = (Pos(AX, Y_HORN - 2.9, AZ) * Rot(90, 0, 0) * Cylinder(10.0, 5.8)
       + Pos(AX, Y_HORN - 5.8 - 7.85, AZ) * Rot(90, 0, 0) * Cylinder(18.5, 15.7))
c = frame_F & hub
print(f"frame inside the drive hub/tube sweep: {c.volume if c else 0.0:.3f} mm3")
c = stock & hub
print(f"  (stock part inside it: {c.volume if c else 0.0:.3f} mm3)")
body = body_solid()
c = frame_F & body
print(f"frame inside the grinder body: {c.volume if c else 0.0:.3f} mm3")
# roll-motor keep-out: added material only
keep = Pos(0, 0, (ROLL_KEEP_Z - 120) / 2) * Cylinder(ROLL_KEEP_R, ROLL_KEEP_Z + 120)
added = frame_F - stock
c = added & keep
print(f"added material inside the roll motor's sweep (r {ROLL_KEEP_R}, z < {ROLL_KEEP_Z}): {c.volume if c else 0.0:.3f} mm3")
# the grinder leaves along +x once the cap is off: nothing of the frame in its way
exit_path = bed_box(split_x + 0.01, 250, -260, Y_HORN - 22, AZ - SWEEP_R, AZ + SWEEP_R)
c = frame_F & exit_path
print(f"frame in the grinder's way out along +x: {c.volume if c else 0.0:.3f} mm3")

for name, zc in (("upper", AZ + EAR_DZ), ("lower", AZ - EAR_DZ)):
    faces = [f for f in frame_F.faces() if f.geom_type == GeomType.CYLINDER
             and abs(f.center().Z - zc) < 3.5 and abs(f.center().Y - SAD_YC) < 3.5 and (f.radius or 9) < 3.5]
    xs = sorted({(round(f.bounding_box().min.X, 2), round(f.bounding_box().max.X, 2), round(2 * f.radius, 2)) for f in faces})
    print(f"{name} bolt hole pieces (x from..to, d): {xs}")
    flats = [f for f in frame_F.faces() if f.geom_type == GeomType.PLANE and abs(abs(f.normal_at().Y) - 1) < 1e-6
             and abs(f.center().Z - zc) < 9 and abs(f.center().Y - SAD_YC) < 4.5]
    ys = sorted({round(f.center().Y - SAD_YC, 3) for f in flats})
    print(f"{name} nut slot: flats at y {ys} from the bolt axis (width {max(ys) - min(ys):.2f}), x {nut_x[0]:.2f}..{nut_x[1]:.2f}")
print(f"M4x{BOLT_L:.0f}: tip at {BOLT_L - 10.0 - SPLIT_GAP:.1f} mm below the split face, nut {NUT_DEPTH}..{NUT_DEPTH + NUT_T}, "
      f"hole {BOLT_HOLE_DEPTH} deep; wall above the nut {NUT_DEPTH} mm; ear {EAR_HALF * 2:.0f} wide, "
      f"{EAR_HALF - NUT_AF / math.sqrt(3):.2f} mm beside the nut's corners towards the grinder")

fb = frame_F.bounding_box()
print(f"frame F bbox x {fb.min.X:.1f}..{fb.max.X:.1f}, y {fb.min.Y:.1f}..{fb.max.Y:.1f}, z {fb.min.Z:.1f}..{fb.max.Z:.1f}; "
      f"volume {frame_F.volume / 1000:.1f} cm3 (stock {stock.volume / 1000:.1f})")
# roll horn screws and motor screw holes kept: compare holes with the original's
def holes(s, dmax=3.4):
    out = []
    for f in s.faces():
        if f.geom_type == GeomType.CYLINDER and f.radius * 2 <= dmax:
            c = f.center()
            out.append((round(2 * f.radius, 2), round(c.X, 1), round(c.Y, 1), round(c.Z, 1)))
    return sorted(set(out))
ho, hf = holes(stock), holes(frame_F)
lost = [h for h in ho if h not in hf and h[3] < FIN_CUT_Z]
print(f"small holes of the stock part below the cut: {len([h for h in ho if h[3] < FIN_CUT_Z])}, missing now: {lost}")
for x, z in CAMTIP_BOLTS:
    hole = [f for f in frame_F.faces() if f.geom_type == GeomType.CYLINDER and abs((f.radius or 0) - CAMTIP_HOLE_D / 2) < 0.01
            and abs(f.axis_of_rotation.position.X - x) < 0.01 and abs(f.axis_of_rotation.position.Z - z) < 0.01]
    ys = sorted((round(f.bounding_box().min.Y, 2), round(f.bounding_box().max.Y, 2)) for f in hole)
    fl = sorted({round(f.center().Z - z, 3) for f in frame_F.faces() if f.geom_type == GeomType.PLANE
                 and abs(abs(f.normal_at().Z) - 1) < 1e-6 and abs(f.center().Z - z) < 4 and camtip_ny[0] - 0.01 < f.center().Y < camtip_ny[1] + 0.01
                 and f.center().X < x + 4})
    print(f"camera-tip mount bolt at x {x}, z {z}: hole d {CAMTIP_HOLE_D} y pieces {ys}; nut slot flats at z {fl}, "
          f"y {camtip_ny[0]:.2f}..{camtip_ny[1]:.2f}, open at x {BED_X}")
print(f"camera-tip block x {bx0}..{bx1}, y {by1}..{by0}, z {bz0}..{bz1}; nearest the motor axis "
      f"{min(math.hypot(xx - AX, zz - AZ) for xx in (bx0, bx1) for zz in (bz0, bz1, AZ) if bz0 <= zz <= bz1):.1f} mm (body r <= 34.04); "
      f"wall around the nuts: {min(bz1 - 58 - CAMTIP_NUT_AF / math.sqrt(3), 32 - CAMTIP_NUT_AF / math.sqrt(3) - bz0):.2f} in z, "
      f"{bx1 - (-27 + CAMTIP_NUT_AF / math.sqrt(3)):.2f} in x")


def pp(x, y, z):
    return tuple((P * Pos(x, y, z)).position)


intent = {
    "material_at": {
        "roll horn hub": pp(-6.5, -2, 3),
        "motor pocket back wall": pp(-33.5, 0, 40),
        "flange root": pp(BED_X + 3, -30, 40),
        "top rib": pp(-30, -100, (TOP_RIB[0] + TOP_RIB[1]) / 2),
        "bottom rib": pp(-30, -100, (BOT_RIB[0] + BOT_RIB[1]) / 2),
        "cheek A": pp(-20, (y_a0 + y_a1) / 2, AZ),
        "cheek B": pp(-20, (y_b0 + y_b1) / 2, AZ),
        "upper ear": pp(15, SAD_YC, AZ + EAR_DZ + 4),
        "lower ear": pp(15, SAD_YC, AZ - EAR_DZ - 4),
        "camera-tip block": pp(-20, Y_TIP + 10, 45),
    },
    "empty_at": {
        "jaw fin gone": pp(-20, 0, 80),
        "bore at cheek A": pp(AX - 10, (y_a0 + y_a1) / 2, AZ),
        "bore at cheek B": pp(AX - 10, (y_b0 + y_b1) / 2, AZ),
        "upper bolt hole": pp(split_x - 2, SAD_YC, AZ + EAR_DZ),
        "lower bolt hole": pp(split_x - 2, SAD_YC, AZ - EAR_DZ),
        "upper nut slot": pp(nut_x[1] - 1.2, SAD_YC, AZ + EAR_DZ + 4),
        "lower nut slot": pp(nut_x[1] - 1.2, SAD_YC, AZ - EAR_DZ - 4),
        "bolt hole past the nut": pp(split_x - 11, SAD_YC, AZ + EAR_DZ),
        "fork sweep": pp(AX - 30, -60, AZ),
        **{f"camera-tip bolt hole {i + 1}": pp(x, Y_TIP + 2, z) for i, (x, z) in enumerate(CAMTIP_BOLTS)},
        **{f"camera-tip nut slot {i + 1}": pp(x - 6, (camtip_ny[0] + camtip_ny[1]) / 2, z) for i, (x, z) in enumerate(CAMTIP_BOLTS)},
    },
    "tool_access": {
        **{f"{n} bolt head": {"from": pp(split_x + SPLIT_GAP + 10, SAD_YC, z),
                              "to": pp(split_x + 80, SAD_YC, z), "d": BOLT_HEAD_D + 1}
           for n, z in (("upper", AZ + EAR_DZ), ("lower", AZ - EAR_DZ))},
        **{f"{n} nut, into its slot": {"from": pp((nut_x[0] + nut_x[1]) / 2, SAD_YC, z),
                                       "to": pp((nut_x[0] + nut_x[1]) / 2, SAD_YC, z + math.copysign(70, z - AZ)),
                                       "d": NUT_AF - 0.1}
           for n, z in (("upper", AZ + EAR_DZ), ("lower", AZ - EAR_DZ))},
        **{f"camera-tip nut {i + 1}, into its slot": {"from": pp(x, (camtip_ny[0] + camtip_ny[1]) / 2, z),
                                                     "to": pp(x - 70, (camtip_ny[0] + camtip_ny[1]) / 2, z), "d": CAMTIP_NUT_AF - 0.1}
           for i, (x, z) in enumerate(CAMTIP_BOLTS)},
    },
}
