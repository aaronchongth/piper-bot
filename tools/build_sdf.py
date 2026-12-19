"""Write models/piper_arm and models/piper_grinder (SDF, meshes, limits, poses) from assets/piper_bot.xml, for
Intrinsic Core. Also the meshes of models/table, models/post and models/pillar, and
from assets/piper_bot_d435.xml the arm with a RealSense D435 overhead and its scene, configs/d435.updates.pbtxt.

    uv run python tools/build_sdf.py

The grinder's drive is an object of its own, so that ICON has a five-joint arm, which can be planned for without
turning the grinder. configs/scene.updates.pbtxt puts it on the arm's frame `grinder_mount`.

The MuJoCo model stays the source: run tools/build_assembly.py first if a part or a pose changed.
Each link gets one GLB (RViz draws mesh visuals only) and box collisions fitted to its parts. Links are
named after their body plus _link, because in SDF a link and a joint cannot share a name.
"""
import json
import math
import pathlib
import struct

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
MODELS = ROOT / "models"
ARM, GRINDER = "piper_arm", "piper_grinder"
DRIVE = "grinder_drive"              # the body that is the grinder object
TABLE = (1.2, 1.2, 0.02)             # m, as in models/table/table.sdf
TABLE_COLOUR = (.10, .30, .55, 1)    # one plain colour, so that whatever lies on it stands out
VISUAL, COVER = 2, 3                 # geom groups in piper_bot.xml
CELL = 0.0008                        # visual meshes are merged on this grid, m
EFFORT = 2.94                        # STS3215 12 V stall torque, N m
MARGIN = math.radians(1)             # application limits stay this far inside the joint's range
POST = (0.04, 0.04, 0.16)            # m, as in models/post/post.sdf
POST_COLOUR = (.85, .20, .10, 1)
PILLAR = (0.05, 0.05, 0.40)          # m, as in models/pillar/pillar.sdf and tools/move/obstacles.py
PILLAR_COLOUR = (.95, .65, .10, 1)
PILLARS = 40                         # as in BUILD and tools/move/obstacles.py
START = "staging"                    # where the simulated arm starts: clear of the table
G = mujoco.mjtGeom
BOX_FACES = np.array([(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
                      (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)])


def simplify(v, f):
    """Merge the vertices in each grid cell; drop the faces that collapse."""
    _, to, n = np.unique(np.floor(v / CELL).astype(np.int64), axis=0, return_inverse=True, return_counts=True)
    to = to.reshape(-1)
    merged = np.zeros((len(n), 3))
    np.add.at(merged, to, v)
    f = to[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    return merged / n[:, None], f


def lathe(profile, k=32):
    """Triangles of a surface of revolution about z; profile is [(radius, z), ...] from bottom to top."""
    a = np.linspace(0, 2 * math.pi, k, endpoint=False)
    v = np.array([(r * math.cos(t), r * math.sin(t), z) for r, z in profile for t in a])
    f = []
    for i in range(len(profile) - 1):
        for j in range(k):
            p, q = i * k + j, i * k + (j + 1) % k
            f += [(p, q, q + k), (p, q + k, p + k)]
    return v, np.array(f)


def triangles(m, g):
    """A geom's surface in its own frame."""
    kind, s = m.geom_type[g], m.geom_size[g]
    if kind == G.mjGEOM_MESH:
        i = m.geom_dataid[g]
        a, n = m.mesh_vertadr[i], m.mesh_vertnum[i]
        b, k = m.mesh_faceadr[i], m.mesh_facenum[i]
        return simplify(m.mesh_vert[a:a + n].astype(float), m.mesh_face[b:b + k])
    if kind == G.mjGEOM_BOX:
        v = np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s
        return v, BOX_FACES
    if kind == G.mjGEOM_CYLINDER:
        return lathe([(0, -s[1]), (s[0], -s[1]), (s[0], s[1]), (0, s[1])])
    arc = np.linspace(-math.pi / 2, math.pi / 2, 17)
    if kind == G.mjGEOM_CAPSULE:
        return lathe([(s[0] * math.cos(t), s[0] * math.sin(t) + math.copysign(s[1], t)) for t in arc])
    if kind == G.mjGEOM_ELLIPSOID:
        v, f = lathe([(math.cos(t), math.sin(t)) for t in arc])
        return v * s, f
    raise ValueError(f"geom type {kind}")


def write_glb(path, parts):
    """parts: [(vertices, faces, rgba)]. Flat shaded."""
    blob, views, acc, prims, mats = bytearray(), [], [], [], []

    def add(a, kind, **extra):
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": a.nbytes, "target": 34962})
        blob.extend(a.tobytes())
        acc.append({"bufferView": len(views) - 1, "componentType": 5126, "count": len(a), "type": kind, **extra})
        return len(acc) - 1
    for v, f, rgba in parts:
        c = v[f]
        n = np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0])
        size = np.linalg.norm(n, axis=1)
        c, n = c[size > 0], n[size > 0] / size[size > 0][:, None]
        p = c.reshape(-1, 3).astype("<f4")
        pos = add(p, "VEC3", min=p.min(0).tolist(), max=p.max(0).tolist())
        nor = add(np.repeat(n, 3, 0).astype("<f4"), "VEC3")
        mats.append({"pbrMetallicRoughness": {"baseColorFactor": [round(float(x), 3) for x in rgba],
                                              "metallicFactor": 0, "roughnessFactor": 0.6}})
        prims.append({"attributes": {"POSITION": pos, "NORMAL": nor}, "material": len(mats) - 1})
    head = json.dumps({"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
                       "meshes": [{"primitives": prims}], "materials": mats, "accessors": acc, "bufferViews": views,
                       "buffers": [{"byteLength": len(blob)}]}, separators=(",", ":")).encode()
    head += b" " * (-len(head) % 4)
    path.write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(head) + len(blob))
                     + struct.pack("<I4s", len(head), b"JSON") + head + struct.pack("<I4s", len(blob), b"BIN\0") + blob)


def rotation(q):
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, q)
    return r.reshape(3, 3)


def pose(p, r):
    """SDF pose text: x y z roll pitch yaw."""
    pitch = math.asin(max(-1, min(1, -r[2, 0])))
    if abs(r[2, 0]) < 1 - 1e-9:
        roll, yaw = math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0])
    else:
        roll, yaw = math.atan2(-r[1, 2], r[1, 1]), 0.0
    return " ".join(f"{x:.9g}" for x in (*p, roll, pitch, yaw))


def surface(v, f, step=0.002):
    """Points all over the faces, not only at their corners: a big flat face can leave the boxes between its corners."""
    out = [v]
    for a, b, c in v[f]:
        n = math.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / step)
        if n > 1:
            i, j = np.divmod(np.arange((n + 1) ** 2), n + 1)
            i, j = i[i + j <= n, None] / n, j[i + j <= n, None] / n
            out.append(a + i * (b - a) + j * (c - a))
    return np.concatenate(out)


def collision_boxes(m, b):
    """(centre, rotation, size) of boxes that cover body b: the model's own covers, then whatever sticks out of them."""
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
    covers = [g for g in geoms if m.geom(g).name.startswith("cover_")]
    drawn = [g for g in geoms if m.geom_group[g] == VISUAL]
    boxes = []
    for g in covers or drawn:
        v, _ = triangles(m, g)
        lo, hi = v.min(0), v.max(0)
        r = rotation(m.geom_quat[g])
        boxes.append((m.geom_pos[g] + r @ ((lo + hi) / 2), r, hi - lo))
    for g in drawn if covers else []:
        v = surface(*triangles(m, g)) @ rotation(m.geom_quat[g]).T + m.geom_pos[g]
        out = v[np.all([(abs((v - c) @ r) > s / 2 + 0.002).any(1) for c, r, s in boxes], 0)]
        if len(out):
            lo, hi = out.min(0), out.max(0)
            boxes.append(((lo + hi) / 2, np.eye(3), hi - lo))
    return boxes


def merged_inertia(m, bodies):
    """Mass, centre and inertia (about the centre) of bodies[0] plus bodies fixed to it."""
    root, parts = bodies[0], []
    p, r = np.zeros(3), np.eye(3)
    for b in bodies:
        if b != root:
            p, r = p + r @ m.body_pos[b], r @ rotation(m.body_quat[b])
        q = r @ rotation(m.body_iquat[b])
        parts.append((m.body_mass[b], p + r @ m.body_ipos[b], q @ np.diag(m.body_inertia[b]) @ q.T))
    mass = sum(x[0] for x in parts)
    com = sum(x[0] * x[1] for x in parts) / mass
    inertia = sum(i + k * ((c - com) @ (c - com) * np.eye(3) - np.outer(c - com, c - com)) for k, c, i in parts)
    return mass, com, inertia


def joint_block(name, joints, value):
    return "".join(f'    {name} {{\n      key: "{j}"\n      value{value(j)}\n    }}\n' for j in joints)


def link_text(name, where, mass, com, i, visual, boxes):
    return (f"""    <link name="{name}_link">{where}
      <inertial>
        <pose>{pose(com, np.eye(3))}</pose>
        <mass>{mass:.6g}</mass>
        <inertia><ixx>{i[0, 0]:.6g}</ixx><ixy>{i[0, 1]:.6g}</ixy><ixz>{i[0, 2]:.6g}</ixz><iyy>{i[1, 1]:.6g}</iyy><iyz>{i[1, 2]:.6g}</iyz><izz>{i[2, 2]:.6g}</izz></inertia>
      </inertial>
{visual}""" + "".join(f"""      <collision name="{name}_{k}">
        <pose>{pose(p, r)}</pose>
        <geometry><box><size>{s[0]:.5g} {s[1]:.5g} {s[2]:.5g}</size></box></geometry>
      </collision>
""" for k, (p, r, s) in enumerate(boxes)) + "    </link>\n")


def joint_text(m, j, parent, child, where):
    lo, hi = m.jnt_range[j]
    return f"""    <joint name="{m.joint(j).name}" type="revolute">
      <pose relative_to="{parent}_link">{where}</pose>
      <parent>{parent}_link</parent>
      <child>{child}_link</child>
      <axis>
        <xyz>{" ".join(f"{x:g}" for x in m.jnt_axis[j])}</xyz>
        <limit><lower>{lo:.6g}</lower><upper>{hi:.6g}</upper><effort>{EFFORT}</effort><velocity>4.7</velocity></limit>
      </axis>
    </joint>
"""


def frame_text(name, link, where):
    return f"""    <frame name="{name}" attached_to="{link}_link" intrinsic:create_attachment_entity="true">
      <pose>{where}</pose>
    </frame>
"""


def write_sdf(name, content, variant=""):
    (MODELS / name / f"{name}{variant}.sdf").write_text(f"""<?xml version="1.0"?>
<!-- Written by tools/build_sdf.py from assets/piper_bot{variant}.xml; do not edit. Arm from TheRobotStudio/SO-ARM100, Apache-2.0. -->
<sdf xmlns:intrinsic="https://intrinsic.ai/" version="1.9">
  <model name="{name}">
    <intrinsic:ik_solver>kinematic_chain</intrinsic:ik_solver>
    <intrinsic:cartesian_limits>
      <intrinsic:min_translational_position>-2 -2 -2</intrinsic:min_translational_position>
      <intrinsic:max_translational_position>2 2 2</intrinsic:max_translational_position>
    </intrinsic:cartesian_limits>
{content}  </model>
</sdf>
""")


def write_updates(m, name, joints):
    """Limits and named poses of one object's joints."""
    span = {n: m.joint(n).range for n in joints}
    keys = {m.key(k).name: {n: float(np.clip(m.key_qpos[k][m.joint(n).qposadr[0]], span[n][0] + 2 * MARGIN, span[n][1] - 2 * MARGIN))
                            for n in joints} for k in range(m.nkey)}

    def limit(margin, vel, acc, jerk):
        return lambda n: (f" {{\n        min_position: {span[n][0] + margin:.5f}\n        max_position: {span[n][1] - margin:.5f}\n"
                          f"        max_velocity: {vel}\n        max_acceleration: {acc}\n        max_jerk: {jerk}\n"
                          f"        max_effort: {EFFORT}\n      }}")
    header = ("# proto-file: intrinsic/scene/proto/v1/scene_object_updates.proto\n"
              "# proto-message: intrinsic_proto.scene_object.v1.SceneObjectUpdates\n"
              "# Written by tools/build_sdf.py; do not edit.\n")
    (MODELS / name / "limits.updates.pbtxt").write_text(
        header + "# Positions are the SO-101's. System velocity, acceleration and jerk are for simulation, not measured.\n"
        "updates {\n  update_joints {\n"
        + joint_block("joint_positions", joints, lambda n: f": {keys[START][n]:.5f}")
        + joint_block("joint_system_limits", joints, limit(0, 4, 20, 5000))
        + joint_block("joint_application_limits", joints, limit(MARGIN, 1, 5, 2000)) + "  }\n}\n")
    (MODELS / name / "poses.updates.pbtxt").write_text(
        header + "# The poses of assets/poses.json, moved inside the joint limits where needed.\n"
        "updates {\n  set_named_configurations {\n"
        + "".join(f'    named_configurations_to_set {{\n      name: "{k}"\n'
                  + "".join(f'      joint_positions {{ key: "{n}" value: {v:.5f} }}\n' for n, v in q.items()) + "    }\n"
                  for k, q in keys.items()) + "  }\n}\n")


def write_arm(variant=""):
    """The arm and the grinder. A variant differs in what is fixed to the base, so only that is written."""
    m = mujoco.MjModel.from_xml_path(str(ROOT / f"assets/piper_bot{variant}.xml"))
    body = {m.body(b).name: b for b in range(1, m.nbody)}
    # grinder_wrist and overhead_mount: bodies without a joint
    fixed_to = {n: m.body(m.body_parentid[b]).name for n, b in body.items() if n != "base" and not m.body_jntnum[b]}
    links, joints, frames, names = [], [], [], []
    for name, b in body.items():
        if name in fixed_to:             # drawn and weighed as part of the body it is screwed to
            continue
        fixed = [b] + [body[c] for c, p in fixed_to.items() if p == name]
        visuals, boxes = [], []
        for c in fixed:
            p, r = (np.zeros(3), np.eye(3)) if c == b else (m.body_pos[c], rotation(m.body_quat[c]))
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == c and m.geom_group[g] == VISUAL:
                    v, f = triangles(m, g)
                    mat = m.geom_matid[g]
                    rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
                    visuals.append(((v @ rotation(m.geom_quat[g]).T + m.geom_pos[g]) @ r.T + p, f, rgba))
            boxes += [(p + r @ q, r @ s, size) for q, s, size in collision_boxes(m, c)]
        model = GRINDER if name == DRIVE else ARM
        mesh = name + (variant if name == "base" else "")
        if mesh != name or not variant:
            write_glb(MODELS / model / f"{mesh}.glb", visuals)
        mass, com, i = merged_inertia(m, fixed)
        where = "" if name == "base" else f'\n      <pose relative_to="{m.joint(m.body_jntadr[b]).name}"/>'
        visual = f'      <visual name="{name}_visual"><geometry><mesh><uri>{mesh}.glb</uri></mesh></geometry></visual>\n'
        link = link_text(name, where, mass, com, i, visual, boxes)
        if name != DRIVE:
            links.append(link)
        if name == "base":
            continue
        j = m.body_jntadr[b]
        parent = m.body(m.body_parentid[b]).name
        p, r = m.body_pos[b], rotation(m.body_quat[b])
        if parent in fixed_to:           # its frame is gone from the SDF: go through it
            w = body[parent]
            p, r = m.body_pos[w] + rotation(m.body_quat[w]) @ p, rotation(m.body_quat[w]) @ r
            parent = fixed_to[parent]
        if name == DRIVE:                # its own object: a bare link where it is mounted, and the drive
            frames.append(frame_text("grinder_mount", parent, pose(p, r)))
            if variant:
                continue
            mount = link_text("mount", "", 1e-3, np.zeros(3), 1e-8 * np.eye(3), "", [])
            write_sdf(GRINDER, mount + link + joint_text(m, j, "mount", name, pose(np.zeros(3), np.eye(3))))
            write_updates(m, GRINDER, [m.joint(j).name])
            continue
        joints.append(joint_text(m, j, parent, name, pose(p, r)))
        names.append(m.joint(j).name)
    # z points out of the grinder and out of the cameras; a camera's x is right and y down in its picture
    flip = np.diag([1, -1, -1])
    for name, b, p, r in [("outlet", m.site("outlet").bodyid[0], m.site("outlet").pos, rotation(m.site("outlet").quat))] + [
            (m.camera(c).name, m.cam_bodyid[c], m.cam_pos[c], rotation(m.cam_quat[c]) @ flip) for c in range(m.ncam)]:
        on = fixed_to[m.body(b).name]
        rb = rotation(m.body_quat[b])
        frames.append(frame_text(name, on, pose(m.body_pos[b] + rb @ p, rb @ r)))
    # the planner wants exactly one frame of this name, on the last link
    frames.append(frame_text("flange", "gripper", pose(np.zeros(3), np.eye(3))))
    write_sdf(ARM, "".join(links + joints + frames), variant)
    if not variant:
        write_updates(m, ARM, names)
    print(ARM + variant, names)


def placed(name, at, frame=None):
    """An object's pose, as text for an ObjectWorldUpdates file."""
    a = f'frame {{ object_name: "{frame[0]}" frame_name: "{frame[1]}" }}' if frame else 'object { object_name: "root" }'
    return f"""updates {{
  update_transform {{
    node_a {{ by_name {{ {a} }} }}
    node_b {{ by_name {{ object {{ object_name: "{name}" }} }} }}
    node_to_update {{ by_name {{ object {{ object_name: "{name}" }} }} }}
    a_t_b {{
      position {{ x: {at[0]:g} y: {at[1]:g} z: {at[2]:g} }}
      orientation {{ x: 0 y: 0 z: 0 w: 1 }}
    }}
  }}
}}
"""


def main():
    write_arm()
    write_arm("_d435")
    cube = np.array([(x, y, z) for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
    for name, size, colour in ("table", TABLE, TABLE_COLOUR), ("post", POST, POST_COLOUR), ("pillar", PILLAR, PILLAR_COLOUR):
        write_glb(MODELS / f"{name}/{name}.glb", [(cube * size, BOX_FACES, colour)])
    (ROOT / "configs/d435.updates.pbtxt").write_text(
        "# proto-file: intrinsic/world/public/proto/object_world_updates.proto\n"
        "# proto-message: intrinsic_proto.world.ObjectWorldUpdates\n"
        "# Written by tools/build_sdf.py; do not edit.\n"
        "# On top of scene.updates.pbtxt: the D435's sensors at the arm's frame overhead_cam, and the pillars that\n"
        "# tools/move/obstacles.py raises where it sees something, waiting under the table.\n"
        + placed("overhead_d435", (0, 0, 0), (ARM, "overhead_cam"))
        + "".join(placed(f"pillar_{k}", (0.1 + 0.06 * (k % 8), -0.12 + 0.06 * (k // 8), -0.35)) for k in range(PILLARS)))


if __name__ == "__main__":
    main()
