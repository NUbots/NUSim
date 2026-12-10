#!/usr/bin/env python3
"""Split the K1's visual meshes into paint regions, so the robot can be coloured like the real one.

The vendored STLs carry no colour, one mesh per link. This cuts each link mesh into one mesh per paint
(white chest plate, charcoal shell, dark mechanics, orange joint rings, ...) and writes them to meshes/livery/,
plus the <asset> and per-link <geom> lines that K1_22dof.xml uses. Run it again after changing the rules.

    python3 models/k1/generate_livery.py > /tmp/livery.xml   (needs numpy and trimesh)

A paint region is either whole connected pieces (shells) of the mesh, picked by size rank, or the faces in a
ring around a joint axis. Rules apply in order, later ones win; faces no rule picks get the link's default.
"""

import json
import os
import sys
from dataclasses import dataclass

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MESHES = os.path.join(HERE, "meshes")
OUT = os.path.join(MESHES, "livery")

# Paints, as MuJoCo materials named k1_<paint>. "jersey" is what the viewers recolour in the team's colour.
PAINTS = {
    "jersey": 'texture="k1_jersey" specular="0.4" shininess="0.6"',
    "shell": 'rgba="0.20 0.21 0.24 1" specular="0.3" shininess="0.5"',
    "joint": 'rgba="0.07 0.07 0.08 1" specular="0.2" shininess="0.3"',
    "accent": 'rgba="0.95 0.42 0.08 1" specular="0.3" shininess="0.5"',
    "logo": 'rgba="0.15 0.16 0.18 1" specular="0.2" shininess="0.4"',
}

# Shells with fewer faces than this share of the link's biggest are screws, bearings and linkages: its "small" paint
SMALL_SHELL = 0.15


@dataclass
class Shells:
    """Whole connected pieces of the mesh, by rank (0 = most faces)."""

    ranks: list
    paint: str


@dataclass
class Ring:
    """Faces whose centre lies within [r_min, r_max] of the axis through `centre`, and within [a_min, a_max]
    along it; with `facing`, only faces whose normal is within that cosine of the axis; with `clip` (n, d), only
    where p . n >= d. Coordinates are the link's
    mesh frame (its body frame)."""

    centre: tuple
    axis: tuple
    r_min: float
    r_max: float
    a_min: float
    a_max: float
    paint: str
    facing: float = -1.0
    clip: tuple = None


@dataclass
class Link:
    default: str = "shell"
    small: str = "joint"
    rules: tuple = ()


def mirrored(rules):
    """The right side's rules: the left side's, mirrored in y."""
    flip = lambda v: (v[0], -v[1], v[2])
    return tuple(
        (
            Ring(
                flip(r.centre),
                flip(r.axis),
                r.r_min,
                r.r_max,
                r.a_min,
                r.a_max,
                r.paint,
                r.facing,
                r.clip and (flip(r.clip[0]), r.clip[1]),
            )
            if isinstance(r, Ring)
            else r
        )
        for r in rules
    )


LEFT = {
    # Shoulder roll motor face: dark cap in a thin orange ring (a thick one reads as a ball to NUbots' Yolo)
    "Arm_2": Link(rules=(Ring((0.03, 0, 0), (1, 0, 0), 0.0215, 0.025, -0.01, 0.01, "accent"),)),
    # Hip roll motor, facing forward at the top of the thigh
    "Hip_Roll": Link(
        rules=(Ring((0, 0, 0), (1, 0, 0), 0.026, 0.036, 0.03, 0.06, "accent", facing=0.6, clip=((0, 0, 1), -0.004)),)
    ),
    # Knee, on both sides of the leg: the thigh's end of it and the shank's
    "Hip_Yaw": Link(
        rules=(
            Ring((-0.014, 0, -0.117), (0, 1, 0), 0.036, 0.047, -0.05, -0.028, "accent"),
            Ring((-0.014, 0, -0.117), (0, 1, 0), 0.036, 0.047, 0.028, 0.05, "accent"),
        )
    ),
    "Shank": Link(
        rules=(
            Ring((0, 0, 0), (0, 1, 0), 0.036, 0.047, -0.05, -0.028, "accent"),
            Ring((0, 0, 0), (0, 1, 0), 0.036, 0.047, 0.028, 0.05, "accent"),
        )
    ),
    # Ankle cross: orange like the real robot's ankle parts
    "Ankle_Cross": Link(default="accent", small="accent"),
    # Sole
    "Foot": Link(rules=(Shells([1], "joint"),)),
}

LINKS = {
    "Trunk": Link(rules=(Shells([0], "jersey"),)),
    "K1logo": Link(default="logo", small="logo"),
    "Head_1": Link(),
    "Head_2": Link(),
}
for side in ("Left", "Right"):
    for part in (
        "Arm_1",
        "Arm_2",
        "Arm_3",
        "Arm_4",
        "Hip_Pitch",
        "Hip_Roll",
        "Hip_Yaw",
        "Shank",
        "Ankle_Cross",
        "Foot",
    ):
        link = LEFT.get(part, Link())
        LINKS[f"{side}_{part}"] = link if side == "Left" else Link(link.default, link.small, mirrored(link.rules))


def shells_by_rank(mesh):
    """Face index arrays of the mesh's connected pieces, most faces first (ties by centroid, so it is stable)."""
    groups = trimesh.graph.connected_components(mesh.face_adjacency, nodes=np.arange(len(mesh.faces)), min_len=1)
    centres = mesh.triangles_center
    return sorted(groups, key=lambda g: (-len(g), *np.round(centres[g].mean(axis=0), 4)))


def ring_inside(rule, points):
    """Whether each point lies in the ring's region."""
    axis = np.asarray(rule.axis, float) / np.linalg.norm(rule.axis)
    rel = points - np.asarray(rule.centre)
    along = rel @ axis
    radial = np.linalg.norm(rel - np.outer(along, axis), axis=1)
    inside = (radial >= rule.r_min) & (radial <= rule.r_max) & (along >= rule.a_min) & (along <= rule.a_max)
    if rule.clip is not None:
        inside &= points @ np.asarray(rule.clip[0], float) >= rule.clip[1]
    return inside


def bisect(vertices, faces, labels, index):
    """Split the indexed faces in two across their longest edge (midpoints shared between split neighbours);
    both halves keep their parent's label."""
    vertices, midpoints, new_faces, new_labels = list(vertices), {}, [], []

    def midpoint(a, b):
        key = (min(a, b), max(a, b))
        if key not in midpoints:
            midpoints[key] = len(vertices)
            vertices.append((vertices[a] + vertices[b]) / 2)
        return midpoints[key]

    split = np.zeros(len(faces), bool)
    split[index] = True
    for face, label, cut in zip(faces, labels, split):
        if not cut:
            new_faces.append(face)
            new_labels.append(label)
            continue
        # rotate so that a-b is the longest edge, keeping the winding
        lengths = [np.linalg.norm(vertices[face[k]] - vertices[face[(k + 1) % 3]]) for k in range(3)]
        k = int(np.argmax(lengths))
        a, b, c = face[k], face[(k + 1) % 3], face[(k + 2) % 3]
        m = midpoint(a, b)
        new_faces += [(a, m, c), (m, b, c)]
        new_labels += [label] * 2
    return np.array(vertices), np.array(new_faces), np.array(new_labels, dtype=object)


# Faces across a ring's edge are split until their edges are this short (m), so the edge is not jagged
RING_EDGE = 0.002


def paint_faces(name, link):
    mesh = trimesh.load(os.path.join(MESHES, f"{name}.STL"), force="mesh")
    shells = shells_by_rank(mesh)
    paint = np.empty(len(mesh.faces), dtype=object)
    for shell in shells:
        paint[shell] = link.default if len(shell) >= SMALL_SHELL * len(shells[0]) else link.small
    for rule in link.rules:
        if isinstance(rule, Shells):
            for rank in rule.ranks:
                paint[shells[rank]] = rule.paint

    vertices, faces = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    for rule in link.rules:
        if not isinstance(rule, Ring):
            continue
        while True:
            tri = vertices[faces]
            inside = np.column_stack([ring_inside(rule, vertices)[faces], ring_inside(rule, tri.mean(axis=1))])
            longest = np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(axis=1)
            across = inside.any(axis=1) & ~inside.all(axis=1) & (longest > RING_EDGE)
            if not across.any():
                break
            vertices, faces, paint = bisect(vertices, faces, paint, np.flatnonzero(across))
        hit = ring_inside(rule, vertices[faces].mean(axis=1))
        if rule.facing > -1:
            tri = vertices[faces]
            normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
            hit &= normals @ (np.asarray(rule.axis, float) / np.linalg.norm(rule.axis)) >= rule.facing
        paint[hit] = rule.paint
    return trimesh.Trimesh(vertices, faces, process=False), paint


# The jersey texture (pixels): the chest's four sides side by side at one scale, so the simulator can paint numbers
# and logos on them undistorted; its top and bottom squeezed into a strip below. Pixels between the cells.
JERSEY_TEXTURE = (1024, 512)
JERSEY_GAP = 8
# The Booster logo sits on the chest front between these heights (m, trunk frame); paint below it
BOOSTER_LOGO_BOTTOM = 0.166


def export_jersey(mesh, stem):
    """Write the chest as an OBJ with box-projected texture coordinates, and the texture layout as <stem>.json:
    each side's rectangle [x, y, w, h] in the texture's pixels (row 0 at the top, image up = world up, image
    right = the right of someone facing that side)."""
    lo, hi = mesh.bounds
    w, h, gap = *JERSEY_TEXTURE, JERSEY_GAP
    scale = (w - 5 * gap) / (2 * (hi[1] - lo[1]) + 2 * (hi[0] - lo[0]))  # pixels per metre
    row = (hi[2] - lo[2]) * scale
    cells, x = {}, gap
    for side, width in (
        ("front", hi[1] - lo[1]),
        ("back", hi[1] - lo[1]),
        ("left", hi[0] - lo[0]),
        ("right", hi[0] - lo[0]),
    ):
        cells[side] = [x, gap, width * scale, row]
        x += width * scale + gap
    strip = [gap, 2 * gap + row, (w - 3 * gap) / 2, h - 3 * gap - row]
    cells["top"] = strip
    cells["bottom"] = [strip[0] + strip[2] + gap, *strip[1:]]

    def pixel(side, p):
        """Where world point p lands in the texture, on the given side."""
        cx, cy, cw, ch = cells[side]
        if side in ("top", "bottom"):  # solid colour: just fit the box into the cell
            return cx + (p[1] - lo[1]) / (hi[1] - lo[1]) * cw, cy + (hi[0] - p[0]) / (hi[0] - lo[0]) * ch
        across = {"front": p[1] - lo[1], "back": hi[1] - p[1], "left": hi[0] - p[0], "right": p[0] - lo[0]}[side]
        return cx + across * scale, cy + (hi[2] - p[2]) * scale

    normals = mesh.face_normals
    dominant = np.argmax(np.abs(normals), axis=1)
    sign = normals[np.arange(len(normals)), dominant] > 0
    side_of = {
        (0, True): "front",
        (0, False): "back",
        (1, True): "left",
        (1, False): "right",
        (2, True): "top",
        (2, False): "bottom",
    }

    uvs, uv_index, face_uvs = [], {}, []
    for f, face in enumerate(mesh.faces):
        side = side_of[(int(dominant[f]), bool(sign[f]))]
        corners = []
        for v in face:
            key = (int(v), side)
            if key not in uv_index:
                px, py = pixel(side, mesh.vertices[v])
                uv_index[key] = len(uvs)
                uvs.append((px / w, 1 - py / h))
            corners.append(uv_index[key])
        face_uvs.append(corners)

    with open(stem + ".obj", "w") as obj:
        obj.write("# K1 chest (jersey), box-projected texture coordinates; generated by generate_livery.py\n")
        obj.writelines(f"v {x:.6f} {y:.6f} {z:.6f}\n" for x, y, z in mesh.vertices)
        obj.writelines(f"vt {u:.6f} {v:.6f}\n" for u, v in uvs)
        obj.writelines(
            f"f {a + 1}/{ta + 1} {b + 1}/{tb + 1} {c + 1}/{tc + 1}\n"
            for (a, b, c), (ta, tb, tc) in zip(mesh.faces, face_uvs)
        )
    layout = {
        "texture": list(JERSEY_TEXTURE),
        "pixels_per_metre": round(scale, 3),
        **{side: [round(v, 2) for v in rect] for side, rect in cells.items()},
        # the front's free area starts below the Booster logo
        "front_free_from": round(cells["front"][1] + (hi[2] - BOOSTER_LOGO_BOTTOM) * scale, 2),
    }
    with open(stem + ".json", "w") as out:
        json.dump(layout, out, indent=2)
        out.write("\n")


def main():
    os.makedirs(OUT, exist_ok=True)
    assets, geoms = [], {}
    for name, link in LINKS.items():
        mesh, paint = paint_faces(name, link)
        geoms[name] = []
        for p in PAINTS:
            faces = np.flatnonzero(paint == p)
            if len(faces) == 0:
                continue
            part = mesh.submesh([faces], append=True)
            if p == "jersey":
                export_jersey(part, os.path.join(OUT, f"{name}_{p}"))
                file = f"livery/{name}_{p}.obj"
            else:
                part.export(os.path.join(OUT, f"{name}_{p}.stl"))
                file = f"livery/{name}_{p}.stl"
            assets.append(f'<mesh name="{name}_{p}" file="{file}" inertia="shell"/>')
            geoms[name].append(f'<geom class="visual" material="k1_{p}" mesh="{name}_{p}"/>')

    print("<!-- assets -->")
    w, h = JERSEY_TEXTURE
    print(f'<texture name="k1_jersey" type="2d" builtin="flat" rgb1="0.92 0.92 0.93" width="{w}" height="{h}"/>')
    for p, attrs in PAINTS.items():
        print(f'<material name="k1_{p}" {attrs}/>')
    print("\n".join(assets))
    for name, lines in geoms.items():
        print(f"<!-- {name} -->")
        print("\n".join(lines))


if __name__ == "__main__":
    sys.exit(main())
