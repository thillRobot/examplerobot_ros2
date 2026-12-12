#!/usr/bin/env python3
"""Build a library of welded steel and aluminum parts for Gazebo from the VoteNet / FeatureNet part generator
(github.com/thillRobot/votenet, branch devel, datasets/trainingpart.py).

That generator builds parts from plates and pipes (in inches) and samples their surfaces as point clouds. This
script runs it with random sizes, records the solid pieces it places, and writes each part as a Gazebo model:

  plates          add_plate(size, position, orientation): a box                 -> mesh, box collision
  rounded plate   add_rounded_plate(size, radius): all edges rounded             -> mesh, box collision
  weld fillets    add_fillet(length, radius, position, orientation, quadrant):
                  the quarter of a cylinder that lies in the joint (a bead)      -> mesh (no collision)
  pipe            part.pipe_info: a tube on the plate, upright or tilted,
                  with a concave fillet weld around its foot                     -> mesh, cylinder collision

Parts are not scaled: their sizes are drawn so that the largest side is 6 to 18 inches. Each part gets a
finish (steel or aluminum, with a colour, roughness and metalness), and a mass and inertia from its plates and
pipe at the density of its metal.

Writes models/weld_part_NNN/{model.config, model.sdf, meshes/part.obj, meshes/welds.obj},
models/weld_textures/*.png (a surface texture per finish) and models/weld_parts.csv (one line per part).
Gazebo finds them as model://weld_part_NNN (the Gazebo launch file
adds models/ to GZ_SIM_RESOURCE_PATH); scripts/spawn_weld_parts.py puts them on the table.

Needs open3d (for trainingpart.py) and a copy of the votenet repository:

  git clone -b devel https://github.com/thillRobot/votenet.git
  python3 -m venv --system-site-packages venv && venv/bin/pip install open3d
  cd examplerobot_gazebo && ../venv/bin/python tools/make_weld_parts.py --votenet ../votenet [--count 100] [--seed 1]
"""
import argparse
import csv
import os
import random
import shutil
import sys
import tempfile

import numpy as np
from PIL import Image

INCH = 0.0254
PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
MODELS = os.path.join(PKG, 'models')

# how many of each part type, per 100 parts
PART_MIX = {'1plate_partA': 10, '2plate_partA': 35, '3plate_partA': 35, 'pipe_partA': 20}
SIZE_RANGE = (6.0, 18.0)   # largest side of a part [in]

# finishes: name, metal, base colour (r, g, b), roughness range, metalness range, surface texture.
# Metalness stays below 0.9: Gazebo's renderer here draws no reflections (environment maps come out black),
# so a fully metallic surface would show only its highlights; below that the lights still show its colour.
FINISHES = [
    ('hot-rolled steel', 'steel', (0.34, 0.35, 0.37), (0.60, 0.80), (0.30, 0.50), 'mill_scale'),
    ('cold-rolled steel', 'steel', (0.52, 0.53, 0.55), (0.30, 0.50), (0.45, 0.65), 'mottled'),
    ('ground steel', 'steel', (0.58, 0.59, 0.60), (0.20, 0.35), (0.55, 0.75), 'ground'),
    ('stainless steel', 'steel', (0.62, 0.62, 0.64), (0.15, 0.35), (0.60, 0.80), 'brushed_fine'),
    ('mill-finish aluminum', 'aluminum', (0.80, 0.81, 0.82), (0.35, 0.55), (0.50, 0.70), 'mill_finish'),
    ('brushed aluminum', 'aluminum', (0.86, 0.87, 0.88), (0.20, 0.35), (0.55, 0.75), 'brushed'),
    ('polished aluminum', 'aluminum', (0.91, 0.92, 0.92), (0.08, 0.18), (0.65, 0.85), 'polished'),
    ('bead-blasted aluminum', 'aluminum', (0.75, 0.76, 0.77), (0.60, 0.80), (0.35, 0.55), 'blasted'),
]
TEXTURE_TILE = 6 * INCH    # each surface texture repeats every 6 in
DENSITY = {'steel': 7850.0, 'aluminum': 2700.0}  # [kg/m^3]


# ---------------------------------------------------------------- run the votenet part generator

def load_generator(votenet):
    """Import trainingpart.py from the votenet repository, and wrap the functions that place solid pieces so
    that each part records them in part.pieces."""
    sys.path.insert(0, os.path.join(votenet, 'datasets'))
    import params  # noqa: E402  (votenet's params.py)
    import trainingpart  # noqa: E402
    TP = trainingpart.TrainingPart

    def recording(name, original):
        def wrapper(self, *args, **kwargs):
            self.pieces = getattr(self, 'pieces', [])
            self.pieces.append((name, args, kwargs))
            return original(self, *args, **kwargs)
        return wrapper
    TP.add_plate = recording('plate', TP.add_plate)
    TP.add_rounded_plate = recording('rounded_plate', TP.add_rounded_plate)
    TP.add_fillet = recording('fillet', TP.add_fillet)
    return params, trainingpart


def random_indices(params, rng):
    """Indices into votenet's parameter lists (params.py): plates 4-15 in long, 2-12 in wide, 1/4-5/8 in
    thick, welds of 1/4-3/4 in."""
    def index_of(values, lo, hi):
        return int(rng.choice([i for i, v in enumerate(values) if lo <= v <= hi]))
    idx = {k: v[0] for k, v in params.param_indices.items()}
    idx.update(l1=index_of(params.l1, 6, 15), l2=index_of(params.l2, 4, 15), l3=index_of(params.l3, 3, 12),
               w1=index_of(params.w1, 3, 12), w2=index_of(params.w2, 2, 10), w3=index_of(params.w3, 2, 8),
               t1=index_of(params.t1, 0.25, 0.625), t2=index_of(params.t2, 0.25, 0.625),
               t3=index_of(params.t3, 0.25, 0.625), fillet_radius=index_of(params.fillet_radius, 0.25, 0.75))
    return idx


def make_part(params, trainingpart, part_type, rng):
    """One part of this type: the generator's part object, with .pieces (and .pipe_info for pipe parts)."""
    part = trainingpart.TrainingPart()
    part.update_params(random_indices(params, rng))
    part.part_set_num = 0
    part.pieces = []
    getattr(part, 'create_' + part_type)()
    return part


# ---------------------------------------------------------------- geometry (inches until written)

def rotation_xyz(orientation):
    """open3d's get_rotation_matrix_from_xyz: R = Rx(a) Ry(b) Rz(c)."""
    a, b, c = orientation
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


class Mesh:
    """Triangles with a normal at each corner. Triangles are turned to face the way their normals point."""

    def __init__(self):
        self.v, self.n, self.f = [], [], []

    def add(self, verts, normals, tris):
        verts, normals = np.asarray(verts, float), np.asarray(normals, float)
        normals = normals / np.linalg.norm(normals, axis=1, keepdims=True)
        base = len(self.v)
        self.v.extend(verts)
        self.n.extend(normals)
        for a, b, c in tris:
            face = np.cross(verts[b] - verts[a], verts[c] - verts[a])
            if face @ (normals[a] + normals[b] + normals[c]) < 0:
                b, c = c, b
            self.f.append((base + a, base + b, base + c))

    def grid(self, points, normals):
        """A surface from an (rows x cols) grid of points and normals."""
        rows, cols = points.shape[:2]
        tris = []
        for i in range(rows - 1):
            for j in range(cols - 1):
                a, b, c, d = i * cols + j, i * cols + j + 1, (i + 1) * cols + j + 1, (i + 1) * cols + j
                tris += [(a, b, c), (a, c, d)]
        self.add(points.reshape(-1, 3), normals.reshape(-1, 3), tris)

    def transformed(self, offset, scale):
        m = Mesh()
        m.v = [(np.asarray(p) + offset) * scale for p in self.v]
        m.n, m.f = self.n, self.f
        return m

    def write(self, path):
        """An OBJ file. Texture coordinates by box mapping: each point is projected along the axis its normal
        is closest to, so a texture lies flat on every face, one tile per TEXTURE_TILE (positions in metres)."""
        with open(path, 'w') as fh:
            fh.write('# generated by tools/make_weld_parts.py\n')
            fh.writelines('v %.5f %.5f %.5f\n' % tuple(p) for p in self.v)
            for p, n in zip(self.v, self.n):
                axis = int(np.argmax(np.abs(n)))
                u, v = [p[k] for k in range(3) if k != axis]
                fh.write('vt %.4f %.4f\n' % (u / TEXTURE_TILE, v / TEXTURE_TILE))
            fh.writelines('vn %.4f %.4f %.4f\n' % tuple(n) for n in self.n)
            fh.writelines('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % (a + 1, a + 1, a + 1, b + 1, b + 1, b + 1, c + 1, c + 1, c + 1)
                          for a, b, c in self.f)


def add_box(mesh, size, R, position):
    """The box [0, size] turned by R and moved to position, with a flat normal on each face."""
    size = np.asarray(size, float)
    for axis in range(3):
        for side in (0, 1):
            normal = np.zeros(3); normal[axis] = 1 if side else -1
            i, j = [k for k in range(3) if k != axis]
            corners = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                p = np.zeros(3); p[axis] = side * size[axis]; p[i] = a * size[i]; p[j] = b * size[j]
                corners.append(R @ p + position)
            mesh.add(corners, [R @ normal] * 4, [(0, 1, 2), (0, 2, 3)])


def add_rounded_box(mesh, size, r, steps=4):
    """The box [0, size] with every edge and corner rounded to radius r: a grid on each face of the box,
    denser near the edges, with each point pulled in to the rounded surface:  p -> q + r (p - q) / |p - q|,
    where q is p clamped to the inner box [r, size - r]."""
    size = np.asarray(size, float)
    lo, hi = np.full(3, r), size - r
    bend = r * (1 - np.cos(np.linspace(0, np.pi / 2, steps + 1)))
    ticks = [np.unique(np.round(np.concatenate([bend, size[k] - bend]), 9)) for k in range(3)]
    for axis in range(3):
        i, j = [k for k in range(3) if k != axis]
        for side in (0, size[axis]):
            U, V = np.meshgrid(ticks[i], ticks[j], indexing='ij')
            p = np.zeros(U.shape + (3,)); p[..., axis] = side; p[..., i] = U; p[..., j] = V
            q = np.clip(p, lo, hi)
            d = p - q
            n = d / np.linalg.norm(d, axis=-1, keepdims=True)
            mesh.grid(q + r * n, n)


def add_quarter_round(mesh, length, radius, position, orientation, quadrant, steps=8):
    """A weld bead as votenet draws it: the quarter of a cylinder (axis z, centred on the origin, like
    open3d's create_cylinder) in the given quadrant, turned and moved like the cylinder. Its two flat sides
    lie on the plates, so only the round face and the ends are drawn."""
    start = {1: 0.0, 2: 90.0, 3: 180.0}.get(quadrant, 270.0)
    ang = np.radians(start + np.linspace(0, 90, steps + 1))
    R = rotation_xyz(orientation)
    ring = np.stack([radius * np.cos(ang), radius * np.sin(ang), np.zeros_like(ang)], axis=1)
    normals = ring / radius
    z = np.array([0, 0, length / 2])
    points = np.stack([ring - z, ring + z])                        # 2 x (steps + 1) grid along the axis
    mesh.grid((points @ R.T) + position, np.stack([normals, normals]) @ R.T)
    for end in (-1, 1):                                            # the two ends: fans from the axis
        verts = np.vstack([[0, 0, 0], ring]) + end * z
        mesh.add(verts @ R.T + position, [R @ (end * np.array([0, 0, 1.0]))] * len(verts),
                 [(0, k, k + 1) for k in range(1, steps + 1)])


def pipe_frame(info):
    """The pipe's axis u and cross-section directions e1, e2, as create_pipe_partA makes them."""
    tilt = np.radians(info['tilt_deg'])
    if info['tilt_axis'] == 0:
        u = np.array([0, -np.sin(tilt), np.cos(tilt)]); e1 = np.array([1.0, 0, 0]); e2 = np.cross(u, e1)
    else:
        u = np.array([np.sin(tilt), 0, np.cos(tilt)]); e2 = np.array([0, 1.0, 0]); e1 = np.cross(e2, u)
    return u, e1, e2


def add_pipe(mesh, welds, info, steps=48):
    """The pipe (outer and inner walls from the plate top up to length H along its axis, and the rim) and its
    weld: a concave quarter round of leg rf around the foot, as create_pipe_partA samples it."""
    c, R, H, rf = np.array(info['center']), info['R'], info['H'], info['rf']
    Ri = R - info['wall']
    u, e1, e2 = pipe_frame(info)
    psi = np.linspace(0, 2 * np.pi, steps + 1)
    v = np.cos(psi)[:, None] * e1 + np.sin(psi)[:, None] * e2      # outward, around the pipe

    def foot(r):  # where the wall of radius r meets the plate top (z = c_z)
        return c + r * v + (-(r * v[:, 2]) / u[2])[:, None] * u

    for r, sign in ((R, 1), (Ri, -1)):                             # walls: normals out of the metal
        mesh.grid(np.stack([foot(r), c + r * v + H * u]), np.stack([sign * v, sign * v]))
    rim = np.stack([c + Ri * v + H * u, c + R * v + H * u])
    mesh.grid(rim, np.broadcast_to(u, rim.shape))
    # the weld: from rf up the wall down to rf out on the plate, curving in toward the corner's centre line
    E = foot(R)
    tang = np.roll(E[:-1], -1, 0) - np.roll(E[:-1], 1, 0)
    a = np.cross(tang, [0, 0, 1.0]); a /= np.linalg.norm(a, axis=1, keepdims=True)
    a *= np.sign(np.sum(a * (E[:-1] - c), axis=1))[:, None]        # out from the pipe, in the plate
    a = np.vstack([a, a[:1]])
    th = np.linspace(0, np.pi / 2, 7)
    ctr = E + rf * a + rf * u
    points = ctr[None] - rf * (np.cos(th)[:, None, None] * u + np.sin(th)[:, None, None] * a[None])
    welds.grid(points, ctr[None] - points)


# ---------------------------------------------------------------- mass, inertia, collisions (metres)

def box_inertia(m, size):
    x, y, z = size
    return m / 12 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])


def tube_inertia(m, R, Ri, H):
    return m * np.diag([(3 * (R * R + Ri * Ri) + H * H) / 12, (3 * (R * R + Ri * Ri) + H * H) / 12, (R * R + Ri * Ri) / 2])


def z_to(u):
    """A rotation that turns the z axis onto unit vector u."""
    z = np.array([0, 0, 1.0])
    k = np.cross(z, u)
    s, c = np.linalg.norm(k), z @ u
    if s < 1e-9:
        return np.eye(3)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]) / s
    return np.eye(3) + s * K + (1 - c) * K @ K


def rpy_of(R):
    """Roll, pitch, yaw (SDF: R = Rz(yaw) Ry(pitch) Rx(roll))."""
    return np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])


def call_args(names, args, kwargs):
    """The arguments of a recorded call, by name."""
    named = dict(zip(names, args))
    named.update({k: v for k, v in kwargs.items() if k in names})
    return named


def build(part):
    """Meshes (inches) and solid bodies of a part. Bodies: ('box', centre, R, size) or ('tube', centre, R, R_out,
    R_in, length), in inches."""
    mesh, welds, bodies = Mesh(), Mesh(), []
    for kind, args, kwargs in part.pieces:
        if kind == 'plate':
            p = call_args(('size', 'position', 'orientation'), args, kwargs)
            size, R, position = np.asarray(p['size'], float), rotation_xyz(p['orientation']), np.asarray(p['position'], float)
            add_box(mesh, size, R, position)
            bodies.append(('box', position + R @ (size / 2), R, size))
        elif kind == 'rounded_plate':
            p = call_args(('size', 'radius'), args, kwargs)
            size = np.asarray(p['size'], float)
            add_rounded_box(mesh, size, min(p['radius'], 0.5 * size.min()))
            bodies.append(('box', size / 2, np.eye(3), size))
        elif kind == 'fillet':
            f = call_args(('length', 'radius', 'position', 'orientation', 'quadrant'), args, kwargs)
            add_quarter_round(welds, f['length'], f['radius'], np.asarray(f['position'], float), f['orientation'],
                              f['quadrant'])
    if getattr(part, 'pipe_info', None):
        info = part.pipe_info
        add_pipe(mesh, welds, info)
        u = pipe_frame(info)[0]
        bodies.append(('tube', np.array(info['center']) + u * info['H'] / 2, z_to(u), info['R'], info['R'] - info['wall'],
                       info['H']))
    return mesh, welds, bodies


def mass_properties(bodies, density):
    """Mass [kg], centre of mass and inertia about it [kg m^2], from bodies in metres."""
    masses, centres, inertias = [], [], []
    for b in bodies:
        if b[0] == 'box':
            _, c, R, size = b
            m = density * np.prod(size)
            I = R @ box_inertia(m, size) @ R.T
        else:
            _, c, R, Ro, Ri, H = b
            m = density * np.pi * (Ro * Ro - Ri * Ri) * H
            I = R @ tube_inertia(m, Ro, Ri, H) @ R.T
        masses.append(m); centres.append(c); inertias.append(I)
    M = sum(masses)
    com = sum(m * c for m, c in zip(masses, centres)) / M
    I = sum(Ii + m * ((d @ d) * np.eye(3) - np.outer(d, d)) for m, c, Ii in zip(masses, centres, inertias)
            for d in [c - com])
    return M, com, I


# ---------------------------------------------------------------- SDF

def pose(c, R=np.eye(3)):
    return '<pose>%.5f %.5f %.5f %.5f %.5f %.5f</pose>' % (*c, *rpy_of(R))


def material(colour, roughness, metalness, texture):
    r, g, b = colour
    return (f'<material>\n          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>\n          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>\n'
            f'          <specular>0.5 0.5 0.5 1</specular>\n          <pbr><metal>\n'
            f'            <albedo_map>model://weld_textures/{texture}.png</albedo_map>\n            <roughness>{roughness:.2f}</roughness>\n'
            f'            <metalness>{metalness:.2f}</metalness>\n          </metal></pbr>\n        </material>')


def model_sdf(name, bodies, mass, com, inertia, finish, has_welds):
    _, _, colour, roughness, metalness, texture = finish
    weld_colour = tuple(0.8 * x for x in colour)                    # weld metal: a little darker and rougher
    collisions = []
    for i, b in enumerate(bodies):
        if b[0] == 'box':
            _, c, R, size = b
            geometry = '<box><size>%.5f %.5f %.5f</size></box>' % tuple(size)
        else:
            _, c, R, Ro, _, H = b
            geometry = '<cylinder><radius>%.5f</radius><length>%.5f</length></cylinder>' % (Ro, H)
        collisions.append(f'      <collision name="body_{i}">\n        {pose(c, R)}\n        <geometry>{geometry}</geometry>\n'
                          '      </collision>\n')
    welds = (f'''      <visual name="welds">
        <geometry><mesh><uri>model://{name}/meshes/welds.obj</uri></mesh></geometry>
        {material(weld_colour, min(1.0, roughness + 0.2), metalness, 'weld')}
      </visual>
''' if has_welds else '')
    I = inertia
    return f'''<?xml version="1.0"?>
<!-- generated by tools/make_weld_parts.py: {finish[0]}, roughness {roughness:.2f}, metalness {metalness:.2f} -->
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        {pose(com)}
        <mass>{mass:.4f}</mass>
        <inertia><ixx>{I[0, 0]:.6g}</ixx><ixy>{I[0, 1]:.6g}</ixy><ixz>{I[0, 2]:.6g}</ixz><iyy>{I[1, 1]:.6g}</iyy><iyz>{I[1, 2]:.6g}</iyz><izz>{I[2, 2]:.6g}</izz></inertia>
      </inertial>
      <visual name="part">
        <geometry><mesh><uri>model://{name}/meshes/part.obj</uri></mesh></geometry>
        {material(colour, roughness, metalness, texture)}
      </visual>
{welds}{''.join(collisions)}    </link>
  </model>
</sdf>
'''


def model_config(name, description):
    return f'''<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{description}</description>
</model>
'''


# ---------------------------------------------------------------- surface textures (tileable, procedural)

def tileable_noise(size, length, rng, length_y=None):
    """Smooth noise that wraps around, with features about length pixels across (length_y along y, if given:
    a long length_y makes streaks), scaled to mean 0 and standard deviation 1."""
    f = np.fft.fftfreq(size)
    fx, fy = np.meshgrid(f, f)
    ly = length if length_y is None else length_y
    spectrum = np.exp(-(fx * length) ** 2 - (fy * ly) ** 2) * (rng.normal(size=(size, size)) + 1j * rng.normal(size=(size, size)))
    n = np.real(np.fft.ifft2(spectrum))
    return (n - n.mean()) / n.std()


def surface_texture(kind, size=512, seed=0):
    """A light grey pattern (mean about 0.9) that multiplies the part's colour: the look of a metal finish."""
    rng = np.random.default_rng(seed)
    noise = lambda length, length_y=None: tileable_noise(size, length, rng, length_y)  # noqa: E731
    if kind == 'mill_scale':      # hot-rolled: dark and light patches of scale, blue-grey tint, pitting
        grey = 0.82 + 0.10 * noise(size / 10) + 0.05 * noise(size / 40) + 0.03 * noise(2)
        tint = (0.97, 0.99, 1.04)
    elif kind == 'mottled':       # cold-rolled: faint clouds
        grey = 0.90 + 0.03 * noise(size / 12) + 0.015 * noise(3)
        tint = (1.0, 1.0, 1.01)
    elif kind == 'ground':        # ground: crossed grinding marks
        grey = 0.90 + 0.04 * noise(1.5, 60) + 0.04 * noise(60, 1.5) + 0.02 * noise(size / 10)
        tint = (1.0, 1.0, 1.0)
    elif kind in ('brushed', 'brushed_fine'):   # brushed: long streaks along one direction
        grey = 0.90 + (0.06 if kind == 'brushed' else 0.04) * noise(1.2, size / 2) + 0.015 * noise(size / 10)
        tint = (1.0, 1.0, 1.0)
    elif kind == 'mill_finish':   # aluminum as rolled: faint rolling lines and stains
        grey = 0.91 + 0.025 * noise(1.5, size / 3) + 0.03 * noise(size / 8)
        tint = (1.0, 1.0, 1.0)
    elif kind == 'polished':      # polished: almost even, slight haze
        grey = 0.95 + 0.015 * noise(size / 6)
        tint = (1.0, 1.0, 1.0)
    elif kind == 'blasted':       # bead-blasted: even fine grain
        grey = 0.88 + 0.04 * noise(1.2) + 0.01 * noise(size / 10)
        tint = (1.0, 1.0, 1.0)
    else:                         # weld metal: ripples across the bead and heat tint
        grey = 0.80 + 0.06 * np.sin(np.linspace(0, 2 * np.pi * 24, size, endpoint=False))[None, :] \
            + 0.06 * noise(3) + 0.05 * noise(size / 6)
        tint = (1.02, 0.99, 0.97)
    rgb = np.clip(np.stack([grey * t for t in tint], axis=-1), 0, 1)
    return Image.fromarray((rgb * 255).astype(np.uint8))


def write_textures():
    """models/weld_textures/<kind>.png, found by Gazebo as model://weld_textures/<kind>.png."""
    folder = os.path.join(MODELS, 'weld_textures')
    os.makedirs(folder, exist_ok=True)
    for i, kind in enumerate(sorted({f[5] for f in FINISHES} | {'weld'})):
        surface_texture(kind, seed=i).save(os.path.join(folder, kind + '.png'))


# ---------------------------------------------------------------- main

def pick_finish(rng):
    name, metal, colour, roughness, metalness, texture = FINISHES[rng.integers(len(FINISHES))]
    colour = np.clip(np.asarray(colour) + rng.uniform(-0.03, 0.03), 0, 1)
    return name, metal, tuple(colour), rng.uniform(*roughness), rng.uniform(*metalness), texture


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--votenet', required=True, help='path to a copy of github.com/thillRobot/votenet (devel)')
    parser.add_argument('--count', type=int, default=100)
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()

    # trainingpart.py writes labels and point files for each part: let it, in a folder that is then deleted
    scratch = tempfile.mkdtemp()
    os.environ['DATA_DIR'] = scratch
    for kind in ('1plateA', '2plateA', '3plateA', 'pipeA'):
        for sub in ('labels', 'points', 'pcds'):
            os.makedirs(os.path.join(scratch, 'CustomFeatures', sub, kind))
    params, trainingpart = load_generator(os.path.abspath(args.votenet))
    rng = np.random.default_rng(args.seed)
    np.random.seed(args.seed)   # trainingpart.py draws from numpy's and python's global generators
    random.seed(args.seed)

    types = [t for t, n in PART_MIX.items() for _ in range(round(n * args.count / 100))][:args.count]
    rng.shuffle(types)
    write_textures()
    rows = []
    for number, part_type in enumerate(types):
        while True:  # draw sizes until the largest side is in SIZE_RANGE
            devnull = open(os.devnull, 'w'); stdout, sys.stdout = sys.stdout, devnull  # it prints a lot
            try:
                part = make_part(params, trainingpart, part_type, rng)
            finally:
                sys.stdout = stdout; devnull.close()
            mesh, welds, bodies = build(part)
            pts = np.array(mesh.v)
            low, high = pts.min(axis=0), pts.max(axis=0)
            if SIZE_RANGE[0] <= (high - low).max() <= SIZE_RANGE[1]:
                break
        # the model's origin: centred under the part, at its lowest point; inches -> metres
        offset = -np.array([(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]])
        to_m = lambda p: (np.asarray(p) + offset) * INCH  # noqa: E731
        bodies_m = [(b[0], to_m(b[1]), b[2], b[3] * INCH) if b[0] == 'box' else
                    (b[0], to_m(b[1]), b[2], b[3] * INCH, b[4] * INCH, b[5] * INCH) for b in bodies]
        finish = pick_finish(rng)
        mass, com, inertia = mass_properties(bodies_m, DENSITY[finish[1]])
        name = 'weld_part_%03d' % number
        folder = os.path.join(MODELS, name)
        shutil.rmtree(folder, ignore_errors=True)
        os.makedirs(os.path.join(folder, 'meshes'))
        mesh.transformed(offset, INCH).write(os.path.join(folder, 'meshes', 'part.obj'))
        if welds.f:  # a single plate has no welds
            welds.transformed(offset, INCH).write(os.path.join(folder, 'meshes', 'welds.obj'))
        extents = (high - low) * INCH
        kind = part_type.replace('_partA', '').replace('1plate', '1 plate').replace('2plate', '2 plates') \
                        .replace('3plate', '3 plates').replace('pipe', 'pipe on a plate')
        description = '%s, %s, %.1f x %.1f x %.1f in, %.2f kg' % (kind, finish[0], *(extents / INCH), mass)
        open(os.path.join(folder, 'model.sdf'), 'w').write(model_sdf(name, bodies_m, mass, com, inertia, finish, bool(welds.f)))
        open(os.path.join(folder, 'model.config'), 'w').write(model_config(name, description))
        rows.append([name, kind, finish[0], finish[1], '%.2f' % finish[3], '%.2f' % finish[4],
                     *('%.3f' % e for e in extents), '%.3f' % mass])
        print('%s: %s' % (name, description))
    with open(os.path.join(MODELS, 'weld_parts.csv'), 'w', newline='') as fh:
        writer = csv.writer(fh)
        writer.writerow(['name', 'type', 'finish', 'metal', 'roughness', 'metalness', 'x_m', 'y_m', 'z_m', 'mass_kg'])
        writer.writerows(rows)
    shutil.rmtree(scratch)


if __name__ == '__main__':
    main()
