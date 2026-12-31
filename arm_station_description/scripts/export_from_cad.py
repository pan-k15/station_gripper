#!/usr/bin/env python3
"""Generate urdf/station_arm.urdf and meshes/ from the Station Arm CAD export.

    python3 export_from_cad.py <cad_dir>

<cad_dir> holds design.py (joint origins, axes, limits) and export/ (report.json with the CAD masses
and inertias, meshes/*.stl). It is only read. Masses, centres of mass, inertias, joints and visual
meshes come from the CAD. The collision primitives, the frames and the values marked ASSUMED below
are defined here; test/test_description.py checks that the primitives still cover the meshes.
"""
import importlib.util
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
HALF_PI = math.pi / 2

# Rated torque [Nm]. J2, J3, J5: CAD report. J1, J4, J6: ASSUMED, the CAD gives no rating
# (J1 has the J2 motor diameter, J4 the J5 motor and gear; J6 is a guess).
ASSUMED_EFFORT = {'J1': 75.0, 'J4': 8.0, 'J6': 4.0}
# First bring-up speeds [deg/s], from the project brief.
SPEED = {'J1': 60, 'J2': 60, 'J3': 60, 'J4': 120, 'J5': 120, 'J6': 120}

COLOURS = {'aluminium': '0.80 0.82 0.85 1', 'black': '0.17 0.19 0.22 1', 'silicone': '0.85 0.33 0.17 1'}

FLANGE_Z = 100.0            # wrist centre to flange face, mm
CAMERA = (0.0, -120.0, 114.0)   # middle lens on the camera front face, in link5, mm (ASSUMED optical centre)

# URDF link: (CAD parts, parent, colour). The CAD gives every part from link4 on in the wrist-centre frame.
BODIES = {
    'base_link': (['base_link'], None, 'aluminium'),
    'link1': (['link1'], 'joint1', 'aluminium'),
    'link2': (['link2'], 'joint2', 'aluminium'),
    'link3': (['link3'], 'joint3', 'aluminium'),
    'link4': (['link4'], 'joint4', 'aluminium'),
    'link5': (['link5'], 'joint5', 'aluminium'),
    'link6': (['link6'], 'joint6', 'aluminium'),
    'flange': (['flange'], 'link6', 'aluminium'),
    'gripper_link': (['gripper_plate', 'pressure_sensor'], 'flange', 'black'),
    'suction_cups': (['cup_x4'], 'gripper_link', 'silicone'),
    'wrist_camera': (['wrist_camera'], 'link5', 'black'),
}


def cyl(axis, centre, a, b, r):
    """Cylinder along axis from a to b; centre is the other two coordinates in x, y, z order."""
    i = 'xyz'.index(axis)
    c = list(centre)
    c.insert(i, (a + b) / 2)
    return ('cylinder', c, axis, r, b - a)


def box(x, y, z):
    return ('box', [sum(k) / 2 for k in (x, y, z)], [k[1] - k[0] for k in (x, y, z)])


# Collision shapes in mm, in the CAD frame of the part (origin at the joint).
# Not covered on purpose: the stop pins that run inside the groove of the next link.
COLLISION = {
    'base_link': [cyl('z', (0, 0), 0, 95, 90), cyl('x', (0, 40), -108, -89, 13)],
    'link1': [cyl('z', (0, 0), 95.5, 100, 90), ('mesh', 'turntable'), cyl('y', (0, 160), -101.5, 36, 61)],
    'link2': [cyl('y', (0, 0), 37, 155.5, 57), cyl('z', (0, 108), 0, 350, 40), cyl('y', (0, 350), 38, 161.5, 53)],
    'link3': [cyl('y', (0, 0), -39.5, 37.5, 50), cyl('z', (0, 0), 0, 288, 32.5)],
    'link4': [cyl('z', (0, 0), -61.5, -20, 31), cyl('y', (0, 0), -40, 35, 30),
              box((-23.5, 23.5), (-58, -36), (-33.5, 33.5))],
    'link5': [cyl('y', (0, 0), 36, 46.5, 28), box((-18, 18), (36, 44), (0, 89)), box((-18, 18), (8, 43), (33, 89)),
              cyl('z', (0, 0), 32, 90.5, 23.5), box((-32, 32), (-44, -20), (42, 86))],
    'link6': [cyl('z', (0, 0), 91, 96, 24)],
    'flange': [cyl('z', (0, 0), 93, 100, 31.5)],
    'gripper_link': [cyl('z', (0, 0), 100, 125, 35), box((-70, 70), (-70, 70), (125, 135)),
                     box((-45, 45), (38, 66), (103, 125)), cyl('y', (-30, 114), 65, 76, 6),
                     box((-15, 15), (-62, -42), (105, 125))],
    'suction_cups': [cyl('z', (x, y), 135, 173, 20) for x, y in ((35, 35), (-35, 35), (-35, -35), (35, -35))],
    'wrist_camera': [box((-45, 45), (-132.5, -107.5), (89, 114)), box((-20, 20), (-133, -23), (86.5, 89)),
                     cyl('z', (0, 0), 86.5, 89, 30)],
}


def turntable_stl(path):
    """Prism: the turntable (radius 90, z 100 to 130) cut flat at y = 36, room for the upper arm hub."""
    end = math.asin(36 / 90)
    ring = [(90 * math.cos(a), 90 * math.sin(a)) for a in np.linspace(math.pi - end, 2 * math.pi + end, 49)]
    lo, hi = [(x, y, 100.0) for x, y in ring], [(x, y, 130.0) for x, y in ring]
    n = len(ring)
    tri = []
    for i in range(n):
        j = (i + 1) % n
        tri += [(lo[i], lo[j], hi[j]), (lo[i], hi[j], hi[i])]
    for i in range(1, n - 1):
        tri += [(lo[0], lo[i + 1], lo[i]), (hi[0], hi[i], hi[i + 1])]
    v = np.array(tri)
    normal = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    out = np.zeros(len(v), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    out['n'], out['v'] = normal, v
    path.write_bytes(b'turntable collision, mm'.ljust(80) + np.uint32(len(v)).tobytes() + out.tobytes())


def lump(rows):
    """Total mass [kg], centre [mm] and inertia about it [kg m2] of CAD parts that share one frame."""
    m = sum(r['mass_kg'] for r in rows)
    c = sum(r['mass_kg'] * np.array(r['com_mm']) for r in rows) / m
    i = np.zeros((3, 3))
    for r in rows:
        d = (np.array(r['com_mm']) - c) * 1e-3
        i += np.array(r['inertia_com_kgm2']) + r['mass_kg'] * (d @ d * np.eye(3) - np.outer(d, d))
    return m, c, i


def xyz(p):
    return ' '.join(f'{k * 1e-3 + 0.0:.7g}' for k in p)


def shape(s, dz):
    """One <collision> element; dz moves the CAD frame to the link frame."""
    rpy = '0 0 0'
    if s[0] == 'mesh':
        pos, geo = [0, 0, 0], (f'<mesh filename="package://arm_station_description/meshes/collision/{s[1]}.stl" '
                               'scale="0.001 0.001 0.001"/>')
    elif s[0] == 'box':
        pos, geo = s[1], f'<box size="{xyz(s[2])}"/>'
    else:
        pos, geo = s[1], f'<cylinder radius="{s[3] * 1e-3:.7g}" length="{s[4] * 1e-3:.7g}"/>'
        rpy = {'x': f'0 {HALF_PI:.10f} 0', 'y': f'{HALF_PI:.10f} 0 0', 'z': '0 0 0'}[s[2]]
    return ['    <collision>', f'      <origin xyz="{xyz([pos[0], pos[1], pos[2] - dz])}" rpy="{rpy}"/>',
            f'      <geometry>{geo}</geometry>', '    </collision>']


def main(cad):
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location('design', cad / 'design.py')
    design = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(design)
    report = json.loads((cad / 'export/report.json').read_text())

    # Frame of each link in the frame of its CAD part, mm. Everything but the tool uses the joint frame.
    offset = {'flange': FLANGE_Z, 'gripper_link': FLANGE_Z, 'suction_cups': FLANGE_Z}
    for d in ('visual', 'collision'):
        (PKG / 'meshes' / d).mkdir(parents=True, exist_ok=True)
        for f in (PKG / 'meshes' / d).glob('*.stl'):
            f.unlink()
    turntable_stl(PKG / 'meshes/collision/turntable.stl')

    x = ['<?xml version="1.0"?>',
         '<!-- Generated by scripts/export_from_cad.py from the CAD export. Do not edit by hand. -->',
         '<robot name="station_arm">']
    x += [f'  <material name="{n}"><color rgba="{c}"/></material>' for n, c in COLOURS.items()]

    cam_rpy = f'{HALF_PI:.10f} {-HALF_PI:.10f} 0'      # x out of the lens, z away from the tool axis
    cam_dz = np.array(CAMERA)
    # columns: camera axes in link5
    cam_rot = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)

    for name, (parts, parent, colour) in BODIES.items():
        m, c, i = lump([report['links'][p] for p in parts])
        dz = offset.get(name, 0.0)
        rot, move, rpy = np.eye(3), np.array([0, 0, dz]), '0 0 0'
        if name == 'wrist_camera':
            # the link frame is the camera body frame, so geometry and inertia turn into it
            rot, move, rpy = cam_rot, cam_dz, f'{-HALF_PI:.10f} 0 {-HALF_PI:.10f}'
        c = rot.T @ (c - move)
        i = rot.T @ i @ rot
        x += ['', f'  <link name="{name}">', '    <inertial>', f'      <origin xyz="{xyz(c)}" rpy="0 0 0"/>',
              f'      <mass value="{m:.6f}"/>',
              '      <inertia ' + ' '.join(f'{k}="{i[a, b]:.6e}"' for k, a, b in (
                  ('ixx', 0, 0), ('ixy', 0, 1), ('ixz', 0, 2), ('iyy', 1, 1), ('iyz', 1, 2), ('izz', 2, 2))) + '/>',
              '    </inertial>']
        origin = xyz(rot.T @ -move)
        for p in parts:
            shutil.copyfile(cad / f'export/meshes/{p}.stl', PKG / f'meshes/visual/{p}.stl')
            x += ['    <visual>', f'      <origin xyz="{origin}" rpy="{rpy}"/>',
                  f'      <geometry><mesh filename="package://arm_station_description/meshes/visual/{p}.stl" '
                  'scale="0.001 0.001 0.001"/></geometry>', f'      <material name="{colour}"/>', '    </visual>']
        for s in COLLISION[name]:
            if name == 'wrist_camera':
                s = turn(s, rot, move)
                x += shape(s, 0.0)
            else:
                x += shape(s, dz)
        x.append('  </link>')

    x.append('')
    prev = np.zeros(3)
    for j, (a, b, o, axis) in design.JOINTS.items():
        lim = math.radians(design.LIMITS[j])
        eff = report['static_torque'][j]['rated_Nm'] if j in report['static_torque'] else ASSUMED_EFFORT[j]
        x += [f'  <joint name="joint{j[1]}" type="revolute">', f'    <parent link="{a}"/>', f'    <child link="{b}"/>',
              f'    <origin xyz="{xyz(np.array(o, float) - prev)}" rpy="0 0 0"/>',
              f'    <axis xyz="{axis[0]} {axis[1]} {axis[2]}"/>',
              f'    <limit lower="{-lim:.6f}" upper="{lim:.6f}" effort="{float(eff):g}" '
              f'velocity="{math.radians(SPEED[j]):.6f}"/>', '  </joint>']
        prev = np.array(o, float)

    x += ['', '  <!-- frames without mass -->', '  <link name="suction_tcp"/>', '  <link name="wrist_camera_optical_frame"/>', '']
    optical = f'{-HALF_PI:.10f} 0 {-HALF_PI:.10f}'
    for child, parent, pos, rpy in (
            ('flange', 'link6', (0, 0, FLANGE_Z), '0 0 0'), ('gripper_link', 'flange', (0, 0, 0), '0 0 0'),
            ('suction_cups', 'gripper_link', (0, 0, 0), '0 0 0'),
            ('suction_tcp', 'gripper_link', (0, 0, design.TCP - FLANGE_Z), '0 0 0'),
            ('wrist_camera', 'link5', CAMERA, cam_rpy), ('wrist_camera_optical_frame', 'wrist_camera', (0, 0, 0), optical)):
        x += [f'  <joint name="{child}_joint" type="fixed">', f'    <parent link="{parent}"/>', f'    <child link="{child}"/>',
              f'    <origin xyz="{xyz(pos)}" rpy="{rpy}"/>', '  </joint>']
    x += ['</robot>', '']
    (PKG / 'urdf').mkdir(exist_ok=True)
    (PKG / 'urdf/station_arm.urdf').write_text('\n'.join(x))
    print('wrote', PKG / 'urdf/station_arm.urdf')


def turn(s, rot, move):
    """A collision shape seen from a frame at move with axes rot (90 degree turns only)."""
    centre = rot.T @ (np.array(s[1], float) - move)
    if s[0] == 'box':
        return ('box', centre, np.abs(rot.T @ np.array(s[2], float)))
    k = int(np.argmax(np.abs(rot.T @ np.eye(3)['xyz'.index(s[2])])))
    return ('cylinder', centre, 'xyz'[k], s[3], s[4])


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(Path(sys.argv[1]).resolve())
