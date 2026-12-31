"""Layout, item models and grip geometry, without Gazebo."""
import importlib.util
from itertools import combinations
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from robot_simulation.geometry import face_distance, rotation, yaw_quaternion
from robot_simulation.layout import cells, inbound_tote, load_items, load_station, outbound_tote
from robot_simulation.models import item_sdf, tote_sdf
import xacro

HERE = Path(__file__).resolve().parent
STATION = load_station(HERE.parent / 'config/station.yaml')
ITEMS = load_items(HERE.parent / 'config/items.yaml')
DOWN = np.diag([1.0, -1.0, -1.0])


def test_layout():
    a, b = inbound_tote(STATION), outbound_tote(STATION)
    assert a.y + a.size[1] / 2 == pytest.approx(STATION['conveyor']['stop_y'])
    assert a.size[0] < a.size[1] and b.size[1] < b.size[0]      # short side in the reach direction
    # the totes do not overlap
    assert abs(a.x - b.x) >= (a.size[0] + b.size[0]) / 2 - 1e-9 or \
        abs(a.y - b.y) >= (a.size[1] + b.size[1]) / 2 - 1e-9


def test_world_has_the_outbound_tote_of_the_layout():
    world = xacro.process_file(str(HERE.parent / 'worlds/pick_station.sdf.xacro'), mappings={
        'station': str(HERE.parent / 'config/station.yaml')}).toxml()
    models = {m.get('name'): m for m in ET.fromstring(world).findall('world/model')}
    assert {'floor', 'conveyor', 'outbound_stand', 'light_curtain_left',
            'light_curtain_right'} <= set(models)
    tote = models['tote_out']
    base = np.array([float(v) for v in tote.find('pose').text.split()[:3]])
    found = {c.get('name'): c for c in tote.findall('link/collision')}
    for name, centre, size in outbound_tote(STATION).walls():
        c = found[f'{name}_collision']
        position = [float(v) for v in c.find('pose').text.split()[:3]]
        assert np.allclose(base + position, centre)
        assert np.allclose([float(v) for v in c.find('geometry/box/size').text.split()], size)


def test_items_match_the_brief_and_fit_a_tote():
    assert set(ITEMS) == {'box_small', 'box_medium', 'bottle_pack', 'pouch'}
    for item in ITEMS.values():
        assert 0.2 <= item['mass'] <= 3.0
        assert min(item['size'][:2]) >= 0.06
    for tote in (inbound_tote(STATION), outbound_tote(STATION)):
        places = cells(tote)
        assert len(places) == 8
        x, y = 0.18, 0.142                      # largest item, turned by 0.05 rad
        if tote.size[0] > tote.size[1]:
            x, y = y, x
        for (ax, ay), (bx, by) in combinations(places, 2):
            assert abs(ax - bx) >= x - 1e-9 or abs(ay - by) >= y - 1e-9
        for px, py in places:
            assert abs(px - tote.x) + x / 2 < tote.size[0] / 2 - tote.wall
            assert abs(py - tote.y) + y / 2 < tote.size[1] / 2 - tote.wall


@pytest.mark.parametrize('name', [*ITEMS, 'tote'])
def test_sdf(name):
    if name == 'tote':
        mass = STATION['tote']['mass']
        sdf = tote_sdf('t', inbound_tote(STATION), mass)
    else:
        mass = ITEMS[name]['mass']
        sdf = item_sdf('i', name, ITEMS[name])
    link = ET.fromstring(sdf).find('model/link')
    assert link.findall('visual') and link.findall('collision')
    names = [e.get('name') for e in link if e.get('name')]
    assert len(names) == len(set(names))
    assert float(link.find('inertial/mass').text) == pytest.approx(mass)
    i = sorted(float(link.find(f'inertial/inertia/{k}').text) for k in ('ixx', 'iyy', 'izz'))
    assert i[0] > 0 and i[0] + i[1] >= i[2]


def test_face_distance():
    size, item = (0.16, 0.12, 0.10), (rotation(yaw_quaternion(0.4)), np.array([0.5, 0.0, 0.7]))

    def d(offset, tool=DOWN, pose=item):
        return face_distance((tool, pose[1] + np.array(offset)), pose, size, ['z'], 0.09)

    assert d((0, 0, 0.053)) == pytest.approx(0.003)
    assert d((0, 0, 0.048)) == pytest.approx(-0.002)
    assert d((0.09, 0, 0.05)) is None                           # beside the item
    assert d((0, 0, 0.05), np.eye(3)) == pytest.approx(-0.1)    # pointing up: the far face
    t = 0.2
    tilted = DOWN @ np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
    assert d((0, 0, 0.05), tilted) is None
    fallen = (np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]]), item[1])      # on its side
    assert d((0, 0, 0.06), pose=fallen) is None


def test_light_curtain():
    spec = importlib.util.spec_from_file_location('c', HERE.parent / 'scripts/light_curtain_sim.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    angles = np.linspace(-1.2, 1.2, 120)
    # free: every beam ends on the far post, the floor or nowhere
    with np.errstate(divide='ignore'):
        free = np.minimum(1.78 / np.cos(angles), np.where(angles < 0, 0.7 / -np.sin(angles), np.inf))
    assert not module.broken(free, angles, 1.775, 1.4, 0.03)
    blocked = free.copy()
    blocked[60:63] = 0.9
    assert module.broken(blocked, angles, 1.775, 1.4, 0.03)
