"""Sizes and places of the station and the items, from config/station.yaml and config/items.yaml."""
from dataclasses import dataclass
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


def config_path(name):
    return Path(get_package_share_directory('robot_simulation')) / 'config' / name


def load_station(path=None):
    return yaml.safe_load(Path(path or config_path('station.yaml')).read_text())


def load_items(path=None):
    return yaml.safe_load(Path(path or config_path('items.yaml')).read_text())


@dataclass(frozen=True)
class Tote:
    """An open box, axis-aligned. size is the outside, z the underside."""

    x: float
    y: float
    z: float
    size: tuple
    wall: float

    def walls(self):
        """(name, centre, size) of the floor and the four walls, in the world."""
        sx, sy, sz = self.size
        w, zc = self.wall, self.z + self.size[2] / 2
        return [
            ('floor', (self.x, self.y, self.z + w / 2), (sx, sy, w)),
            ('wall_x0', (self.x - (sx - w) / 2, self.y, zc), (w, sy, sz)),
            ('wall_x1', (self.x + (sx - w) / 2, self.y, zc), (w, sy, sz)),
            ('wall_y0', (self.x, self.y - (sy - w) / 2, zc), (sx, w, sz)),
            ('wall_y1', (self.x, self.y + (sy - w) / 2, zc), (sx, w, sz))]

    @property
    def floor(self):
        """Height of the inside floor."""
        return self.z + self.wall

    @property
    def top(self):
        return self.z + self.size[2]

    def contains(self, x, y, z, margin=0.0):
        return (abs(x - self.x) < self.size[0] / 2 + margin
                and abs(y - self.y) < self.size[1] / 2 + margin
                and self.z - margin < z < self.top + 0.1)


def inbound_tote(station, where='pick'):
    short, long, height = station['tote']['size']
    x, y = station['inbound'][where]
    return Tote(x, y, station['conveyor']['top'], (short, long, height), station['tote']['wall'])


def outbound_tote(station):
    short, long, height = station['tote']['size']
    x, y = station['outbound']['center']
    return Tote(x, y, station['outbound']['top'], (long, short, height), station['tote']['wall'])


def cells(tote):
    """Centres of the 8 places of one layer: 2 across the short side, 4 along the long side."""
    short, long = (0.093, 0.142)
    out = []
    for i in (-1, 1):
        for k in (-1.5, -0.5, 0.5, 1.5):
            dx, dy = (i * short, k * long) if tote.size[0] < tote.size[1] else (k * long, i * short)
            out.append((tote.x + dx, tote.y + dy))
    return out
