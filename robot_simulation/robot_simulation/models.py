"""SDF of the totes and the items."""


def _box_inertia(mass, size):
    x, y, z = size
    return [mass / 12 * (y * y + z * z), mass / 12 * (x * x + z * z), mass / 12 * (x * x + y * y)]


def _inertial(mass, inertia, z=0.0):
    return (f'<inertial><pose>0 0 {z:.6f} 0 0 0</pose><mass>{mass:.6f}</mass><inertia>'
            f'<ixx>{inertia[0]:.8f}</ixx><iyy>{inertia[1]:.8f}</iyy><izz>{inertia[2]:.8f}</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _box(size):
    return f'<box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box>'


def _visual(name, position, geometry, rgb):
    colour = ' '.join(f'{c:.3f}' for c in rgb)
    return (f'<visual name="{name}"><pose>{position[0]:.5f} {position[1]:.5f} {position[2]:.5f} 0 0 0'
            f'</pose><geometry>{geometry}</geometry><material><ambient>{colour} 1</ambient>'
            f'<diffuse>{colour} 1</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual>')


def _model(name, body):
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><link name="link">{body}'
            '</link></model></sdf>')


def tote_sdf(name, tote, mass, rgb=(0.24, 0.5, 0.77)):
    """The model origin is the centre of the underside."""
    walls = [(n, (c[0] - tote.x, c[1] - tote.y, c[2] - tote.z), s) for n, c, s in tote.walls()]
    volume = sum(s[0] * s[1] * s[2] for _, _, s in walls)
    parts = [(mass * s[0] * s[1] * s[2] / volume, c, s) for _, c, s in walls]
    zc = sum(m * c[2] for m, c, _ in parts) / mass
    inertia = [0.0, 0.0, 0.0]
    for m, (x, y, z), s in parts:
        own, z = _box_inertia(m, s), z - zc
        for i, d in enumerate((y * y + z * z, x * x + z * z, x * x + y * y)):
            inertia[i] += own[i] + m * d
    body = _inertial(mass, inertia, zc)
    for n, c, s in walls:
        body += _visual(n, c, _box(s), rgb)
        body += (f'<collision name="{n}_collision"><pose>{c[0]:.5f} {c[1]:.5f} {c[2]:.5f} 0 0 0</pose>'
                 f'<geometry>{_box(s)}</geometry></collision>')
    return _model(name, body)


def item_sdf(name, item_class, item):
    """The model origin is the centre of the item."""
    x, y, z = item['size']
    mass, inertia = item['mass'], _box_inertia(item['mass'], item['size'])
    e = 0.0004                                  # printed parts stand out this far
    if item_class == 'box_small':
        looks = [_visual('carton', (0, 0, 0), _box((x, y, z)), (0.72, 0.52, 0.32)),
                 _visual('tape', (0, 0, e), _box((x + e, 0.03, z)), (0.45, 0.28, 0.12))]
    elif item_class == 'box_medium':
        looks = [_visual('carton', (0, 0, 0), _box((x, y, z)), (0.92, 0.92, 0.90)),
                 _visual('label', (0.03, 0.02, e), _box((0.08, 0.06, z)), (0.10, 0.25, 0.70)),
                 _visual('stripe', (-0.065, 0, e), _box((0.015, y, z)), (0.85, 0.12, 0.10))]
    elif item_class == 'bottle_pack':
        # six bottles under a printed card; the card is the flat patch
        card, r = 0.004, min(x / 6, y / 4)
        h, looks, each = z - card, [], mass / 6
        inertia = [0.0, 0.0, 0.0]
        ixy, izz = each / 12 * (3 * r * r + h * h), each / 2 * r * r
        for i in range(6):
            px, py = (i % 3 - 1) * x / 3, (i // 3 - 0.5) * y / 2
            looks.append(_visual(
                f'bottle{i}', (px, py, -card / 2),
                f'<cylinder><radius>{r:.5f}</radius><length>{h:.5f}</length></cylinder>',
                (0.15, 0.55, 0.80)))
            for k, v in enumerate((ixy + each * py * py, ixy + each * px * px,
                                   izz + each * (px * px + py * py))):
                inertia[k] += v
        looks += [_visual('card', (0, 0, (z - card) / 2), _box((x, y, card)), (0.10, 0.62, 0.35)),
                  _visual('print', (0, 0, (z - card) / 2 + e), _box((x * 0.55, y * 0.45, card)),
                          (0.98, 0.90, 0.25))]
    elif item_class == 'pouch':
        looks = [_visual('bag', (0, 0, 0), _box((x * 0.86, y, z)), (0.55, 0.56, 0.60)),
                 _visual('seam', (0, 0, 0), _box((x, y * 0.94, z * 0.25)), (0.42, 0.43, 0.47)),
                 _visual('print', (0, 0, e), _box((x * 0.45, y * 0.5, z)), (0.90, 0.35, 0.10))]
    else:
        raise ValueError(f"unknown item class '{item_class}'")
    body = _inertial(mass, inertia) + ''.join(looks)
    body += (f'<collision name="body"><geometry>{_box((x, y, z))}</geometry><surface><friction><ode>'
             '<mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>')
    return _model(name, body)
