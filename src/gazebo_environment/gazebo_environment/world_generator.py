"""Generate the Gazebo Harmonic lab world (SDF 1.9) from a YAML layout.

Usage: generate_world --layout config/world/lab_layout.yaml --out worlds/lab_world.sdf

Layout keys (see config/world/lab_layout.yaml):
  world: {name, room: {size_x, size_y, wall_height, wall_thickness}}
  robot_start: {x, y, yaw}
  colors: {name: [r, g, b]}
  walls:      [{name, from: [x, y], to: [x, y]}]
  furniture:  [{name, type: table|shelf|placement_area, x, y, yaw, ...}]
  obstacles:  [{name, type: box|cylinder, x, y, yaw, size|radius+height, static, mass, moving}]
  objects:    [{name, type: bottle|box|cylinder, color, surface: <furniture>, level, dx, dy, yaw}]
Objects are placed on a furniture surface: (dx, dy) is the offset from the surface centre in
the furniture frame, and z comes from the surface height. All geometry, mass and friction is physical.
"""
import argparse
import math
import sys

import yaml

OBJECT_SPECS = {
    # Dimensions sized for the gripper (fingers close to a 0.044 m gap, open to 0.144 m).
    'bottle': {'radius': 0.033, 'height': 0.20, 'neck_radius': 0.014, 'neck_height': 0.05,
               'mass': 0.25},
    'box': {'size': [0.06, 0.06, 0.10], 'mass': 0.15},
    'cylinder': {'radius': 0.03, 'height': 0.12, 'mass': 0.15},
}
FURNITURE_DEFAULTS = {
    'table': {'length': 1.2, 'width': 0.6, 'height': 0.40, 'top': 0.04, 'leg': 0.05,
              'color': 'wood'},
    'placement_area': {'length': 0.8, 'width': 0.6, 'height': 0.40, 'top': 0.04, 'leg': 0.05,
                       'color': 'yellow'},
    'shelf': {'length': 0.9, 'width': 0.40, 'levels': [0.40, 0.80], 'board': 0.03,
              'side': 0.03, 'total_height': 1.2, 'color': 'grey'},
}
OBJECT_FRICTION = 1.0


class LayoutError(ValueError):
    pass


def _f(v):
    return f'{v:.4f}'.rstrip('0').rstrip('.') if isinstance(v, float) else str(v)


def _pose(x=0.0, y=0.0, z=0.0, r=0.0, p=0.0, yaw=0.0):
    return f'<pose>{" ".join(_f(float(v)) for v in (x, y, z, r, p, yaw))}</pose>'


def _material(rgb):
    c = ' '.join(_f(float(v)) for v in rgb)
    return (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def _box_inertia(m, sx, sy, sz):
    return (m * (sy**2 + sz**2) / 12, m * (sx**2 + sz**2) / 12, m * (sx**2 + sy**2) / 12)


def _cyl_inertia(m, r, h):
    i = m * (3 * r**2 + h**2) / 12
    return (i, i, m * r**2 / 2)


def _inertial(m, ixyz, z=0.0):
    ixx, iyy, izz = ixyz
    return (f'<inertial>{_pose(z=z)}<mass>{_f(float(m))}</mass><inertia>'
            f'<ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _geom(kind, dims):
    if kind == 'box':
        return f'<geometry><box><size>{" ".join(_f(float(d)) for d in dims)}</size></box></geometry>'
    r, h = dims
    return (f'<geometry><cylinder><radius>{_f(float(r))}</radius>'
            f'<length>{_f(float(h))}</length></cylinder></geometry>')


def _part(name, kind, dims, pose, rgb, mu=None):
    """A visual + collision pair with the same geometry."""
    surface = ''
    if mu is not None:
        surface = (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>'
                   f'</surface>')
    g = _geom(kind, dims)
    return (f'<collision name="{name}_col">{pose}{g}{surface}</collision>'
            f'<visual name="{name}_vis">{pose}{g}{_material(rgb)}</visual>')


def _static_model(name, x, y, yaw, body):
    return (f'<model name="{name}"><static>true</static>{_pose(x, y, 0, 0, 0, yaw)}'
            f'<link name="link">{body}</link></model>')


def _color(colors, key):
    if key not in colors:
        raise LayoutError(f'unknown colour "{key}" (known: {sorted(colors)})')
    return colors[key]


# ---------------------------------------------------------------- furniture
def furniture_surfaces(item):
    """Return [(height_of_surface_top, length, width)] for each placeable surface."""
    d = {**FURNITURE_DEFAULTS[item['type']], **item}
    if item['type'] in ('table', 'placement_area'):
        return [(d['height'], d['length'], d['width'])]
    return [(lv + d['board'] / 2, d['length'] - 2 * d['side'], d['width']) for lv in d['levels']]


def _table(item, colors):
    d = {**FURNITURE_DEFAULTS[item['type']], **item}
    L, W, H, t, leg = d['length'], d['width'], d['height'], d['top'], d['leg']
    rgb = _color(colors, d['color'])
    body = _part('top', 'box', [L, W, t], _pose(z=H - t / 2), rgb, mu=0.8)
    legrgb = _color(colors, 'metal')
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        body += _part(f'leg{i}', 'box', [leg, leg, H - t],
                      _pose(sx * (L / 2 - leg), sy * (W / 2 - leg), (H - t) / 2), legrgb)
    return _static_model(item['name'], item['x'], item['y'], item.get('yaw', 0.0), body)


def _shelf(item, colors):
    d = {**FURNITURE_DEFAULTS['shelf'], **item}
    L, W, b, s, Ht = d['length'], d['width'], d['board'], d['side'], d['total_height']
    rgb = _color(colors, d['color'])
    body = ''
    for i, lv in enumerate(d['levels']):
        body += _part(f'board{i}', 'box', [L, W, b], _pose(z=lv), rgb, mu=0.8)
    body += _part('top', 'box', [L, W, b], _pose(z=Ht - b / 2), rgb)
    body += _part('side_l', 'box', [s, W, Ht], _pose(L / 2 - s / 2, 0, Ht / 2), rgb)
    body += _part('side_r', 'box', [s, W, Ht], _pose(-L / 2 + s / 2, 0, Ht / 2), rgb)
    # back panel on the -y side of the shelf frame; the robot faces it from +y
    body += _part('back', 'box', [L, s, Ht], _pose(0, -W / 2 + s / 2, Ht / 2), rgb)
    return _static_model(item['name'], item['x'], item['y'], item.get('yaw', 0.0), body)


# ---------------------------------------------------------------- obstacles / walls
def _wall(w, H, T, rgb):
    (x0, y0), (x1, y1) = w['from'], w['to']
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 1e-6:
        raise LayoutError(f'wall {w["name"]} has zero length')
    body = _part('wall', 'box', [length + T, T, H], _pose(z=H / 2), [0.85, 0.85, 0.82])
    return _static_model(w['name'], (x0 + x1) / 2, (y0 + y1) / 2,
                         math.atan2(y1 - y0, x1 - x0), body)


def _obstacle(o, colors):
    rgb = _color(colors, o.get('color', 'orange'))
    static = bool(o.get('static', True))
    if o['type'] == 'box':
        sx, sy, sz = o['size']
        geo = ('box', [sx, sy, sz])
        inertia = _box_inertia(o.get('mass', 20.0), sx, sy, sz)
        h = sz
    elif o['type'] == 'cylinder':
        geo = ('cylinder', [o['radius'], o['height']])
        inertia = _cyl_inertia(o.get('mass', 20.0), o['radius'], o['height'])
        h = o['height']
    else:
        raise LayoutError(f'obstacle {o["name"]}: unknown type {o["type"]}')
    body = _part('body', *geo, _pose(z=h / 2), rgb, mu=0.6)
    if not static:
        body = _inertial(o.get('mass', 20.0), inertia, z=h / 2) + body
    plugin = ''
    if o.get('moving') and not static:
        # moving obstacle: driven by gz.msgs.Twist on /model/<name>/cmd_vel (tests / scenarios)
        plugin = ('<plugin filename="gz-sim-velocity-control-system" '
                  'name="gz::sim::systems::VelocityControl"/>')
    return (f'<model name="{o["name"]}"><static>{"true" if static else "false"}</static>'
            f'{_pose(o["x"], o["y"], 0, 0, 0, o.get("yaw", 0.0))}'
            f'<link name="link">{body}</link>{plugin}</model>')


# ---------------------------------------------------------------- graspable objects
def _object(o, colors, furniture):
    if o['type'] not in OBJECT_SPECS:
        raise LayoutError(f'object {o["name"]}: unknown type {o["type"]}')
    spec = OBJECT_SPECS[o['type']]
    rgb = _color(colors, o['color'])
    host = furniture.get(o['surface'])
    if host is None:
        raise LayoutError(f'object {o["name"]}: unknown surface "{o["surface"]}"')
    surfaces = furniture_surfaces(host)
    level = o.get('level', 0)
    if not 0 <= level < len(surfaces):
        raise LayoutError(f'object {o["name"]}: {o["surface"]} has no level {level}')
    z0, sl, sw = surfaces[level]
    dx, dy = o.get('dx', 0.0), o.get('dy', 0.0)
    if abs(dx) > sl / 2 - 0.05 or abs(dy) > sw / 2 - 0.05:
        raise LayoutError(f'object {o["name"]}: offset ({dx}, {dy}) is off the {o["surface"]} surface')
    hy = host.get('yaw', 0.0)
    x = host['x'] + dx * math.cos(hy) - dy * math.sin(hy)
    y = host['y'] + dx * math.sin(hy) + dy * math.cos(hy)
    m = spec['mass']
    mu = OBJECT_FRICTION
    if o['type'] == 'bottle':
        r, h, nr, nh = spec['radius'], spec['height'], spec['neck_radius'], spec['neck_height']
        body = _inertial(m, _cyl_inertia(m, r, h + nh), z=(h + nh) / 2)
        body += _part('body', 'cylinder', [r, h], _pose(z=h / 2), rgb, mu=mu)
        body += _part('neck', 'cylinder', [nr, nh], _pose(z=h + nh / 2), rgb, mu=mu)
    elif o['type'] == 'box':
        sx, sy, sz = spec['size']
        body = _inertial(m, _box_inertia(m, sx, sy, sz), z=sz / 2)
        body += _part('body', 'box', [sx, sy, sz], _pose(z=sz / 2), rgb, mu=mu)
    else:
        r, h = spec['radius'], spec['height']
        body = _inertial(m, _cyl_inertia(m, r, h), z=h / 2)
        body += _part('body', 'cylinder', [r, h], _pose(z=h / 2), rgb, mu=mu)
    # 2 mm clearance; the object settles under gravity at start-up
    return (f'<model name="{o["name"]}">{_pose(x, y, z0 + 0.002, 0, 0, o.get("yaw", 0.0))}'
            f'<link name="link">{body}</link></model>')


# ---------------------------------------------------------------- world
WORLD_HEADER = """<?xml version="1.0"?>
<!-- GENERATED by gazebo_environment/world_generator.py from {layout}. Do not edit by hand. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>{gx} {gy}</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="vis"><geometry><plane><normal>0 0 1</normal><size>{gx} {gy}</size></plane></geometry>
          <material><ambient>0.55 0.55 0.52 1</ambient><diffuse>0.55 0.55 0.52 1</diffuse></material></visual>
      </link>
    </model>
"""


def load_layout(path):
    with open(path) as fh:
        layout = yaml.safe_load(fh)
    validate_layout(layout)
    return layout


def validate_layout(layout):
    for key in ('world', 'robot_start', 'colors'):
        if key not in layout:
            raise LayoutError(f'layout is missing "{key}"')
    names = []
    for sec in ('walls', 'furniture', 'obstacles', 'objects'):
        for item in layout.get(sec, []) or []:
            if 'name' not in item:
                raise LayoutError(f'an entry in {sec} has no name')
            names.append(item['name'])
    dup = {n for n in names if names.count(n) > 1}
    if dup:
        raise LayoutError(f'duplicate model names: {sorted(dup)}')
    for f in layout.get('furniture', []) or []:
        if f['type'] not in FURNITURE_DEFAULTS:
            raise LayoutError(f'furniture {f["name"]}: unknown type {f["type"]}')


def generate(layout, layout_name='layout.yaml'):
    w = layout['world']
    room = w['room']
    colors = layout['colors']
    H, T = room.get('wall_height', 2.0), room.get('wall_thickness', 0.1)
    parts = [WORLD_HEADER.format(layout=layout_name, name=w['name'],
                                 gx=room['size_x'] + 4, gy=room['size_y'] + 4)]
    hx, hy = room['size_x'] / 2, room['size_y'] / 2
    outer = [{'name': 'wall_north', 'from': [-hx, hy], 'to': [hx, hy]},
             {'name': 'wall_south', 'from': [-hx, -hy], 'to': [hx, -hy]},
             {'name': 'wall_east', 'from': [hx, -hy], 'to': [hx, hy]},
             {'name': 'wall_west', 'from': [-hx, -hy], 'to': [-hx, hy]}]
    for wall in outer + (layout.get('walls') or []):
        parts.append('    ' + _wall(wall, H, T, None) + '\n')
    furniture = {}
    for f in layout.get('furniture') or []:
        furniture[f['name']] = f
        parts.append('    ' + (_shelf(f, colors) if f['type'] == 'shelf' else _table(f, colors)) + '\n')
    for o in layout.get('obstacles') or []:
        parts.append('    ' + _obstacle(o, colors) + '\n')
    for o in layout.get('objects') or []:
        parts.append('    ' + _object(o, colors, furniture) + '\n')
    parts.append('  </world>\n</sdf>\n')
    return ''.join(parts)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--layout', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    try:
        layout = load_layout(args.layout)
        sdf = generate(layout, layout_name=args.layout)
    except (LayoutError, KeyError) as e:
        print(f'world_generator: invalid layout: {e}', file=sys.stderr)
        return 1
    with open(args.out, 'w') as fh:
        fh.write(sdf)
    n = len(layout.get('objects') or [])
    print(f'world_generator: wrote {args.out} ({n} objects)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
