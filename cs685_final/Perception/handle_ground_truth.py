#!/usr/bin/env python3
"""Handle poses straight from the MuJoCo scene XML (no ROS, no camera).

Use it for three things:
  1. See where every drawer / door handle is (map frame, assuming the MuJoCo
     world frame is the ROS `map` frame; check with --offset if it is not).
  2. Get a robot standing pose in front of each handle, so Nav2 can drive there.
  3. Check the camera detector: its /handles/json output should land within a
     few centimetres of the rows printed here.

This is simulator ground truth, not perception: it cannot see a scene that
differs from the XML (for the unknown environment, rely on handle_detector.py).

    python3 handle_ground_truth.py                      # table of lower handles
    python3 handle_ground_truth.py --all                # include upper cabinets
    python3 handle_ground_truth.py --yaml kitchen_handles.yaml
"""

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_XML = HERE.parents[1] / 'SpaCy to PDDL' / 'large_house.xml'


# ---------------------------------------------------------------- quaternions (w, x, y, z)
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qrot(q, v):
    """Rotate vector v by unit quaternion q."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


def vec(text, n, default):
    return tuple(float(t) for t in text.split()) if text else default


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def unit(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return tuple(c / n for c in v)


# ---------------------------------------------------------------- XML walk
def container_names(xml_file):
    """top-level body name -> PDDL object name (same naming as xml_to_pddl.py)."""
    sys.path.insert(0, str(HERE.parents[1] / 'SpaCy to PDDL'))
    try:
        from xml_to_pddl import extract_objects
        return {o['body']: o['name'] for o in extract_objects(xml_file)}
    except Exception as exc:  # naming is a convenience, not a requirement
        print(f'(could not import xml_to_pddl naming: {exc})', file=sys.stderr)
        return {}


def walk(body, pos, quat, chain, joints, found):
    """Depth-first walk; collects every body called *_handle_main."""
    name = body.get('name', '')
    here_joints = [j for j in body.findall('joint')]
    joints = joints + [(j, pos, quat) for j in here_joints]
    if name.endswith('_handle_main'):
        found.append((body, pos, quat, chain + [name], joints))
        return
    for child in body.findall('body'):
        c_pos = add(pos, qrot(quat, vec(child.get('pos'), 3, (0.0, 0.0, 0.0))))
        c_quat = qmul(quat, vec(child.get('quat'), 4, (1.0, 0.0, 0.0, 0.0)))
        walk(child, c_pos, c_quat, chain + [name], joints, found)


def describe_handle(body, pos, quat, chain, joints, top_quat, names, standoff):
    bar = next((g for g in body.findall('geom')
                if g.get('name', '').endswith('_handle_handle')), None)
    if bar is None:
        return None
    gpos = add(pos, qrot(quat, vec(bar.get('pos'), 3, (0.0, 0.0, 0.0))))
    gquat = qmul(quat, vec(bar.get('quat'), 4, (1.0, 0.0, 0.0, 0.0)))
    size = vec(bar.get('size'), 3, (0.01, 0.01, 0.01))
    long_i = max(range(3), key=lambda i: size[i])
    local_axis = [0.0, 0.0, 0.0]
    local_axis[long_i] = 1.0
    axis = unit(qrot(gquat, tuple(local_axis)))
    horizontal = abs(axis[2]) < 0.5

    # Cabinet fronts face local -y of the top-level body.
    normal = unit(qrot(top_quat, (0.0, -1.0, 0.0)))

    kind, hinge, open_sign, travel = 'unknown', None, None, None
    for joint, jpos, jquat in joints:
        jname = joint.get('name', '')
        if joint.get('type') == 'slide':
            kind = 'drawer'
            rng = vec(joint.get('range'), 2, (-0.6, 0.0))
            travel = rng[1] - rng[0]
        elif 'microjoint' in jname:
            kind = 'microwave'
        elif 'doorhinge' in jname:
            kind = 'door'
            hpos = add(jpos, qrot(jquat, vec(joint.get('pos'), 3, (0.0, 0.0, 0.0))))
            hinge = [round(c, 3) for c in hpos]
            rng = vec(joint.get('range'), 2, (0.0, 3.0))
            open_sign = -1 if rng[1] <= 0 else 1
            travel = max(abs(rng[0]), abs(rng[1]))   # radians

    top = chain[0]
    pddl = names.get(top, top)
    side = ''
    if '_left_door_' in body.get('name', ''):
        side = 'left'
    elif '_right_door_' in body.get('name', ''):
        side = 'right'
    stand = (gpos[0] + normal[0] * standoff, gpos[1] + normal[1] * standoff)
    # Stretch's arm extends along base_link -y (to its right), so the robot
    # faces 90 degrees away from the direction it must reach.
    yaw = math.atan2(-normal[1], -normal[0]) + math.pi / 2
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    return {
        'container': pddl,
        'body': top,
        'handle_body': body.get('name'),
        'kind': kind,
        'side': side,
        'bar_orientation': 'horizontal' if horizontal else 'vertical',
        'position': [round(c, 3) for c in gpos],
        'bar_axis': [round(c, 3) for c in axis],
        'normal': [round(c, 3) for c in normal],
        'bar_length_m': round(2 * size[long_i], 3),
        'hinge_world': hinge,
        'door_open_sign': open_sign,
        'travel': round(travel, 3) if travel is not None else None,
        'robot_standoff_pose': {'x': round(stand[0], 3), 'y': round(stand[1], 3),
                                'yaw': round(yaw, 3)},
    }


def load_handles(xml_file, standoff=0.70, offset=(0.0, 0.0, 0.0)):
    root = ET.parse(xml_file).getroot()
    names = container_names(xml_file)
    found = []
    for top in root.findall('worldbody/body'):
        pos = vec(top.get('pos'), 3, (0.0, 0.0, 0.0))
        quat = vec(top.get('quat'), 4, (1.0, 0.0, 0.0, 0.0))
        walk(top, pos, quat, [], [], found)
    # walk() records the chain starting at the top body; recover its quaternion.
    tops = {b.get('name'): vec(b.get('quat'), 4, (1.0, 0.0, 0.0, 0.0))
            for b in root.findall('worldbody/body')}
    handles = []
    for body, pos, quat, chain, joints in found:
        item = describe_handle(body, pos, quat, chain, joints, tops[chain[0]], names, standoff)
        if item is None:
            continue
        item['position'] = [round(item['position'][i] + offset[i], 3) for i in range(3)]
        p = item['robot_standoff_pose']
        p['x'] = round(p['x'] + offset[0], 3)
        p['y'] = round(p['y'] + offset[1], 3)
        handles.append(item)
    handles.sort(key=lambda h: (h['position'][2], h['position'][0], h['position'][1]))
    return handles


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('xml', nargs='?', default=str(DEFAULT_XML))
    ap.add_argument('--all', action='store_true', help='include handles above --max-z')
    ap.add_argument('--max-z', type=float, default=0.90,
                    help='"lower cabinet" cut-off: handle height in metres (counter top is ~0.92)')
    ap.add_argument('--standoff', type=float, default=0.70,
                    help='distance from base_link to the cabinet front when working')
    ap.add_argument('--offset', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    metavar=('DX', 'DY', 'DZ'), help='MuJoCo world -> map offset, if any')
    ap.add_argument('--yaml', help='write the result to this YAML file')
    ap.add_argument('--json', action='store_true', help='print JSON instead of a table')
    args = ap.parse_args()

    handles = load_handles(args.xml, args.standoff, tuple(args.offset))
    if not args.all:
        handles = [h for h in handles if h['position'][2] <= args.max_z]

    if args.yaml:
        import yaml
        Path(args.yaml).write_text(yaml.safe_dump({'handles': handles}, sort_keys=False))
        print(f'wrote {len(handles)} handles to {args.yaml}')
    if args.json:
        print(json.dumps(handles, indent=2))
    else:
        print(f'{"container":<34}{"kind":<8}{"bar":<11}{"x":>7}{"y":>8}{"z":>7}   robot stands at (x, y, yaw)')
        for h in handles:
            p, s = h['position'], h['robot_standoff_pose']
            label = h['container'] + (f' [{h["side"]}]' if h['side'] else '')
            print(f'{label:<34}{h["kind"]:<8}{h["bar_orientation"]:<11}'
                  f'{p[0]:7.2f}{p[1]:8.2f}{p[2]:7.2f}   ({s["x"]:.2f}, {s["y"]:.2f}, {s["yaw"]:+.2f})')
        print(f'\n{len(handles)} handle(s)')


if __name__ == '__main__':
    main()
