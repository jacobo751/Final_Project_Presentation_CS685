import argparse
import re
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path


def extract_objects(xml_file):
    root = ET.parse(xml_file).getroot()
    meshes = {m.get('name'): m.get('file', '')
              for m in root.findall('asset/mesh')}
    objects = []
    used_names = set()

    for body in root.findall('worldbody/body'):
        body_name = body.get('name', '')
        if not body_name:
            continue
        name = body_name.lower()
        joints = list(body.iter('joint'))
        free = (body.find('freejoint') is not None or
                any(j.get('type') == 'free' for j in body.findall('joint')))
        if free:
            kind = 'item'
            categories = set()
            for geom in body.iter('geom'):
                path = meshes.get(geom.get('mesh'), '')
                match = re.search(r'/objects/objaverse/([^/]+)/', path)
                if match:
                    categories.add(match.group(1))
            if len(categories) == 1:
                name = categories.pop()
                name = {'jam': 'jam_jar'}.get(name, name)
        elif any('doorhinge' in j.get('name', '').lower() or
                 'microjoint' in j.get('name', '').lower() or
                 (j.get('type') == 'slide' and 'slidejoint' in j.get('name', '').lower())
                 for j in joints):
            kind = 'container'
            name = re.sub(r'_group(?=_|$)', '', name)
            name = re.sub(r'_main$', '', name)
            name = re.sub(r'^cab_', 'cabinet_', name)
            if any(j.get('type') == 'slide' for j in joints):
                name = 'drawer_' + name
            elif not name.startswith(('cabinet_', 'microwave')):
                name = 'cabinet_' + name
        elif name.startswith(('counter_', 'shelves_', 'apt_coffee_table', 'apt_bookshelf')):
            kind = 'surface'
            name = re.sub(r'_group_main$', '', name)
            name = re.sub(r'^apt_', '', name)
        else:
            continue

        name = re.sub(r'[^a-z0-9_-]', '_', name.lower())
        if not name[0].isalpha():
            name = 'object_' + name
        base = name
        index = 2
        while name in used_names:
            name = f'{base}_{index}'
            index += 1
        used_names.add(name)
        objects.append({'name': name, 'type': kind,
                        'body': body_name,
                        'position': tuple(map(float, body.get('pos', '0 0 0').split()))})
    return objects


def generate_test_problem(objects, output_file='problem_test.pddl'):
    output = Path(output_file)
    if output.name != 'problem_test.pddl' or output.is_symlink():
        raise ValueError('Output must be a separate problem_test.pddl file')
    lines = ['; XML inventory for NLP testing only',
             '(define (problem xml-test)',
             '    (:domain any-task)',
             '    (:objects']
    for kind in ('item', 'surface', 'container'):
        for obj in objects:
            if obj['type'] == kind:
                lines.append(f"        {obj['name']} - {kind}")
    lines.extend(['    )', '    (:init)', '    (:goal (and))', ')'])
    output.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Extract test object inventory from MuJoCo XML')
    parser.add_argument('xml_file')
    parser.add_argument('--generate-pddl', action='store_true',
                        help='Write problem_test.pddl in the current directory')
    args = parser.parse_args()
    objects = extract_objects(args.xml_file)
    for kind in ('item', 'surface', 'container'):
        print(f'\n{kind.upper()}S')
        for obj in objects:
            if obj['type'] == kind:
                print(f"  {obj['name']:<40} {obj['body']}")
    print('\nCounts:', dict(Counter(obj['type'] for obj in objects)))
    print('Total:', len(objects))

    if args.generate_pddl:
        output = generate_test_problem(objects)
        print(f'Generated: {output.resolve()}')
