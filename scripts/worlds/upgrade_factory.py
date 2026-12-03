#!/usr/bin/env python3
"""Upgrade the existing four-zone factory with self-contained industrial geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
PARENT_SHA = '14afd312fd0c3f870eb5829357d349eccee3f273721fb382476627fea6632d48'
COLORS = {'steel': '.42 .47 .51 1', 'dark': '.10 .14 .18 1',
          'blue': '.10 .29 .48 1', 'orange': '.93 .42 .08 1',
          'wood': '.55 .35 .17 1', 'yellow': '.96 .74 .12 1',
          'green': '.17 .56 .35 1', 'white': '.82 .85 .85 1'}


def vector(values):
    return ' '.join(f'{x:.8g}' for x in values)


def part(link, name, center, size, color='steel', collision=True, cylinder=False, rpy=(0, 0, 0)):
    for tag in (('visual', 'collision') if collision else ('visual',)):
        e = ET.SubElement(link, tag, name='ind_' + name + '_' + tag)
        ET.SubElement(e, 'pose').text = vector((*center, *rpy))
        geometry = ET.SubElement(e, 'geometry')
        # Cylinders are visual detail. The explicit enclosing box is used by
        # both Gazebo physics and the complete-world collision reader.
        if cylinder and tag == 'visual':
            shape = ET.SubElement(geometry, 'cylinder')
            ET.SubElement(shape, 'radius').text = str(size[0] / 2)
            ET.SubElement(shape, 'length').text = str(size[2])
        else:
            ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = vector(size)
        if tag == 'visual':
            material = ET.SubElement(e, 'material')
            rgba = COLORS.get(color, color)
            ET.SubElement(material, 'ambient').text = rgba
            ET.SubElement(material, 'diffuse').text = rgba
            ET.SubElement(material, 'specular').text = '.15 .15 .15 1'


def new_model(world, name, xy):
    m = ET.SubElement(world, 'model', name='industrial_' + name)
    ET.SubElement(m, 'static').text = 'true'
    ET.SubElement(m, 'pose').text = vector((*xy, 0, 0, 0, 0))
    return ET.SubElement(m, 'link', name='structure')


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]


def transform(element):
    v = list(map(float, element.findtext('pose', '0 0 0 0 0 0').split()))
    return v[:3], rotation(v[3:])


def compose(a, b):
    ta, ra = a
    tb, rb = b
    return ([ta[i] + sum(ra[i][j]*tb[j] for j in range(3)) for i in range(3)],
            [[sum(ra[i][k]*rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)])


def collision_boxes(world):
    boxes = []
    for m in world.findall('model'):
        for link in m.findall('link'):
            base = compose(transform(m), transform(link))
            for c in link.findall('collision'):
                shape = c.find('geometry/box/size')
                if shape is None:
                    continue
                size = list(map(float, shape.text.split()))
                center, rot = compose(base, transform(c))
                boxes.append({'model': m.get('name'), 'part': c.get('name'), 'center': center,
                              'size': [sum(abs(rot[i][j])*size[j] for j in range(3)) for i in range(3)]})
    return boxes


def upgrade(path):
    tree = ET.parse(path)
    world = tree.getroot().find('world')
    if world is None or world.find("model[@name='CNC_A']") is None:
        raise ValueError('expected the existing four-zone factory')
    # XML edits only: no filesystem assets or previous reports are removed.
    for m in list(world.findall('model')):
        if m.get('name', '').startswith('industrial_'):
            world.remove(m)
        else:
            for link in m.findall('link'):
                for child in list(link):
                    if child.get('name', '').startswith('ind_'):
                        link.remove(child)
    for name in ('material_rack', 'pallet_jack', 'pallet_load'):
        link = world.find(f"model[@name='{name}']/link")
        for child in list(link):
            if child.tag in ('visual', 'collision'):
                link.remove(child)
        if name == 'material_rack':
            for x in (-1.87, 1.87):
                for y in (-.38, .38):
                    part(link, f'post_{x}_{y}', (x,y,1.30), (.10,.10,2.60), 'blue')
            for level in (.20, 1.35, 2.50):
                part(link, f'shelf_{level}', (0,0,level), (3.90,.88,.10), 'orange')
            for x in (-1.25, 0, 1.25):
                for z in (.61, 1.77):
                    part(link, f'crate_{x}_{z}', (x,0,z), (1.08,.74,.70), 'wood')
                    for dz in (-.23, .23):
                        part(link, f'crate_band_{x}_{z}_{dz}', (x,-.376,z+dz), (1.08,.012,.035), 'dark', False)
        elif name == 'pallet_jack':
            part(link, 'drive_unit', (-.30,0,.24), (.36,.48,.42), 'yellow')
            for y in (-.19, .19):
                part(link, f'fork_{y}', (.24,y,.075), (.92,.11,.09), 'yellow')
                part(link, f'roller_{y}', (.59,y,.055), (.10,.10,.09), 'dark')
            part(link, 'handle', (-.40,0,.66), (.065,.065,.56), 'dark')
            part(link, 'grip', (-.40,0,.94), (.08,.38,.06), 'dark')
        else:
            part(link, 'deck', (0,0,.13), (1.60,1.48,.12), 'wood')
            for x in (-.62, 0, .62):
                part(link, f'runner_{x}', (x,0,.055), (.16,1.44,.09), 'wood')
            for x in (-.38, .38):
                for y in (-.34, .34):
                    part(link, f'cargo_{x}_{y}', (x,y,.49), (.72,.64,.60), 'blue')
                    part(link, f'cargo_strap_{x}_{y}', (x,y,.795), (.05,.65,.012), 'white', False)
    for name in ('CNC_A', 'CNC_B'):
        link = world.find(f"model[@name='{name}']/link")
        for i in range(9):
            part(link, f'vent_{i}', (-1.15+i*.075,-1.116,.48), (.035,.012,.20), 'dark', False)
        for x in (-.06, 0, .06):
            part(link, f'button_{x}', (1.47+x,-.943,.96), (.035,.016,.035), 'green', False)
        part(link, 'operator_shelf', (1.48,-.90,.76), (.30,.55,.045), 'steel')
    cabinets = world.find("model[@name='electrical_cabinets']/link")
    for x in (-.65, 0, .65):
        for i in range(7):
            part(cabinets, f'vent_{x}_{i}', (x,-.334,.28+i*.045), (.39,.012,.018), 'dark', False)
        part(cabinets, f'handle_{x}', (x+.20,-.34,1.03), (.025,.025,.24), 'dark', False)
        part(cabinets, f'warning_{x}', (x,-.337,1.50), (.20,.012,.17), 'yellow', False)
    for name in ('quality_station', 'assembly_bench'):
        link = world.find(f"model[@name='{name}']/link")
        part(link, 'monitor_stand', (.43,.17,1.10), (.07,.07,.29), 'dark')
        part(link, 'monitor', (.43,.17,1.32), (.43,.08,.29), 'dark')
        part(link, 'monitor_display', (.43,.124,1.32), (.37,.01,.23), 'blue', False)
        for x in (-.35, -.05):
            part(link, f'fixture_{x}', (x,-.04,1.02), (.18,.25,.12), 'steel')
    link = new_model(world, 'roller_conveyor', (4.65,3.52))
    part(link, 'deck_envelope', (0,0,.83), (1.80,.65,.24), 'steel')
    for x in (-.73,.73):
        for y in (-.24,.24):
            part(link, f'leg_{x}_{y}', (x,y,.39), (.07,.07,.78), 'dark')
    for i in range(11):
        part(link, f'roller_{i}', (-.80+i*.16,0,.91), (.075,.075,.61), 'steel', False, True, (math.pi/2,0,0))
    part(link, 'inspection_part', (.2,0,1.04), (.30,.30,.20), 'blue')
    link = new_model(world, 'tool_cabinet', (-4.15,2.55))
    part(link, 'cabinet', (0,0,.69), (.60,.70,1.38), 'blue')
    for z in (.35,.65,.95,1.20):
        part(link, f'drawer_{z}', (0,-.356,z), (.51,.012,.17), 'steel', False)
    link = new_model(world, 'parts_trolley', (-8.85,2.40))
    part(link, 'body', (0,0,.47), (.70,.55,.72), 'green')
    part(link, 'worktop', (0,0,.86), (.76,.61,.06), 'steel')
    link = new_model(world, 'maintenance_cart', (-1.90,-3.15))
    part(link, 'body', (0,0,.46), (.60,.70,.78), 'orange')
    part(link, 'toolbox', (0,0,.94), (.50,.55,.18), 'dark')
    # Painted floor features carry no collision geometry.
    markings = world.find("model[@name='floor_markings']/link")
    for cx,cy in [(-7.4,2.85),(7.7,2.78),(4.65,3.04),(-5,-2.10)]:
        for j in range(9):
            part(markings, f'hazard_{cx}_{cy}_{j}', (cx-1+j*.25,cy,.008), (.12,.22,.004),
                 'yellow' if j%2==0 else 'dark', False)
    for cx,cy in [(-8.0,-.78),(-5.0,1.95),(5.0,1.95),(5.0,-2.10)]:
        for dx in (-.44,.44):
            part(markings, f'pad_x_{cx}_{cy}_{dx}', (cx+dx,cy,.008), (.035,.72,.004), 'green', False)
        for dy in (-.36,.36):
            part(markings, f'pad_y_{cx}_{cy}_{dy}', (cx,cy+dy,.008), (.90,.035,.004), 'green', False)
    ET.indent(tree, space='  ')
    tree.write(path, encoding='unicode', xml_declaration=True)
    return world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', type=Path, default=ROOT/'src/mm_bringup/worlds/s6_factory_inspection_v1.world')
    args = parser.parse_args()
    metadata_file = args.world.with_suffix('.json')
    metadata = json.loads(metadata_file.read_text())
    world = upgrade(args.world)
    digest = hashlib.sha256(args.world.read_bytes()).hexdigest()
    metadata.update(version='factory_inspection_v1.1_industrial', world_sha256=digest,
                    parent_world_sha256=PARENT_SHA, collision_boxes=collision_boxes(world),
                    external_mesh_dependencies=[], generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    geometry_scope='static four-zone industrial workshop; locally authored visible collision geometry; engineering dimensions, not a certified production layout')
    metadata['equipment'] = [e for e in metadata['equipment'] if not e['name'].startswith('industrial_')]
    for e in metadata['equipment']:
        if e['name'] in ('material_rack','pallet_jack','pallet_load'):
            e['kind'] = 'locally_authored_warehouse_assembly'
    for m in world.findall('model'):
        if m.get('name').startswith('industrial_'):
            metadata['equipment'].append({'name':m.get('name'), 'kind':'industrial_workstation', 'origin':transform(m)[0]})
    metadata_file.write_text(json.dumps(metadata, indent=2, ensure_ascii=False)+'\n')
    for name in ('patrol.yaml', 'goal_presets.yaml'):
        p = ROOT/'src/mm_bringup/config'/name
        text = p.read_text()
        import re
        text = re.sub(r'(?m)^world_sha256: [a-f0-9]{64}$', 'world_sha256: '+digest, text)
        p.write_text(text)
    source_file = args.world.parent/'SOURCE.json'
    source = json.loads(source_file.read_text())
    source['local_revision'] = {'version':metadata['version'], 'world_sha256':digest,
        'parent_world_sha256':PARENT_SHA, 'generator':'scripts/worlds/upgrade_factory.py',
        'asset_policy':'missing external warehouse visuals replaced with local composite primitives; original copy records retained'}
    source_file.write_text(json.dumps(source,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({'world_sha256':digest,'models':len(world.findall('model')),
                      'collision_boxes':len(metadata['collision_boxes']),'visuals':len(world.findall('.//visual'))}))


if __name__ == '__main__':
    main()
