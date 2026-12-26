"""Build six articulated MA27s sharing a single set of meshes and materials."""
from copy import deepcopy
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

MODELS = Path(__file__).resolve().parents[1] / 'models'
MOVING = MODELS / 'robots/ma27/moving'


def generate(world, output):
    root = ET.parse(MODELS / f'{world}_sentry.xml').getroot()
    root.set('model', f'{world} MA27 3v3')
    root.remove(root.find("include[@file='robots/ma27/moving/assembly.xml']"))
    # Assign spawns by identity on reset, without the single-robot keyframe.
    for keyframe in root.findall('keyframe'):
        root.remove(keyframe)
    robot = ET.parse(MOVING / 'assembly.xml').getroot()
    base = robot.find('worldbody/body')
    wheels = base.find('include')
    offset = list(base).index(wheels)
    base.remove(wheels)
    for i, child in enumerate(ET.parse(MODELS / wheels.get('file')).getroot()):
        base.insert(offset + i, child)
    for section in ('default', 'asset'):
        root.append(robot.find(section))
    bodies = ET.SubElement(root, 'worldbody')
    equality = ET.SubElement(root, 'equality')
    for slot in range(6):
        prefix = f'peer{slot}_' if slot else ''
        body = deepcopy(base)
        body.set('pos', f'{1.25 + slot} 6.75 1.0')
        bit = 1 << (slot + 1)
        for element in body.iter():
            if 'name' in element.attrib:
                element.set('name', prefix + element.get('name'))
            if element.tag == 'geom' and element.get('class') in ('support', 'envelope'):
                # Map uses bit 0. Exclude only this robot's own proxies.
                element.set('contype', str(bit))
                element.set('conaffinity', str(127 ^ bit))
        bodies.append(body)
        for constraint in robot.find('equality'):
            joint = deepcopy(constraint)
            for key in ('joint1', 'joint2'):
                joint.set(key, prefix + joint.get(key))
            equality.append(joint)
    # Slot zero drives the only navigation sensor stream.
    root.append(robot.find('sensor'))
    ET.indent(root)
    ET.ElementTree(root).write(output / f'{world}_3v3.xml', encoding='utf-8')


if __name__ == '__main__':
    for match in ('RMUL2027', 'RMUC2027'):
        generate(match, Path(sys.argv[1]))
