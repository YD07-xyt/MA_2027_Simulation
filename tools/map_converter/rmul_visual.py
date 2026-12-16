"""Triangulate all styled planar faces in the audited RMUL STEP for MuJoCo."""

import argparse
from collections import defaultdict

import mapbox_earcut
import numpy as np

from rmul2027 import FieldFaces, OUTPUT, SOURCE
from scene import visual_files


DEST = OUTPUT.parent
PREDEFINED = {'white': (1, 1, 1), 'green': (0, 1, 0), 'red': (1, 0, 0)}


def face_styles(cad):
    styles = {}
    reverse = set()
    for key, entity in cad.entities.items():
        if entity.startswith('ORIENTED_CLOSED_SHELL') and entity.endswith('.F.)'):
            # The interior shells are the voids inside the perimeter walls.
            reverse.update(cad.refs(cad.refs(key)[0]))
        if not entity.startswith('STYLED_ITEM'):
            continue
        style, item = cad.refs(key)
        if cad.entities[item].startswith('LINE'):
            continue
        while cad.refs(style):
            style = cad.refs(style)[0]
        if cad.entities[item].startswith('OPEN_SHELL'):
            # This export gives the wall cap inward normals and one shared style.
            reverse.update(cad.refs(item))
            styles.update(dict.fromkeys(cad.refs(item), style))
        else:
            styles[item] = style
    return styles, reverse


def rgb(entity):
    if entity.startswith('COLOUR_RGB'):
        return tuple(map(float, entity[:-1].split(',')[1:]))
    return PREDEFINED[entity.split("'")[1]]


def triangulate(cad, face, reverse):
    *bounds, plane = cad.refs(face)
    placement = cad.refs(plane)[0]
    direction = cad.entities[cad.refs(placement)[1]]
    x, y, z = map(float, direction.split('(')[-1].split(')')[0].split(','))
    normal = np.array([-x, -z, -y])
    if cad.entities[face].endswith('.F.)') != reverse:
        normal *= -1

    # Project onto the largest coordinate plane. Earcut expects the exterior first.
    rings = [cad.loop(bound) for bound in bounds]
    vertices = np.concatenate(rings)
    xy = np.delete(vertices, np.argmax(np.abs(normal)), axis=1)
    ends = np.cumsum([len(ring) for ring in rings], dtype=np.uint32)
    faces = mapbox_earcut.triangulate_float64(xy, ends).reshape(-1, 3)
    # Check the projected area, including cutouts, before writing the mesh.
    def area2(ring):
        a, b = ring.T
        return abs(a @ np.roll(b, 1) - b @ np.roll(a, 1))

    outer, *holes = [area2(ring) for ring in np.split(xy, ends[:-1])]
    a, b, c = xy[faces].transpose(1, 0, 2)
    area = np.linalg.det(np.stack([b-a, c-a], axis=1)).sum()
    if not np.isclose(area, outer - sum(holes), atol=1e-10, rtol=1e-6):
        raise ValueError(f'Triangulation area mismatch on STEP face #{face}')
    a, b, c = vertices[faces[0]]
    if np.dot(np.cross(b-a, c-a), normal) < 0:
        faces = faces[:, ::-1]
    return vertices, np.tile(normal, (len(vertices), 1)), faces


def join(parts):
    points, normals, faces = zip(*parts)
    offsets = np.cumsum([0] + [len(p) for p in points[:-1]])
    indices = np.concatenate([f + int(offset) for f, offset in zip(faces, offsets)])
    return np.concatenate(points), np.concatenate(normals), indices


def generate(cad):
    styles, reverse = face_styles(cad)
    groups = defaultdict(list)
    for face, entity in cad.entities.items():
        if entity.startswith('ADVANCED_FACE'):
            groups[styles[face]].append(triangulate(cad, face, face in reverse))

    return visual_files('RMUL2027', ((f'rmul_cad_{style}', rgb(cad.entities[style]), *join(parts))
                                     for style, parts in sorted(groups.items())))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='compare with the packaged visuals')
    args = parser.parse_args()
    files = generate(FieldFaces(SOURCE))
    if not args.check:
        DEST.mkdir(parents=True, exist_ok=True)
    for filename, content in files.items():
        path = DEST / filename
        if args.check:
            if path.read_bytes() != content:
                raise SystemExit(f'Packaged visual differs from CAD conversion: {path}')
        else:
            path.write_bytes(content)
    print(f'RMUL 2027: {len(files)-1} visual meshes, {DEST}')
