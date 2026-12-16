"""Bake the supplied fixed-pose MA27 as a single rigid navigation model."""

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / '3rd/ma27赛季哨兵底盘装配'
OUTPUT = ROOT / 'src/ma_mujoco_sim/models/robots/ma27'
STL = np.dtype([('normal', '<f4', 3), ('xyz', '<f4', (3, 3)), ('attr', '<u2')])


def values(seq):
    return ' '.join(f'{v:.12g}' for v in seq)


def origin(node):
    pose = np.eye(4)
    tag = node.find('origin')
    if tag is not None:
        pose[:3, 3] = np.fromstring(tag.get('xyz', '0 0 0'), sep=' ')
        rpy = np.fromstring(tag.get('rpy', '0 0 0'), sep=' ')
        pose[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    return pose


def frames(robot):
    children = defaultdict(list)
    for joint in robot.findall('joint'):
        if joint.get('type') != 'fixed':
            raise ValueError('This snapshot requires a fully fixed URDF')
        children[joint.find('parent').get('link')].append(joint)
    # Same navigation datum as the previous chassis: 70 mm above the axle plane.
    poses = {'chassis': np.eye(4)}
    poses['chassis'][2, 3] = -.08995
    pending = ['chassis']
    while pending:
        parent = pending.pop()
        for joint in children[parent]:
            name = joint.find('child').get('link')
            if name in poses:
                raise ValueError('Repeated child in fixed assembly')
            poses[name] = poses[parent] @ origin(joint)
            pending.append(name)
    if set(poses) != {link.get('name') for link in robot.findall('link')}:
        raise ValueError('Disconnected assembly')
    return poses


def composite_inertia(robot, poses):
    parts = []
    for link in robot.findall('link'):
        node = link.find('inertial')
        mass = float(node.find('mass').get('value'))
        pose = poses[link.get('name')] @ origin(node)
        rot = pose[:3, :3]
        tensor = node.find('inertia')
        inertia = np.array([[float(tensor.get('i' + ''.join(sorted((a, b)))))
                             for a in 'xyz'] for b in 'xyz'])
        parts.append((mass, pose[:3, 3], rot @ inertia @ rot.T))
    total = sum(m for m, _, _ in parts)
    com = sum(m * p for m, p, _ in parts) / total
    full = np.zeros((3, 3))
    for mass, pos, inertia in parts:
        r = pos - com
        full += inertia + mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return total, com, full[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]


def mesh_bytes(triangles):
    # Index identical positions only. Preserve every original triangle, winding
    # and colour; let MuJoCo generate normals as it does for STL inputs.
    xyz = np.ascontiguousarray(triangles.reshape(-1, 3), dtype='<f4')
    _, first, indices = np.unique(xyz.view('V12').ravel(), return_index=True, return_inverse=True)
    return (struct.pack('<4i', len(first), 0, 0, len(triangles)) + xyz[first].tobytes()
            + indices.astype('<i4').tobytes())


def contact_hulls(triangles):
    # Partition whole triangles, never just vertices. Each convex region must
    # contain its assigned surfaces, including those crossing a cell boundary.
    cells = np.floor(triangles.mean(axis=1) / [.12, .12, .06]).astype(int)
    _, labels = np.unique(cells, axis=0, return_inverse=True)
    order = np.argsort(labels.ravel(), kind='stable')
    for group in np.split(order, np.flatnonzero(np.diff(labels.ravel()[order])) + 1):
        xyz = triangles[group].reshape(-1, 3).astype(float)
        # Fold planar boundary fragments into a thin solid for the contact solver.
        if np.linalg.matrix_rank(xyz - xyz[0], tol=1e-7) < 3:
            xyz = np.vstack([xyz + s * axis for axis in np.eye(3) for s in (-.00001, .00001)])
        yield xyz[ConvexHull(xyz).vertices]


def exclude_candidate(triangles):
    # The STL has no part names. Match one reviewed, connected island by its
    # complete ordered vertex stream, not by colour, face index or diameter.
    _, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = indices.reshape(-1, 3)
    edges = coo_matrix((np.ones(faces.size, dtype=bool),
                        (faces.ravel(), np.roll(faces, 1, axis=1).ravel())))
    _, labels = connected_components(edges, directed=False)
    island = labels[faces[:, 0]]
    matches = []
    for label in np.flatnonzero(np.bincount(island) == 1008):
        selected = island == label
        digest = hashlib.sha256(triangles[selected].astype('<f4').tobytes()).hexdigest()
        if digest == '5a2857aaab901491bf7e4edc9db6f24205a9e6fdbf9d68f067c37a6d5d8bdc7b':
            matches.append(selected)
    if len(matches) != 1:
        raise ValueError('Expected one reviewed CAD ring; recheck the source export')
    return triangles[~matches[0]]


def build(exclude_ring=False):
    urdf = SOURCE / 'urdf' / f'{SOURCE.name}.urdf'
    robot = ET.parse(urdf)
    poses = frames(robot)
    mass, com, full = composite_inertia(robot, poses)
    root = ET.Element('mujocoinclude')
    root.append(ET.Comment(' Fixed CAD snapshot generated by tools/robot_converter/ma27.py '))
    assets = ET.SubElement(root, 'asset')
    body = ET.SubElement(ET.SubElement(root, 'worldbody'), 'body', name='base_link', pos='1.25 6.75 0.135')
    ET.SubElement(body, 'freejoint')
    ET.SubElement(body, 'inertial', mass=str(mass), pos=values(com), fullinertia=values(full))
    ET.SubElement(body, 'include', file='robots/ma27/navigation_sites.xml')
    by_color = defaultdict(list)
    supports = set()
    sources = {urdf.name: hashlib.sha256(urdf.read_bytes()).hexdigest()}
    for link in robot.findall('link'):
        pose = poses[link.get('name')]
        visual, collision = link.find('visual'), link.find('collision')
        mesh = visual.find('geometry/mesh')
        if (len(link.findall('visual')) != 1 or len(link.findall('collision')) != 1 or
                mesh.attrib != collision.find('geometry/mesh').attrib or
                not np.array_equal(origin(visual), origin(collision))):
            raise ValueError('Expected identical visual and collision sources')
        path = SOURCE / 'meshes' / Path(mesh.get('filename')).name
        blob = path.read_bytes()
        sources[path.name] = hashlib.sha256(blob).hexdigest()
        count, = struct.unpack_from('<I', blob, 80)
        if len(blob) != 84 + count * STL.itemsize:
            raise ValueError(f'Invalid STL length: {path}')
        wheel = link.get('name').startswith('omni wheel')
        if wheel:
            x, y, z = pose[:3, 3]
            name = ('f' if x > 0 else 'r') + ('l' if y > 0 else 'r')
            supports.add(name)
            ET.SubElement(body, 'geom', {'name': name, 'class': 'support', 'pos': values((x, y, z))})
        if not count:
            if not wheel:
                raise ValueError(f'Unexpected empty STL: {path}')
            continue
        triangles = np.frombuffer(blob, STL, offset=84)['xyz']
        scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        transform = pose @ origin(visual)
        xyz = (triangles.reshape(-1, 3) * scale) @ transform[:3, :3].T + transform[:3, 3]
        if not np.isfinite(xyz).all():
            raise ValueError(f'Invalid coordinates: {path}')
        by_color[visual.find('material/color').get('rgba')].append(xyz.reshape(-1, 3, 3))
    if supports != {'fl', 'fr', 'rl', 'rr'}:
        raise ValueError('Expected one wheel per quadrant')

    files = {}
    reference = json.loads((OUTPUT / 'assembly.json').read_text()) if exclude_ring else None
    if exclude_ring and sources != reference['source_sha256']:
        raise ValueError('Original assembly source mismatch; verify the baseline first')
    surfaces = []
    removed = 0
    for i, (color, parts) in enumerate(by_color.items()):
        name = f'ma27_surface_{i}'
        filename = name + '.msh'
        surface = np.concatenate(parts)
        if exclude_ring and color == '1 1 1 1':
            filtered = exclude_candidate(surface)
            removed += len(surface) - len(filtered)
            surface = filtered
            filename = 'no_ring/' + filename
            name = 'ma27_no_ring'
        surfaces.append(surface)
        blob = mesh_bytes(surface)
        if exclude_ring and not filename.startswith('no_ring/'):
            if (OUTPUT / filename).read_bytes() != blob:
                raise ValueError(f'Packaged baseline differs: {filename}')
        else:
            files[filename] = blob
        ET.SubElement(assets, 'mesh', name=name, file=f'robots/ma27/{filename}', inertia='shell')
        ET.SubElement(body, 'geom', {'class': 'visual', 'type': 'mesh', 'mesh': name, 'rgba': color})
    triangles = np.concatenate(surfaces)
    for i, hull in enumerate(contact_hulls(triangles)):
        name = f'ma27_contact_{i}'
        ET.SubElement(assets, 'mesh', name=name, vertex=values(hull.ravel()))
        ET.SubElement(body, 'geom', {'class': 'clearance', 'name': name, 'type': 'mesh', 'mesh': name})
    ET.indent(root)
    prefix = 'no_ring/' if exclude_ring else ''
    files[prefix + 'assembly.xml'] = ET.tostring(root) + b'\n'
    report = dict(source_sha256=sources, fixed_joints=len(poses)-1,
                  nonempty_meshes=sum(map(len, by_color.values())), triangles=len(triangles),
                  bounds_m=[triangles.min((0, 1)).tolist(), triangles.max((0, 1)).tolist()],
                  mass_kg=mass, com_m=com.tolist(), fullinertia_kg_m2=full.tolist(),
                  sha256={k: hashlib.sha256(v).hexdigest() for k, v in files.items()})
    if exclude_ring:
        if removed != 1008 or len(triangles) + removed != reference['triangles']:
            raise ValueError('Unexpected change in assembly face count')
        report.update(excluded_candidate_faces=removed, baseline_sha256=reference['sha256'])
    files[prefix + 'assembly.json'] = (json.dumps(report, indent=2, ensure_ascii=False) + '\n').encode()
    return files


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Compare packaged assets with the source export')
    parser.add_argument('--exclude-cad-ring', action='store_true', help='Build an isolated B variant in no_ring/')
    args = parser.parse_args()
    files = build(args.exclude_cad_ring)
    for filename, blob in files.items():
        path = OUTPUT / filename
        if args.check:
            if not path.is_file() or path.read_bytes() != blob:
                raise SystemExit(f'Source conversion differs: {path}')
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(blob)
    report = json.loads(files['no_ring/assembly.json' if args.exclude_cad_ring else 'assembly.json'])
    print(f"MA27: {report['triangles']} triangles, {report['nonempty_meshes']} nonempty meshes, "
          f"{report['mass_kg']:.5f} kg (URDF)")
