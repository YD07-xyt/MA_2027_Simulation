"""Rebuild local-frame MA27 MSH assets from the original SolidWorks export ZIP."""
import argparse
import hashlib
from pathlib import Path
import struct
import zipfile


DEST = Path(__file__).resolve().parents[2] / 'src/ma_mujoco_sim/models/robots/ma27/moving'
LINKS = ('chassis', 'yaw1', 'yaw2', 'p1-1', 'p1-2', 'p1-2-1', 'p1-2-2', 'p1-3', 'p2')


def triangles(blob):
    count, = struct.unpack_from('<I', blob, 80)
    if not count or len(blob) != 84 + count * 50:
        raise ValueError('Missing or incomplete binary STL')
    for start in range(96, len(blob), 50):
        yield blob[start:start + 36]


def mesh(tris):
    index = {}
    faces = bytearray()
    for tri in tris:
        for start in (0, 12, 24):
            xyz = tri[start:start + 12]
            faces.extend(struct.pack('<i', index.setdefault(xyz, len(index))))
    return struct.pack('<4i', len(index), 0, 0, len(faces)//12) + b''.join(index) + faces


def moving_parts(name, blob):
    # The triangle ranges identify complete connected components of this export.
    # Reject other revisions instead of cutting arbitrary faces in new CAD.
    expected = {
        'yaw1': '39d9f5f57bb1e73788967153fd6112413654a32a000ae1c51fe3e301dce9b27e',
        'p2': 'c4fdae20f004dcc4e4480298ca50f03794c75cb21b69ba35c05f473e79774f01',
    }
    if name not in expected:
        return {name: mesh(triangles(blob))}
    if hashlib.sha256(blob).hexdigest() != expected[name]:
        raise ValueError(f'Review component ranges for changed {name}.STL')
    tris = list(triangles(blob))
    if name == 'yaw1':
        # Same 1008-face reference ring as the fixed no_ring assembly.
        # Keep the dome and housing at their original coordinates for ray tracing.
        return {
            name: mesh(tris[:18762] + tris[19770:81976] + tris[84818:94628] + tris[116651:]),
            'mid360_dome': mesh(tris[81976:84818]),
            'mid360_housing': mesh(tris[94628:116651]),
        }
    # Original tube has only two end planes. Move the distal plane by 340 mm
    # along local -Y; retain the mating face, diameter and closed end cap.
    for i in range(54460, 54508):
        points = list(struct.unpack('<9f', tris[i]))
        for j in (1, 4, 7):
            if points[j] > .5:
                points[j] -= .340
        tris[i] = struct.pack('<9f', *points)
    return {name: mesh(tris)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('archive', type=Path)
    args = parser.parse_args()
    with zipfile.ZipFile(args.archive) as archive:
        files = {Path(n).stem: n for n in archive.namelist() if n.lower().endswith('.stl')}
        meshes = {}
        for name in LINKS:
            meshes.update(moving_parts(name, archive.read(files[name])))
    DEST.mkdir(parents=True, exist_ok=True)
    for name, data in meshes.items():
        (DEST / (name.replace('-', '_') + '.msh')).write_bytes(data)


if __name__ == '__main__':
    main()
