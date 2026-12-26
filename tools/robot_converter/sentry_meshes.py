"""Rebuild local-frame MA27 MSH assets from the original SolidWorks export ZIP."""
import argparse
from pathlib import Path
import struct
import zipfile


DEST = Path(__file__).resolve().parents[2] / 'src/ma_mujoco_sim/models/robots/ma27/moving'
LINKS = ('chassis', 'yaw1', 'yaw2', 'p1-1', 'p1-2', 'p1-2-1', 'p1-2-2', 'p1-3', 'p2')


def mesh(blob):
    count, = struct.unpack_from('<I', blob, 80)
    if not count or len(blob) != 84 + count * 50:
        raise ValueError('Missing or incomplete binary STL')
    index = {}
    faces = bytearray()
    for i in range(count):
        for j in range(3):
            start = 96 + i * 50 + j * 12
            xyz = blob[start:start + 12]
            faces.extend(struct.pack('<i', index.setdefault(xyz, len(index))))
    return struct.pack('<4i', len(index), 0, 0, count) + b''.join(index) + faces


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('archive', type=Path)
    args = parser.parse_args()
    with zipfile.ZipFile(args.archive) as archive:
        files = {Path(n).stem: n for n in archive.namelist() if n.lower().endswith('.stl')}
        meshes = {name: mesh(archive.read(files[name])) for name in LINKS}
    DEST.mkdir(parents=True, exist_ok=True)
    for name, data in meshes.items():
        (DEST / (name.replace('-', '_') + '.msh')).write_bytes(data)


if __name__ == '__main__':
    main()
