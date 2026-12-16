"""Generate or verify installed navigation resources from the original STEP exports."""

import argparse
import hashlib
import json

from scene import MODELS, manifest


def verify(name, dest):
    info = json.loads((dest / 'manifest.json').read_bytes())
    if info['world'] != name:
        raise ValueError('Manifest belongs to another world')
    files = {p.name: p.read_bytes() for p in dest.iterdir() if p.suffix in ('.xml', '.msh', '.png')}
    if {k: hashlib.sha256(v).hexdigest() for k, v in files.items()} != info['sha256']:
        raise ValueError(f'{name}: packaged resources do not match manifest.json')
    measured = json.loads(manifest(name, files, info['source_sha256'], info['bounds_m']))
    for key in ('triangles', 'collision_geoms', 'static_meshes'):
        if measured[key] != info[key]:
            raise ValueError(f'{name}: manifest mismatch for {key}')
    return info


def build(name, refresh):
    if name == 'RMUL2027':
        import rmul2027 as adapter
        import rmul_visual
        cad = adapter.FieldFaces(adapter.SOURCE)
        files = rmul_visual.generate(cad)
        files['collision.xml'] = adapter.generate(cad).encode()
        metadata = dict(cad_faces=1274, unmeshed_faces=0, transform_m='6-X, 4-Z, -Y')
    else:
        import rmuc2027 as adapter
        files, metadata = adapter.generate(refresh)
    files['manifest.json'] = manifest(name, files, adapter.SHA256, adapter.BOUNDS, **metadata)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', choices=['RMUL2027', 'RMUC2027', 'all'])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='regenerate and compare without replacing assets')
    mode.add_argument('--verify', action='store_true', help='check packaged geometry without source CAD')
    parser.add_argument('--refresh', action='store_true', help='rebuild the OpenCASCADE assembly cache')
    args = parser.parse_args()
    for name in (['RMUL2027', 'RMUC2027'] if args.world == 'all' else [args.world]):
        dest = MODELS / 'maps' / name.lower()
        if not args.verify:
            files = build(name, args.refresh)
            if args.check:
                for key, data in files.items():
                    path = dest / key
                    if not path.exists() or path.read_bytes() != data:
                        raise SystemExit(f'Missing or changed asset: {path}')
            else:
                dest.mkdir(parents=True, exist_ok=True)
                for key, data in files.items():
                    (dest / key).write_bytes(data)
        meta = verify(name, dest)
        print(f"{name}: {meta['triangles']} triangles, {meta['collision_geoms']} contacts, "
              f"{meta['unmeshed_faces']} unmeshed faces, {dest}")


if __name__ == '__main__':
    main()
