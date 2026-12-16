"""Bake a material study from the packaged B geometry; no original CAD required."""

import argparse
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFont
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


ROOT = Path(__file__).resolve().parents[2]
ROBOT = ROOT / 'src/ma_mujoco_sim/models/robots/ma27'
BASE = ROBOT / 'no_ring'
OUT = ROBOT / 'appearance'
STYLE = Path(__file__).with_name('finish.json')


def load_mesh(path):
    blob = path.read_bytes()
    nv, nn, nt, nf = struct.unpack_from('<4i', blob)
    if nn or nt or len(blob) != 16 + 12 * (nv + nf):
        raise ValueError(f'Expected the indexed CAD surface format: {path}')
    xyz = np.frombuffer(blob, '<f4', nv * 3, 16).reshape(-1, 3)
    faces = np.frombuffer(blob, '<i4', nf * 3, 16 + nv * 12).reshape(-1, 3)
    return xyz, faces


def groups(xyz, faces, mapping):
    # Island indices refer to this exact B vertex order. Never transfer a paint
    # map by index to a newly exported assembly without a visual review.
    edges = coo_matrix((np.ones(faces.size, bool), (faces.ravel(), np.roll(faces, 1, axis=1).ravel())),
                       shape=(len(xyz), len(xyz)))
    count, labels = connected_components(edges, directed=False)
    names = np.full(count, mapping['default'], dtype=object)
    for name, ids in mapping.items():
        if name != 'default':
            names[ids] = name
    return names[labels[faces[:, 0]]]


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-18)


def shading_normals(xyz, faces):
    triangles = xyz[faces].astype(float)
    a, b, c = triangles.transpose(1, 0, 2)
    normals = unit(np.cross(b - a, c - a))
    # Accumulate by corner angle, not triangle size. Keep a split at CAD creases.
    summed = np.zeros_like(xyz, dtype=float)
    for i in range(3):
        u = unit(triangles[:, (i+1) % 3] - triangles[:, i])
        v = unit(triangles[:, (i+2) % 3] - triangles[:, i])
        angle = np.arccos(np.clip((u*v).sum(axis=1), -1, 1))
        np.add.at(summed, faces[:, i], normals * angle[:, None])
    smooth = unit(summed)
    # A fallback for zero-area triangles in the source; do not drop faces.
    normals[~normals.any(axis=1)] = [0, 0, 1]
    return normals, smooth


def occlusion(xyz, normals, scene):
    import open3d as o3d
    # Cosine-weighted hemisphere samples, short radius for local creases.
    k = np.arange(32) + .5
    phi = k * np.pi * (3 - np.sqrt(5))
    radius = np.sqrt(k / len(k))
    samples = np.array([radius*np.cos(phi), radius*np.sin(phi), np.sqrt(1-radius**2)], np.float32)
    ao = np.empty(len(xyz), dtype=np.float32)
    for start in range(0, len(xyz), 16384):
        batch = slice(start, start + 16384)
        n = normals[batch]
        axis = np.zeros_like(n)
        axis[np.arange(len(n)), np.argmin(np.abs(n), axis=1)] = 1
        tangent = unit(np.cross(n, axis))
        basis = np.stack([tangent, np.cross(n, tangent), n], axis=2)
        rays = np.empty((len(n), len(k), 6), np.float32)
        rays[:, :, :3] = (xyz[batch] + n * .00025)[:, None, :]
        rays[:, :, 3:] = (basis @ samples).transpose(0, 2, 1)
        blocked = scene.test_occlusions(o3d.core.Tensor(rays), tnear=.00015, tfar=.045).numpy()
        ao[batch] = 1 - .58 * blocked.mean(axis=1)
    return ao


def panel_texture():
    # Original provisional livery. All strokes, including the light strips, are
    # texels on existing surfaces, with no added boxes or optical obstructions.
    y, x = np.indices((896, 1024))
    weave = np.where((((x+y)//9 + (x-y)//9) % 4) < 2, 4, -4)
    rgb = np.array([29, 35, 47]) + (weave + (896-y)//92)[:, :, None]
    image = Image.fromarray(rgb.astype('uint8'))
    draw = ImageDraw.Draw(image)
    for mirror in (False, True):
        def strip(x0, x1, y0, y1, bevel, color):
            points = [(x0, y0+bevel), (x0+bevel, y0), (x1, y0), (x1, y1-bevel),
                      (x1-bevel, y1), (x0, y1)]
            draw.polygon([(1023-x if mirror else x, y) for x, y in points], fill=color)
        strip(17, 144, 55, 841, 43, '#0a1019')
        strip(34, 128, 76, 820, 38, '#c52a1e')
        strip(45, 117, 87, 809, 31, '#ff3822')
        strip(66, 95, 106, 790, 12, '#ffb499')
        for j in range(3):
            strip(180 + j*37, 208 + j*37, 740, 793, 13, '#fb432e')
    draw.line((184, 142, 840, 142), fill='#888f99', width=4)
    draw.line((184, 693, 840, 693), fill='#888f99', width=4)
    for word, size, y0, color in [('27', 401, 426, '#f1f6f9'), ('M A    /    2 0 2 7', 40, 765, '#cfdce8')]:
        font = ImageFont.truetype('DejaVuSans-BoldOblique.ttf', size)
        draw.text((500, y0), word, anchor='mm', fill=color, font=font)
    return image


def panel_uv(points):
    # Project the four outward-facing panels in their own upright coordinates.
    axis = np.argmax(np.abs(points[:, :2]), axis=1)
    side = np.sign(points[np.arange(len(points)), axis])
    tangent = points[np.arange(len(points)), 1-axis] * side * (1-2*axis)
    u = .5 + (tangent - side*.037) / .141
    v = (points[:, 2] + .09903244) / .12074073
    return np.clip(np.column_stack([u, 1-v]), .002, .998)


def export_surface(name, xyz, faces, normals, smooth, scene):
    # Split vertices only where shading differs. A small 1D texture stores the
    # AO transfer curve; per-vertex UVs interpolate it over the original faces.
    corner = smooth[faces]
    crease = (corner * normals[:, None]).sum(axis=2) < .85
    corner[crease] = np.broadcast_to(normals[:, None], corner.shape)[crease]
    keys = np.column_stack([faces.ravel(), np.rint(corner.reshape(-1, 3)*10000)]).astype('<i4')
    _, first, index = np.unique(keys.view('V16').ravel(), return_index=True, return_inverse=True)
    points = xyz[faces.ravel()[first]]
    norm = corner.reshape(-1, 3)[first].astype('<f4')
    if name == 'panel':
        uv = panel_uv(points)
    else:
        ao = occlusion(points, norm, scene)
        uv = np.column_stack([.02 + .96*ao, np.full(len(ao), .5)])
    n = len(points)
    data = (struct.pack('<4i', n, n, n, len(faces)) + points.tobytes() + norm.tobytes()
            + uv.astype('<f4').tobytes() + index.astype('<i4').tobytes())
    (OUT / f'{name}.msh').write_bytes(data)
    print(f'{name}: {len(faces):,} faces', flush=True)


def bake(meshes, style):
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    positions, indices, paints = [], [], []
    offset = 0
    for path, mapping in zip(meshes, style['surfaces'], strict=True):
        xyz, faces = load_mesh(path)
        scene.add_triangles(xyz, faces.astype('uint32'))
        paints.extend(groups(xyz, faces, mapping))
        positions.append(xyz)
        indices.append(faces + offset)
        offset += len(xyz)
    xyz, faces = np.concatenate(positions), np.concatenate(indices)
    paints = np.asarray(paints, object)
    normals, smooth = shading_normals(xyz, faces)
    panel = paints == 'panel'
    # Keep back, rim and mounting surfaces dark. Only the outward plane takes the decal.
    center = xyz[faces[panel]].mean(axis=1)
    outer = (normals[panel] * center).sum(axis=1) > .2559
    paints[np.flatnonzero(panel)[~outer]] = 'polymer'
    if set(paints) != set(style['palette']):
        raise ValueError('Material assignments and palette do not match')
    for name in style['palette']:
        mask = paints == name
        export_surface(name, xyz, faces[mask], normals[mask], smooth, scene)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check():
    manifest = json.loads((OUT / 'manifest.json').read_text())
    if manifest['style'] != digest(STYLE):
        raise ValueError('Finish settings changed; rebuild the appearance')
    for name, expected in manifest['files'].items():
        if digest(ROBOT / name) != expected:
            raise ValueError(f'Finish input or output changed: {name}')
    print('MA27: B geometry and finish hashes verified')


def build():
    style = json.loads(STYLE.read_text())
    baseline = BASE / 'assembly.xml'
    snapshot = json.loads((BASE / 'assembly.json').read_text())
    if digest(baseline) != style['assembly_sha256']:
        raise ValueError('Review the material map against the new B assembly first')
    tree = ET.parse(baseline)
    assets = tree.find('asset')
    body = tree.find('worldbody/body')
    meshes = [ROBOT.parents[1] / m.get('file') for m in assets.findall('mesh') if m.get('file')]
    inputs = [baseline, *meshes]
    source = {**snapshot['baseline_sha256'], **snapshot['sha256']}
    for path in inputs:
        if digest(path) != source[str(path.relative_to(ROBOT))]:
            raise ValueError(f'Packaged CAD differs from manifest: {path}')
    OUT.mkdir(exist_ok=True)
    bake(meshes, style)
    ramp = np.clip((np.linspace(0, 1, 256)-.02)/.96 * 255, 0, 255).astype('uint8')
    Image.fromarray(np.tile(ramp, (8, 1))).convert('RGB').save(OUT / 'ao.png')
    panel_texture().save(OUT / 'panel.png')
    # Retain B's complete optical mesh, transforms and ordering, hidden in group 5.
    for geom in body.findall("geom[@class='visual']"):
        geom.set('group', '5')
    for tex in ('ao', 'panel'):
        ET.SubElement(assets, 'texture', name='finish_' + tex, type='2d',
                      file=f'robots/ma27/appearance/{tex}.png')
    for name, paint in style['palette'].items():
        key = 'finish_' + name
        tex = 'finish_panel' if name == 'panel' else 'finish_ao'
        rgba = ' '.join(f'{v/255:.6f}' for v in ImageColor.getrgb(paint['rgb'])) + ' 1'
        ET.SubElement(assets, 'material', name=key, texture=tex, rgba=rgba,
                      specular=str(paint['specular']), shininess=str(paint['shininess']),
                      emission=str(paint.get('emission', 0)))
        ET.SubElement(assets, 'mesh', name=key, inertia='shell', file=f'robots/ma27/appearance/{name}.msh')
        ET.SubElement(body, 'geom', {'class': 'visual', 'type': 'mesh', 'mesh': key, 'material': key})
    ET.indent(tree)
    (OUT / 'assembly.xml').write_bytes(ET.tostring(tree.getroot()) + b'\n')
    outputs = [OUT / name for name in ('assembly.xml', 'panel.png', 'ao.png')]
    outputs.extend(OUT / f'{name}.msh' for name in style['palette'])
    manifest = {'style': digest(STYLE), 'files': {str(p.relative_to(ROBOT)): digest(p) for p in inputs + outputs}}
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    check()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Verify B inputs, palette and generated files')
    if parser.parse_args().check:
        check()
    else:
        build()
