"""RMUC V1.0.0 assembly adapter: static surfaces and local contact patches."""

import hashlib
import xml.etree.ElementTree as ET

import numpy as np
import shapely

from scene import ROOT, values, visual_files
from field_finish import atlas
from venue import venue
from step_mesh import tessellate

SOURCE = ROOT / 'map/RMUC2027_V1.0.0.stp'
SHA256 = 'a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0'
BOUNDS = [[0, 0, -0.090472], [28, 16.003131, 3.708211]]
OFFSET = np.array([14., 6.3772219, 1.85087204])
RIDGE = 8.00156558
SLOPE = np.tan(np.deg2rad(1.5))


def assembly(refresh):
    digest = hashlib.sha256()
    with SOURCE.open('rb') as stream:
        for block in iter(lambda: stream.read(2**20), b''):
            digest.update(block)
    if digest.hexdigest() != SHA256:
        raise ValueError('RMUC STEP changed: re-audit the assembly frame and terrain')
    cache = ROOT / '.cache' / f'rmuc-{SHA256[:8]}.npz'
    if refresh or not cache.exists():
        cache.parent.mkdir(exist_ok=True)
        mesh = tessellate(SOURCE)
        tmp = cache.with_suffix('.tmp.npz')
        np.savez(tmp, **mesh)
        tmp.replace(cache)
    with np.load(cache) as data:
        v = data['vertices'] + OFFSET
        f, starts = data['triangles'], data['starts']
        missing = int(data['missing'])
    if missing > 4 or len(starts) != 214790 or not np.isfinite(v).all():
        raise ValueError('Unexpected assembly coverage for RMUC V1.0.0')
    return v, f, starts, missing


def surface_meshes(v, f, stats):
    # Weld in map space before grouping, so material boundaries share coordinates.
    keys = np.round(v / 0.006).astype(np.int64)
    packed = (keys[:, 0] * 4096 + keys[:, 1]) * 4096 + keys[:, 2]
    _, first, remap = np.unique(packed, return_index=True, return_inverse=True)
    points = v[first].astype(np.float32)
    stats['max_vertex_shift_m'] = round(float(np.linalg.norm(points[remap] - v, axis=1).max()), 7)
    ids = remap[f].astype(np.int32)
    ids = ids[(ids[:, 0] != ids[:, 1]) & (ids[:, 0] != ids[:, 2]) & (ids[:, 1] != ids[:, 2])]
    a, b, c = points[ids].astype(float).transpose(1, 0, 2)
    cross = np.cross(b-a, c-a)
    length = np.linalg.norm(cross, axis=1)
    keep = length > 1e-12
    ids = ids[keep]
    unit = cross[keep] / length[keep, None]
    centers = (a+b+c)[keep] / 3
    x, y, z = centers.T
    relative = z - SLOPE * np.minimum(y, 2*RIDGE-y)
    # This STEP export has no reliable per-instance team palette. Use terrain bands.
    palette = {'base': (.96, .96, 1), 'edge': (.21, .22, .24),
               'road': (.94, .94, .95), 'deck': (1, 1, 1),
               'west': (.93, .92, .92), 'east': (.92, .92, .93)}
    style = np.select([relative < 0.015, abs(unit[:, 2]) < 0.5, relative < 0.28,
                       relative < 0.38, x < 14], [0, 1, 2, 3, 4], default=5)
    for i, (label, rgb) in enumerate(palette.items()):
        mask = style == i
        # Split vertices at sharp edges but share them within coplanar patches.
        normal = unit[mask]
        nx, ny, nz = np.rint(normal * 64).astype(np.int64).T
        code = (nx*256 + ny)*256 + nz
        key = ids[mask].astype(np.int64) * (1 << 24) + code[:, None]
        _, first, packed = np.unique(key.ravel(), return_index=True, return_inverse=True)
        yield f'rmuc_{label}', rgb, points[ids[mask].ravel()[first]], normal[first//3], packed.reshape(-1, 3)


def convex_parts(poly):
    """Keep concavities and holes larger than simplification tolerance."""
    poly = shapely.Polygon(poly.exterior, [r for r in poly.interiors if shapely.Polygon(r).area >= .003])
    if not poly.interiors and poly.convex_hull.area <= poly.area + 0.0001:
        yield poly.convex_hull
        return
    triangles = shapely.constrained_delaunay_triangles(poly)
    if not np.isclose(triangles.area, poly.area):
        raise ValueError('Incomplete contact triangulation')
    yield from triangles.geoms


def collision(v, f, starts):
    root = ET.Element('mujocoinclude')
    assets = ET.SubElement(root, 'asset')
    world = ET.SubElement(root, 'worldbody')

    def prism(name, points, offset):
        vertices = np.vstack([points, points + offset])
        ET.SubElement(assets, 'mesh', name=name, vertex=values(vertices.ravel()))
        ET.SubElement(world, 'geom', name=name, mesh=name, type='mesh', group='3', material='deck')

    # One plane per side of the crown; tiny slots in the base are bridged for wheels.
    for side, y in enumerate([0, RIDGE*2]):
        prism(f'ground_{side}', np.array([[0, y, 0], [28, y, 0], [28, RIDGE, RIDGE*SLOPE],
                                         [0, RIDGE, RIDGE*SLOPE]]), [0, 0, -0.09])
    for i, (x, y, sx, sy) in enumerate([(-.04, RIDGE, .04, RIDGE), (28.04, RIDGE, .04, RIDGE),
                                       (14, -.04, 14, .04), (14, 2*RIDGE+.04, 14, .04)]):
        ET.SubElement(world, 'geom', name=f'limit_{i}', type='box', group='3',
                      pos=values([x, y, 0.25]), size=values([sx, sy, 0.25]), material='wall')

    # Accumulate area-weighted normals per CAD face, not per tessellation triangle.
    a, b, c = v[f].transpose(1, 0, 2)
    cross = np.cross(b-a, c-a)
    area = np.add.reduceat(np.linalg.norm(cross, axis=1), starts) / 2
    normals = np.add.reduceat(cross, starts, axis=0) / np.maximum(2*area[:, None], 1e-12)
    del a, b, c, cross
    ends = np.r_[starts[1:], len(f)]
    for i in np.flatnonzero(area >= 0.025):
        n = normals[i]
        # Retain the six 350 x 800 mm tunnel soffits. They face downward,
        # unlike road surfaces; the upper skin alone overestimates clearance.
        soffit = n[2] < -0.99 and abs(area[i] - 0.28) < 1e-5
        if (n[2] < -0.4 and not soffit) or area[i] > 100:
            continue
        tri = v[f[starts[i]:ends[i]]]
        points = tri.reshape(-1, 3)
        if points[:, 2].min() > 1.25 or points[:, 2].max() < 0.015:
            continue
        if area[i] > 5 and np.linalg.norm(n) < 0.9:
            # Two corrugated road panels: sample their measured longitudinal profile.
            x, y, z = points.T
            height = z - np.minimum(y, 2*RIDGE-y) * SLOPE
            xs = np.linspace(x.min(), x.max(), 81)
            zs = [np.median(height[abs(x-u) < 0.009]) for u in xs]
            if not np.isfinite(zs).all():
                raise ValueError('Incomplete corrugation profile')
            for j in range(len(xs)-1):
                strip = [[xs[k], t, zs[k]+min(t, 2*RIDGE-t)*SLOPE]
                         for k in (j, j+1) for t in (y.min(), y.max())]
                prism(f'wave_{i}_{j}', np.array(strip), [0, 0, -0.03])
            continue
        if np.linalg.norm(n) < 0.999999:
            continue
        # Recover the planar polygon in a face-local orthonormal basis.
        u = np.cross(n, np.eye(3)[abs(n).argmin()])
        u /= np.linalg.norm(u)
        axes = np.array([u, np.cross(n, u)])
        origin = points[0]
        polygons = shapely.polygons((tri-origin) @ axes.T)
        outline = shapely.union_all(polygons, grid_size=0.0001).simplify(0.012)
        j = 0
        for poly in shapely.get_parts(outline):
            if poly.area < 0.003:
                continue
            for part in convex_parts(poly):
                if part.area < 0.0005:
                    continue
                coords = np.array(part.exterior.coords[:-1])
                prism(f'panel_{i}_{j}', origin + coords @ axes, -0.016*n)
                j += 1
    ET.indent(root)
    return ET.tostring(root) + b'\n'


def generate(refresh=False):
    v, f, starts, missing = assembly(refresh)
    stats = dict(cad_faces=len(starts), unmeshed_faces=missing, raw_triangles=len(f),
                 translation_m=OFFSET.tolist(), grid_m=0.006)
    def floor_uv(points):
        return np.c_[points[:, 0] / 28, .5 - points[:, 1] / (4*RIDGE)]

    def raised_uv(points):
        return floor_uv(points) + [0, .5]

    def upper_uv(points):
        # Raised decks and tunnel caps share the upper sheet. Sample the
        # unpainted lower sheet for dark fittings above those surfaces.
        x, y, z = points.T
        corner = ((x <= 3.12) & (y >= 10.9)) | ((x >= 24.88) & (y <= 5.1))
        platform = (z < .62) | (corner & (z < 1.05))
        return np.where(platform[:, None], raised_uv(points), [.25, .255])

    surfaces = {'rmuc_base': floor_uv, 'rmuc_road': raised_uv, 'rmuc_deck': raised_uv,
                'rmuc_west': upper_uv, 'rmuc_east': upper_uv}
    files = visual_files('RMUC2027', surface_meshes(v, f, stats), (atlas(), surfaces))
    files.update(venue(RIDGE, SLOPE))
    files['collision.xml'] = collision(v, f, starts)
    return files, stats
