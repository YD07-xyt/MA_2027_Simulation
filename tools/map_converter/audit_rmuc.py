"""Compare unmerged RMUC STEP triangles with compiled static visual and contact surfaces."""

import argparse
import csv
import json
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'disable')

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np
import open3d as o3d

from convert import verify
from rmuc2027 import RIDGE, SLOPE, SHA256, assembly
from scene import MODELS, ROOT


def scene(vertices, triangles):
    bvh = o3d.t.geometry.RaycastingScene()
    bvh.add_triangles(o3d.core.Tensor(vertices, dtype=o3d.core.Dtype.Float32),
                      o3d.core.Tensor(triangles, dtype=o3d.core.Dtype.UInt32))
    return bvh


def compiled_layer(model, data, group):
    """World mesh transforms include MuJoCo's automatic inertia-frame correction."""
    vertices, triangles = [], []
    offset = 0
    for i in np.flatnonzero((model.geom_bodyid == 0) & (model.geom_group == group)):
        geom = model.geom(i)
        # Supplemental boundary proxies have no corresponding surface in STEP.
        # test/physics.cpp compares them to the physical fence and drives into it.
        if group == 3 and geom.name.startswith('limit_'):
            continue
        if geom.type[0] == mj.mjtGeom.mjGEOM_BOX:
            box = o3d.geometry.TriangleMesh.create_box()
            v = (2 * np.asarray(box.vertices) - 1) * geom.size
            f = np.asarray(box.triangles).copy()
        elif geom.type[0] == mj.mjtGeom.mjGEOM_MESH:
            k = geom.dataid[0]
            a, b = model.mesh_vertadr[k], model.mesh_faceadr[k]
            v = model.mesh_vert[a:a+model.mesh_vertnum[k]]
            f = model.mesh_face[b:b+model.mesh_facenum[k]]
        else:
            raise ValueError(f'Unsupported field geometry: {geom.name}')
        vertices.append(v @ data.geom_xmat[i].reshape(3, 3).T + data.geom_xpos[i])
        triangles.append(f + offset)
        offset += len(v)
    return scene(np.vstack(vertices), np.vstack(triangles))


def cast(bvh, origins, directions):
    rays = np.concatenate([origins, np.broadcast_to(directions, origins.shape)], axis=-1)
    return bvh.cast_rays(o3d.core.Tensor(rays, dtype=o3d.core.Dtype.Float32))['t_hit'].numpy()


def summarize(error, tolerance):
    valid = np.isfinite(error)
    absolute = np.abs(error[valid])
    if not absolute.size:
        raise ValueError('No common ray hits')
    return dict(samples=error.size, missing=int((~valid).sum()),
                p95_mm=round(float(np.percentile(absolute, 95)*1000), 3),
                max_mm=round(float(absolute.max()*1000), 3),
                over_limit=int((absolute > tolerance).sum()), limit_mm=tolerance*1000)


def tunnel_checks(layers):
    # Points inside the six published roof footprints. Cast both ways from the void.
    results = []
    for x, y, underside in [(9.31, 2.75, .532), (18.69, 13.25, .532),
                            (13.97, 1.06, .478), (14.03, 14.94, .478),
                            (14.92, 2.04, .304), (13.08, 13.96, .304)]:
        u, v = np.meshgrid(np.linspace(-.14, .14, 15), np.linspace(-.36, .36, 37))
        if x < 10 or x > 18:
            u, v = v, u
        origins = np.stack([x+u, y+v, np.full_like(u, underside-.1)], axis=-1)
        clearance = {}
        result = dict(center_xy=[x, y], samples=u.size)
        for key, bvh in layers.items():
            top = cast(bvh, origins, [0, 0, 1])
            bottom = cast(bvh, origins, [0, 0, -1])
            clearance[key] = top + bottom
            result[key + '_min_mm'] = round(float(clearance[key].min()*1000), 2)
            if key != 'cad':
                result[key] = summarize(clearance[key] - clearance['cad'], .005)
        results.append(result)
    return results


def plot(out, heights, errors, leaks):
    fig, axes = plt.subplots(2, 2, figsize=(15, 9), constrained_layout=True)
    for ax, (title, image, cmap, low, high, label) in zip(axes.flat, [
        ('CAD | first surface from above', heights['cad'], 'terrain', 0, 1, 'height (m)'),
        ('CAD vs visual | potential ray leaks', leaks, 'magma', 0, 8, 'directions / cell'),
        ('Visual minus CAD', errors['visual']*1000, 'coolwarm', -10, 10, 'delta (mm)'),
        ('Collision minus CAD', errors['collision']*1000, 'coolwarm', -50, 50, 'delta (mm)'),
    ]):
        img = ax.imshow(image, extent=(0, 28, 0, 2*RIDGE), origin='lower', cmap=cmap,
                        vmin=low, vmax=high, interpolation='nearest')
        ax.set(title=title, xlabel='X (m)', ylabel='Y (m)')
        fig.colorbar(img, ax=ax, label=label, shrink=0.8)
    fig.savefig(out / 'geometry.png', dpi=140)
    plt.close(fig)


def audit(out, spacing):
    info = verify('RMUC2027', MODELS / 'maps/rmuc2027')
    if info['source_sha256'] != SHA256:
        raise ValueError('Packaged map and CAD revision differ')
    v, f, _, missing = assembly(False)
    layers = {'cad': scene(v, f)}
    del v, f
    model = mj.MjModel.from_xml_path(str(MODELS / 'RMUC2027.xml'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    for group, key in [(2, 'visual'), (3, 'collision')]:
        layers[key] = compiled_layer(model, data, group)
    del model, data

    x, y = np.meshgrid(np.arange(spacing/2, 28, spacing), np.arange(spacing/2, 2*RIDGE, spacing))
    origins = np.stack([x, y, np.full_like(x, 4)], axis=-1)
    heights = {k: 4-cast(bvh, origins, [0, 0, -1]) for k, bvh in layers.items()}
    reference = np.isfinite(heights['cad'])
    errors = {k: np.subtract(heights[k], heights['cad'], where=reference,
                             out=np.full_like(x, np.nan)) for k in ('visual', 'collision')}
    limits = {'visual': .01, 'collision': .05}
    report = dict(spacing_m=spacing, source_sha256=SHA256, unmeshed_faces=missing,
                  cad_no_hit=int((~reference).sum()),
                  visual=summarize(errors['visual'][reference], limits['visual']),
                  collision=summarize(errors['collision'][reference], limits['collision']),
                  tunnels=tunnel_checks(layers))

    # Short horizontal probes near the nominal tilted floor catch missing risers that
    # a top-down height map cannot see. Only use starts clear of overhead structures.
    floor = SLOPE * np.minimum(y, 2*RIDGE-y)
    low = reference & (heights['cad'] < floor + .65)
    report['low_collision'] = summarize(errors['collision'][low], .05)
    mask = np.isfinite(heights['cad']) & (np.abs(heights['cad']-floor) < .02)
    origins[..., 2] = floor + .12
    probes = origins[mask]
    leaks = np.zeros_like(x, dtype=np.uint8)
    reference_hits = 0
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'suspect_rays.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['x_m', 'y_m', 'z_m', 'azimuth_deg', 'cad_m', 'visual_m'])
        for angle in range(0, 360, 45):
            direction = [np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle)), 0]
            cad = cast(layers['cad'], probes, direction)
            visual = cast(layers['visual'], probes, direction)
            close = (cad > .01) & (cad <= 2)
            reference_hits += int(close.sum())
            suspect = close & (visual > cad + .05)
            leaks[mask] += suspect
            for i in np.flatnonzero(suspect):
                writer.writerow([*probes[i].round(5), angle, cad[i], visual[i]])
    report['horizontal'] = dict(rays=len(probes)*8, reference_hits=reference_hits,
                                suspect=int(leaks.sum()))
    bad = np.zeros_like(mask)
    for key, delta in errors.items():
        bad |= ~np.isfinite(delta) | (abs(delta) > limits[key])
    np.savetxt(out / 'height_outliers.csv', np.column_stack([a[bad] for a in (x, y, *heights.values())]),
               delimiter=',', fmt='%.6f', comments='', header='x_m,y_m,cad_m,visual_m,collision_m')
    np.savez_compressed(out / 'grid.npz', x=x, y=y, **heights, leaks=leaks)
    plot(out, heights, errors, leaks)
    failures = []
    # The source has four through-openings at the central structure at 25 mm pitch.
    # Keep them in the CSV and gate coverage separately from conversion errors.
    if (~reference).mean() > .00001 or np.any(~reference & ((abs(x-14) > 1) | (abs(y-RIDGE) > 1))):
        failures.append('CAD coverage')
    if report['low_collision']['over_limit'] > .01 * report['low_collision']['samples']:
        failures.append('low collision height')
    for key, budget in [('visual', .005), ('collision', .05)]:
        stats = report[key]
        if stats['missing'] or stats['over_limit'] > budget * stats['samples']:
            failures.append(key + ' height')
        if any(t[key]['missing'] or t[key]['over_limit'] for t in report['tunnels']):
            failures.append(key + ' tunnel clearance')
    if not reference_hits or leaks.sum() > .005 * reference_hits:
        failures.append('horizontal ray leaks')
    report['failures'] = failures
    (out / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'tunnels'}, indent=2))
    return failures


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spacing', type=float, default=.025, help='cell pitch in metres')
    parser.add_argument('--out', type=Path, default=ROOT / 'build/rmuc_audit')
    args = parser.parse_args()
    if not .01 <= args.spacing <= .1:
        parser.error('spacing must be between 0.01 and 0.1 m')
    raise SystemExit(int(bool(audit(args.out, args.spacing))))
