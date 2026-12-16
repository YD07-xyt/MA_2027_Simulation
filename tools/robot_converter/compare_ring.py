"""Render the two packaged MA27 variants at identical poses, without source CAD."""

import argparse
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont


MODELS = Path(__file__).resolve().parents[2] / 'src/ma_mujoco_sim/models'


def views(exclude):
    assets = {}
    if exclude:
        assets['assembly.xml'] = (MODELS / 'robots/ma27/no_ring/assembly.xml').read_bytes()
    m = mj.MjModel.from_xml_path(str(MODELS / 'test_terrain.xml'), assets=assets)
    if (mj.mj_name2id(m, mj.mjtObj.mjOBJ_MESH, 'ma27_no_ring') >= 0) != exclude:
        raise RuntimeError('Wrong comparison assembly loaded')
    m.vis.global_.offwidth, m.vis.global_.offheight = 1440, 1200
    d = mj.MjData(m)
    d.qpos[:3] = [5.6, 3, .130]
    mj.mj_forward(m, d)
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = [5.6, 2.91, .13]
    hulls = np.count_nonzero((m.geom_group == 4) & (m.geom_type == mj.mjtGeom.mjGEOM_MESH))
    print('B' if exclude else 'A', 'contact hulls:', hulls)
    pictures = []
    with mj.Renderer(m, 1200, 1440, max_geom=m.ngeom + 100) as renderer:
        for azimuth, elevation, distance in [(-90, -90, 1.21), (135, -28, 1.08)]:
            cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
            renderer.update_scene(d, camera=cam)
            pictures.append(Image.fromarray(renderer.render()).resize((720, 600), Image.Resampling.LANCZOS))
    return pictures


def render(out):
    image = Image.new('RGB', (1444, 1268), '#151e2b')
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype('DejaVuSans.ttf', 26)
    for col, label in enumerate(['A   /   Original CAD', 'B   /   Candidate ring excluded']):
        x = col * 724
        draw.text((x + 24, 15), label, font=font, fill='#f5f8ff' if not col else '#7be1ce')
        for row, picture in enumerate(views(bool(col))):
            image.paste(picture, (x, 64 + row * 604))
    out.parent.mkdir(exist_ok=True, parents=True)
    image.save(out, quality=95, subsampling=0)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('build/ma27/ring-ab.jpg'))
    render(parser.parse_args().out)
