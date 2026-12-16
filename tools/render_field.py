"""Reproducible native MuJoCo views for the RMUC appearance review."""

import argparse
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj
from PIL import Image


def render(out):
    root = Path(__file__).resolve().parents[1]
    model = mj.MjModel.from_xml_path(str(root / 'src/ma_mujoco_sim/models/RMUC2027.xml'))
    model.vis.global_.offwidth, model.vis.global_.offheight = 2160, 1440
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY, 'spawn'))
    mj.mj_forward(model, data)
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    out.mkdir(parents=True, exist_ok=True)
    with mj.Renderer(model, 1440, 2160, max_geom=model.ngeom + 100) as renderer:
        for name, azimuth, elevation, distance, target in [
            ('overview', 90, -68, 28, (14, 8, .3)),
            ('oblique', 78, -39, 29, (14, 7.4, .4)),
            ('trackside', 64, -16, 6.5, (8, 6, .75)),
            ('center', 48, -18, 5.9, (14, 8, 1.93)),
            ('platform', 118, -12, 5.5, (14, 8, 2.0)),
            ('overhead', 90, -90, 24, (14, 8, 0)),
        ]:
            camera.lookat[:] = target
            camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
            renderer.update_scene(data, camera=camera)
            image = Image.fromarray(renderer.render()).resize((1440, 960), Image.Resampling.LANCZOS)
            image.save(out / f'{name}.jpg', quality=95, subsampling=0)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('build/field_views'))
    render(parser.parse_args().out)
