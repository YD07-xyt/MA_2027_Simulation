"""Five matched MuJoCo views of the CAD B and realistic presets on RMUC."""

import argparse
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont


MODELS = Path(__file__).resolve().parents[2] / 'src/ma_mujoco_sim/models'
# Camera azimuth, elevation, distance and target Y offset from the spawn.
VIEWS = {
    'top': (-90, -90, 1.25, -.09),
    'front': (180, -7, .90, -.06),
    'side': (-90, -7, .86, 0),
    'oblique': (135, -34, .92, -.06),
    'follow': (135, -28, 1.05, 0),
}


def render(out, variant):
    assembly = MODELS / 'robots/ma27' / variant / 'assembly.xml'
    model = mj.MjModel.from_xml_path(str(MODELS / 'RMUC2027.xml'),
                                     assets={'assembly.xml': assembly.read_bytes()})
    if (mj.mj_name2id(model, mj.mjtObj.mjOBJ_MATERIAL, 'finish_panel') >= 0) != (variant == 'appearance'):
        raise RuntimeError('Wrong appearance loaded')
    model.vis.global_.offwidth, model.vis.global_.offheight = 2160, 1440
    d = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, d, mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY, 'spawn'))
    mj.mj_step(model, d, nstep=500)
    mj.mj_forward(model, d)
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    with mj.Renderer(model, 1440, 2160, max_geom=model.ngeom + 100) as renderer:
        for name, (az, el, distance, dy) in VIEWS.items():
            camera.azimuth, camera.elevation, camera.distance = az, el, distance
            camera.lookat[:] = d.qpos[:3] + [0, dy, 0]
            renderer.update_scene(d, camera=camera)
            frame = Image.fromarray(renderer.render()).resize((1440, 960), Image.Resampling.LANCZOS)
            frame.save(out / f'{variant}-{name}.jpg', quality=95, subsampling=0)


def compare(out):
    out.mkdir(parents=True, exist_ok=True)
    sheet = Image.new('RGB', (1444, 64 + len(VIEWS)*484), '#161c26')
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.truetype('DejaVuSans.ttf', 24)
    for x, variant, title in [(0, 'no_ring', 'B    /    CAD'), (724, 'appearance', 'B    /    Material study')]:
        render(out, variant)
        draw.text((x + 20, 16), title, fill='#edf2f7' if not x else '#ff8065', font=font)
        for i, name in enumerate(VIEWS):
            with Image.open(out / f'{variant}-{name}.jpg') as img:
                sheet.paste(img.resize((720, 480), Image.Resampling.LANCZOS), (x, 64 + i*484))
    sheet.save(out / 'comparison.jpg', quality=94, subsampling=0)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('build/ma27/finish'))
    compare(parser.parse_args().out)
