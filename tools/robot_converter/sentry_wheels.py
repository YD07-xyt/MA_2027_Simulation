"""Generate the MA27 omni wheel bodies. Dimensions in metres, axis is radial."""
from math import cos, pi, sin, sqrt
from pathlib import Path

RADIUS = 0.060
WIDTH = 0.032
OFFSET = 0.20634
Z = -0.070
ROLLERS = 24


def wheels():
    yield '<mujocoinclude>'
    for name, sx, sy in [('fl', 1, 1), ('fr', 1, -1), ('rl', -1, 1), ('rr', -1, -1)]:
        pos = f'{sx * OFFSET} {sy * OFFSET} {Z}'
        yield f'  <geom class="support" name="{name}" size="{RADIUS}" pos="{pos}"/>'
        yield f'  <body name="wheel_{name}" pos="{pos}" zaxis="{sx/sqrt(2):.9f} {sy/sqrt(2):.9f} 0">'
        yield f'    <joint name="wheel_{name}_joint" axis="0 0 1"/>'
        yield '    <inertial pos="0 0 0" mass=".10" diaginertia=".00009 .00009 .00016"/>'
        for fraction, width, material in [(.74, .38, 'rubber'), (.58, .44, 'alloy'), (.23, .51, 'dark')]:
            yield (f'    <geom class="visual" type="cylinder" material="{material}" '
                   f'size="{fraction*RADIUS:.6f} {width*WIDTH:.6f}"/>')
        # Expand here: MJCF replicate can validate the full spawn keyframe
        # while only the free base and the first wheel joint exist (nq=8).
        for i in range(ROLLERS):
            a = i * 2 * pi / ROLLERS
            x, y = .86 * RADIUS * cos(a), .86 * RADIUS * sin(a)
            dx, dy = -.1 * RADIUS * sin(a), .1 * RADIUS * cos(a)
            z = (.25 if i % 2 else -.25) * WIDTH
            yield (f'    <geom class="visual" type="capsule" size="{.14*RADIUS:.6f}" material="rubber" '
                   f'fromto="{x-dx:.6f} {y-dy:.6f} {z} {x+dx:.6f} {y+dy:.6f} {z}"/>')
        yield '    <geom class="visual" type="cylinder" material="accent" pos="0.021 0 0.016" size="0.004 0.002"/>'
        yield '  </body>'
    yield '</mujocoinclude>'


if __name__ == '__main__':
    dest = Path(__file__).resolve().parents[2] / 'src/ma_mujoco_sim/models/robots/ma27/moving/wheels.xml'
    dest.write_text('\n'.join(wheels()) + '\n', encoding='utf-8')
