"""RMUC perimeter: keep the field fence distinct from the decorative backdrop."""

from collections import defaultdict
import xml.etree.ElementTree as ET

import numpy as np

from scene import mesh_bytes, values

HALF_WIDTH = 7.5
HEIGHT = 2.4


def contact_limits(world, ridge, slope):
    # Continuous proxies for vehicle contact; optical rays use the actual openings.
    south, north = ridge - HALF_WIDTH, ridge + HALF_WIDTH
    limits = [(-.04, ridge, .04, HALF_WIDTH, ridge*slope),
              (28.04, ridge, .04, HALF_WIDTH, ridge*slope),
              (14, south-.04, 14, .04, south*slope),
              (14, north+.04, 14, .04, south*slope)]
    for i, (x, y, sx, sy, floor) in enumerate(limits):
        sz = (HEIGHT + floor)/2
        ET.SubElement(world, 'geom', name=f'limit_{i}', type='box', group='3',
                      pos=values([x, y, sz]), size=values([sx, sy, sz]), material='wall')


def venue(ridge, slope):
    parts = defaultdict(list)
    finishes = {'steel': (.14, .15, .166), 'wire': (.13, .14, .155),
                'trim': (.24, .25, .26), 'apron': (.063, .066, .078),
                'black': (.042, .046, .059), 'background': (.042, .046, .059)}
    # Local u is along the rail; positive v points out of the field. Segmenting
    # the short ends at the ridge keeps their top rail 2.4 m above the floor.
    for x, y, angle, length, panels in [
            (28, ridge-HALF_WIDTH, np.pi, 28, 14), (0, ridge+HALF_WIDTH, 0, 28, 14),
            (0, ridge-HALF_WIDTH, np.pi/2, 2*HALF_WIDTH, 8),
            (28, ridge+HALF_WIDTH, -np.pi/2, 2*HALF_WIDTH, 8)]:
        cos, sin = np.cos(angle), np.sin(angle)
        width = length/panels

        def bar(material, u, v, z, a, b, c):
            pts = CORNERS * [a, b, c] + [u, v, z]
            along, outward, height = pts.T
            px = x + cos*along - sin*outward
            py = y + sin*along + cos*outward
            height += slope*(ridge - abs(y+sin*along-ridge))
            parts[material].append(np.c_[px, py, height])

        for i in range(panels):
            u = i*width
            bar('steel', u, .08, HEIGHT/2, .063, .065, HEIGHT)
            bar('trim', u, .08, .06, .132, .145, .12)
            bar('black', u+width/2, .02, .13, width, .04, .26)
            for z in (.27, 1.34, HEIGHT-.026):
                bar('steel', u+width/2, .08, z, width, .046, .052)
            for k in range(1, 20):
                bar('wire', u+width*k/20, .09, 1.32, .004, .004, 2.08)
            for k in range(1, 21):
                bar('wire', u+width/2, .094, .27+.1*k, width, .004, .004)
            bar('background', u+width/2, .28, -.02, width, .52, .055)
            # Unlit perimeter behind the mesh; no speculative advertising or logos.
            bar('background', u+width/2, 3.25, .64, width, .1, 1.9)
            bar('background', u+width/2, 3.25, 1.62, width, .14, .06)
            bar('background', u, 3.19, .69, .05, .06, 1.8)

    parts['apron'].append(CORNERS * [62, 46, .1] + [14, ridge, -.17])
    root = ET.Element('mujocoinclude')
    assets = ET.SubElement(root, 'asset')
    world = ET.SubElement(root, 'worldbody')
    files = {}
    for finish, boxes in parts.items():
        # Duplicate only at hard edges. One mesh per finish, not one draw per wire.
        quads = np.asarray(boxes)[:, QUADS].reshape(-1, 4, 3)
        n = np.cross(quads[:, 1]-quads[:, 0], quads[:, 2]-quads[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None]
        f = np.arange(len(quads))[:, None]*4 + [0, 1, 2, 0, 2, 3]
        name = 'venue_' + finish
        files[name+'.msh'] = mesh_bytes(quads.reshape(-1, 3), n.repeat(4, axis=0), f.reshape(-1, 3))
        ET.SubElement(assets, 'mesh', name=name, file=f'maps/rmuc2027/{name}.msh', inertia='shell')
        ET.SubElement(assets, 'material', name=name, rgba=values((*finishes[finish], 1)),
                      specular='0.18' if finish in ('steel', 'trim') else '0', shininess='.38')
        geom = name if finish in ('background', 'apron') else 'fence_' + finish
        ET.SubElement(world, 'geom', name=geom, type='mesh', mesh=name, material=name,
                      group='1', mass='0', contype='0', conaffinity='0')
    ET.indent(root)
    files['venue.xml'] = ET.tostring(root) + b'\n'
    return files


CORNERS = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]]) / 2
QUADS = np.array([[3, 2, 1, 0], [4, 5, 6, 7], [0, 1, 5, 4],
                  [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]])
