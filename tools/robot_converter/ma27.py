"""Build the MA27 navigation chassis assets offline (Open3D 0.19)."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / '3rd/ma27赛季哨兵底盘装配'
OUTPUT = ROOT / 'src/ma_mujoco_sim/models/robots/ma27'


def wheel_frames(robot):
    # Both the support sphere and its visual share the URDF joint frame.
    frames = ET.Element('mujocoinclude')
    names = set()
    for joint in robot.findall('joint'):
        if not joint.get('name').startswith('omni wheel'):
            continue
        if joint.find('parent').get('link') != 'chassis' or joint.get('type') != 'fixed':
            raise ValueError('Expected fixed wheel frames on chassis')
        origin = joint.find('origin')
        x, y, _ = map(float, origin.get('xyz').split())
        name = ('f' if x > 0 else 'r') + ('l' if y > 0 else 'r')
        names.add(name)
        # URDF fixed-axis roll/pitch/yaw: Rz(yaw) Ry(pitch) Rx(roll).
        rpy = np.fromstring(origin.get('rpy'), sep=' ')
        axis = o3d.geometry.get_rotation_matrix_from_zyx(rpy[::-1])[:, 2]
        frame = ET.SubElement(frames, 'frame', pos=origin.get('xyz'),
                              zaxis=' '.join(f'{a:.8g}' for a in axis))
        ET.SubElement(frame, 'geom', name=name, **{'class': 'support'})
        ET.SubElement(frame, 'geom', {'class': 'tire'})
        ET.SubElement(frame, 'geom', {'class': 'hub'})
    if len(frames) != 4 or names != {'fl', 'fr', 'rl', 'rr'}:
        raise ValueError('Expected one wheel per quadrant')
    ET.indent(frames)
    return ET.tostring(frames, encoding='unicode') + '\n'


def main():
    robot = ET.parse(SOURCE / 'urdf' / f'{SOURCE.name}.urdf')
    wheels = wheel_frames(robot)
    visual = robot.find("link[@name='chassis']/visual")
    origin = visual.find('origin')
    if any(float(v) for key in ('xyz', 'rpy') for v in origin.get(key).split()):
        raise ValueError('Expected the mesh in the chassis frame')
    filename = Path(visual.find('geometry/mesh').get('filename')).name
    mesh = o3d.io.read_triangle_mesh(str(SOURCE / 'meshes' / filename))
    mesh.remove_duplicated_vertices().remove_degenerate_triangles()
    if not np.allclose(mesh.get_min_bound(), [-.291505, -.291505, -.014], atol=1e-4) or not np.allclose(
            mesh.get_max_bound(), [.291505, .291505, .119], atol=1e-4):
        raise ValueError('Chassis extents changed; review the collision envelope in sentry.xml')
    mesh = mesh.simplify_quadric_decimation(60000)
    mesh.remove_degenerate_triangles().remove_unreferenced_vertices().compute_triangle_normals()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_triangle_mesh(str(OUTPUT / 'chassis.stl'), mesh):
        raise RuntimeError('Failed to export chassis')
    (OUTPUT / 'wheels.xml').write_text(wheels, encoding='utf-8')
    print(f'MA27: {len(mesh.triangles)} triangles, 4 wheel frames')


if __name__ == '__main__':
    main()
