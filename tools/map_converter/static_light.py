"""Bake short-range occlusion and a diffuse first-bounce estimate for RMUC."""

import numpy as np
from PIL import Image, ImageFilter


def _scene(vertices, faces):
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.core.Tensor(vertices, dtype=o3d.core.Dtype.Float32),
                        o3d.core.Tensor(faces, dtype=o3d.core.Dtype.UInt32))
    return scene


def _trace(scene, rays):
    import open3d as o3d
    return scene.cast_rays(o3d.core.Tensor.from_numpy(rays))


def diffuse_light(scene, points, normals, samples, radius, bounce):
    """Cosine-weighted hemisphere sampling with a smooth range cutoff."""
    i = np.arange(samples, dtype=np.float32) + .5
    phi = 2.39996323 * i
    radial = np.sqrt(i / samples)
    disk = np.stack([radial*np.cos(phi), radial*np.sin(phi), np.sqrt(1-i/samples)])
    result = np.empty(len(points), dtype=np.float32)
    for start in range(0, len(points), 16384):
        block = slice(start, start+16384)
        n = normals[block].astype(np.float32)
        helper = np.zeros_like(n)
        helper[np.arange(len(n)), np.argmin(abs(n), axis=1)] = 1
        u = np.cross(n, helper)
        u /= np.linalg.norm(u, axis=1, keepdims=True)
        basis = np.stack([u, np.cross(n, u), n], axis=1)
        rays = np.empty((len(n), samples, 6), dtype=np.float32)
        rays[:, :, :3] = (points[block] + .002*n)[:, None, :]
        rays[:, :, 3:] = disk.T @ basis
        hits = _trace(scene, rays)
        distance = hits['t_hit'].numpy()
        blocked = np.maximum(0, 1-distance/radius)**2
        # The last table entry is black for the Embree no-hit sentinel.
        indices = hits['primitive_ids'].numpy().view(np.int32)
        result[block] = 1 - (blocked * (1-bounce[indices])).mean(axis=1)
    return result


class StaticLight:
    def __init__(self, vertices, triangles, normals, reflectance):
        self.scene = _scene(vertices, triangles)
        # Low-frequency fill from a diffuse overhead source. Evaluate once per
        # triangle, without baking the directional shadows from the live viewer.
        fill = .25 + .75*np.maximum(normals[:, 2], 0)
        self.bounce = np.append(fill*reflectance, 0).astype(np.float32)

    def equipment(self, vertices, normals):
        return diffuse_light(self.scene, vertices, normals, 16, .26, self.bounce)

    def pavement(self, vertices, triangles, size, span):
        # Query the sheet being painted, then trace occlusion against *all* static
        # surfaces. A single topmost height map loses the floor under a tunnel.
        width, height = size[0]//4, size[1]//4
        x, y = np.meshgrid((np.arange(width)+.5)*span[0]/width,
                           (height-np.arange(height)-.5)*span[1]/height)
        rays = np.zeros((height, width, 6), dtype=np.float32)
        rays[..., 0], rays[..., 1], rays[..., 2], rays[..., 5] = x, y, 4, -1
        sheet = _scene(vertices, triangles)
        hits = _trace(sheet, rays)
        depth = hits['t_hit'].numpy()
        hit = np.isfinite(depth)
        origins = rays[..., :3][hit]
        origins[:, 2] -= depth[hit]
        normals = hits['primitive_normals'].numpy()[hit]
        light = np.ones_like(depth)
        light[hit] = diffuse_light(self.scene, origins, normals, 48, 1.15, self.bounce)
        # Keep direct lighting and the moving robot's shadows in MuJoCo.
        pixels = np.rint(255 * (.38 + .62*light)).astype('uint8')
        return Image.fromarray(pixels).filter(ImageFilter.GaussianBlur(.85)).resize(
            size, Image.Resampling.BILINEAR)
