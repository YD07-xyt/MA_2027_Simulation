#pragma once

#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <limits>

// Conservative side planes for the mono perspective camera. No near/far
// clipping here: geometry behind the eye can still cast a visible shadow.
class ViewVolume {
 public:
  ViewVolume(const mjvGLCamera & cam, int width, int height) {
    double front[3], up[3], right[3];
    std::copy_n(cam.pos, 3, eye_.begin());
    std::copy_n(cam.forward, 3, front);
    std::copy_n(cam.up, 3, up);
    mju_normalize3(front);
    mju_cross(right, front, up);
    mju_normalize3(right);
    mju_cross(up, right, front);
    const double half = cam.frustum_width ? cam.frustum_width :
        .5 * width / height * (cam.frustum_top - cam.frustum_bottom);
    for (int j = 0; j < 3; ++j) {
      planes_[0][j] =  right[j]*cam.frustum_near + front[j]*(half - cam.frustum_center);
      planes_[1][j] = -right[j]*cam.frustum_near + front[j]*(half + cam.frustum_center);
      planes_[2][j] =  up[j]*cam.frustum_near - front[j]*cam.frustum_bottom;
      planes_[3][j] = -up[j]*cam.frustum_near + front[j]*cam.frustum_top;
    }
    for (auto & n : planes_) mju_normalize3(n.data());
  }

  // Intersect a sphere swept along a light ray with all four expanded
  // half spaces. A nonempty interval means keep the whole original mesh.
  bool intersects(const mjvGeom & g, double padding, const float * dir = nullptr) const {
    double first = 0, last = std::numeric_limits<double>::infinity();
    for (const auto & n : planes_) {
      double d = g.modelrbound + padding, slope = 0;
      for (int j = 0; j < 3; ++j) {
        d += (g.pos[j] - eye_[j])*n[j];
        if (dir) slope += dir[j]*n[j];
      }
      if (slope > 0) first = std::max(first, -d/slope);
      else if (slope < 0) last = std::min(last, -d/slope);
      else if (d < 0) return false;
      if (first > last) return false;
    }
    return true;
  }

 private:
  using Vector = std::array<double, 3>;
  Vector eye_;
  std::array<Vector, 4> planes_;
};

inline void cullInvisible(mjvScene & scene, mjrRect viewport, double padding) {
  if (scene.stereo != mjSTEREO_NONE || scene.enabletransform || scene.ngeom == 0) return;
  const auto cam = mjv_averageCamera(scene.camera, scene.camera + 1);
  if (cam.orthographic || cam.frustum_near <= 0 || viewport.height <= 0 || viewport.width <= 0) return;
  for (int i = 0; i < scene.ngeom; ++i)
    if (scene.geoms[i].reflectance > 0) return;
  for (int i = 0; i < scene.nlight; ++i)
    if (scene.lights[i].castshadow && scene.lights[i].type != mjLIGHT_DIRECTIONAL) return;

  ViewVolume view(cam, viewport.width, viewport.height);
  int count = 0;
  for (int i = 0; i < scene.ngeom; ++i) {
    const auto & g = scene.geoms[i];
    bool keep = g.objtype != mjOBJ_GEOM || g.modelrbound <= 0 || g.label[0] ||
                g.type == mjGEOM_PLANE || view.intersects(g, padding);
    for (int j = 0; !keep && j < scene.nlight; ++j) {
      const auto & light = scene.lights[j];
      if (light.castshadow && view.intersects(g, padding, light.dir)) keep = true;
    }
    if (!keep) continue;
    if (count != i) scene.geoms[count] = g;
    ++count;
  }
  scene.ngeom = count;
}
