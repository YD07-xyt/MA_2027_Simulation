#pragma once

#include <mujoco/mujoco.h>
#include <vector>

// Optional acceleration of untextured MA27 CAD in the viewer only.
// Owns GL resources, so destruction must precede glfwDestroyWindow.
class GpuCuller {
 public:
  GpuCuller() = default;
  GpuCuller(const GpuCuller &) = delete;
  GpuCuller & operator=(const GpuCuller &) = delete;
  ~GpuCuller();
  bool initialize(const mjModel * model);
  // Renders the entire scene, returning the number of mesh triangles skipped.
  int render(mjrRect viewport, mjvScene & scene, mjrContext & context);
  bool enabled() const { return enabled_; }

 private:
  bool compact(mjrRect viewport, const mjvScene & scene, const mjrContext & context);
  unsigned program_{}, counts_{};
  bool enabled_{}, checked_{}, reported_bypass_{};
  float guard_{};
  std::vector<unsigned> owned_, streams_, positions_, normals_, faces_, texcoords_;
  std::vector<int> slots_, mesh_, sizes_, visible_;
  std::vector<mjvGeom> geoms_;
};
