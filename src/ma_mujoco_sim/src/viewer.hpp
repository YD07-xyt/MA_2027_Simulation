#pragma once

#include "simulation.hpp"

struct GLFWwindow;

class Viewer {
 public:
  explicit Viewer(const mjModel * model);
  ~Viewer();
  bool draw(Simulation & sim, bool paused);

 private:
  void updateControls(Sentry * arm, bool paused, double x, double y);
  const mjModel * model_;
  GLFWwindow * window_;
  mjvCamera camera_{};
  mjvCamera saved_camera_{};
  mjvOption options_{};
  mjvScene scene_{};
  mjrContext context_{};
  double x_{}, y_{};
  bool toggle_extension_{};
  bool captured_{}, lost_focus_{}, braking_{}, help_{};
  bool radar_view_{};
  bool show_names_{true};
  double radar_distance_{.42};
  struct Presses {
    bool manual{}, escape{}, spin{}, follow{}, center{}, brake{};
  } keys_;
};
