#pragma once

#include "simulation.hpp"

struct GLFWwindow;

class Viewer {
 public:
  explicit Viewer(const mjModel * model);
  ~Viewer();
  bool draw(const Simulation & sim, bool paused);

 private:
  const mjModel * model_;
  GLFWwindow * window_;
  mjvCamera camera_{};
  mjvOption options_{};
  mjvScene scene_{};
  mjrContext context_{};
  double x_{}, y_{};
};
