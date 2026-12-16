#include "viewer.hpp"

#include <GLFW/glfw3.h>
#include <cstdio>
#include <stdexcept>

Viewer::Viewer(const mjModel * model) : model_(model) {
  if (!glfwInit()) throw std::runtime_error("GLFW unavailable; try headless:=true");
  window_ = glfwCreateWindow(1200, 850, "MA 2027 | MuJoCo", nullptr, nullptr);
  if (!window_) {
    glfwTerminate();
    throw std::runtime_error("Cannot create window; try headless:=true");
  }
  glfwMakeContextCurrent(window_);
  glfwSwapInterval(0);
  mjv_defaultCamera(&camera_);
  camera_.azimuth = 90;
  camera_.elevation = -68;
  camera_.distance = model->stat.extent;
  mju_copy3(camera_.lookat, model->stat.center);
  mjv_defaultOption(&options_);
  mjv_defaultScene(&scene_);
  mjv_makeScene(model, &scene_, model->ngeom + 100);
  mjr_defaultContext(&context_);
  mjr_makeContext(model, &context_, mjFONTSCALE_150);
  glfwSetWindowUserPointer(window_, this);
  glfwSetScrollCallback(window_, [](GLFWwindow * win, double, double dy) {
    auto * v = static_cast<Viewer *>(glfwGetWindowUserPointer(win));
    mjv_moveCamera(v->model_, mjMOUSE_ZOOM, 0, -0.05 * dy, &v->scene_, &v->camera_);
  });
}

Viewer::~Viewer() {
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  glfwDestroyWindow(window_);
  glfwTerminate();
}

bool Viewer::draw(const Simulation & sim, bool paused) {
  glfwPollEvents();
  if (glfwWindowShouldClose(window_) || glfwGetKey(window_, GLFW_KEY_ESCAPE)) return false;
  mjrRect viewport{};
  glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
  if (!viewport.width || !viewport.height) return true;
  double x, y;
  glfwGetCursorPos(window_, &x, &y);
  const bool rotate = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT);
  if (rotate || glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT)) {
    mjv_moveCamera(sim.model(), rotate ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V,
                   (x-x_) / viewport.height, (y-y_) / viewport.height, &scene_, &camera_);
  }
  x_ = x;
  y_ = y;
  mjv_updateScene(sim.model(), sim.data(), &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
  mjr_render(viewport, &scene_, &context_);
  char status[100];
  std::snprintf(status, sizeof(status), "%s   %.2f s     x %.2f   y %.2f   z %.3f m",
                paused ? "PAUSED" : "RUN", sim.data()->time, sim.data()->qpos[0],
                sim.data()->qpos[1], sim.data()->qpos[2]);
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status, nullptr, &context_);
  glfwSwapBuffers(window_);
  return true;
}
