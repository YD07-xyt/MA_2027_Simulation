#include "viewer.hpp"

#include <GLFW/glfw3.h>
#include <cstdio>
#include <stdexcept>

Viewer::Viewer(const mjModel * model) : model_(model) {
  if (!glfwInit()) throw std::runtime_error("GLFW unavailable; try headless:=true");
  glfwWindowHint(GLFW_SAMPLES, 4);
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
  glfwSetKeyCallback(window_, [](GLFWwindow * win, int key, int, int action, int) {
    if (action != GLFW_PRESS) return;
    auto * v = static_cast<Viewer *>(glfwGetWindowUserPointer(win));
    if (key == GLFW_KEY_F) {
      const bool follow = v->camera_.type != mjCAMERA_TRACKING;
      v->camera_.type = follow ? mjCAMERA_TRACKING : mjCAMERA_FREE;
      v->camera_.trackbodyid = mj_name2id(v->model_, mjOBJ_BODY, "base_link");
      v->camera_.distance = follow ? 1.05 : v->model_->stat.extent;
      v->camera_.azimuth = follow ? 135 : 90;
      v->camera_.elevation = follow ? -28 : -68;
      if (!follow) mju_copy3(v->camera_.lookat, v->model_->stat.center);
    }
    if (key == GLFW_KEY_C) {
      v->options_.geomgroup[3] = !v->options_.geomgroup[3];
      v->options_.geomgroup[4] = v->options_.geomgroup[3];
    }
    if (key == GLFW_KEY_T) v->toggle_extension_ = true;
    if (key == GLFW_KEY_V) v->options_.geomgroup[1] = !v->options_.geomgroup[1];
  });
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

bool Viewer::draw(Simulation & sim, bool paused) {
  glfwPollEvents();
  if (toggle_extension_ && !paused) {
    if (auto * arm = sim.sentry()) arm->fold(arm->targetRatio() < .5 ? 1 : 0);
    else sim.setExtension(sim.extensionTarget() < .5 ? 1 : 0);
  }
  toggle_extension_ = false;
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
  if (camera_.type == mjCAMERA_TRACKING)
    mju_copy3(camera_.lookat, sim.data()->xpos + 3 * camera_.trackbodyid);
  mjv_updateScene(sim.model(), sim.data(), &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
  mjr_render(viewport, &scene_, &context_);
  char status[144];
  std::snprintf(status, sizeof(status), "%s   %.2f s     x %.2f   y %.2f   z %.3f m",
                 paused ? "PAUSED" : "RUN", sim.data()->time, sim.data()->qpos[0],
                 sim.data()->qpos[1], sim.data()->qpos[2]);
  char lift[128];
  if (auto * arm = sim.sentry())
    std::snprintf(lift, sizeof(lift), "MA27 | yaw %.2f / %.2f rad | fold [T] %.0f%% -> %.0f%%",
                  arm->position("big_yaw_joint"), arm->position("small_yaw_joint"),
                  100*arm->foldRatio(), 100*arm->targetRatio());
  if (sim.hasExtension())
    std::snprintf(lift, sizeof(lift), "Fixture [T] %.1f mm / %.0f%%", 1000 * sim.extension(),
                  100 * sim.extensionTarget());
  const bool no_ring = mj_name2id(model_, mjOBJ_MESH, "ma27_no_ring") >= 0;
  const bool finish = mj_name2id(model_, mjOBJ_MATERIAL, "finish_panel") >= 0;
  const char * label = finish ? "MA27 B | realistic" : (no_ring ? "MA27 B | CAD" : "MA27 A | original CAD");
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status,
              (sim.hasExtension() || sim.sentry()) ? lift : label, &context_);
  glfwSwapBuffers(window_);
  return true;
}
