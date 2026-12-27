#include "viewer.hpp"
#include "frame_profiler.hpp"
#include "gpu_culler.hpp"
#include "visibility.hpp"

#include <GLFW/glfw3.h>
#include <GL/gl.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <sstream>
#include <stdexcept>

// Run in a short-lived process before starting ROS. PRIME/GLX vendor
// selection must precede OpenGL initialization in the real viewer process.
std::string Viewer::probeRenderer() {
  if (!glfwInit()) return {};
  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  glfwWindowHint(GLFW_SAMPLES, 4);
  std::string result;
  if (auto * probe = glfwCreateWindow(64, 64, "MA GPU probe", nullptr, nullptr)) {
    glfwMakeContextCurrent(probe);
    if (const auto * name = glGetString(GL_RENDERER))
      result = reinterpret_cast<const char *>(name);
    glfwDestroyWindow(probe);
  }
  glfwTerminate();
  return result;
}

Viewer::Viewer(const mjModel * model, const std::string & presentation, bool profile,
               bool gpu_culling, bool fullscreen) : model_(model), toggle_fullscreen_(fullscreen) {
  if (presentation != "auto" && presentation != "buffered" && presentation != "direct")
    throw std::invalid_argument("Unknown presentation: " + presentation);
  const auto * prime = std::getenv("__NV_PRIME_RENDER_OFFLOAD");
  buffered_ = presentation == "buffered" ||
              (presentation == "auto" && prime && std::string(prime) == "1");
  glfwSetErrorCallback([](int code, const char * reason) {
    std::fprintf(stderr, "[viewer] GLFW error 0x%x: %s\n", code, reason);
  });
  if (!glfwInit()) throw std::runtime_error("GLFW unavailable; try headless:=true");
  // With PRIME, resolve MSAA on the rendering GPU before handing a normal
  // double-buffered surface to the desktop compositor.
  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_TRUE);
  glfwWindowHint(GLFW_AUTO_ICONIFY, GLFW_FALSE);
  glfwWindowHint(GLFW_SAMPLES, buffered_ ? 0 : 4);
  window_ = glfwCreateWindow(window_width_, window_height_, "MA 2027 | MuJoCo", nullptr, nullptr);
  if (!window_) {
    glfwTerminate();
    throw std::runtime_error("Cannot create window; try headless:=true");
  }
  glfwMakeContextCurrent(window_);
  glfwSwapInterval(buffered_ ? 1 : 0);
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
  if (!context_.windowAvailable || !context_.windowDoublebuffer ||
      (buffered_ && (!context_.offFBO || !glfwGetProcAddress("glBlitFramebuffer")))) {
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
    throw std::runtime_error("Requested framebuffer unavailable. Try nvidia:=false presentation:=direct");
  }
  if (profile) profiler_ = std::make_unique<FrameProfiler>();
  if (gpu_culling) {
    culler_ = std::make_unique<GpuCuller>();
    use_culling_ = culler_->initialize(model);
    if (!use_culling_) {
      std::fprintf(stderr, "[viewer] GPU culling unavailable, using original meshes\n");
      culler_.reset();
    }
  }
  std::fprintf(stderr, "[viewer] presentation=%s | MSAA %d | swap interval requested %d\n",
               buffered_ ? "buffered" : "direct",
               buffered_ ? context_.offSamples : context_.windowSamples, buffered_ ? 1 : 0);
  glfwShowWindow(window_);
  glfwSetWindowUserPointer(window_, this);
  glfwSetWindowFocusCallback(window_, [](GLFWwindow * win, int focused) {
    if (!focused) static_cast<Viewer *>(glfwGetWindowUserPointer(win))->lost_focus_ = true;
  });
  glfwSetKeyCallback(window_, [](GLFWwindow * win, int key, int, int action, int mods) {
    if (action != GLFW_PRESS) return;
    auto * v = static_cast<Viewer *>(glfwGetWindowUserPointer(win));
    if (key == GLFW_KEY_ESCAPE) {
      if (v->captured_) v->keys_.escape = true;
      else if (glfwGetWindowMonitor(win)) v->toggle_fullscreen_ = true;
      else glfwSetWindowShouldClose(win, GLFW_TRUE);
    }
    if (key == GLFW_KEY_F11 || (key == GLFW_KEY_ENTER && (mods & GLFW_MOD_ALT)))
      v->toggle_fullscreen_ = true;
    if (key == GLFW_KEY_N) v->show_names_ = !v->show_names_;
    if (key == GLFW_KEY_B && v->culler_ && v->culler_->enabled()) {
      v->use_culling_ = !v->use_culling_;
      std::fprintf(stderr, "[viewer] GPU culling %s\n", v->use_culling_ ? "on" : "off");
    }
    if (key == GLFW_KEY_H) v->help_ = !v->help_;
    if (key == GLFW_KEY_L && mj_name2id(v->model_, mjOBJ_MESH, "mid360_dome") >= 0)
      v->radar_view_ = !v->radar_view_;
    if (key == GLFW_KEY_M) v->keys_.manual = true;
    if (key == GLFW_KEY_G) v->keys_.spin = true;
    if (key == GLFW_KEY_X) v->keys_.follow = true;
    if (key == GLFW_KEY_R) v->keys_.center = true;
    if (key == GLFW_KEY_SPACE) v->keys_.brake = true;
    if (key == GLFW_KEY_F) {
      v->radar_view_ = false;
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
    if (v->radar_view_) {
      v->radar_distance_ = std::clamp(v->radar_distance_ * std::exp(-.1*dy), .16, 1.2);
      return;
    }
    mjv_moveCamera(v->model_, mjMOUSE_ZOOM, 0, -0.05 * dy, &v->scene_, &v->camera_);
  });
}

Viewer::~Viewer() {
  culler_.reset();
  profiler_.reset();
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  glfwDestroyWindow(window_);
  glfwTerminate();
}

Viewer::Stats Viewer::takeStats() {
  return profiler_ ? profiler_->take() : Stats{};
}

void Viewer::toggleFullscreen() {
  toggle_fullscreen_ = false;
  if (glfwGetWindowMonitor(window_)) {
    glfwSetWindowMonitor(window_, nullptr, window_x_, window_y_,
                         window_width_, window_height_, GLFW_DONT_CARE);
    if (was_maximized_) glfwMaximizeWindow(window_);
  } else {
    // Choose the display containing the largest part of the current window.
    glfwGetWindowPos(window_, &window_x_, &window_y_);
    glfwGetWindowSize(window_, &window_width_, &window_height_);
    if (window_width_ <= 0 || window_height_ <= 0) return;
    was_maximized_ = glfwGetWindowAttrib(window_, GLFW_MAXIMIZED);
    GLFWmonitor * monitor = glfwGetPrimaryMonitor();
    int count = 0, best = 0;
    auto ** monitors = glfwGetMonitors(&count);
    for (int i = 0; i < count; ++i) {
      const auto * mode = glfwGetVideoMode(monitors[i]);
      if (!mode) continue;
      int x, y;
      glfwGetMonitorPos(monitors[i], &x, &y);
      const int w = std::min(x+mode->width, window_x_+window_width_) - std::max(x, window_x_);
      const int h = std::min(y+mode->height, window_y_+window_height_) - std::max(y, window_y_);
      if (w > 0 && h > 0 && w*h > best) {
        monitor = monitors[i];
        best = w*h;
      }
    }
    const auto * mode = monitor ? glfwGetVideoMode(monitor) : nullptr;
    if (!mode) {
      std::fprintf(stderr, "[viewer] Cannot determine desktop video mode, staying windowed\n");
      return;
    }
    glfwSetWindowMonitor(window_, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
  }
  glfwGetCursorPos(window_, &x_, &y_);
  std::fprintf(stderr, "[viewer] display=%s\n", glfwGetWindowMonitor(window_) ? "fullscreen" : "windowed");
}

void Viewer::updateControls(Sentry * arm, bool paused, double x, double y) {
  const auto key = keys_;
  keys_ = {};
  const bool inactive = lost_focus_ || !glfwGetWindowAttrib(window_, GLFW_FOCUSED) ||
                        glfwGetWindowAttrib(window_, GLFW_ICONIFIED) || paused;
  lost_focus_ = false;
  if (!arm) return;
  if (captured_ && (inactive || !arm->manual() || key.manual || key.escape)) {
    // Reset or ROS stop can revoke control between two draws.
    arm->setManual(false);
    radar_view_ = false;
    captured_ = braking_ = false;
    camera_ = saved_camera_;
    glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    return;
  }
  if (!captured_) {
    if (!key.manual || inactive) return;
    arm->setManual(true);
    radar_view_ = false;
    captured_ = true;
    saved_camera_ = camera_;
    camera_.type = mjCAMERA_TRACKING;
    camera_.trackbodyid = mj_name2id(model_, mjOBJ_BODY, "base_link");
    camera_.distance = 1.65;
    camera_.elevation = -26;
    glfwSetInputMode(window_, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
    return;
  }
  auto down = [this](int k) { return glfwGetKey(window_, k) == GLFW_PRESS; };
  const int forward = down(GLFW_KEY_W) - down(GLFW_KEY_S);
  const int left = down(GLFW_KEY_A) - down(GLFW_KEY_D);
  const int turn = down(GLFW_KEY_Q) - down(GLFW_KEY_E);
  if (key.brake || down(GLFW_KEY_SPACE)) braking_ = true;
  if (braking_) {
    arm->mode("normal");
    arm->command({});
    braking_ = down(GLFW_KEY_SPACE) || down(GLFW_KEY_W) || down(GLFW_KEY_S) ||
               down(GLFW_KEY_A) || down(GLFW_KEY_D) || down(GLFW_KEY_Q) || down(GLFW_KEY_E);
  } else {
    if (key.spin) arm->mode(arm->chassisMode() == "spin" ? "normal" : "spin");
    if (key.follow) arm->mode(arm->chassisMode() == "follow" ? "normal" : "follow");
    arm->manualDrive(forward, left, turn, down(GLFW_KEY_LEFT_SHIFT) || down(GLFW_KEY_RIGHT_SHIFT));
  }
  if (key.center) arm->centerGimbal();
  else arm->manualLook(x-x_, y-y_, glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
}

const char * Viewer::renderer() const {
  const auto * name = glGetString(GL_RENDERER);
  return name ? reinterpret_cast<const char *>(name) : "unknown";
}

// Prepared under the simulation lock. All labels and tracers are viewer-only.
static std::string matchOverlay(const arena::Match & m, mjvScene & scene, bool labels, bool paused) {
  std::ostringstream hud;
  const int left = m.tick < 0 ? (9-m.tick)/10 : m.remaining();
  hud << (paused ? "PAUSED" : m.phase()) << "  " << left/60 << ':'
      << std::setfill('0') << std::setw(2) << left%60 << "   RED / BLUE";
  if (m.finished) hud << "\nResult  " << m.winner << "  (" << m.reason << ")";
  hud << "\nControl  " << m.score[0] << " / " << m.score[1]
      << "    DMG  " << m.damage[0] << " / " << m.damage[1];
  // Translucent card footprints are annotations only, above the local slope.
  auto card = [&](arena::Point p, int team, bool contested) {
    if (!labels || scene.ngeom >= scene.maxgeom) return;
    const double size[]{m.cfg.radius,m.cfg.radius,.002};
    const double pos[]{p.x,p.y,p.z-.094};
    const float red[]{.98f,.18f,.12f,.27f}, blue[]{.10f,.45f,1.f,.27f};
    const float amber[]{1.f,.71f,.05f,.42f}, green[]{.12f,.96f,.46f,.33f};
    const float * color = contested ? amber : team < 0 ? green : team ? blue : red;
    mjv_initGeom(&scene.geoms[scene.ngeom++],mjGEOM_CYLINDER,size,pos,nullptr,color);
  };
  for (const auto & s : m.cfg.sites) card(s.supply,-1,false);
  for (const auto & d : m.devices) {
    const auto & site = m.cfg.sites[d.home];
    card(d.base ? site.base_card : site.outpost_card,d.control,d.contested);
    card(d.base ? site.fort : site.hill,d.control,d.contested);
    hud << '\n' << d.name << "  " << d.hp << "  " << (d.control ? 'B' : 'R')
        << (d.full ? " full" : " temp");
    if (d.contested) hud << " contested";
    else if (d.progress) hud << " " << d.progress*2 << "%";
    if (d.base && m.shield(d.home)) hud << " protected";
    if (d.armor_open) hud << " OPEN";
    if (labels && scene.ngeom < scene.maxgeom) {
      auto & label = scene.geoms[scene.ngeom++];
      const double pos[]{d.pos.x,d.pos.y,d.pos.z+.45};
      mjv_initGeom(&label,mjGEOM_LABEL,nullptr,pos,nullptr,nullptr);
      std::snprintf(label.label,sizeof(label.label),"%s %d",d.name.c_str(),d.hp);
    }
  }
  const auto & me = m.units.front();
  hud << "\nS7  HP " << int(std::ceil(me.hp)) << "   Ammo " << me.ammo
      << "   Heat " << int(me.heat) << '/' << me.spec.heat_limit
      << "\n" << me.stance << "  " << me.target << "   Radar " << m.radar.tracks.size();
  if (!me.hp) hud << "  Revive " << int(std::ceil(me.revive));
  else if (me.weak) hud << "  WEAK";
  for (const auto & shot : m.shots) {
    if (scene.ngeom >= scene.maxgeom) break;
    auto & line = scene.geoms[scene.ngeom++];
    const float rgba[]{1.f,shot.hit ? .62f : .95f,.18f,shot.hit ? .95f : .3f};
    const double start[]{shot.from.x,shot.from.y,shot.from.z};
    const double end[]{shot.to.x,shot.to.y,shot.to.z};
    mjv_initGeom(&line,mjGEOM_LINE,nullptr,nullptr,nullptr,rgba);
    mjv_connector(&line,mjGEOM_LINE,shot.hit ? 2 : 1,start,end);
  }
  return hud.str();
}

bool Viewer::draw(Simulation & sim, Shared & state) {
  if (profiler_) profiler_->start();
  glfwPollEvents();
  // GLFW mode changes can trigger callbacks. Perform them outside key
  // callbacks and before locking the physics state.
  if (toggle_fullscreen_ && !glfwWindowShouldClose(window_)) toggleFullscreen();
  double x, y;
  glfwGetCursorPos(window_, &x, &y);
  state.requested.store(true);
  std::unique_lock<std::mutex> lock(state.mutex);
  state.requested.store(false);
  state.acquired.notify_one();
  const bool paused = state.paused;
  const bool locked = paused || !sim.mobile();
  const bool previous = captured_;
  updateControls(sim.sentry(), locked, x, y);
  if (previous != captured_) glfwGetCursorPos(window_, &x, &y);
  if (toggle_extension_ && !locked && glfwGetWindowAttrib(window_, GLFW_FOCUSED)) {
    if (auto * arm = sim.sentry()) arm->fold(arm->targetRatio() < .5 ? 1 : 0);
    else sim.setExtension(sim.extensionTarget() < .5 ? 1 : 0);
  }
  toggle_extension_ = false;
  if (glfwWindowShouldClose(window_)) return false;
  mjrRect viewport{};
  glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
  const bool iconified = glfwGetWindowAttrib(window_, GLFW_ICONIFIED);
  const bool suspended = iconified || !viewport.width || !viewport.height;
  if (profiler_ && suspended_ != suspended)
    std::fprintf(stderr, "[viewer] %s\n", !suspended ? "drawing resumed" :
                 (iconified ? "drawing suspended: minimized" : "drawing suspended: empty framebuffer"));
  suspended_ = suspended;
  if (suspended) return true;
  const bool rotate = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT);
  if (!captured_ && !previous && !radar_view_ &&
      (rotate || glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT))) {
    mjv_moveCamera(sim.model(), rotate ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V,
                   (x-x_) / viewport.height, (y-y_) / viewport.height, &scene_, &camera_);
  }
  x_ = x;
  y_ = y;
  const double heading_deg = sim.sentry() ? sim.sentry()->heading() * 180. / std::acos(-1.) : 0.;
  if (captured_ && camera_.type == mjCAMERA_TRACKING)
    camera_.azimuth = heading_deg;
  if (camera_.type == mjCAMERA_TRACKING)
    mju_copy3(camera_.lookat, sim.data()->xpos + 3 * camera_.trackbodyid);
  // Inspect the actual CAD housing from the outboard (+Y) side of big yaw.
  // Use a separate camera so zooming here does not change the operator view.
  mjvCamera closeup{};
  mjvCamera * active = &camera_;
  if (radar_view_ && sim.sentry()) {
    const int dome = mj_name2id(model_, mjOBJ_GEOM, "mid360_glass");
    if (dome >= 0) {
      mjv_defaultCamera(&closeup);
      mju_copy3(closeup.lookat, sim.data()->geom_xpos + 3*dome);
      closeup.lookat[2] -= .015;
      closeup.distance = radar_distance_;
      closeup.azimuth = heading_deg - 68.;
      closeup.elevation = -24;
      active = &closeup;
    }
  }
  mjv_updateScene(sim.model(), sim.data(), &options_, nullptr, active, mjCAT_ALL, &scene_);
  if (show_names_ && sim.robotCount() > 1 && !radar_view_) {
    for (size_t slot = 0; slot < sim.robotCount() && scene_.ngeom < scene_.maxgeom; ++slot) {
      if (!slot && camera_.type == mjCAMERA_TRACKING) continue;
      const auto * p = sim.data()->xpos + 3 * sim.baseBody(slot);
      const double pos[] = {p[0], p[1], p[2] + .45};
      auto & label = scene_.geoms[scene_.ngeom++];
      mjv_initGeom(&label, mjGEOM_LABEL, nullptr, pos, nullptr, nullptr);
      if (auto * match = sim.match()) {
        const auto & u = match->units[slot];
        std::snprintf(label.label,sizeof(label.label),"%s%s %c%d %d HP%s",slot ? "" : "NAV ",
                      u.name.c_str(),u.sentry() ? 'S' : 'I',u.number,int(std::ceil(u.hp)),
                      !u.hp ? " DOWN" : u.weak ? " WEAK" : "");
      } else std::snprintf(label.label, sizeof(label.label), "%s%s", slot ? "" : "NAV ", sim.robotName(slot).c_str());
    }
  }
  const auto board = sim.match() && !radar_view_
      ? matchOverlay(*sim.match(),scene_,show_names_,paused) : std::string{};
  char status[144];
  std::snprintf(status, sizeof(status), "%s%s%s   %.2f s     x %.2f   y %.2f   z %.3f m",
                 paused ? "PAUSED" : "RUN", sim.robotCount() > 1 ? "  3v3 NAV " : "",
                 sim.robotName().c_str(), sim.data()->time, sim.data()->qpos[0],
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
  const bool sentry = sim.sentry() != nullptr;
  const bool use_lift = sim.hasExtension() || sentry;
  char manual[180];
  if (auto * arm = sim.sentry()) {
    std::snprintf(manual, sizeof(manual), "MANUAL  |  %s  |  %s  |  pitch %.2f rad  |  H help  |  M release",
                  braking_ ? "BRAKE" : arm->chassisMode().c_str(),
                  glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) ? "Small yaw" : "Big yaw",
                  arm->position("pitch_joint") - arm->position("fold_joint"));
  }
  // All simulation reads end here. OpenGL command submission, overlays
  // and the potentially blocking buffer swap only use the viewer snapshot.
  lock.unlock();
  // Leave extra room at silhouette edges for shadow-map filtering.
  cullInvisible(scene_, viewport, .10 + .005 * model_->stat.extent);
  if (profiler_) profiler_->render(model_, scene_);
  if (buffered_) {
    mjr_resizeOffscreen(viewport.width, viewport.height, &context_);
    mjr_setBuffer(mjFB_OFFSCREEN, &context_);
  }
  int skipped = 0;
  if (use_culling_) {
    skipped = culler_->render(viewport, scene_, context_);
    if (!culler_->enabled()) {
      use_culling_ = false;
      culler_.reset();
    }
  } else {
    mjr_render(viewport, &scene_, &context_);
  }
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status, use_lift ? lift : label, &context_);
  if (sentry) {
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                captured_ ? manual : "ROS 2  |  M keyboard + mouse  |  L Mid-360  |  H help", "", &context_);
    if (radar_view_)
      mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMRIGHT, viewport, "Mid-360 | L back", "", &context_);
    if (!board.empty() && !help_)
      mjr_overlay(mjFONT_NORMAL,mjGRID_TOPRIGHT,viewport,board.c_str(),"",&context_);
    if (help_)
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport,
                  "M\nWASD / Shift\nQ E\nG / X\nSpace\nMouse X / Y\nRMB + X\nR / T\nF / Wheel\nL\nN\nF11 / Alt+Enter\nEsc",
                  "Take / release\nMove / fast\nTurn base\nSpin / follow\nBrake\nBig yaw / pitch\nSmall yaw\nCenter / fold\nView / zoom\nMid-360\n3v3 names\nFullscreen\nRelease / window / exit",
                  &context_);
  }
  if (buffered_) {
    mjr_blitBuffer(viewport, viewport, 1, 0, &context_);
    mjr_setBuffer(mjFB_WINDOW, &context_);
  }
  if (profiler_) profiler_->swap(viewport);
  glfwSwapBuffers(window_);
  if (profiler_) profiler_->finish(skipped);
  return true;
}
