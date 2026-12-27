#pragma once

#include "viewer.hpp"
#include <GLFW/glfw3.h>
#include <GL/glext.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <utility>
#include <vector>

// All GL calls stay on the viewer thread. The simulation thread only reads
// completed measurements, without waiting for a query or a buffer swap.
class FrameProfiler {
  using Wall = std::chrono::steady_clock;

 public:
  FrameProfiler() {
    if (glfwExtensionSupported("GL_ARB_timer_query") && gen_ && begin_ && end_ &&
        available_ && result_ && destroy_) gen_(1, &query_);
  }
  ~FrameProfiler() {
    if (query_) destroy_(1, &query_);
  }

  void start() { start_ = Wall::now(); }

  void render(const mjModel * model, const mjvScene & scene) {
    mesh_faces_ = 0;
    for (int i = 0; i < scene.ngeom; ++i) {
      const auto & g = scene.geoms[i];
      if (g.type != mjGEOM_MESH || g.objtype != mjOBJ_GEOM ||
          g.objid < 0 || g.objid >= model->ngeom) continue;
      const int id = model->geom_dataid[g.objid];
      if (id >= 0 && id < model->nmesh) mesh_faces_ += model->mesh_facenum[id];
    }
    render_ = Wall::now();
    if (!query_) return;
    if (pending_) {
      GLuint ready = 0;
      available_(query_, GL_QUERY_RESULT_AVAILABLE, &ready);
      if (!ready) return;  // skip this sample instead of stalling the pipeline
      GLuint64 elapsed = 0;
      result_(query_, GL_QUERY_RESULT, &elapsed);
      last_gpu_ms_ = elapsed / 1e6;
      pending_ = false;
    }
    begin_(GL_TIME_ELAPSED, query_);
  }

  void swap(mjrRect viewport) {
    if (query_ && !pending_) {
      end_(GL_TIME_ELAPSED);
      pending_ = true;
    }
    if (++sequence_ == 3) inspectWindow(viewport);
    swap_ = Wall::now();
  }

  void finish(int skipped) {
    const auto end = Wall::now();
    const auto ms = [](Wall::duration d) { return std::chrono::duration<double, std::milli>(d).count(); };
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.frames;
    stats_.mesh_faces += mesh_faces_;
    stats_.skipped += skipped;
    stats_.prepare_ms += ms(render_ - start_);
    stats_.render_ms += ms(swap_ - render_);
    stats_.swap_ms += ms(end - swap_);
    if (last_gpu_ms_ >= 0) {
      stats_.gpu_ms += last_gpu_ms_;
      ++stats_.gpu_samples;
      last_gpu_ms_ = -1;
    }
  }

  Viewer::Stats take() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(stats_, Viewer::Stats{});
  }

 private:
  // Read from the actual window back buffer once, after any MSAA resolve.
  // No pixels leave the process. Ignore alpha, which can be 255 even on black.
  static void inspectWindow(mjrRect viewport) {
    const int w = viewport.width, h = viewport.height;
    std::vector<unsigned char> pixels(static_cast<size_t>(w) * h * 4);
    const auto render_error = glGetError();
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    const auto read_error = glGetError();
    if (render_error || read_error) {
      std::fprintf(stderr, "[viewer] OpenGL error: render=0x%x read=0x%x\n",
                   render_error, read_error);
      if (read_error) return;
    }
    int peak = 0;
    size_t lit = 0;
    for (size_t i = 0; i < pixels.size(); i += 4) {
      const int level = std::max({pixels[i], pixels[i+1], pixels[i+2]});
      peak = std::max(peak, level);
      if (level > 12) ++lit;
    }
    std::fprintf(stderr, "[viewer] backbuffer %dx%d | RGB peak %d | pixels above 12: %.1f%%\n",
                 w, h, peak, 100. * lit / w / h);
  }

  PFNGLGENQUERIESPROC gen_ = reinterpret_cast<PFNGLGENQUERIESPROC>(glfwGetProcAddress("glGenQueries"));
  PFNGLBEGINQUERYPROC begin_ = reinterpret_cast<PFNGLBEGINQUERYPROC>(glfwGetProcAddress("glBeginQuery"));
  PFNGLENDQUERYPROC end_ = reinterpret_cast<PFNGLENDQUERYPROC>(glfwGetProcAddress("glEndQuery"));
  PFNGLGETQUERYOBJECTUIVPROC available_ =
      reinterpret_cast<PFNGLGETQUERYOBJECTUIVPROC>(glfwGetProcAddress("glGetQueryObjectuiv"));
  PFNGLGETQUERYOBJECTUI64VPROC result_ =
      reinterpret_cast<PFNGLGETQUERYOBJECTUI64VPROC>(glfwGetProcAddress("glGetQueryObjectui64v"));
  PFNGLDELETEQUERIESPROC destroy_ =
      reinterpret_cast<PFNGLDELETEQUERIESPROC>(glfwGetProcAddress("glDeleteQueries"));
  GLuint query_{};
  bool pending_{};
  double mesh_faces_{};
  double last_gpu_ms_{-1};
  unsigned sequence_{};
  Wall::time_point start_, render_, swap_;
  std::mutex mutex_;
  Viewer::Stats stats_;
};
