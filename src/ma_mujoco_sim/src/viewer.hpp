#pragma once

#include "simulation.hpp"
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

struct GLFWwindow;
class FrameProfiler;

class Viewer {
 public:
  Viewer(const mjModel * model, const std::string & presentation, bool profile);
  ~Viewer();
  struct Stats {
    unsigned frames{}, gpu_samples{};
    double prepare_ms{}, render_ms{}, swap_ms{}, gpu_ms{}, mesh_faces{};
  };
  Stats takeStats();
  struct Shared {
    std::mutex mutex;
    // Hand off between ticks even when physics has continuous catch-up work.
    std::atomic<bool> requested{false};
    std::condition_variable acquired;
    bool paused{};
  };
  const char * renderer() const;
  bool draw(Simulation & sim, Shared & state);

 private:
  void updateControls(Sentry * arm, bool paused, double x, double y);
  const mjModel * model_;
  GLFWwindow * window_;
  bool buffered_{};
  std::unique_ptr<FrameProfiler> profiler_;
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
