#pragma once

#include <embree3/rtcore.h>
#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <vector>

// Immutable world-frame snapshot. By default index the map; selecting a site
// indexes only the visual mesh rigidly attached to that sensor for masking.
class LidarScene {
 public:
  using Vector = std::array<double, 3>;
  struct Ray {
    Vector origin, direction;
  };
  LidarScene(const mjModel * model, const mjData * data, int sensor_site = -1);
  std::vector<float> ranges(const std::vector<Ray> & rays, float max_range) const;

 private:
  std::unique_ptr<RTCDeviceTy, decltype(&rtcReleaseDevice)> device_{nullptr, rtcReleaseDevice};
  std::unique_ptr<RTCSceneTy, decltype(&rtcReleaseScene)> scene_{nullptr, rtcReleaseScene};
};
