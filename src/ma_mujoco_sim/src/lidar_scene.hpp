#pragma once

#include <embree3/rtcore.h>
#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <vector>

// Index map geometry in world space, fixed sensor masks at the initial pose,
// or an articulated link in its body frame when local_body is specified.
class LidarScene {
 public:
  using Vector = std::array<double, 3>;
  struct Transform {
    Vector pos;
    std::array<double, 9> rotation;
  };
  struct Ray {
    Vector origin, direction;
  };
  LidarScene(const mjModel * model, const mjData * data, int sensor_site = -1, int local_body = -1);
  void capturePeers(std::vector<Transform> & out) const;
  std::vector<float> ranges(const std::vector<Ray> & rays, float max_range, float min_range = 0,
                            const std::vector<Transform> * peers = nullptr) const;

 private:
  // The standalone ramp fixture uses primitive geometry instead of map meshes.
  struct Box {
    Vector pos, size;
    std::array<double, 9> rotation;
  };
  std::vector<Box> terrain_;
  // The world scene reads live peer poses. Simulation owns both objects.
  const mjModel * model_;
  const mjData * data_;
  std::vector<int> peer_geoms_;
  std::unique_ptr<RTCDeviceTy, decltype(&rtcReleaseDevice)> device_{nullptr, rtcReleaseDevice};
  std::unique_ptr<RTCSceneTy, decltype(&rtcReleaseScene)> scene_{nullptr, rtcReleaseScene};
};
