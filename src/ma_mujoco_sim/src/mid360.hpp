#pragma once

#include "lidar_scene.hpp"
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <optional>

class Mid360 {
 public:
  using Cloud = livox_ros_driver2::msg::CustomMsg;
  struct Pose {
    LidarScene::Vector position;
    std::array<double, 4> rotation;  // world from sensor, wxyz
  };

  Mid360(const LidarScene & scene, const std::string & pattern, const mjModel * model, const mjData * data);
  struct Snapshot {
    Pose pose;
    std::vector<LidarScene::Transform> bodies, peers;
  };
  static constexpr size_t ticks_per_frame = 100;
  void reset(const Pose & pose, uint64_t elapsed_ticks = 0);
  // Only capture touches live physics data. trace consumes immutable snapshots in order.
  void capture(const Pose & pose, Snapshot & out) const;
  std::optional<Cloud> trace(const Snapshot & snapshot);
  // Advance exactly one 1 ms physics interval. A scan spans [t, t+100 ms).
  std::optional<Cloud> step(const Pose & pose);
  static sensor_msgs::msg::PointCloud2 pointCloud(const Cloud & scan);

 private:
  static constexpr size_t kPerTick = 200, kFrame = kPerTick * ticks_per_frame;
  const LidarScene & scene_;
  std::vector<LidarScene::Vector> directions_;
  std::vector<float> self_ranges_;
  struct MovingMask {
    int body;
    std::unique_ptr<LidarScene> local;
  };
  const mjData * data_{};
  std::vector<MovingMask> moving_;
  Pose previous_{};
  uint64_t sample_{};
  Cloud frame_;
  std::vector<LidarScene::Ray> rays_{kPerTick}, local_{kPerTick};
  Snapshot synchronous_;
};
