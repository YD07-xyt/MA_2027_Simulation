#include "simulation.hpp"
#include "lidar_scene.hpp"
#include "mid360.hpp"
#include "viewer.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <chrono>
#include <cmath>
#include <thread>

using namespace std::chrono_literals;
using Clock = rosgraph_msgs::msg::Clock;
using Twist = geometry_msgs::msg::Twist;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::LaserScan;
using Odom = nav_msgs::msg::Odometry;
using Path = nav_msgs::msg::Path;
using Empty = std_srvs::srv::Empty;
using Scalar = std_msgs::msg::Float64;

class Bridge {
 public:
  Bridge(rclcpp::Node & node, Simulation & sim, const std::string & share) : sim_(sim), tf_(node) {
    lidar_site_ = mj_name2id(sim.model(), mjOBJ_SITE, "livox_frame");
    imu_site_ = mj_name2id(sim.model(), mjOBJ_SITE, "imu_frame");
    if (lidar_site_ < 0 || imu_site_ < 0) throw std::runtime_error("Missing sensor sites");
    const bool scan = node.declare_parameter("map_scan", false);
    const bool mid = node.declare_parameter("mid360", false);
    if (scan || mid) scene_ = std::make_unique<LidarScene>(sim.model(), sim.data());
    if (mid) {
      mid360_ = std::make_unique<Mid360>(*scene_, share + "/patterns/mid360.bin", sim.model(), sim.data());
      mid360_->reset(lidarPose());
      livox_ = node.create_publisher<Mid360::Cloud>("/livox/lidar", 5);
      points_ = node.create_publisher<sensor_msgs::msg::PointCloud2>("/livox/points", rclcpp::SensorDataQoS());
    }
    if (scan) {
      scan_ = node.create_publisher<Scan>("/sim/map_scan", rclcpp::SensorDataQoS());
    }
    clock_ = node.create_publisher<Clock>("/clock", 1);
    imu_ = node.create_publisher<Imu>("/livox/imu", rclcpp::SensorDataQoS());
    odom_ = node.create_publisher<Odom>("/sim/ground_truth/odom", 5);
    path_ = node.create_publisher<Path>("/sim/ground_truth/path", 1);
    if (sim.hasExtension()) {
      extension_ = node.create_publisher<Scalar>("/sim/extension_m", 1);
      lift_ = node.create_subscription<Scalar>("/sim/extension_target", 1, [this](const Scalar & msg) {
        if (!paused_) sim_.setExtension(msg.data);
      });
    }
    cmd_ = node.create_subscription<Twist>("/cmd_vel", 1, [this](const Twist & msg) {
      if (!paused_) sim_.command({msg.linear.x, msg.linear.y, msg.angular.z});
    });
    pause_ = node.create_service<Empty>("/sim/pause", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      paused_ = true;
      sim_.command({});
    });
    resume_ = node.create_service<Empty>("/sim/resume", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      paused_ = false;
    });
    reset_ = node.create_service<Empty>("/sim/reset", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      sim_.reset();
      if (mid360_) mid360_->reset(lidarPose());
      trajectory_.poses.clear();
      publish();
    });
  }

  bool paused() const { return paused_; }

  void publish() {
    const auto * d = sim_.data();
    const int64_t tick = std::llround(d->time * 1000);
    const rclcpp::Time stamp(tick * 1000000LL, RCL_ROS_TIME);
    if (mid360_ && tick > 0) {
      if (auto frame = mid360_->step(lidarPose())) {
        if (points_->get_subscription_count()) points_->publish(Mid360::pointCloud(*frame));
        livox_->publish(*frame);
      }
    }
    if (tick % 2 == 0) {
      Clock msg;
      msg.clock = stamp;
      clock_->publish(msg);
    }
    if (tick % 5 == 0) {
      tf_.sendTransform({sensorTransform(imu_site_, stamp), sensorTransform(lidar_site_, stamp)});
      Imu imu;
      imu.header.stamp = stamp;
      imu.header.frame_id = "imu_frame";
      imu.orientation_covariance[0] = -1;
      imu.linear_acceleration.x = d->sensordata[0];
      imu.linear_acceleration.y = d->sensordata[1];
      imu.linear_acceleration.z = d->sensordata[2];
      imu.angular_velocity.x = d->sensordata[3];
      imu.angular_velocity.y = d->sensordata[4];
      imu.angular_velocity.z = d->sensordata[5];
      imu_->publish(imu);
    }
    if (tick % 10 != 0) return;
    if (extension_) {
      Scalar extension;
      extension.data = sim_.extension();
      extension_->publish(extension);
    }
    Odom odom;
    odom.header.frame_id = "map";
    odom.header.stamp = stamp;
    odom.child_frame_id = "base_link";
    auto & pose = odom.pose.pose;
    pose.position.x = d->qpos[0];
    pose.position.y = d->qpos[1];
    pose.position.z = d->qpos[2];
    pose.orientation.w = d->qpos[3];
    pose.orientation.x = d->qpos[4];
    pose.orientation.y = d->qpos[5];
    pose.orientation.z = d->qpos[6];
    const auto v = sim_.velocity();
    auto & twist = odom.twist.twist;
    twist.angular.x = v[0];
    twist.angular.y = v[1];
    twist.angular.z = v[2];
    twist.linear.x = v[3];
    twist.linear.y = v[4];
    twist.linear.z = v[5];
    odom_->publish(odom);
    if (tick % 100 == 0) {
      if (scan_ && scan_->get_subscription_count()) publishScan(stamp);
      trajectory_.header = odom.header;
      geometry_msgs::msg::PoseStamped point;
      point.header = odom.header;
      point.pose = pose;
      if (trajectory_.poses.size() >= 600) trajectory_.poses.erase(trajectory_.poses.begin());
      trajectory_.poses.push_back(point);
      path_->publish(trajectory_);
    }
  }

 private:
  geometry_msgs::msg::TransformStamped sensorTransform(int site, const rclcpp::Time & stamp) const {
    const auto * d = sim_.data();
    double inverse[4], offset[3], local[3], world[4], rotation[4];
    mju_negQuat(inverse, d->qpos + 3);
    mju_sub3(offset, d->site_xpos + 3 * site, d->qpos);
    mju_rotVecQuat(local, offset, inverse);
    mju_mat2Quat(world, d->site_xmat + 9 * site);
    mju_mulQuat(rotation, inverse, world);
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";
    msg.child_frame_id = mj_id2name(sim_.model(), mjOBJ_SITE, site);
    auto & t = msg.transform;
    t.translation.x = local[0]; t.translation.y = local[1]; t.translation.z = local[2];
    t.rotation.w = rotation[0]; t.rotation.x = rotation[1];
    t.rotation.y = rotation[2]; t.rotation.z = rotation[3];
    return msg;
  }

  Mid360::Pose lidarPose() const {
    Mid360::Pose pose;
    mju_copy3(pose.position.data(), sim_.data()->site_xpos + 3 * lidar_site_);
    mju_mat2Quat(pose.rotation.data(), sim_.data()->site_xmat + 9 * lidar_site_);
    return pose;
  }

  void publishScan(const rclcpp::Time & stamp) {
    Scan msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "imu_frame";
    constexpr int count = 720;
    msg.angle_min = -M_PI;
    msg.angle_increment = 2 * M_PI / count;
    msg.angle_max = msg.angle_min + (count - 1) * msg.angle_increment;
    msg.range_min = 0;
    msg.range_max = 40;
    msg.scan_time = 0.1;
    const auto * d = sim_.data();
    std::vector<LidarScene::Ray> rays(count);
    for (int i = 0; i < count; ++i) {
      const double angle = msg.angle_min + i * msg.angle_increment;
      const double local[] = {std::cos(angle), std::sin(angle), 0};
      mju_copy3(rays[i].origin.data(), d->site_xpos + 3 * imu_site_);
      mju_mulMatVec3(rays[i].direction.data(), d->site_xmat + 9 * imu_site_, local);
    }
    msg.ranges = scene_->ranges(rays, msg.range_max);
    scan_->publish(msg);
  }

  int imu_site_{};
  std::unique_ptr<LidarScene> scene_;
  int lidar_site_{};
  std::unique_ptr<Mid360> mid360_;
  rclcpp::Publisher<Mid360::Cloud>::SharedPtr livox_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  Simulation & sim_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<Scalar>::SharedPtr lift_;
  rclcpp::Publisher<Scalar>::SharedPtr extension_;
  bool paused_{};
  Path trajectory_;
  rclcpp::Publisher<Clock>::SharedPtr clock_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Publisher<Path>::SharedPtr path_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_;
  rclcpp::Service<Empty>::SharedPtr pause_, resume_, reset_;
};

void run(const rclcpp::Node::SharedPtr & node) {
  const auto world = node->declare_parameter<std::string>("world", "RMUL2027");
  const auto headless = node->declare_parameter("headless", false);
  if (world != "RMUL2027" && world != "RMUC2027" && world != "test_terrain" && world != "clearance_fixture")
    throw std::invalid_argument("Unknown world: " + world);
  const auto share = ament_index_cpp::get_package_share_directory("ma_mujoco_sim");
  const bool exclude_ring = node->declare_parameter("exclude_cad_ring", false);
  auto look = node->declare_parameter<std::string>("appearance", "auto");
  if (look == "auto") look = exclude_ring ? "cad" : "original";
  if (look != "original" && look != "cad" && look != "realistic")
    throw std::invalid_argument("Unknown appearance: " + look);
  if (look == "original" && exclude_ring)
    throw std::invalid_argument("appearance:=original conflicts with exclude_cad_ring:=true");
  if (world == "clearance_fixture" && look != "original")
    throw std::invalid_argument("The clearance fixture has no MA27 appearance");
  // In headless mode there is no presentation layer to load.
  auto appearance = look == "original" ? Appearance::Original : Appearance::Cad;
  if (look == "realistic" && !headless) appearance = Appearance::Realistic;
  Simulation sim(share + "/models/" + world + ".xml", appearance);
  RCLCPP_INFO(node->get_logger(), "appearance: %s", look.c_str());
  std::unique_ptr<Viewer> viewer;
  if (!headless) viewer = std::make_unique<Viewer>(sim.model());
  Bridge bridge(*node, sim, share);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  RCLCPP_INFO(node->get_logger(), "MuJoCo %s | %s | %s", mj_versionString(), world.c_str(),
              headless ? "headless" : "viewer");
  using Wall = std::chrono::steady_clock;
  auto next_step = Wall::now();
  auto next_frame = next_step;
  while (rclcpp::ok()) {
    executor.spin_some();
    const auto now = Wall::now();
    if (bridge.paused()) {
      next_step = now + 1ms;
    } else {
      // Bound catch-up after slow rendering; never vary the physics timestep.
      next_step = std::max(next_step, now - 20ms);
      while (next_step <= now && rclcpp::ok()) {
        sim.step();
        bridge.publish();
        next_step += 1ms;
      }
    }
    if (viewer && now >= next_frame) {
      if (!viewer->draw(sim, bridge.paused())) break;
      next_frame = now + 16667us;
    }
    std::this_thread::sleep_until(next_step);
  }
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    run(std::make_shared<rclcpp::Node>("ma_mujoco_sim"));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("ma_mujoco_sim"), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
