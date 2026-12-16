#include "simulation.hpp"
#include "lidar_scene.hpp"
#include "viewer.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>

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

class Bridge {
 public:
  Bridge(rclcpp::Node & node, Simulation & sim) : sim_(sim) {
    if (node.declare_parameter("map_scan", false)) {
      site_ = mj_name2id(sim.model(), mjOBJ_SITE, "imu_frame");
      if (site_ < 0) throw std::runtime_error("Missing imu_frame scan origin");
      scene_ = std::make_unique<LidarScene>(sim.model(), sim.data());
      scan_ = node.create_publisher<Scan>("/sim/map_scan", rclcpp::SensorDataQoS());
    }
    clock_ = node.create_publisher<Clock>("/clock", 1);
    imu_ = node.create_publisher<Imu>("/livox/imu", rclcpp::SensorDataQoS());
    odom_ = node.create_publisher<Odom>("/sim/ground_truth/odom", 5);
    path_ = node.create_publisher<Path>("/sim/ground_truth/path", 1);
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
      trajectory_.poses.clear();
      publish();
    });
  }

  bool paused() const { return paused_; }

  void publish() {
    const auto * d = sim_.data();
    const int64_t tick = std::llround(d->time * 1000);
    const rclcpp::Time stamp(tick * 1000000LL, RCL_ROS_TIME);
    if (tick % 2 == 0) {
      Clock msg;
      msg.clock = stamp;
      clock_->publish(msg);
    }
    if (tick % 5 == 0) {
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
      mju_copy3(rays[i].origin.data(), d->site_xpos + 3 * site_);
      mju_mulMatVec3(rays[i].direction.data(), d->site_xmat + 9 * site_, local);
    }
    msg.ranges = scene_->ranges(rays, msg.range_max);
    scan_->publish(msg);
  }

  int site_{};
  std::unique_ptr<LidarScene> scene_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  Simulation & sim_;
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
  if (world != "RMUL2027" && world != "RMUC2027" && world != "test_terrain")
    throw std::invalid_argument("Unknown world: " + world);
  const auto share = ament_index_cpp::get_package_share_directory("ma_mujoco_sim");
  Simulation sim(share + "/models/" + world + ".xml");
  std::unique_ptr<Viewer> viewer;
  if (!headless) viewer = std::make_unique<Viewer>(sim.model());
  Bridge bridge(*node, sim);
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
