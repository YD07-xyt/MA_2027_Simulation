#include "simulation.hpp"
#include "lidar_scene.hpp"
#include "mid360.hpp"
#include "viewer.hpp"
#include "scan_worker.hpp"
#include "match_ros.hpp"

#include <atomic>
#include <mutex>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <vector>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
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

using Flag = std_msgs::msg::Bool;
using Text = std_msgs::msg::String;
using Joints = sensor_msgs::msg::JointState;

SentryConfig readSentryConfig(rclcpp::Node & node) {
  SentryConfig c;
  auto scalar = [&](const char * key, auto & field) {
    field = node.declare_parameter(key, field);
  };
  auto array = [&](const char * key, auto & field) {
    const auto values = node.declare_parameter<std::vector<double>>(
        key, std::vector<double>(field.begin(), field.end()));
    if (values.size() != field.size())
      throw std::invalid_argument(std::string("Incorrect dimension for ") + key);
    std::copy(values.begin(), values.end(), field.begin());
  };
  scalar("teleop.speed", c.key_speed);
  scalar("teleop.turn_rate", c.key_turn);
  scalar("teleop.mouse_sensitivity", c.mouse_yaw);
  scalar("teleop.pitch_sensitivity", c.mouse_pitch);
  scalar("chassis.mode", c.mode);
  scalar("chassis.velocity_frame", c.frame);
  scalar("chassis.max_speed", c.max_speed);
  scalar("chassis.max_yaw_rate", c.max_yaw);
  scalar("chassis.spin_speed", c.spin);
  scalar("chassis.follow_kp", c.follow_kp);
  scalar("chassis.timeout", c.timeout);
  scalar("gimbal.big_yaw.mode", c.big_mode);
  scalar("gimbal.big_yaw.max_velocity", c.big_rate);
  scalar("gimbal.big_yaw.max_acceleration", c.big_accel);
  scalar("gimbal.small_yaw.max_velocity", c.small_rate);
  scalar("gimbal.small_yaw.max_acceleration", c.small_accel);
  array("gimbal.small_yaw.limits", c.small);
  array("gimbal.pitch.limits", c.pitch);
  scalar("gimbal.pitch.max_velocity", c.pitch_rate);
  array("gimbal.fold.limits", c.stroke);
  scalar("gimbal.fold.duration", c.duration);
  scalar("gimbal.fold.initial_ratio", c.initial_ratio);
  scalar("gimbal.fold.clearance", c.clearance);
  array("lidar.xyz", c.lidar_xyz);
  array("lidar.rpy", c.lidar_rpy);
  array("imu.xyz", c.imu_xyz);
  array("imu.rpy", c.imu_rpy);
  c.validate();
  return c;
}

TeamConfig readTeamConfig(rclcpp::Node & node, const std::string & world) {
  TeamConfig team;
  const auto nav = node.declare_parameter<std::string>("nav_robot", "red1");
  std::array<std::string, 6> names{"red1", "red2", "red3", "blue1", "blue2", "blue3"};
  const auto owner = std::find(names.begin(), names.end(), nav);
  if (owner == names.end()) throw std::invalid_argument("Unknown nav_robot: " + nav);
  std::iter_swap(names.begin(), owner);
  team.speed = node.declare_parameter("patrol.speed", team.speed);
  team.arrival = node.declare_parameter("patrol.arrival", team.arrival);
  team.wait = node.declare_parameter("patrol.wait", team.wait);
  team.stop_distance = node.declare_parameter("patrol.stop_distance", team.stop_distance);
  for (size_t i = 0; i < names.size(); ++i) {
    team.slots[i] = {names[i], node.declare_parameter<std::vector<double>>(
        "patrol." + world + "." + names[i], std::vector<double>{})};
  }
  return team;
}

class Bridge {
 public:
  Bridge(rclcpp::Node & node, Simulation & sim, const std::string & share) : sim_(sim), tf_(node) {
    lidar_site_ = mj_name2id(sim.model(), mjOBJ_SITE, "livox_frame");
    imu_site_ = mj_name2id(sim.model(), mjOBJ_SITE, "imu_frame");
    if (lidar_site_ < 0 || imu_site_ < 0) throw std::runtime_error("Missing sensor sites");
    const bool scan = node.declare_parameter("map_scan", false);
    const bool mid = node.declare_parameter("mid360", sim.sentry() != nullptr);
    if (scan || mid) scene_ = std::make_unique<LidarScene>(sim.model(), sim.data());
    if (mid) {
      mid360_ = std::make_unique<Mid360>(*scene_, share + "/patterns/mid360.bin", sim.model(), sim.data());
      worker_ = std::make_unique<ScanWorker>(*mid360_);
      previous_pose_ = lidarPose();
      livox_ = node.create_publisher<Mid360::Cloud>("/livox/lidar", 5);
      cloud_alias_ = node.create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar/pointcloud", rclcpp::SensorDataQoS());
      points_ = node.create_publisher<sensor_msgs::msg::PointCloud2>("/livox/points", rclcpp::SensorDataQoS());
    }
    if (scan) {
      scan_ = node.create_publisher<Scan>("/sim/map_scan", rclcpp::SensorDataQoS());
    }
    clock_ = node.create_publisher<Clock>("/clock", 1);
    imu_ = node.create_publisher<Imu>("/livox/imu", rclcpp::SensorDataQoS());
    odom_ = node.create_publisher<Odom>("/sim/ground_truth/odom", 5);
    if (sim.robotCount() > 1) {
      for (size_t slot = 0; slot < sim.robotCount(); ++slot)
        robot_odom_.push_back(node.create_publisher<Odom>("/sim/robots/" + sim.robotName(slot) + "/odom", 5));
    }
    path_ = node.create_publisher<Path>("/sim/ground_truth/path", 1);
    if (sim.hasExtension()) {
      extension_ = node.create_publisher<Scalar>("/sim/extension_m", 1);
      lift_ = node.create_subscription<Scalar>("/sim/extension_target", 1, [this](const Scalar & msg) {
        if (!paused_) sim_.setExtension(msg.data);
      });
    }
    if (sim.match()) match_ = std::make_unique<MatchBridge>(node,sim,paused_);
    if (sim.sentry()) connectSentry(node, sim.sentry());
    cmd_ = node.create_subscription<Twist>("/cmd_vel", 1, [this](const Twist & msg) {
      if (acceptMotion()) sim_.command({msg.linear.x, msg.linear.y, msg.angular.z});
    });
    pause_ = node.create_service<Empty>("/sim/pause", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      paused_ = true;
      publishPhase();
      if (auto * arm = sim_.sentry()) arm->setManual(false);
      sim_.command({});
    });
    resume_ = node.create_service<Empty>("/sim/resume", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      paused_ = false;
      publishPhase();
    });
    reset_ = node.create_service<Empty>("/sim/reset", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      if (worker_) worker_->reset();
      sim_.reset();
      previous_pose_ = lidarPose();
      tracing_ = false;
      trajectory_.poses.clear();
      publish();
    });
  }

  bool paused() const { return paused_; }

  double scanCost() const { return tracing_ ? worker_->lastFrameMs() : 0.; }

  void publish() {
    const auto * d = sim_.data();
    const int64_t tick = std::llround(d->time * 1000);
    const rclcpp::Time stamp(tick * 1000000LL, RCL_ROS_TIME);
    if (mid360_ && tick > 0) {
      // Demand is latched for 100 ms. Resume on an exact pattern boundary
      // with the previous tick's pose and the original absolute timebase.
      const auto pose = lidarPose();
      if ((tick - 1) % Mid360::ticks_per_frame == 0) {
        tracing_ = livox_->get_subscription_count() || points_->get_subscription_count() ||
                   cloud_alias_->get_subscription_count();
        if (tracing_) worker_->begin(previous_pose_, tick - 1);
      }
      if (tracing_) {
        if (auto frame = worker_->submit(pose)) {
          const bool points = points_->get_subscription_count() != 0;
          const bool alias = cloud_alias_->get_subscription_count() != 0;
          if (points || alias) {
            const auto cloud = Mid360::pointCloud(*frame);
            if (points) points_->publish(cloud);
            if (alias) cloud_alias_->publish(cloud);
          }
          if (livox_->get_subscription_count()) livox_->publish(*frame);
        }
      }
      previous_pose_ = pose;
    }
    if (tick % 2 == 0) {
      Clock msg;
      msg.clock = stamp;
      clock_->publish(msg);
    }
    if (tick % 5 == 0) {
      publishFrames(stamp);
      if (joints_ && tick % 20 == 0) publishJoints(stamp);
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
    const auto odom = makeOdom(stamp, 0, "base_link");
    odom_->publish(odom);
    if (tick % 100 == 0) {
      if (match_) match_->publish(stamp);
      for (size_t slot = 0; slot < robot_odom_.size(); ++slot)
        robot_odom_[slot]->publish(makeOdom(stamp, slot, sim_.robotName(slot) + "/base_link"));
      if (scan_ && scan_->get_subscription_count()) publishScan(stamp);
      trajectory_.header = odom.header;
      geometry_msgs::msg::PoseStamped point;
      point.header = odom.header;
      point.pose = odom.pose.pose;
      if (trajectory_.poses.size() >= 600) trajectory_.poses.erase(trajectory_.poses.begin());
      trajectory_.poses.push_back(point);
      path_->publish(trajectory_);
    }
  }

 private:
  Odom makeOdom(const rclcpp::Time & stamp, size_t slot, const std::string & child) const {
    const auto * d = sim_.data();
    const int base = sim_.baseBody(slot);
    const double * pos = d->xpos + 3*base;
    const double * quat = d->xquat + 4*base;
    Odom odom;
    odom.header.frame_id = "map";
    odom.header.stamp = stamp;
    odom.child_frame_id = child;
    auto & pose = odom.pose.pose;
    pose.position.x = pos[0];
    pose.position.y = pos[1];
    pose.position.z = pos[2];
    pose.orientation.w = quat[0];
    pose.orientation.x = quat[1];
    pose.orientation.y = quat[2];
    pose.orientation.z = quat[3];
    const auto v = sim_.velocity(slot);
    auto & twist = odom.twist.twist;
    twist.angular.x = v[0];
    twist.angular.y = v[1];
    twist.angular.z = v[2];
    twist.linear.x = v[3];
    twist.linear.y = v[4];
    twist.linear.z = v[5];
    return odom;
  }

  void publishPhase() {
    if (match_) match_->publish(rclcpp::Time(std::llround(sim_.data()->time*1e9),RCL_ROS_TIME),true);
  }

  bool acceptMotion() const {
    return !paused_ && sim_.mobile() && !(sim_.sentry() && sim_.sentry()->manual());
  }

  void connectSentry(rclcpp::Node & node, Sentry * arm) {
    joints_ = node.create_publisher<Joints>("/joint_states", 5);
    folded_ = node.create_publisher<Scalar>("/gimbal/fold_state", 5);
    auto number = [&](const char * topic, auto action) {
      inputs_.push_back(node.create_subscription<Scalar>(topic, 1,
          [this, action](const Scalar & msg) { if (acceptMotion()) action(msg.data); }));
    };
    auto flag = [&](const char * topic, auto action) {
      inputs_.push_back(node.create_subscription<Flag>(topic, 1,
          [this, action](const Flag & msg) { if (acceptMotion()) action(msg.data); }));
    };
    auto mode = [&](const char * topic, auto action, bool chassis) {
      inputs_.push_back(node.create_subscription<Text>(topic, 1,
          [this, action, logger=node.get_logger(), topic, chassis, arm](const Text & msg) {
            if (chassis && msg.data == "stop" && arm->manual()) arm->setManual(false);
            if (acceptMotion() && !action(msg.data))
              RCLCPP_WARN(logger, "Invalid mode on %s: %s", topic, msg.data.c_str());
          }));
    };
    mode("/chassis/mode", [arm](const std::string & s) { return arm->mode(s); }, true);
    flag("/chassis/spin_enable", [arm](bool on) { arm->mode(on ? "spin" : "normal"); });
    number("/chassis/spin_speed", [arm](double x) { arm->spinSpeed(x); });
    mode("/gimbal/big_yaw/mode", [arm](const std::string & s) { return arm->bigMode(s); }, false);
    number("/gimbal/big_yaw/cmd_pos", [arm](double x) { arm->yaw(true, false, x); });
    number("/gimbal/big_yaw/cmd_vel", [arm](double x) { arm->yaw(true, true, x); });
    number("/gimbal/small_yaw/cmd_pos", [arm](double x) { arm->yaw(false, false, x); });
    number("/gimbal/small_yaw/cmd_vel", [arm](double x) { arm->yaw(false, true, x); });
    number("/gimbal/pitch/cmd_pos", [arm](double x) { arm->pitch(x); });
    flag("/gimbal/fold", [arm](bool x) { arm->fold(x ? 1 : 0); });
    number("/gimbal/fold_ratio", [arm](double x) { arm->fold(x); });
  }

  void publishJoints(const rclcpp::Time & stamp) {
    Joints msg;
    msg.header.stamp = stamp;
    const auto * m = sim_.model();
    const auto * d = sim_.data();
    for (int i = 0; i < m->njnt; ++i) {
      if (m->jnt_type[i] != mjJNT_HINGE ||
          m->body_rootid[m->jnt_bodyid[i]] != sim_.baseBody()) continue;
      msg.name.emplace_back(mj_id2name(m, mjOBJ_JOINT, i));
      msg.position.push_back(d->qpos[m->jnt_qposadr[i]]);
      msg.velocity.push_back(d->qvel[m->jnt_dofadr[i]]);
      msg.effort.push_back(d->qfrc_applied[m->jnt_dofadr[i]]);
    }
    joints_->publish(msg);
    Scalar state;
    state.data = sim_.sentry()->foldRatio();
    folded_->publish(state);
  }

  void publishFrames(const rclcpp::Time & stamp) {
    const auto * m = sim_.model();
    const auto * d = sim_.data();
    std::vector<geometry_msgs::msg::TransformStamped> frames;
    auto relative = [&](const char * parent, const double * origin, const double * orientation,
                        const char * child, const double * position, const double * quat) {
      double inv[4], offset[3], local[3], rotation[4];
      mju_negQuat(inv, orientation);
      mju_sub3(offset, position, origin);
      mju_rotVecQuat(local, offset, inv);
      mju_mulQuat(rotation, inv, quat);
      auto & msg = frames.emplace_back();
      msg.header.stamp = stamp;
      msg.header.frame_id = parent;
      msg.child_frame_id = child;
      auto & t = msg.transform;
      t.translation.x = local[0]; t.translation.y = local[1]; t.translation.z = local[2];
      t.rotation.w = rotation[0]; t.rotation.x = rotation[1];
      t.rotation.y = rotation[2]; t.rotation.z = rotation[3];
    };
    if (sim_.sentry()) {
      const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
      for (int i = 1; i < m->nbody; ++i) {
        if (i == base || m->body_rootid[i] != base) continue;
        const int parent = m->body_parentid[i];
        relative(mj_id2name(m, mjOBJ_BODY, parent), d->xpos+3*parent, d->xquat+4*parent,
                 mj_id2name(m, mjOBJ_BODY, i), d->xpos+3*i, d->xquat+4*i);
      }
    }
    double lidar[4], imu[4];
    mju_mat2Quat(lidar, d->site_xmat+9*lidar_site_);
    mju_mat2Quat(imu, d->site_xmat+9*imu_site_);
    const int owner = sim_.sentry() ? m->site_bodyid[lidar_site_] : mj_name2id(m,mjOBJ_BODY,"base_link");
    relative(mj_id2name(m,mjOBJ_BODY,owner), d->xpos+3*owner, d->xquat+4*owner,
             "livox_frame", d->site_xpos+3*lidar_site_, lidar);
    if (sim_.sentry())
      relative("livox_frame", d->site_xpos+3*lidar_site_, lidar, "imu_frame", d->site_xpos+3*imu_site_, imu);
    else
      relative("base_link", d->qpos, d->qpos+3, "imu_frame", d->site_xpos+3*imu_site_, imu);
    tf_.sendTransform(frames);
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

  std::vector<rclcpp::SubscriptionBase::SharedPtr> inputs_;
  rclcpp::Publisher<Joints>::SharedPtr joints_;
  rclcpp::Publisher<Scalar>::SharedPtr folded_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_alias_;
  int imu_site_{};
  std::unique_ptr<LidarScene> scene_;
  int lidar_site_{};
  std::unique_ptr<Mid360> mid360_;
  std::unique_ptr<ScanWorker> worker_;
  Mid360::Pose previous_pose_{};
  bool tracing_{};
  rclcpp::Publisher<Mid360::Cloud>::SharedPtr livox_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  Simulation & sim_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<Scalar>::SharedPtr lift_;
  rclcpp::Publisher<Scalar>::SharedPtr extension_;
  bool paused_{};
  std::unique_ptr<MatchBridge> match_;
  Path trajectory_;
  rclcpp::Publisher<Clock>::SharedPtr clock_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  std::vector<rclcpp::Publisher<Odom>::SharedPtr> robot_odom_;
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
  const auto robot = node->declare_parameter<std::string>("robot", "auto");
  if (robot != "auto" && robot != "sentry" && robot != "fixed")
    throw std::invalid_argument("Unknown robot: " + robot);
  const bool moving = robot == "sentry" ||
      (robot == "auto" && world != "clearance_fixture" && look == "auto" && !exclude_ring);
  if (moving && (world == "clearance_fixture" || look != "auto" || exclude_ring))
    throw std::invalid_argument("Moving MA27 requires a match or terrain world and appearance:=auto without ring override");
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
  auto cfg = moving ? readSentryConfig(*node) : SentryConfig{};
  const bool teams = node->declare_parameter("teams", false) && moving &&
                     (world == "RMUL2027" || world == "RMUC2027");
  const bool match = node->declare_parameter("competition",false);
  if (match && (!teams || world != "RMUC2027"))
    throw std::invalid_argument("Match mode requires RMUC2027 and articulated teams");
  if (match && node->declare_parameter("demo_navigation",false)) cfg.frame = "world";
  const auto team = teams ? readTeamConfig(*node, world) : TeamConfig{};
  const auto suffix = teams ? "_3v3.xml" : (moving ? "_sentry.xml" : ".xml");
  Simulation sim(share + "/models/" + world + suffix, appearance,
                 moving ? &cfg : nullptr, teams ? &team : nullptr);
  if (match) {
    sim.enableMatch(readMatchConfig(*node));
    RCLCPP_INFO(node->get_logger(),"RMUC training | %d seconds | S7 + I3 + I4 per team",
                sim.match()->cfg.seconds);
  }
  if (teams) RCLCPP_INFO(node->get_logger(), "3v3 | navigation: %s | 5 patrols at %.2f m/s",
                         sim.robotName().c_str(), team.speed);
  RCLCPP_INFO(node->get_logger(), "robot: %s", moving ? "articulated MA27" : look.c_str());
  const bool profile = node->declare_parameter("profile", false);
  const auto presentation = node->declare_parameter<std::string>("presentation", "auto");
  const bool gpu_culling = node->declare_parameter("gpu_culling", false);
  const bool fullscreen = node->declare_parameter("fullscreen", false);
  // Build the sensor scene before displaying a window that cannot yet repaint.
  Bridge bridge(*node, sim, share);
  std::unique_ptr<Viewer> viewer;
  if (!headless)
    viewer = std::make_unique<Viewer>(sim.model(), presentation, profile, gpu_culling, fullscreen);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  RCLCPP_INFO(node->get_logger(), "MuJoCo %s | %s | %s", mj_versionString(), world.c_str(),
              headless ? "headless" : "viewer");
  if (viewer) {
    const std::string gpu = viewer->renderer();
    RCLCPP_INFO(node->get_logger(), "OpenGL renderer: %s", gpu.c_str());
    if (gpu.find("llvmpipe") != std::string::npos || gpu.find("softpipe") != std::string::npos)
      RCLCPP_WARN(node->get_logger(), "Software rendering detected. Check GPU drivers / PRIME offload.");
  }
  using Wall = std::chrono::steady_clock;
  Viewer::Shared state;
  std::atomic<bool> stop{false};
  auto simulate = [&] {
    auto next_step = Wall::now();
    auto report = next_step;
    unsigned steps = 0;
    Wall::duration physics{}, publish{};
    while (!stop.load() && rclcpp::ok()) {
      const auto now = Wall::now();
      if (now < next_step) {
        std::this_thread::sleep_until(next_step);
        continue;
      }
      // Bound wall-time debt, never skip a physics tick or change dt.
      next_step = std::max(next_step, now - 20ms) + 1ms;
      {
        std::unique_lock<std::mutex> lock(state.mutex);
        state.acquired.wait(lock, [&] { return !state.requested.load(); });
        executor.spin_some();
        state.paused = bridge.paused();
        if (state.paused) {
          next_step = Wall::now() + 1ms;
        } else {
          const auto start = profile ? Wall::now() : now;
          const auto tick = std::llround(sim.data()->time * 1000) + 1;
          sim.step(tick % 5 == 0);
          const auto integrated = profile ? Wall::now() : now;
          bridge.publish();
          if (profile) {
            physics += integrated - start;
            publish += Wall::now() - integrated;
            ++steps;
          }
        }
      }
      if (profile && now - report >= 3s) {
        const double seconds = std::chrono::duration<double>(now - report).count();
        const auto view = viewer ? viewer->takeStats() : Viewer::Stats{};
        const double frames = std::max(1u, view.frames);
        const auto draw = view.prepare_ms + view.render_ms + view.swap_ms;
        const double n = std::max(1u, steps);
        RCLCPP_INFO(node->get_logger(),
            "perf | %.1f FPS | view %.1f ms/frame | RTF %.3f | physics %.0f us/step | "
            "publish+wait %.0f us/step | lidar %.1f ms/scan",
            view.frames/seconds, draw/frames, steps/(1000.*seconds),
            std::chrono::duration<double, std::micro>(physics).count()/n,
            std::chrono::duration<double, std::micro>(publish).count()/n, bridge.scanCost());
        if (viewer && view.frames) {
          RCLCPP_INFO(node->get_logger(),
              "viewer | prepare %.2f | render %.2f | swap %.2f ms/frame | GPU %.2f ms (%u samples) | "
              "mesh %.2f Mtri | skipped %.2f Mtri",
              view.prepare_ms/frames, view.render_ms/frames, view.swap_ms/frames,
              view.gpu_samples ? view.gpu_ms/view.gpu_samples : -1., view.gpu_samples,
              (view.mesh_faces - view.skipped) / frames / 1e6, view.skipped / frames / 1e6);
        }
        report = now;
        steps = 0;
        physics = publish = Wall::duration::zero();
      }
    }
  };
  if (!viewer) {
    simulate();
    return;
  }

  // GLFW events and the OpenGL context stay on the main thread.
  std::exception_ptr failure;
  std::thread physics([&] {
    try {
      simulate();
    } catch (...) {
      failure = std::current_exception();
    }
    stop.store(true);
  });
  try {
    auto deadline = Wall::now();
    while (!stop.load() && rclcpp::ok()) {
      if (!viewer->draw(sim, state)) break;
      const auto end = Wall::now();
      deadline = std::max(deadline + 16667us, end);
      std::this_thread::sleep_until(deadline);
    }
  } catch (...) {
    stop.store(true);
    physics.join();
    throw;
  }
  stop.store(true);
  physics.join();
  if (failure) std::rethrow_exception(failure);
}

int main(int argc, char ** argv) {
  if (argc == 2 && std::string(argv[1]) == "--probe-renderer") {
    const auto renderer = Viewer::probeRenderer();
    if (renderer.empty()) return 1;
    std::puts(renderer.c_str());
    return 0;
  }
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
