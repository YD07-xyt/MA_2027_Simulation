#include "mid360.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

Mid360::Mid360(const LidarScene & scene, const std::string & pattern, const mjModel * model, const mjData * data)
    : scene_(scene), data_(data) {
  std::ifstream file(pattern, std::ios::binary | std::ios::ate);
  if (!file || file.tellg() != 800000 * 4) throw std::runtime_error("Invalid Mid360 pattern: " + pattern);
  std::vector<unsigned char> bytes(file.tellg());
  file.seekg(0);
  if (!file.read(reinterpret_cast<char *>(bytes.data()), bytes.size()))
    throw std::runtime_error("Incomplete Mid360 pattern");
  auto radians = [&](size_t i) { return (bytes[i] + 256 * bytes[i+1]) * (2 * M_PI / 65536); };
  directions_.reserve(bytes.size() / 4);
  for (size_t i = 0; i < bytes.size(); i += 4) {
    const double az = radians(i), zenith = radians(i+2);
    directions_.push_back({std::sin(zenith) * std::cos(az), std::sin(zenith) * std::sin(az),
                           std::cos(zenith)});
  }
  // These opaque surfaces and the optical centre share a rigid frame even
  // during extension. Cache their first intersections in scan-pattern order.
  const int site = mj_name2id(model, mjOBJ_SITE, "livox_frame");
  if (site < 0) throw std::runtime_error("Missing Livox site");
  if (mj_name2id(model, mjOBJ_BODY, "sensor_pod") < 0) {
    // Cache only the geometry on the lidar carrier. Index each independently
    // moving mesh once in body coordinates, then transform the rays each tick.
    const bool articulated = mj_name2id(model, mjOBJ_BODY, "big_yaw_link") >= 0;
    if (articulated) {
      const int base = mj_name2id(model, mjOBJ_BODY, "base_link");
      for (int b = 1; b < model->nbody; ++b) {
        if (model->body_rootid[b] != base || b == model->site_bodyid[site]) continue;
        for (int g = model->body_geomadr[b]; g < model->body_geomadr[b]+model->body_geomnum[b]; ++g) {
          if (model->geom_type[g] != mjGEOM_MESH || model->geom_group[g] != 0) continue;
          moving_.push_back({b, std::make_unique<LidarScene>(model, data, site, b)});
          break;
        }
      }
    }
    LidarScene robot(model, data, site);
    std::vector<LidarScene::Ray> rays;
    constexpr size_t batch = 10000;
    self_ranges_.reserve(directions_.size());
    for (const auto & direction : directions_) {
      auto & ray = rays.emplace_back();
      mju_copy3(ray.origin.data(), data->site_xpos + 3 * site);
      mju_mulMatVec3(ray.direction.data(), data->site_xmat + 9 * site, direction.data());
      if (rays.size() == batch || self_ranges_.size() + rays.size() == directions_.size()) {
        const auto hits = robot.ranges(rays, 40, articulated ? .05f : 0.f);  // Skip the CAD optical dome.
        self_ranges_.insert(self_ranges_.end(), hits.begin(), hits.end());
        rays.clear();
      }
    }
    return;
  }
  // The separate synthetic clearance fixture only has primitive shapes.
  self_ranges_.assign(directions_.size(), std::numeric_limits<float>::infinity());
  for (const char * name : {"tray", "housing"}) {
    const int geom = mj_name2id(model, mjOBJ_GEOM, name);
    if (geom < 0 || model->geom_bodyid[geom] != model->site_bodyid[site])
      throw std::runtime_error("Expected rigid optical mask on sensor pod");
    double mat[9];
    mju_quat2Mat(mat, model->geom_quat + 4 * geom);
    for (size_t i = 0; i < directions_.size(); ++i) {
      double dir[3];
      mju_rotVecQuat(dir, directions_[i].data(), model->site_quat + 4 * site);
      const double hit = mju_rayGeom(model->geom_pos + 3 * geom, mat, model->geom_size + 3 * geom,
                                     model->site_pos + 3 * site, dir, model->geom_type[geom]);
      if (hit >= 0 && hit < self_ranges_[i]) self_ranges_[i] = hit;
    }
  }
}

void Mid360::reset(const Pose & pose, uint64_t elapsed_ticks) {
  if (elapsed_ticks % ticks_per_frame) throw std::invalid_argument("Expected a complete frame boundary");
  previous_ = pose;
  sample_ = elapsed_ticks * kPerTick;
  frame_ = Cloud{};
}

std::optional<Mid360::Cloud> Mid360::step(const Pose & pose) {
  capture(pose, synchronous_);
  return trace(synchronous_);
}

void Mid360::capture(const Pose & pose, Snapshot & out) const {
  out.pose = pose;
  scene_.capturePeers(out.peers);
  out.bodies.resize(moving_.size());
  for (size_t i = 0; i < moving_.size(); ++i) {
    const int b = moving_[i].body;
    mju_copy3(out.bodies[i].pos.data(), data_->xpos + 3*b);
    std::copy_n(data_->xmat + 9*b, 9, out.bodies[i].rotation.begin());
  }
}

std::optional<Mid360::Cloud> Mid360::trace(const Snapshot & snapshot) {
  const auto & pose = snapshot.pose;
  constexpr uint64_t period_ns = 5000;
  if (sample_ % kFrame == 0) {
    frame_ = Cloud{};
    frame_.timebase = sample_ * period_ns;
    frame_.header.stamp.sec = frame_.timebase / 1000000000;
    frame_.header.stamp.nanosec = frame_.timebase % 1000000000;
    frame_.header.frame_id = "livox_frame";
    frame_.points.reserve(kFrame);
  }
  const auto first = sample_ % directions_.size();
  auto & rays = rays_;
  // Shortest-arc normalized interpolation between adjacent physics poses.
  const auto & q0 = previous_.rotation;
  const double sign = mju_dot(q0.data(), pose.rotation.data(), 4) < 0 ? -1 : 1;
  for (size_t i = 0; i < kPerTick; ++i) {
    const double u = double(i) / kPerTick;
    double q[4];
    for (int j = 0; j < 4; ++j) q[j] = (1-u)*q0[j] + u*sign*pose.rotation[j];
    mju_normalize4(q);
    for (int j = 0; j < 3; ++j)
      rays[i].origin[j] = (1-u)*previous_.position[j] + u*pose.position[j];
    mju_rotVecQuat(rays[i].direction.data(), directions_[first+i].data(), q);
  }
  auto ranges = scene_.ranges(rays, 40, 0, &snapshot.peers);
  if (!moving_.empty()) {
    auto & local = local_;
    // Body transforms are sampled at 1 kHz. The map rays retain per-point interpolation.
    for (size_t b = 0; b < moving_.size(); ++b) {
      const auto & mask = moving_[b];
      const auto * rot = snapshot.bodies[b].rotation.data();
      const auto * pos = snapshot.bodies[b].pos.data();
      for (size_t i = 0; i < kPerTick; ++i) {
        double offset[3];
        mju_sub3(offset, rays[i].origin.data(), pos);
        mju_mulMatTVec3(local[i].origin.data(), rot, offset);
        mju_mulMatTVec3(local[i].direction.data(), rot, rays[i].direction.data());
      }
      const auto hits = mask.local->ranges(local, 1.5f);
      for (size_t i = 0; i < kPerTick; ++i)
        if (hits[i] <= ranges[i]) ranges[i] = std::numeric_limits<float>::infinity();
    }
  }
  for (size_t i = 0; i < kPerTick; ++i) {
    if (!std::isfinite(ranges[i]) || ranges[i] < .1f || ranges[i] >= self_ranges_[first+i]) continue;
    const auto & dir = directions_[first+i];
    auto & p = frame_.points.emplace_back();
    // Raw returns in the instantaneous sensor frame, deliberately not deskewed.
    p.x = ranges[i]*dir[0];
    p.y = ranges[i]*dir[1];
    p.z = ranges[i]*dir[2];
    p.offset_time = (sample_ % kFrame + i) * period_ns;
    p.line = (sample_ + i) % 4;
    p.reflectivity = 100;
  }
  previous_ = pose;
  sample_ += kPerTick;
  if (sample_ % kFrame != 0) return std::nullopt;
  frame_.point_num = frame_.points.size();
  return std::move(frame_);
}

sensor_msgs::msg::PointCloud2 Mid360::pointCloud(const Cloud & scan) {
  using Field = sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = scan.header;
  msg.height = 1;
  msg.width = scan.points.size();
  msg.is_dense = true;
  auto field = [&](const char * name, uint8_t type, unsigned size) {
    auto & f = msg.fields.emplace_back();
    f.name = name;
    f.offset = msg.point_step;
    f.datatype = type;
    f.count = 1;
    msg.point_step += size;
  };
  for (auto name : {"x", "y", "z", "intensity"}) field(name, Field::FLOAT32, 4);
  field("tag", Field::UINT8, 1);
  field("line", Field::UINT8, 1);
  field("timestamp", Field::FLOAT64, 8);
  msg.row_step = msg.point_step * msg.width;
  msg.data.resize(msg.row_step);
  auto * dest = msg.data.data();
  for (const auto & p : scan.points) {
    const float fields[] = {p.x, p.y, p.z, float(p.reflectivity)};
    const double ns = double(scan.timebase + p.offset_time);
    std::memcpy(dest, fields, sizeof(fields));
    dest[16] = p.tag;
    dest[17] = p.line;
    std::memcpy(dest + 18, &ns, sizeof(ns));
    dest += msg.point_step;
  }
  return msg;
}
