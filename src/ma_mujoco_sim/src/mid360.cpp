#include "mid360.hpp"

#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

Mid360::Mid360(const LidarScene & scene, const std::string & pattern) : scene_(scene) {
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
}

void Mid360::reset(const Pose & pose) {
  previous_ = pose;
  sample_ = 0;
  frame_ = Cloud{};
}

std::optional<Mid360::Cloud> Mid360::step(const Pose & pose) {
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
  std::vector<LidarScene::Ray> rays(kPerTick);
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
  const auto ranges = scene_.ranges(rays, 40);
  for (size_t i = 0; i < kPerTick; ++i) {
    if (!std::isfinite(ranges[i]) || ranges[i] < .1f) continue;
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
