#include "contact_drive.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

void ContactDrive::command(Command target, double time, double max_speed, double max_yaw,
                           std::optional<double> reference_rate) {
  reference_rate_ = reference_rate;
  if (!std::isfinite(target.x) || !std::isfinite(target.y) || !std::isfinite(target.yaw))
    target = {};
  const double scale = 1.0 / std::max(1.0, std::hypot(target.x, target.y) / max_speed);
  target_ = {target.x * scale, target.y * scale, std::clamp(target.yaw, -max_yaw, max_yaw)};
  expires_ = time + 0.2;
}

ContactDrive::Vector ContactDrive::force(double time, Command velocity, double rx, double ry,
                                         double supported_mass, const Vector & gravity,
                                         const Vector & unit_normal, const Vector & com) const {
  const Command target = time < expires_ ? target_ : Command{};
  const double yaw_error = target.yaw - velocity.yaw;
  // The commanded twist is at base_link. Include the centripetal acceleration
  // of the offset COM as well as the rotation of the reference velocity.
  const double w2 = velocity.yaw * velocity.yaw;
  const double rotation = reference_rate_.value_or(velocity.yaw);
  Vector accel{12 * (target.x - velocity.x - ry * yaw_error) - rotation * target.y - w2 * com[0] - gravity[0],
               12 * (target.y - velocity.y + rx * yaw_error) + rotation * target.x - w2 * com[1] - gravity[1],
               -gravity[2]};
  // Only the contact solver supplies the normal force.
  const double normal = std::inner_product(accel.begin(), accel.end(), unit_normal.begin(), 0.0);
  for (size_t i = 0; i < accel.size(); ++i) accel[i] -= normal * unit_normal[i];
  const double scale = supported_mass / std::max(1.0, std::hypot(accel[0], accel[1], accel[2]) / 5.0);
  for (double & value : accel) value *= scale;
  return accel;
}
