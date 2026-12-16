#include "contact_drive.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

void ContactDrive::command(Command target, double time) {
  if (!std::isfinite(target.x) || !std::isfinite(target.y) || !std::isfinite(target.yaw))
    target = {};
  const double scale = 1.0 / std::max(1.0, std::hypot(target.x, target.y) / 2.0);
  target_ = {target.x * scale, target.y * scale, std::clamp(target.yaw, -4.0, 4.0)};
  expires_ = time + 0.2;
}

ContactDrive::Vector ContactDrive::force(double time, Command velocity, double rx, double ry,
                                         double supported_mass, const Vector & gravity,
                                         const Vector & unit_normal) const {
  const Command target = time < expires_ ? target_ : Command{};
  const double yaw_error = target.yaw - velocity.yaw;
  Vector accel{12 * (target.x - velocity.x - ry * yaw_error) - gravity[0],
               12 * (target.y - velocity.y + rx * yaw_error) - gravity[1], -gravity[2]};
  // Only the contact solver supplies the normal force.
  const double normal = std::inner_product(accel.begin(), accel.end(), unit_normal.begin(), 0.0);
  for (size_t i = 0; i < accel.size(); ++i) accel[i] -= normal * unit_normal[i];
  const double scale = supported_mass / std::max(1.0, std::hypot(accel[0], accel[1], accel[2]) / 5.0);
  for (double & value : accel) value *= scale;
  return accel;
}
