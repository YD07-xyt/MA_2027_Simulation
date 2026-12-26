#pragma once

#include <array>
#include <optional>

struct Command {
  double x{}, y{}, yaw{};
};

// All vectors are in the chassis frame. Time is simulation time in seconds.
class ContactDrive {
 public:
  using Vector = std::array<double, 3>;

  void command(Command target, double time, double max_speed = 2, double max_yaw = 4,
               std::optional<double> reference_rate = std::nullopt);
  Vector force(double time, Command velocity, double rx, double ry, double supported_mass,
               const Vector & gravity, const Vector & unit_normal, const Vector & com = {}) const;

 private:
  std::optional<double> reference_rate_;
  Command target_;
  double expires_{};
};
