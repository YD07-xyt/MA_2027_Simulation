#pragma once

#include "sentry.hpp"

#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <string>
#include <vector>

enum class Appearance { Original, Cad, Realistic };

struct TeamConfig {
  struct Route {
    std::string name;
    std::vector<double> path;  // spawn x,y,z,yaw followed by x,y waypoints
  };
  std::array<Route, 6> slots;  // slot zero owns navigation
  double speed{.875}, arrival{.12}, wait{.45}, stop_distance{.95};
  void validate() const;
};

class Simulation {
 public:
  explicit Simulation(const std::string & file, Appearance appearance = Appearance::Original,
                      const SentryConfig * config = nullptr, const TeamConfig * team = nullptr);
  Sentry * sentry() const { return vehicles_.front().arm.get(); }
  size_t robotCount() const { return vehicles_.size(); }
  const std::string & robotName(size_t slot = 0) const { return team_.slots.at(slot).name; }
  int baseBody(size_t slot = 0) const { return vehicles_.at(slot).base; }
  void reset();
  // Position, velocity and contacts always advance. Set sample_imu=false
  // only when the new timestamp's acceleration will not be read.
  void step(bool sample_imu = true);
  void command(Command target);
  bool hasExtension() const { return slide_ >= 0; }
  void setExtension(double fraction);
  double extension() const;  // actual slide position, metres
  double extensionTarget() const { return target_; }  // fraction of travel
  const mjModel * model() const { return model_.get(); }
  mjData * data() const { return data_.get(); }
  std::array<double, 6> velocity(size_t slot = 0) const;

 private:
  struct Vehicle {
    int base{};
    std::array<int, 4> wheels{};
    ContactDrive drive;
    std::unique_ptr<Sentry> arm;
    size_t waypoint{4};
    double depart{};
  };
  void patrol(size_t slot);
  void applyContactForces(size_t slot);
  void applyExtension();
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int slide_, actuator_;
  double target_{};
  TeamConfig team_;
  std::vector<Vehicle> vehicles_;
};
