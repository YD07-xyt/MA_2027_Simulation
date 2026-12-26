#pragma once

#include "sentry.hpp"

#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <string>

enum class Appearance { Original, Cad, Realistic };

class Simulation {
 public:
  explicit Simulation(const std::string & file, Appearance appearance = Appearance::Original,
                      const SentryConfig * config = nullptr);
  Sentry * sentry() const { return sentry_.get(); }
  void reset();
  void step();
  void command(Command target);
  bool hasExtension() const { return slide_ >= 0; }
  void setExtension(double fraction);
  double extension() const;  // actual slide position, metres
  double extensionTarget() const { return target_; }  // fraction of travel
  const mjModel * model() const { return model_.get(); }
  mjData * data() const { return data_.get(); }
  std::array<double, 6> velocity() const;  // angular, linear; both in base_link

 private:
  void applyContactForces();
  void applyExtension();
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int base_, slide_, actuator_;
  double target_{};
  std::array<int, 4> wheels_;
  ContactDrive drive_;
  std::unique_ptr<Sentry> sentry_;
};
