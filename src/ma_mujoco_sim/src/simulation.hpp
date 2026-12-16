#pragma once

#include "contact_drive.hpp"

#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <string>

class Simulation {
 public:
  explicit Simulation(const std::string & file);
  void reset();
  void step();
  void command(Command target);
  const mjModel * model() const { return model_.get(); }
  mjData * data() const { return data_.get(); }
  std::array<double, 6> velocity() const;  // angular, linear; both in base_link

 private:
  void applyContactForces();
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int base_;
  std::array<int, 4> wheels_;
  ContactDrive drive_;
};
