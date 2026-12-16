#include "simulation.hpp"

#include <stdexcept>

Simulation::Simulation(const std::string & file) {
  char error[1024]{};
  model_.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
  if (!model_) throw std::runtime_error(file + ": " + error);
  base_ = mj_name2id(model(), mjOBJ_BODY, "base_link");
  if (base_ < 1 || model()->nq != 7 || model()->nsensordata != 6 || model()->opt.timestep != 0.001)
    throw std::runtime_error("Expected one free chassis, accelerometer + gyro and 1 ms steps");
  const char * names[] = {"fl", "fr", "rl", "rr"};
  for (size_t i = 0; i < wheels_.size(); ++i) {
    wheels_[i] = mj_name2id(model(), mjOBJ_GEOM, names[i]);
    if (wheels_[i] < 0 || model()->geom_bodyid[wheels_[i]] != base_)
      throw std::runtime_error(std::string("Expected wheel support on base_link: ") + names[i]);
  }
  data_.reset(mj_makeData(model()));
  if (!data_) throw std::bad_alloc();
  reset();
}

void Simulation::reset() {
  const int spawn = mj_name2id(model(), mjOBJ_KEY, "spawn");
  if (spawn >= 0) mj_resetDataKeyframe(model(), data(), spawn);
  else mj_resetData(model(), data());
  drive_ = {};
  mj_forward(model(), data());
}

void Simulation::command(Command target) {
  drive_.command(target, data()->time);
}

std::array<double, 6> Simulation::velocity() const {
  std::array<double, 6> v;
  mj_objectVelocity(model(), data(), mjOBJ_XBODY, base_, v.data(), 1);
  return v;
}

void Simulation::applyContactForces() {
  auto * d = data();
  const auto * m = model();
  mju_zero(d->qfrc_applied, m->nv);
  const auto v = velocity();
  const auto * rot = d->xmat + 9 * base_;
  const double mass = m->body_mass[base_] / wheels_.size();
  ContactDrive::Vector gravity;
  mju_mulMatTVec3(gravity.data(), rot, m->opt.gravity);
  for (int wheel : wheels_) {
    // Use only the most upward-facing contact per support, even at a slab seam.
    const mjContact * support = nullptr;
    double best = 0.65;
    for (int i = 0; i < d->ncon; ++i) {
      const auto & c = d->contact[i];
      if (c.exclude || c.dist > 0 || (c.geom1 != wheel && c.geom2 != wheel)) continue;
      const double up = c.geom1 == wheel ? -c.frame[2] : c.frame[2];
      if (up > best) {
        best = up;
        support = &c;
      }
    }
    if (!support) continue;
    const auto * r = m->geom_pos + 3 * wheel;
    ContactDrive::Vector normal;
    mju_mulMatTVec3(normal.data(), rot, support->frame);
    const auto local = drive_.force(d->time, {v[3], v[4], v[2]}, r[0], r[1], mass, gravity, normal);
    double force[3];
    mju_mulMatVec3(force, rot, local.data());
    mj_applyFT(m, d, force, nullptr, support->pos, base_, d->qfrc_applied);
  }
}

void Simulation::step() {
  applyContactForces();
  mj_step(model(), data());
  // Recompute contacts, body frames and IMU at the *new* timestamp.
  mj_forward(model(), data());
}
