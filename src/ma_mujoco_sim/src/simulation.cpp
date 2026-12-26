#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

Simulation::Simulation(const std::string & file, Appearance appearance, const SentryConfig * config) {
  char error[1024]{};
  const bool finished = appearance == Appearance::Realistic;
  if (appearance != Appearance::Original) {
    // Override just the assembly include for this load, never mutate the shared scene files.
    const auto dir = std::filesystem::path(file).parent_path() / "robots/ma27" /
                     (finished ? "appearance" : "no_ring");
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    const int status = mj_addFileVFS(&vfs, dir.c_str(), "assembly.xml");
    if (!status) model_.reset(mj_loadXML(file.c_str(), &vfs, error, sizeof(error)));
    mj_deleteVFS(&vfs);
    if (status) throw std::runtime_error("Missing comparison assembly: " + dir.string());
  } else {
    model_.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
  }
  if (!model_) throw std::runtime_error(file + ": " + error);
  if (appearance != Appearance::Original && mj_name2id(model(), mjOBJ_MESH, "ma27_no_ring") < 0)
    throw std::invalid_argument("CAD and realistic appearances require a fixed MA27 world");
  if (finished && mj_name2id(model(), mjOBJ_MATERIAL, "finish_panel") < 0)
    throw std::runtime_error("MA27 finish assets missing");
  base_ = mj_name2id(model(), mjOBJ_BODY, "base_link");
  slide_ = mj_name2id(model(), mjOBJ_JOINT, "extension");
  actuator_ = mj_name2id(model(), mjOBJ_ACTUATOR, "pod_height");
  const bool moving = mj_name2id(model(), mjOBJ_JOINT, "big_yaw_joint") >= 0;
  if (base_ < 1 || model()->nq != (moving ? 18 : (hasExtension() ? 8 : 7)) ||
      hasExtension() != (actuator_ >= 0) ||
      (hasExtension() && (model()->jnt_type[slide_] != mjJNT_SLIDE || !model()->jnt_limited[slide_])) ||
      model()->nsensordata != 6 || model()->opt.timestep != 0.001)
    throw std::runtime_error("Expected free base, optional clearance fixture, IMU and 1 ms steps");
  const char * names[] = {"fl", "fr", "rl", "rr"};
  for (size_t i = 0; i < wheels_.size(); ++i) {
    wheels_[i] = mj_name2id(model(), mjOBJ_GEOM, names[i]);
    if (wheels_[i] < 0 || model()->geom_bodyid[wheels_[i]] != base_)
      throw std::runtime_error(std::string("Expected wheel support on base_link: ") + names[i]);
  }
  data_.reset(mj_makeData(model()));
  if (!data_) throw std::bad_alloc();
  if (moving) sentry_ = std::make_unique<Sentry>(model_.get(), data(), config ? *config : SentryConfig{});
  reset();
}

void Simulation::reset() {
  const int spawn = mj_name2id(model(), mjOBJ_KEY, "spawn");
  if (spawn >= 0) mj_resetDataKeyframe(model(), data(), spawn);
  else mj_resetData(model(), data());
  drive_ = {};
  target_ = 0;
  if (sentry_) sentry_->reset();
  else mj_forward(model(), data());
}

void Simulation::command(Command target) {
  if (sentry_) sentry_->command(target);
  else drive_.command(target, data()->time);
}

void Simulation::setExtension(double fraction) {
  if (hasExtension() && std::isfinite(fraction)) target_ = std::clamp(fraction, 0., 1.);
}

double Simulation::extension() const {
  return hasExtension() ? data()->qpos[model()->jnt_qposadr[slide_]] : 0.;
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
  if (sentry_) sentry_->step(drive_, v);
  const auto * rot = d->xmat + 9 * base_;
  const double mass = m->body_subtreemass[base_] / wheels_.size();
  ContactDrive::Vector gravity, com;
  double offset[3];
  mju_sub3(offset, d->subtree_com + 3 * base_, d->xpos + 3 * base_);
  mju_mulMatTVec3(com.data(), rot, offset);
  mju_mulMatTVec3(gravity.data(), rot, m->opt.gravity);
  ContactDrive::Vector rigid_offset = com;
  if (sentry_) {
    // Free-joint translation bias includes gravity and centripetal effects of all
    // moving links. A world-stabilized turret does not spin with the chassis.
    mju_mulMatTVec3(gravity.data(), rot, d->qfrc_bias);
    for (auto & a : gravity) a /= -m->body_subtreemass[base_];
    rigid_offset = {};
  }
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
    // Bilinear shares on the symmetric support rectangle make the resultant
    // pass through the projected COM instead of introducing a yaw torque.
    const double share = mass * (1 + com[0] / r[0]) * (1 + com[1] / r[1]);
    const auto local = drive_.force(d->time, {v[3], v[4], v[2]}, r[0], r[1], share, gravity, normal, rigid_offset);
    double force[3];
    mju_mulMatVec3(force, rot, local.data());
    mj_applyFT(m, d, force, nullptr, support->pos, base_, d->qfrc_applied);
  }
}

void Simulation::applyExtension() {
  // Slew the reference, never the actual joint. Bound spring preload when a
  // ceiling blocks travel so clearing it cannot release a full-stroke error.
  const auto * range = model()->jnt_range + 2 * slide_;
  const double goal = range[0] + target_ * (range[1] - range[0]);
  const double delta = .08 * model()->opt.timestep;
  double & ref = data()->ctrl[actuator_];
  ref = std::clamp(ref + std::clamp(goal - ref, -delta, delta),
                   extension() - .003, extension() + .003);
  const int dof = model()->jnt_dofadr[slide_];
  data()->qfrc_applied[dof] = data()->qfrc_bias[dof];
}

void Simulation::step() {
  applyContactForces();
  if (hasExtension()) applyExtension();
  mj_step(model(), data());
  // Recompute contacts, body frames and IMU at the *new* timestamp.
  mj_forward(model(), data());
}
