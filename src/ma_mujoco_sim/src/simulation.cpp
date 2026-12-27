#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

Simulation::Simulation(const std::string & file, Appearance appearance, const SentryConfig * config,
                       const TeamConfig * team) {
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
  const bool six = mj_name2id(model(), mjOBJ_BODY, "peer1_base_link") >= 0;
  if (six != (team != nullptr)) throw std::invalid_argument("Expected matching 3v3 scene and routes");
  if (team) {
    team->validate();
    team_ = *team;
  }
  slide_ = mj_name2id(model(), mjOBJ_JOINT, "extension");
  actuator_ = mj_name2id(model(), mjOBJ_ACTUATOR, "pod_height");
  const bool moving = mj_name2id(model(), mjOBJ_JOINT, "big_yaw_joint") >= 0;
  const int count = six ? static_cast<int>(team_.slots.size()) : 1;
  if (model()->nq != (moving ? 18*count : (hasExtension() ? 8 : 7)) ||
      hasExtension() != (actuator_ >= 0) ||
      (hasExtension() && (model()->jnt_type[slide_] != mjJNT_SLIDE || !model()->jnt_limited[slide_])) ||
      model()->nsensordata != 6 || model()->opt.timestep != 0.001)
    throw std::runtime_error("Unexpected robot dimensions, IMU or timestep");
  data_.reset(mj_makeData(model()));
  if (!data_) throw std::bad_alloc();
  vehicles_.resize(count);
  for (int slot = 0; slot < count; ++slot) {
    auto & robot = vehicles_[slot];
    const std::string prefix = slot ? "peer"+std::to_string(slot)+"_" : "";
    robot.base = mj_name2id(model(), mjOBJ_BODY, (prefix+"base_link").c_str());
    if (robot.base < 1) throw std::runtime_error("Missing robot base: "+prefix);
    const char * names[] = {"fl", "fr", "rl", "rr"};
    for (size_t i = 0; i < robot.wheels.size(); ++i) {
      const int wheel = mj_name2id(model(), mjOBJ_GEOM, (prefix+names[i]).c_str());
      if (wheel < 0 || model()->geom_bodyid[wheel] != robot.base)
        throw std::runtime_error("Expected wheel support on "+prefix+"base_link");
      robot.wheels[i] = wheel;
    }
    if (!moving) continue;
    SentryConfig settings = config ? *config : SentryConfig{};
    if (slot) {
      settings.frame = "world";
      settings.mode = "normal";
      settings.big_mode = "hold_world";
    }
    robot.arm = std::make_unique<Sentry>(model_.get(), data(), settings, prefix);
    if (six) {
      const int color = mj_name2id(model(), mjOBJ_MATERIAL,
          robotName(slot).find("red") == 0 ? "red" : "blue");
      if (color < 0) throw std::runtime_error("Missing team material");
      for (const char * part : {"sentry_chassis", "sentry_yaw2"}) {
        const int mesh = mj_name2id(model(), mjOBJ_MESH, part);
        for (int g = 0; g < model()->ngeom; ++g) {
          if (model()->body_rootid[model()->geom_bodyid[g]] == robot.base &&
              model()->geom_type[g] == mjGEOM_MESH && model()->geom_dataid[g] == mesh)
            model_->geom_matid[g] = color;
        }
      }
    }
  }
  reset();
}

void TeamConfig::validate() const {
  if (!(std::isfinite(speed) && speed > 0 && std::isfinite(arrival) && arrival > 0 &&
        std::isfinite(wait) && wait >= 0 && std::isfinite(stop_distance) && stop_distance > 0))
    throw std::invalid_argument("Invalid patrol speed, arrival radius, wait or stop distance");
  for (size_t i=0; i<slots.size(); ++i) {
    const auto & route = slots[i];
    const auto & p = route.path;
    if (route.name.empty() || p.size() < 6 || p.size()%2 ||
        !std::all_of(p.begin(), p.end(), [](double x){ return std::isfinite(x); }))
      throw std::invalid_argument("Expected spawn x,y,z,yaw and waypoint pairs for "+route.name);
    for (size_t j=0; j<i; ++j) {
      const auto & other = slots[j];
      if (other.name == route.name || std::hypot(p[0]-other.path[0], p[1]-other.path[1]) < .85)
        throw std::invalid_argument("Duplicated vehicle or overlapping spawns: "+route.name);
    }
  }
}

void Simulation::enableMatch(const arena::Config & config) {
  if (robotCount() != 6 || !sentry()) throw std::invalid_argument("Match requires six articulated robots");
  arena::Match::Names names;
  for (size_t i = 0; i < names.size(); ++i) names[i] = robotName(i);
  match_ = std::make_unique<arena::Match>(config,names);
}

void Simulation::updateMatch() {
  arena::Match::Positions positions;
  for (size_t i = 0; i < positions.size(); ++i) {
    const auto * p = data()->xpos + 3*baseBody(i);
    positions[i] = {p[0],p[1],p[2]};
  }
  match_->advance(positions, [this](arena::Point a, arena::Point b, bool facility) {
    // Static collision layer only. Allow a ray to terminate on the target housing.
    const mjtByte groups[mjNGROUP]{0,0,0,1,0,0};
    const double origin[]{a.x,a.y,a.z};
    double dir[]{b.x-a.x,b.y-a.y,b.z-a.z};
    const double length = mju_normalize3(dir);
    if (length < .01) return true;
    int geom = -1;
    const double hit = mj_ray(model(),data(),origin,dir,groups,1,-1,&geom);
    return hit < 0 || hit >= length - (facility ? .68 : .04);
  });
}

void Simulation::reset() {
  if (match_) enableMatch(match_->cfg);
  const int spawn = mj_name2id(model(), mjOBJ_KEY, "spawn");
  if (spawn >= 0) mj_resetDataKeyframe(model(), data(), spawn);
  else mj_resetData(model(), data());
  target_ = 0;
  for (size_t slot=0; slot<robotCount(); ++slot) {
    auto & robot = vehicles_[slot];
    robot.drive = {};
    robot.waypoint = 4;
    robot.override_until = 0;
    robot.depart = .45;  // let the supports settle
    if (robotCount() == 1) continue;
    const auto & p = team_.slots[slot].path;
    double * q = data()->qpos + model()->jnt_qposadr[model()->body_jntadr[robot.base]];
    mju_copy3(q, p.data());
    const double z[3]{0,0,1};
    mju_axisAngle2Quat(q+3, z, p[3]);
  }
  if (sentry()) {
    for (auto & robot : vehicles_) robot.arm->reset();
  } else mj_forward(model(), data());
}

void Simulation::command(Command target) {
  if (!mobile()) return;
  if (sentry()) sentry()->command(target);
  else vehicles_.front().drive.command(target, data()->time);
}

void Simulation::overridePatrol(size_t slot, Command target) {
  if (!slot || !match_ || !mobile(slot)) return;
  auto & robot = vehicles_.at(slot);
  robot.override_cmd = target;
  robot.override_until = data()->time + .25;
}

void Simulation::patrol(size_t slot) {
  auto & robot = vehicles_[slot];
  if (data()->time < robot.override_until) {
    robot.arm->command(robot.override_cmd);
    return;
  }
  const auto & path = team_.slots[slot].path;
  const auto * pos = data()->xpos + 3*robot.base;
  const double dx = path[robot.waypoint]-pos[0], dy = path[robot.waypoint+1]-pos[1];
  const double distance = std::hypot(dx,dy);
  Command target{};
  if (data()->time >= robot.depart) {
    if (distance <= team_.arrival) {
      robot.waypoint = robot.waypoint == 0 ? 4 : robot.waypoint+2;
      if (robot.waypoint >= path.size()) robot.waypoint = 0;
      robot.depart = data()->time + team_.wait;
    } else {
      const double ux = dx/distance, uy = dy/distance;
      double speed = std::min(team_.speed, 2.0*distance);
      // Yield in the travel corridor only, so the vehicle can still back away.
      for (const auto & other : vehicles_) {
        if (other.base == robot.base) continue;
        const auto * p = data()->xpos + 3*other.base;
        const double x = p[0]-pos[0], y = p[1]-pos[1];
        if (x*ux+y*uy <= 0 || std::abs(x*uy-y*ux) > .8) continue;
        speed = std::min(speed, std::max(0., 2.*(std::hypot(x,y)-team_.stop_distance)));
      }
      target = {ux*speed, uy*speed, 0};
    }
  }
  robot.arm->command(target);
}

void Simulation::setExtension(double fraction) {
  if (hasExtension() && std::isfinite(fraction)) target_ = std::clamp(fraction, 0., 1.);
}

double Simulation::extension() const {
  return hasExtension() ? data()->qpos[model()->jnt_qposadr[slide_]] : 0.;
}

std::array<double, 6> Simulation::velocity(size_t slot) const {
  std::array<double, 6> v;
  mj_objectVelocity(model(), data(), mjOBJ_XBODY, baseBody(slot), v.data(), 1);
  return v;
}

void Simulation::applyContactForces(size_t slot) {
  auto & robot = vehicles_[slot];
  const int base = robot.base;
  auto * d = data();
  const auto * m = model();
  const auto v = velocity(slot);
  if (robot.arm) robot.arm->step(robot.drive, v);
  const auto * rot = d->xmat + 9 * base;
  const double mass = m->body_subtreemass[base] / robot.wheels.size();
  ContactDrive::Vector gravity, com;
  double offset[3];
  mju_sub3(offset, d->subtree_com + 3 * base, d->xpos + 3 * base);
  mju_mulMatTVec3(com.data(), rot, offset);
  mju_mulMatTVec3(gravity.data(), rot, m->opt.gravity);
  ContactDrive::Vector rigid_offset = com;
  if (robot.arm) {
    // Free-joint translation bias includes gravity and centripetal effects of all
    // moving links. A world-stabilized turret does not spin with the chassis.
    mju_mulMatTVec3(gravity.data(), rot, d->qfrc_bias + m->jnt_dofadr[m->body_jntadr[base]]);
    for (auto & a : gravity) a /= -m->body_subtreemass[base];
    rigid_offset = {};
  }
  for (int wheel : robot.wheels) {
    // Use only the most upward-facing contact per support, even at a slab seam.
    const mjContact * support = nullptr;
    double best = 0.65;
    for (int i = 0; i < d->ncon; ++i) {
      const auto & c = d->contact[i];
      if (c.exclude || c.dist > 0 || (c.geom1 != wheel && c.geom2 != wheel)) continue;
      // Inter-robot collisions should never supply ground traction.
      const int other = c.geom1 == wheel ? c.geom2 : c.geom1;
      if (robotCount() > 1 && (other < 0 || m->body_rootid[m->geom_bodyid[other]] != 0)) continue;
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
    const auto local = robot.drive.force(d->time, {v[3], v[4], v[2]}, r[0], r[1], share, gravity, normal, rigid_offset);
    double force[3];
    mju_mulMatVec3(force, rot, local.data());
    mj_applyFT(m, d, force, nullptr, support->pos, base, d->qfrc_applied);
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

void Simulation::step(bool sample_imu) {
  mju_zero(data()->qfrc_applied, model()->nv);
  for (size_t slot=0; slot<robotCount(); ++slot) {
    if (!mobile(slot)) {
      auto * arm = vehicles_[slot].arm.get();
      if (arm->manual()) arm->setManual(false);
      arm->mode("normal");
      arm->command({});
    } else if (slot) patrol(slot);
    applyContactForces(slot);
  }
  if (hasExtension()) applyExtension();
  const auto * m = model();
  auto * d = data();
  if (m->opt.integrator == mjINT_RK4) {
    mj_step(m, d);
    mj_forward(m, d);
  } else {
    // step1 at the end of the previous tick already computed the current
    // contacts and velocities. Only controls and applied forces have changed.
    if (d->time == 0) mj_step1(m, d);
    mj_step2(m, d);
    mj_step1(m, d);
    // Match the original post-integration acceleration at the IMU timestamp
    // without repeating collision detection, kinematics or mass factorization.
    if (sample_imu) mj_forwardSkip(m, d, mjSTAGE_VEL, 0);
  }
  if (match_ && std::llround(d->time*1000) % 100 == 0) updateMatch();
}
