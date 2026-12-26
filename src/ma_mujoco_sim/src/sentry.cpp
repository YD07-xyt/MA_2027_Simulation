#include "sentry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
double wrap(double v) { return std::atan2(std::sin(v), std::cos(v)); }
double bound(double v, double lim) { return std::clamp(v, -lim, lim); }
bool validMode(const std::string & s) {
  return s == "normal" || s == "spin" || s == "stop" || s == "follow";
}
bool validBig(const std::string & s) {
  return s == "hold_world" || s == "follow_chassis" || s == "position" || s == "velocity";
}
int id(const mjModel * m, mjtObj kind, const char * name) {
  const int i = mj_name2id(m, kind, name);
  if (i < 0) throw std::runtime_error(std::string("Missing MA27 element: ") + name);
  return i;
}
void rpy(double * out, const SentryConfig::Vec & angles) {
  // Extrinsic X, Y, Z, matching URDF. MuJoCo stores wxyz.
  const double x[]{1,0,0}, y[]{0,1,0}, z[]{0,0,1};
  double qx[4], qy[4], qz[4], tmp[4];
  mju_axisAngle2Quat(qx, x, angles[0]);
  mju_axisAngle2Quat(qy, y, angles[1]);
  mju_axisAngle2Quat(qz, z, angles[2]);
  mju_mulQuat(tmp, qz, qy);
  mju_mulQuat(out, tmp, qx);
}
}  // namespace

void SentryConfig::validate() const {
  if (!validMode(mode) || !validBig(big_mode) ||
      (frame != "world" && frame != "base_link" && frame != "big_yaw_link"))
    throw std::invalid_argument("Invalid MA27 mode or velocity_frame");
  for (double x : {key_speed,key_turn,mouse_yaw,mouse_pitch,
                   max_speed,max_yaw,follow_kp,timeout,big_rate,big_accel,small_rate,
                   small_accel,pitch_rate,duration})
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("Expected positive MA27 gains, rates and durations");
  for (auto v : {lidar_xyz,lidar_rpy,imu_xyz,imu_rpy})
    for (double x : v) if (!std::isfinite(x)) throw std::invalid_argument("Invalid extrinsics");
  for (auto limits : {stroke,small,pitch})
    if (!std::isfinite(limits[0]) || !std::isfinite(limits[1]) || limits[0] >= limits[1])
      throw std::invalid_argument("Invalid joint range");
  if (!(std::abs(spin) <= max_yaw && initial_ratio >= 0 && initial_ratio <= 1 &&
        stroke[0] <= clearance && clearance <= stroke[1] &&
        small[0] <= 0 && small[1] >= 0 && pitch[0] <= 0 && pitch[1] >= 0))
    throw std::invalid_argument("Invalid spin, clearance, initial_ratio or neutral pose");
}

Sentry::Axis Sentry::axis(const char * name) const {
  const int j = id(m_, mjOBJ_JOINT, (prefix_+name).c_str());
  return {m_->jnt_qposadr[j], m_->jnt_dofadr[j]};
}

Sentry::Sentry(mjModel * m, mjData * d, const SentryConfig & cfg, const std::string & prefix)
    : m_(m), d_(d), cfg_(cfg), prefix_(prefix),
      base_(id(m, mjOBJ_BODY, (prefix+"base_link").c_str())),
      big_body_(id(m, mjOBJ_BODY, (prefix+"big_yaw_link").c_str())), big_(axis("big_yaw_joint")),
      small_(axis("small_yaw_joint")), fold_(axis("fold_joint")), pitch_(axis("pitch_joint")),
      follower_(axis("follower_joint")), locator_(axis("locator_joint")), coupler_(axis("coupler_joint")) {
  cfg.validate();
  const char * names[] = {"fl", "fr", "rl", "rr"};
  for (int i = 0; i < 4; ++i) {
    support_[i] = id(m, mjOBJ_GEOM, (prefix+names[i]).c_str());
    wheel_[i] = axis(("wheel_" + std::string(names[i]) + "_joint").c_str());
  }
  auto range = [&](const char * name, const SentryConfig::Pair & limits) {
    std::copy_n(limits.begin(), 2, m->jnt_range + 2*id(m, mjOBJ_JOINT, (prefix+name).c_str()));
  };
  range("small_yaw_joint", cfg.small);
  range("fold_joint", cfg.stroke);
  range("pitch_joint", {cfg.stroke[0]+cfg.pitch[0], cfg.stroke[1]+cfg.pitch[1]});
  const int l = id(m, mjOBJ_SITE, (prefix+"livox_frame").c_str());
  const int i = id(m, mjOBJ_SITE, (prefix+"imu_frame").c_str());
  auto * q = m->site_quat + 4*l;
  mju_copy3(m->site_pos + 3*l, cfg.lidar_xyz.data());
  rpy(q, cfg.lidar_rpy);
  double rel[4];
  rpy(rel, cfg.imu_rpy);
  mju_mulQuat(m->site_quat + 4*i, q, rel);
  mju_rotVecQuat(m->site_pos + 3*i, cfg.imu_xyz.data(), q);
  mju_addTo3(m->site_pos + 3*i, cfg.lidar_xyz.data());
  // The compiled MJCF may have classified identity site rotations as translation only.
  m->site_sameframe[l] = m->site_sameframe[i] = 0;
}

double Sentry::position(const char * name) const { return d_->qpos[axis(name).q]; }
double Sentry::heading() const {
  const auto * r = d_->xmat + 9*big_body_;
  return std::atan2(r[3], r[0]);
}
double Sentry::foldRatio() const {
  return std::clamp((cfg_.stroke[1]-d_->qpos[fold_.q])/(cfg_.stroke[1]-cfg_.stroke[0]), 0., 1.);
}

void Sentry::reset() {
  manual_ = false;
  mode_ = cfg_.mode;
  spin_ = cfg_.spin;
  cmd_ = {};
  until_ = pitch_goal_ = 0;
  for (auto * a : {&big_, &small_, &fold_, &pitch_}) {
    a->rate = a->target = a->reference = 0;
    a->velocity = false;
  }
  ratio_ = cfg_.initial_ratio;
  const double angle = cfg_.stroke[1] - ratio_*(cfg_.stroke[1]-cfg_.stroke[0]);
  for (auto * a : {&fold_, &pitch_, &follower_}) d_->qpos[a->q] = angle;
  for (auto * a : {&locator_, &coupler_}) d_->qpos[a->q] = -angle;
  fold_.reference = angle;
  mj_forward(m_, d_);
  bigMode(cfg_.big_mode);
}

bool Sentry::mode(const std::string & value) {
  if (!validMode(value)) return false;
  mode_ = value;
  if (value == "stop") cmd_ = {};
  return true;
}
bool Sentry::bigMode(const std::string & value) {
  if (!validBig(value)) return false;
  big_mode_ = value;
  hold_ = heading();
  big_.target = value == "velocity" ? 0 : d_->qpos[big_.q];
  return true;
}
void Sentry::spinSpeed(double value) {
  if (std::isfinite(value)) spin_ = bound(value, cfg_.max_yaw);
}
void Sentry::yaw(bool big, bool velocity, double value) {
  if (!std::isfinite(value)) return;
  auto & a = big ? big_ : small_;
  if (big) big_mode_ = velocity ? "velocity" : "position";
  a.velocity = velocity;
  a.target = value;
}
void Sentry::fold(double ratio) {
  if (std::isfinite(ratio)) ratio_ = std::clamp(ratio, 0., 1.);
}
void Sentry::pitch(double value) {
  if (std::isfinite(value)) pitch_goal_ = std::clamp(value, cfg_.pitch[0], cfg_.pitch[1]);
}
void Sentry::command(Command target) {
  if (mode_ == "stop" || !std::isfinite(target.x) || !std::isfinite(target.y) ||
      !std::isfinite(target.yaw)) target = {};
  cmd_ = target;
  until_ = d_->time + cfg_.timeout;
}

void Sentry::setManual(bool enabled) {
  if (manual_ == enabled) return;
  manual_ = enabled;
  // Neither controller inherits a latched spin, velocity or stale Twist.
  mode("normal");
  command({});
  bigMode("hold_world");
  yaw(false, false, std::clamp(d_->qpos[small_.q], cfg_.small[0], cfg_.small[1]));
  pitch(d_->qpos[pitch_.q] - d_->qpos[fold_.q]);
}

void Sentry::manualDrive(int forward, int left, int turn, bool fast) {
  if (!manual_) return;
  const double speed = fast ? cfg_.max_speed : std::min(cfg_.max_speed, cfg_.key_speed);
  const double scale = speed / std::max(1., std::hypot(forward, left));
  command({scale*forward, scale*left, cfg_.key_turn*turn});
}

void Sentry::manualLook(double dx, double dy, bool small) {
  if (!manual_ || !std::isfinite(dx) || !std::isfinite(dy)) return;
  // Accumulate target angles, not velocities. Releasing the mouse holds the
  // new direction even when the chassis keeps spinning.
  if (!small) hold_ = wrap(hold_ - dx*cfg_.mouse_yaw);
  const double target = cfg_.stroke[1] - ratio_*(cfg_.stroke[1]-cfg_.stroke[0]);
  if (target <= cfg_.clearance || d_->qpos[fold_.q] < cfg_.clearance) return;
  if (small)
    yaw(false, false, std::clamp(small_.target - dx*cfg_.mouse_yaw, cfg_.small[0], cfg_.small[1]));
  pitch(pitch_goal_ - dy*cfg_.mouse_pitch);
}

void Sentry::centerGimbal() {
  if (!manual_) return;
  const auto * r = d_->xmat + 9*base_;
  hold_ = std::atan2(r[3], r[0]);
  yaw(false, false, 0.);
  pitch(0.);
}

// Slew the requested velocity, never overwrite joint state during integration.
double Sentry::servo(Axis & a, double rate, double limit, double acceleration) {
  a.rate += bound(bound(rate, limit)-a.rate, acceleration*m_->opt.timestep);
  return a.rate;
}

void Sentry::step(ContactDrive & drive, const std::array<double, 6> & v) {
  const double dt = m_->opt.timestep;
  auto q = [&](const Axis & a) { return d_->qpos[a.q]; };
  auto w = [&](const Axis & a) { return d_->qvel[a.v]; };
  const double yaw = q(big_);
  const auto * r = d_->xmat + 9*base_;
  const double base_heading = std::atan2(r[3], r[0]);
  Command cmd = d_->time < until_ ? cmd_ : Command{};
  if (mode_ == "spin") cmd.yaw = spin_;
  if (mode_ == "follow") cmd.yaw = cfg_.follow_kp * wrap(yaw);
  if (mode_ == "stop") cmd = {};
  const bool world = !manual_ && cfg_.frame == "world";
  const bool turret = manual_ || cfg_.frame == "big_yaw_link";
  const double angle = world ? -base_heading : (turret ? yaw : 0.);
  const double c = std::cos(angle), s = std::sin(angle);
  drive.command({c*cmd.x-s*cmd.y, s*cmd.x+c*cmd.y, cmd.yaw}, d_->time,
                cfg_.max_speed, cfg_.max_yaw, world ? 0. : v[2]+(turret ? w(big_) : 0.));

  double rate = 0;
  if (big_mode_ == "hold_world") {
    // Derivative of azimuth of the yaw link's world X axis, including base roll/pitch.
    const auto * b = d_->xmat + 9*big_body_;
    double omega[3], dx[3], forward[]{b[0], b[3], b[6]};
    mju_mulMatVec3(omega, r, v.data());
    mju_cross(dx, omega, forward);
    const double denom = std::max(.2, b[0]*b[0]+b[3]*b[3]);
    const double drift = (b[0]*dx[1]-b[3]*dx[0])/denom;
    rate = (12*wrap(hold_-heading())-drift)*denom/std::max(.3, r[8]);
  } else if (big_mode_ == "velocity") {
    rate = big_.target;
  } else {
    const double error = wrap(big_.target-yaw);
    rate = bound(10*error, std::sqrt(2*cfg_.big_accel*std::abs(error)));
  }
  servo(big_, rate, cfg_.big_rate, cfg_.big_accel);

  const auto & f = cfg_.stroke;
  const double desired = f[1] - ratio_*(f[1]-f[0]);
  const bool center = desired <= cfg_.clearance || q(fold_) < cfg_.clearance-.001;
  const double small_goal = center ? 0. : std::clamp(small_.target, cfg_.small[0], cfg_.small[1]);
  const double error = small_goal-q(small_);
  double small_rate = !center && small_.velocity ? small_.target :
      bound(10*error, std::sqrt(2*cfg_.small_accel*std::abs(error)));
  auto brake = [&](double margin) { return std::sqrt(2*cfg_.small_accel*std::max(0.,margin)); };
  small_rate = std::clamp(small_rate, -brake(q(small_)-cfg_.small[0]), brake(cfg_.small[1]-q(small_)));
  servo(small_, small_rate, cfg_.small_rate, cfg_.small_accel);
  const double actual_pitch = q(pitch_)-q(fold_);
  const bool clear = std::abs(actual_pitch)<.025 && std::abs(q(small_))<.035 && std::abs(w(small_))<.12;
  const double goal = center && !clear && desired < q(fold_) ? q(fold_) : desired;
  const double speed = (f[1]-f[0])/cfg_.duration;
  fold_.reference += bound(goal-fold_.reference, dt*speed);
  fold_.reference = std::clamp(fold_.reference, q(fold_)-.035, q(fold_)+.035);
  pitch_.reference += bound((center ? 0. : pitch_goal_)-pitch_.reference, dt*cfg_.pitch_rate);

  auto torque = [&](const Axis & a, double effort, double limit) {
    d_->qfrc_applied[a.v] = bound(d_->qfrc_bias[a.v]+effort, limit);
  };
  torque(big_, 14*(big_.rate-w(big_)), 32);
  torque(small_, 2.4*(small_.rate-w(small_)), 12);
  torque(fold_, 135*(fold_.reference-q(fold_))-5.5*w(fold_), 16);
  torque(pitch_, 65*(pitch_.reference-actual_pitch)-2.0*(w(pitch_)-w(fold_)), 8);
  for (auto * a : {&follower_, &locator_, &coupler_}) torque(*a, 0, 3);
  // Project contact-point velocity onto each radial axle's rolling tangent.
  for (size_t i=0; i<wheel_.size(); ++i) {
    const int geom = support_[i];
    const double * p = m_->geom_pos + 3*geom;
    const double radius = std::hypot(p[0], p[1]);
    const double goal_w = ((p[1]*v[3]-p[0]*v[4])/radius-radius*v[2])/m_->geom_size[3*geom];
    torque(wheel_[i], .008*(goal_w-w(wheel_[i])), 1.);
  }
}
