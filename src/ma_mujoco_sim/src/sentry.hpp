#pragma once

#include "contact_drive.hpp"
#include <mujoco/mujoco.h>
#include <array>
#include <string>

struct SentryConfig {
  using Pair = std::array<double, 2>;
  using Vec = std::array<double, 3>;
  std::string mode{"normal"}, frame{"big_yaw_link"}, big_mode{"hold_world"};
  double max_speed{2.5}, max_yaw{12.5}, spin{7.5}, follow_kp{5}, timeout{.2};
  double key_speed{1.25}, key_turn{2.5}, mouse_yaw{.003}, mouse_pitch{.002};
  double big_rate{15}, big_accel{50}, small_rate{6.25}, small_accel{25}, pitch_rate{2.5};
  Pair small{-1.57, 1.57}, pitch{-.26, .52}, stroke{0, 1.39};
  double duration{1.2}, initial_ratio{0}, clearance{.60};
  Vec lidar_xyz{.013, .222, .113}, lidar_rpy{-.296706, 0, 0};
  Vec imu_xyz{.011, .02329, -.04412}, imu_rpy{};
  void validate() const;
};

class Sentry {
 public:
  Sentry(mjModel * model, mjData * data, const SentryConfig & config,
         const std::string & prefix = {});
  void reset();
  void command(Command target);
  void step(ContactDrive & drive, const std::array<double, 6> & velocity);
  bool mode(const std::string & value);
  bool bigMode(const std::string & value);
  void spinSpeed(double value);
  void yaw(bool big, bool velocity, double value);
  void pitch(double value);
  void fold(double ratio);
  bool manual() const { return manual_; }
  const std::string & chassisMode() const { return mode_; }
  double heading() const;
  void setManual(bool enabled);
  void manualDrive(int forward, int left, int turn, bool fast);
  void manualLook(double dx, double dy, bool small);
  void centerGimbal();
  double targetRatio() const { return ratio_; }
  double foldRatio() const;
  double position(const char * name) const;

 private:
  struct Axis {
    int q{}, v{};
    double rate{}, target{}, reference{};
    bool velocity{};
  };
  Axis axis(const char * name) const;
  double servo(Axis & a, double rate, double limit, double acceleration);
  const mjModel * m_;
  mjData * d_;
  SentryConfig cfg_;
  std::string prefix_;
  int base_, big_body_;
  Axis big_, small_, fold_, pitch_, follower_, locator_, coupler_;
  std::array<Axis, 4> wheel_;
  std::array<int, 4> support_;
  std::string mode_, big_mode_;
  bool manual_{};
  Command cmd_{};
  double until_{}, spin_{}, hold_{}, ratio_{}, pitch_goal_{};
};
