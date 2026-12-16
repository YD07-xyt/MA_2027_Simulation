#include <gtest/gtest.h>
#include "contact_drive.hpp"

#include <cmath>
#include <limits>

namespace {
constexpr ContactDrive::Vector gravity{0, 0, -9.81};
constexpr ContactDrive::Vector up{0, 0, 1};

TEST(ContactDrive, LimitsVelocityThenBrakesOnTimeoutOrInvalidCommand) {
  ContactDrive drive;
  drive.command({3, 4, 0}, 0);
  const Command cruising{1.2, 1.6, 0};
  const auto steady = drive.force(0.19, cruising, 0, 0, 5, gravity, up);
  EXPECT_NEAR(std::hypot(steady[0], steady[1], steady[2]), 0, 1e-10);
  const auto braking = drive.force(0.2, cruising, 0, 0, 5, gravity, up);
  EXPECT_NEAR(braking[0], -15, 1e-10);
  EXPECT_NEAR(braking[1], -20, 1e-10);
  drive.command({1, 0, std::numeric_limits<double>::quiet_NaN()}, 0.3);
  EXPECT_EQ(drive.force(0.31, cruising, 0, 0, 5, gravity, up), braking);
}

TEST(ContactDrive, OppositeSupportsProduceYawWithoutTranslation) {
  ContactDrive drive;
  drive.command({0, 0, 1}, 0);
  const auto a = drive.force(0, {}, 0.1, 0.2, 3, gravity, up);
  const auto b = drive.force(0, {}, -0.1, -0.2, 3, gravity, up);
  EXPECT_LT(a[0], 0);
  EXPECT_GT(a[1], 0);
  EXPECT_DOUBLE_EQ(a[0] + b[0], 0);
  EXPECT_DOUBLE_EQ(a[1] + b[1], 0);
  EXPECT_DOUBLE_EQ(a[2], 0);
}

TEST(ContactDrive, SteadyBodyTwistNeedsCentripetalForce) {
  ContactDrive drive;
  for (Command twist : {Command{1, 0, 2}, Command{0, 1, -2}}) {
    drive.command(twist, 0);
    const auto f = drive.force(.01, twist, .2, .2, 5, gravity, up);
    EXPECT_NEAR(f[0]*twist.x + f[1]*twist.y, 0, 1e-10);
    EXPECT_NEAR(twist.x*f[1] - twist.y*f[0], 5*twist.yaw, 1e-10);
  }
}

TEST(ContactDrive, RotatingAboutBaseAcceleratesOffsetMassCenter) {
  ContactDrive drive;
  const Command spin{0, 0, 2};
  drive.command(spin, 0);
  const auto f = drive.force(.01, spin, .2, .2, 5, gravity, up, {-.03, .04, 0});
  EXPECT_NEAR(f[0], .6, 1e-10);
  EXPECT_NEAR(f[1], -.8, 1e-10);
}
}  // namespace
