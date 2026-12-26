#include "simulation.hpp"
#include "visibility.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>

namespace {
void run(Simulation & sim, int ticks, Command command = {}) {
  for (int t = 0; t < ticks; ++t) {
    if (t % 50 == 0) sim.command(command);
    sim.step();
  }
}

double azimuth(const Simulation & sim, const char * name) {
  const int i = mj_name2id(sim.model(), mjOBJ_BODY, name);
  const auto * rotation = sim.data()->xmat + 9*i;
  return std::atan2(rotation[3], rotation[0]);
}

TEST(Viewer, PreserveVisibleSilhouettesAndOffscreenShadowCasters) {
  mjvGLCamera cam{};
  cam.forward[1] = cam.up[2] = 1;
  cam.frustum_near = cam.frustum_top = 1;
  cam.frustum_bottom = -1;
  ViewVolume volume(cam, 800, 800);
  mjvGeom g{};
  g.pos[1] = 1;
  g.modelrbound = .2f;
  g.pos[0] = 1.1f;
  EXPECT_TRUE(volume.intersects(g, 0));
  g.pos[0] = 3;
  EXPECT_FALSE(volume.intersects(g, 0));
  const float inward[] = {-1, 0, 0}, outward[] = {1, 0, 0};
  EXPECT_TRUE(volume.intersects(g, 0, inward));
  EXPECT_FALSE(volume.intersects(g, 0, outward));
}

TEST(Sentry, SplitStepMatchesFullForwardAtImuTimestamps) {
  Simulation sim(MODELS "/test_terrain_sentry.xml");
  const auto * m = sim.model();
  auto * d = sim.data();
  std::unique_ptr<mjData, decltype(&mj_deleteData)> reference(mj_makeData(m), mj_deleteData);
  ASSERT_NE(reference, nullptr);
  mj_copyData(reference.get(), m, d);
  for (int i = 1; i <= 300; ++i) {
    sim.command({.3, .1, .8});
    sim.step(i % 5 == 0);
    mju_copy(reference->qfrc_applied, d->qfrc_applied, m->nv);
    mj_step(m, reference.get());
    mj_forward(m, reference.get());
    for (int j = 0; j < m->nq; ++j) ASSERT_NEAR(d->qpos[j], reference->qpos[j], 1e-8);
    if (i % 5 == 0)
      for (int j = 0; j < m->nsensordata; ++j)
        ASSERT_NEAR(d->sensordata[j], reference->sensordata[j], 1e-6);
  }
}

TEST(Sentry, RmucSpawnLoadsAndResetsCompleteAssembly) {
  Simulation sim(MODELS "/RMUC2027_sentry.xml");
  ASSERT_NE(sim.sentry(), nullptr);
  ASSERT_EQ(sim.model()->nq, 18);
  ASSERT_GE(mj_name2id(sim.model(), mjOBJ_KEY, "spawn"), 0);
  for (int pass = 0; pass < 2; ++pass) {
    if (pass) {
      sim.data()->qpos[0] += 1.;
      sim.reset();
    }
    EXPECT_DOUBLE_EQ(sim.data()->qpos[0], 3.21);
    EXPECT_DOUBLE_EQ(sim.data()->qpos[1], 9.6);
    EXPECT_DOUBLE_EQ(sim.data()->qpos[2], .31);
    EXPECT_NEAR(sim.sentry()->foldRatio(), 0., 1e-8);
  }
}

TEST(Sentry, LimitsAndExtrinsics) {
  SentryConfig cfg;
  cfg.duration = 0;
  EXPECT_THROW(cfg.validate(), std::invalid_argument);
  cfg.duration = 1;
  cfg.initial_ratio = .4;
  cfg.lidar_xyz = {.04, .12, .19};
  cfg.lidar_rpy = {};
  cfg.imu_xyz = {.02, 0, 0};
  Simulation sim(MODELS "/test_terrain_sentry.xml", Appearance::Original, &cfg);
  const auto * m = sim.model();
  ASSERT_NE(sim.sentry(), nullptr);
  EXPECT_NEAR(sim.sentry()->foldRatio(), .4, 1e-8);
  for (const char * site : {"livox_frame", "imu_frame"}) {
    const int i = mj_name2id(m, mjOBJ_SITE, site);
    ASSERT_GE(i, 0);
    EXPECT_EQ(m->site_bodyid[i], mj_name2id(m, mjOBJ_BODY, "big_yaw_link"));
    EXPECT_NEAR(m->site_pos[3*i], site[0]=='i' ? .06 : .04, 1e-9);
  }
}

TEST(Sentry, ManualControlAndRelease) {
  Simulation sim(MODELS "/test_terrain_sentry.xml");
  auto * arm = sim.sentry();
  ASSERT_NE(arm, nullptr);
  const int dome = mj_name2id(sim.model(), mjOBJ_GEOM, "mid360_glass");
  ASSERT_GE(dome, 0);
  EXPECT_EQ(sim.model()->geom_bodyid[dome], mj_name2id(sim.model(), mjOBJ_BODY, "big_yaw_link"));
  run(sim, 300);
  arm->setManual(true);
  EXPECT_TRUE(arm->manual());
  const double start = sim.data()->qpos[0];
  for (int i = 0; i < 350; ++i) {
    if (i % 16 == 0) arm->manualDrive(1, 0, 0, false);
    sim.step();
  }
  EXPECT_GT(sim.data()->qpos[0], start + .10);
  arm->manualDrive(0, 0, 0, false);
  arm->manualLook(-100, -50, false);
  arm->manualLook(100, 0, true);
  run(sim, 1500);
  EXPECT_NEAR(arm->heading(), .30, .06);
  EXPECT_NEAR(arm->position("small_yaw_joint"), -.30, .05);
  EXPECT_NEAR(arm->position("pitch_joint")-arm->position("fold_joint"), .10, .04);
  arm->mode("spin");
  run(sim, 1000);
  EXPECT_GT(sim.velocity()[2], 3.);
  arm->setManual(false);
  EXPECT_FALSE(arm->manual());
  EXPECT_EQ(arm->chassisMode(), "normal");
  run(sim, 1500);
  EXPECT_NEAR(sim.velocity()[2], 0, .15);
  arm->setManual(true);
  sim.reset();
  EXPECT_FALSE(arm->manual());
}

TEST(Sentry, SpinWhileTrackingStraightAndReset) {
  Simulation sim(MODELS "/test_terrain_sentry.xml");
  auto * arm = sim.sentry();
  ASSERT_NE(arm, nullptr);
  run(sim, 500);
  arm->spinSpeed(5.5);
  ASSERT_TRUE(arm->mode("spin"));
  run(sim, 1400);
  EXPECT_NEAR(sim.velocity()[2], 5.5, .4);
  EXPECT_NEAR(azimuth(sim, "big_yaw_link"), 0, .09);
  const double x = sim.data()->qpos[0], y = sim.data()->qpos[1];
  run(sim, 800, {.5, 0, 0});
  EXPECT_GT(sim.data()->qpos[0]-x, .26);
  EXPECT_NEAR(sim.data()->qpos[1], y, .08);
  EXPECT_NEAR(azimuth(sim, "big_yaw_link"), 0, .09);
  arm->mode("stop");
  run(sim, 1200);
  EXPECT_NEAR(sim.velocity()[2], 0, .15);
  sim.reset();
  EXPECT_EQ(sim.data()->time, 0);
  EXPECT_DOUBLE_EQ(arm->position("big_yaw_joint"), 0);
  EXPECT_NEAR(arm->foldRatio(), 0, 1e-8);
}

TEST(Sentry, YawPitchFoldingAndInterlock) {
  Simulation sim(MODELS "/test_terrain_sentry.xml");
  auto * arm = sim.sentry();
  ASSERT_NE(arm, nullptr);
  arm->yaw(true, false, .5);
  arm->yaw(false, false, -.35);
  arm->pitch(.12);
  run(sim, 1600);
  EXPECT_NEAR(arm->position("big_yaw_joint"), .5, .05);
  EXPECT_NEAR(arm->position("small_yaw_joint"), -.35, .05);
  EXPECT_NEAR(arm->position("pitch_joint")-arm->position("fold_joint"), .12, .04);
  arm->fold(1.);
  run(sim, 3200);
  EXPECT_NEAR(arm->foldRatio(), 1., .03);
  EXPECT_NEAR(arm->position("small_yaw_joint"), 0., .04);
  EXPECT_NEAR(arm->position("pitch_joint"), 0., .04);
  arm->fold(.5);
  run(sim, 1700);
  EXPECT_NEAR(arm->foldRatio(), .5, .03);
  EXPECT_NEAR(arm->position("follower_joint"), arm->position("fold_joint"), .02);
  EXPECT_NEAR(arm->position("coupler_joint"), -arm->position("fold_joint"), .02);
  arm->fold(0.);
  run(sim, 1800);
  EXPECT_NEAR(arm->foldRatio(), 0., .03);
  EXPECT_NEAR(arm->position("small_yaw_joint"), -.35, .05);
}
}  // namespace
