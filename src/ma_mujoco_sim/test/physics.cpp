#include <gtest/gtest.h>
#include <cmath>
#include "lidar_scene.hpp"
#include "simulation.hpp"

namespace {
constexpr mjtByte field_collision[mjNGROUP] = {0, 0, 0, 1, 0, 0};
constexpr mjtByte field_visual[mjNGROUP] = {0, 0, 1, 0, 0, 0};

void advance(Simulation & sim, int steps, Command cmd = {}) {
  for (int i = 0; i < steps; ++i) {
    if (i % 50 == 0) sim.command(cmd);
    sim.step();
  }
}

TEST(Field, SurfacesAndClearance) {
  Simulation sim(MODELS "/RMUL2027.xml");
  auto ray = [&](double x, double y, double dz) {
    double origin[] = {x, y, 0.12};
    double direction[] = {0, 0, dz};
    int hit;
    const auto distance = mj_ray(sim.model(), sim.data(), origin, direction, field_collision, 1, -1, &hit);
    EXPECT_GE(hit, 0);
    return distance;
  };
  for (const double x : {3.5, 8.5}) {
    const double y = x < 6 ? 7.46 : 0.54;
    EXPECT_NEAR(ray(x, y, 1) + ray(x, y, -1), 0.2495, 1e-6);
  }
  EXPECT_NEAR(ray(6, 4, -1), 0.11, 1e-6);
  EXPECT_NEAR(ray(1, 1, -1), 0.12, 1e-6);
}

TEST(Field, CadDetailsAreVisibleWithoutChangingContacts) {
  Simulation sim(MODELS "/RMUL2027.xml");
  const auto * m = sim.model();
  mjvOption options;
  mjv_defaultOption(&options);
  for (int i = 0; i < m->ngeom; ++i) {
    if (m->geom_bodyid[i] != 0) continue;
    const bool visible = options.geomgroup[m->geom_group[i]];
    EXPECT_EQ(visible, m->geom_contype[i] == 0 && m->geom_conaffinity[i] == 0);
  }
  auto height = [&](double x, double y) {
    double origin[] = {x, y, 1};
    double down[] = {0, 0, -1};
    int hit = -1;
    const auto distance = mj_ray(m, sim.data(), origin, down, field_visual, 1,
                                 mj_name2id(m, mjOBJ_BODY, "base_link"), &hit);
    EXPECT_GE(hit, 0);
    return 1 - distance;
  };
  EXPECT_NEAR(height(6, 4), 0.011, 1e-6);  // 1 mm relief over the central platform
  EXPECT_NEAR(height(1.25, 7), 0.002, 1e-6);  // recessed marking
  EXPECT_NEAR(height(2, 7), 0.003, 1e-6);
  EXPECT_NEAR(height(3, 3.5), 0.2, 1e-6);
  EXPECT_NEAR(height(3.5, 7.46), 0.27, 1e-6);
  EXPECT_NEAR(height(8.5, 0.54), 0.27, 1e-6);
  EXPECT_NEAR(height(-0.1, 5), 0.42, 1e-6);
}

TEST(Field, HorizontalScanCanMissTunnelRoof) {
  Simulation sim(MODELS "/RMUL2027.xml");
  const auto * m = sim.model();
  for (bool red : {true, false}) {
    const double direction[] = {red ? 1.0 : -1.0, 0, 0};
    auto check_hit = [&](double height, const char * name, double range) {
      const double origin[] = {red ? 2.85 : 9.15, red ? 7.46 : 0.54, height};
      int hit = -1;
      const double distance = mj_ray(m, sim.data(), origin, direction, field_collision, 1, -1, &hit);
      ASSERT_GE(hit, 0);
      EXPECT_EQ(hit, mj_name2id(m, mjOBJ_GEOM, name));
      EXPECT_NEAR(distance, range, 1e-6);
    };
    // STEP R1 reference scan plane vs. the upper envelope of the example chassis.
    check_hit(0.27962, red ? "east" : "west", 9.15);
    check_hit(0.255, red ? "red_roof" : "blue_roof", 0.475);
  }
}

TEST(MapScene, RmulLidarIgnoresRobotAndCollisionProxies) {
  Simulation sim(MODELS "/RMUL2027.xml");
  LidarScene scene(sim.model(), sim.data());
  const auto hits = scene.ranges({{{6, 4, 1}, {0, 0, -2}},
                                  {{1.25, 6.75, 1}, {0, 0, -1}},
                                  {{3.5, 7.46, 0.12}, {0, 0, 1}},
                                  {{3.5, 7.46, 0.12}, {0, 0, -1}},
                                  {{6, 4, 1}, {0, 0, 1}}}, 2);
  ASSERT_EQ(hits.size(), 5u);
  EXPECT_NEAR(hits[0], 0.989, 1e-5);
  EXPECT_GT(hits[1], 0.996);  // The robot is below this ray, but absent from the static BVH.
  EXPECT_LT(hits[1], 1);
  EXPECT_NEAR(hits[2] + hits[3], 0.2495, 1e-5);
  EXPECT_TRUE(std::isinf(hits[4]));
  EXPECT_THROW(scene.ranges({{{0, 0, 0}, {0, 0, 0}}}, 2), std::invalid_argument);
}

TEST(MapScene, RmucCrownTunnelsAndSpawn) {
  Simulation sim(MODELS "/RMUC2027.xml");
  LidarScene scene(sim.model(), sim.data());
  const auto * m = sim.model();
  const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
  auto probe = [&](double x, double y, double z, double direction) {
    const LidarScene::Ray ray{{x, y, z}, {0, 0, direction}};
    auto distance = [&](const mjtByte * groups) {
      int hit = -1;
      double range = mj_ray(m, sim.data(), ray.origin.data(), ray.direction.data(), groups, 1, base, &hit);
      EXPECT_GE(hit, 0) << x << ", " << y;
      return range;
    };
    const auto surface = distance(field_visual);
    EXPECT_NEAR(scene.ranges({ray}, 5).front(), surface, 1e-5) << x << ", " << y;
    EXPECT_NEAR(distance(field_collision), surface, 0.005) << x << ", " << y;
    return z + direction * surface;
  };
  EXPECT_NEAR(probe(5, 5, 1, -1), 5 * std::tan(M_PI / 120), 0.002);
  EXPECT_NEAR(probe(3.21, 9.6, 1, -1), 6.403131 * std::tan(M_PI / 120), 0.002);
  for (const auto & p : std::vector<LidarScene::Vector>{{9.31, 2.75, .532}, {18.69, 13.25, .532},
            {13.97, 1.06, .478}, {14.03, 14.94, .478}, {14.92, 2.04, .304}, {13.08, 13.96, .304}}) {
    EXPECT_NEAR(probe(p[0], p[1], p[2] - 0.1, 1), p[2], .003);
  }
  advance(sim, 500);
  EXPECT_NEAR(sim.data()->qpos[2], 0.298, 0.002);
  advance(sim, 800, {0.5, 0, 0});
  EXPECT_GT(sim.data()->qpos[0], 3.5);
  sim.reset();
  EXPECT_NEAR(sim.data()->qpos[0], 3.21, 1e-6);
}

TEST(Chassis, RestAndImu) {
  Simulation sim(MODELS "/RMUL2027.xml");
  advance(sim, 5000);
  auto * d = sim.data();
  EXPECT_NEAR(d->qpos[0], 1.25, 1e-4);
  EXPECT_NEAR(d->qpos[1], 6.75, 1e-4);
  EXPECT_NEAR(d->qpos[2], 0.133, 0.001);
  EXPECT_NEAR(d->sensordata[2], 9.81, 0.01);
  EXPECT_NEAR(d->sensordata[5], 0, 0.001);
}

TEST(Chassis, StrafeTimeoutAndReset) {
  Simulation sim(MODELS "/RMUL2027.xml");
  advance(sim, 1000, {0, -0.5, 0});
  EXPECT_NEAR(sim.data()->qpos[1], 6.30, 0.03);
  EXPECT_NEAR(sim.velocity()[4], -0.5, 0.01);
  for (int i = 0; i < 1000; ++i) sim.step();
  EXPECT_NEAR(sim.velocity()[4], 0, 0.001);
  sim.command({1, 0, 0});
  sim.reset();
  EXPECT_EQ(sim.data()->time, 0);
  for (int i = 0; i < 500; ++i) sim.step();
  EXPECT_NEAR(sim.data()->qpos[0], 1.25, 1e-5);
}

TEST(Chassis, BodyFrameAfterTurn) {
  Simulation sim(MODELS "/RMUL2027.xml");
  advance(sim, 1000, {0, 0, -1.57});
  advance(sim, 500);
  advance(sim, 700, {0.6, 0, 0});
  EXPECT_NEAR(sim.data()->qpos[0], 1.25, 0.04);
  EXPECT_LT(sim.data()->qpos[1], 6.45);
}

TEST(Chassis, WallStopsMotion) {
  Simulation sim(MODELS "/RMUL2027.xml");
  advance(sim, 2500, {-1, 0, 0});
  EXPECT_NEAR(sim.data()->qpos[0], 0.2915, 0.005);
  EXPECT_NEAR(sim.velocity()[3], 0, 0.01);
}

TEST(Chassis, RoofStopsOverheightRobot) {
  Simulation sim(MODELS "/RMUL2027.xml");
  auto * d = sim.data();
  d->qpos[0] = 2.85;
  d->qpos[1] = 7.46;
  mj_forward(sim.model(), d);
  advance(sim, 2500, {0.3, 0, 0});
  // 0.095 m radius top cover meets the leading edge at x=3.325 m.
  EXPECT_NEAR(d->qpos[0], 3.230, 0.01);
  EXPECT_NEAR(sim.velocity()[3], 0, 0.01);
}

TEST(Chassis, HoldsOnSlopeAndReachesDeck) {
  Simulation sim(MODELS "/test_terrain.xml");
  advance(sim, 2200, {0.8, 0, 0});
  advance(sim, 800);
  const double x = sim.data()->qpos[0];
  EXPECT_NEAR(x, 3, 0.15);
  EXPECT_NEAR(sim.data()->qpos[2], 0.33, 0.04);
  advance(sim, 3000);
  EXPECT_NEAR(sim.data()->qpos[0], x, 0.005);
  advance(sim, 2000, {0.8, 0, 0});
  EXPECT_NEAR(sim.data()->qpos[2], 0.53, 0.002);
}
}  // namespace
