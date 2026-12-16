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

bool touching(const Simulation & sim, const char * a, const char * b) {
  const int first = mj_name2id(sim.model(), mjOBJ_GEOM, a);
  const int second = mj_name2id(sim.model(), mjOBJ_GEOM, b);
  for (int i = 0; i < sim.data()->ncon; ++i) {
    const auto & c = sim.data()->contact[i];
    if ((c.geom1 == first && c.geom2 == second) || (c.geom2 == first && c.geom1 == second))
      return true;
  }
  return false;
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
    const bool visible = options.geomgroup[m->geom_group[i]];
    EXPECT_EQ(visible, m->geom_contype[i] == 0 && m->geom_conaffinity[i] == 0);
    if (m->geom_bodyid[i] != 0) EXPECT_TRUE(m->geom_group[i] == 0 || m->geom_group[i] == 4);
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

  const double south = 8.00156558 - 7.5;
  for (double sign : {-1., 1.}) {
    const double x = sign < 0 ? 1.4 : 26.6;
    const double y = sign < 0 ? 1.75 : 16.00313116 - 1.75;
    const LidarScene::Ray ray{{x, y, .16}, {0, sign, 0}};
    const auto hit = scene.ranges({ray}, 5).front();
    EXPECT_NEAR(hit, 1.75 - south, .001);
    int geom = -1;
    EXPECT_NEAR(mj_ray(m, sim.data(), ray.origin.data(), ray.direction.data(),
                       field_collision, 1, base, &geom), hit, .001);
  }
  // A ray through an opening must not hit the synthetic collision box or backdrop.
  auto wire = scene.ranges({{{1.4, 1.75, .64}, {0,-1,0}},
                            {{1.45, 1.75, .64}, {0,-1,0}}}, 6);
  EXPECT_NEAR(wire[0], 1.75 - south + .088, .001);
  EXPECT_TRUE(std::isinf(wire[1]));

  auto * d = sim.data();
  d->qpos[0] = 1.4;
  d->qpos[1] = 1.75;
  d->qpos[2] = .19;
  mj_forward(m, d);
  advance(sim, 500);
  advance(sim, 4000, {0, -.5, 0});
  // Full fixed CAD extends farther toward -Y than the chassis alone.
  EXPECT_NEAR(d->qpos[1], south + .488037, .005);
  EXPECT_NEAR(sim.velocity()[4], 0, .01);
  advance(sim, 1000, {0, .5, 0});
  EXPECT_GT(d->qpos[1], south + .65);
}

TEST(Chassis, RestAndImu) {
  Simulation sim(MODELS "/RMUL2027.xml");
  const auto * m = sim.model();
  ASSERT_FALSE(sim.hasExtension());
  EXPECT_EQ(m->nu, 0);
  EXPECT_NEAR(m->body_subtreemass[mj_name2id(m, mjOBJ_BODY, "base_link")], 62.433368, 1e-6);
  int faces = 0;
  for (int i = 0; i < m->ngeom; ++i) {
    if (m->geom_bodyid[i] == 0 || m->geom_group[i] != 0) continue;
    ASSERT_EQ(m->geom_type[i], mjGEOM_MESH);
    faces += m->mesh_facenum[m->geom_dataid[i]];
  }
  EXPECT_EQ(faces, 967059);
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

TEST(Chassis, HoldsBodyVelocityDuringCombinedTurn) {
  Simulation sim(MODELS "/test_terrain.xml");
  sim.data()->qpos[0] = 6;
  sim.data()->qpos[1] = 3;
  mj_forward(sim.model(), sim.data());
  advance(sim, 500);
  advance(sim, 1500, {1, 0, 2});
  const auto v = sim.velocity();
  EXPECT_NEAR(v[3], 1, .01);
  EXPECT_NEAR(v[4], 0, .01);
  EXPECT_NEAR(v[2], 2, .01);
}

TEST(ClearanceFixture, ExpandedStopsAtRoofAndRetractedPasses) {
  Simulation sim(MODELS "/clearance_fixture.xml");
  auto * d = sim.data();
  d->qpos[0] = 2.85;
  d->qpos[1] = 7.46;
  mj_forward(sim.model(), d);
  sim.setExtension(1);
  advance(sim, 1300);
  ASSERT_NEAR(sim.extension(), .080, .0002);
  advance(sim, 2500, {0.3, 0, 0});
  EXPECT_TRUE(touching(sim, "red_roof", "tray"));
  EXPECT_NEAR(d->qpos[0], 3.325 - .180, .005);
  EXPECT_NEAR(sim.velocity()[3], 0, 0.01);
  sim.setExtension(0);
  advance(sim, 1300);
  ASSERT_NEAR(sim.extension(), 0, .0002);
  advance(sim, 3400, {.3, 0, 0});
  EXPECT_GT(d->qpos[0], 4.0);
}

TEST(ClearanceFixture, LowCeilingArrestsExtensionAndSensorsFollowActualPose) {
  Simulation sim(MODELS "/clearance_fixture.xml");
  const auto * m = sim.model();
  auto * d = sim.data();
  d->qpos[0] = 3.5;
  d->qpos[1] = 7.46;
  mj_forward(m, d);
  advance(sim, 500);
  const int lidar = mj_name2id(m, mjOBJ_SITE, "livox_frame");
  const int imu = mj_name2id(m, mjOBJ_SITE, "imu_frame");
  ASSERT_GE(lidar, 0);
  ASSERT_GE(imu, 0);
  sim.setExtension(1);
  double peak = 0;
  for (int i = 0; i < 1500; ++i) {
    sim.step();
    peak = std::max(peak, sim.extension());
    EXPECT_NEAR(d->site_xpos[3*lidar+2] - d->qpos[2], .085 + sim.extension(), .0005);
    EXPECT_NEAR(d->site_xpos[3*imu+2] - d->qpos[2], .062 + sim.extension(), .0005);
  }
  // 249.5 mm clearance minus 240 mm stowed height, with compliant contacts.
  EXPECT_LT(peak, .011);
  EXPECT_NEAR(sim.extension(), .0095, .001);
  EXPECT_TRUE(touching(sim, "red_roof", "housing"));
  EXPECT_TRUE(touching(sim, "red_roof", "lidar_cover"));
  sim.setExtension(0);
  advance(sim, 500);
  EXPECT_NEAR(sim.extension(), 0, .0002);
  EXPECT_FALSE(touching(sim, "red_roof", "housing"));
  advance(sim, 2400, {.3, 0, 0});
  sim.setExtension(.5);
  advance(sim, 900);
  EXPECT_NEAR(sim.extension(), .040, .0002);
  sim.reset();
  advance(sim, 600);
  EXPECT_NEAR(sim.extension(), 0, .0002);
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
