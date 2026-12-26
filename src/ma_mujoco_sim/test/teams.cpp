#include "lidar_scene.hpp"
#include "simulation.hpp"
#include <gtest/gtest.h>
#include <stdexcept>

namespace {
// Place all bodies above the field to isolate robot hits from map geometry.
TeamConfig airborne() {
  TeamConfig team;
  const char * names[]{"blue2", "red2", "red3", "blue1", "red1", "blue3"};
  for (size_t i = 0; i < team.slots.size(); ++i)
    team.slots[i] = {names[i], {1. + i, 4., 3., 0., 1. + i, 5.}};
  return team;
}

TEST(Teams, RejectIncompleteAndOverlappingRoutes) {
  auto team = airborne();
  team.slots[1].path.pop_back();
  EXPECT_THROW(team.validate(), std::invalid_argument);
  team = airborne();
  team.slots[1].path = team.slots[0].path;
  EXPECT_THROW(team.validate(), std::invalid_argument);
}

TEST(Teams, InstalledSceneAndMovingReturns) {
  auto team = airborne();
  Simulation sim(MODELS "/RMUL2027_3v3.xml", Appearance::Original, nullptr, &team);
  const auto * m = sim.model();
  ASSERT_EQ(sim.robotCount(), 6u);
  EXPECT_EQ(sim.robotName(), "blue2");
  EXPECT_EQ(m->nq, 108);
  EXPECT_EQ(m->neq, 18);
  EXPECT_EQ(m->nsensordata, 6);
  const int own = mj_name2id(m, mjOBJ_GEOM, "fl");
  const int peer = mj_name2id(m, mjOBJ_GEOM, "peer1_fl");
  ASSERT_GE(own, 0);
  ASSERT_GE(peer, 0);
  EXPECT_EQ(m->geom_contype[own] & m->geom_conaffinity[own], 0);
  EXPECT_NE(m->geom_contype[own] & m->geom_conaffinity[peer], 0);
  EXPECT_NE(1 & m->geom_conaffinity[peer], 0);

  LidarScene scene(m, sim.data());
  const std::vector<LidarScene::Ray> rays{{{1., 4., 2.96}, {1., 0., 0.}}};
  auto range = [&]() { return scene.ranges(rays, 10).front(); };
  // The ray starts inside NAV. The first visible chassis is 1 m ahead.
  EXPECT_NEAR(range(), 1. - .254, 1e-5);
  std::vector<LidarScene::Transform> snapshot;
  scene.capturePeers(snapshot);
  sim.data()->qpos[m->jnt_qposadr[m->body_jntadr[sim.baseBody(1)]] + 1] += 1.;
  mj_forward(m, sim.data());
  EXPECT_NEAR(range(), 2. - .254, 1e-5);
  EXPECT_NEAR(scene.ranges(rays, 10, 0, &snapshot).front(), 1. - .254, 1e-5);
  sim.reset();
  EXPECT_NEAR(range(), 1. - .254, 1e-5);
}
}  // namespace
