#include "mid360.hpp"
#include "scan_worker.hpp"
#include "simulation.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>

TEST(Mid360, FinishCannotChangeTheBScan) {
  auto first_scan = [](Appearance look) {
    Simulation sim(ASSETS "/models/RMUL2027.xml", look);
    const auto * m = sim.model();
    auto * d = sim.data();
    int triangles = 0;
    for (int i = 0; i < m->ngeom; ++i) {
      if (!m->geom_bodyid[i] || m->geom_group[i] != 0) continue;
      EXPECT_EQ(m->geom_contype[i] | m->geom_conaffinity[i], 0);
      triangles += m->mesh_facenum[m->geom_dataid[i]];
      // Perturb only presentation coordinates before building the BVH. Even
      // if both mesh sets currently coincide, the paint must not mask rays.
      if (look == Appearance::Realistic) d->geom_xpos[3*i] += 100;
    }
    EXPECT_EQ(triangles, 966051);
    LidarScene scene(m, d);
    Mid360 sensor(scene, ASSETS "/patterns/mid360.bin", m, d);
    const Mid360::Pose pose{{1.25, 6.75, .235}, {1, 0, 0, 0}};
    sensor.reset(pose);
    for (int i = 0; i < 99; ++i) sensor.step(pose);
    return sensor.step(pose).value();
  };
  const auto cad = first_scan(Appearance::Cad);
  ASSERT_GT(cad.point_num, 0u);
  EXPECT_EQ(first_scan(Appearance::Realistic), cad);
}

TEST(Mid360, HousingMasksRearWallButNotFrontWall) {
  Simulation sim(ASSETS "/models/clearance_fixture.xml");
  LidarScene scene(sim.model(), sim.data());
  Mid360 sensor(scene, ASSETS "/patterns/mid360.bin", sim.model(), sim.data());
  const Mid360::Pose pose{{1, 4, .23}, {1, 0, 0, 0}};
  ASSERT_NEAR(scene.ranges({{pose.position, {-1, 0, 0}}}, 40)[0], 1, .0001);
  sensor.reset(pose);
  for (int i = 0; i < 99; ++i) sensor.step(pose);
  const auto scan = sensor.step(pose);
  ASSERT_TRUE(scan);
  int front = 0, rear = 0;
  for (const auto & p : scan->points) {
    if (std::abs(p.y) > .4 * std::abs(p.x) || std::abs(p.z) > .1 * std::abs(p.x)) continue;
    if (p.x > 0) ++front;
    if (p.x < 0) ++rear;
  }
  EXPECT_GT(front, 100);
  EXPECT_EQ(rear, 0);
}

TEST(Mid360, MotionTimestampAndReset) {
  Simulation sim(ASSETS "/models/RMUL2027.xml");
  LidarScene scene(sim.model(), sim.data());
  Mid360 sensor(scene, ASSETS "/patterns/mid360.bin", sim.model(), sim.data());
  // Translate toward the west wall at 1 m/s, with simultaneous yaw. In the raw
  // scan the wall must get closer; transforming each point at its own time
  // must recover x=0 rather than smearing a 10 cm strip.
  auto pose = [](double t) {
    return Mid360::Pose{{1-t, 4, .23}, {-std::sin(t), 0, 0, std::cos(t)}};
  };
  sensor.reset(pose(0));
  for (int i = 1; i < 100; ++i) EXPECT_FALSE(sensor.step(pose(i*.001)));
  auto scan = sensor.step(pose(.1));
  ASSERT_TRUE(scan);
  ASSERT_EQ(scan->timebase, 0u);
  ASSERT_EQ(scan->point_num, scan->points.size());
  ASSERT_GT(scan->point_num, 1000u);
  unsigned west_hits = 0;
  uint32_t last = 0;
  for (const auto & p : scan->points) {
    EXPECT_GE(p.offset_time, last);
    EXPECT_LT(p.offset_time, 100000000u);
    EXPECT_EQ(p.offset_time % 5000, 0u);
    EXPECT_EQ(p.line, p.offset_time / 5000 % 4);
    last = p.offset_time;
    const double t = p.offset_time * 1e-9;
    const double x = -std::cos(2*t)*p.x + std::sin(2*t)*p.y;
    const double y = -std::sin(2*t)*p.x - std::cos(2*t)*p.y;
    if (x < -.7 && std::abs(y) < .45 && std::abs(p.z) < .16) {
      ++west_hits;
      EXPECT_NEAR(1-t+x, 0, 1e-5);
    }
  }
  EXPECT_GT(west_hits, 100u);
  auto pc = Mid360::pointCloud(*scan);
  EXPECT_EQ(pc.point_step, 26u);
  EXPECT_EQ(pc.width, scan->point_num);
  double ns;
  std::memcpy(&ns, pc.data.data() + pc.data.size() - 8, sizeof(ns));
  EXPECT_EQ(ns, last);
  for (int i = 1; i < 100; ++i) sensor.step(pose(.1));
  const auto second = sensor.step(pose(.1));
  ASSERT_TRUE(second);
  EXPECT_EQ(second->timebase, 100000000u);
  sensor.step(pose(.1));
  sensor.reset(pose(0));
  for (int i = 1; i < 100; ++i) sensor.step(pose(i*.001));
  auto replay = sensor.step(pose(.1));
  ASSERT_TRUE(replay);
  EXPECT_EQ(*replay, *scan);

  ScanWorker worker(sensor);
  worker.begin(pose(0), 0);
  for (int i = 1; i < 32; ++i) EXPECT_FALSE(worker.submit(pose(.001*i)));
  worker.reset();  // discard a partial frame
  worker.begin(pose(0), 0);
  for (int i = 1; i < 100; ++i) EXPECT_FALSE(worker.submit(pose(.001*i)));
  const auto parallel = worker.submit(pose(.1));
  ASSERT_TRUE(parallel);
  EXPECT_EQ(*parallel, *scan);
  // Starting after an idle frame must preserve pattern phase and timestamps.
  worker.begin(pose(.1), 100);
  for (int i = 1; i < 100; ++i) EXPECT_FALSE(worker.submit(pose(.1)));
  const auto resumed = worker.submit(pose(.1));
  ASSERT_TRUE(resumed);
  EXPECT_EQ(*resumed, *second);
}
