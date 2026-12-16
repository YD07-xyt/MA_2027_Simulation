#include "mid360.hpp"
#include "simulation.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>

TEST(Mid360, MotionTimestampAndReset) {
  Simulation sim(ASSETS "/models/RMUL2027.xml");
  LidarScene scene(sim.model(), sim.data());
  Mid360 sensor(scene, ASSETS "/patterns/mid360.bin");
  // Translate toward the west wall at 1 m/s, with simultaneous yaw. In the raw
  // scan the wall must get closer; transforming each point at its own time
  // must recover x=0 rather than smearing a 10 cm strip.
  auto pose = [](double t) {
    return Mid360::Pose{{1-t, 4, .23}, {std::cos(t), 0, 0, std::sin(t)}};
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
    const double x = std::cos(2*t)*p.x - std::sin(2*t)*p.y;
    const double y = std::sin(2*t)*p.x + std::cos(2*t)*p.y;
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
}
