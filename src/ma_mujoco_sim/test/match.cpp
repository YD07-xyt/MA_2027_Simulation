#include "match.hpp"

#include <gtest/gtest.h>
#include <stdexcept>

namespace {
using namespace arena;
const Match::Names names{"red1","red2","red3","blue1","blue2","blue3"};
Config training() {
  Config c;
  c.countdown = 0;
  c.bots_fire = false;
  c.accuracy = 1;
  c.radar_loss = c.radar_sigma = 0;
  c.radar_range = 40;
  c.range = 40;
  c.sites[0].supply = {1,1,0};
  c.sites[1].base = {27,8,0};
  c.sites[1].outpost_card = {16,11,0};
  c.sites[1].fort = {22,8,0};
  return c;
}
Match::Positions spawns() {
  return {{{2,9,0},{3,5,0},{4,9,0},{25,7,0},{22,6,0},{20,5,0}}};
}
void run(Match & m, int ticks, const Match::Positions & p, bool clear = true) {
  for (int i = 0; i < ticks; ++i)
    m.advance(p,[clear](Point,Point,bool){return clear;});
}

TEST(Match, CountdownControlAndTimeout) {
  auto c = training();
  c.countdown = 1;
  c.seconds = 8;
  Match m(c,names);
  auto p = spawns();
  EXPECT_FALSE(m.mobile(0));
  EXPECT_FALSE(m.order("blue1","move"));
  run(m,10,p);
  EXPECT_TRUE(m.running());
  p[0] = c.sites[1].outpost_card;
  run(m,49,p);
  EXPECT_TRUE(m.shield(1));
  run(m,1,p);
  EXPECT_FALSE(m.shield(1));
  EXPECT_EQ(m.devices[3].control,0);
  run(m,30,p);
  EXPECT_EQ(m.winner,"red");
  EXPECT_EQ(m.reason,"control");
  EXPECT_FALSE(m.mobile(0));
  const auto tick = m.tick;
  run(m,10,p);
  EXPECT_EQ(m.tick,tick);
}

TEST(Match, ContestFreezesAndAbandonmentRestoresControl) {
  auto c = training();
  Match m(c,names);
  auto p = spawns();
  p[0] = c.sites[1].outpost_card;
  run(m,20,p);
  p[3] = p[0];
  run(m,40,p);
  EXPECT_TRUE(m.devices[3].contested);
  EXPECT_EQ(m.devices[3].progress,20);
  p[3] = spawns()[3];
  run(m,50,p);
  EXPECT_FALSE(m.shield(1));
  run(m,70,spawns());
  EXPECT_TRUE(m.shield(1));
}

TEST(Match, ProtectedBaseCaptureRebuildAndWin) {
  auto c = training();
  c.base_hp = c.outpost_hp = c.rebuild_hp = 20;
  Match m(c,names);
  auto p = spawns();
  ASSERT_TRUE(m.order("blue_base","attack"));
  run(m,1,p);
  EXPECT_EQ(m.devices[1].hp,20);
  EXPECT_EQ(m.units[0].ammo,300);
  p[1] = c.sites[1].outpost_card;
  ASSERT_TRUE(m.order("hold",""));
  run(m,50,p);
  ASSERT_TRUE(m.order("blue_outpost",""));
  run(m,1,p,false);
  EXPECT_EQ(m.devices[3].owner,1);
  run(m,1,p);
  EXPECT_EQ(m.devices[3].owner,0);
  EXPECT_EQ(m.devices[3].hp,20);
  EXPECT_TRUE(m.devices[3].full);
  m.devices[1].armor_open = true;
  ASSERT_TRUE(m.order("blue_base",""));
  run(m,3,p);
  EXPECT_EQ(m.winner,"red");
  EXPECT_EQ(m.reason,"base");
}

TEST(Match, ReviveWeaknessAndHealing) {
  auto c = training();
  c.damage = 500;
  Match m(c,names);
  auto p = spawns();
  EXPECT_FALSE(m.order("red2",""));
  ASSERT_TRUE(m.order("blue2","attack"));
  EXPECT_FALSE(m.order("blue2","defend"));
  run(m,1,p);
  EXPECT_FALSE(m.mobile(4));
  ASSERT_TRUE(m.order("hold",""));
  run(m,100,p);
  EXPECT_TRUE(m.mobile(4));
  EXPECT_TRUE(m.units[4].weak);
  EXPECT_DOUBLE_EQ(m.units[4].hp,15);
  p[4] = c.sites[1].supply;
  run(m,10,p);
  EXPECT_FALSE(m.units[4].weak);
  EXPECT_GT(m.units[4].hp,15);
  EXPECT_GT(m.units[4].immune_until,m.tick);
}

TEST(Match, MarkDelayAndDropout) {
  auto c = training();
  Match m(c,names);
  run(m,3,spawns());
  EXPECT_FALSE(m.radar_ready);
  run(m,29,spawns());
  ASSERT_TRUE(m.radar_ready);
  EXPECT_EQ(m.radar.tick,30);
  ASSERT_EQ(m.radar.tracks.size(),3u);
  EXPECT_DOUBLE_EQ(m.radar.tracks[0].progress,120);
  EXPECT_EQ(m.radar.tracks[0].name,"blue1");
  c.radar_loss = 1;
  Match blind(c,names);
  run(blind,32,spawns());
  EXPECT_TRUE(blind.radar.tracks.empty());
  c.radar_loss = 1.5;
  EXPECT_THROW(c.validate(),std::invalid_argument);
}

TEST(Match, FortRequiresControlTimeAndContinuousOccupation) {
  auto c = training();
  Match m(c,names);
  auto p = spawns();
  p[1] = c.sites[1].fort;
  m.devices[3].control = 0;
  run(m,1799,p);
  EXPECT_EQ(m.devices[1].armor_progress,0);
  run(m,99,p);
  EXPECT_FALSE(m.devices[1].armor_open);
  run(m,1,p);
  EXPECT_TRUE(m.devices[1].armor_open);
}
}  // namespace
