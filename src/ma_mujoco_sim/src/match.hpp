#pragma once

#include <array>
#include <deque>
#include <functional>
#include <random>
#include <string>
#include <vector>

// Match logic has no wall clock or ROS dependencies. One tick is 100 ms of
// MuJoCo time. Index 0 is the controlled sentry. Team indices: red 0, blue 1.
namespace arena {
struct Point { double x{}, y{}, z{}; };
struct Profile {
  int hp, ammo, heat_limit, cooling;
};
struct Config {
  int seconds{420}, countdown{5}, base_hp{10000}, outpost_hp{1000}, rebuild_hp{500};
  Profile sentry{400,300,260,30}, infantry{150,150,170,5};
  int damage{20}, fire_interval{3}, seed{2027}, radar_delay{2};
  double range{10}, accuracy{.65}, radar_sigma{.25}, radar_loss{.1}, radar_range{30};
  bool bots_fire{true};
  struct Side {
    Point base, outpost, supply, base_card, fort, outpost_card, hill;
  };
  std::array<Side,2> sites{};
  double radius{.85};
  void validate() const;
};

struct Unit {
  std::string name;
  int team{}, number{};
  Point pos;
  Profile spec{};
  double hp{}, heat{}, revive{}, mark{}, delta{};
  int ammo{}, next_fire{}, immune_until{}, revived{}, last_hit{-1000}, last_seen{};
  bool weak{}, invading{};
  int fort_ticks{}, fort_last{};
  std::string stance{"move"}, target{"auto"};
  int switch_at{};
  bool sentry() const { return number == 7; }
};
struct Device {
  std::string name;
  Point pos;
  int home{}, owner{}, hp{}, maximum{}, control{}, progress{};
  bool base{}, full{true}, contested{}, armor_open{};
  int armor_progress{};
  std::array<int,2> active_until{};
};
struct Track {
  std::string name;
  Point pos;
  double progress{};
};
struct RadarFrame { int tick{}; std::vector<Track> tracks; };
struct Event {
  std::string kind, source, target;
  int amount{};
};
struct Shot { Point from, to; bool hit; };

class Match {
 public:
  using Names = std::array<std::string,6>;
  using Positions = std::array<Point,6>;
  using Visible = std::function<bool(Point, Point, bool)>;
  Match(const Config & config, const Names & names);
  void advance(const Positions & positions, const Visible & visible);
  bool order(const std::string & target, const std::string & stance);
  bool running() const { return tick >= 0 && !finished; }
  bool mobile(size_t i) const { return running() && units[i].hp > 0; }
  bool shield(int side) const;
  int remaining() const;
  std::string phase() const;
  const Config cfg;
  std::array<Unit,6> units{};
  std::array<Device,4> devices{};  // red base, blue base, red outpost, blue outpost
  std::array<int,2> score{}, damage{};
  int tick{};
  bool finished{};
  std::string winner, reason;
  std::vector<Event> events;
  std::vector<Shot> shots;
  RadarFrame radar{-1,{}};
  bool radar_ready{};

 private:
  std::mt19937 combat_rng_, radar_rng_;
  std::deque<RadarFrame> queue_;
  void observe();
  void recover(Unit & u);
  void control(Device & d);
  void fight(const Visible & visible);
  void resolve();
  void rebuild(Device & d);
  bool near(const Unit & u, Point p) const;
};
}  // namespace arena
