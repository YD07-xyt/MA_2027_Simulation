#include "match_ros.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace msg = ma_mujoco_sim::msg;
namespace {
geometry_msgs::msg::Point point(arena::Point p) {
  geometry_msgs::msg::Point result;
  result.x = p.x;
  result.y = p.y;
  result.z = p.z;
  return result;
}

std::string team(int t) { return t ? "blue" : "red"; }
}  // namespace

arena::Config readMatchConfig(rclcpp::Node & node) {
  arena::Config c;
  auto param = [&](const char * name, auto & value) {
    value = node.declare_parameter(std::string("match.")+name,value);
  };
  param("seconds",c.seconds);
  param("countdown",c.countdown);
  param("seed",c.seed);
  param("base_hp",c.base_hp);
  param("outpost_hp",c.outpost_hp);
  param("rebuild_hp",c.rebuild_hp);
  param("damage",c.damage);
  param("fire_interval",c.fire_interval);
  param("range",c.range);
  param("accuracy",c.accuracy);
  param("bots_fire",c.bots_fire);
  param("radar_sigma",c.radar_sigma);
  param("radar_loss",c.radar_loss);
  param("radar_delay",c.radar_delay);
  param("radar_range",c.radar_range);
  param("radius",c.radius);
  auto profile = [&](const std::string & name) {
    const auto v = node.declare_parameter<std::vector<int64_t>>("match."+name,std::vector<int64_t>{});
    if (v.size() != 4 || !std::all_of(v.begin(),v.end(),[](int64_t x) { return x >= 0 && x <= 100000; }))
      throw std::invalid_argument("Bad profile: "+name);
    return arena::Profile{int(v[0]),int(v[1]),int(v[2]),int(v[3])};
  };
  c.sentry = profile("sentry");
  c.infantry = profile("infantry");
  for (int side = 0; side < 2; ++side) {
    auto landmark = [&](const std::string & name) {
      const auto key = "match."+team(side)+"."+name;
      const auto v = node.declare_parameter<std::vector<double>>(key,std::vector<double>{});
      if (v.size() != 3) throw std::invalid_argument("Expected XYZ for "+key);
      return arena::Point{v[0],v[1],v[2]};
    };
    c.sites[side] = {landmark("base"),landmark("outpost"),landmark("supply"),
                     landmark("base_card"),landmark("fort"),landmark("outpost_card"),landmark("hill")};
  }
  c.validate();
  return c;
}

MatchBridge::MatchBridge(rclcpp::Node & node, Simulation & sim, const bool & paused)
    : sim_(sim), paused_(paused) {
  referee_ = node.create_publisher<msg::Referee>("/match/referee",5);
  radar_ = node.create_publisher<msg::Radar>("/match/radar",5);
  event_ = node.create_publisher<msg::MatchEvent>("/match/events",100);
  order_ = node.create_subscription<msg::SentryOrder>("/match/order",1,
      [this](const msg::SentryOrder & order) {
        if (!paused_) sim_.match()->order(order.target,order.stance);
      });
  using Twist = geometry_msgs::msg::Twist;
  for (size_t i = 1; i < sim.robotCount(); ++i) {
    inputs_.push_back(node.create_subscription<Twist>("/sim/robots/"+sim.robotName(i)+"/cmd_vel",1,
        [this,i](const Twist & cmd) {
          if (!paused_) sim_.overridePatrol(i,{cmd.linear.x,cmd.linear.y,cmd.angular.z});
        }));
  }
}

void MatchBridge::publish(const rclcpp::Time & stamp, bool state_only) {
  const auto & m = *sim_.match();
  msg::Referee state;
  state.header.stamp = stamp;
  state.header.frame_id = "map";
  state.phase = paused_ && !m.finished ? "paused" : m.phase();
  state.controlled_robot = sim_.robotName();
  state.countdown = std::max(0,(9-m.tick)/10);
  state.remaining = m.remaining();
  state.winner = m.winner;
  state.reason = m.reason;
  state.control = m.score;
  state.damage = m.damage;
  const int side = m.units[0].team;
  state.supply = point(m.cfg.sites[side].supply);
  state.card_radius = m.cfg.radius;
  for (const auto & u : m.units) {
    auto & r = state.robots.emplace_back();
    r.name = u.name;
    r.team = team(u.team);
    r.number = u.number;
    r.role = u.sentry() ? "sentry" : "infantry";
    r.hp = std::ceil(u.hp);
    r.max_hp = u.spec.hp;
    r.alive = u.hp > 0;
    r.weak = u.weak;
    r.revive_progress_needed = u.revive;
    r.invulnerable_seconds = std::max(0,u.immune_until-std::max(m.tick,0))*.1;
    if (u.team == side) {
      r.heat = u.heat;
      r.heat_limit = u.spec.heat_limit;
      r.ammo = u.ammo;
      r.stance = u.stance;
      r.target = u.target;
      r.switch_cooldown = std::max(0,u.switch_at-std::max(0,m.tick))*.1;
    }
  }
  for (const auto & d : m.devices) {
    auto & f = state.facilities.emplace_back();
    f.name = d.name;
    f.owner = team(d.owner);
    f.position = point(d.pos);
    f.hp = d.hp;
    f.max_hp = d.maximum;
    f.shielded = d.base && m.shield(d.home);
    f.armor_open = d.armor_open;
    f.armor_progress = d.armor_progress/100.f;
    f.controlled_by = team(d.control);
    f.full = d.full;
    f.contested = d.contested;
    f.capture_progress = d.progress/50.f;
    const auto & s = m.cfg.sites[d.home];
    f.primary_card = point(d.base ? s.base_card : s.outpost_card);
    f.secondary_card = point(d.base ? s.fort : s.hill);
  }
  referee_->publish(state);
  if (state_only) return;
  if (m.radar_ready) {
    msg::Radar frame;
    frame.header = state.header;
    frame.header.stamp = rclcpp::Time(stamp.nanoseconds() - (m.tick-m.radar.tick)*100000000LL, RCL_ROS_TIME);
    frame.receiver = sim_.robotName();
    for (const auto & t : m.radar.tracks) {
      auto & track = frame.tracks.emplace_back();
      track.name = t.name;
      track.position = point(t.pos);
      track.mark = t.progress;
      track.vulnerability = t.progress >= 120 ? .20 : t.progress >= 100 ? .15 : 0.;
    }
    radar_->publish(frame);
  }
  for (const auto & e : m.events) {
    msg::MatchEvent event;
    event.header = state.header;
    event.kind = e.kind;
    event.source = e.source;
    event.target = e.target;
    event.amount = e.amount;
    event_->publish(event);
  }
}
