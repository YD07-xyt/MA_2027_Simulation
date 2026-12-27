#include "match.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace arena {
namespace {
std::string color(int side) { return side ? "blue" : "red"; }
double distance(Point a, Point b) { return std::hypot(a.x-b.x, a.y-b.y); }
double logistics(const Device & base) {
  return std::max(.1, 1. - (base.maximum-base.hp)/20000.);
}
}  // namespace

void Config::validate() const {
  if (seconds < 1 || seconds > 3600 || countdown < 0 || countdown > 180 ||
      base_hp < 1 || outpost_hp < 1 || rebuild_hp < 1 || rebuild_hp > outpost_hp ||
      damage < 1 || damage > 10000 || fire_interval < 1 || fire_interval > 600 ||
      !(range > 0 && range <= 50 && accuracy >= 0 && accuracy <= 1 &&
        radar_range > 0 && radar_range <= 100 && radar_sigma >= 0 && radar_sigma <= 10 &&
        radar_loss >= 0 && radar_loss <= 1 && radius > 0 && radius <= 3) ||
      radar_delay < 0 || radar_delay > 100)
    throw std::invalid_argument("Invalid match timing, facility, damage or radar configuration");
  for (const auto & p : {sentry,infantry})
    if (p.hp <= 0 || p.ammo < 0 || p.heat_limit < 10 || p.cooling <= 0)
      throw std::invalid_argument("Invalid robot profile");
  for (const auto & s : sites)
    for (const auto & p : {s.base,s.outpost,s.supply,s.base_card,s.fort,s.outpost_card,s.hill})
      if (!(p.x >= 0 && p.x <= 28 && p.y >= 0 && p.y <= 16 && p.z >= 0 && p.z <= 4))
        throw std::invalid_argument("Match landmarks must be in RMUC map coordinates");
}

Match::Match(const Config & config, const Names & names)
    : cfg(config), tick(-10*cfg.countdown), combat_rng_(cfg.seed), radar_rng_(cfg.seed+1u) {
  cfg.validate();
  for (size_t i = 0; i < names.size(); ++i) {
    auto & u = units[i];
    u.name = names[i];
    if (u.name.empty()) throw std::invalid_argument("Empty robot name");
    u.team = u.name.front() == 'b';
    const int slot = u.name.back() - '0';
    if (slot < 1 || slot > 3 || u.name != color(u.team)+std::to_string(slot) ||
        std::find(names.begin(), names.begin()+i, u.name) != names.begin()+i)
      throw std::invalid_argument("Invalid or duplicate match robot");
    u.number = slot == 1 ? 7 : slot+1;
    u.spec = u.sentry() ? cfg.sentry : cfg.infantry;
    u.hp = u.spec.hp;
    u.ammo = u.spec.ammo;
    if (!u.sentry()) u.stance = "infantry";
  }
  if (!units[0].sentry()) throw std::invalid_argument("Match nav_robot must be red1 or blue1");
  units[0].target = "hold";
  for (int i = 0; i < 4; ++i) {
    auto & d = devices[i];
    d.base = i < 2;
    d.home = d.owner = d.control = i%2;
    d.name = color(d.home) + (d.base ? "_base" : "_outpost");
    d.pos = d.base ? cfg.sites[d.home].base : cfg.sites[d.home].outpost;
    d.hp = d.maximum = d.base ? cfg.base_hp : cfg.outpost_hp;
  }
}

bool Match::shield(int side) const {
  const auto & out = devices[2+side];
  return out.full && out.control == side;
}

int Match::remaining() const {
  return std::max(0, cfg.seconds - std::max(0, tick)/10);
}

std::string Match::phase() const {
  return finished ? "finished" : tick < 0 ? "countdown" : "running";
}

bool Match::near(const Unit & u, Point p) const {
  return distance(u.pos, p) <= cfg.radius && std::abs(u.pos.z-p.z) <= .2;
}

bool Match::order(const std::string & target, const std::string & stance) {
  if (!mobile(0)) return false;
  auto & self = units[0];
  if (!target.empty()) {
    bool valid = target == "auto" || target == "hold";
    for (const auto & u : units) valid |= u.team != self.team && u.name == target;
    for (const auto & d : devices) valid |= d.owner != self.team && d.name == target;
    if (!valid) return false;
  }
  if (!stance.empty() && stance != self.stance) {
    if (stance != "attack" && stance != "defend" && stance != "move") return false;
    if (tick < self.switch_at) return false;
    self.stance = stance;
    self.switch_at = tick+50;
  }
  if (!target.empty()) self.target = target;
  return true;
}

void Match::observe() {
  if (tick % 2 == 0) {
    RadarFrame frame{tick,{}};
    std::normal_distribution<double> error(0, 1);
    std::bernoulli_distribution drop(cfg.radar_loss);
    for (auto & u : units) {
      if (!u.hp) continue;
      const auto & station = cfg.sites[1-u.team].base;
      if (distance(u.pos, station) > cfg.radar_range || drop(radar_rng_)) continue;
      u.last_seen = tick;
      Point p{u.pos.x + cfg.radar_sigma*error(radar_rng_), u.pos.y + cfg.radar_sigma*error(radar_rng_), 0};
      const double e = distance(p,u.pos);
      u.delta = e < 1.6 ? std::max(0.,u.delta) + (e < .8 ? 1. : .5) : std::min(0.,u.delta)-.8;
      u.mark = std::clamp(u.mark+u.delta, 0., 150.);
      if (u.team == units[0].team) continue;
      if (u.mark >= 100) p = {u.pos.x,u.pos.y,0};
      frame.tracks.push_back({u.name,p,u.mark});
    }
    queue_.push_back(std::move(frame));
  }
  for (auto & u : units) {
    if (u.hp && tick-u.last_seen >= 5) {
      u.delta = std::min(0.,u.delta)-.8;
      u.mark = std::max(0.,u.mark+u.delta);
      u.last_seen = tick;
    }
  }
  if (!queue_.empty() && queue_.front().tick + cfg.radar_delay <= tick) {
    radar = std::move(queue_.front());
    queue_.pop_front();
    radar_ready = true;
  }
}

void Match::recover(Unit & u) {
  const auto & base = devices[u.team];
  const bool supply = near(u,cfg.sites[u.team].supply);
  if (!u.hp) {
    u.revive -= (supply || base.hp < 4000) ? .4 : .1;
    if (u.revive > 1e-6) return;
    u.hp = std::ceil(.1*u.spec.hp);
    u.revive = 0;
    u.weak = true;
    u.revived = u.last_seen = tick;
    u.immune_until = tick+300;
    u.delta = 0;
    events.push_back({"revive","",u.name,int(u.hp)});
  }
  bool post = false;
  for (int i = 2; i < 4; ++i) {
    const auto & d = devices[i];
    if (d.control == u.team && d.full && near(u,cfg.sites[d.home].outpost_card)) post = true;
  }
  if (u.weak && (supply || post || near(u,cfg.sites[u.team].base_card))) {
    u.weak = false;
    u.immune_until = std::min(u.immune_until,u.revived+100);
  }
  if (!u.weak && tick%10 == 0 && (supply || post || near(u,cfg.sites[u.team].base_card)))
    u.ammo = std::min(u.spec.ammo,u.ammo+20);
  if (!u.weak && (supply || post)) {
    const double rate = tick >= 2400 && tick - u.last_hit >= 100 ? .25 : .10;
    u.hp = std::min(double(u.spec.hp),u.hp+u.spec.hp*rate*logistics(base)*(supply ? .1 : .05));
  }
  const double multiplier = u.stance == "attack" ? 3. : u.sentry() ? 1./3 : 1.;
  u.heat = std::max(0.,u.heat-u.spec.cooling*multiplier*.1);
}

void Match::rebuild(Device & d) {
  if (!d.base && d.full && d.hp == 0) {
    d.owner = d.control;
    d.hp = cfg.rebuild_hp;
    events.push_back({"rebuilt",color(d.owner),d.name,d.hp});
  }
}

void Match::control(Device & d) {
  const auto & s = cfg.sites[d.home];
  if (d.base) d.armor_progress = d.armor_open ? 100 : 0;
  for (auto & u : units) {
    if (d.base && d.home != u.team) {
      u.invading = false;
      if (tick-u.fort_last > 30) u.fort_ticks = 0;
      if (!d.armor_open) d.armor_progress = std::max(d.armor_progress,u.fort_ticks);
    }
    if (!u.hp || u.weak) continue;
    const bool fort = u.team == d.home ? devices[2+d.home].control != d.home :
        tick >= 1800 && devices[2+d.home].control == u.team;
    if (d.base && !d.armor_open && u.team != d.home && fort && near(u,s.fort)) {
      u.invading = true;
      u.fort_last = tick;
      d.armor_progress = std::max(d.armor_progress,++u.fort_ticks);
      if (u.fort_ticks >= 100) {
        d.armor_open = true;
        for (auto & other : units) if (other.team == u.team) other.invading = false;
        events.push_back({"armor_open",u.name,d.name,0});
      }
    }
    if (d.base ? near(u,s.base_card) || (fort && near(u,s.fort)) :
                 near(u,s.outpost_card) || near(u,s.hill))
      d.active_until[u.team] = tick+20;
  }
  const bool ours = tick < d.active_until[d.control], theirs = tick < d.active_until[1-d.control];
  d.contested = ours && theirs;
  if (d.contested) return;
  const bool capturing = d.full ? theirs : !ours;
  d.progress = std::max(0,d.progress + (capturing ? 1 : -1));
  if (d.progress < 50) return;
  d.progress = 0;
  d.control = 1-d.control;
  d.full = !d.full;
  events.push_back({d.full ? "full" : "temporary",color(d.control),d.name,0});
  rebuild(d);
}

void Match::fight(const Visible & visible) {
  // Pick all shots from one snapshot, then apply damage simultaneously.
  std::array<int,10> pending{};
  for (size_t i = 0; i < units.size(); ++i) {
    auto & u = units[i];
    if (!u.hp || u.weak || !u.ammo || u.heat+10 > u.spec.heat_limit ||
        tick < u.next_fire || u.target == "hold" || (i && !cfg.bots_fire)) continue;
    Point from = u.pos;
    from.z += .18;
    int selected = -1;
    double best = cfg.range+1;
    Point to{};
    auto consider = [&](int id, const std::string & name, Point p) {
      if (u.target != "auto" && name != u.target) return;
      const double range = distance(from,p);
      if (range > cfg.range || range >= best || !visible(from,p,id >= 6)) return;
      selected = id;
      best = range;
      to = p;
    };
    for (int j = 0; j < 6; ++j) {
      const auto & other = units[j];
      if (other.team == u.team || !other.hp || other.immune_until > tick) continue;
      Point pos = other.pos;
      pos.z += .10;
      consider(j,other.name,pos);
    }
    if (selected < 0) {
      for (int j = 0; j < 4; ++j) {
        const auto & d = devices[j];
        if (d.owner != u.team && d.hp && !(d.base && shield(d.home))) consider(6+j,d.name,d.pos);
      }
    }
    if (selected < 0) continue;
    --u.ammo;
    u.heat += 10;
    u.next_fire = tick+cfg.fire_interval;
    // Opening the large plate removes the training hit-probability penalty.
    const bool small_base = selected >= 6 && selected < 8 && !devices[selected-6].armor_open;
    const bool hit = std::bernoulli_distribution(cfg.accuracy * (small_base ? .5 : 1.))(combat_rng_);
    shots.push_back({from,to,hit});
    if (!hit) continue;
    double scale = 1;
    if (selected < 6) {
      const auto & v = units[selected];
      if (v.sentry()) scale *= v.stance == "defend" ? .5 : 1.25;
      if (!v.weak && near(v,cfg.sites[v.team].base_card)) scale *= .5;
      if (v.invading) scale *= 2;
      scale *= v.mark >= 120 ? 1.20 : v.mark >= 100 ? 1.15 : 1.;
    }
    const int amount = std::lround(cfg.damage*scale);
    pending[selected] += amount;
    events.push_back({"hit",u.name,selected < 6 ? units[selected].name : devices[selected-6].name,amount});
  }
  for (int i = 0; i < 6; ++i) {
    if (!pending[i]) continue;
    auto & u = units[i];
    damage[1-u.team] += std::min(int(std::ceil(u.hp)),pending[i]);
    u.hp = std::max(0.,u.hp-pending[i]);
    u.last_hit = tick;
    if (!u.hp) {
      u.heat = 0;
      u.revive = std::round(10.+tick/100.) / logistics(devices[u.team]);
      if (!i) u.target = "hold";
      events.push_back({"death","",u.name,0});
    }
  }
  for (int i = 0; i < 4; ++i) {
    if (!pending[6+i]) continue;
    auto & d = devices[i];
    const int amount = std::min(d.hp,pending[6+i]);
    damage[1-d.owner] += amount;
    d.hp -= amount;
    if (d.hp) continue;
    events.push_back({"destroyed","",d.name,0});
    if (!d.base) {
      d.full = !d.full;
      d.progress = 0;
      rebuild(d);
    }
  }
}

void Match::resolve() {
  const bool down = !devices[0].hp || !devices[1].hp;
  if (!down && tick < 10*cfg.seconds) return;
  finished = true;
  std::array<int,2> hp{};
  for (const auto & u : units) hp[u.team] += int(std::ceil(u.hp));
  auto compare = [&](int red, int blue, const std::string & why) {
    if (red == blue) return false;
    winner = red > blue ? "red" : "blue";
    reason = why;
    return true;
  };
  if (!(down && compare(devices[0].hp,devices[1].hp,"base")) &&
      !compare(score[0],score[1],"control") && !compare(damage[0],damage[1],"damage") &&
      !compare(hp[0],hp[1],"robot_hp")) winner = reason = "draw";
  events.push_back({"finished",winner,reason,0});
}

void Match::advance(const Positions & positions, const Visible & visible) {
  events.clear();
  shots.clear();
  radar_ready = false;
  if (finished) return;
  for (size_t i = 0; i < units.size(); ++i) units[i].pos = positions[i];
  if (++tick <= 0) {
    if (!tick) events.push_back({"started","","",0});
    return;
  }
  for (auto & u : units) recover(u);
  observe();
  for (auto & d : devices) control(d);
  fight(visible);
  if (tick % 10 == 0) {
    if (devices[0].control == devices[1].control) score[devices[0].control] += 3;
    if (devices[2].control == devices[3].control) ++score[devices[2].control];
  }
  resolve();
}
}  // namespace arena
