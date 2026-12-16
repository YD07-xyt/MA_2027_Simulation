// Run without ROS callbacks, so command sampling and sensor time are repeatable.
#include "mid360.hpp"
#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
void place(Simulation & sim, double x, double y, double z) {
  sim.reset();
  auto * d = sim.data();
  d->qpos[0] = x;
  d->qpos[1] = y;
  d->qpos[2] = z;
  mj_forward(sim.model(), d);
  for (int i = 0; i < 500; ++i) sim.step();
}

void motion(Appearance appearance) {
  Simulation sim(ASSETS "/models/test_terrain.xml", appearance);
  for (Command cmd : {Command{1, 0, 0}, Command{0, 1, 0}, Command{1, 0, 2}}) {
    place(sim, 6, 3, .135);
    int t90 = -1;
    for (int i = 0; i < 1500; ++i) {
      if (i % 50 == 0) sim.command(cmd);
      sim.step();
      const auto v = sim.velocity();
      if (t90 < 0 && v[3]*cmd.x + v[4]*cmd.y >= .9) t90 = i+1;
    }
    const auto v = sim.velocity();
    const auto * q = sim.data()->qpos;
    const double x = q[0], y = q[1];
    for (int i = 0; i < 1000; ++i) {
      if (i % 50 == 0) sim.command({});
      sim.step();
    }
    std::cout << "flat cmd=" << cmd.x << ',' << cmd.y << ',' << cmd.yaw
              << " body_twist=" << v[3] << ',' << v[4] << ',' << v[2]
              << " t90_ms=" << t90 << " stop_displacement_m="
              << std::hypot(q[0]-x, q[1]-y) << '\n';
  }
}

void perimeter(Simulation & sim, const LidarScene & scene) {
  // Straight section of the south fence, away from terrain transitions.
  place(sim, 1.4, 1.75, .19);
  const LidarScene::Ray ray{{1.4, 1.75, .16}, {0, -1, 0}};
  for (int group : {1, 2, 3}) {
    mjtByte groups[mjNGROUP]{};
    groups[group] = 1;
    int hit = -1;
    const double range = mj_ray(sim.model(), sim.data(), ray.origin.data(), ray.direction.data(),
                                groups, 1, mj_name2id(sim.model(), mjOBJ_BODY, "base_link"), &hit);
    const char * name = hit < 0 ? "miss" : mj_id2name(sim.model(), mjOBJ_GEOM, hit);
    std::cout << "south group=" << group << " range_m=" << range << " geom="
              << (name ? name : "unnamed") << '\n';
  }
  std::cout << "south Embree range_m=" << scene.ranges({ray}, 40).front() << '\n';
  double max_depth = 0;
  for (int i = 0; i < 4000; ++i) {
    if (i % 50 == 0) sim.command({0, -.5, 0});
    sim.step();
    auto * d = sim.data();
    for (int j = 0; j < d->ncon; ++j) {
      const auto & c = d->contact[j];
      if (std::abs(c.frame[2]) < .5) max_depth = std::max(max_depth, -c.dist);
    }
  }
  std::cout << "south after_4s center_y_m=" << sim.data()->qpos[1]
            << " vy=" << sim.velocity()[4] << " max_side_depth_mm=" << 1000*max_depth << '\n';
}

void clearance(Simulation & sim) {
  const auto * m = sim.model();
  const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
  const mjtByte field[mjNGROUP] = {0, 0, 0, 1, 0, 0};
  const double down[] = {0, 0, -1};
  for (const auto & p : std::vector<LidarScene::Vector>{{9.31, 2.75, .532}, {18.69, 13.25, .532},
           {13.97, 1.06, .478}, {14.03, 14.94, .478}, {14.92, 2.04, .304}, {13.08, 13.96, .304}}) {
    const double inside[] = {p[0], p[1], p[2] - .1};
    const double floor = mj_ray(m, sim.data(), inside, down, field, 1, -1, nullptr);
    if (floor < 0) throw std::runtime_error("Missing tunnel floor");
    place(sim, p[0], p[1], inside[2] - floor + .132);
    int contacts = 0;
    for (int i = 0; i < sim.data()->ncon; ++i) {
      const auto & c = sim.data()->contact[i];
      const int robot = m->geom_bodyid[c.geom1] == base ? c.geom1 : c.geom2;
      if (m->geom_bodyid[robot] == base && m->geom_type[robot] == mjGEOM_MESH) ++contacts;
    }
    std::cout << "tunnel xy=" << p[0] << ',' << p[1] << " fixed_hull_contacts=" << contacts << '\n';
  }
}

void scan(Simulation & sim, const LidarScene & scene) {
  sim.reset();
  for (int i = 0; i < 500; ++i) sim.step();
  const int site = mj_name2id(sim.model(), mjOBJ_SITE, "livox_frame");
  if (site < 0) throw std::runtime_error("Missing Livox site");
  Mid360::Pose pose;
  mju_copy3(pose.position.data(), sim.data()->site_xpos + 3*site);
  mju_mat2Quat(pose.rotation.data(), sim.data()->site_xmat + 9*site);
  Mid360 sensor(scene, ASSETS "/patterns/mid360.bin", sim.model(), sim.data());
  sensor.reset(pose);
  size_t frames = 0, returns = 0, least = 20000, most = 0;
  for (int i = 0; i < 4000; ++i) {
    if (auto cloud = sensor.step(pose)) {
      const auto n = cloud->points.size();
      ++frames;
      returns += n;
      least = std::min(least, n);
      most = std::max(most, n);
    }
  }
  if (frames != 40) throw std::runtime_error("Incomplete scan cycle");
  std::cout << "RMUC spawn, fixed pose, frames=" << frames << " mean_returns="
            << double(returns)/frames << " min=" << least << " max=" << most
            << " hit_ratio=" << double(returns)/(frames*20000) << '\n';
}
}  // namespace

int main(int argc, char ** argv) {
  const bool exclude_ring = argc == 2 && std::string(argv[1]) == "--exclude-cad-ring";
  const bool realistic = argc == 2 && std::string(argv[1]) == "--realistic";
  if (argc != 1 && !exclude_ring && !realistic) {
    std::cerr << "Usage: fidelity_probe [--exclude-cad-ring | --realistic]\n";
    return 2;
  }
  std::cout << std::fixed << std::setprecision(5);
  const auto appearance = realistic ? Appearance::Realistic : (exclude_ring ? Appearance::Cad : Appearance::Original);
  std::cout << (realistic ? "B: realistic\n" : (exclude_ring ? "B: CAD ring excluded\n" : "A: original CAD\n"));
  motion(appearance);
  Simulation sim(ASSETS "/models/RMUC2027.xml", appearance);
  LidarScene scene(sim.model(), sim.data());
  scan(sim, scene);
  perimeter(sim, scene);
  clearance(sim);
}
