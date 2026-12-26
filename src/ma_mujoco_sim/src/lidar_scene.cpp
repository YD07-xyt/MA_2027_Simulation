#include "lidar_scene.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

LidarScene::LidarScene(const mjModel * m, const mjData * d, int sensor_site, int local_body)
    : model_(m), data_(d) {
  if (local_body >= m->nbody || (local_body >= 0 && sensor_site < 0))
    throw std::invalid_argument("Invalid optical mask body");
  if (sensor_site >= m->nsite) throw std::invalid_argument("Invalid sensor site");
  const int body = local_body >= 0 ? local_body : (sensor_site < 0 ? 0 : m->site_bodyid[sensor_site]);
  // The material study carries B's original optical geometry in hidden group 5.
  // Never index both the reference surface and its styled copy.
  int optical_group = 0;
  if (sensor_site >= 0) {
    for (int i = m->body_geomadr[body]; i < m->body_geomadr[body] + m->body_geomnum[body]; ++i)
      if (m->geom_group[i] == 5) optical_group = 5;
  }
  if (sensor_site < 0 && mj_name2id(m, mjOBJ_BODY, "peer1_base_link") >= 0) {
    const int own = mj_name2id(m, mjOBJ_BODY, "base_link");
    for (int g = 0; g < m->ngeom; ++g) {
      const int root = m->body_rootid[m->geom_bodyid[g]];
      if (root > 0 && root != own && m->geom_group[g] == 4) peer_geoms_.push_back(g);
    }
  }
  device_.reset(rtcNewDevice(nullptr));
  if (!device_) throw std::runtime_error("Cannot initialize Embree");
  scene_.reset(rtcNewScene(device_.get()));
  if (!scene_) throw std::runtime_error("Cannot allocate map scene");
  int count = 0;
  for (int i = 0; i < m->ngeom; ++i) {
    if (m->geom_bodyid[i] != body || m->geom_type[i] != mjGEOM_MESH) continue;
    // Group 1 also contains the decorative apron and backdrop. Only physical
    // fence parts are optical surfaces; never trace against solid limit boxes.
    const char * name = mj_id2name(m, mjOBJ_GEOM, i);
    const bool fence = m->geom_group[i] == 1 && name && std::string_view(name).find("fence_") == 0;
    if (sensor_site < 0 ? (m->geom_group[i] != 2 && !fence) : m->geom_group[i] != optical_group) continue;
    if (m->geom_contype[i] || m->geom_conaffinity[i])
      throw std::runtime_error("Contact geom in map surface group");
    const int mesh = m->geom_dataid[i];
    const int nv = m->mesh_vertnum[mesh], nf = m->mesh_facenum[mesh];
    std::unique_ptr<RTCGeometryTy, decltype(&rtcReleaseGeometry)> geom(
        rtcNewGeometry(device_.get(), RTC_GEOMETRY_TYPE_TRIANGLE), rtcReleaseGeometry);
    if (!geom) throw std::bad_alloc();
    auto * vertices = static_cast<float *>(rtcSetNewGeometryBuffer(
        geom.get(), RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, 3 * sizeof(float), nv));
    auto * faces = static_cast<unsigned *>(rtcSetNewGeometryBuffer(
        geom.get(), RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, 3 * sizeof(unsigned), nf));
    if (!vertices || !faces) throw std::bad_alloc();
    // MuJoCo recenters and rotates each compiled mesh into its inertial frame.
    for (int j = 0; j < nv; ++j) {
      const auto * src = m->mesh_vert + 3 * (m->mesh_vertadr[mesh] + j);
      double local[] = {src[0], src[1], src[2]}, world[3];
      mju_mulMatVec3(world, d->geom_xmat + 9 * i, local);
      mju_addTo3(world, d->geom_xpos + 3 * i);
      if (local_body >= 0) {
        mju_subFrom3(world, d->xpos + 3*body);
        mju_mulMatTVec3(local, d->xmat + 9*body, world);
      }
      std::copy_n(local_body >= 0 ? local : world, 3, vertices + 3*j);
    }
    std::copy_n(m->mesh_face + 3 * m->mesh_faceadr[mesh], nf * 3, faces);
    rtcCommitGeometry(geom.get());
    rtcAttachGeometry(scene_.get(), geom.get());
    ++count;
  }
  if (!count && sensor_site < 0) {
    for (int i=0; i<m->ngeom; ++i) {
      if (m->geom_bodyid[i] != 0 || m->geom_type[i] != mjGEOM_BOX || !m->geom_contype[i]) continue;
      auto & box = terrain_.emplace_back();
      mju_copy3(box.pos.data(), d->geom_xpos+3*i);
      mju_copy3(box.size.data(), m->geom_size+3*i);
      std::copy_n(d->geom_xmat+9*i, 9, box.rotation.begin());
    }
  }
  if (!count && terrain_.empty()) throw std::runtime_error(sensor_site < 0 ? "No static map meshes" : "No robot surfaces");
  rtcCommitScene(scene_.get());
  if (rtcGetDeviceError(device_.get()) != RTC_ERROR_NONE)
    throw std::runtime_error("Failed to build static map BVH");
}

void LidarScene::capturePeers(std::vector<Transform> & out) const {
  out.resize(peer_geoms_.size());
  for (size_t i = 0; i < out.size(); ++i) {
    const int g = peer_geoms_[i];
    mju_copy3(out[i].pos.data(), data_->geom_xpos + 3*g);
    std::copy_n(data_->geom_xmat + 9*g, 9, out[i].rotation.begin());
  }
}

std::vector<float> LidarScene::ranges(const std::vector<Ray> & rays, float max_range, float min_range,
                                      const std::vector<Transform> * peers) const {
  if (!std::isfinite(max_range) || max_range <= 0) throw std::invalid_argument("Invalid ray limit");
  if (rays.empty()) return {};
  // Embree completes the whole batch synchronously. Keep independent scratch
  // space for the scan worker and the optional flat map scan.
  thread_local std::vector<RTCRayHit> batch;
  batch.resize(rays.size());
  for (size_t i = 0; i < rays.size(); ++i) {
    const auto & [o, v] = rays[i];
    const double length = mju_norm3(v.data());
    if (!std::isfinite(length) || length <= 0 || !std::isfinite(mju_norm3(o.data())))
      throw std::invalid_argument("Invalid map ray");
    auto & r = batch[i].ray;
    r.time = 0; r.id = 0; r.flags = 0;
    r.org_x = o[0]; r.org_y = o[1]; r.org_z = o[2];
    r.dir_x = v[0] / length; r.dir_y = v[1] / length; r.dir_z = v[2] / length;
    r.tnear = min_range;
    r.tfar = max_range;
    r.mask = ~0u;
    batch[i].hit.geomID = RTC_INVALID_GEOMETRY_ID;
  }
  RTCIntersectContext context;
  rtcInitIntersectContext(&context);
  rtcIntersect1M(scene_.get(), &context, batch.data(), batch.size(), sizeof(RTCRayHit));
  std::vector<float> result;
  result.reserve(rays.size());
  for (const auto & hit : batch)
    result.push_back(hit.hit.geomID == RTC_INVALID_GEOMETRY_ID
                         ? std::numeric_limits<float>::infinity() : hit.ray.tfar);
  for (const auto & box : terrain_) {
    for (size_t i=0; i<rays.size(); ++i) {
      auto dir = rays[i].direction;
      mju_normalize3(dir.data());
      const double t = mju_rayGeom(box.pos.data(), box.rotation.data(), box.size.data(),
                                   rays[i].origin.data(), dir.data(), mjGEOM_BOX);
      if (t >= min_range && t < max_range && t < result[i]) result[i] = t;
    }
  }
  // Query the moving collision envelopes at this physics tick. Reject misses
  // against each bounding sphere before doing an exact primitive intersection.
  for (size_t j = 0; j < peer_geoms_.size(); ++j) {
    const int g = peer_geoms_[j];
    const double * center = peers ? peers->at(j).pos.data() : data_->geom_xpos + 3*g;
    const double * rotation = peers ? peers->at(j).rotation.data() : data_->geom_xmat + 9*g;
    const double radius = model_->geom_rbound[g];
    for (size_t i = 0; i < rays.size(); ++i) {
      const auto & ray = batch[i].ray;
      const auto * origin = rays[i].origin.data();
      const double x = center[0]-origin[0], y = center[1]-origin[1], z = center[2]-origin[2];
      const double along = x*ray.dir_x + y*ray.dir_y + z*ray.dir_z;
      if (along + radius < min_range || along - radius > ray.tfar ||
          x*x + y*y + z*z - along*along > radius*radius) continue;
      const double dir[] = {ray.dir_x, ray.dir_y, ray.dir_z};
      const double hit = mju_rayGeom(center, rotation, model_->geom_size + 3*g,
                                     origin, dir, model_->geom_type[g]);
      if (hit >= min_range && hit < max_range && hit < result[i]) result[i] = hit;
    }
  }
  return result;
}
