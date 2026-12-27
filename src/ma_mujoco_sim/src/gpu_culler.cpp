#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>
#include "gpu_culler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numeric>

namespace {
constexpr const char * shader =
#include "coverage.comp.inc"
;

GLuint buildProgram() {
  const GLuint cs = glCreateShader(GL_COMPUTE_SHADER);
  glShaderSource(cs, 1, &shader, nullptr);
  glCompileShader(cs);
  int ok = 0;
  char log[2048]{};
  glGetShaderiv(cs, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    glGetShaderInfoLog(cs, sizeof(log), nullptr, log);
    std::fprintf(stderr, "[viewer] coverage shader: %s\n", log);
    glDeleteShader(cs);
    return 0;
  }
  const GLuint program = glCreateProgram();
  glAttachShader(program, cs);
  glLinkProgram(program);
  glDeleteShader(cs);
  glGetProgramiv(program, GL_LINK_STATUS, &ok);
  if (!ok) {
    glGetProgramInfoLog(program, sizeof(log), nullptr, log);
    std::fprintf(stderr, "[viewer] coverage program: %s\n", log);
    glDeleteProgram(program);
    return 0;
  }
  return program;
}

using Vec = std::array<float, 3>;

Vec cross(Vec a, Vec b) {
  return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
}

float dot(Vec a, Vec b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }

Vec unit(Vec v) {
  const float length = std::sqrt(dot(v,v));
  if (length > 0) for (auto & x : v) x /= length;
  return v;
}

Vec load(const float * v) { return {v[0], v[1], v[2]}; }

void axes(GLint location, Vec forward, Vec up) {
  const Vec f = unit(forward), right = unit(cross(f,up)), u = unit(cross(right,f));
  const float rows[]{right[0],right[1],right[2], u[0],u[1],u[2], f[0],f[1],f[2]};
  glUniformMatrix3fv(location, 1, GL_TRUE, rows);
}

// Match MuJoCo 3.3.7's hard-edge normals for untextured CAD. Keep face
// corners separate, including duplicate positions with different normals.
std::vector<float> corners(const mjModel * model, int id) {
  const int count = model->mesh_facenum[id];
  std::vector<float> data(18 * count);
  for (int i = 0; i < count; ++i) {
    const int first = 3 * (model->mesh_faceadr[id] + i);
    Vec p[3], n[3], ab{}, ac{};
    for (int j = 0; j < 3; ++j) {
      p[j] = load(model->mesh_vert + 3*(model->mesh_vertadr[id] + model->mesh_face[first+j]));
      n[j] = load(model->mesh_normal + 3*(model->mesh_normaladr[id] + model->mesh_facenormal[first+j]));
    }
    for (int k = 0; k < 3; ++k) {
      ab[k] = p[1][k] - p[0][k];
      ac[k] = p[2][k] - p[0][k];
    }
    const auto normal = unit(cross(ab,ac));
    for (int j = 0; j < 3; ++j) {
      auto * dst = data.data()+18*i+6*j;
      const Vec shade = dot(normal,n[j]) < .8f ? normal : n[j];
      std::copy_n(p[j].data(),3,dst);
      std::copy_n(shade.data(),3,dst+3);
    }
  }
  return data;
}

bool error(const char * stage) {
  const GLenum code = glGetError();
  if (code == GL_NO_ERROR) return false;
  std::fprintf(stderr, "[viewer] GPU culling %s error 0x%x, reverting to original meshes\n",
               stage, code);
  return true;
}
}  // namespace

GpuCuller::~GpuCuller() {
  if (program_) glDeleteProgram(program_);
  if (!owned_.empty()) glDeleteBuffers(static_cast<int>(owned_.size()), owned_.data());
}

bool GpuCuller::initialize(const mjModel * model) {
  // This adapter relies on 3.3.7's world-space VBO drawing convention.
  if (std::strcmp(mj_versionString(), "3.3.7") != 0 || model->nskin) return false;
  int major = 0, minor = 0, bits = 0;
  glGetIntegerv(GL_MAJOR_VERSION, &major);
  glGetIntegerv(GL_MINOR_VERSION, &minor);
  glGetIntegerv(GL_SUBPIXEL_BITS, &bits);
  if (error("version") || major*10+minor < 43 || bits < 4) return false;
  guard_ = .02f + std::ldexp(1.f,-bits);
  program_ = buildProgram();
  if (!program_) return false;
  auto buffer = [&](size_t bytes, const void * data = nullptr) {
    GLuint name = 0;
    glGenBuffers(1, &name);
    owned_.push_back(name);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, name);
    glBufferData(GL_SHADER_STORAGE_BUFFER, bytes, data, data ? GL_STATIC_DRAW : GL_DYNAMIC_COPY);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    return name;
  };

  slots_.assign(model->ngeom, -1);
  streams_.resize(model->nmesh);
  int largest = 0;
  for (int g = 0; g < model->ngeom; ++g) {
    if (model->geom_type[g] != mjGEOM_MESH || model->geom_group[g] != 0 ||
        !model->geom_bodyid[g]) continue;
    const int id = model->geom_dataid[g];
    if (id < 0 || model->mesh_texcoordadr[id] >= 0) continue;
    const auto * name = mj_id2name(model, mjOBJ_MESH, id);
    if (!name || std::strncmp(name,"sentry_",7) != 0) continue;
    const int size = model->mesh_facenum[id];
    if (size < 45000 || size > 1000000) continue;
    if (!streams_[id]) {
      const auto data = corners(model,id);
      streams_[id] = buffer(data.size()*sizeof(float), data.data());
      if (error("upload")) return false;
    }
    const auto bytes = 9 * (size/2) * sizeof(float);
    slots_[g] = static_cast<int>(mesh_.size());
    mesh_.push_back(id);
    sizes_.push_back(size);
    largest = std::max(largest, size/2);
    positions_.push_back(buffer(bytes));
    normals_.push_back(buffer(bytes));
    if (error("allocation")) return false;
  }
  if (!largest) return false;
  std::vector<unsigned> indices(3*largest);
  std::iota(indices.begin(), indices.end(), 0u);
  faces_.assign(mesh_.size(), buffer(indices.size()*sizeof(unsigned), indices.data()));
  texcoords_.assign(mesh_.size(), 0);
  visible_.resize(mesh_.size());
  counts_ = buffer(mesh_.size()*sizeof(int));
  if (error("counters")) return false;
  std::fprintf(stderr, "[viewer] GPU culling ready | %zu dense mesh instances | B toggles\n", mesh_.size());
  enabled_ = true;
  return true;
}

bool GpuCuller::compact(mjrRect viewport, const mjvScene & scene, const mjrContext & context) {
  if (context.readPixelFormat != GL_RGB || scene.stereo != mjSTEREO_NONE || scene.enabletransform || scene.nskin ||
      scene.flags[mjRND_WIREFRAME] || scene.flags[mjRND_SEGMENT] ||
      !scene.flags[mjRND_SHADOW] || !context.shadowFBO || context.shadowClip <= 0 ||
      viewport.width > 8192 || viewport.height > 8192) return false;
  const auto cam = mjv_averageCamera(scene.camera, scene.camera+1);
  if (cam.orthographic || cam.frustum_near <= 0) return false;
  const mjvLight * sun = nullptr;
  for (int i = 0; i < scene.nlight; ++i) {
    const auto & light = scene.lights[i];
    if (!light.castshadow) continue;
    if (sun || light.type != mjLIGHT_DIRECTIONAL) return false;
    sun = &light;
  }
  if (!sun) return false;

  // Leave nearby robots on the standard path. At close range the majority
  // of faces may be visible, and there is little to gain by compacting them.
  geoms_.assign(scene.geoms, scene.geoms+scene.ngeom);
  bool work = false;
  for (auto & g : geoms_) {
    if (g.type == mjGEOM_SKIN || g.reflectance > 0) return false;
    if (g.type != mjGEOM_MESH || g.objtype != mjOBJ_GEOM || g.rgba[3] < 1 ||
        g.objid < 0 || static_cast<size_t>(g.objid) >= slots_.size()) continue;
    const int slot = slots_[g.objid];
    if (slot < 0 || g.dataid != 2*mesh_[slot]) continue;
    Vec delta{};
    for (int j = 0; j < 3; ++j) delta[j] = g.pos[j] - cam.pos[j];
    if (dot(delta,load(cam.forward)) < 4.f + g.modelrbound) continue;
    work = true;
    g.type = mjGEOM_SKIN;
    g.objid = slot;
  }
  if (!work) return false;
  int samples = 0;
  glGetIntegerv(GL_SAMPLES, &samples);
  if (samples != 4) return false;
  float x[4], y[4];
  for (int i = 0; i < 4; ++i) {
    float p[2]{};
    glGetMultisamplefv(GL_SAMPLE_POSITION, i, p);
    x[i] = p[0];
    y[i] = p[1];
  }
  glUseProgram(program_);
  auto loc = [&](const char * name) { return glGetUniformLocation(program_, name); };
  glUniform4fv(loc("sampleX"), 1, x);
  glUniform4fv(loc("sampleY"), 1, y);
  glUniform1f(loc("pad"), guard_);
  glUniform3fv(loc("eye"), 1, cam.pos);
  axes(loc("cameraAxes"), load(cam.forward), load(cam.up));
  const float h = cam.frustum_top - cam.frustum_bottom;
  const float w = cam.frustum_width ? 2*cam.frustum_width : h*viewport.width/viewport.height;
  glUniform4f(loc("projection"), cam.frustum_near*viewport.width/w,
              cam.frustum_near*viewport.height/h, viewport.width*(.5f-cam.frustum_center/w),
              -viewport.height*cam.frustum_bottom/h);

  // MuJoCo's directional shadow map has a one-texel border and an up
  // vector perpendicular to the light and the negative X axis (Y at a pole).
  const auto dir = load(sun->dir);
  auto up = cross(dir, {-1,0,0});
  if (dot(up,up) <= .01f) up = cross(dir, {0,1,0});
  axes(loc("lightAxes"), dir, unit(up));
  glUniform3fv(loc("light"), 1, sun->pos);
  glUniform2f(loc("shadow"), (context.shadowSize-2)/(2*context.shadowClip), .5f*context.shadowSize);

  std::fill(visible_.begin(),visible_.end(),0);
  const auto bytes = visible_.size()*sizeof(int);
  glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, counts_);
  glBindBuffer(GL_SHADER_STORAGE_BUFFER, counts_);
  glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, visible_.data());
  const GLint rotation = loc("rotation"), translation = loc("translation");
  const GLint slot_id = loc("slot"), count = loc("count");
  for (const auto & g : geoms_) {
    if (g.type != mjGEOM_SKIN) continue;
    const int i = g.objid;
    glUniformMatrix3fv(rotation, 1, GL_TRUE, g.mat);
    glUniform3fv(translation, 1, g.pos);
    glUniform1ui(slot_id, i);
    glUniform1ui(count, sizes_[i]);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, streams_[mesh_[i]]);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, positions_[i]);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, normals_[i]);
    glDispatchCompute((sizes_[i]+127)/128, 1, 1);
  }
  glMemoryBarrier(GL_VERTEX_ATTRIB_ARRAY_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT |
                  GL_SHADER_STORAGE_BARRIER_BIT);
  glUseProgram(0);
  // One counter read for all instances. Vertex data stays on the GPU.
  glBindBuffer(GL_SHADER_STORAGE_BUFFER, counts_);
  glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, bytes, visible_.data());
  for (int i = 0; i < 4; ++i) glBindBufferBase(GL_SHADER_STORAGE_BUFFER, i, 0);
  if (error("dispatch")) enabled_ = false;
  return enabled_;
}

int GpuCuller::render(mjrRect viewport, mjvScene & scene, mjrContext & context) {
  int skipped = 0;
  if (enabled_ && compact(viewport,scene,context)) {
    for (int j = 0; j < scene.ngeom; ++j) {
      auto & g = geoms_[j];
      if (g.type != mjGEOM_SKIN) continue;
      const int i = g.objid;
      if (visible_[i] <= 0 || visible_[i] > sizes_[i]/2) g = scene.geoms[j];
      else skipped += sizes_[i]-visible_[i];
    }
  }
  if (!skipped) {
    if (!checked_ && enabled_ && !reported_bypass_) {
      std::fprintf(stderr, "[viewer] GPU culling bypassed for this view, drawing original meshes\n");
      reported_bypass_ = true;
    }
    mjr_render(viewport, &scene, &context);
    return 0;
  }

  // Non-owning views for this call only. 3.3.7 uploads dynamic skin data
  // for scene.nskin entries, then draws world-space VBOs by geom.objid.
  // We supply already resident rigid geometry, so no CPU skin uploads.
  auto view = scene;
  auto gl = context;
  view.geoms = geoms_.data();
  view.skinfacenum = visible_.data();
  gl.skinvertVBO = positions_.data();
  gl.skinnormalVBO = normals_.data();
  gl.skinfaceVBO = faces_.data();
  gl.skintexcoordVBO = texcoords_.data();
  mjr_render(viewport, &view, &gl);
  if (error("draw")) {
    enabled_ = false;
    mjr_render(viewport, &scene, &context);
    return 0;
  }
  if (!checked_) {
    // Once per session, compare the same physics snapshot and camera before
    // any HUD drawing. Always present the reference on this first frame.
    checked_ = true;
    const size_t pixels = static_cast<size_t>(viewport.width)*viewport.height;
    std::vector<unsigned char> test(3*pixels), reference(3*pixels);
    GLint alignment = 0;
    glGetIntegerv(GL_PACK_ALIGNMENT, &alignment);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    mjr_readPixels(test.data(), nullptr, viewport, &context);
    mjr_render(viewport, &scene, &context);
    mjr_readPixels(reference.data(), nullptr, viewport, &context);
    glPixelStorei(GL_PACK_ALIGNMENT, alignment);
    size_t changed = 0;
    for (size_t k = 0; k < test.size(); k += 3) {
      for (int channel = 0; channel < 3; ++channel) {
        if (std::abs(test[k+channel]-reference[k+channel]) > 12) {
          ++changed;
          break;
        }
      }
    }
    enabled_ = !error("comparison") && changed <= pixels/2000;
    std::fprintf(stderr, "[viewer] GPU culling check | %zu/%zu pixels differ by >12 | %s\n",
                 changed, pixels, enabled_ ? "enabled" : "reverted to original meshes");
    return 0;
  }
  return skipped;
}
