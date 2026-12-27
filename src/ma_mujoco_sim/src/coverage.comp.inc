R"GLSL(#version 430 core
// Input contains all three original positions and shading normals per face.
// Output is a packed, world-space triangle stream for MuJoCo's VBO renderer.
layout(local_size_x=128) in;
layout(std430, binding=0) readonly buffer Source { float corners[]; };
layout(std430, binding=1) writeonly buffer Vertices { float vertices[]; };
layout(std430, binding=2) writeonly buffer Normals { float normals[]; };
layout(std430, binding=3) buffer Counters { uint counts[]; };

uniform mat3 rotation;
uniform vec3 translation;
uniform uint count, slot;
uniform vec3 eye, light;
uniform mat3 cameraAxes, lightAxes;
uniform vec4 projection;  // pixel scale xy and pixel origin zw
uniform vec2 shadow;      // texels per metre, centre
uniform vec4 sampleX, sampleY;
shared uint accepted, base;

vec3 load3(int offset) {
  return vec3(corners[offset], corners[offset+1], corners[offset+2]);
}

// An expanded bounding box must contain a sample of at least one of the
// actual MSAA lattices or of the single-sample shadow depth texture.
// Leave a guard for subpixel snapping and floating-point projection error.
uniform float pad;
bool touchesCamera(vec3 a, vec3 b, vec3 c) {
  a = cameraAxes * (a-eye);
  b = cameraAxes * (b-eye);
  c = cameraAxes * (c-eye);
  if (min(a.z, min(b.z,c.z)) < 1.0) return true;
  vec2 p = projection.xy * (a.xy/a.z) + projection.zw;
  vec2 q = projection.xy * (b.xy/b.z) + projection.zw;
  vec2 r = projection.xy * (c.xy/c.z) + projection.zw;
  vec2 lo = min(p,min(q,r)) - pad, hi = max(p,max(q,r)) + pad;
  vec4 dx = ceil(lo.x - sampleX) + sampleX - hi.x;
  vec4 dy = ceil(lo.y - sampleY) + sampleY - hi.y;
  return any(lessThanEqual(max(dx,dy), vec4(0)));
}

bool touchesShadow(vec3 a, vec3 b, vec3 c) {
  vec2 p = (lightAxes * (a-light)).xy * shadow.x + shadow.y;
  vec2 q = (lightAxes * (b-light)).xy * shadow.x + shadow.y;
  vec2 r = (lightAxes * (c-light)).xy * shadow.x + shadow.y;
  vec2 lo = min(p,min(q,r)) - pad, hi = max(p,max(q,r)) + pad;
  return all(lessThanEqual(ceil(lo-0.5)+0.5, hi));
}

void emitCorner(uint dst, vec3 p, int src) {
  vec3 n = rotation * load3(src+3);
  for (uint k=0u; k<3u; ++k) {
    vertices[dst+k] = p[k];
    normals[dst+k] = n[k];
  }
}

void main() {
  if (gl_LocalInvocationIndex == 0u) accepted = 0u;
  barrier();
  uint face = gl_GlobalInvocationID.x;
  int src = int(face)*18;
  vec3 a,b,c;
  bool keep = false;
  uint offset = 0u;
  if (face < count) {
    a = rotation * load3(src) + translation;
    b = rotation * load3(src+6) + translation;
    c = rotation * load3(src+12) + translation;
    keep = touchesCamera(a,b,c) || touchesShadow(a,b,c);
    if (keep) offset = atomicAdd(accepted,1u);
  }
  barrier();
  if (gl_LocalInvocationIndex == 0u) base = atomicAdd(counts[slot],accepted);
  barrier();
  // Above half coverage the host uses the original full mesh. Never truncate.
  if (keep && base + offset < count/2u) {
    uint dst = 9u*(base+offset);
    emitCorner(dst,a,src);
    emitCorner(dst+3u,b,src+6);
    emitCorner(dst+6u,c,src+12);
  }
}
)GLSL"
