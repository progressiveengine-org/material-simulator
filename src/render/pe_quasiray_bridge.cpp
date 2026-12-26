// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_quasiray_bridge.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ms {

namespace {

constexpr float kPiF = 3.14159265358979323846f;

inline std::array<float, 3> add3(const std::array<float, 3>& a, const std::array<float, 3>& b) noexcept {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline std::array<float, 3> sub3(const std::array<float, 3>& a, const std::array<float, 3>& b) noexcept {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline std::array<float, 3> mul3(const std::array<float, 3>& a, float s) noexcept {
  return {a[0] * s, a[1] * s, a[2] * s};
}
inline float dot3(const std::array<float, 3>& a, const std::array<float, 3>& b) noexcept {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline std::array<float, 3> cross3(const std::array<float, 3>& a, const std::array<float, 3>& b) noexcept {
  return {
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  };
}
inline std::array<float, 3> norm3(const std::array<float, 3>& v) noexcept {
  const float l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (l < 1e-8f) return {0.0f, 1.0f, 0.0f};
  const float inv = 1.0f / l;
  return {v[0] * inv, v[1] * inv, v[2] * inv};
}

inline uint32_t pcgHash(uint32_t v) noexcept {
  uint32_t state = v * 747796405u + 2891336453u;
  uint32_t word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
  return (word >> 22u) ^ word;
}
inline float rand01(uint32_t& seed) noexcept {
  seed = pcgHash(seed);
  return static_cast<float>(seed & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

inline void makeOrthonormalBasis(
    const std::array<float, 3>& n,
    std::array<float, 3>& t,
    std::array<float, 3>& b) noexcept {
  const std::array<float, 3> up = (std::abs(n[1]) < 0.92f)
                                      ? std::array<float, 3>{0.0f, 1.0f, 0.0f}
                                      : std::array<float, 3>{1.0f, 0.0f, 0.0f};
  t = norm3(cross3(up, n));
  b = cross3(n, t);
}

inline void pushTriSmooth(
    fs::gi::Blas& blas,
    const std::array<float, 3>& p0,
    const std::array<float, 3>& p1,
    const std::array<float, 3>& p2,
    const std::array<float, 3>& n0,
    const std::array<float, 3>& n1,
    const std::array<float, 3>& n2,
    uint32_t mat_id,
    uint32_t mesh_id) {
  fs::gi::GpuTriangle t{};
  t.v0[0] = p0[0]; t.v0[1] = p0[1]; t.v0[2] = p0[2]; t.v0[3] = 0.0f;
  t.v1[0] = p1[0]; t.v1[1] = p1[1]; t.v1[2] = p1[2]; t.v1[3] = 0.0f;
  t.v2[0] = p2[0]; t.v2[1] = p2[1]; t.v2[2] = p2[2]; t.v2[3] = 1.0f;
  t.n0[0] = n0[0]; t.n0[1] = n0[1]; t.n0[2] = n0[2]; t.n0[3] = 0.0f;
  t.n1[0] = n1[0]; t.n1[1] = n1[1]; t.n1[2] = n1[2]; t.n1[3] = 1.0f;
  t.n2[0] = n2[0]; t.n2[1] = n2[1]; t.n2[2] = n2[2]; t.n2[3] = 1.0f;
  t.materialId = mat_id;
  t.meshId = mesh_id;
  t.localTriId = static_cast<uint32_t>(blas.triangles.size());
  blas.triangles.push_back(t);
}

inline void pushTri(
    fs::gi::Blas& blas,
    const std::array<float, 3>& p0,
    const std::array<float, 3>& p1,
    const std::array<float, 3>& p2,
    uint32_t mat_id,
    uint32_t mesh_id) {
  const auto n = norm3(cross3(sub3(p1, p0), sub3(p2, p0)));
  fs::gi::GpuTriangle t{};
  t.v0[0] = p0[0]; t.v0[1] = p0[1]; t.v0[2] = p0[2]; t.v0[3] = 0.0f;
  t.v1[0] = p1[0]; t.v1[1] = p1[1]; t.v1[2] = p1[2]; t.v1[3] = 0.0f;
  t.v2[0] = p2[0]; t.v2[1] = p2[1]; t.v2[2] = p2[2]; t.v2[3] = 1.0f;
  t.n0[0] = n[0];  t.n0[1] = n[1];  t.n0[2] = n[2];  t.n0[3] = 0.0f;
  t.n1[0] = n[0];  t.n1[1] = n[1];  t.n1[2] = n[2];  t.n1[3] = 1.0f;
  t.n2[0] = n[0];  t.n2[1] = n[1];  t.n2[2] = n[2];  t.n2[3] = 1.0f;
  t.materialId = mat_id;
  t.meshId = mesh_id;
  t.localTriId = static_cast<uint32_t>(blas.triangles.size());
  blas.triangles.push_back(t);
}

void appendBox(
    fs::gi::Blas& blas,
    float cx, float cy, float cz,
    float sx, float sy, float sz,
    uint32_t mat_id,
    uint32_t mesh_id) {
  const float x0 = cx - 0.5f * sx, x1 = cx + 0.5f * sx;
  const float y0 = cy - 0.5f * sy, y1 = cy + 0.5f * sy;
  const float z0 = cz - 0.5f * sz, z1 = cz + 0.5f * sz;
  const std::array<float, 3> v[8] = {
      {x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
      {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1},
  };
  const int f[12][3] = {
      {4, 5, 6}, {4, 6, 7},  // +Z
      {1, 0, 3}, {1, 3, 2},  // -Z
      {5, 1, 2}, {5, 2, 6},  // +X
      {0, 4, 7}, {0, 7, 3},  // -X
      {7, 6, 2}, {7, 2, 3},  // +Y
      {0, 1, 5}, {0, 5, 4},  // -Y
  };
  for (int i = 0; i < 12; ++i) pushTri(blas, v[f[i][0]], v[f[i][1]], v[f[i][2]], mat_id, mesh_id);
}

void appendCylinder(
    fs::gi::Blas& blas,
    float cx, float cy, float cz,
    float r_top, float r_bot, float h,
    int segs,
    uint32_t mat_id,
    uint32_t mesh_id) {
  const float y0 = cy - 0.5f * h;
  const float y1 = cy + 0.5f * h;
  const std::array<float, 3> c_top{cx, y1, cz};
  const std::array<float, 3> c_bot{cx, y0, cz};
  for (int i = 0; i < segs; ++i) {
    const float a0 = (2.0f * kPiF * static_cast<float>(i)) / static_cast<float>(segs);
    const float a1 = (2.0f * kPiF * static_cast<float>(i + 1)) / static_cast<float>(segs);
    const std::array<float, 3> b0{cx + r_bot * std::cos(a0), y0, cz + r_bot * std::sin(a0)};
    const std::array<float, 3> b1{cx + r_bot * std::cos(a1), y0, cz + r_bot * std::sin(a1)};
    const std::array<float, 3> t0{cx + r_top * std::cos(a0), y1, cz + r_top * std::sin(a0)};
    const std::array<float, 3> t1{cx + r_top * std::cos(a1), y1, cz + r_top * std::sin(a1)};
    pushTri(blas, b0, t0, t1, mat_id, mesh_id);
    pushTri(blas, b0, t1, b1, mat_id, mesh_id);
    pushTri(blas, c_top, t1, t0, mat_id, mesh_id);
    pushTri(blas, c_bot, b0, b1, mat_id, mesh_id);
  }
}

fs::gi::Blas buildQuartzCrystalBlas(uint32_t mat_id, uint32_t mesh_id) {
  fs::gi::Blas blas;
  blas.name = "quartz_crystal_polyhedron";
  const std::array<float, 3> pts[8] = {
      { 0.04f,  0.94f,  0.02f},  // top apex
      {-0.04f, -0.82f, -0.02f},  // bottom apex
      { 0.94f,  0.14f,  0.08f},
      { 0.36f,  0.22f,  0.88f},
      {-0.62f,  0.10f,  0.74f},
      {-0.96f,  0.18f, -0.14f},
      {-0.34f,  0.06f, -0.90f},
      { 0.56f,  0.20f, -0.76f},
  };
  const int tris[12][3] = {
      {0, 3, 2}, {0, 4, 3}, {0, 5, 4}, {0, 6, 5}, {0, 7, 6}, {0, 2, 7},
      {1, 2, 3}, {1, 3, 4}, {1, 4, 5}, {1, 5, 6}, {1, 6, 7}, {1, 7, 2},
  };
  for (int i = 0; i < 12; ++i) {
    pushTri(blas, pts[tris[i][0]], pts[tris[i][1]], pts[tris[i][2]], mat_id, mesh_id);
  }
  blas.buildSah();
  return blas;
}

fs::gi::GpuMaterial makeMat(
    std::array<float, 3> albedo,
    float rough,
    float metal,
    float clearcoat = 0.0f,
    std::array<float, 3> emissive = {0.0f, 0.0f, 0.0f},
    float emissive_str = 0.0f,
    float sss_str = 0.0f) {
  fs::gi::GpuMaterial m{};
  m.albedo[0] = albedo[0]; m.albedo[1] = albedo[1]; m.albedo[2] = albedo[2]; m.albedo[3] = 1.0f;
  m.emissive[0] = emissive[0]; m.emissive[1] = emissive[1]; m.emissive[2] = emissive[2]; m.emissive[3] = emissive_str;
  m.pbr[0] = rough; m.pbr[1] = metal; m.pbr[2] = 1.54f; m.pbr[3] = clearcoat;
  m.absorption[3] = (sss_str > 0.01f) ? static_cast<float>(fs::gi::MaterialType::SubsurfaceOrganic)
                                      : static_cast<float>(fs::gi::MaterialType::OpaquePbr);
  m.sssRadius[0] = 0.012f; m.sssRadius[1] = 0.008f; m.sssRadius[2] = 0.004f; m.sssRadius[3] = sss_str;
  return m;
}

std::array<float, 3> sampleStudioHdri(const std::array<float, 3>& dir) noexcept {
  const auto d = norm3(dir);
  // Black-curtain macro photography studio with two crisp rectangular softbox panels & low cool rim!
  const float hor = std::exp(-std::abs(d[1]) * 4.5f);
  std::array<float, 3> env{
      0.016f + 0.042f * hor,
      0.020f + 0.056f * hor,
      0.028f + 0.082f * hor,
  };
  const auto sb1 = norm3({2.5f, 2.75f, 1.85f});
  const auto sb2 = norm3({-2.5f, 1.85f, -2.05f});
  const float d1 = std::max(0.0f, dot3(d, sb1));
  const float d2 = std::max(0.0f, dot3(d, sb2));
  const float panel1 = std::pow(d1, 24.0f) * 3.8f + std::pow(d1, 5.0f) * 0.22f;
  const float panel2 = std::pow(d2, 18.0f) * 1.4f + std::pow(d2, 4.0f) * 0.14f;
  env[0] += panel1 * 1.05f + panel2 * 0.55f;
  env[1] += panel1 * 0.98f + panel2 * 0.78f;
  env[2] += panel1 * 0.86f + panel2 * 1.12f;
  return env;
}

inline std::array<float, 3> acesFilm(const std::array<float, 3>& x) noexcept {
  auto ch = [](float v) noexcept -> float {
    v = std::max(0.0f, v);
    const float n = v * (2.51f * v + 0.03f);
    const float d = v * (2.43f * v + 0.59f) + 0.14f;
    return std::clamp(n / std::max(1e-5f, d), 0.0f, 1.0f);
  };
  return {ch(x[0]), ch(x[1]), ch(x[2])};
}

inline uint8_t linToSrgbU8(float c) noexcept {
  c = std::clamp(c, 0.0f, 1.0f);
  const float s = (c <= 0.0031308f) ? (c * 12.92f) : (1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f);
  return static_cast<uint8_t>(std::clamp(std::round(s * 255.0f), 0.0f, 255.0f));
}

}  // namespace

QuasiRaySceneStats buildChladniQuasiRayPackedScene(
    const ChladniCymatics3DSolver& sim,
    fs::gi::PackedScene& out_scene,
    uint32_t max_sand_instances,
    uint32_t surfel_count) {
  std::vector<fs::gi::GpuMaterial> mats;
  // 0: Active Chladni plate material
  const auto pk = sim.config().plate;
  if (pk == ChladniPlateKind::BrassCircular) {
    mats.push_back(makeMat({0.58f, 0.40f, 0.10f}, 0.24f, 0.88f, 0.25f));
  } else if (pk == ChladniPlateKind::SpringSteelSquare) {
    mats.push_back(makeMat({0.14f, 0.19f, 0.28f}, 0.28f, 0.84f, 0.20f));
  } else if (pk == ChladniPlateKind::ViolinSpruceBody) {
    mats.push_back(makeMat({0.46f, 0.24f, 0.09f}, 0.28f, 0.04f, 0.65f));
  } else {
    mats.push_back(makeMat({0.038f, 0.043f, 0.052f}, 0.34f, 0.54f, 0.20f));  // Velvet Black-Anodized Al 6061
  }
  // 1: Matte Obsidian Thorlabs Optical Breadboard (matches WebGL2 black-anodized studio table!)
  mats.push_back(makeMat({0.018f, 0.022f, 0.030f}, 0.72f, 0.12f, 0.0f));
  // 2: Brushed Silver Aluminum / Chrome
  mats.push_back(makeMat({0.78f, 0.82f, 0.86f}, 0.18f, 0.92f, 0.20f));
  // 3: Dark Anodized Aluminum Housing & Fins
  mats.push_back(makeMat({0.08f, 0.10f, 0.13f}, 0.36f, 0.62f, 0.10f));
  // 4: Wound Enameled Copper Voice Coil
  mats.push_back(makeMat({0.82f, 0.42f, 0.14f}, 0.24f, 0.90f, 0.20f));
  // 5: Satin Brass Center Nut
  mats.push_back(makeMat({0.86f, 0.64f, 0.20f}, 0.18f, 0.92f, 0.20f));
  // 6: Glowing Cyan 7-Segment OLED Display (real emissive area light!)
  mats.push_back(makeMat({0.04f, 0.22f, 0.28f}, 0.15f, 0.0f, 0.40f, {0.28f, 2.05f, 2.65f}, 2.4f));
  // 7: Ivory Quartz Sand Crystal (Subsurface translucent silica!)
  mats.push_back(makeMat({0.90f, 0.85f, 0.74f}, 0.24f, 0.0f, 0.72f, {0.0f, 0.0f, 0.0f}, 0.0f, 0.34f));
  // 8: Golden Amber Silica Crystal
  mats.push_back(makeMat({0.78f, 0.58f, 0.32f}, 0.22f, 0.0f, 0.75f, {0.0f, 0.0f, 0.0f}, 0.0f, 0.28f));
  // 9: Dark Smoky Quartz / Mica Fleck
  mats.push_back(makeMat({0.22f, 0.19f, 0.16f}, 0.28f, 0.15f, 0.45f));
  // 10: Red Speaker Lead Insulation
  mats.push_back(makeMat({0.72f, 0.08f, 0.07f}, 0.42f, 0.0f, 0.20f));

  std::vector<fs::gi::Blas> blases;
  std::vector<fs::gi::InstanceDesc> instances;

  // BLAS 0: Live Flexing Chladni Plate Mesh (exact smooth polar/contour/square geometry from solver!)
  {
    fs::gi::Blas plate_blas;
    plate_blas.name = "chladni_plate";
    const auto pm = sim.buildPlateMesh();
    const std::size_t nt = pm.indices.size() / 3u;
    plate_blas.triangles.reserve(nt);
    for (std::size_t i = 0; i < nt; ++i) {
      const uint32_t i0 = pm.indices[i * 3u + 0u];
      const uint32_t i1 = pm.indices[i * 3u + 1u];
      const uint32_t i2 = pm.indices[i * 3u + 2u];
      const std::array<float, 3> p0{pm.positions[i0 * 3u], pm.positions[i0 * 3u + 1u], pm.positions[i0 * 3u + 2u]};
      const std::array<float, 3> p1{pm.positions[i1 * 3u], pm.positions[i1 * 3u + 1u], pm.positions[i1 * 3u + 2u]};
      const std::array<float, 3> p2{pm.positions[i2 * 3u], pm.positions[i2 * 3u + 1u], pm.positions[i2 * 3u + 2u]};
      if (pm.normals.size() == pm.positions.size()) {
        const auto n0 = norm3({pm.normals[i0 * 3u], pm.normals[i0 * 3u + 1u], pm.normals[i0 * 3u + 2u]});
        const auto n1 = norm3({pm.normals[i1 * 3u], pm.normals[i1 * 3u + 1u], pm.normals[i1 * 3u + 2u]});
        const auto n2 = norm3({pm.normals[i2 * 3u], pm.normals[i2 * 3u + 1u], pm.normals[i2 * 3u + 2u]});
        pushTriSmooth(plate_blas, p0, p1, p2, n0, n1, n2, 0u, 0u);
      } else {
        pushTri(plate_blas, p0, p1, p2, 0u, 0u);
      }
    }
    plate_blas.buildSah();
    blases.push_back(std::move(plate_blas));

    fs::gi::InstanceDesc inst{};
    inst.blasIndex = 0u;
    inst.model = fs::gi::mat4Identity();
    inst.flags = 4u;  // double-sided
    instances.push_back(inst);
  }

  // BLAS 1: Thorlabs Optical Breadboard Table + Aluminum Rails + Ribbed Wave Driver + Brass Nut
  {
    fs::gi::Blas bench_blas;
    bench_blas.name = "optical_bench_and_driver";
    appendBox(bench_blas, 0.0f, -0.07f, 0.0f, 5.6f, 0.14f, 5.6f, 1u, 1u);
    appendBox(bench_blas, 0.0f, -0.07f, 2.81f, 5.64f, 0.15f, 0.055f, 2u, 1u);
    appendBox(bench_blas, 0.0f, -0.07f, -2.81f, 5.64f, 0.15f, 0.055f, 2u, 1u);
    appendBox(bench_blas, -2.81f, -0.07f, 0.0f, 0.055f, 0.15f, 5.64f, 2u, 1u);
    appendBox(bench_blas, +2.81f, -0.07f, 0.0f, 0.055f, 0.15f, 5.64f, 2u, 1u);
    // Ribbed mechanical wave driver
    appendCylinder(bench_blas, 0.0f, 0.10f, 0.0f, 0.30f, 0.34f, 0.16f, 20, 3u, 1u);
    appendCylinder(bench_blas, 0.0f, 0.24f, 0.0f, 0.24f, 0.27f, 0.12f, 20, 3u, 1u);
    appendCylinder(bench_blas, 0.0f, 0.42f, 0.0f, 0.185f, 0.185f, 0.24f, 20, 4u, 1u);
    appendCylinder(bench_blas, 0.0f, 0.58f, 0.0f, 0.21f, 0.23f, 0.075f, 20, 3u, 1u);
    appendCylinder(bench_blas, 0.0f, 0.655f, 0.0f, 0.075f, 0.095f, 0.075f, 16, 2u, 1u);
    appendCylinder(bench_blas, 0.0f, 0.88f, 0.0f, 0.028f, 0.032f, 0.34f, 12, 2u, 1u);
    appendCylinder(bench_blas, 0.0f, static_cast<float>(ChladniCymatics3DSolver::kPlateY) + 0.022f, 0.0f,
                   0.030f, 0.032f, 0.022f, 6, 5u, 1u);
    // Red braided lead segment approximation
    appendBox(bench_blas, -0.68f, 0.025f, -0.46f, 0.78f, 0.018f, 0.022f, 10u, 1u);
    bench_blas.buildSah();
    blases.push_back(std::move(bench_blas));

    fs::gi::InstanceDesc inst{};
    inst.blasIndex = 1u;
    inst.model = fs::gi::mat4Identity();
    instances.push_back(inst);
  }

  // BLAS 2: Benchtop Digital Sine-Wave Function Generator + Emissive Glowing Cyan OLED Screen!
  {
    fs::gi::Blas gen_blas;
    gen_blas.name = "function_generator";
    appendBox(gen_blas, 0.0f, 0.145f, 0.0f, 0.68f, 0.24f, 0.42f, 3u, 2u);
    appendBox(gen_blas, 0.0f, 0.145f, 0.212f, 0.65f, 0.21f, 0.018f, 2u, 2u);
    appendBox(gen_blas, -0.135f, 0.172f, 0.228f, 0.275f, 0.092f, 0.008f, 6u, 2u);  // Emissive cyan OLED!
    appendCylinder(gen_blas, 0.11f, 0.155f, 0.238f, 0.044f, 0.048f, 0.042f, 14, 2u, 2u);
    gen_blas.buildSah();
    blases.push_back(std::move(gen_blas));

    fs::gi::InstanceDesc inst{};
    inst.blasIndex = 2u;
    inst.model = fs::gi::mat4Mul(fs::gi::mat4Translate(-1.32f, 0.0f, -0.96f), fs::gi::mat4RotateY(0.42f));
    instances.push_back(inst);
  }

  // BLAS 3: Shared 12-Triangle Faceted 3D Quartz Crystal Geometry (Instanced across live nodal dunes!)
  blases.push_back(buildQuartzCrystalBlas(7u, 3u));
  const auto& grains = sim.grains();
  const uint32_t cap = std::min<uint32_t>(max_sand_instances, static_cast<uint32_t>(grains.size()));
  const std::size_t stride = (cap > 0u) ? std::max<std::size_t>(1u, grains.size() / cap) : 1u;
  uint32_t placed = 0u;
  for (std::size_t i = 0; i < grains.size() && placed < cap; i += stride) {
    const auto& g = grains[i];
    if (!g.active) continue;
    const float r = 0.0046f + 0.0022f * (g.shade - 0.84f) * 6.25f;
    const auto rot = fs::gi::mat4Mul(fs::gi::mat4RotateY(g.rot_y), fs::gi::mat4RotateX(g.rot_x));
    const auto scl = fs::gi::mat4Scale(r * 1.18f, r * 0.80f, r * 1.04f);
    fs::gi::InstanceDesc inst{};
    inst.blasIndex = 3u;
    inst.model = fs::gi::mat4Mul(fs::gi::mat4Translate(g.x, g.y + 0.002f, g.z), fs::gi::mat4Mul(rot, scl));
    inst.materialOverride = (g.mineral == 1u) ? 8u : (g.mineral == 2u ? 9u : 7u);
    instances.push_back(inst);
    ++placed;
  }

  out_scene = fs::gi::packTwoLevelScene(blases, instances, mats);
  fs::gi::generateBarycentricSurfels(out_scene, surfel_count, 1337u);

  QuasiRaySceneStats st{};
  st.bvh_nodes = static_cast<uint32_t>(out_scene.bvhNodes.size());
  st.tlas_nodes = out_scene.tlasNodeCount;
  st.instances = static_cast<uint32_t>(out_scene.instances.size());
  st.triangles = static_cast<uint32_t>(out_scene.triangles.size());
  st.materials = static_cast<uint32_t>(out_scene.materials.size());
  st.surfels = static_cast<uint32_t>(out_scene.surfels.size());
  st.sand_crystals = placed;
  st.plate_name = sim.summary().plate_name;
  return st;
}

QuasiRaySceneStats buildSurfaceFluidQuasiRayPackedScene(
    const SurfaceTensionOobleck3DSolver& sim,
    fs::gi::PackedScene& out_scene,
    std::vector<float>& out_fluid_density,
    QuasiRayFluidMeta& out_meta,
    uint32_t surfel_count) {
  std::vector<fs::gi::GpuMaterial> mats;
  // 0: Deep museum dark-slate stone optical countertop (makes 65k refractive turquoise-gold caustics glow!)
  mats.push_back(makeMat({0.13f, 0.16f, 0.20f}, 0.42f, 0.05f, 0.18f));
  // 1: Borosilicate Optical Glass (MaterialType::DielectricGlass, IOR = 1.52!)
  {
    fs::gi::GpuMaterial g{};
    g.albedo[0] = 0.96f; g.albedo[1] = 0.99f; g.albedo[2] = 0.98f; g.albedo[3] = 0.08f;
    g.pbr[0] = 0.03f; g.pbr[1] = 0.0f; g.pbr[2] = 1.52f; g.pbr[3] = 0.90f;
    g.absorption[0] = 0.22f; g.absorption[1] = 0.06f; g.absorption[2] = 0.09f;
    g.absorption[3] = static_cast<float>(fs::gi::MaterialType::DielectricGlass);
    mats.push_back(g);
  }
  // 2: Brushed stainless steel corner frame & pipette collar
  mats.push_back(makeMat({0.80f, 0.84f, 0.88f}, 0.16f, 0.94f, 0.25f));
  // 3: Superhydrophobic Emerald Lotus Leaf (Subsurface organic translucency!)
  mats.push_back(makeMat({0.14f, 0.52f, 0.22f}, 0.42f, 0.0f, 0.25f, {0.0f, 0.0f, 0.0f}, 0.0f, 0.55f));
  // 4: Chrome Steel Impactor Sphere
  mats.push_back(makeMat({0.88f, 0.90f, 0.94f}, 0.08f, 0.98f, 0.40f));
  // 5: Golden Amber Viscoelastic Honey Ribbon (Subsurface organic honey glow!)
  mats.push_back(makeMat({0.95f, 0.58f, 0.06f}, 0.10f, 0.0f, 0.85f, {0.14f, 0.06f, 0.0f}, 0.25f, 0.65f));
  // 6: Dark slate lab backdrop frame
  mats.push_back(makeMat({0.09f, 0.12f, 0.16f}, 0.62f, 0.18f, 0.0f));

  std::vector<fs::gi::Blas> blases;
  std::vector<fs::gi::InstanceDesc> instances;

  // BLAS 0: Sunlit Travertine Caustic Countertop (y = 0) + Dark Lab Pedestal Rim
  {
    fs::gi::Blas counter_blas;
    counter_blas.name = "caustic_countertop";
    appendBox(counter_blas, 0.0f, -0.06f, 0.0f, 4.4f, 0.12f, 3.8f, 0u, 0u);
    appendBox(counter_blas, 0.0f, 0.95f, -1.85f, 4.4f, 2.0f, 0.10f, 6u, 0u);
    counter_blas.buildSah();
    blases.push_back(std::move(counter_blas));
    fs::gi::InstanceDesc inst{};
    inst.blasIndex = 0u;
    inst.model = fs::gi::mat4Identity();
    instances.push_back(inst);
  }

  const auto sc = sim.config().scenario;
  const float hw = static_cast<float>(SurfaceTensionOobleck3DSolver::kTankHalfW);
  const float th = static_cast<float>(SurfaceTensionOobleck3DSolver::kTankHeight);
  const float wt = 0.028f;  // 28 mm thick borosilicate glass walls for vivid refraction & caustics!

  // BLAS 1: Borosilicate Glass Vessel (Worthington & Oobleck) or Lotus+Glass Platforms or Honey Plinth
  if (sc == SurfaceFluidScenario::WorthingtonCrownJet || sc == SurfaceFluidScenario::OobleckShearThicken) {
    fs::gi::Blas glass_blas;
    glass_blas.name = "borosilicate_glass_vessel";
    // Bottom slab + 4 perimeter refractive glass walls
    appendBox(glass_blas, 0.0f, 0.014f, 0.0f, 2.0f * (hw + wt), wt, 2.0f * (hw + wt), 1u, 1u);
    appendBox(glass_blas, 0.0f, 0.5f * th + wt, +(hw + 0.5f * wt), 2.0f * (hw + wt), th, wt, 1u, 1u);
    appendBox(glass_blas, 0.0f, 0.5f * th + wt, -(hw + 0.5f * wt), 2.0f * (hw + wt), th, wt, 1u, 1u);
    appendBox(glass_blas, -(hw + 0.5f * wt), 0.5f * th + wt, 0.0f, wt, th, 2.0f * hw, 1u, 1u);
    appendBox(glass_blas, +(hw + 0.5f * wt), 0.5f * th + wt, 0.0f, wt, th, 2.0f * hw, 1u, 1u);
    glass_blas.buildSah();
    blases.push_back(std::move(glass_blas));
    fs::gi::InstanceDesc inst{};
    inst.blasIndex = static_cast<uint32_t>(blases.size() - 1u);
    inst.model = fs::gi::mat4Identity();
    inst.flags = 3u;  // bit 0: casts photon caustics, bit 1: glass dielectric!
    instances.push_back(inst);
  } else if (sc == SurfaceFluidScenario::LotusVsGlassWetting) {
    fs::gi::Blas plat_blas;
    plat_blas.name = "lotus_and_glass_slides";
    appendBox(plat_blas, -0.44f, 0.04f, 0.0f, 0.68f, 0.08f, 0.68f, 3u, 1u);
    plat_blas.buildSah();
    blases.push_back(std::move(plat_blas));
    fs::gi::InstanceDesc i_lotus{};
    i_lotus.blasIndex = static_cast<uint32_t>(blases.size() - 1u);
    i_lotus.model = fs::gi::mat4Identity();
    instances.push_back(i_lotus);

    fs::gi::Blas slide_blas;
    slide_blas.name = "hydrophilic_glass_slide";
    appendBox(slide_blas, +0.44f, 0.04f, 0.0f, 0.68f, 0.08f, 0.68f, 1u, 2u);
    slide_blas.buildSah();
    blases.push_back(std::move(slide_blas));
    fs::gi::InstanceDesc i_glass{};
    i_glass.blasIndex = static_cast<uint32_t>(blases.size() - 1u);
    i_glass.model = fs::gi::mat4Identity();
    i_glass.flags = 3u;
    instances.push_back(i_glass);
  } else {
    // Honey Coiling: stone plinth + glass pipette + glistening honey ribbon mesh!
    fs::gi::Blas honey_blas;
    honey_blas.name = "golden_honey_rope";
    appendCylinder(honey_blas, 0.0f, 0.03f, 0.0f, 0.42f, 0.44f, 0.06f, 24, 2u, 1u);
    appendCylinder(honey_blas, 0.0f, 1.06f, 0.0f, 0.045f, 0.022f, 0.22f, 16, 2u, 1u);
    const auto hm = sim.buildHoneyRibbonMesh();
    const std::size_t nt = hm.indices.size() / 3u;
    for (std::size_t i = 0; i < nt; ++i) {
      const uint32_t i0 = hm.indices[i * 3u], i1 = hm.indices[i * 3u + 1u], i2 = hm.indices[i * 3u + 2u];
      const std::array<float, 3> p0{hm.positions[i0 * 3u], hm.positions[i0 * 3u + 1u], hm.positions[i0 * 3u + 2u]};
      const std::array<float, 3> p1{hm.positions[i1 * 3u], hm.positions[i1 * 3u + 1u], hm.positions[i1 * 3u + 2u]};
      const std::array<float, 3> p2{hm.positions[i2 * 3u], hm.positions[i2 * 3u + 1u], hm.positions[i2 * 3u + 2u]};
      const auto n0 = norm3({hm.normals[i0 * 3u], hm.normals[i0 * 3u + 1u], hm.normals[i0 * 3u + 2u]});
      const auto n1 = norm3({hm.normals[i1 * 3u], hm.normals[i1 * 3u + 1u], hm.normals[i1 * 3u + 2u]});
      const auto n2 = norm3({hm.normals[i2 * 3u], hm.normals[i2 * 3u + 1u], hm.normals[i2 * 3u + 2u]});
      pushTriSmooth(honey_blas, p0, p1, p2, n0, n1, n2, 5u, 1u);
    }
    honey_blas.buildSah();
    blases.push_back(std::move(honey_blas));
    fs::gi::InstanceDesc i_h{};
    i_h.blasIndex = static_cast<uint32_t>(blases.size() - 1u);
    i_h.model = fs::gi::mat4Identity();
    instances.push_back(i_h);
  }

  // Optional Chrome Steel Ball BLAS (Oobleck scenario!)
  for (const auto& dr : sim.droplets()) {
    if (!dr.active || !dr.is_steel_ball) continue;
    fs::gi::Blas ball_blas;
    ball_blas.name = "chrome_steel_impactor";
    const float br = static_cast<float>(dr.radius_m);
    constexpr int kLat = 10, kLon = 16;
    for (int la = 0; la < kLat; ++la) {
      const float t0 = kPiF * static_cast<float>(la) / static_cast<float>(kLat);
      const float t1 = kPiF * static_cast<float>(la + 1) / static_cast<float>(kLat);
      for (int lo = 0; lo < kLon; ++lo) {
        const float p0 = 2.0f * kPiF * static_cast<float>(lo) / static_cast<float>(kLon);
        const float p1 = 2.0f * kPiF * static_cast<float>(lo + 1) / static_cast<float>(kLon);
        auto sp = [&](float th_a, float ph_a) -> std::array<float, 3> {
          return {std::sin(th_a) * std::cos(ph_a), std::cos(th_a), std::sin(th_a) * std::sin(ph_a)};
        };
        const auto n00 = sp(t0, p0), n10 = sp(t1, p0), n11 = sp(t1, p1), n01 = sp(t0, p1);
        const auto v00 = mul3(n00, br), v10 = mul3(n10, br), v11 = mul3(n11, br), v01 = mul3(n01, br);
        if (la > 0) pushTriSmooth(ball_blas, v00, v10, v01, n00, n10, n01, 4u, 3u);
        if (la + 1 < kLat) pushTriSmooth(ball_blas, v01, v10, v11, n01, n10, n11, 4u, 3u);
      }
    }
    ball_blas.buildSah();
    blases.push_back(std::move(ball_blas));
    fs::gi::InstanceDesc bi{};
    bi.blasIndex = static_cast<uint32_t>(blases.size() - 1u);
    bi.model = fs::gi::mat4Translate(static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.z));
    instances.push_back(bi);
  }

  out_scene = fs::gi::packTwoLevelScene(blases, instances, mats);
  fs::gi::generateBarycentricSurfels(out_scene, surfel_count, 4242u);

  // Build live 36x36x36 3D fluidDensity voxel field for QuasiRay++ Pass 2 (65k Caustics) & Pass 3 (Nested Dielectric)!
  sim.buildQuasiRayFluidDensityGrid(out_fluid_density, out_meta.fluid_min, out_meta.fluid_max);
  out_meta.fluid_grid_res = static_cast<uint32_t>(SurfaceTensionOobleck3DSolver::kVoxelRes);
  out_meta.counter_y = 0.0f;
  out_meta.glass_min = {-(hw + wt), 0.01f, -(hw + wt)};
  out_meta.glass_max = {+(hw + wt), th + wt, +(hw + wt)};
  out_meta.has_fluid = (sc == SurfaceFluidScenario::HoneyRopeCoiling) ? 0.0f : 1.0f;
  out_meta.caustic_res = 128u;
  out_meta.photon_count = (sc == SurfaceFluidScenario::WorthingtonCrownJet) ? 65536u : 24576u;
  out_meta.caustic_intensity = (sc == SurfaceFluidScenario::WorthingtonCrownJet) ? 5.2f : 1.65f;

  if (sc == SurfaceFluidScenario::OobleckShearThicken) {
    out_meta.fluid_ior = 1.36f;
    out_meta.fluid_absorption = {0.35f, 0.42f, 0.58f, 0.85f};  // Creamy turbid Oobleck!
    out_meta.fluid_scatter = {0.94f, 0.90f, 0.78f, 0.0f};
  } else {
    out_meta.fluid_ior = 1.333f;
    out_meta.fluid_absorption = {0.46f, 0.08f, 0.03f, 0.02f};  // Crystal clear aqua water!
    out_meta.fluid_scatter = {0.10f, 0.62f, 0.88f, 0.0f};
  }

  QuasiRaySceneStats st{};
  st.bvh_nodes = static_cast<uint32_t>(out_scene.bvhNodes.size());
  st.tlas_nodes = out_scene.tlasNodeCount;
  st.instances = static_cast<uint32_t>(out_scene.instances.size());
  st.triangles = static_cast<uint32_t>(out_scene.triangles.size());
  st.materials = static_cast<uint32_t>(out_scene.materials.size());
  st.surfels = static_cast<uint32_t>(out_scene.surfels.size());
  st.sand_crystals = out_meta.photon_count;
  st.plate_name = sim.summary().scenario_name;
  return st;
}

float evalQuasiRayAreaLightVisibility(
    const fs::gi::PackedScene& scene,
    const std::array<float, 3>& p,
    const std::array<float, 3>& normal,
    const std::array<float, 3>& light_dir,
    float angular_radius,
    int rays,
    uint32_t seed) {
  const auto l_unit = norm3(light_dir);
  std::array<float, 3> lt{}, lb{};
  makeOrthonormalBasis(l_unit, lt, lb);
  const auto orig = add3(p, mul3(normal, 0.0018f));
  const int n = std::max(1, rays);
  int lit = 0;
  for (int i = 0; i < n; ++i) {
    const float r = std::sqrt((static_cast<float>(i) + rand01(seed)) / static_cast<float>(n)) * angular_radius;
    const float a = static_cast<float>(i) * 2.3999632f + rand01(seed) * 6.2831853f;
    const auto d = norm3(add3(l_unit, add3(mul3(lt, std::cos(a) * r), mul3(lb, std::sin(a) * r))));
    const auto hit = fs::gi::traceRayCpu(scene, orig, d, 0.0015f, 30.0f);
    if (!hit.hit) ++lit;
  }
  return static_cast<float>(lit) / static_cast<float>(n);
}

void renderQuasiRayCpuProgressivePass(
    const fs::gi::PackedScene& scene,
    const QuasiRayCameraParams& cam,
    int width,
    int height,
    uint32_t sample_index,
    std::vector<float>& accum_hdr_rgb,
    std::vector<uint8_t>& out_rgba8) {
  const int w = std::max(16, width);
  const int h = std::max(16, height);
  const std::size_t npix = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  if (sample_index == 0u || accum_hdr_rgb.size() != npix * 3u) {
    accum_hdr_rgb.assign(npix * 3u, 0.0f);
  }
  out_rgba8.resize(npix * 4u);

  const auto fwd = norm3(sub3(cam.target, cam.eye));
  const auto up_ref = (std::abs(dot3(fwd, cam.up)) > 0.992f)
                          ? std::array<float, 3>{0.0f, 0.0f, -1.0f}
                          : cam.up;
  const auto right = norm3(cross3(fwd, up_ref));
  const auto up = cross3(right, fwd);
  const float aspect = static_cast<float>(w) / static_cast<float>(h);
  const float tan_half = std::tan(cam.fov_y_deg * (kPiF / 360.0f));
  const auto l_key = norm3({2.5f, 2.75f, 1.85f});
  const auto l_rim = norm3({-2.5f, 1.85f, -2.05f});
  const std::array<float, 3> oled_pos{-1.34f, 0.22f, -0.66f};
  std::array<float, 3> lt{}, lb{};
  makeOrthonormalBasis(l_key, lt, lb);

  const float inv_n = 1.0f / static_cast<float>(sample_index + 1u);

  for (int py = 0; py < h; ++py) {
    for (int px = 0; px < w; ++px) {
      const std::size_t pidx = static_cast<std::size_t>(py) * static_cast<std::size_t>(w) + static_cast<std::size_t>(px);
      uint32_t seed = pcgHash(static_cast<uint32_t>(pidx) * 1973u + sample_index * 9277u + 26699u);

      const float ndc_x = ((static_cast<float>(px) + rand01(seed)) / static_cast<float>(w)) * 2.0f - 1.0f;
      const float ndc_y = 1.0f - ((static_cast<float>(py) + rand01(seed)) / static_cast<float>(h)) * 2.0f;

      auto ro = cam.eye;
      auto rd = norm3(add3(fwd, add3(mul3(right, ndc_x * aspect * tan_half), mul3(up, ndc_y * tan_half))));

      // Thin-lens physical camera aperture Bokeh DoF!
      if (cam.aperture > 1e-4f) {
        const auto focus_pt = add3(ro, mul3(rd, std::max(0.25f, cam.focus_dist)));
        const float a = rand01(seed) * 2.0f * kPiF;
        const float r = std::sqrt(rand01(seed)) * cam.aperture;
        ro = add3(ro, add3(mul3(right, std::cos(a) * r), mul3(up, std::sin(a) * r)));
        rd = norm3(sub3(focus_pt, ro));
      }

      std::array<float, 3> radiance{0.0f, 0.0f, 0.0f};
      const auto hit = fs::gi::traceRayCpu(scene, ro, rd, 0.001f, 40.0f);
      if (!hit.hit) {
        radiance = sampleStudioHdri(rd);
      } else {
        auto n = hit.normal;
        if (dot3(n, rd) > 0.0f) n = mul3(n, -1.0f);
        const auto& tri = scene.triangles[hit.globalTriIdx];
        const auto& inst = scene.instances[hit.instanceIdx];
        const uint32_t mid = (inst.materialOverride != fs::gi::kNoOverride) ? inst.materialOverride : tri.materialId;
        const auto& mat = scene.materials[std::min<std::size_t>(mid, scene.materials.size() - 1u)];

        std::array<float, 3> albedo{mat.albedo[0], mat.albedo[1], mat.albedo[2]};
        const float rough = std::clamp(mat.pbr[0], 0.06f, 0.95f);
        const float metal = std::clamp(mat.pbr[1], 0.0f, 1.0f);

        // Procedural circular M6 threaded holes on Thorlabs optical breadboard (Material 1)
        if (mid == 1u && n[1] > 0.7f) {
          const float cell = 5.6f / 24.0f;
          const float fx = std::fmod(hit.pos[0] + 28.0f, cell) - 0.5f * cell;
          const float fz = std::fmod(hit.pos[2] + 28.0f, cell) - 0.5f * cell;
          const float rr = std::hypot(fx, fz);
          if (rr < 0.028f) {
            albedo = mul3(albedo, 0.16f);
          } else if (rr < 0.036f) {
            albedo = mul3(albedo, 1.32f);
          }
        }
        // Subtle radial lathe-spun rings on circular brass / spun aluminum (Material 0)
        if (mid == 0u && n[1] > 0.7f) {
          const float rad = std::hypot(hit.pos[0], hit.pos[2]);
          const float groove = 0.93f + 0.07f * std::sin(rad * 340.0f);
          albedo = mul3(albedo, groove);
        }

        // Emissive contribution (e.g. glowing cyan OLED panel)
        if (mat.emissive[3] > 0.01f) {
          radiance[0] += mat.emissive[0] * mat.emissive[3];
          radiance[1] += mat.emissive[1] * mat.emissive[3];
          radiance[2] += mat.emissive[2] * mat.emissive[3];
        }

        // 1. Physical Area-Light Soft Shadow Ray (true optical softbox penumbra, zero shadow maps!)
        const float sr = std::sqrt(rand01(seed)) * cam.light_angular_radius;
        const float sa = rand01(seed) * 2.0f * kPiF;
        const auto sdir = norm3(add3(l_key, add3(mul3(lt, std::cos(sa) * sr), mul3(lb, std::sin(sa) * sr))));
        const float ndotl = std::max(0.0f, dot3(n, sdir));
        float vis = 0.0f;
        if (ndotl > 0.001f) {
          const auto sh_hit = fs::gi::traceRayCpu(scene, add3(hit.pos, mul3(n, 0.0018f)), sdir, 0.0015f, 30.0f);
          vis = sh_hit.hit ? 0.0f : 1.0f;
        }

        const auto vdir = mul3(rd, -1.0f);
        const auto hvec = norm3(add3(sdir, vdir));
        const float ndoth = std::max(0.0f, dot3(n, hvec));
        const float ndotv = std::max(0.001f, dot3(n, vdir));
        const float spec_pow = std::max(6.0f, 2.0f / (rough * rough) - 2.0f);
        const float spec = std::pow(ndoth, spec_pow) * ((spec_pow + 2.0f) * 0.045f);
        const std::array<float, 3> f0{
            0.04f * (1.0f - metal) + albedo[0] * metal,
            0.04f * (1.0f - metal) + albedo[1] * metal,
            0.04f * (1.0f - metal) + albedo[2] * metal,
        };
        const float f_pow = std::pow(1.0f - ndotv, 5.0f);
        const std::array<float, 3> fresnel{
            f0[0] + (1.0f - f0[0]) * f_pow,
            f0[1] + (1.0f - f0[1]) * f_pow,
            f0[2] + (1.0f - f0[2]) * f_pow,
        };

        const float key_gain = vis * ndotl * 2.35f;
        radiance[0] += (albedo[0] * (1.0f - metal) + fresnel[0] * spec) * key_gain * 1.04f;
        radiance[1] += (albedo[1] * (1.0f - metal) + fresnel[1] * spec) * key_gain * 0.98f;
        radiance[2] += (albedo[2] * (1.0f - metal) + fresnel[2] * spec) * key_gain * 0.88f;

        // 2. Cool Studio Rim Fill + Localized Glowing Cyan OLED Light Bounce
        const float ndotr = std::max(0.0f, dot3(n, l_rim));
        radiance[0] += albedo[0] * (1.0f - 0.65f * metal) * ndotr * 0.22f;
        radiance[1] += albedo[1] * (1.0f - 0.65f * metal) * ndotr * 0.30f;
        radiance[2] += albedo[2] * (1.0f - 0.65f * metal) * ndotr * 0.42f;

        const auto to_oled = sub3(oled_pos, hit.pos);
        const float d2_oled = dot3(to_oled, to_oled);
        if (d2_oled > 1e-4f && d2_oled < 3.6f) {
          const auto l_oled = mul3(to_oled, 1.0f / std::sqrt(d2_oled));
          const float ndoto = std::max(0.0f, dot3(n, l_oled));
          const float att = ndoto / (0.18f + d2_oled * 1.65f);
          radiance[0] += albedo[0] * att * 0.08f;
          radiance[1] += albedo[1] * att * 0.44f;
          radiance[2] += albedo[2] * att * 0.62f;
        }

        // 3. True Ray-Traced Glossy Reflection / Indirect Bounce Ray (1-Bounce GI + Reflections!)
        const auto refl_ideal = sub3(rd, mul3(n, 2.0f * dot3(rd, n)));
        std::array<float, 3> nt{}, nb{};
        makeOrthonormalBasis(n, nt, nb);
        const float u1 = rand01(seed), u2 = rand01(seed);
        const float cos_t = std::sqrt(1.0f - u1);
        const float sin_t = std::sqrt(u1);
        const float phi_h = 2.0f * kPiF * u2;
        const auto hemi_dir = norm3(add3(mul3(n, cos_t), add3(mul3(nt, std::cos(phi_h) * sin_t), mul3(nb, std::sin(phi_h) * sin_t))));
        const bool do_spec_ray = (metal > 0.30f || mat.pbr[3] > 0.35f);
        const auto bounce_dir = do_spec_ray
                                    ? norm3(add3(mul3(refl_ideal, 1.0f - rough * 0.52f), mul3(hemi_dir, rough * 0.52f)))
                                    : hemi_dir;
        const auto bhit = fs::gi::traceRayCpu(scene, add3(hit.pos, mul3(n, 0.002f)), bounce_dir, 0.002f, 25.0f);
        std::array<float, 3> env_col{0.0f, 0.0f, 0.0f};
        if (!bhit.hit) {
          env_col = sampleStudioHdri(bounce_dir);
        } else {
          const auto& btri = scene.triangles[bhit.globalTriIdx];
          const auto& binst = scene.instances[bhit.instanceIdx];
          const uint32_t bmid = (binst.materialOverride != fs::gi::kNoOverride) ? binst.materialOverride : btri.materialId;
          const auto& bmat = scene.materials[std::min<std::size_t>(bmid, scene.materials.size() - 1u)];
          const float bndotl = std::max(0.10f, dot3(bhit.normal, l_key));
          env_col = {
              bmat.albedo[0] * bndotl * 1.20f + bmat.emissive[0] * bmat.emissive[3],
              bmat.albedo[1] * bndotl * 1.14f + bmat.emissive[1] * bmat.emissive[3],
              bmat.albedo[2] * bndotl * 1.04f + bmat.emissive[2] * bmat.emissive[3],
          };
        }
        if (do_spec_ray) {
          const float spec_gain = 0.62f + 0.38f * metal;
          radiance[0] += env_col[0] * fresnel[0] * spec_gain + albedo[0] * (1.0f - metal) * 0.14f;
          radiance[1] += env_col[1] * fresnel[1] * spec_gain + albedo[1] * (1.0f - metal) * 0.15f;
          radiance[2] += env_col[2] * fresnel[2] * spec_gain + albedo[2] * (1.0f - metal) * 0.17f;
        } else {
          radiance[0] += env_col[0] * albedo[0] * (1.0f - metal) * 0.72f;
          radiance[1] += env_col[1] * albedo[1] * (1.0f - metal) * 0.72f;
          radiance[2] += env_col[2] * albedo[2] * (1.0f - metal) * 0.72f;
        }
      }

      // Progressive accumulation + ACES Filmic sRGB output
      const std::size_t o3 = pidx * 3u;
      accum_hdr_rgb[o3 + 0u] += std::min(14.0f, std::max(0.0f, radiance[0]));
      accum_hdr_rgb[o3 + 1u] += std::min(14.0f, std::max(0.0f, radiance[1]));
      accum_hdr_rgb[o3 + 2u] += std::min(14.0f, std::max(0.0f, radiance[2]));

      const std::array<float, 3> avg{
          accum_hdr_rgb[o3 + 0u] * inv_n * cam.exposure,
          accum_hdr_rgb[o3 + 1u] * inv_n * cam.exposure,
          accum_hdr_rgb[o3 + 2u] * inv_n * cam.exposure,
      };
      const auto mapped = acesFilm(avg);
      const std::size_t o4 = pidx * 4u;
      out_rgba8[o4 + 0u] = linToSrgbU8(mapped[0]);
      out_rgba8[o4 + 1u] = linToSrgbU8(mapped[1]);
      out_rgba8[o4 + 2u] = linToSrgbU8(mapped[2]);
      out_rgba8[o4 + 3u] = 255u;
    }
  }
}

}  // namespace ms
