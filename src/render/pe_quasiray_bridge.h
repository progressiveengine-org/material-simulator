// SPDX-License-Identifier: AGPL-3.0-only
//
// Progressive Engine QuasiRay++ (`pe_gi`) Scene Bridge for Material Simulator:
// Packs live 3D multiphysics scenes (starting with Scene 109 Chladni Acoustic Studio) into
// Progressive Engine's exact binary Two-Level TLAS/BLAS BVH + Mesh-Bound Barycentric Surfels
// (`fs::gi::PackedScene`), ready for:
//   1. Hardware 4-pass WebGPU Compute Ray Tracing (`surfel_update.wgsl`, `caustic_splat.wgsl`,
//      `quasiray_trace.wgsl`, `sss_tonemap.wgsl`) via zero-copy WASM HEAPU8 upload, and
//   2. Portable progressive CPU/WASM BVH path/area-light ray tracing (`fs::gi::traceRayCpu`)
//      with physical area-light soft shadows, thin-lens optical Bokeh DoF & glossy reflections!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "gi/bvh.h"
#include "physics/chladni_cymatics_3d_solver.h"

namespace ms {

struct QuasiRayCameraParams {
  std::array<float, 3> eye{0.82f, 2.18f, 1.48f};
  std::array<float, 3> target{0.0f, 1.05f, 0.0f};
  std::array<float, 3> up{0.0f, 1.0f, 0.0f};
  float fov_y_deg = 40.0f;
  float aperture = 0.018f;              // Thin-lens camera aperture radius (m) for physical Bokeh DoF
  float focus_dist = 2.0f;              // Focal plane distance (m)
  float light_angular_radius = 0.14f;   // Physical studio softbox angular radius (rad) -> true optical penumbra!
  float exposure = 1.18f;
};

struct QuasiRaySceneStats {
  uint32_t bvh_nodes = 0u;
  uint32_t tlas_nodes = 0u;
  uint32_t instances = 0u;
  uint32_t triangles = 0u;
  uint32_t materials = 0u;
  uint32_t surfels = 0u;
  uint32_t sand_crystals = 0u;
  std::string plate_name;
};

/// Packs the live Chladni 3D Acoustic Studio (flexing metal/wood plate, Thorlabs optical bench,
/// ribbed mechanical wave driver, copper coil, function generator + emissive cyan OLED, cables,
/// and 3D polyhedral quartz sand crystals) into Progressive Engine's `fs::gi::PackedScene`.
[[nodiscard]] QuasiRaySceneStats buildChladniQuasiRayPackedScene(
    const ChladniCymatics3DSolver& sim,
    fs::gi::PackedScene& out_scene,
    uint32_t max_sand_instances = 3200u,
    uint32_t surfel_count = 1024u);

/// Traces 1 progressive Monte-Carlo ray-tracing pass on `scene` via Progressive Engine's
/// `fs::gi::traceRayCpu` (physical area-light soft shadows, thin-lens Bokeh DoF, glossy metallic
/// reflections, glowing cyan OLED bounce, 360 deg studio softbox HDRI & ACES Filmic tonemap).
/// Accumulates into `accum_hdr_rgb` (size `w*h*3`) and writes sRGB RGBA8 into `out_rgba8` (`w*h*4`).
void renderQuasiRayCpuProgressivePass(
    const fs::gi::PackedScene& scene,
    const QuasiRayCameraParams& cam,
    int width,
    int height,
    uint32_t sample_index,
    std::vector<float>& accum_hdr_rgb,
    std::vector<uint8_t>& out_rgba8);

/// Evaluates analytical physical area-light shadow visibility [0..1] at world point `p`
/// by casting `rays` jittered shadow rays through the `fs::gi::PackedScene` TLAS/BLAS BVH.
[[nodiscard]] float evalQuasiRayAreaLightVisibility(
    const fs::gi::PackedScene& scene,
    const std::array<float, 3>& p,
    const std::array<float, 3>& normal,
    const std::array<float, 3>& light_dir,
    float angular_radius,
    int rays = 16,
    uint32_t seed = 0x51A7u);

}  // namespace ms
