// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/chladni_cymatics_3d_solver.h"
#include "render/pe_quasiray_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] quasiray_gi_bridge_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Run Chladni solver on Circular Brass Disc (780 Hz Bessel J_4) and pack into QuasiRay++ TLAS/BLAS BVH!
  ChladniConfig cfg{};
  cfg.plate = ChladniPlateKind::BrassCircular;
  cfg.frequency_hz = 780.0;
  cfg.drive_accel_g = 4.4;
  cfg.thickness_mm = 1.5;
  ChladniCymatics3DSolver sim(cfg);
  for (int i = 0; i < 60; ++i) (void)sim.step(0.016);

  fs::gi::PackedScene packed{};
  const auto st = buildChladniQuasiRayPackedScene(sim, packed, 1200u, 512u);
  std::printf("  [QuasiRay++ Pack] bvh=%u tlas=%u inst=%u tris=%u mats=%u surfels=%u crystals=%u\n",
              st.bvh_nodes, st.tlas_nodes, st.instances, st.triangles, st.materials, st.surfels, st.sand_crystals);

  check(st.bvh_nodes >= 100u && st.tlas_nodes >= 3u && st.instances >= 1000u && st.triangles >= 4000u &&
            st.materials == 11u && st.surfels >= 128u && st.sand_crystals == 1200u,
        "QuasiRay++ TLAS/BLAS BVH + barycentric surfels must pack Chladni studio completely");

  // 2. Verify physical optical area-light soft shadows via real BVH ray tracing:
  //    - Exposed point on table far from plate (+1.6, 0.0, +1.4) must be fully lit (vis >= 0.90)
  //    - Point directly beneath floating brass disc along key light ray (-0.8, 0.0, -0.6) must be shadowed (vis <= 0.35)!
  const std::array<float, 3> ldir{2.5f, 2.75f, 1.85f};
  const float vis_lit = evalQuasiRayAreaLightVisibility(packed, {1.6f, 0.002f, 1.4f}, {0.0f, 1.0f, 0.0f}, ldir, 0.14f, 16);
  const float vis_umbra = evalQuasiRayAreaLightVisibility(packed, {-0.85f, 0.002f, -0.60f}, {0.0f, 1.0f, 0.0f}, ldir, 0.14f, 16);
  std::printf("  [Area-Light Shadows] exposed_vis=%.2f umbra_vis=%.2f\n", vis_lit, vis_umbra);
  check(vis_lit >= 0.90f && vis_umbra <= 0.35f,
        "QuasiRay++ BVH area-light rays must produce real soft shadow occlusion beneath floating Chladni plate");

  // 3. Render 2 progressive passes of thin-lens Bokeh DoF + glossy metallic ray tracing & check pixel dynamic range!
  QuasiRayCameraParams cam{};
  cam.eye = {0.75f, 2.25f, 1.55f};
  cam.target = {0.0f, 1.05f, 0.0f};
  cam.aperture = 0.022f;
  cam.focus_dist = 2.05f;
  cam.light_angular_radius = 0.14f;
  std::vector<float> accum;
  std::vector<uint8_t> rgba;
  renderQuasiRayCpuProgressivePass(packed, cam, 64, 36, 0u, accum, rgba);
  renderQuasiRayCpuProgressivePass(packed, cam, 64, 36, 1u, accum, rgba);

  double luma_sum = 0.0;
  int non_black = 0;
  for (std::size_t i = 0; i < rgba.size(); i += 4u) {
    const double l = 0.2126 * rgba[i] + 0.7152 * rgba[i + 1u] + 0.0722 * rgba[i + 2u];
    luma_sum += l;
    if (l > 12.0) ++non_black;
  }
  const double mean_luma = luma_sum / static_cast<double>(64 * 36);
  std::printf("  [Ray-Traced Render 64x36 2spp] mean_luma=%.1f non_black=%d/%d\n", mean_luma, non_black, 64 * 36);
  check(mean_luma >= 8.0 && mean_luma <= 215.0 && non_black >= 500,
        "QuasiRay++ progressive BVH render must produce balanced non-degenerate HDR->ACES studio output");

  // 4. Verify Scene 111 Surface Fluid + Dielectric Glass + 65,536-Photon Caustic QuasiRay++ Pack!
  {
    SurfaceFluidConfig scfg{};
    scfg.scenario = SurfaceFluidScenario::WorthingtonCrownJet;
    SurfaceTensionOobleck3DSolver sf(scfg);
    for (int i = 0; i < 24; ++i) (void)sf.step(0.016);
    fs::gi::PackedScene sf_packed{};
    std::vector<float> fgrid;
    QuasiRayFluidMeta fmeta{};
    const auto sf_st = buildSurfaceFluidQuasiRayPackedScene(sf, sf_packed, fgrid, fmeta, 512u);
    std::printf("  [QuasiRay++ Glass+Fluid Caustics] bvh=%u surfels=%u photons=%u fluid_voxels=%zu ior=%.3f\n",
                sf_st.bvh_nodes, sf_st.surfels, fmeta.photon_count, fgrid.size(), fmeta.fluid_ior);
    check(sf_st.bvh_nodes >= 16u && sf_st.surfels >= 128u && fmeta.photon_count == 65536u &&
              fmeta.has_fluid > 0.5f && fgrid.size() == 36u * 36u * 36u,
          "QuasiRay++ surface fluid bridge must pack dielectric glass vessel, 36^3 fluid grid & 65k caustic photons");
  }

  std::printf("[PASS] quasiray_gi_bridge_test: Progressive Engine QuasiRay++ TLAS/BLAS BVH, barycentric surfels, physical area-light shadows, thin-lens ray tracing & 65k photon caustics verified!\n");
  return 0;
}
