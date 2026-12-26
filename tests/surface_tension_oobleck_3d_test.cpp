// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/surface_tension_oobleck_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] surface_tension_oobleck_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Verify capillary length, DST Oobleck shear-thickening & Arrhenius honey viscosity laws
  {
    const double lc_water = capillaryLengthMm(72.8, 998.0);
    const double eta_slow = oobleckViscosityPaS(1.0, 55.0);
    const double eta_fast = oobleckViscosityPaS(180.0, 55.0);
    const double honey_20 = honeyArrheniusViscosityPaS(20.0);
    const double honey_50 = honeyArrheniusViscosityPaS(50.0);
    std::printf("  [Constitutive Laws] l_c(water)=%.2fmm | Oobleck(1->180 s^-1)=%.2f->%.1f Pa*s | Honey(20->50C)=%.1f->%.2f Pa*s\n",
                lc_water, eta_slow, eta_fast, honey_20, honey_50);
    check(lc_water > 2.55 && lc_water < 2.90 && eta_fast > eta_slow * 50.0 && honey_20 > honey_50 * 8.0,
          "Capillary length, Oobleck DST jamming & honey Arrhenius viscosity must match physical laws");
  }

  // 2. Scenario 0: Worthington Splash Crown, Satellite Droplets & 36^3 QuasiRay++ Fluid Density Grid!
  {
    SurfaceFluidConfig cfg{};
    cfg.scenario = SurfaceFluidScenario::WorthingtonCrownJet;
    cfg.surface_tension_mn_m = 72.8;
    cfg.impact_speed_ms = 3.8;
    SurfaceTensionOobleck3DSolver sim(cfg);
    SurfaceFluidSummary s{};
    for (int i = 0; i < 45; ++i) s = sim.step(0.016);

    std::vector<float> grid;
    std::array<float, 3> fmin{}, fmax{};
    sim.buildQuasiRayFluidDensityGrid(grid, fmin, fmax);
    int solid_voxels = 0;
    for (float d : grid) if (d > 0.5f) ++solid_voxels;

    std::printf("  [Worthington Crown] We=%.1f jet=%.1fcm crown=%.1fcm voxels=%d/%zu\n",
                s.weber_number, s.peak_jet_height_cm, s.crown_radius_cm, solid_voxels, grid.size());
    check(s.weber_number > 150.0 && s.peak_jet_height_cm >= 3.0 && s.crown_radius_cm >= 10.0 &&
              solid_voxels >= 3000 && solid_voxels < static_cast<int>(grid.size()),
          "Worthington drop impact must form splash crown, central rebound jet and non-empty 3D fluid voxel grid");
  }

  // 3. Scenario 1: Superhydrophobic Lotus Leaf (158 deg rebound) vs Hydrophilic Glass (18 deg flat spread)
  {
    SurfaceFluidConfig cfg{};
    cfg.scenario = SurfaceFluidScenario::LotusVsGlassWetting;
    cfg.contact_angle_deg = 158.0;
    cfg.impact_speed_ms = 3.2;
    SurfaceTensionOobleck3DSolver sim(cfg);
    SurfaceFluidSummary s{};
    for (int i = 0; i < 60; ++i) s = sim.step(0.016);
    std::printf("  [Lotus vs Glass] lotus_rebound=%.1fcm glass_wet_diam=%.1fcm\n",
                s.lotus_rebound_cm, s.glass_wetting_diam_cm);
    check(s.lotus_rebound_cm >= 10.0 && s.glass_wetting_diam_cm >= 24.0,
          "Superhydrophobic Lotus droplet must rebound while hydrophilic glass droplet spreads flat");
  }

  // 4. Scenario 2: Oobleck Shear-Thickening Ball Impact (fast drop jams & rebounds!)
  {
    SurfaceFluidConfig cfg{};
    cfg.scenario = SurfaceFluidScenario::OobleckShearThicken;
    cfg.oobleck_conc_pct = 55.0;
    cfg.impact_speed_ms = 4.2;
    SurfaceTensionOobleck3DSolver sim(cfg);
    SurfaceFluidSummary s{};
    for (int i = 0; i < 55; ++i) s = sim.step(0.016);
    std::printf("  [Oobleck DST] jammed=%d peak_shear=%.1fs^-1 ball_depth=%.1fcm\n",
                s.oobleck_jammed ? 1 : 0, s.peak_shear_rate_s, s.ball_depth_cm);
    check(s.oobleck_jammed && s.peak_shear_rate_s >= 80.0,
          "High-speed steel ball impact on 55% cornstarch Oobleck must trigger hydrocluster jamming");
  }

  // 5. Scenario 3: Viscoelastic Golden Honey Helical Rope Coiling
  {
    SurfaceFluidConfig cfg{};
    cfg.scenario = SurfaceFluidScenario::HoneyRopeCoiling;
    cfg.temperature_c = 22.0;
    SurfaceTensionOobleck3DSolver sim(cfg);
    SurfaceFluidSummary s{};
    for (int i = 0; i < 40; ++i) s = sim.step(0.016);
    const auto mesh = sim.buildHoneyRibbonMesh();
    std::printf("  [Honey Coiling] eta=%.2fPa*s freq=%.2fHz ribbon_verts=%zu\n",
                s.effective_viscosity_pas, s.coil_freq_hz, mesh.positions.size() / 3u);
    check(s.coil_freq_hz > 1.0 && mesh.positions.size() > 1000u && mesh.indices.size() > 2000u,
          "Viscoelastic honey rope coiling must build continuous 3D helical liquid ribbon mesh");
  }

  std::printf("[PASS] surface_tension_oobleck_3d_test: Capillary length, Worthington jet, Lotus rebound, Oobleck DST jamming, honey coiling & 36^3 QuasiRay++ fluid grid verified!\n");
  return 0;
}
