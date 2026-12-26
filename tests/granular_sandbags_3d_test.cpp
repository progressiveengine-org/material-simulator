// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/granular_sandbags_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] granular_sandbags_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::GranMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 400u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) check(idx < nv, "Granular bed mesh index out of bounds");
}

ms::GranSummary runGranular(ms::GranularSandbags3DSolver& sim, int steps = 165) {
  sim.launch();
  ms::GranSummary s{};
  for (int i = 0; i < steps; ++i) s = sim.step(0.016);
  return s;
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Dry Silica Sand Bed (phi = 33 deg, c = 0): crater + raised rim + Drucker-Prager avalanche relaxation!
  GranSummary s_sand{};
  {
    GranConfig c{};
    c.scenario = GranScenarioKind::DrySandCrater;
    c.impact_speed_ms = 620.0;
    c.impactor_mass_kg = 2.5;
    c.friction_angle_deg = 33.0;
    c.cohesion_kpa = 0.0;
    GranularSandbags3DSolver sim(c);
    s_sand = runGranular(sim);
    std::printf("  [Dry Sand phi=33] depth=%.2fm diam=%.2fm rim=%.2fm slope=%.1fdeg aval=%d landed=%d\n",
                s_sand.crater_depth_m, s_sand.crater_diameter_m, s_sand.rim_height_m,
                s_sand.max_wall_slope_deg, s_sand.avalanche_steps, s_sand.ejecta_landed);
    check(s_sand.impacted && s_sand.crater_depth_m > 0.20 && s_sand.rim_height_m > 0.04,
          "Dry sand impact must excavate >0.20 m crater with raised ejecta rim");
    check(s_sand.avalanche_steps >= 4 && s_sand.max_wall_slope_deg <= 42.0 && s_sand.ejecta_landed >= 80,
          "Dry sand crater walls must avalanche toward 33 deg angle of repose & deposit ejecta grains");
    verifyMesh(sim.buildGranularBedMesh(), "44x44 Dry Sand crater bed mesh must be valid");

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildGranularSandbags3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setGranularSandbagsCameraView(pe_sc, v);
      syncGranularSandbags3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 2. Wet Cohesive Clay (c = 28 kPa): holds significantly steeper crater walls than cohesionless dry sand!
  {
    GranConfig cc{};
    cc.scenario = GranScenarioKind::WetCohesiveClay;
    cc.impact_speed_ms = 620.0;
    cc.impactor_mass_kg = 2.5;
    cc.friction_angle_deg = 18.0;
    cc.cohesion_kpa = 28.0;
    GranularSandbags3DSolver sim_c(cc);
    const auto sc = runGranular(sim_c);
    std::printf("  [Wet Cohesive Clay c=28kPa] depth=%.2fm slope=%.1fdeg (dry=%.1fdeg)\n",
                sc.crater_depth_m, sc.max_wall_slope_deg, s_sand.max_wall_slope_deg);
    check(sc.impacted && sc.max_wall_slope_deg > s_sand.max_wall_slope_deg + 8.0,
          "Cohesive wet clay must hold significantly steeper uncollapsed pit walls than dry silica sand");
  }

  // 3. Military Sandbag Fortification (32 Stacked Bags): dissipates >85% KE & protects witness panel!
  {
    GranConfig cb{};
    cb.scenario = GranScenarioKind::SandbagWallArrest;
    cb.impact_speed_ms = 620.0;
    cb.impactor_mass_kg = 2.5;
    cb.friction_angle_deg = 34.0;
    cb.cohesion_kpa = 1.0;
    GranularSandbags3DSolver sim_b(cb);
    const auto sb = runGranular(sim_b);
    std::printf("  [Sandbag Wall 32] rupt=%d/%d ke_diss=%.1f%% protected=%d\n",
                sb.sandbags_ruptured, sb.sandbags_total, sb.ke_dissipated_pct, sb.witness_protected ? 1 : 0);
    check(sb.impacted && sb.sandbags_total == 32 && sb.sandbags_ruptured >= 2 &&
              sb.ke_dissipated_pct >= 85.0 && sb.witness_protected,
          "32-bag sandbag wall must absorb >=85% impact KE via granular friction & protect witness panel");
  }

  // 4. Angular Crushed Granite Gravel Berm (phi = 42 deg): steeper repose & shock scattering!
  {
    GranConfig cg{};
    cg.scenario = GranScenarioKind::GravelBallastBerm;
    cg.impact_speed_ms = 620.0;
    cg.impactor_mass_kg = 2.5;
    cg.friction_angle_deg = 42.0;
    cg.cohesion_kpa = 2.0;
    GranularSandbags3DSolver sim_g(cg);
    const auto sg = runGranular(sim_g);
    std::printf("  [Granite Gravel phi=42] depth=%.2fm slope=%.1fdeg ke_diss=%.1f%%\n",
                sg.crater_depth_m, sg.max_wall_slope_deg, sg.ke_dissipated_pct);
    check(sg.impacted && sg.crater_depth_m > 0.14 && sg.ke_dissipated_pct >= 90.0,
          "Angular gravel berm must excavate shallow crater & dissipate >=90% impact energy");
  }

  std::printf("[PASS] granular_sandbags_3d_test: Drucker-Prager sand cratering, repose avalanche, cohesive clay, 32-bag sandbag wall & gravel berm verified!\n");
  return 0;
}
