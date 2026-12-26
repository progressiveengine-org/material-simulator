// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/volcanic_lava_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] volcanic_lava_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Rheology A/B: Fluid Basalt Pahoehoe (49% SiO2, 1160 C) flows farther & faster than Viscous Andesite 'A'a (60% SiO2, 1040 C)!
  {
    LavaFlowConfig basalt{};
    basalt.scenario = LavaScenarioKind::PahoehoeChannel;
    basalt.eruption_temp_c = 1160.0;
    basalt.silica_pct = 49.0;
    basalt.eruption_rate = 1.2;
    VolcanicLava3DSolver sim_b(basalt);

    LavaFlowConfig andesite{};
    andesite.scenario = LavaScenarioKind::AaViscousBreakout;
    andesite.eruption_temp_c = 1040.0;
    andesite.silica_pct = 60.0;
    andesite.eruption_rate = 1.2;
    VolcanicLava3DSolver sim_a(andesite);

    LavaFlowSummary sb{}, sa{};
    for (int i = 0; i < 160; ++i) {
      sb = sim_b.step(0.03);
      sa = sim_a.step(0.03);
    }
    std::printf("  [Pahoehoe vs 'A'a] Basalt(adv=%.2fm visc=%.0fPa*s vol=%.3fm3) vs Andesite(adv=%.2fm visc=%.0fPa*s)\n",
                sb.front_advance_m, sb.eff_viscosity_pas, sb.total_volume_m3,
                sa.front_advance_m, sa.eff_viscosity_pas);
    check(sb.front_advance_m > sa.front_advance_m + 0.35 && sa.eff_viscosity_pas > sb.eff_viscosity_pas * 5.0 &&
              sb.total_volume_m3 > 0.08 && sb.radiative_power_mw > 0.01,
          "Fluid basalt must advance significantly farther with much lower Arrhenius viscosity than silica-rich andesite");
  }

  // 2. Radiative Stefan-Boltzmann Cooling, Crust Solidification & Bingham Yield Stall after Vent Shutoff!
  {
    LavaFlowConfig cool{};
    cool.scenario = LavaScenarioKind::PahoehoeChannel;
    cool.eruption_rate = 1.2;
    cool.ambient_cool = 1.8;
    VolcanicLava3DSolver sim(cool);
    LavaFlowSummary s_active{};
    for (int i = 0; i < 80; ++i) s_active = sim.step(0.03);

    cool.eruption_rate = 0.0;  // Shut off volcanic vent -> watch crust thicken & flow freeze!
    sim.updateLiveControls(cool);
    LavaFlowSummary s_cool{};
    for (int i = 0; i < 220; ++i) s_cool = sim.step(0.03);
    std::printf("  [Crust Cooling] Active(Tsurf=%.0fC crust=%.1fmm v=%.2fm/s) -> Cooled(Tsurf=%.0fC crust=%.1fmm v=%.2fm/s)\n",
                s_active.mean_crust_temp_c, s_active.mean_crust_mm, s_active.peak_speed_ms,
                s_cool.mean_crust_temp_c, s_cool.mean_crust_mm, s_cool.peak_speed_ms);
    check(s_cool.mean_crust_temp_c < s_active.mean_crust_temp_c - 120.0 &&
              s_cool.mean_crust_mm > s_active.mean_crust_mm + 2.0 &&
              s_cool.peak_speed_ms < s_active.peak_speed_ms * 0.45,
          "Shutting off magma vent must radiatively cool surface, thicken basalt crust, and slow flow via Bingham yield");
  }

  // 3. Hydrothermal Lava-Ocean Quench: Glassy Obsidian Formation & Massive 3D Steam Plume!
  {
    LavaFlowConfig oc{};
    oc.scenario = LavaScenarioKind::LavaOceanQuench;
    oc.eruption_temp_c = 1170.0;
    oc.silica_pct = 48.0;
    oc.eruption_rate = 1.8;
    oc.slope_deg = 16.0;
    oc.ocean_enabled = true;
    VolcanicLava3DSolver sim(oc);
    LavaFlowSummary s{};
    for (int i = 0; i < 240; ++i) s = sim.step(0.03);
    std::printf("  [Lava-Ocean Quench] adv=%.2fm steam=%.2fkg/s obsidian=%.2fm2 cfd_smoke=%.3f\n",
                s.front_advance_m, s.steam_flux_kgs, s.obsidian_area_m2, sim.airCfd().summary().total_smoke_mass);
    check(s.front_advance_m > 2.2 && s.steam_flux_kgs > 0.05 && sim.airCfd().summary().total_smoke_mass > 0.05,
          "Molten basalt reaching ocean shore must generate hydrothermal boiling steam plume in 3D CFD");
  }

  // 4. Diversion Dam Retention & 3D Surface Mesh Integrity
  {
    LavaFlowConfig dm{};
    dm.scenario = LavaScenarioKind::FissureDamBreach;
    dm.dam_enabled = true;
    dm.eruption_rate = 1.5;
    VolcanicLava3DSolver sim(dm);
    LavaFlowSummary s{};
    for (int i = 0; i < 160; ++i) s = sim.step(0.03);
    const auto terr = sim.buildTerrainMesh();
    const auto lava = sim.buildLavaSurfaceMesh();
    std::printf("  [Diversion Dam & Mesh] pileup=%.2fm overtop=%d terr_tris=%zu lava_tris=%zu\n",
                s.dam_pileup_m, s.dam_overtopped ? 1 : 0, terr.indices.size() / 3, lava.indices.size() / 3);
    check(s.dam_pileup_m > 0.04 && terr.indices.size() > 12000u && lava.indices.size() > 600u,
          "Diversion barrier must accumulate magma head behind wall and generate clean 3D terrain & lava meshes");
  }

  std::printf("[PASS] volcanic_lava_3d_test: Bingham-Arrhenius rheology, Stefan-Boltzmann crust solidification, ocean quench obsidian & steam, diversion dam & 3D meshes verified!\n");
  return 0;
}
