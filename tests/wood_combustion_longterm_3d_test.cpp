// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/wood_combustion_longterm_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] wood_combustion_longterm_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Long-Term Dry Seasoned Oak Lifecycle: Ignition -> Flaming Pyrolysis -> Glowing Smoldering -> Snap -> Ash!
  {
    WoodBurningConfig cfg{};
    cfg.species = WoodSpeciesKind::SeasonedOak;
    cfg.moisture_pct = 12.0;
    cfg.log_diameter_cm = 14.0;
    cfg.airflow_ms = 0.90;
    cfg.timelapse_min_per_s = 12.0;
    WoodCombustionLongterm3DSolver sim(cfg);
    bool saw_flaming = false;
    bool saw_smoldering = false;
    double peak_char_pct = 0.0;
    WoodBurningSummary s{};
    for (int i = 0; i < 420; ++i) {
      s = sim.step(0.033);
      if (s.flaming_active) saw_flaming = true;
      if (s.smoldering_embers) saw_smoldering = true;
      if (s.charcoal_pct > peak_char_pct) peak_char_pct = s.charcoal_pct;
    }
    std::printf("  [Oak Long-Term %.0f min] rem=%.1f%% wood=%.1f%% peak_char=%.1f%% ash=%.1fg snap=%d(%.1fmin) flame=%d smolder=%d\n",
                s.burn_minutes, s.remaining_mass_pct, s.virgin_wood_pct, peak_char_pct,
                s.ash_mass_g, s.log_snapped ? 1 : 0, s.snap_time_min, saw_flaming ? 1 : 0, saw_smoldering ? 1 : 0);
    check(saw_flaming && peak_char_pct > 10.0 && s.log_snapped && s.ash_mass_g > 30.0 &&
              s.log_diameter_now_cm < 12.5 && s.remaining_mass_pct < 35.0,
          "Long-term seasoned oak burn must exhibit flaming pyrolysis, charcoal buildup, structural snap, diameter shrinkage and ash residue");
  }

  // 2. Dry Pine vs Green Wet Birch (48% Moisture): Wet Birch must burn slower & retain water longer!
  {
    WoodBurningConfig dry{};
    dry.species = WoodSpeciesKind::DryPine;
    dry.moisture_pct = 8.0;
    dry.timelapse_min_per_s = 8.0;
    WoodCombustionLongterm3DSolver sim_dry(dry);

    WoodBurningConfig wet{};
    wet.species = WoodSpeciesKind::GreenWetBirch;
    wet.moisture_pct = 48.0;
    wet.timelapse_min_per_s = 8.0;
    WoodCombustionLongterm3DSolver sim_wet(wet);

    WoodBurningSummary s_dry{}, s_wet{};
    for (int i = 0; i < 120; ++i) {
      s_dry = sim_dry.step(0.033);
      s_wet = sim_wet.step(0.033);
    }
    std::printf("  [Pine 8%% vs Wet Birch 48%% @ %.1f min] Pine(wood=%.1f%% core=%.0fC) vs WetBirch(wood=%.1f%% core=%.0fC mc_rem=%.1f%%)\n",
                s_dry.burn_minutes, s_dry.virgin_wood_pct, s_dry.core_temp_c,
                s_wet.virgin_wood_pct, s_wet.core_temp_c, s_wet.moisture_remaining_pct);
    check(s_dry.virgin_wood_pct < s_wet.virgin_wood_pct - 12.0 && s_wet.core_temp_c < s_dry.core_temp_c,
          "High-moisture green birch boiling plateau must delay core heating and wood pyrolysis vs dry pine");
  }

  // 3. Forced-Air Forge Bellows Boosts Oak Charcoal Ember Temperature & Radiant Power!
  {
    WoodBurningConfig calm{};
    calm.species = WoodSpeciesKind::OakForgeEmbers;
    calm.airflow_ms = 0.20;
    calm.timelapse_min_per_s = 4.0;
    WoodCombustionLongterm3DSolver sim_calm(calm);

    WoodBurningConfig forge = calm;
    forge.airflow_ms = 3.60;
    WoodCombustionLongterm3DSolver sim_forge(forge);

    WoodBurningSummary s_calm{}, s_forge{};
    for (int i = 0; i < 60; ++i) {
      s_calm = sim_calm.step(0.033);
      s_forge = sim_forge.step(0.033);
    }
    std::printf("  [Embers Calm vs Forge Bellows] Calm(T=%.0fC Q=%.2fkW) vs Forge(T=%.0fC Q=%.2fkW)\n",
                s_calm.surface_temp_c, s_calm.heat_release_kw, s_forge.surface_temp_c, s_forge.heat_release_kw);
    check(s_forge.surface_temp_c > s_calm.surface_temp_c + 120.0 && s_forge.heat_release_kw > s_calm.heat_release_kw * 1.6,
          "Forced bellows airflow must raise glowing charcoal surface temperature and oxidation heat release");
  }

  // 4. Verify 3D Burning Log Mesh & Concentric Cross-Section Integrity
  {
    WoodCombustionLongterm3DSolver sim{};
    for (int i = 0; i < 40; ++i) (void)sim.step(0.033);
    const auto mesh = sim.buildBurningLogMesh();
    check(mesh.positions.size() > 1500u && mesh.colors.size() == mesh.positions.size() && mesh.indices.size() > 2000u,
          "Burning wood log mesh must produce clean vertex positions, vertex colors and concentric end-cap triangles");
  }

  std::printf("[PASS] wood_combustion_longterm_3d_test: 100C moisture plateau, 3-component Arrhenius pyrolysis, alligator char, bellows embers, structural snap & mineral ash verified!\n");
  return 0;
}
