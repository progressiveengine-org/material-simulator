// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/salt_crystal_growth_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] salt_crystal_growth_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Verify CRC solubility curves: CuSO4 & Alum steep vs NaCl nearly flat
  {
    const double nacl_20 = saltSolubilityGPer100g(SaltSpeciesKind::NaClHalite, 20.0);
    const double nacl_80 = saltSolubilityGPer100g(SaltSpeciesKind::NaClHalite, 80.0);
    const double cu_20 = saltSolubilityGPer100g(SaltSpeciesKind::CuSO4Sapphire, 20.0);
    const double cu_80 = saltSolubilityGPer100g(SaltSpeciesKind::CuSO4Sapphire, 80.0);
    const double al_20 = saltSolubilityGPer100g(SaltSpeciesKind::AlumOctahedron, 20.0);
    const double al_80 = saltSolubilityGPer100g(SaltSpeciesKind::AlumOctahedron, 80.0);
    std::printf("  [Solubility 20->80C] NaCl=%.1f->%.1f | CuSO4=%.1f->%.1f | Alum=%.1f->%.1f g/100g\n",
                nacl_20, nacl_80, cu_20, cu_80, al_20, al_80);
    check(nacl_80 / nacl_20 < 1.15 && cu_80 / cu_20 > 2.2 && al_80 / al_20 > 6.0,
          "Aqueous salt solubility curves must match NaCl flat vs CuSO4/Alum steep thermal dependence");
  }

  // 2. CuSO4*5H2O Sapphire Cooling Growth + Strict Solute Mass Conservation!
  {
    SaltCrystalConfig cfg{};
    cfg.species = SaltSpeciesKind::CuSO4Sapphire;
    cfg.start_temp_c = 72.0;
    cfg.target_temp_c = 18.0;
    cfg.cooling_rate_c_hr = 6.0;
    cfg.evap_rate_pct_hr = 0.8;
    cfg.timelapse_hrs_per_s = 4.0;
    SaltCrystalGrowth3DSolver sim(cfg);
    SaltGrowthSummary s{};
    for (int i = 0; i < 160; ++i) s = sim.step(0.033);
    std::printf("  [CuSO4 Cooling] t=%.1fh T=%.1fC gem=%.1fmm cryst=%.1fg active=%d mass_err=%.4f%%\n",
                s.sim_hours, s.temp_c, s.primary_crystal_mm, s.total_crystal_mass_g,
                s.active_crystals, s.mass_conservation_err_pct);
    check(s.total_crystal_mass_g > 8.0 && s.primary_crystal_mm > 18.0 && s.mass_conservation_err_pct < 0.05,
          "Cooling CuSO4*5H2O brine must precipitate large sapphire gem with strict <0.05% mass conservation");
  }

  // 3. NaCl Halite Evaporation-Driven Hopper Growth (water evaporates, salt crystallizes!)
  {
    SaltCrystalConfig cfg{};
    cfg.species = SaltSpeciesKind::NaClHalite;
    cfg.start_temp_c = 28.0;
    cfg.target_temp_c = 22.0;
    cfg.evap_rate_pct_hr = 2.8;
    cfg.initial_conc_mult = 1.06;
    cfg.timelapse_hrs_per_s = 5.0;
    SaltCrystalGrowth3DSolver sim(cfg);
    SaltGrowthSummary s{};
    for (int i = 0; i < 160; ++i) s = sim.step(0.033);
    std::printf("  [NaCl Evaporation] water=%.1f%% cryst=%.1fg nuc=%d err=%.4f%%\n",
                s.water_level_pct, s.total_crystal_mass_g, s.nucleated_total, s.mass_conservation_err_pct);
    check(s.water_level_pct < 60.0 && s.total_crystal_mass_g > 5.0 && s.nucleated_total >= 4 &&
              s.mass_conservation_err_pct < 0.05,
          "Evaporating NaCl brine must lower meniscus, nucleate halite cubes and conserve solute mass");
  }

  // 4. NH4Cl High-Supersaturation 3D Fractal Dendritic Branching!
  {
    SaltCrystalConfig cfg{};
    cfg.species = SaltSpeciesKind::NH4ClDendrite;
    cfg.start_temp_c = 78.0;
    cfg.target_temp_c = 15.0;
    cfg.cooling_rate_c_hr = 18.0;
    cfg.initial_conc_mult = 1.25;
    cfg.timelapse_hrs_per_s = 5.0;
    SaltCrystalGrowth3DSolver sim(cfg);
    SaltGrowthSummary s{};
    for (int i = 0; i < 140; ++i) s = sim.step(0.033);
    std::printf("  [NH4Cl Dendrites] branches=%d active=%d cryst=%.1fg\n",
                s.dendrite_branches, s.active_crystals, s.total_crystal_mass_g);
    check(s.dendrite_branches >= 10 && s.active_crystals >= 15,
          "Rapidly quenched NH4Cl brine must trigger Mullins-Sekerka 3D dendritic branching");
  }

  // 5. Undersaturated Ostwald Dissolution Check
  {
    SaltCrystalConfig cfg{};
    cfg.species = SaltSpeciesKind::AlumOctahedron;
    cfg.start_temp_c = 55.0;
    cfg.target_temp_c = 55.0;
    cfg.evap_rate_pct_hr = 0.0;
    cfg.initial_conc_mult = 0.86;
    cfg.timelapse_hrs_per_s = 6.0;
    SaltCrystalGrowth3DSolver sim(cfg);
    SaltGrowthSummary s{};
    for (int i = 0; i < 100; ++i) s = sim.step(0.033);
    std::printf("  [Ostwald/Undersat] dissolved=%d err=%.4f%%\n", s.ostwald_dissolved, s.mass_conservation_err_pct);
    check(s.ostwald_dissolved >= 1 && s.mass_conservation_err_pct < 0.05,
          "Undersaturated brine must dissolve micro-crystals cleanly while conserving solute mass");
  }

  std::printf("[PASS] salt_crystal_growth_3d_test: Solubility curves, CNT nucleation, BCF gem growth, NaCl evaporation, NH4Cl 3D dendrites & strict solute conservation verified!\n");
  return 0;
}
