// SPDX-License-Identifier: AGPL-3.0-only
//
// Comprehensive Multi-Angle Verification Suite for WTC 1 / WTC 2 & Boeing 767-200ER
// Unscripted Millimeter-Scale Multiphysics Simulation (NIST NCSTAR 1-1..1-8).
//
// Verifies 8 independent physical & numerical invariants:
//   1. NIST NCSTAR 1-1 / 1-2A millimeter structural catalog & mass audit (both towers,
//      exact 90-deg core rotation, 1/16 in plate gauge taper, Boeing 767-200ER mass budget).
//   2. NIST NCSTAR 1-3D steel constitutive softening E(T), Fy(T), specific heat, SFRM
//      conductivity & Fields-Fields power-law thermal creep monotonicity.
//   3. Ambient static structural equilibrium & gravity safety factor across all 110 stories.
//   4. Stage 1 aircraft impact energy partition, speed sensitivity & NIST severance bounds.
//   5. Counterfactual Integrity #1: Impact Only (No Fire) MUST survive indefinitely.
//   6. Counterfactual Integrity #2: Intact SFRM Fireproofing MUST survive & keep steel cool.
//   7. Counterfactual Integrity #3: 1964 Design Basis Boeing 707-320 @ 80.5 m/s MUST survive.
//   8. Coupled WTC 1 & WTC 2 emergent collapse/arrest physics, energy balance, timestep
//      convergence (dt = 15 s vs 30 s), live playback & JSON telemetry validity.

#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/wtc_megasim_3d_solver.h"
#include "physics/wtc_structural_catalog.h"

namespace {

void testMillimeterCatalogAndMassAudit() {
  const auto bp1 = ms::buildWtcTowerBlueprint(ms::WtcTowerId::Wtc1North);
  const auto bp2 = ms::buildWtcTowerBlueprint(ms::WtcTowerId::Wtc2South);

  // Exact NIST heights & plan geometry
  assert(std::abs(bp1.floor_y_m[ms::kWtcFloors] - 417.0) < 1.0e-3);
  assert(std::abs(bp2.floor_y_m[ms::kWtcFloors] - 415.1) < 1.0e-3);
  assert(bp1.spire_height_m > 100.0 && bp2.spire_height_m == 0.0);
  assert(bp1.perim_sections.size() == static_cast<std::size_t>(ms::kWtcFloors * ms::kWtcPerimCols));
  assert(bp1.core_sections.size() == static_cast<std::size_t>(ms::kWtcFloors * ms::kWtcCoreCols));

  // Verify 90-degree core orientation flip between WTC 1 (E-W long axis) and WTC 2 (N-S long axis)
  double max_x1 = 0.0, max_z1 = 0.0, max_x2 = 0.0, max_z2 = 0.0;
  for (int j = 0; j < ms::kWtcCoreCols; ++j) {
    max_x1 = std::max(max_x1, std::abs(bp1.core_x_m[j]));
    max_z1 = std::max(max_z1, std::abs(bp1.core_z_m[j]));
    max_x2 = std::max(max_x2, std::abs(bp2.core_x_m[j]));
    max_z2 = std::max(max_z2, std::abs(bp2.core_z_m[j]));
  }
  assert(max_x1 > max_z1 + 5.0);  // WTC 1 core elongated East-West
  assert(max_z2 > max_x2 + 5.0);  // WTC 2 core elongated North-South
  // Long-span 60 ft floor trusses flip accordingly (N/S in WTC 1, E/W in WTC 2)
  assert(bp1.sector_is_long_span[0] && !bp1.sector_is_long_span[4]);
  assert(!bp2.sector_is_long_span[0] && bp2.sector_is_long_span[4]);

  // Millimeter plate taper audit: trident base (>70 mm) down to 1/4 in (6.35 mm) upper stories
  assert(bp1.perimSection(0, 29).plate_t_mm >= 75.0f);
  assert(std::abs(bp1.perimSection(95, 29).plate_t_mm - 6.35f) < 0.05f);
  // Smooth core taper from heavy lower box columns to upper rolled W14 shapes
  assert(!bp1.coreSection(10, 0).is_rolled_w14);
  assert(bp1.coreSection(95, 0).is_rolled_w14);
  assert(bp1.coreSection(0, 0).area_m2 > bp1.coreSection(82, 0).area_m2);
  assert(bp1.coreSection(82, 0).area_m2 > bp1.coreSection(105, 0).area_m2);

  // NIST NCSTAR 1-1 steel mass (~85,000 - 105,000 t) & service total mass (~270,000 - 330,000 t)
  const double steel_t = bp1.total_steel_mass_kg * 1.0e-3;
  const double total_t = bp1.total_service_mass_kg * 1.0e-3;
  assert(steel_t > 85000.0 && steel_t < 105000.0);
  assert(total_t > 270000.0 && total_t < 330000.0);

  // Boeing 767-200ER AA Flight 11 mass audit (~124.3 t)
  const auto ac767 = ms::buildAircraftCatalogModel(ms::WtcAircraftType::Boeing767_200ER, 30000.0);
  assert(ac767.elements.size() >= 150);
  assert(ac767.total_mass_kg > 120000.0 && ac767.total_mass_kg < 128000.0);

  std::cout << "[PASS] Test 1: Millimeter catalog & mass audit (steel=" << steel_t
            << " t, total=" << total_t << " t, B767=" << ac767.total_mass_kg * 1e-3 << " t)\n";
}

void testNistConstitutiveAndCreepLaws() {
  // Monotonic thermal degradation E(T) and Fy(T) matching NIST NCSTAR 1-3D
  double prev_ke = ms::nistSteelKe(20.0);
  double prev_ky = ms::nistSteelKy(20.0);
  assert(std::abs(prev_ke - 1.0) < 1.0e-6);
  assert(std::abs(prev_ky - 1.0) < 1.0e-6);
  for (double T = 100.0; T <= 1000.0; T += 100.0) {
    const double ke = ms::nistSteelKe(T);
    const double ky = ms::nistSteelKy(T);
    assert(ke > 0.0 && ke < prev_ke);
    assert(ky > 0.0 && ky < prev_ky);
    prev_ke = ke;
    prev_ky = ky;
  }
  // At 600 C steel loses roughly half its yield & stiffness (NIST 1-3D)
  assert(ms::nistSteelKy(600.0) > 0.38 && ms::nistSteelKy(600.0) < 0.50);
  assert(ms::nistSteelKe(600.0) > 0.44 && ms::nistSteelKe(600.0) < 0.55);

  // Fields & Fields high-temp creep: zero below 350 C, rapidly rising with T and stress
  assert(ms::nistFieldsFieldsCreepRate(200.0, 150.0e6, 248.2e6, 0.0) == 0.0);
  const double cr500 = ms::nistFieldsFieldsCreepRate(500.0, 120.0e6, 248.2e6, 5.0e-4);
  const double cr650 = ms::nistFieldsFieldsCreepRate(650.0, 120.0e6, 248.2e6, 5.0e-4);
  const double cr650_hi = ms::nistFieldsFieldsCreepRate(650.0, 180.0e6, 248.2e6, 5.0e-4);
  assert(cr500 > 0.0 && cr650 > cr500 * 10.0 && cr650_hi > cr650 * 2.0);

  // SFRM insulation dramatically slows steel heating compared to bare steel
  const double t_bare = ms::stepSteelTemperatureC(20.0, 950.0, 160.0, 0.0, 600.0);
  const double t_sfrm = ms::stepSteelTemperatureC(20.0, 950.0, 160.0, 28.0, 600.0);
  assert(t_bare > 700.0 && t_sfrm < 250.0);

  std::cout << "[PASS] Test 2: NIST NCSTAR 1-3D constitutive softening, creep & SFRM conduction\n";
}

void testAmbientGravityEquilibriumAll110Stories() {
  const auto bp = ms::buildWtcTowerBlueprint(ms::WtcTowerId::Wtc1North);
  for (int fl = 0; fl < ms::kWtcFloors; ++fl) {
    double cap_n = 0.0;
    for (int i = 0; i < ms::kWtcPerimCols; ++i) {
      const auto& s = bp.perimSection(fl, i);
      cap_n += static_cast<double>(s.area_m2) * static_cast<double>(s.fy_pa);
    }
    for (int j = 0; j < ms::kWtcCoreCols; ++j) {
      const auto& s = bp.coreSection(fl, j);
      cap_n += static_cast<double>(s.area_m2) * static_cast<double>(s.fy_pa);
    }
    const double sf = cap_n / bp.weight_above_n[fl];
    assert(sf >= 1.75);  // Every undamaged story has strong ambient gravity safety factor
  }
  std::cout << "[PASS] Test 3: Ambient static gravity safety factor > 1.75 across all 110 stories\n";
}

void testCounterfactualUnscriptedIntegrity() {
  // 1) Impact Only (No Fire): identical high-speed UA 175 impact MUST SURVIVE!
  ms::WtcMegasim3DSolver s_nofire(ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::ImpactOnlyNoFire));
  const auto& sum_nf = s_nofire.summary();
  assert(sum_nf.ext_cols_severed >= 25 && sum_nf.ext_cols_severed <= 45);
  assert(sum_nf.core_cols_severed >= 4 && sum_nf.core_cols_severed <= 16);
  assert(sum_nf.post_impact_stable);
  assert(!sum_nf.collapse_initiated);
  assert(sum_nf.outcome == ms::WtcCollapseOutcome::Survived);
  assert(sum_nf.peak_truss_temp_c < 25.0);
  assert(sum_nf.max_pull_in_kn == 0.0);

  // 2) Intact SFRM Fireproofing: AA 11 impact + full fire with intact SFRM MUST SURVIVE!
  ms::WtcMegasim3DSolver s_sfrm(ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::IntactSfrmFireproofing));
  const auto& sum_sf = s_sfrm.summary();
  assert(sum_sf.post_impact_stable);
  assert(!sum_sf.collapse_initiated);
  assert(sum_sf.outcome == ms::WtcCollapseOutcome::Survived);
  assert(sum_sf.peak_truss_temp_c < 380.0);
  assert(sum_sf.max_pull_in_kn == 0.0);

  // 3) 1964 Port Authority Design Basis (Boeing 707-320 @ 80.5 m/s): MUST SURVIVE!
  ms::WtcMegasim3DSolver s_707(ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::DesignBasisB707_1964));
  const auto& sum_707 = s_707.summary();
  assert(sum_707.core_cols_severed == 0);
  assert(sum_707.post_impact_stable);
  assert(!sum_707.collapse_initiated);
  assert(sum_707.outcome == ms::WtcCollapseOutcome::Survived);

  std::cout << "[PASS] Test 4-6: All 3 unscripted counterfactuals SURVIVED honestly "
            << "(NoFire, IntactSFRM peak=" << sum_sf.peak_truss_temp_c
            << " C, 1964 B707 core_sev=" << sum_707.core_cols_severed << ")\n";
}

void testWtc1AndWtc2EmergentCoupledPhysicsAndConvergence() {
  // Full coupled NIST Base Cases for WTC 1 & WTC 2
  ms::WtcMegasim3DSolver s1(ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::Wtc1NorthAA11));
  ms::WtcMegasim3DSolver s2(ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::Wtc2SouthUA175));
  const auto& r1 = s1.summary();
  const auto& r2 = s2.summary();

  // Stage 1: Energy conservation bound (dissipated + exit <= initial KE)
  assert(r1.impact_energy_steel_mj + r1.impact_energy_slab_mj + r1.impact_energy_exit_mj <= r1.impact_ke_mj * 1.02);
  assert(r2.impact_energy_steel_mj + r2.impact_energy_slab_mj + r2.impact_energy_exit_mj <= r2.impact_ke_mj * 1.02);
  // Higher-speed UA 175 delivers strictly more steel fracture energy than AA 11
  assert(r2.impact_energy_steel_mj > r1.impact_energy_steel_mj);
  // Both towers survive Stage 1 impact before fire heating
  assert(r1.post_impact_stable && r2.post_impact_stable);
  // NIST severance ranges
  assert(r1.ext_cols_severed >= 28 && r1.ext_cols_severed <= 45);
  assert(r1.core_cols_severed >= 4 && r1.core_cols_severed <= 16);
  assert(r2.ext_cols_severed >= 26 && r2.ext_cols_severed <= 45);
  assert(r2.core_cols_severed >= 4 && r2.core_cols_severed <= 16);

  // Stage 3 & 4: Unscripted collapse emerges for both base cases, with WTC 2 failing faster than WTC 1!
  assert(r1.collapse_initiated && r2.collapse_initiated);
  assert(r1.outcome == ms::WtcCollapseOutcome::ProgressiveCollapseToGrade);
  assert(r2.outcome == ms::WtcCollapseOutcome::ProgressiveCollapseToGrade);
  assert(r2.collapse_init_time_min < r1.collapse_init_time_min);
  assert(r1.collapse_duration_s > 9.0 && r1.collapse_duration_s < 24.0);
  assert(r2.collapse_duration_s > 9.0 && r2.collapse_duration_s < 24.0);
  // Stage 4 energy audit: plastic + accretion dissipation strictly bounded by PE released
  assert(r1.stage4_pe_released_gj > 350.0);
  assert(r1.stage4_plastic_hinge_gj + r1.stage4_accretion_gj < r1.stage4_pe_released_gj);
  assert(r2.stage4_plastic_hinge_gj + r2.stage4_accretion_gj < r2.stage4_pe_released_gj);
  // WTC 2 off-center SE hit tilts toward the East-Southeast quadrant (0 < az < +135 deg)
  assert(r2.max_upper_tilt_deg > 4.0 && r2.tilt_azimuth_deg > 0.0 && r2.tilt_azimuth_deg < 135.0);

  // Timestep convergence check: halving Stage 3 dt_fire_s (15 s vs 30 s) keeps initiation consistent!
  auto cfg_fine = ms::defaultConfigForWtcScenario(ms::WtcMegasimScenario::Wtc2SouthUA175);
  cfg_fine.dt_fire_s = 15.0;
  ms::WtcMegasim3DSolver s2_fine(cfg_fine);
  const double rel_diff =
      std::abs(s2_fine.summary().collapse_init_time_min - r2.collapse_init_time_min) /
      std::max(1.0, r2.collapse_init_time_min);
  assert(s2_fine.summary().collapse_initiated);
  assert(rel_diff < 0.15);

  // Live playback & JSON telemetry audit
  for (int phase = 0; phase < 4; ++phase) {
    s1.jumpToPhase(phase);
    const auto st = s1.step(0.033);
    assert(std::isfinite(st.live_peak_temp_c) && std::isfinite(st.live_upper_drop_m));
  }
  const std::string sj = s1.statusJson();
  const std::string pj = s1.plotJson();
  assert(sj.find("\"steel_mass_t\"") != std::string::npos);
  assert(sj.find("\"pe_gj\"") != std::string::npos);
  assert(pj.find("\"history\"") != std::string::npos);
  assert(pj.find("\"collapse\"") != std::string::npos);

  std::cout << "[PASS] Test 7-8: WTC1 (init=" << r1.collapse_init_time_min << "m, dur=" << r1.collapse_duration_s
            << "s) & WTC2 (init=" << r2.collapse_init_time_min << "m, dur=" << r2.collapse_duration_s
            << "s, tilt=" << r2.max_upper_tilt_deg << " deg @ az=" << r2.tilt_azimuth_deg
            << " deg), convergence rel_diff=" << rel_diff * 100.0 << "%\n";
}

}  // namespace

int main() {
  testMillimeterCatalogAndMassAudit();
  testNistConstitutiveAndCreepLaws();
  testAmbientGravityEquilibriumAll110Stories();
  testCounterfactualUnscriptedIntegrity();
  testWtc1AndWtc2EmergentCoupledPhysicsAndConvergence();
  std::cout << "ALL WTC 1/2 MILLIMETER UNSCRIPTED MULTIPHYSICS TESTS PASSED!\n";
  return 0;
}
