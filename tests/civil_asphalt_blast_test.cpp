// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/civil_asphalt_blast_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testReinforcedConcreteSlabCdp() {
  ms::RcSlabSpec balcony;
  balcony.span_m = 1.80;
  balcony.thickness_m = 0.18;
  balcony.rebar_diameter_m = 0.012;
  balcony.rebar_spacing_m = 0.15;
  balcony.surface_load_pa = 5000.0;
  balcony.is_cantilever = true;

  const auto safe_res = ms::evaluateReinforcedConcreteSlab(balcony);
  assert(safe_res.ductile_rebar_yield);
  assert(!safe_res.collapsed);
  assert(safe_res.safety_factor > 2.5 && safe_res.safety_factor < 5.0);

  // Heavy overload (30 kPa) cracks concrete (d_t > 0.5) while rebar still sustains moment
  ms::RcSlabSpec overloaded = balcony;
  overloaded.surface_load_pa = 30000.0;
  const auto ov_res = ms::evaluateReinforcedConcreteSlab(overloaded);
  assert(ov_res.cracked);
  assert(ov_res.cdp_tension_damage > 0.5);
  assert(ov_res.crack_width_mm > 0.05);
  assert(ov_res.safety_factor < safe_res.safety_factor);

  std::printf("[PASS] RC Slab CDP + B500B Rebar (safe SF=%.2f, M_rd=%.1f kNm | 30kPa d_t=%.2f, w_k=%.2f mm)\n",
              safe_res.safety_factor, safe_res.ultimate_moment_nm * 1e-3,
              ov_res.cdp_tension_damage, ov_res.crack_width_mm);
}

void testAsphaltPronyRuttingWlf() {
  ms::AsphaltPavementSpec cool_fast;
  cool_fast.pavement_temp_k = 293.15;  // 20 C
  cool_fast.vehicle_speed_m_s = 20.0;  // 72 km/h
  cool_fast.axle_load_n = 100000.0;    // 10 t axle
  cool_fast.load_cycles = 100000.0;
  const auto r_cool = ms::evaluateAsphaltPronyRutting(cool_fast);

  ms::AsphaltPavementSpec hot_heavy = cool_fast;
  hot_heavy.pavement_temp_k = 323.15;  // 50 C summer asphalt
  hot_heavy.vehicle_speed_m_s = 8.0;   // Slow heavy truck
  hot_heavy.axle_load_n = 140000.0;    // 14 t overloaded axle
  const auto r_hot = ms::evaluateAsphaltPronyRutting(hot_heavy);

  // WLF softening must drop effective viscoelastic modulus by > 10x and cause severe rutting (> 12.5 mm)
  assert(r_cool.effective_modulus_pa > 3.5e9);
  assert(r_hot.effective_modulus_pa < 0.4e9);
  assert(!r_cool.rutting_failed && r_cool.rut_depth_mm < 2.0);
  assert(r_hot.rutting_failed && r_hot.rut_depth_mm > 15.0);

  std::printf("[PASS] Asphalt Prony+WLF Rutting (20C E=%.0f MPa rut=%.2f mm vs 50C E=%.0f MPa rut=%.1f mm)\n",
              r_cool.effective_modulus_pa * 1e-6, r_cool.rut_depth_mm,
              r_hot.effective_modulus_pa * 1e-6, r_hot.rut_depth_mm);
}

void testJwlTillotsonAndMottBlast() {
  const auto* tnt = ms::findJwlExplosive("tnt");
  assert(tnt != nullptr);

  // Exact Chapman-Jouguet validation for Cast TNT: V_cj = 1 - P_cj / (rho0 * D_cj^2)
  const double v_cj = 1.0 - tnt->p_cj_pa / (tnt->rho0_kg_m3 * tnt->d_cj_m_s * tnt->d_cj_m_s);
  const double e_cj = tnt->e0_j_m3 + 0.5 * tnt->p_cj_pa * (1.0 - v_cj);
  const double p_jwl_cj = ms::evaluateJwlPressurePa(*tnt, v_cj, e_cj);
  const double p_jwl_exp = ms::evaluateJwlPressurePa(*tnt, 5.0, tnt->e0_j_m3 * 0.4);
  assert(std::abs(p_jwl_cj - tnt->p_cj_pa) / tnt->p_cj_pa < 0.03);
  assert(p_jwl_exp < 0.05 * p_jwl_cj);

  // Tillotson hypervelocity shock EOS for Al 6061-T6
  const auto* al_til = ms::findTillotsonMaterial("al_6061_t6");
  assert(al_til != nullptr);
  const double p_zero = ms::evaluateTillotsonPressurePa(*al_til, 2700.0, 0.0);
  const double p_shock = ms::evaluateTillotsonPressurePa(*al_til, 2700.0 * 1.25, 2.0e6);
  const double p_vapor = ms::evaluateTillotsonPressurePa(*al_til, 2700.0 * 0.60, 18.0e6);
  assert(std::abs(p_zero) < 1.0);
  assert(p_shock > 25.0e9 && p_shock < 45.0e9);
  assert(p_vapor > 1.0e9);

  // 155mm M107 HE shell Mott fragmentation & Kinney-Graham blast overpressure at 10 m
  const auto* comp_b = ms::findJwlExplosive("comp_b");
  assert(comp_b != nullptr);
  const auto blast = ms::evaluateHeBlastAndMott(*comp_b, 6.86, 36.3, 0.155, 0.014, 10.0);
  assert(blast.gurney_frag_velocity_m_s > 900.0 && blast.gurney_frag_velocity_m_s < 1400.0);
  assert(blast.total_fragment_count > 1000.0);
  // At 10 m standoff (W_TNT = 9.12 kg -> Z = 4.78 m/kg^(1/3)), Kinney-Graham P_s is ~31.8 kPa
  assert(blast.incident_overpressure_pa > 25.0e3 && blast.incident_overpressure_pa < 45.0e3);
  assert(blast.reflected_overpressure_pa > 2.0 * blast.incident_overpressure_pa);

  // Verify 1 kg TNT at 2.0 m matches textbook ~208 kPa (Z = 2.0)
  const auto bench = ms::evaluateHeBlastAndMott(*tnt, 1.0, 1.0, 0.10, 0.01, 2.0);
  assert(bench.incident_overpressure_pa > 180.0e3 && bench.incident_overpressure_pa < 240.0e3);

#if MS_HAS_PROGRESSIVE_ENGINE
  ms::RcSlabSpec slab_cfg;
  slab_cfg.surface_load_pa = 28000.0;
  const auto slab_res = ms::evaluateReinforcedConcreteSlab(slab_cfg);
  auto pe_rc = ms::buildRcSlabPEScene(slab_cfg, slab_res);
  assert(pe_rc.scene != nullptr);
  assert(pe_rc.rebar_group->children.size() >= 6);
#endif

  std::printf("[PASS] JWL/Tillotson EOS & Mott Blast (TNT P_cj=%.2f GPa, Al shock=%.1f GPa, 155mm v_frag=%.0f m/s, P_s@10m=%.1f kPa)\n",
              p_jwl_cj * 1e-9, p_shock * 1e-9, blast.gurney_frag_velocity_m_s, blast.incident_overpressure_pa * 1e-3);
}

}  // namespace

int main() {
  testReinforcedConcreteSlabCdp();
  testAsphaltPronyRuttingWlf();
  testJwlTillotsonAndMottBlast();
  return 0;
}
