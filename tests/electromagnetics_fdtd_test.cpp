// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/electromagnetics_fdtd_solver.h"

namespace {

void testMaxwellFdtdShieldingAndJouleHeating() {
  // 1. Free-space outgoing Mur-ABC electromagnetic wave reaches behind-probe (~1.65 V/m)
  ms::MaxwellFdtd2DSolver free_space;
  const auto r_free = free_space.runSteps(160, 22, 46);
  assert(r_free.total_em_energy_j_m > 0.0);
  assert(r_free.probe_behind_rms_v_m > 1.0);
  assert(r_free.cumulative_joule_heat_j_m == 0.0);

  // 2. Conductive metal slab attenuates transmitted E_z strongly & dissipates eddy-current Joule heat
  ms::MaxwellFdtd2DSolver shielded;
  shielded.addMaterialSlab(30, 36, 4, 44, 1.0, 2.0e4);
  const auto r_shield = shielded.runSteps(160, 22, 46);
  assert(r_shield.shielding_db > r_free.shielding_db + 12.0);
  assert(r_shield.cumulative_joule_heat_j_m > 0.0);

  // 3. Classical skin depth verification: Copper @ 60 Hz ~ 8.5 mm, @ 1 MHz ~ 66 um
  const double d_60hz = ms::computeSkinDepthM(60.0, 5.8e7, 1.0);
  const double d_1mhz = ms::computeSkinDepthM(1.0e6, 5.8e7, 1.0);
  assert(d_60hz > 0.0080 && d_60hz < 0.0090);
  assert(d_1mhz > 60.0e-6 && d_1mhz < 70.0e-6);

  std::printf("[PASS] 2D Maxwell FDTD + Eddy Currents (free=%.1f dB vs shield=%.1f dB, Joule=%.3e J/m, Cu skin@60Hz=%.2f mm)\n",
              r_free.shielding_db, r_shield.shielding_db, r_shield.cumulative_joule_heat_j_m, d_60hz * 1e3);
}

void testJilesAthertonFerromagneticHysteresis() {
  ms::JilesAthertonSpec steel_core;
  const auto ja = ms::evaluateJilesAthertonLoop(steel_core, 15000.0, 400);

  assert(ja.b_sat_tesla > 1.5 && ja.b_sat_tesla < 2.3);
  assert(ja.remanence_br_tesla > 0.3 && ja.remanence_br_tesla < ja.b_sat_tesla);
  assert(ja.coercivity_hc_a_m > 150.0 && ja.coercivity_hc_a_m < 1500.0);
  assert(ja.hysteresis_loss_j_m3 > 500.0);
  assert(ja.loop.size() >= 100);

  std::printf("[PASS] Jiles-Atherton Ferromagnetic Hysteresis (B_sat=%.2f T, B_r=%.2f T, H_c=%.0f A/m, W_h=%.0f J/m^3)\n",
              ja.b_sat_tesla, ja.remanence_br_tesla, ja.coercivity_hc_a_m, ja.hysteresis_loss_j_m3);
}

}  // namespace

int main() {
  testMaxwellFdtdShieldingAndJouleHeating();
  testJilesAthertonFerromagneticHysteresis();
  return 0;
}
