// SPDX-License-Identifier: AGPL-3.0-only
// Downstream Ecosystem SDK Verification Test (`pe_physics_mat` 6.0):
//   - Validates every zero-breakage API consumed by `drivesim-org/driving-simulator.cpp`
//   - Validates every zero-breakage API consumed by `progressiveengine-org/body-simulator`

#include <cassert>
#include <cmath>
#include <cstdio>

#include "pe_physics_mat/bodysim_bridge.h"
#include "pe_physics_mat/drivesim_bridge.h"

int main() {
  // 1. `driving-simulator.cpp` SDK checks
  {
    const auto cold_road = pe_mat::drivesim::evaluateAsphaltPass(80.0, -10.0, 20.0);
    const auto hot_road = pe_mat::drivesim::evaluateAsphaltPass(80.0, 55.0, 20.0);
    assert(cold_road.dynamic_modulus_mpa > hot_road.dynamic_modulus_mpa * 1.5);
    assert(hot_road.rut_increment_um > cold_road.rut_increment_um * 3.0);

    const auto dry_tire = pe_mat::drivesim::evaluateTireRubberGrip(4500.0, 0.12, 82.0, 0.0);
    const auto wet_tire = pe_mat::drivesim::evaluateTireRubberGrip(4500.0, 0.12, 82.0, 4.0);
    assert(dry_tire.effective_mu > wet_tire.effective_mu * 2.0);

    double t_rot = 80.0;
    pe_mat::drivesim::BrakeThermalState brk{};
    for (int k = 0; k < 60; ++k) {
      brk = pe_mat::drivesim::stepBrakeDiscThermal(t_rot, 95000.0, 20.0, 0.2, false);
      t_rot = brk.rotor_temp_c;
    }
    assert(brk.rotor_temp_c > 500.0);
    assert(brk.hoop_thermal_stress_mpa > 200.0);

    const auto crash = pe_mat::drivesim::evaluateFrontalCrashRail(1650.0, 15.6, false);
    assert(crash.mean_crush_force_kn > 50.0 && crash.accordion_folds >= 2);

    const auto diff = pe_mat::drivesim::evaluateDifferentialLoad(900.0, 0.22);
    assert(diff.scuffing_risk);

    // 6.0 DriveSim extensions: Bridge Deck Contact, Frost Heave, Gearbox ISO 6336 Tooth Fracture
    const auto intact_deck = pe_mat::drivesim::evaluateBridgeDeckContact(120.0, 15.0, 0.1, 22.0);
    const auto dead_deck = pe_mat::drivesim::evaluateBridgeDeckContact(120.0, 15.0, 1.0, 22.0);
    assert(intact_deck.vertical_reaction_kn > 120.0 && !intact_deck.deck_collapsed);
    assert(dead_deck.deck_collapsed && dead_deck.vertical_reaction_kn == 0.0);

    const auto frost = pe_mat::drivesim::evaluateFrostHeaveRoad(-16.0, 0.85, 25.0);
    const auto thaw = pe_mat::drivesim::evaluateFrostHeaveRoad(4.0, 0.85, 25.0);
    assert(frost.ice_lens_active && frost.heave_displacement_mm > 20.0);
    assert(thaw.thaw_modulus_ratio < 0.70);

    const auto gear_ok = pe_mat::drivesim::evaluateGearboxToothStress(320.0, 3200.0, 1.0, 2);
    const auto gear_fail = pe_mat::drivesim::evaluateGearboxToothStress(1100.0, 900.0, 0.06, 0);
    assert(!gear_ok.tooth_sheared && !gear_ok.bearing_seized);
    assert(gear_fail.tooth_sheared && gear_fail.bearing_seized);

    std::printf("[SDK DriveSim 6.0] OK | hot_E=%.0f MPa frost=%.1f mm gear_root=%.0f MPa\n",
                hot_road.dynamic_modulus_mpa, frost.heave_displacement_mm, gear_fail.lewis_root_mpa);
  }

  // 2. `body-simulator` SDK checks
  {
    const auto muscle = pe_mat::bodysim::evaluateOgdenSoftTissue(1.35, 24.0, 9.5, 380.0);
    assert(muscle.cauchy_stress_kpa > 60.0 && muscle.tangent_modulus_kpa > 300.0);

    const auto bone_ok = pe_mat::bodysim::evaluateCorticalBone(60.0, 1.0, 1.0);
    const auto bone_osteo = pe_mat::bodysim::evaluateCorticalBone(95.0, 1.0, 0.65);
    assert(!bone_ok.fractured && bone_osteo.fractured);

    const auto burn = pe_mat::bodysim::stepBioheatAndBurn(62.0, 0.0, 2.5e6, 2.0, 0.0005);
    assert(burn.burn_degree >= 2);

    const auto xray_soft = pe_mat::bodysim::evaluateMedicalXray(0, 5.0, 80.0);
    const auto xray_bone = pe_mat::bodysim::evaluateMedicalXray(1, 5.0, 80.0);
    const auto xray_ti = pe_mat::bodysim::evaluateMedicalXray(2, 1.0, 80.0);
    assert(xray_bone.hounsfield_hu > 1000.0 && xray_ti.mu_linear_cm1 > xray_bone.mu_linear_cm1 * 4.0);
    assert(xray_soft.transmission_01 > xray_bone.transmission_01);

    // 6.0 BodySim extensions: HGO Anisotropic Collagen, Carreau-Yasuda Blood, NIJ Thoracic BABT
    const auto hgo_low = pe_mat::bodysim::evaluateHgoAnisotropicTissue(1.05, 18.0, 120.0, 8.5, 28.0);
    const auto hgo_hi = pe_mat::bodysim::evaluateHgoAnisotropicTissue(1.35, 18.0, 120.0, 8.5, 28.0);
    assert(hgo_hi.collagen_fiber_kpa > hgo_low.collagen_fiber_kpa * 10.0);

    const auto blood_slow = pe_mat::bodysim::evaluateCarreauYasudaBlood(0.5, 0.45);
    const auto blood_fast = pe_mat::bodysim::evaluateCarreauYasudaBlood(300.0, 0.45);
    assert(blood_slow.rouleaux_regime && blood_slow.apparent_viscosity_pa_s > blood_fast.apparent_viscosity_pa_s * 4.0);

    const auto vest_iv = pe_mat::bodysim::evaluateThoracicTrauma(3200.0, 28.0, 11.0);
    const auto soft_vest_rifle = pe_mat::bodysim::evaluateThoracicTrauma(3200.0, 7.0, 0.0);
    assert(!vest_iv.nij_limit_exceeded && vest_iv.backface_signature_mm < 44.0);
    assert(soft_vest_rifle.nij_limit_exceeded);

    std::printf("[SDK BodySim 6.0] OK | HGO=%.1f kPa blood(300/s)=%.4f Pa*s NIJ_BFS=%.1f mm\n",
                hgo_hi.cauchy_stress_kpa, blood_fast.apparent_viscosity_pa_s, vest_iv.backface_signature_mm);
  }

  std::printf("ALL Downstream Ecosystem SDK (`pe_physics_mat` 6.0 for DriveSim & BodySim) tests PASSED.\n");
  return 0;
}
