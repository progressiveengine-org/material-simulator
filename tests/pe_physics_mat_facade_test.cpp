// SPDX-License-Identifier: AGPL-3.0-only
// Verifies the clean additive `<pe_physics_mat/pe_physics_mat.h>` facade targeted
// at `driving-simulator.cpp` and `body-simulator` without modifying `pe_engine`.
#include <cassert>
#include <cstdio>

#include <pe_physics_mat/pe_physics_mat.h>

int main() {
  static_assert(pe::physics_mat::kPePhysicsMatAbiMajor == 0);
  static_assert(pe::physics_mat::kPePhysicsMatAbiMinor == 1);

  // 1. DriveSim pathway: Asphalt Prony rutting + Differential gear wear + Tire Mullins hysteresis
  pe::physics_mat::AsphaltPavementSpec road;
  road.axle_load_n = 115000.0;
  road.pavement_temp_k = 318.15;
  road.vehicle_speed_m_s = 12.0;
  const auto road_res = pe::physics_mat::evaluateAsphaltPronyRutting(road);
  assert(road_res.rut_depth_mm > 2.0);

  const auto* steel = pe::physics_mat::findSeedMaterial("steel_4340_drivetrain");
  const auto* wf = pe::physics_mat::findArchardFatigue("steel_4340_drivetrain");
  assert(steel != nullptr && wf != nullptr);
  pe::physics_mat::GearPairSpec diff_gear;
  diff_gear.input_torque_nm = 520.0;
  const auto gear_res = pe::physics_mat::evaluateGearPairStressWear(*steel, *wf, diff_gear);
  assert(gear_res.hertz_contact_pressure_pa > 500.0e6);

  pe::physics_mat::HyperelasticRubberSpec tire;
  double w_max = 0.0;
  const auto load_pt = pe::physics_mat::evaluateMullinsRubberUniaxial(tire, 2.2, w_max);
  const auto unload_pt = pe::physics_mat::evaluateMullinsRubberUniaxial(tire, 1.6, w_max);
  assert(load_pt.engineering_stress_pa > unload_pt.engineering_stress_pa);
  assert(unload_pt.mullins_eta < 0.99);

  // 2. Body Simulator pathway: Level IV SiC/UHMWPE vest vs 7.62 M993 AP
  const auto* ap762 = pe::physics_mat::findSeedProjectile("762x51_m993_ap");
  assert(ap762 != nullptr);
  const std::vector<pe::physics_mat::ArmorLayerSpec> vest = {
      {"SiC Plate", 0.010, 3160.0, 3900.0e6, true, false, false, 0.0},
      {"UHMWPE", 0.012, 970.0, 2600.0e6, false, false, false, 0.0},
  };
  const auto impact = pe::physics_mat::evaluateTerminalImpact(*ap762, vest, 100.0, 0.0);
  assert(!impact.perforated && impact.ceramic_dwell_active);

  std::printf("[PASS] pe_physics_mat Additive Facade (DriveSim rut=%.1f mm, gear=%.0f MPa, tire eta=%.3f | BodySim vest dwell=%d)\n",
              road_res.rut_depth_mm, gear_res.hertz_contact_pressure_pa * 1e-6,
              unload_pt.mullins_eta, impact.ceramic_dwell_active ? 1 : 0);
  return 0;
}
