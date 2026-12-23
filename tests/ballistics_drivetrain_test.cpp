// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <iostream>
#include <vector>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/drivetrain_gear_solver.h"

namespace {

bool check(bool cond, const char* msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    return false;
  }
  return true;
}

}  // namespace

int main() {
  bool ok = true;

  // 1. Exterior & Terminal Ballistics: 120mm APFSDS vs RHA, 7.62 AP vs Level IV Ceramic, Ricochet, 155mm HE
  const auto* apfsds = ms::findSeedProjectile("120mm_apfsds_wha");
  const auto* m993 = ms::findSeedProjectile("762x51_m993_ap");
  const auto* heat = ms::findSeedProjectile("120mm_heat_mp");
  const auto* he155 = ms::findSeedProjectile("155mm_he_m107");
  ok &= check(apfsds && m993 && heat && he155, "Seed projectile catalog entries found");

  if (apfsds && m993 && heat && he155) {
    const auto ext = ms::simulateExteriorBallistics(*apfsds, 2000.0);
    ok &= check(ext.velocity_m_s < apfsds->muzzle_velocity_m_s && ext.velocity_m_s > 1400.0,
                "120mm APFSDS retains >1400 m/s at 2000 m with aerodynamic drag");
    ok &= check(ext.drop_m > 3.0 && ext.drop_m < 15.0, "Realistic 2 km ballistic drop");

    // 400 mm vertical RHA plate -> 120mm WHA APFSDS perforates cleanly
    std::vector<ms::ArmorLayerSpec> rha400 = {
        {"RHA-400mm", 0.40, 7850.0, 950.0e6, false, false, false, 0.0},
    };
    const auto hit_rha = ms::evaluateTerminalImpact(*apfsds, rha400, 1000.0, 0.0);
    ok &= check(hit_rha.perforated && hit_rha.residual_velocity_m_s > 300.0,
                "120mm APFSDS perforates 400 mm RHA at 1000 m");

    // Steep 79-deg obliquity induces kinetic ricochet
    const auto hit_rico = ms::evaluateTerminalImpact(*apfsds, rha400, 1000.0, 79.0);
    ok &= check(hit_rico.ricocheted && !hit_rico.perforated, "Steep 79 deg obliquity ricochets APFSDS");

    // Level IV body armor (10 mm SiC ceramic + 12 mm UHMWPE backing) defeats 7.62 M993 AP via ceramic dwell
    std::vector<ms::ArmorLayerSpec> body_lvl4 = {
        {"SiC Strike Face", 0.010, 3160.0, 3900.0e6, true, false, false, 0.0},
        {"UHMWPE Backing", 0.012, 970.0, 2600.0e6, false, false, false, 0.0},
    };
    const auto hit_vest = ms::evaluateTerminalImpact(*m993, body_lvl4, 100.0, 0.0);
    ok &= check(!hit_vest.perforated && hit_vest.ceramic_dwell_active,
                "SiC + UHMWPE Level IV armor stops 7.62 AP with ceramic dwell");

    // ERA dramatically degrades 120mm HEAT shaped-charge penetration
    std::vector<ms::ArmorLayerSpec> rha_only = {
        {"RHA-350mm", 0.35, 7850.0, 950.0e6, false, false, false, 0.0},
    };
    std::vector<ms::ArmorLayerSpec> rha_with_era = {
        {"ERA Tile", 0.05, 4200.0, 600.0e6, false, false, true, 0.65},
        {"RHA-350mm", 0.35, 7850.0, 950.0e6, false, false, false, 0.0},
    };
    const auto heat_no_era = ms::evaluateTerminalImpact(*heat, rha_only, 500.0, 0.0);
    const auto heat_era = ms::evaluateTerminalImpact(*heat, rha_with_era, 500.0, 0.0);
    ok &= check(heat_no_era.perforated && !heat_era.perforated,
                "ERA defeats 120mm HEAT shaped charge that otherwise penetrates 350 mm RHA");

    // 155mm HE produces realistic Mott fragmentation (> 1000 steel fragments)
    const auto he_res = ms::evaluateTerminalImpact(*he155, rha400, 1000.0, 0.0);
    ok &= check(he_res.expected_fragment_count > 1000.0, "155mm HE yields >1000 Mott fragments");
  }

  // 2. Automotive Drivetrain Differential Gear Stress, Flash Temperature, Archard Wear & Fatigue
  const auto* steel4340 = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* wear4340 = ms::findArchardFatigue("steel_4340_drivetrain");
  ok &= check(steel4340 && wear4340, "AISI 4340 gear steel & wear/fatigue params found");
  if (steel4340 && wear4340) {
    ms::GearPairSpec normal_diff;
    normal_diff.input_torque_nm = 380.0;
    normal_diff.input_rpm = 2200.0;
    normal_diff.friction_coeff = 0.05;  // Lubricated

    const auto res_ok = ms::evaluateGearPairStressWear(*steel4340, *wear4340, normal_diff);
    ok &= check(res_ok.hertz_contact_pressure_pa > 400.0e6 && res_ok.hertz_contact_pressure_pa < 1800.0e6,
                "Normal differential Hertz contact stress in realistic 0.4-1.8 GPa range");
    ok &= check(res_ok.safety_factor_bending > 1.5 && !res_ok.root_fracture_risk,
                "Normal differential torque is safe against tooth root fracture");
    ok &= check(res_ok.blok_flash_temp_rise_k > 1.0 && !res_ok.scuffing_risk,
                "Lubricated gear flash temp stays below scuffing threshold");

    // Extreme overload + oil-starved dry friction -> scuffing & tooth root fracture!
    ms::GearPairSpec extreme_diff = normal_diff;
    extreme_diff.input_torque_nm = 2600.0;
    extreme_diff.input_rpm = 5500.0;
    extreme_diff.friction_coeff = 0.30;  // Dry / oil-starved
    const auto res_bad = ms::evaluateGearPairStressWear(*steel4340, *wear4340, extreme_diff);
    ok &= check(res_bad.root_fracture_risk && res_bad.scuffing_risk,
                "Extreme dry overload triggers both root fracture risk and Blok thermal scuffing");
    ok &= check(res_bad.archard_wear_depth_per_1m_cycles_m > res_ok.archard_wear_depth_per_1m_cycles_m * 5.0,
                "Higher torque multiplies Archard flank wear");
  }

  if (!ok) {
    return 1;
  }
  std::cout << "PASS: Exterior/Terminal Ballistics (APFSDS/HEAT/ERA/Ceramic/Mott) and Drivetrain Gear (ISO 6336/Blok/Archard) tests passed\n";
  return 0;
}
