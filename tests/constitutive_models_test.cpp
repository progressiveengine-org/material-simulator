// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <iostream>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/bending_crack_forecast.h"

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

  // 1. Johnson-Cook AISI 4340 flow stress & thermal softening
  const auto* jc4340 = ms::findJohnsonCook("steel_4340_drivetrain");
  ok &= check(jc4340 != nullptr && jc4340->validateInvariants(), "Johnson-Cook 4340 invariants");
  if (jc4340 != nullptr) {
    const double s0 = jc4340->flowStressPa(0.0, 1.0, 293.15);
    const double s_work = jc4340->flowStressPa(0.10, 1000.0, 293.15);
    const double s_hot = jc4340->flowStressPa(0.10, 1000.0, 1000.0);
    const double s_melt = jc4340->flowStressPa(0.10, 1000.0, 1793.0);
    ok &= check(std::abs(s0 - 792.0e6) < 1e3, "4340 initial yield equals A (792 MPa)");
    ok &= check(s_work > s0 * 1.2, "4340 hardens with plastic strain & high strain rate");
    ok &= check(s_hot < s_work && s_hot > 0.0, "4340 thermally softens at 1000 K");
    ok &= check(s_melt == 0.0, "4340 flow stress vanishes at melting temperature");
    const double ef_comp = jc4340->fractureStrain(-0.33, 1.0, 293.15);
    const double ef_tens = jc4340->fractureStrain(0.33, 1.0, 293.15);
    ok &= check(ef_comp > ef_tens, "4340 fracture strain is higher under compression than tension");
  }

  // 2. Mie-Gruneisen Hugoniot EOS for shocked steel
  const auto* eos = ms::findMieGruneisen("steel_4340_drivetrain");
  ok &= check(eos != nullptr && eos->validateInvariants(), "Mie-Gruneisen steel invariants");
  if (eos != nullptr) {
    const double p0 = eos->pressurePa(7850.0, 0.0);
    const double p_shock = eos->pressurePa(8635.0, 0.0);  // 10% density compression
    ok &= check(std::abs(p0) < 1.0, "Zero pressure at reference density & energy");
    ok &= check(p_shock > 15.0e9 && p_shock < 35.0e9, "10% steel shock pressure in realistic 15-35 GPa range");
  }

  // 3. JH-2 ceramic strength (intact vs comminuted SiC armor tile)
  const auto* sic = ms::findJH2Ceramic("ceramic_sic_armor");
  ok &= check(sic != nullptr && sic->validateInvariants(), "JH-2 SiC invariants");
  if (sic != nullptr) {
    const double s_intact = sic->equivalentStrengthPa(2.0e9, 100.0, 0.0);
    const double s_damaged = sic->equivalentStrengthPa(2.0e9, 100.0, 1.0);
    const double s_tens_broken = sic->equivalentStrengthPa(-0.1e9, 1.0, 1.0);
    ok &= check(s_intact > s_damaged && s_damaged > 0.0, "Confined fractured SiC retains lower residual strength");
    ok &= check(s_tens_broken == 0.0, "Fractured SiC has zero tensile strength");
  }

  // 4. Archard wear & Basquin S-N fatigue for drivetrain gears & H13 casting dies
  const auto* gear = ms::findArchardFatigue("steel_4340_drivetrain");
  ok &= check(gear != nullptr && gear->validateInvariants(), "Archard/Fatigue 4340 invariants");
  if (gear != nullptr) {
    const double vol = gear->wornVolumeM3(1000.0, 100.0);  // 1 kN over 100 m
    ok &= check(vol > 0.0 && vol < 1e-6, "Archard wear volume finite and realistic");
    const double n_below = gear->cyclesToFailure(400.0e6);
    const double n_above = gear->cyclesToFailure(900.0e6);
    ok &= check(std::isinf(n_below), "Infinite life below endurance limit");
    ok &= check(std::isfinite(n_above) && n_above > 100.0 && n_above < 1e7, "Finite Basquin life above endurance limit");
  }

  // 5. Three-point bending, crack prediction, balcony slab & vacuum table clamping
  const auto* glass = ms::findSeedMaterial("glass_soda_lime");
  const auto* concrete = ms::findSeedMaterial("concrete_c30_37");
  ok &= check(glass != nullptr && concrete != nullptr, "Seed glass & concrete lookup");
  if (glass != nullptr && concrete != nullptr) {
    const ms::RectangularBeamSpec plate{0.20, 0.05, 0.006, 5.0 / 6.0};  // 200x50x6 mm glass bar
    const auto f_low = ms::forecastThreePointBending(*glass, plate, 50.0, 50e-6);
    const auto f_high = ms::forecastThreePointBending(*glass, plate, 5000.0, 50e-6);
    ok &= check(!f_low.crack_predicted && f_low.safety_factor_crack > 1.0, "Low press load safe on glass bar");
    ok &= check(f_high.crack_predicted && f_high.crack_risk_index > 1.0, "5 kN press load predicts glass crack");
    ok &= check(f_high.max_deflection_m > f_low.max_deflection_m * 50.0, "Linear elastic deflection scaling");

    // Balcony concrete slab: 1.5 m overhang, 2.0 m wide, 0.16 m thick vs overly thin 0.05 m slab
    const ms::RectangularBeamSpec balcony_ok{1.5, 2.0, 0.18, 5.0 / 6.0};
    const ms::RectangularBeamSpec balcony_thin{1.5, 2.0, 0.05, 5.0 / 6.0};
    const auto b_ok = ms::forecastCantileverSlab(*concrete, balcony_ok, 4000.0, true);
    const auto b_thin = ms::forecastCantileverSlab(*concrete, balcony_thin, 4000.0, true);
    ok &= check(b_ok.safety_factor_crack > b_thin.safety_factor_crack * 4.0, "Thicker balcony slab has much higher crack safety factor");
    ok &= check(b_thin.crack_predicted, "Overly thin unreinforced 5 cm concrete balcony cracks under 4 kPa + self-weight");

    // Vacuum table: 0.5 m x 0.4 m workpiece, 85 kPa vacuum, mu = 0.6 -> F_hold = 0.2 * 85000 * 0.6 = 10,200 N
    const double hold_n = ms::vacuumTableMaxHoldingShearN(0.20, 85000.0, 0.60);
    ok &= check(std::abs(hold_n - 10200.0) < 1e-6, "Vacuum table clamping shear matches DeltaP * A * mu");
  }

  if (!ok) {
    return 1;
  }
  std::cout << "PASS: Johnson-Cook, Mie-Gruneisen EOS, JH-2 ceramic, Archard/Basquin, bending/crack & vacuum-table tests passed\n";
  return 0;
}
