#include "physics/supersonic_schlieren_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Analytical Rankine-Hugoniot & Oblique Shock Theta-Beta-M Checks
  {
    const double rho_rh = evalNormalShockDensityRatio(2.5, 1.4);
    const double p_rh = evalNormalShockPressureRatio(2.5, 1.4);
    const double p_pit = evalRayleighPitotPressureRatio(3.0, 1.4);
    const double beta_15 = evalObliqueShockAngleDeg(2.8, 15.0, 1.4);
    std::cout << "[Analytical Gas Dynamics] M=2.5 RH(rho=" << rho_rh << " p=" << p_rh
              << ") M=3.0 Pitot=" << p_pit << " M=2.8/15deg beta=" << beta_15 << "deg\n";
    if (!(std::abs(rho_rh - 3.33333) < 0.01)) return 1;
    if (!(std::abs(p_rh - 7.125) < 0.01)) return 2;
    if (!(std::abs(p_pit - 12.061) < 0.05)) return 3;
    if (!(std::abs(beta_15 - 33.86) < 0.3)) return 4;
  }

  // 2. Blunt Re-entry Capsule (Mach 3.2): Detached Bow Shock + Rayleigh-Pitot Stagnation Pressure!
  {
    SupersonicSchlierenConfig c{};
    c.scenario = SupersonicScenario::BluntCapsuleReentry;
    c.mach_number = 3.2;
    c.warmup_steps = 200;
    SupersonicSchlieren3DSolver sim(c);
    const auto& s = sim.summary();
    std::cout << "[Blunt Capsule M=3.2] maxRho=" << s.peak_density_ratio << " maxP=" << s.peak_pressure_ratio
              << " (Pitot=" << s.theoretical_rh_p << ") Delta/R=" << s.bow_standoff_over_r
              << " Tstag=" << s.stagnation_temp_k << "K\n";
    if (!s.all_finite) return 5;
    if (!(s.peak_density_ratio > 3.2 && s.peak_density_ratio < 6.5)) return 6;
    if (!(s.peak_pressure_ratio > s.theoretical_rh_p * 0.72 && s.peak_pressure_ratio < s.theoretical_rh_p * 1.45)) return 7;
    if (!(s.bow_standoff_over_r > 0.12 && s.bow_standoff_over_r < 0.75)) return 8;
    if (!(s.stagnation_temp_k > 800.0)) return 9;
  }

  // 3. Double-Wedge 15-deg Supersonic Airfoil (Mach 2.8): Attached Oblique Shock Angle!
  {
    SupersonicSchlierenConfig c{};
    c.scenario = SupersonicScenario::DoubleWedgeAirfoil;
    c.mach_number = 2.8;
    c.warmup_steps = 220;
    SupersonicSchlieren3DSolver sim(c);
    const auto& s = sim.summary();
    std::cout << "[Double-Wedge 15deg M=2.8] shockAngle=" << s.shock_angle_deg
              << "deg (exact=" << s.theoretical_angle_deg << "deg) maxRho=" << s.peak_density_ratio << "\n";
    if (!s.all_finite) return 10;
    if (!(std::abs(s.shock_angle_deg - s.theoretical_angle_deg) < 7.5)) return 11;
    if (!(s.peak_density_ratio > 1.75)) return 12;
  }

  // 4. Overexpanded De Laval Rocket Nozzle (Mach 2.7, NPR=0.58): Standing Mach Shock Diamonds!
  {
    SupersonicSchlierenConfig c{};
    c.scenario = SupersonicScenario::RocketMachDiamonds;
    c.mach_number = 2.7;
    c.nozzle_pressure_ratio = 0.58;
    c.warmup_steps = 220;
    SupersonicSchlieren3DSolver sim(c);
    const auto& s = sim.summary();
    std::cout << "[Rocket Mach Diamonds M=2.7] diamonds=" << s.mach_diamond_count
              << " maxP=" << s.peak_pressure_ratio << " Tstag=" << s.stagnation_temp_k << "K\n";
    if (!s.all_finite) return 13;
    if (!(s.mach_diamond_count >= 2)) return 14;
    if (!(s.peak_pressure_ratio > 1.28)) return 15;
  }

  // 5. Mach Scaling (Double-Wedge M=2.0 vs M=4.0: steeper oblique Mach cone + higher compression; Bullet finite!)
  {
    SupersonicSchlierenConfig c1{};
    c1.scenario = SupersonicScenario::DoubleWedgeAirfoil;
    c1.mach_number = 2.0;
    c1.warmup_steps = 190;
    SupersonicSchlieren3DSolver s1(c1);

    SupersonicSchlierenConfig c2 = c1;
    c2.mach_number = 4.0;
    SupersonicSchlieren3DSolver s2(c2);

    SupersonicSchlierenConfig cb{};
    cb.scenario = SupersonicScenario::BulletOgive;
    cb.mach_number = 2.5;
    cb.warmup_steps = 190;
    SupersonicSchlieren3DSolver sb(cb);

    std::cout << "[Mach Scaling & Bullet] Wedge M=2.0(angle=" << s1.summary().shock_angle_deg
              << "deg maxRho=" << s1.summary().peak_density_ratio << ") vs M=4.0(angle="
              << s2.summary().shock_angle_deg << "deg maxRho=" << s2.summary().peak_density_ratio
              << ") | Bullet M=2.5(maxP=" << sb.summary().peak_pressure_ratio << ")\n";
    if (!s1.summary().all_finite || !s2.summary().all_finite || !sb.summary().all_finite) return 16;
    if (!(s2.summary().peak_density_ratio > s1.summary().peak_density_ratio * 1.15)) return 17;
    if (!(s2.summary().shock_angle_deg < s1.summary().shock_angle_deg - 6.0)) return 18;
    if (!(sb.summary().peak_pressure_ratio > 4.0)) return 19;
  }

  std::cout << "ALL SUPERSONIC SCHLIEREN 3D TESTS PASSED!\n";
  return 0;
}
