#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/atmospheric_reentry_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Apollo Lunar Return (Mach 36, 11.0 km/s, 58 km): Billig standoff, high Sutton-Graves flux & TOTAL S/Ka Blackout!
  {
    ReentryConfig cfg{};
    cfg.scenario = ReentryScenario::ApolloLunarReturn;
    cfg.velocity_kms = 11.0;
    cfg.altitude_km = 58.0;
    cfg.nose_radius_m = 4.69;
    AtmosphericReentry3DSolver sim(cfg);
    sim.step(0.033);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.mach_number > 34.0 && s.mach_number < 38.0);
    assert(s.standoff_m > 0.60 && s.standoff_m < 0.78);
    assert(s.q_conv_mw_m2 > 1.8 && s.q_total_mw_m2 > s.q_conv_mw_m2);
    assert(s.t_shock_k > 10000.0);
    assert(s.plasma_freq_ghz > 40.0);
    assert(s.s_band_blackout && s.ka_band_blackout);
    assert(sim.streaks().size() == AtmosphericReentry3DSolver::kStreamParticles);
    std::cout << "[PASS] Apollo Lunar M=" << s.mach_number << ": q_tot=" << s.q_total_mw_m2
              << " MW/m^2, T_shock=" << s.t_shock_k << " K, f_p=" << s.plasma_freq_ghz << " GHz (TOTAL BLACKOUT)\n";
  }

  // 2. High-Altitude Pre-Entry (92 km, 3.2 km/s): low plasma density -> S-band & Ka-band radio CLEAR!
  {
    ReentryConfig cfg{};
    cfg.scenario = ReentryScenario::HighAltEntryClear;
    cfg.velocity_kms = 3.2;
    cfg.altitude_km = 92.0;
    AtmosphericReentry3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(!s.s_band_blackout && !s.ka_band_blackout);
    assert(s.plasma_freq_ghz < 1.0);
    std::cout << "[PASS] High-Alt Pre-Entry: f_p=" << s.plasma_freq_ghz << " GHz (RADIO CLEAR)\n";
  }

  // 3. Crew Dragon LEO (7.6 km/s, 62 km): S-band blocked (> 2.2 GHz), Ka-band CLEAR (< 32 GHz)!
  {
    ReentryConfig cfg{};
    cfg.scenario = ReentryScenario::CrewDragonLeo;
    cfg.velocity_kms = 7.6;
    cfg.altitude_km = 62.0;
    cfg.nose_radius_m = 3.80;
    AtmosphericReentry3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.s_band_blackout && !s.ka_band_blackout);
    assert(s.t_shield_k > 1400.0);
    std::cout << "[PASS] Crew Dragon LEO M=" << s.mach_number << ": f_p=" << s.plasma_freq_ghz
              << " GHz (S-band BLOCKED, Ka-band CLEAR!), T_shield=" << s.t_shield_k << " K\n";
  }

  // 4. Mars Perseverance CO2 EDL (5.6 km/s, 38 km): Mars CO2 shock heating & S-band blackout!
  {
    ReentryConfig cfg{};
    cfg.scenario = ReentryScenario::MarsPerseveranceEdl;
    cfg.velocity_kms = 5.6;
    cfg.altitude_km = 38.0;
    cfg.nose_radius_m = 4.50;
    cfg.mars_co2 = true;
    AtmosphericReentry3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.s_band_blackout);
    assert(s.q_conv_mw_m2 > 0.25);
    std::cout << "[PASS] Mars Perseverance CO2 EDL: q_SG=" << s.q_conv_mw_m2
              << " MW/m^2, f_p=" << s.plasma_freq_ghz << " GHz\n";
  }

  std::cout << "All Hypersonic Atmospheric Reentry & Radio Blackout 3D tests passed!\n";
  return 0;
}
