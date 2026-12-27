#include "physics/gravitational_waves_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. GW150914 Historic Binary Black Hole Chirp Mass, Radiated Energy (~3 M_sun), Peak Luminosity (>1e49 W) & LIGO Strain!
  {
    GravitationalWavesConfig c{};
    c.scenario = GravitationalWaveScenario::Gw150914BbhMerger;
    c.mass1_msun = 36.0;
    c.mass2_msun = 29.0;
    c.distance_mpc = 410.0;
    c.inclination_deg = 25.0;
    GravitationalWaves3DSolver s(c);
    const auto& sum = s.summary();
    std::cout << "[GW150914] Mc=" << sum.chirp_mass_msun << " Msun | Erad=" << sum.radiated_msun
              << " Msun | Lpeak=" << (sum.peak_lum_w * 1e-49) << "e49 W | h_peak=" << (sum.peak_strain_h * 1e21)
              << "e-21 | f_merger=" << sum.merger_freq_hz << " Hz\n";
    if (!sum.all_finite) return 1;
    if (!(sum.chirp_mass_msun > 27.8 && sum.chirp_mass_msun < 28.4)) return 2;
    if (!(sum.radiated_msun > 2.2 && sum.radiated_msun < 4.5 && sum.peak_lum_w > 1.5e49)) return 3;
    if (!(sum.peak_strain_h > 3.0e-22 && sum.peak_strain_h < 6.0e-21)) return 4;
  }

  // 2. GW170817 Binary Neutron Star Chirp Mass (~1.19 M_sun) & Much Higher Merger Frequency (>600 Hz) + Kilonova!
  {
    GravitationalWavesConfig c{};
    c.scenario = GravitationalWaveScenario::Gw170817BnsKilonova;
    c.mass1_msun = 1.48;
    c.mass2_msun = 1.26;
    c.distance_mpc = 40.0;
    GravitationalWaves3DSolver s(c);
    const double mc = s.summary().chirp_mass_msun;
    const double fm = s.summary().merger_freq_hz;
    s.triggerMergerNow();
    for (int i = 0; i < 65; ++i) s.step(0.05);  // Advance across merger into kilonova ringdown!
    std::cout << "[GW170817 BNS] Mc=" << mc << " Msun | f_merger=" << fm
              << " Hz | post-merger phase=" << static_cast<int>(s.summary().phase)
              << " kilonova=" << s.summary().kilonova_glow << "\n";
    if (!s.summary().all_finite) return 5;
    if (!(mc > 1.15 && mc < 1.24 && fm > 600.0)) return 6;
    if (!(s.summary().phase == MergerPhase::Ringdown && s.summary().kilonova_glow > 0.15)) return 7;
  }

  // 3. Exact 1/D_L Distance Scaling & Edge-On Polarization Extinction (h_x == 0 at iota = 90 deg!)
  {
    const double h_200 = evalQuadrupoleStrainH0(28.09, 170.0, 200.0);
    const double h_400 = evalQuadrupoleStrainH0(28.09, 170.0, 400.0);
    GravitationalWavesConfig c{};
    c.inclination_deg = 90.0;
    GravitationalWaves3DSolver s(c);
    std::cout << "[Scaling & Polarization] h(200)/h(400)=" << (h_200 / h_400)
              << " | edge-on h_cross=" << s.summary().strain_cross << "\n";
    if (!(std::abs((h_200 / h_400) - 2.0) < 1e-6)) return 8;
    if (!(std::abs(s.summary().strain_cross) < 1e-26)) return 9;
  }

  // 4. Inspiral -> Merger -> Ringdown Monotonic Frequency Chirp & Orbital Decay!
  {
    GravitationalWavesConfig c{};
    GravitationalWaves3DSolver s(c);
    const double sep0 = s.summary().sep_rs;
    const double f0 = s.summary().gw_freq_hz;
    for (int i = 0; i < 40; ++i) s.step(0.05);  // +0.84s visual -> closer to merger!
    const double sep1 = s.summary().sep_rs;
    const double f1 = s.summary().gw_freq_hz;
    std::cout << "[Chirp Inspiral] sep " << sep0 << " -> " << sep1 << " Rs | f_GW " << f0 << " -> " << f1 << " Hz\n";
    if (!(sep1 < sep0 && f1 > f0)) return 10;
  }

  std::cout << "ALL GRAVITATIONAL WAVES & LIGO CHIRP 3D TESTS PASSED!\n";
  return 0;
}
