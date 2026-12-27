#include "physics/atmospheric_optics_aurora_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Descartes Double-Rainbow Angles & Alexander's Dark Band (380-780 nm liquid water dispersion!)
  {
    const double n_red = evalWaterRefractiveIndex(656.3);
    const double n_vio = evalWaterRefractiveIndex(435.8);
    const double p1_r = evalDescartesRainbowAngleDeg(n_red, 1);
    const double p1_v = evalDescartesRainbowAngleDeg(n_vio, 1);
    const double p2_r = evalDescartesRainbowAngleDeg(n_red, 2);
    const double p2_v = evalDescartesRainbowAngleDeg(n_vio, 2);
    const double alex = p2_r - p1_r;
    std::cout << "[Descartes Double Rainbow] Primary=" << p1_v << ".." << p1_r
              << " deg | Secondary=" << p2_r << ".." << p2_v
              << " deg (inverted!) | Alexander Dark Band=" << alex << " deg\n";
    if (!(n_vio > n_red && n_red > 1.328 && n_vio < 1.345)) return 1;
    if (!(p1_r > 42.0 && p1_r < 42.7 && p1_v > 40.3 && p1_v < 41.3 && p1_r > p1_v + 1.1)) return 2;
    if (!(p2_r > 50.0 && p2_r < 51.0 && p2_v > 52.4 && p2_v < 54.0 && p2_v > p2_r + 2.0)) return 3;
    if (!(alex > 7.5 && alex < 8.8)) return 4;
  }

  // 2. Exact 22-deg Hexagonal Ice-Crystal Prism Minimum Deviation (red inside ~21.6 deg, violet outside ~22.4 deg!)
  {
    const double d_red = evalIceHaloMinDeviationDeg(evalIceRefractiveIndex(656.3));
    const double d_vio = evalIceHaloMinDeviationDeg(evalIceRefractiveIndex(435.8));
    std::cout << "[22-deg Ice Halo] Red=" << d_red << " deg < Violet=" << d_vio << " deg\n";
    if (!(d_red > 21.3 && d_red < 21.9 && d_vio > 22.0 && d_vio < 22.8 && d_vio > d_red + 0.4)) return 5;
  }

  // 3. CIE 1931 Spectral Rainbow LUT & Alexander's Dark Band Dip + Drop-Size Supernumerary Scaling!
  {
    AtmoOpticsConfig c_small{};
    c_small.scenario = AtmoOpticsScenario::DoubleRainbowAlpine;
    c_small.drop_diam_mm = 0.35;
    AtmosphericOpticsAurora3DSolver s_small(c_small);

    AtmoOpticsConfig c_big = c_small;
    c_big.drop_diam_mm = 1.85;
    AtmosphericOpticsAurora3DSolver s_big(c_big);

    const auto& lut = s_small.rainbowLutRGBA();
    // Sample primary bow peak near theta=41.8 deg (idx ~ 96) vs Alexander's Dark Band near theta=46.0 deg (idx ~ 138)
    auto lumAt = [&](double th) {
      const int idx = std::clamp(static_cast<int>(((th - 32.0) / 26.0) * 255.0), 0, 255);
      return 0.3 * lut[idx * 4 + 0] + 0.59 * lut[idx * 4 + 1] + 0.11 * lut[idx * 4 + 2];
    };
    auto skyAt = [&](double th) {
      const int idx = std::clamp(static_cast<int>(((th - 32.0) / 26.0) * 255.0), 0, 255);
      return static_cast<double>(lut[idx * 4 + 3]);
    };
    const double l_p1 = lumAt(41.6);
    const double l_alex = lumAt(46.0);
    const double sk_in = skyAt(37.0);
    const double sk_alex = skyAt(46.0);
    std::cout << "[CIE 1931 Rainbow LUT] PrimaryLum=" << l_p1 << " >> AlexLum=" << l_alex
              << " | SkyInside=" << sk_in << " > SkyAlex=" << sk_alex
              << " | SupVis: small=" << s_small.summary().supernumerary_contrast
              << " > big=" << s_big.summary().supernumerary_contrast << "\n";
    if (!s_small.summary().all_finite) return 6;
    if (!(l_p1 > l_alex * 2.5 && sk_in > sk_alex * 1.6)) return 7;
    if (!(s_small.summary().supernumerary_contrast > s_big.summary().supernumerary_contrast * 3.0)) return 8;
  }

  // 4. Magnetospheric Aurora Borealis Kp Geomagnetic Storm Scaling (O(1S) 557.7 nm, O(1D) 630 nm, Hemispheric Power!)
  {
    AtmoOpticsConfig c_quiet{};
    c_quiet.scenario = AtmoOpticsScenario::AuroraFjordStorm;
    c_quiet.kp_index = 2.0;
    AtmosphericOpticsAurora3DSolver s_q(c_quiet);

    AtmoOpticsConfig c_storm = c_quiet;
    c_storm.kp_index = 8.5;
    AtmosphericOpticsAurora3DSolver s_s(c_storm);
    s_s.step(0.05);

    std::cout << "[Aurora Borealis Storm] Kp=2: P=" << s_q.summary().hemispheric_power_gw
              << "GW Oval=" << s_q.summary().oval_latitude_deg << "deg Red630=" << s_q.summary().red_630_kr
              << "kR | Kp=8.5(G" << s_s.summary().noaa_g_scale << "): P=" << s_s.summary().hemispheric_power_gw
              << "GW Oval=" << s_s.summary().oval_latitude_deg << "deg Red630=" << s_s.summary().red_630_kr << "kR\n";
    if (!s_q.summary().all_finite || !s_s.summary().all_finite) return 9;
    if (!(s_s.summary().hemispheric_power_gw > s_q.summary().hemispheric_power_gw * 4.0)) return 10;
    if (!(s_s.summary().oval_latitude_deg < s_q.summary().oval_latitude_deg - 10.0)) return 11;
    if (!(s_s.summary().red_630_kr > s_q.summary().red_630_kr * 15.0 && s_s.summary().noaa_g_scale >= 4)) return 12;
  }

  std::cout << "ALL ATMOSPHERIC OPTICS & AURORA 3D TESTS PASSED!\n";
  return 0;
}
