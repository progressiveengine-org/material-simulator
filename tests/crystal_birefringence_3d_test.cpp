#include "physics/crystal_birefringence_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Calcite (Iceland Spar) Exact Huygens-Fresnel Poynting Walk-Off Angle (~6.23 deg) vs Isotropic Glass (0.0 deg)!
  {
    const double rho_cal = evalUniaxialWalkoffDeg(1.6584, 1.4864, 45.4);
    const double rho_iso = evalUniaxialWalkoffDeg(1.5200, 1.5200, 45.4);
    std::cout << "[Calcite Birefringence] Walkoff=" << rho_cal << " deg (expected ~6.23) | Isotropic=" << rho_iso << " deg\n";
    if (!(rho_cal > 5.9 && rho_cal < 6.6 && rho_iso == 0.0)) return 1;
  }

  // 2. Exact Malus's Law Orthogonal Polarization Complementarity (I_o + I_e == 1.0 across all analyzer angles!)
  {
    double o0 = 0, e0 = 0, o45 = 0, e45 = 0, o90 = 0, e90 = 0;
    evalMalusOrthogonalSplit(0.0, o0, e0);
    evalMalusOrthogonalSplit(45.0, o45, e45);
    evalMalusOrthogonalSplit(90.0, o90, e90);
    std::cout << "[Malus Law] 0deg=(" << o0 << "," << e0 << ") 45deg=(" << o45 << "," << e45 << ") 90deg=(" << o90 << "," << e90 << ")\n";
    if (!(std::abs(o0 - 1.0) < 1e-6 && std::abs(e0) < 1e-6)) return 2;
    if (!(std::abs(o45 - 0.5) < 1e-6 && std::abs(e45 - 0.5) < 1e-6)) return 3;
    if (!(std::abs(o90) < 1e-6 && std::abs(e90 - 1.0) < 1e-6)) return 4;
  }

  // 3. Photoelastic Brazilian Disk Stress-Optic Scaling + CIE 1931 Michel-Levy Dark-Field LUT!
  {
    CrystalBirefringenceConfig c_lo{};
    c_lo.scenario = CrystalOpticsScenario::PhotoelasticBrazilDisk;
    c_lo.load_kn = 2.0;
    CrystalBirefringence3DSolver s_lo(c_lo);

    CrystalBirefringenceConfig c_hi = c_lo;
    c_hi.load_kn = 6.0;
    CrystalBirefringence3DSolver s_hi(c_hi);

    const auto& lut = s_lo.michelLevyLutRGBA();
    const double dark0 = 0.3 * lut[0] + 0.59 * lut[1] + 0.11 * lut[2];
    const double peak1 = 0.3 * lut[28 * 4 + 0] + 0.59 * lut[28 * 4 + 1] + 0.11 * lut[28 * 4 + 2];
    std::cout << "[Photoelastic Polariscope] 2kN(N=" << s_lo.summary().max_fringe_order
              << ") vs 6kN(N=" << s_hi.summary().max_fringe_order
              << ") | Michel-Levy LUT dark0=" << dark0 << " peak1=" << peak1 << "\n";
    if (!s_lo.summary().all_finite || !s_hi.summary().all_finite) return 5;
    if (!(s_hi.summary().max_fringe_order > s_lo.summary().max_fringe_order * 2.8)) return 6;
    if (!(dark0 < 0.04 && peak1 > 0.65)) return 7;
  }

  // 4. Tolkowsky Ideal-Cut Diamond Dispersion, TIR Angle (< 25 deg) & Brilliance vs Leaky Shallow Cut!
  {
    CrystalBirefringenceConfig c_ideal{};
    c_ideal.scenario = CrystalOpticsScenario::DiamondSpectralFire;
    c_ideal.pavilion_deg = 40.75;
    CrystalBirefringence3DSolver s_ideal(c_ideal);

    CrystalBirefringenceConfig c_shallow = c_ideal;
    c_shallow.pavilion_deg = 31.0;
    CrystalBirefringence3DSolver s_shallow(c_shallow);

    std::cout << "[Diamond Fire] n_D=" << s_ideal.summary().diamond_n_589
              << " disp=" << s_ideal.summary().diamond_dispersion
              << " TIR=" << s_ideal.summary().diamond_tir_deg
              << " deg | IdealBrill=" << s_ideal.summary().diamond_brilliance
              << " > ShallowBrill=" << s_shallow.summary().diamond_brilliance << "\n";
    if (!s_ideal.summary().all_finite) return 8;
    if (!(s_ideal.summary().diamond_dispersion > 0.038 && s_ideal.summary().diamond_tir_deg < 25.0)) return 9;
    if (!(s_ideal.summary().diamond_brilliance > 0.85 && s_shallow.summary().diamond_brilliance < 0.45)) return 10;
  }

  std::cout << "ALL CRYSTAL BIREFRINGENCE & DIAMOND FIRE 3D TESTS PASSED!\n";
  return 0;
}
