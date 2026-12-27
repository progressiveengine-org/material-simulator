#include "physics/sonoluminescence_cavitation_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Rayleigh collapse time tau_R = 0.91468 * R_max * sqrt(rho / P_inf)
  {
    const double tau_s = evalRayleighCollapseTimeSec(45.0e-6, 998.2, 101325.0);
    const double tau_us = tau_s * 1.0e6;
    std::cout << "[Rayleigh Collapse Time] R_max=45um @ 1atm -> tau_R=" << tau_us << " us (expected ~4.08 us)\n";
    if (!(tau_us > 3.95 && tau_us < 4.22)) return 1;
  }

  // 2. Keller-Miksis Single-Bubble Sonoluminescence: violent compression + 10,000+ K plasma flash at 1.38 atm vs gentle 0.90 atm!
  {
    SonoluminescenceConfig c_sbsl{};
    c_sbsl.scenario = CavitationScenario::StarInAJar;
    c_sbsl.gas = CavitationGas::Argon;
    c_sbsl.drive_atm = 1.38;
    c_sbsl.freq_khz = 26.5;
    c_sbsl.r0_um = 4.5;
    SonoluminescenceCavitation3DSolver sim_hi(c_sbsl);

    SonoluminescenceConfig c_low = c_sbsl;
    c_low.drive_atm = 0.90;
    SonoluminescenceCavitation3DSolver sim_lo(c_low);

    std::cout << "[Keller-Miksis SBSL] 1.38atm: Rmax=" << sim_hi.summary().r_max_um
              << "um Rmin=" << sim_hi.summary().r_min_um << "um Ratio=" << sim_hi.summary().compression_ratio
              << "x PeakT=" << sim_hi.summary().peak_temp_k << "K Mach=" << sim_hi.summary().peak_collapse_mach
              << " | 0.90atm: PeakT=" << sim_lo.summary().peak_temp_k << "K\n";
    if (!sim_hi.summary().all_finite || !sim_lo.summary().all_finite) return 2;
    if (!(sim_hi.summary().r_max_um > 22.0 && sim_hi.summary().compression_ratio > 12.0)) return 3;
    if (!(sim_hi.summary().peak_temp_k > 10000.0)) return 4;
    if (!(sim_hi.summary().peak_temp_k > sim_lo.summary().peak_temp_k * 2.5)) return 5;
  }

  // 3. Monatomic Noble Gas (Argon/Xenon gamma=5/3) heats far hotter than diatomic Nitrogen (gamma=7/5)!
  {
    SonoluminescenceConfig c_xe{};
    c_xe.scenario = CavitationScenario::StarInAJar;
    c_xe.gas = CavitationGas::Xenon;
    c_xe.drive_atm = 1.35;
    SonoluminescenceCavitation3DSolver sim_xe(c_xe);

    SonoluminescenceConfig c_n2 = c_xe;
    c_n2.gas = CavitationGas::Nitrogen;
    SonoluminescenceCavitation3DSolver sim_n2(c_n2);

    std::cout << "[Noble Gas Scaling] Xe PeakT=" << sim_xe.summary().peak_temp_k
              << "K vs N2 PeakT=" << sim_n2.summary().peak_temp_k << "K\n";
    if (!sim_xe.summary().all_finite || !sim_n2.summary().all_finite) return 6;
    if (!(sim_xe.summary().peak_temp_k > sim_n2.summary().peak_temp_k * 1.45)) return 7;
  }

  // 4. Plesset-Chapman Asymmetric Micro-Jet (> 100 m/s) & NAB Bronze Propeller Pitting Erosion (> 275 MPa yield)!
  {
    SonoluminescenceConfig c_prop{};
    c_prop.scenario = CavitationScenario::PropellerMicroJet;
    c_prop.drive_atm = 1.40;
    c_prop.standoff_gamma = 0.90;
    SonoluminescenceCavitation3DSolver sim_p(c_prop);

    const double pit0 = sim_p.summary().pit_depth_um;
    const int cnt0 = sim_p.summary().pit_count;
    for (int k = 0; k < 260; ++k) sim_p.step(0.03);

    std::cout << "[Plesset-Chapman Micro-Jet] v_jet=" << sim_p.summary().microjet_vel_ms
              << " m/s P_wh=" << sim_p.summary().water_hammer_mpa
              << " MPa (NAB yield=" << sim_p.summary().bronze_yield_mpa << " MPa) pits="
              << cnt0 << "->" << sim_p.summary().pit_count
              << " depth=" << pit0 << "->" << sim_p.summary().pit_depth_um << " um\n";
    if (!sim_p.summary().all_finite) return 8;
    if (!(sim_p.summary().microjet_vel_ms > 100.0)) return 9;
    if (!(sim_p.summary().water_hammer_mpa > sim_p.summary().bronze_yield_mpa)) return 10;
    if (!(sim_p.summary().pit_count > cnt0 && sim_p.summary().pit_depth_um > pit0)) return 11;
  }

  std::cout << "ALL SONOLUMINESCENCE & CAVITATION 3D TESTS PASSED!\n";
  return 0;
}
