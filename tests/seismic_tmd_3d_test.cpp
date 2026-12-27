#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/seismic_tmd_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Exact Den Hartog Optimal Tuned Mass Damper (Taipei-101 660-Ton Pendulum) cuts resonant peak > 55%!
  {
    const auto dh = evalDenHartogOptimum(0.06);
    assert(std::abs(dh[0] - (1.0 / 1.06)) < 1.0e-6);
    assert(dh[1] > 0.14 && dh[1] < 0.16);
    const auto frf_res = evalSeismicFrfMagnitudes(1.0, 0.02, 0.06, dh[0], dh[1]);
    assert(frf_res[0] > 20.0);               // Bare tower hits 25x resonant amplification at g=1!
    assert(frf_res[1] < 0.30 * frf_res[0]);  // Optimal TMD crushes resonant FRF spike by > 70%!

    SeismicTmdConfig cfg{};
    cfg.scenario = SeismicTmdScenario::TmdResonanceDuel;
    cfg.earthquake_pga_g = 0.45;
    cfg.quake_freq_hz = 0.80;  // Right on fundamental 1st-mode resonance f1 = 0.80 Hz!
    cfg.tmd_mass_ratio = 0.06;
    cfg.tmd_tuning_mul = 1.00;
    SeismicTmdSkyscraper3DSolver sim(cfg);
    for (int i = 0; i < 180; ++i) sim.step(1.0 / 30.0);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(s.bare_peak_roof_m > 1.0);
    assert(s.drift_reduction_pct > 55.0);    // Den Hartog TMD slashes resonant roof drift by > 55%!
    assert(s.tmd_peak_stroke_m > 0.8);       // Golden pendulum visibly absorbs momentum!
    std::cout << "[PASS] Optimal TMD Duel: Bare=" << s.bare_peak_roof_m
              << " m vs TMD=" << s.prot_peak_roof_m << " m (-" << s.drift_reduction_pct
              << "%), Pendulum Stroke=" << s.tmd_peak_stroke_m << " m\n";
  }

  // 2. Elastomeric Lead-Rubber Bearing (LRB) Base Isolation slashes structural interstory shear > 80%!
  {
    SeismicTmdConfig cfg{};
    cfg.scenario = SeismicTmdScenario::BaseIsolationLrb;
    cfg.earthquake_pga_g = 0.50;
    cfg.quake_freq_hz = 0.80;
    SeismicTmdSkyscraper3DSolver sim(cfg);
    for (int i = 0; i < 150; ++i) sim.step(1.0 / 30.0);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(s.drift_reduction_pct > 80.0);
    assert(s.prot_max_idr_pct < 0.25 * s.bare_max_idr_pct);
    std::cout << "[PASS] LRB Base Isolation: Bare IDR=" << s.bare_max_idr_pct
              << "% vs Isolated IDR=" << s.prot_max_idr_pct << "% (-" << s.drift_reduction_pct << "%)\n";
  }

  // 3. Detuned TMD (0.55x) performs significantly worse than Den Hartog Optimal TMD!
  {
    SeismicTmdConfig opt_cfg{};
    opt_cfg.scenario = SeismicTmdScenario::TmdResonanceDuel;
    opt_cfg.tmd_tuning_mul = 1.00;
    SeismicTmdSkyscraper3DSolver sim_opt(opt_cfg);

    SeismicTmdConfig det_cfg{};
    det_cfg.scenario = SeismicTmdScenario::DetunedTmdWarning;
    det_cfg.tmd_tuning_mul = 0.55;
    SeismicTmdSkyscraper3DSolver sim_det(det_cfg);

    for (int i = 0; i < 150; ++i) {
      sim_opt.step(1.0 / 30.0);
      sim_det.step(1.0 / 30.0);
    }
    assert(sim_opt.summary().prot_peak_roof_m < 0.65 * sim_det.summary().prot_peak_roof_m);
    std::cout << "[PASS] Detuned TMD check: Optimal=" << sim_opt.summary().prot_peak_roof_m
              << " m << Detuned(0.55x)=" << sim_det.summary().prot_peak_roof_m << " m\n";
  }

  std::cout << "All Seismic TMD & Base Isolation 3D tests passed!\n";
  return 0;
}
