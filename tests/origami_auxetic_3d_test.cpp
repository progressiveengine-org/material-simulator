#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/origami_auxetic_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Exact rigid-foldable Miura-Ori Space Solar Array: edge invariance < 1e-12 & negative Poisson ratio!
  {
    OrigamiMetamaterialConfig cfg{};
    cfg.scenario = OrigamiMetamaterialScenario::MiuraSolarArray;
    cfg.deploy_01 = 0.65;
    cfg.sector_angle_deg = 60.0;
    cfg.auto_actuate = false;
    OrigamiAuxetic3DSolver sim(cfg);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(s.max_rigid_err < 1.0e-11);
    assert(s.poisson_ratio < -0.25 && s.poisson_ratio > -3.5);
    assert(s.area_ratio > 1.8);
    assert(s.panel_count == 36);
    assert(s.strut_count >= 80);

    // Increasing deployment expands BOTH X and Z simultaneously (auxetic nu < 0)!
    OrigamiMetamaterialConfig cfg2 = cfg;
    cfg2.deploy_01 = 0.90;
    sim.updateLiveControls(cfg2);
    assert(sim.summary().axial_strain_pct > s.axial_strain_pct);
    assert(sim.summary().lateral_strain_pct > s.lateral_strain_pct);
    assert(sim.summary().area_ratio > s.area_ratio);
    std::cout << "[PASS] Miura-Ori rigid error=" << s.max_rigid_err
              << ", nu_xy=" << s.poisson_ratio << ", area_ratio=" << sim.summary().area_ratio << "x\n";
  }

  // 2. Kresling Bistable Twisting Cylinder: two distinct zero-energy wells separated by a positive barrier!
  {
    const int N = 6;
    const double R = 0.78, h0 = 1.05, phi0 = 38.0 * 3.14159265358979323846 / 180.0;
    const double phi1 = 3.14159265358979323846 - 2.0 * 3.14159265358979323846 / N - phi0;
    const double h1 = std::sqrt(h0 * h0 + 4.0 * R * R * (std::pow(std::sin(0.5 * phi0), 2) - std::pow(std::sin(0.5 * phi1), 2)));
    double p0 = 0.0, p1 = 0.0, pm = 0.0;
    const double u_deployed = evalKreslingTierEnergy(h0, N, R, h0, phi0, 18.0, p0);
    const double u_collapsed = evalKreslingTierEnergy(h1, N, R, h0, phi0, 18.0, p1);
    const double u_barrier = evalKreslingTierEnergy(0.5 * (h0 + h1), N, R, h0, phi0, 18.0, pm);
    assert(u_deployed < 1.0e-5);
    assert(u_collapsed < 1.0e-5);
    assert(u_barrier > 10.0 * std::max(u_deployed, u_collapsed) + 1.0e-3);
    assert(p1 > p0 + 0.45);  // Significant chiral twist coupling between deployed & collapsed wells!

    OrigamiMetamaterialConfig cfg{};
    cfg.scenario = OrigamiMetamaterialScenario::KreslingBistable;
    cfg.deploy_01 = 0.52;
    cfg.auto_actuate = false;
    OrigamiAuxetic3DSolver sim(cfg);
    assert(sim.summary().all_finite);
    assert(sim.summary().panel_count == 36);  // 3 tiers * 6 sides * 2 triangles
    assert(sim.summary().strain_energy_mj > 1.0);
    std::cout << "[PASS] Kresling double-well U(h0)=" << u_deployed << ", U(h1)=" << u_collapsed
              << ", U_barrier=" << u_barrier << ", twist=" << sim.summary().twist_angle_deg << " deg\n";
  }

  // 3. Re-entrant Auxetic Bowtie (nu < 0 -> lateral EXPANSION) vs Conventional Honeycomb (nu > 0 -> NECKING)!
  {
    OrigamiMetamaterialConfig cfg{};
    cfg.scenario = OrigamiMetamaterialScenario::HoneycombCompare;
    cfg.deploy_01 = 0.90;  // Strong uniaxial tension!
    cfg.auto_actuate = false;
    OrigamiAuxetic3DSolver sim(cfg);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(s.axial_strain_pct > 15.0);
    assert(s.lateral_strain_pct > 2.0);     // Auxetic EXPANDS laterally under tension!
    assert(s.poisson_ratio < -0.25);        // Strictly negative Poisson's ratio!
    assert(s.poisson_ref_conv > 0.65);      // Conventional honeycomb strictly positive!
    assert(s.strut_count >= 120);
    std::cout << "[PASS] Auxetic vs Honeycomb: eps_y=" << s.axial_strain_pct
              << "%, auxetic eps_x=+" << s.lateral_strain_pct << "% (nu=" << s.poisson_ratio
              << ") vs Conv Honeycomb nu=+" << s.poisson_ref_conv << "\n";
  }

  std::cout << "All Origami & Auxetic Metamaterial 3D tests passed!\n";
  return 0;
}
