#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/metamaterial_cloak_fdtd_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Pendry Transformation-Optics Invisibility Cloak restores forward shadow wave vs Bare PEC Cylinder!
  {
    MetamaterialFdtdConfig bare_cfg{};
    bare_cfg.scenario = MetamaterialFdtdScenario::UncloakedScatter;
    MetamaterialCloakFdtd3DSolver sim_bare(bare_cfg);

    MetamaterialFdtdConfig cloak_cfg{};
    cloak_cfg.scenario = MetamaterialFdtdScenario::InvisibilityCloak;
    MetamaterialCloakFdtd3DSolver sim_cloak(cloak_cfg);

    assert(sim_bare.summary().all_finite && sim_cloak.summary().all_finite);
    assert(sim_cloak.summary().forward_trans_pct > sim_bare.summary().forward_trans_pct * 1.45);
    assert(sim_cloak.summary().rcs_reduction_db < -2.0);
    std::cout << "[PASS] Pendry Invisibility Cloak: Bare shadow=" << sim_bare.summary().forward_trans_pct
              << "% vs Cloaked=" << sim_cloak.summary().forward_trans_pct
              << "% (RCS " << sim_cloak.summary().rcs_reduction_db << " dB)\n";
  }

  // 2. Drude-Lorentz ADE Negative-Index (n = -1) Veselago Flat Superlens focuses a point dipole across a flat slab!
  {
    MetamaterialFdtdConfig cfg{};
    cfg.scenario = MetamaterialFdtdScenario::VeselagoSuperlens;
    cfg.neg_index_n = -1.0;
    MetamaterialCloakFdtd3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.focus_snr > 12.0);   // Blazing sharp negative-refraction image focus on far side!
    assert(s.peak_ez > 0.05);
    std::cout << "[PASS] Veselago n=-1 Superlens: focus SNR=" << s.focus_snr
              << "x, peak |Ez|=" << s.peak_ez << "\n";
  }

  // 3. Joannopoulos 90-deg Photonic-Crystal Bandgap Waveguide guides light sharply around a 90-deg corner!
  {
    MetamaterialFdtdConfig cfg{};
    cfg.scenario = MetamaterialFdtdScenario::PhotonicCrystalBend;
    MetamaterialCloakFdtd3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.pillar_count >= 80);
    assert(s.focus_snr > 15.0);   // Over 15x confinement in the sharp 90-deg bent channel vs blocked bandgap!
    std::cout << "[PASS] Photonic Crystal 90-deg Bend: pillars=" << s.pillar_count
              << ", bend confinement=" << s.focus_snr << "x\n";
  }

  std::cout << "All Metamaterial Cloak, Superlens & Photonic Crystal FDTD 3D tests passed!\n";
  return 0;
}
