#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/galaxy_merger_nbody_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Vera Rubin Flat Dark-Matter Rotation Curve vs Baryonic Keplerian Falloff!
  {
    const double v_dm_18 = evalGalaxyCircularSpeed(1.50, 6.5, 9.5, 1.15, 0.24) * 75.0;
    const double v_kep_18 = evalGalaxyCircularSpeed(1.50, 6.5, 0.0, 1.15, 0.24) * 75.0;
    assert(v_dm_18 > v_kep_18 * 1.25);  // Dark-matter halo dramatically elevates outer disk rotation speed!
    std::cout << "[PASS] Vera Rubin Curve (18 kpc): Dark-Matter v=" << v_dm_18
              << " km/s vs Keplerian v=" << v_kep_18 << " km/s\n";
  }

  // 2. Symplectic Velocity-Verlet Core Energy Conservation across a close grazing pericenter passage!
  {
    GalaxyMergerConfig cfg{};
    cfg.scenario = GalaxyMergerScenario::AntennaeTidalTails;
    cfg.dyn_friction = 0.0;
    GalaxyMergerNBody3DSolver sim(cfg, 0);
    for (int i = 0; i < 120; ++i) sim.step(0.025);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.star_count == 3200);
    assert(s.binary_energy_drift < 0.35);  // Symplectic leapfrog bounded energy error at hard pericenter!
    std::cout << "[PASS] Symplectic Core Conservation: |dE/E|=" << s.binary_energy_drift
              << ", min_sep=" << s.min_separation_kpc << " kpc\n";
  }

  // 3. Toomre Antennae Prograde Encounter sweeps out extensive tidal debris!
  {
    GalaxyMergerConfig cfg{};
    cfg.scenario = GalaxyMergerScenario::AntennaeTidalTails;
    GalaxyMergerNBody3DSolver sim(cfg);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.tidal_tail_extent_kpc > 8.0);
    assert(s.starburst_rate_msun_yr > 2.0);
    std::cout << "[PASS] Toomre Antennae Tidal Tails: 95%-extent=" << s.tidal_tail_extent_kpc
              << " kpc, tidal_stars=" << s.escaped_tidal_stars << ", SFR=" << s.starburst_rate_msun_yr << " Msun/yr\n";
  }

  // 4. All four scenarios remain numerically finite & physically well-posed!
  {
    for (const auto sc : {GalaxyMergerScenario::MilkyWayAndromeda, GalaxyMergerScenario::CartwheelRingGalaxy,
                          GalaxyMergerScenario::VeraRubinDarkMatter}) {
      GalaxyMergerConfig cfg{};
      cfg.scenario = sc;
      GalaxyMergerNBody3DSolver sim(cfg);
      assert(sim.summary().all_finite);
      assert(sim.summary().star_count > 3000);
    }
    std::cout << "[PASS] All Galaxy Merger scenarios (Milkomeda / Cartwheel / Vera Rubin) finite!\n";
  }

  std::cout << "All Gravitational N-Body Colliding Galaxies 3D tests passed!\n";
  return 0;
}
