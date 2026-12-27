#include "physics/reaction_diffusion_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Belousov-Zhabotinsky Counter-Rotating Spiral Waves (Self-Sustaining Excitable Media!)
  {
    ReactionDiffusionConfig c{};
    c.scenario = ReactionDiffusionScenario::BzSpiralWaves;
    c.bz_epsilon = 0.022;
    ReactionDiffusion3DSolver s(c);
    for (int i = 0; i < 30; ++i) s.step(0.016);
    const auto& sum = s.summary();
    std::cout << "[BZ Spirals] excited=" << (sum.excited_frac * 100.0) << "% | max_u=" << sum.max_u
              << " | grad=" << sum.grad_energy << " | wl=" << sum.dominant_wl_mm << " mm\n";
    if (!sum.all_finite) return 1;
    if (!(sum.excited_frac > 0.04 && sum.excited_frac < 0.78 && sum.max_u > 0.75)) return 2;
    if (!(sum.grad_energy > 0.015)) return 3;
    if (s.dishTexRGBA().size() != static_cast<std::size_t>(ReactionDiffusion3DSolver::kNx * ReactionDiffusion3DSolver::kNy * 4)) return 4;
  }

  // 2. Belousov-Zhabotinsky Target Pacemaker Concentric Bullseyes
  {
    ReactionDiffusionConfig c{};
    c.scenario = ReactionDiffusionScenario::BzTargetPacemaker;
    ReactionDiffusion3DSolver s(c);
    for (int i = 0; i < 20; ++i) s.step(0.016);
    const auto& sum = s.summary();
    std::cout << "[BZ Pacemaker] excited=" << (sum.excited_frac * 100.0) << "% | grad=" << sum.grad_energy << "\n";
    if (!sum.all_finite || !(sum.excited_frac > 0.03 && sum.grad_energy > 0.010)) return 5;
  }

  // 3. Gray-Scott Turing Coral Labyrinth Morphogenesis (Spontaneous Symmetry Breaking!)
  {
    ReactionDiffusionConfig c{};
    c.scenario = ReactionDiffusionScenario::TuringCoralLabyrinth;
    c.feed_f = 0.037;
    c.kill_k = 0.060;
    ReactionDiffusion3DSolver s(c);
    const auto& sum = s.summary();
    std::cout << "[Turing Coral] excited=" << (sum.excited_frac * 100.0) << "% | var=" << sum.pattern_variance
              << " | grad=" << sum.grad_energy << " | wl=" << sum.dominant_wl_mm << " mm\n";
    if (!sum.all_finite) return 6;
    if (!(sum.pattern_variance > 0.005 && sum.grad_energy > 0.010 && sum.excited_frac > 0.08)) return 7;
  }

  // 4. Gray-Scott Active Mitosis (F=0.029, k=0.062) vs Over-Killed Extinction (F=0.010, k=0.080)!
  {
    ReactionDiffusionConfig c_mit{};
    c_mit.scenario = ReactionDiffusionScenario::TuringCellMitosis;
    c_mit.feed_f = 0.029;
    c_mit.kill_k = 0.062;
    ReactionDiffusion3DSolver s_mit(c_mit);

    ReactionDiffusionConfig c_ext = c_mit;
    c_ext.feed_f = 0.010;
    c_ext.kill_k = 0.080;
    ReactionDiffusion3DSolver s_ext(c_ext);

    std::cout << "[Gray-Scott Mitosis vs Extinct] mitosis=" << (s_mit.summary().excited_frac * 100.0)
              << "% vs extinct=" << (s_ext.summary().excited_frac * 100.0) << "%\n";
    if (!s_mit.summary().all_finite || !s_ext.summary().all_finite) return 8;
    if (!(s_mit.summary().excited_frac > 0.03 && s_ext.summary().excited_frac < 0.005)) return 9;
  }

  std::cout << "ALL BELOUSOV-ZHABOTINSKY & GRAY-SCOTT TURING 3D TESTS PASSED!\n";
  return 0;
}
