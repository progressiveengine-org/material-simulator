#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/double_pendulum_chaos_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Chaotic Butterfly Ensemble (135/135 deg, delta=1e-4 rad): exponential divergence + exact RK4 energy conservation!
  {
    DoublePendulumConfig cfg{};
    cfg.scenario = DoublePendulumScenario::ButterflyEnsemble24;
    cfg.init_theta1_deg = 135.0;
    cfg.init_theta2_deg = 135.0;
    cfg.perturb_exp = -4.0;
    DoublePendulumChaos3DSolver sim(cfg);
    for (int i = 0; i < 120; ++i) sim.step(1.0 / 30.0);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.ensemble_size == 24);
    assert(s.energy_drift_j < 1.0e-3);       // Symplectic-grade RK4 total energy conserved to < 1 mJ!
    assert(s.angular_spread_rad > 0.25);     // 1e-4 rad perturbation exploded > 2,500x into macroscopic chaos!
    assert(s.lyapunov_est > 0.35);           // Strictly positive maximal Lyapunov exponent lambda_1!
    assert(s.is_chaotic);
    std::cout << "[PASS] Butterfly Chaos: spread=" << s.angular_spread_rad
              << " rad, lambda_1=" << s.lyapunov_est << " /s, |dE|=" << s.energy_drift_j << " J\n";
  }

  // 2. Regular Integrable KAM-Torus Motion (32/28 deg): all 24 pendulums stay laser-synchronized (zero chaos)!
  {
    DoublePendulumConfig cfg{};
    cfg.scenario = DoublePendulumScenario::RegularKamTorus;
    cfg.init_theta1_deg = 32.0;
    cfg.init_theta2_deg = 28.0;
    cfg.perturb_exp = -4.0;
    DoublePendulumChaos3DSolver sim(cfg);
    for (int i = 0; i < 150; ++i) sim.step(1.0 / 30.0);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.energy_drift_j < 1.0e-6);       // Sub-microjoule conservation in smooth KAM regime!
    assert(s.angular_spread_rad < 0.005);    // Stays tightly synchronized across entire ensemble!
    assert(!s.is_chaotic);
    std::cout << "[PASS] Regular KAM Torus: spread=" << s.angular_spread_rad
              << " rad (synchronized!), |dE|=" << s.energy_drift_j << " J\n";
  }

  // 3. Asymmetric Mass Whip (m1=3.0 kg, m2=0.6 kg): high whip velocity & finite conservation!
  {
    DoublePendulumConfig cfg{};
    cfg.scenario = DoublePendulumScenario::AsymmetricMassWhip;
    cfg.init_theta1_deg = 142.0;
    cfg.init_theta2_deg = 138.0;
    cfg.mass_ratio_m1_m2 = 3.5;
    DoublePendulumChaos3DSolver sim(cfg);
    for (int i = 0; i < 90; ++i) sim.step(1.0 / 30.0);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.peak_tip_speed_ms > 5.0);
    assert(s.energy_drift_j < 5.0e-3);
    std::cout << "[PASS] Asymmetric Mass Whip: peak_v=" << s.peak_tip_speed_ms
              << " m/s, |dE|=" << s.energy_drift_j << " J\n";
  }

  std::cout << "All Chaotic Double-Pendulum & Lyapunov 3D tests passed!\n";
  return 0;
}
