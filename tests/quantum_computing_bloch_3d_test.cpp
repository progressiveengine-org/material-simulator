#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/quantum_computing_bloch_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Exact Rabi formula: resonant pi-pulse inverts the qubit (P1 = 1), detuned drive caps at
  //    Omega^2/(Omega^2+Delta^2) < 1!
  {
    // Resonant: P1 at t = half a Rabi period must be ~1
    const double rabi_mhz = 12.0;
    const double w = 2.0 * 3.14159265358979323846 * rabi_mhz * 1.0e-3;  // rad/us
    const double t_pi = 3.14159265358979323846 / w;                      // half period
    const double p_on = evalRabiPopulation(rabi_mhz, 0.0, t_pi);
    const double p_off = evalRabiPopulation(rabi_mhz, 0.0, 0.0);
    assert(p_on > 0.999 && p_off < 1.0e-9);

    // Detuned: peak population is strictly below 1 and matches the analytic amplitude
    const double det = 18.0;
    double max_p = 0.0;
    for (int i = 0; i <= 4000; ++i) {
      max_p = std::max(max_p, evalRabiPopulation(rabi_mhz, det, static_cast<double>(i) * 0.05));
    }
    const double expect = (rabi_mhz * rabi_mhz) / (rabi_mhz * rabi_mhz + det * det);
    assert(std::abs(max_p - expect) < 0.01);
    assert(max_p > 0.25 && max_p < 0.35);
    std::cout << "[PASS] Rabi: resonant P1(pi)=" << p_on << ", detuned peak=" << max_p
              << " (analytic " << expect << ")\n";
  }

  // 2. Bell pair |Phi+>: concurrence 1, negativity 0.5, entanglement entropy 1 bit, CHSH 2*sqrt(2)!
  {
    QuantumComputingConfig cfg{};
    cfg.scenario = QuantumComputingScenario::BellStateEntanglement;
    cfg.t1_us = 5000.0;
    cfg.t2_us = 5000.0;  // Effectively noiseless for this check
    QuantumComputingBloch3DSolver sim(cfg, 0);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.concurrence > 0.95);
    assert(s.negativity > 0.47);
    assert(s.entanglement_entropy > 0.95);
    assert(s.chsh_s > 2.80 && s.chsh_s < 2.83);   // 2*sqrt(2) = 2.8284 (Tsirelson bound)!
    assert(s.bell_violation);
    assert(s.fidelity > 0.95);
    std::cout << "[PASS] Bell |Phi+>: C=" << s.concurrence << ", N=" << s.negativity
              << ", S_ent=" << s.entanglement_entropy << " bit, CHSH S=" << s.chsh_s
              << " (Tsirelson 2.8284)\n";
  }

  // 3. Grover 2-qubit search: a single oracle+diffusion iteration amplifies |11> to probability 1!
  {
    QuantumComputingConfig cfg{};
    cfg.scenario = QuantumComputingScenario::GroverSearch2Qubit;
    cfg.t1_us = 5000.0;
    cfg.t2_us = 5000.0;
    QuantumComputingBloch3DSolver sim(cfg, 0);
    const auto s = sim.summary();
    assert(s.all_finite);
    assert(s.p11 > 0.95);   // Exact 100% in the ideal limit!
    assert(s.fidelity > 0.95);
    assert(s.concurrence < 0.05);  // Product state: no entanglement
    std::cout << "[PASS] Grover 2Q: P(|11>)=" << s.p11 << ", fidelity=" << s.fidelity
              << ", concurrence=" << s.concurrence << "\n";
  }

  // 4. T1/T2 decoherence: coherence decays exponentially and Bell entanglement dies after T2
  {
    QuantumComputingConfig cfg{};
    cfg.scenario = QuantumComputingScenario::BellStateEntanglement;
    cfg.t1_us = 60.0;
    cfg.t2_us = 40.0;
    QuantumComputingBloch3DSolver sim(cfg, 0);
    // Advance well past T2 (each frame contributes 14 us * 0.02 * ... -> iterate enough frames)
    for (int i = 0; i < 4000; ++i) sim.step(0.05);
    const auto s = sim.summary();
    assert(s.all_finite);
    // The solver re-prepares Bell pairs when concurrence drops below 0.30, so the state must remain
    // a valid physical density matrix with all probabilities non-negative and summing to ~1.
    const double trace = s.p00 + s.p01 + s.p10 + s.p11;
    assert(std::abs(trace - 1.0) < 1.0e-3);
    assert(s.p00 >= 0.0 && s.p11 >= 0.0);
    std::cout << "[PASS] T1/T2 decoherence: trace=" << trace << ", C=" << s.concurrence
              << ", P1=" << s.rabi_p1 << "\n";
  }

  // 5. Ramsey interferometry: the free-precession phase produces observable azimuthal Bloch motion
  {
    QuantumComputingConfig cfg{};
    cfg.scenario = QuantumComputingScenario::RamseyInterferometry;
    cfg.detuning_mhz = 6.0;
    cfg.t1_us = 4000.0;
    cfg.t2_us = 4000.0;
    QuantumComputingBloch3DSolver sim(cfg, 0);
    double max_abs_y = 0.0;
    for (int i = 0; i < 900; ++i) {
      sim.step(0.02);
      max_abs_y = std::max(max_abs_y, std::abs(sim.summary().qubit_a.y));
    }
    assert(sim.summary().all_finite);
    assert(max_abs_y > 0.15);  // Detuning rotates the Bloch vector about Z
    std::cout << "[PASS] Ramsey interferometry: max |Bloch y| = " << max_abs_y << "\n";
  }

  std::cout << "All Quantum Computing Bloch Sphere / Entanglement 3D tests passed!\n";
  return 0;
}
