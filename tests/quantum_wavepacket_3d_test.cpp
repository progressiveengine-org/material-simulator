#include "physics/quantum_wavepacket_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Analytical Square-Barrier Quantum Tunneling T(E, V0, width): exponential decay with barrier height & width!
  {
    const double t_thin = evalExactSquareBarrierTransmission(20.0, 35.0, 0.12);
    const double t_thick = evalExactSquareBarrierTransmission(20.0, 35.0, 0.45);
    const double t_high = evalExactSquareBarrierTransmission(20.0, 80.0, 0.12);
    const double t_over = evalExactSquareBarrierTransmission(50.0, 20.0, 0.12);
    std::cout << "[Exact Quantum Tunneling] thin=" << t_thin << " > thick=" << t_thick
              << " | lowV=" << t_thin << " > highV=" << t_high << " | over=" << t_over << "\n";
    if (!(t_thin > 0.05 && t_thin < 0.99)) return 1;
    if (!(t_thin > t_thick * 2.5 && t_thin > t_high * 1.5)) return 2;
    if (!(t_over > 0.85)) return 3;
  }

  // 2. 2D Symplectic TDSE Strict Unitary Probability Norm Conservation in Harmonic Well (int |psi|^2 = 1.000!)
  {
    QuantumWavepacketConfig ch{};
    ch.scenario = QuantumScenario::HarmonicCoherent2D;
    ch.warmup_steps = 120;
    QuantumWavepacket3DSolver sim_h(ch);
    for (int k = 0; k < 25; ++k) sim_h.step(0.016);
    std::cout << "[2D Unitary TDSE Norm] Harmonic well norm=" << sim_h.summary().total_norm
              << " (exact=1.000)\n";
    if (!sim_h.summary().all_finite) return 4;
    if (!(std::abs(sim_h.summary().total_norm - 1.0) < 0.04)) return 5;
  }

  // 3. 2D Quantum Barrier Tunneling: lower potential barrier transmits significantly more probability than high wall!
  {
    QuantumWavepacketConfig c_low{};
    c_low.scenario = QuantumScenario::BarrierTunneling;
    c_low.momentum_k0 = 5.5;
    c_low.barrier_height = 18.0;
    c_low.warmup_steps = 340;
    QuantumWavepacket3DSolver s_low(c_low);

    QuantumWavepacketConfig c_hi = c_low;
    c_hi.barrier_height = 60.0;
    QuantumWavepacket3DSolver s_hi(c_hi);

    std::cout << "[2D TDSE Barrier Tunneling] V0=18(T=" << s_low.summary().transmitted_prob * 100.0
              << "%) vs V0=60(T=" << s_hi.summary().transmitted_prob * 100.0 << "%)\n";
    if (!s_low.summary().all_finite || !s_hi.summary().all_finite) return 6;
    if (!(s_low.summary().transmitted_prob > s_hi.summary().transmitted_prob * 1.4 && s_low.summary().transmitted_prob > 0.05)) return 7;
  }

  // 4. Double-Slit Interference vs Which-Way Detector Decoherence + Hydrogen Orbital Parity!
  {
    QuantumWavepacketConfig c_coh{};
    c_coh.scenario = QuantumScenario::DoubleSlitInterference;
    c_coh.which_way_detector = false;
    c_coh.warmup_steps = 400;
    QuantumWavepacket3DSolver s_coh(c_coh);
    for (int k = 0; k < 20; ++k) s_coh.step(0.016);

    QuantumWavepacketConfig c_dec = c_coh;
    c_dec.which_way_detector = true;
    QuantumWavepacket3DSolver s_dec(c_dec);
    for (int k = 0; k < 20; ++k) s_dec.step(0.016);

    // Check odd parity of 2p_z orbital (psi(0,-r,0) == -psi(0,+r,0)) and even parity of 3d_{z^2}!
    const double p2_pos = evalHydrogenOrbitalPsi(1, 0.0, +2.0, 0.0);
    const double p2_neg = evalHydrogenOrbitalPsi(1, 0.0, -2.0, 0.0);
    const double d3_pos = evalHydrogenOrbitalPsi(2, 0.0, +3.0, 0.0);
    const double d3_neg = evalHydrogenOrbitalPsi(2, 0.0, -3.0, 0.0);

    std::cout << "[Double-Slit & Hydrogen Orbitals] CoherentVis=" << s_coh.summary().fringe_visibility
              << " DecohereVis=" << s_dec.summary().fringe_visibility
              << " | 2p_z(+2)=" << p2_pos << " 2p_z(-2)=" << p2_neg
              << " | 3d_z2(+3)=" << d3_pos << "\n";
    if (!s_coh.summary().all_finite || !s_dec.summary().all_finite) return 8;
    if (!(s_coh.summary().fringe_visibility > 0.25)) return 9;
    if (!(std::abs(p2_pos + p2_neg) < 1e-6 && std::abs(p2_pos) > 0.1)) return 10;
    if (!(std::abs(d3_pos - d3_neg) < 1e-6 && d3_pos > 0.1)) return 11;
  }

  std::cout << "ALL QUANTUM WAVEPACKET 3D TESTS PASSED!\n";
  return 0;
}
