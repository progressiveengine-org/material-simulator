#pragma once

#include <array>
#include <complex>
#include <string>
#include <vector>

namespace ms {

enum class QuantumComputingScenario : int {
  RabiOscillation = 0,       // Resonant / detuned Rabi flopping of a transmon qubit (exact Rabi formula!)
  BellStateEntanglement = 1, // H + CNOT -> maximally entangled Bell |Phi+>, concurrence 1, CHSH 2.828
  RamseyInterferometry = 2,  // pi/2 - free precession - pi/2 Ramsey fringes (T2* dephasing envelope)
  GroverSearch2Qubit = 3,    // 2-qubit Grover amplitude amplification -> exact 100% |11> in one iteration
};

struct QuantumComputingConfig {
  QuantumComputingScenario scenario = QuantumComputingScenario::BellStateEntanglement;
  double rabi_freq_mhz = 12.0;   // Drive Rabi frequency Omega / 2pi (MHz) (1.0 .. 40.0)
  double detuning_mhz = 0.0;     // Drive detuning Delta / 2pi from qubit frequency (MHz)
  double t1_us = 120.0;          // Amplitude-damping energy relaxation time T1 (us) (20 .. 400)
  double t2_us = 85.0;           // Total coherence (dephasing) time T2 (us) (10 .. 260, enforced T2 <= 2*T1)
  double drive_phase = 0.0;      // Microwave drive phase (rad)
};

struct BlochVector3D {
  double x = 0.0, y = 0.0, z = 1.0;
  double purity = 1.0;  // |r| (1 = pure state, < 1 = mixed / decohered)
};

struct QuantumComputingSummary {
  double sim_time_us = 0.0;
  double rabi_p1 = 0.0;          // Exact excited-state population P(|1>) of drive qubit
  double rabi_peak_p1 = 0.0;     // Analytic peak population Omega^2/(Omega^2 + Delta^2)
  double generalized_rabi_mhz = 0.0;  // sqrt(Omega^2 + Delta^2)
  double concurrence = 0.0;      // Wootters concurrence C in [0, 1] (1 = maximally entangled Bell)
  double negativity = 0.0;       // Peres-Horodecki PPT negativity (0.5 = max for 2 qubits)
  double entanglement_entropy = 0.0;  // von Neumann entropy S_A of reduced density matrix (bits)
  double chsh_s = 0.0;           // CHSH Bell parameter S (2.0 = classical bound, 2*sqrt(2) = Tsirelson)
  double fidelity = 1.0;         // Fidelity with the target pure state
  double coherence_01 = 0.0;     // |rho_01| coherence magnitude of drive qubit
  double p00 = 1.0, p01 = 0.0, p10 = 0.0, p11 = 0.0;  // Computational basis probabilities
  BlochVector3D qubit_a{}, qubit_b{}, qubit_c{};
  int grover_iterations = 1;
  bool bell_violation = false;
  bool all_finite = true;
};

/// Exact driven two-level Rabi excited-state population P1 = (W^2/(W^2+D^2)) sin^2(sqrt(W^2+D^2) t / 2).
[[nodiscard]] double evalRabiPopulation(double rabi_mhz, double detuning_mhz, double t_us);

/// Exact Wootters concurrence for the 2-qubit density matrix (4x4 row-major, real + imag parts).
[[nodiscard]] double evalConcurrence(
    const std::array<std::complex<double>, 16>& rho);

/// Peres-Horodecki PPT negativity N = (||rho^{T_A}||_1 - 1) / 2 (0.5 = maximally entangled).
[[nodiscard]] double evalNegativity(
    const std::array<std::complex<double>, 16>& rho);

/// Exact CHSH parameter S for the rotation angles maximizing violation of a given rho.
[[nodiscard]] double evalChshParameter(
    const std::array<std::complex<double>, 16>& rho);

[[nodiscard]] QuantumComputingScenario parseQuantumComputingScenario(const std::string& name);
[[nodiscard]] std::string quantumComputingScenarioName(QuantumComputingScenario s);

/// Scene 144 (Tab #100): Pure C++26 Multi-Qubit Bloch Sphere Quantum Computing Lab
/// (Rabi Oscillations, Hadamard/CNOT Bell Entanglement, CHSH Violation & T1/T2 Decoherence)!
class QuantumComputingBloch3DSolver {
 public:
  explicit QuantumComputingBloch3DSolver(const QuantumComputingConfig& cfg = {});

  void reset(const QuantumComputingConfig& cfg, int warmup_frames = -1);
  void updateLiveControls(const QuantumComputingConfig& cfg);
  void applyHadamard(int qubit);
  void applyCnot(int control, int target);
  void applyPiPulse();
  void triggerGateSequence();
  void step(double dt_frame);

  [[nodiscard]] const QuantumComputingConfig& config() const { return cfg_; }
  [[nodiscard]] const QuantumComputingSummary& summary() const { return summary_; }
  [[nodiscard]] const std::array<std::complex<double>, 16>& densityMatrix() const { return rho_; }
  [[nodiscard]] const std::array<double, 3>& historyX() const { return hist_x_; }
  [[nodiscard]] const std::array<double, 3>& historyY() const { return hist_y_; }
  [[nodiscard]] const std::array<double, 3>& historyZ() const { return hist_z_; }
  [[nodiscard]] const std::vector<std::array<float, 3>>& trailA() const { return trail_a_; }
  [[nodiscard]] const std::vector<std::array<float, 3>>& trailB() const { return trail_b_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string rabiPlotJson() const;

 private:
  void applySingleQubitUnitary(int qubit, const std::array<std::complex<double>, 4>& u);
  void applyAmplitudeDamping(int qubit, double p);
  void applyDephasing(int qubit, double gamma);
  void relax(double dt_us);
  void prepareBellPair();
  void prepareGrover();
  void updateMetrics();
  [[nodiscard]] BlochVector3D evalBloch(int qubit) const;

  QuantumComputingConfig cfg_{};
  QuantumComputingSummary summary_{};
  std::array<std::complex<double>, 16> rho_{};
  std::array<double, 3> hist_x_{}, hist_y_{}, hist_z_{};
  std::vector<std::array<float, 3>> trail_a_, trail_b_;
  double omega_rad_us_ = 0.0;
  double detune_rad_us_ = 0.0;
  bool drive_on_ = false;
  bool sequence_fired_ = false;
  double ramsey_tau_us_ = 45.0;   // Free-precession interval between the two pi/2 pulses (us)
  double phase_accum_ = 0.0;
};

}  // namespace ms
