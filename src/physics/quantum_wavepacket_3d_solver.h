#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class QuantumScenario : int {
  DoubleSlitInterference = 0, // 2D TDSE Gaussian electron wavepacket diffracting through double slits + phosphor screen!
  BarrierTunneling = 1,       // 2D TDSE quantum barrier tunneling (evanescent decay + reflected/transmitted packets!)
  HydrogenOrbitals3D = 2,     // Exact 3D volumetric raymarched Hydrogen atomic orbitals psi_{nlm}(r,theta,phi)!
  HarmonicCoherent2D = 3,     // 2D Quantum Harmonic Oscillator coherent breathing & vortex superposition state!
};

struct QuantumWavepacketConfig {
  QuantumScenario scenario = QuantumScenario::DoubleSlitInterference;
  double momentum_k0 = 6.5;        // Initial wavepacket wavenumber k0 (3.0 .. 11.0 -> de Broglie lambda = 2pi/k0)
  double barrier_height = 24.0;    // Potential barrier height V0 (6.0 .. 60.0; compared against E = 0.5*k0^2!)
  double slit_separation = 0.36;   // Double-slit center-to-center spacing (0.16 .. 0.52)
  bool which_way_detector = false; // Turn on slit observer -> phase decoherence collapses interference fringes!
  int orbital_preset = 4;          // 0=1s, 1=2p_z, 2=3d_{z^2}, 3=3d_{xz}, 4=4f_{z^3}, 5=4f_{xyz}
  int warmup_steps = 360;          // Initial symplectic TDSE steps so diffraction/tunneling is vivid on frame 0!
};

struct QuantumWavepacketSummary {
  double sim_time = 0.0;
  double total_norm = 1.0;          // Strict unitary probability conservation int |psi|^2 dA (must stay ~1.000!)
  double kinetic_energy = 0.0;      // E_kin = 0.5 * k0^2
  double barrier_v0 = 0.0;
  double transmitted_prob = 0.0;    // Integrated |psi|^2 past barrier/slit plane (0 .. 1)
  double reflected_prob = 0.0;      // Integrated |psi|^2 upstream of barrier (0 .. 1)
  double fringe_visibility = 0.0;   // Michelson interference fringe contrast (I_max - I_min)/(I_max + I_min) on screen!
  double wkb_theory_t = 0.0;        // Analytical WKB/square-barrier transmission coefficient T(E, V0, d)
  int orbital_n = 3;
  int orbital_l = 2;
  int orbital_m = 1;
  bool decoherence_on = false;
  bool all_finite = true;
};

/// Exact analytical square-barrier quantum tunneling transmission probability T(E, V0, width) (hbar=m=1)
[[nodiscard]] double evalExactSquareBarrierTransmission(double energy, double v0, double width);
/// Exact analytical Hydrogen wavefunction psi_{nlm}(x, y, z) (in Bohr radii a_0 = 1)
[[nodiscard]] double evalHydrogenOrbitalPsi(int preset_idx, double x, double y, double z);
[[nodiscard]] QuantumScenario parseQuantumScenario(const std::string& name);
[[nodiscard]] std::string quantumScenarioName(QuantumScenario s);

/// Scene 127 (Tab #83): Pure C++26 2D Symplectic Unitary TDSE Solver (Visscher staggered leapfrog i*dpsi/dt = H*psi)
/// + Which-Way Decoherence Double-Slit Screen + Exact 3D Volumetric Hydrogen Atomic Orbitals!
class QuantumWavepacket3DSolver {
 public:
  static constexpr int kGridW = 128;
  static constexpr int kGridH = 128;

  explicit QuantumWavepacket3DSolver(const QuantumWavepacketConfig& cfg = {});

  void reset(const QuantumWavepacketConfig& cfg);
  void updateLiveControls(const QuantumWavepacketConfig& cfg);
  void relaunchWavepacket();
  void step(double dt_frame);

  [[nodiscard]] const QuantumWavepacketConfig& config() const { return cfg_; }
  [[nodiscard]] const QuantumWavepacketSummary& summary() const { return summary_; }

  // GPU Texture (128x128 GL_RGBA32F): R=|psi|^2 (density), G=Re(psi), B=Im(psi), A=V(x,y)/60 (potential barrier!)
  [[nodiscard]] const std::vector<float>& psiFieldRGBA() const { return psi_rgba_; }
  // Accumulated electron detection intensity along right-hand phosphor screen (kGridH bins)
  [[nodiscard]] const std::vector<float>& detectorScreen() const { return screen_hits_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string detectorPlotJson() const;

 private:
  void buildPotential();
  void initializeWavepacket();
  void advanceTdseStep(double dt);
  void rebuildFieldTextureAndSummary();

  QuantumWavepacketConfig cfg_{};
  QuantumWavepacketSummary summary_{};

  double dx_ = 2.0 / static_cast<double>(kGridW);  // Domain [-1, +1] x [-1, +1]
  std::vector<float> psi_r_;      // Re(psi) at integer time t
  std::vector<float> psi_i_;      // Im(psi) at half-integer time t + dt/2 (Visscher symplectic!)
  std::vector<float> psi_i_prev_; // Im(psi) at t - dt/2 for exact norm = psi_r^2 + psi_i_prev * psi_i!
  std::vector<float> pot_;        // Potential energy V(x, y)
  std::vector<float> damp_;       // Soft complex-absorbing sponge mask near outer edges
  std::vector<float> psi_rgba_;
  std::vector<float> screen_hits_;
  double init_norm_ = 1.0;
};

}  // namespace ms
