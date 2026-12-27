#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class GravitationalWaveScenario : int {
  Gw150914BbhMerger = 0,     // Historic 36 + 29 M_sun Binary Black Hole inspiral, merger & Kerr ringdown!
  Gw170817BnsKilonova = 1,   // 1.48 + 1.26 M_sun Binary Neutron Star ultra-fast chirp & golden r-process kilonova!
  ExtremeMassRatio = 2,      // 68 + 12 M_sun Asymmetric Binary Black Hole deep gravitational funnel!
  LigoQuadrupoleRing = 3,    // LIGO 4-km Laser Interferometer & 24-sphere h_+ / h_x quadrupole tidal ring lab!
};

enum class MergerPhase : int {
  Inspiral = 0,
  Merger = 1,
  Ringdown = 2,
};

struct GravitationalWavesConfig {
  GravitationalWaveScenario scenario = GravitationalWaveScenario::Gw150914BbhMerger;
  double mass1_msun = 36.0;       // Primary compact object mass (1.1 .. 90.0 M_sun)
  double mass2_msun = 29.0;       // Secondary compact object mass (1.1 .. 80.0 M_sun)
  double distance_mpc = 410.0;    // Luminosity distance D_L (20.0 .. 1500.0 Mpc)
  double inclination_deg = 25.0;  // Binary orbital inclination iota (0=face-on circular, 90=edge-on linear h_+)
  double wave_amp_vis = 1.0;      // Visual 3D spacetime curvature ripple amplification (0.2 .. 2.2)
  bool show_ligo_ring = true;     // Overlay 3D LIGO 4-km interferometer arms & quadrupole test-mass ring
};

struct GravitationalWavesSummary {
  double sim_time = 0.0;            // Visualized slow-motion lab clock (0 .. ~8.5 s cycle)
  double chirp_mass_msun = 28.09;   // Exact M_c = (m1*m2)^(3/5) / (m1+m2)^(1/5)
  double total_mass_msun = 65.0;
  double symmetric_eta = 0.247;     // m1*m2 / (m1+m2)^2 (max 0.25)
  double radiated_msun = 3.0;       // Mass converted into pure spacetime curvature E_rad / c^2 (M_sun)
  double remnant_mass_msun = 62.0;  // Final spinning Kerr remnant mass
  double remnant_spin_chi = 0.67;   // Dimensionless Kerr spin a/M
  double sep_rs = 12.0;             // Current orbital separation in units of total Schwarzschild radius R_s
  double orb_phase_rad = 0.0;       // Instantaneous orbital phase Phi(t)
  double gw_freq_hz = 35.0;         // Instantaneous GW frequency f_GW = 2 * f_orb (Hz)
  double merger_freq_hz = 250.0;    // Peak ISCO / QNM merger frequency (Hz)
  double strain_plus = 0.0;         // Instantaneous h_+(t) (dimensionless, ~1e-21!)
  double strain_cross = 0.0;        // Instantaneous h_x(t) (dimensionless, ~1e-21!)
  double peak_strain_h = 1.0e-21;   // Peak merger strain h_peak at D_L
  double ligo_dl_am = 4.0;          // Peak LIGO 4-km arm displacement delta_L in attometers (10^-18 m)
  double peak_lum_w = 3.6e49;       // Peak gravitational-wave luminosity (Watts; > 10^49 W!)
  double kilonova_glow = 0.0;       // 0..1 post-merger r-process kilonova flash (GW170817)
  double vis_amp_env = 0.25;        // Normalized 0..1 current wave envelope for 3D spacetime mesh
  double vis_wave_k = 2.4;          // Visual spatial wavenumber k for outgoing spiral arms
  std::array<double, 2> body1_xz{0.3, 0.0};
  std::array<double, 2> body2_xz{-0.3, 0.0};
  MergerPhase phase = MergerPhase::Inspiral;
  bool all_finite = true;
};

/// Exact chirp mass M_c = (m1*m2)^(3/5) / (m1+m2)^(1/5) in solar masses
[[nodiscard]] double evalChirpMassMsun(double m1, double m2);
/// Exact ISCO gravitational-wave frequency f_ISCO = c^3 / (6^(3/2) * pi * G * M) [Hz]
[[nodiscard]] double evalIscoGwFreqHz(double total_mass_msun);
/// Exact Peters-Mathews quadrupole strain amplitude h_0 = 4*(G*M_c/c^2)^(5/3) * (pi*f/c)^(2/3) / D_L
[[nodiscard]] double evalQuadrupoleStrainH0(double chirp_mass_msun, double gw_freq_hz, double distance_mpc);
[[nodiscard]] GravitationalWaveScenario parseGravitationalWaveScenario(const std::string& name);
[[nodiscard]] std::string gravitationalWaveScenarioName(GravitationalWaveScenario s);

/// Scene 134 (Tab #90): Pure C++26 LIGO Binary Black Hole Inspiral,
/// Peters-Mathews Post-Newtonian Chirp, Kerr Ringdown & 3D Quadrupole Spacetime Strain Lab!
class GravitationalWaves3DSolver {
 public:
  static constexpr int kWaveSamples = 128;

  explicit GravitationalWaves3DSolver(const GravitationalWavesConfig& cfg = {});

  void reset(const GravitationalWavesConfig& cfg);
  void updateLiveControls(const GravitationalWavesConfig& cfg);
  void triggerMergerNow();
  void step(double dt_frame);

  [[nodiscard]] const GravitationalWavesConfig& config() const { return cfg_; }
  [[nodiscard]] const GravitationalWavesSummary& summary() const { return summary_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string chirpPlotJson() const;

 private:
  void recomputeStaticBinaryMetrics();
  void evaluateAtNormalizedTime(double tau);

  GravitationalWavesConfig cfg_{};
  GravitationalWavesSummary summary_{};
  double cycle_t_ = 0.0;        // Normalized visual cycle time in [0 .. 9.0 s]; merger peaks at t_m = 6.2 s!
  std::vector<double> plot_h_;  // Full chirp waveform h_+(t) normalized for sidebar LIGO plot
  std::vector<double> plot_f_;  // Full frequency chirp f_GW(t) normalized
};

}  // namespace ms
