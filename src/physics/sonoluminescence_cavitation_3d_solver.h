#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class CavitationScenario : int {
  StarInAJar = 0,       // Single-Bubble Sonoluminescence (SBSL): Keller-Miksis Ar/Xe microbubble in 26.5 kHz quartz flask!
  PropellerMicroJet = 1,// Plesset-Chapman asymmetric collapse near NAB bronze ship propeller blade -> >120 m/s micro-jet pitting!
  PistolShrimpSnap = 2, // Alpheus snapping shrimp cavitation jet: 210 dB shockwave & 4,700 K shrimpoluminescence flash!
  UltrasonicBath = 3,   // 40 kHz multi-bubble acoustic standing-wave cavitation cloud inside quartz reactor!
};

enum class CavitationGas : int {
  Argon = 0,     // Monatomic Ar (gamma = 5/3, iconic 15,000-22,000 K bright blue-white SBSL!)
  Xenon = 1,     // Heavy monatomic Xe (gamma = 5/3, low thermal diffusivity -> ultra-bright 22,000+ K!)
  Nitrogen = 2,  // Diatomic N2 / Air (gamma = 7/5, cooler ~7,000-11,000 K dim violet flash!)
};

struct SonoluminescenceConfig {
  CavitationScenario scenario = CavitationScenario::StarInAJar;
  CavitationGas gas = CavitationGas::Argon;
  double drive_atm = 1.35;       // Acoustic driving pressure amplitude P_a (0.80 .. 1.60 atm)
  double freq_khz = 26.5;        // Ultrasonic resonance frequency f (18.0 .. 50.0 kHz)
  double r0_um = 4.5;            // Ambient equilibrium bubble radius R_0 (2.0 .. 12.0 um)
  double standoff_gamma = 1.15;  // Dimensionless wall standoff gamma_s = d / R_max (0.65 .. 2.40) for PropellerMicroJet
  double water_temp_c = 20.0;    // Liquid water temperature (5.0 .. 60.0 C, modulates vapor pressure & viscosity!)
  double playback_speed = 1.0;   // Slow-motion phase playback rate (0.2 .. 2.5)
};

struct KellerMiksisSample {
  double phase = 0.0;        // Normalized cycle phase [0..1)
  double r_norm = 1.0;       // Instantaneous R(t) / R_0
  double r_um = 4.5;         // Instantaneous R(t) in micrometers
  double rdot_ms = 0.0;      // Wall velocity dR/dt in m/s (negative during violent implosion!)
  double temp_k = 293.15;    // Adiabatic Van der Waals core gas temperature (K)
  double pressure_atm = 1.0; // Core gas pressure (atm)
  double flash_lum = 0.0;    // Normalized picosecond Bremsstrahlung optical flash luminosity [0..1]
  double shock_r = 0.0;      // Expanding acoustic shockwave shell radius (normalized 0..1)
};

struct SonoluminescenceSummary {
  double sim_time = 0.0;
  double cycle_phase = 0.0;
  double current_r_um = 4.5;
  double current_rdot_ms = 0.0;
  double current_temp_k = 293.15;
  double current_flash = 0.0;
  double current_shock_r = 0.0;
  double r_max_um = 45.0;
  double r_min_um = 0.55;
  double compression_ratio = 80.0;   // R_max / R_min
  double peak_temp_k = 16500.0;      // Peak collapse temperature (K)
  double peak_collapse_mach = 2.4;   // |dR/dt|_max / c_liquid
  double rayleigh_time_us = 3.8;     // Exact analytical Rayleigh collapse time 0.915 * R_max * sqrt(rho / P_inf)
  double flash_width_ps = 85.0;      // Estimated picosecond optical pulse FWHM (ps)
  double microjet_vel_ms = 0.0;      // Plesset-Chapman asymmetric liquid micro-jet speed (m/s)
  double water_hammer_mpa = 0.0;     // Peak water-hammer impact stress on bronze blade (MPa)
  double bronze_yield_mpa = 275.0;   // Nickel-Aluminum Bronze (NAB) propeller yield threshold (MPa)
  double pit_depth_um = 0.0;         // Cumulative cavitation erosion pit depth on bronze blade (um)
  int pit_count = 0;                 // Number of plastic micro-jet impact cycles recorded
  double shock_db = 165.0;           // Radiated acoustic pressure level (dB re 1 uPa @ 1 cm)
  bool all_finite = true;
};

/// Exact analytical Rayleigh spherical cavity collapse time tau_R = 0.915 * R_max * sqrt(rho / P_inf) (seconds)
[[nodiscard]] double evalRayleighCollapseTimeSec(double r_max_m, double rho_kgm3, double p_inf_pa);
/// Plesset-Chapman asymmetric micro-jet velocity near a rigid boundary (m/s) and water-hammer pressure (MPa)
[[nodiscard]] double evalPlessetChapmanJetVelocity(double standoff_gamma, double delta_p_pa, double rho_kgm3);
[[nodiscard]] double evalWaterHammerStressMPa(double jet_vel_ms, double rho_l, double c_l, double rho_s, double c_s);
[[nodiscard]] CavitationScenario parseCavitationScenario(const std::string& name);
[[nodiscard]] std::string cavitationScenarioName(CavitationScenario s);
[[nodiscard]] CavitationGas parseCavitationGas(const std::string& name);
[[nodiscard]] std::string cavitationGasName(CavitationGas g);

/// Scene 128 (Tab #84): Pure C++26 Compressible Keller-Miksis Acoustic Cavitation, Single-Bubble Sonoluminescence
/// ("Star in a Jar", 15,000-25,000 K picosecond Bremsstrahlung flash) & Plesset-Chapman Bronze Propeller Micro-Jet Lab!
class SonoluminescenceCavitation3DSolver {
 public:
  static constexpr int kWaveSamples = 256;

  explicit SonoluminescenceCavitation3DSolver(const SonoluminescenceConfig& cfg = {});

  void reset(const SonoluminescenceConfig& cfg);
  void updateLiveControls(const SonoluminescenceConfig& cfg);
  void triggerCollapsePulse();
  void step(double dt_frame);

  [[nodiscard]] const SonoluminescenceConfig& config() const { return cfg_; }
  [[nodiscard]] const SonoluminescenceSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<KellerMiksisSample>& cycleWaveform() const { return waveform_; }
  [[nodiscard]] KellerMiksisSample sampleAtPhase(double phase01) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string waveformPlotJson() const;

 private:
  void integrateAcousticCycle();
  void syncCurrentPhaseState();

  SonoluminescenceConfig cfg_{};
  SonoluminescenceSummary summary_{};
  std::vector<KellerMiksisSample> waveform_;
  double collapse_phase_ = 0.62;  // Phase [0..1) where violent R_min flash occurs!
  double last_phase_ = 0.0;
};

}  // namespace ms
