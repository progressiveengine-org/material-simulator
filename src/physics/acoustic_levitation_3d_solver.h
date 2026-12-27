#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class AcousticScenario : int {
  StandingWaveLevitator = 0,   // Classic two-sided resonant cavity: beads locked in pressure-node planes!
  SingleBeamVortexTrap = 1,    // Marzo-style single-sided phased-array tractor beam (vortex trap below array!)
  BesselVortexSpinner = 2,     // Helical Bessel beam carrying acoustic orbital angular momentum (m = 1)
  HolographicMultiTrap = 3,    // 256-element phase hologram forming several simultaneous traps
};

struct AcousticLevitationConfig {
  AcousticScenario scenario = AcousticScenario::SingleBeamVortexTrap;
  double freq_hz = 40000.0;        // Ultrasonic carrier (typical 40 kHz airborne levitator)
  double pressure_pa = 2500.0;     // Transducer pressure amplitude p0
  double bead_radius_mm = 0.75;    // Expanded polystyrene bead radius
  double bead_density = 1050.0;    // EPS density (kg/m^3)
  double hologram_phase = 0.0;     // Extra global phase offset for the hologram (deg)
  double relief_height = 0.055;    // Visual pressure-relief amplitude
};

struct AcousticBead {
  double x = 0.0;        // Live world x (m, relative to field centre)
  double y = 0.0;        // Live world y (m, height above the array plane)
  double base_x = 0.0;   // Equilibrium trap centre x (m)
  double base_y = 0.0;   // Equilibrium trap centre y (m)
  double phase = 0.0;    // Animation phase (orbit / jitter)
  double orbit_r = 0.0;  // Orbital radius for vortex-driven beads
  double gain = 1.0;     // Per-bead brightness
};

struct AcousticLevitationSummary {
  double sim_time = 0.0;
  double wavelength_mm = 8.575;    // lambda = c / f
  double wavenumber = 732.74;      // k = 2*pi / lambda
  double array_pitch_mm = 4.288;   // Nyquist pitch lambda/2 for full +-90 deg steering
  double spl_db = 159.0;           // SPL = 20*log10(p_rms / 20 uPa)
  double gorkov_depth_j = 0.0;     // Trap depth (Joules) for the current preset
  double max_force_n = 0.0;        // Peak axial acoustic radiation force
  double weight_n = 0.0;           // Bead weight m*g
  double levitation_margin = 0.0;  // max_force / weight (>1 levitates)
  double trap_radius_mm = 0.0;     // First Bessel ring / vortex core radius
  double oam_per_phonon = 0.0;     // Topological charge m carried by the helical beam
  double pressure_max_pa = 0.0;    // Peak reconstructed pressure in the field
  double contrast_db = 0.0;        // Focus contrast: target vs field median (dB)
  double gorkov_min_j = 0.0;       // Reconstructed global Gor'kov minimum
  double gorkov_span_j = 0.0;      // Reconstructed Gor'kov span (crest - trough)
  double trajectory_mm = 0.0;      // Live bead excursion (peak-to-peak) for the current preset
  int trap_count = 0;
  int transducer_count = 256;
  bool levitates = false;
  bool all_finite = true;
};

/// Exact airborne acoustic wavelength lambda = c/f (c = 343 m/s at 20 C)
[[nodiscard]] double evalAcousticWavelengthM(double freq_hz);
/// Exact Gor'kov second-order potential for a rigid sphere in a standing plane wave (Joules)
[[nodiscard]] double evalGorkovStandingWaveJ(double radius_m, double p0_pa, double z_m, double k);
/// Peak axial acoustic radiation force magnitude in a standing plane wave (Newtons)
[[nodiscard]] double evalPeakRadiationForceN(double radius_m, double p0_pa, double k);
/// Radius of the first maximum of the Bessel function J_1 (1.84118378 / k_r)
[[nodiscard]] double evalBesselJ1FirstMaxRadius(double k_r);
[[nodiscard]] AcousticScenario parseAcousticScenario(const std::string& name);
[[nodiscard]] std::string acousticScenarioName(AcousticScenario s);

/// Scene 135 (Tab #91): Pure C++26 3D Ultrasonic Phased-Array Acoustic Levitation,
/// Gor'kov Radiation-Force Trapping, Bessel Vortex OAM & Phase Holography Lab!
class AcousticLevitation3DSolver {
 public:
  static constexpr int kNx = 160;
  static constexpr int kNy = 96;
  static constexpr int kTransducers = 256;  // 16 x 16 grid

  explicit AcousticLevitation3DSolver(const AcousticLevitationConfig& cfg = {});

  void reset(const AcousticLevitationConfig& cfg);
  void updateLiveControls(const AcousticLevitationConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const AcousticLevitationConfig& config() const { return cfg_; }
  [[nodiscard]] const AcousticLevitationSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<AcousticBead>& beads() const { return beads_; }
  // 160x96 GL_RGBA32F: R = |P| normalized, G = Gor'kov U (0..1 trough->crest), B = |F| normalized, A = 1
  [[nodiscard]] const std::vector<float>& fieldTexRGBA() const { return field_rgba_; }
  [[nodiscard]] double fieldWidthM() const { return field_w_; }
  [[nodiscard]] double fieldHeightM() const { return field_h_; }
  // Transducer positions (x, z) on the array plane at y = 0
  [[nodiscard]] const std::vector<std::array<double, 2>>& transducersXZ() const { return trans_xz_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profilePlotJson() const;

 private:
  void computeHologramPhases();
  void rebuildField();
  void rebuildTrapsAndBeads();

  AcousticLevitationConfig cfg_{};
  AcousticLevitationSummary summary_{};
  double field_w_ = 0.128;
  double field_h_ = 0.048;

  std::vector<double> phase_;                    // Per-transducer hologram phase (rad)
  std::vector<std::array<double, 2>> trans_xz_;  // (x, z) of each array element
  std::vector<double> press_amp_;                // |P| per field cell
  std::vector<double> gorkov_;                   // U per field cell
  std::vector<double> force_mag_;                // |F| per field cell
  std::vector<float> field_rgba_;
  std::vector<AcousticBead> beads_;
};

}  // namespace ms
