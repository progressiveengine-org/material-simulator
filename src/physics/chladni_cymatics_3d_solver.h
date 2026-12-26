// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 109 (Tab #65): 3D Acoustic Chladni Sand Plate & Cymatics (60 FPS Real-Time) --
// Driven Kirchhoff-Love Flexural Plate Eigenmode Superposition (Smooth Polar/Square Meshes + Beveled Rims)
// Coupled to 40,000 Individual 3D Physical Bouncing Multi-Mineral Quartz Sand Grains (10,000 Hardware-Instanced
// 3D Polyhedral Quartz Crystals + 30,000 Ultra-Fine Silica Micro-Grains) + O(N) Spatial-Hash 3D Dunes!
//
// Governing Physics:
//   - Flexural rigidity D = E*h^3 / (12*(1 - nu^2)), true plate eigenfrequencies f_{m,n}
//   - Complex Lorentzian frequency response H_k(f) for free-edge square, circular Bessel J_m,
//     and violin soundboard plates driven by central electromagnetic voice-coil transducer
//   - 40,000 individual 3D rigid quartz sand grains (x, y, z, vx, vy, vz, rot_x, rot_y):
//       * Faraday/Chladni acceleration threshold Gamma(x,z) = omega^2 * A(x,z) / g > 1
//       * Ballistic 3D hopping above vibrating antinodes + flexural slope-gradient migration -grad(A)
//       * 64x64 O(N) spatial-hash grain pileup forming realistic raised 3D nodal sand ridges & contact-AO!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ChladniPlateKind : std::uint8_t {
  AnodizedAlSquare = 0,  // Matte black-anodized Al 6061 square plate (320x320x1.6 mm) -- highest sand contrast!
  BrassCircular = 1,     // Polished acoustic C260 brass circular disc (D=320 mm) -- Bessel J_m rings & stars!
  SpringSteelSquare = 2, // Blue-tempered spring steel square plate (320x320x1.8 mm) -- crisp high-order labyrinths!
  ViolinSpruceBody = 3,  // Sitka spruce violin soundboard outline -- classic luthier Chladni tap-tuning modes!
};

struct ChladniConfig {
  ChladniPlateKind plate = ChladniPlateKind::AnodizedAlSquare;
  double frequency_hz = 540.0;    // Driving audio tone frequency [120 .. 2200 Hz]
  double drive_accel_g = 3.8;     // Peak transducer acceleration amplitude Gamma [0.5 .. 8.0 g]
  double thickness_mm = 1.6;      // Plate thickness h [0.8 .. 3.5 mm] (shifts all eigenfrequencies linearly!)
  double damping_zeta = 0.024;    // Structural modal damping ratio [0.01 .. 0.08]
  bool show_heatmap = false;      // Overlay live flexural antinode/nodal heatmap on plate
  bool show_air_waves = false;    // Optional translucent 3D standing acoustic air-pressure wave above plate
};

struct ChladniGrain3D {
  float x = 0.0f, y = 1.05f, z = 0.0f;
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float rot_x = 0.0f, rot_y = 0.0f;  // Real 3D crystal orientation (tumbles in mid-air while hopping!)
  float shade = 0.95f;               // Natural per-grain quartz reflectance variation
  float hop_energy = 0.0f;           // Live bounce intensity [0=settled on node, 1=airborne dancing above antinode]
  float dune_height_norm = 0.5f;     // Relative height within local 3D sand dune [0=shaded base, 1=sunlit crest]
  std::uint8_t mineral = 0u;         // 0=ivory quartz (80%), 1=golden amber silica (14%), 2=smoky mica fleck (6%)
  std::uint8_t active = 1u;
  std::uint8_t settled = 0u;
};

struct ChladniMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct ChladniModeInfo {
  int m = 2;
  int n = 0;
  int sym_sign = 1;       // +1 symmetric, -1 antisymmetric
  double freq_hz = 260.0;
  double response = 0.0;  // Live Lorentzian modal weight
};

struct ChladniSummary {
  double sim_time_s = 0.0;
  std::string plate_name = "Black Anodized Al 6061 Square";
  std::string dominant_mode_label = "Mode (3,1)+";
  std::string outcome = "CHLADNI ACOUSTIC PLATE RESONATING -- 40,000 GRAINS LOCKING TO NODES";

  double frequency_hz = 540.0;
  double nearest_eigen_hz = 540.0;
  double resonance_q_gain = 1.0;
  double flexural_rigidity_nm = 25.0;
  double plate_wave_speed_ms = 240.0;
  double peak_plate_disp_mm = 0.0;

  int total_grains = 40000;
  int grains_settled = 0;
  int grains_airborne = 0;
  double nodal_concentration_pct = 0.0;  // % of grains concentrated in low-amplitude nodal zones
  double mean_grain_amp_norm = 0.5;      // Mean plate RMS amplitude under all grains (drops 0.50 -> <0.14 as pattern locks!)
  double max_ridge_height_mm = 0.0;
};

[[nodiscard]] ChladniPlateKind parseChladniPlateKind(std::string_view name) noexcept;

class ChladniCymatics3DSolver {
 public:
  static constexpr int kPlateN = 48;         // 48x48 = 2,304 dynamic Kirchhoff-Love flexural plate nodes
  static constexpr int kHashN = 64;          // 64x64 O(N) spatial-hash grid for 40,000-grain 3D ridge pileup
  static constexpr int kGrainCount = 40000;  // 40,000 physical 3D quartz grains (10k 3D polyhedra + 30k micro-sand)!
  static constexpr double kPlateSpanM = 1.44;// Visual studio plate span (4.5x magnification of 320 mm plate)
  static constexpr double kPlateY = 1.05;    // Plate resting height atop electromagnetic driver coil

  explicit ChladniCymatics3DSolver(const ChladniConfig& cfg = {});

  void configure(const ChladniConfig& cfg, bool scatter_sand = false);
  void setFrequencyHz(double freq_hz);
  void setDriveAccelG(double accel_g);
  void setVisualFlags(bool show_heatmap, bool show_air_waves) noexcept {
    cfg_.show_heatmap = show_heatmap;
    cfg_.show_air_waves = show_air_waves;
  }
  void scatterSand();
  [[nodiscard]] ChladniSummary step(double dt_s);

  // Live 3D meshes: flexing 48x48 Kirchhoff plate + translucent 3D standing acoustic air-pressure wave surface!
  [[nodiscard]] ChladniMeshData buildPlateMesh() const;
  [[nodiscard]] ChladniMeshData buildAcousticAirWaveMesh() const;

  [[nodiscard]] const ChladniConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const ChladniSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<ChladniGrain3D>& grains() const noexcept { return grains_; }
  [[nodiscard]] const std::vector<ChladniModeInfo>& modes() const noexcept { return modes_; }
  [[nodiscard]] bool isInsidePlate(double nx, double nz) const noexcept;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string spectrumJson() const;

 private:
  struct PlateMatProps {
    double young_gpa = 69.0;
    double rho = 2700.0;
    double poisson = 0.33;
    double ref_thick_mm = 1.6;
  };

  [[nodiscard]] PlateMatProps plateMatProps() const noexcept;
  static double violinHalfWidthAtZ(double nz) noexcept;
  double nextRand() noexcept;
  void rebuildModeBank();
  void recomputeStandingWaveField();
  static double besselJ(int m, double x) noexcept;
  double evalModeShape(const ChladniModeInfo& mode, double nx, double nz) const noexcept;
  float sampleWavePhi(double nx, double nz) const noexcept;
  float sampleSandContactAo(double nx, double nz) const noexcept;

  ChladniConfig cfg_{};
  ChladniSummary summary_{};
  std::vector<ChladniModeInfo> modes_;

  // 48x48 standing flexural wave field: signed modal shape phi(x,z), normalized RMS amplitude A(x,z),
  // and precomputed spatial gradient (dA/dx, dA/dz) for fast O(1) per-grain coupling!
  std::vector<float> wave_phi_;
  std::vector<float> wave_amp_;
  std::vector<float> grad_x_;
  std::vector<float> grad_z_;
  std::vector<std::uint8_t> inside_mask_;

  // 12,000 individual 3D physical quartz sand grains + 64x64 spatial-hash pileup counter
  std::vector<ChladniGrain3D> grains_;
  std::vector<std::uint16_t> pile_count_;

  double time_s_ = 0.0;
  double phase_rad_ = 0.0;
  std::uint32_t rng_ = 0xC41AD411u;
};

}  // namespace ms
