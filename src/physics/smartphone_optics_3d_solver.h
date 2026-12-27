#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SmartphoneOpticsScenario : int {
  Gullwing7PMain = 0,
  Tetraprism5xTele = 1,
  Ultrawide120Retro = 2,
  Periscope90Tele = 3,
  SphericalSingletControl = 4,
};

enum class OpticalMaterialKind : int {
  Air = 0,
  CopZeonex = 1,    // Zeonex E48R crown optical plastic (nd=1.5311, Vd=56.0)
  Okp4Flint = 2,    // Osaka Gas OKP4 high-index flint plastic (nd=1.6355, Vd=23.9)
  Ep5000Flint = 3,  // Extreme-dispersion high-index resin (nd=1.6610, Vd=20.4)
  NBk7Glass = 4,    // Schott N-BK7 optical cover / IR-cut glass (nd=1.5168, Vd=64.2)
  HLakPrism = 5,    // High-index H-LaK / N-LASF9 glass for Tetraprism & hybrid front (nd=1.8503, Vd=32.2)
};

[[nodiscard]] SmartphoneOpticsScenario parseSmartphoneOpticsScenario(std::string_view name) noexcept;
[[nodiscard]] double evalMaterialRefractiveIndex(OpticalMaterialKind mat, double lambda_um) noexcept;
[[nodiscard]] double evalFresnelReflectance(double cos_i, double n1, double n2, bool ar_coated, double lambda_um) noexcept;
[[nodiscard]] std::array<float, 3> spectralWavelengthToRgb(double lambda_nm) noexcept;

struct AsphericSurface {
  double z0_mm = 0.0;          // Vertex position along optical axis (mm)
  double c_inv_mm = 0.0;       // Curvature 1/R (1/mm)
  double conic_k = 0.0;        // Conic constant kappa
  double a4 = 0.0;             // 4th-order even asphere coefficient
  double a6 = 0.0;             // 6th-order even asphere coefficient
  double a8 = 0.0;             // 8th-order even asphere coefficient
  double aperture_r_mm = 2.0;  // Clear semi-aperture radius (mm)
  OpticalMaterialKind mat_after = OpticalMaterialKind::Air;
  bool is_ir_cut = false;
};

struct PrismElementInfo {
  bool active = false;
  bool is_tetraprism = false;  // true = 4-bounce Tetraprism; false = 90-deg right-angle Periscope prism
  OpticalMaterialKind mat = OpticalMaterialKind::HLakPrism;
  double entry_z_mm = 3.90;
  double exit_z_mm = 13.363;
  double half_height_mm = 1.85;
  double half_width_mm = 2.10;
};

struct TracedOpticalRay {
  double wavelength_nm = 587.6;
  std::array<float, 3> rgb{1.0f, 0.9f, 0.2f};
  std::vector<std::array<float, 3>> points_mm;  // (x_trans, y_trans, z_axis) in mm
  double transmittance = 1.0;
  bool is_ghost = false;
  bool reached_sensor = false;
  double sensor_x_mm = 0.0;
  double sensor_y_mm = 0.0;
};

struct SpectralFocusPoint {
  double wavelength_nm = 587.6;
  double best_focus_z_mm = 9.0;
  double rms_um = 1.0;
  double mean_y_mm = 0.0;
};

struct SmartphoneOpticsConfig {
  SmartphoneOpticsScenario scenario = SmartphoneOpticsScenario::Gullwing7PMain;
  double f_number = 1.78;          // Effective aperture f/# (1.4 .. 8.0)
  double field_angle_deg = 0.0;    // Off-axis incident angle (-35 .. +35 deg)
  double focus_shift_mm = 0.0;     // VCM voice-coil barrel focus shift (-0.6 .. +0.6 mm)
  bool ar_coated = true;           // Multi-layer MgF2/TiO2 quarter-wave AR coating vs bare Fresnel
  bool show_ghosts = false;        // Trace secondary stray-light Fresnel ghost reflections
  bool full_spectrum = true;       // 7-wavelength dispersion vs monochromatic 532 nm laser
};

struct SmartphoneOpticsSummary {
  std::string scenario_name;
  std::string material_stack;
  double f_number = 1.78;
  double focal_length_mm = 6.8;
  double total_track_mm = 9.0;
  double sensor_z_mm = 9.0;
  double stop_z_mm = 0.40;
  double stop_radius_mm = 1.75;
  double field_angle_deg = 0.0;
  double focus_shift_mm = 0.0;
  int num_elements = 7;
  int num_surfaces = 16;
  int tir_bounces = 0;
  double rms_spot_um = 0.0;
  double airy_disk_um = 0.0;
  double lca_um = 0.0;
  double tca_um = 0.0;
  double chief_ray_angle_deg = 0.0;
  double mtf50_lpmm = 0.0;
  double transmission_pct = 94.0;
  double ghost_energy_pct = 0.0;
  bool ar_coated = true;
  bool show_ghosts = false;
  int rays_traced = 0;
  int rays_focused = 0;
  double sim_time_s = 0.0;
  bool all_finite = true;
};

class SmartphoneOptics3DSolver {
 public:
  static constexpr int kNumWavelengths = 7;
  static constexpr double kWavelengthsNm[kNumWavelengths] = {
      435.8, 486.1, 532.0, 587.6, 615.0, 656.3, 695.0};

  explicit SmartphoneOptics3DSolver(const SmartphoneOpticsConfig& cfg = {});

  void reset(const SmartphoneOpticsConfig& cfg);
  void updateLiveControls(const SmartphoneOpticsConfig& cfg);
  void step(double dt_s);

  [[nodiscard]] const SmartphoneOpticsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SmartphoneOpticsSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<AsphericSurface>& surfaces() const noexcept { return surfaces_; }
  [[nodiscard]] const PrismElementInfo& prism() const noexcept { return prism_; }
  [[nodiscard]] const std::vector<TracedOpticalRay>& rays() const noexcept { return rays_; }
  [[nodiscard]] const std::vector<SpectralFocusPoint>& spectralFocus() const noexcept { return spectral_focus_; }

  // Helper to evaluate even-aspheric sag z(r) & slope dz/dr (used identically by solver & 3D lens mesh generator!)
  static void evalAsphericSag(const AsphericSurface& s, double r_mm, double& out_z_mm, double& out_dzdr) noexcept;

  // Compact JSON for live UI KPIs and Spot Diagram / Chromatic Focus Shift diagnostic canvas
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string spotDiagramJson() const;

 private:
  void buildPrescription();
  void traceAllRays();

  SmartphoneOpticsConfig cfg_{};
  SmartphoneOpticsSummary summary_{};
  std::vector<AsphericSurface> surfaces_;
  PrismElementInfo prism_{};
  std::vector<TracedOpticalRay> rays_;
  std::vector<SpectralFocusPoint> spectral_focus_;
  double base_f_number_ = 1.78;
  double base_stop_r_mm_ = 1.75;
  double base_stop_z_mm_ = 0.40;
  double base_sensor_z_mm_ = 9.00;
  double base_focal_mm_ = 6.80;
  double sim_time_s_ = 0.0;
};

}  // namespace ms
