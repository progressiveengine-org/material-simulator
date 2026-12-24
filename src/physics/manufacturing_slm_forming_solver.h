// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class ManufacturingV2Mode : std::uint8_t {
  SlmLaserKeyhole = 0,       // Metal 3D printing (SLM/LPBF) & laser welding: keyhole, Marangoni, CET, warpage
  SheetDeepDrawFld = 1,      // Sheet metal deep drawing / V-die stamping: Forming Limit Diagram (FLD) & springback
  FiveAxisToolWearChip = 2,  // 5-axis milling chip-breaking + Taylor/Usui tool wear + surface roughness Ra
};

struct SlmVoxelNode3D {
  int ix = 0, iy = 0;
  double x_mm = 0.0, y_mm = 0.0, z_warp_mm = 0.0;
  double temperature_k = 300.0;
  double melt_depth_um = 0.0;
  double residual_stress_mpa = 0.0;
  double porosity_pct = 0.0;
  bool melted = false;
};

struct SheetFldNode3D {
  int ix = 0, iy = 0;
  double x_mm = 0.0, y_mm = 0.0, z_mm = 0.0;
  double eps_major = 0.0;      // Major true surface strain e1
  double eps_minor = 0.0;      // Minor true surface strain e2
  double flc_limit = 0.35;     // Keeler-Brazier FLC limit at eps_minor
  double fld_ratio = 0.0;      // eps_major / flc_limit (>= 1.0 => necking/split)
  double wrinkle_index = 0.0;  // Flange compressive buckling propensity
};

struct ManufacturingV2Config {
  ManufacturingV2Mode mode = ManufacturingV2Mode::SlmLaserKeyhole;
  // SLM / Laser Welding parameters
  double laser_power_w = 285.0;       // [W]
  double scan_speed_mm_s = 950.0;     // [mm/s]
  double spot_radius_um = 45.0;       // Gaussian 1/e^2 beam radius [um]
  double preheat_k = 453.0;           // Build plate preheat [K]
  // Sheet Forming / FLD parameters
  double punch_stroke_mm = 26.0;      // Draw/bend stroke [mm]
  double blank_holder_kn = 48.0;      // Blank-holder clamping force [kN]
  double sheet_thick_mm = 1.2;        // Initial sheet gauge [mm]
  // 5-Axis Milling Tool Wear parameters
  double cutting_speed_m_min = 180.0; // V_c [m/min]
  double feed_mm_tooth = 0.14;        // f_z [mm/tooth]
  double machining_minutes = 28.0;    // Accumulated cut time [min]
};

struct ManufacturingV2Summary {
  double sim_time_s = 0.0;
  // SLM / Laser Keyhole outputs
  double peak_melt_temp_k = 300.0;
  double melt_pool_width_um = 0.0;
  double keyhole_depth_um = 0.0;
  double marangoni_vel_m_s = 0.0;
  double normalized_enthalpy = 0.0;   // dH / h_s (<2 lack-of-fusion, 2-6 conduction, >6 keyhole)
  double cooling_rate_k_s = 0.0;
  double dendrite_spacing_um = 0.0;   // Primary dendrite arm spacing lambda_1
  double porosity_pct = 0.0;
  double peak_residual_stress_mpa = 0.0;
  double cantilever_warpage_mm = 0.0;
  int slm_regime = 1;                 // 0=LackOfFusion, 1=ConductionOptimal, 2=KeyholePorosity
  // Sheet FLD & Springback outputs
  double max_major_strain = 0.0;
  double flc0_limit = 0.0;
  double max_fld_ratio = 0.0;
  double max_wrinkle_index = 0.0;
  double springback_deg = 0.0;
  bool sheet_split = false;
  bool sheet_wrinkled = false;
  // 5-Axis Chip & Tool Wear outputs
  double cutting_force_n = 0.0;
  double tool_temp_k = 300.0;
  double taylor_life_min = 0.0;
  double flank_wear_vb_mm = 0.0;
  double surface_ra_um = 0.0;
  bool chips_broken = false;
  bool tool_worn_out = false;
};

[[nodiscard]] ManufacturingV2Mode parseManufacturingV2Mode(std::string_view name) noexcept;

/// Industrial Manufacturing Physics 2.0:
///   - SLM/LPBF Metal 3D Printing & Keyhole Laser Welding (Rosenthal-Eagar-Tsai, recoil keyhole,
///     Marangoni velocity, G/dT microstructure & dendrite spacing, porosity, Mercelis-Kruth warpage)
///   - Sheet Metal Deep Drawing / V-Die Forming Limit Diagram (Keeler-Brazier FLC, wrinkling, springback)
///   - 5-Axis Milling Chip-Breaking, Taylor Tool Life, Usui Crater/Flank Wear & Surface Roughness Ra
class ManufacturingSlmFormingSolver {
 public:
  explicit ManufacturingSlmFormingSolver(const MaterialSpec& mat, const ManufacturingV2Config& cfg = {});

  void configure(const MaterialSpec& mat, const ManufacturingV2Config& cfg);
  void reset();
  [[nodiscard]] ManufacturingV2Summary step(double dt_s);

  [[nodiscard]] const ManufacturingV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<SlmVoxelNode3D>& slmGrid() const noexcept { return slm_grid_; }
  [[nodiscard]] int slmNx() const noexcept { return slm_nx_; }
  [[nodiscard]] int slmNy() const noexcept { return slm_ny_; }
  [[nodiscard]] double laserXmm() const noexcept { return laser_x_mm_; }
  [[nodiscard]] const std::vector<SheetFldNode3D>& sheetGrid() const noexcept { return sheet_grid_; }
  [[nodiscard]] int sheetNx() const noexcept { return sheet_nx_; }
  [[nodiscard]] int sheetNy() const noexcept { return sheet_ny_; }
  [[nodiscard]] const ManufacturingV2Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluateSlmBed();
  void evaluateSheetDeepDraw();
  void evaluateToolWearAndChips();

  MaterialSpec mat_;
  ManufacturingV2Config cfg_;
  double time_s_ = 0.0;
  double laser_x_mm_ = -1.6;
  int slm_nx_ = 16;
  int slm_ny_ = 10;
  int sheet_nx_ = 12;
  int sheet_ny_ = 12;
  std::vector<SlmVoxelNode3D> slm_grid_;
  std::vector<SheetFldNode3D> sheet_grid_;
  ManufacturingV2Summary summary_{};
};

}  // namespace ms
