// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

struct CncBilletVoxel3D {
  int ix = 0, iz = 0;
  double x = 0.0, z = 0.0;
  double height_m = 0.060;       // Remaining machined height (m)
  double orig_height_m = 0.060;
  double temp_k = 298.0;
  double chatter_ripple_um = 0.0;
};

struct CncChipSpark3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 900.0;
  bool is_spark = false;
};

struct CncVoxelChipConfig {
  int material_idx = 1;           // 0=AISI 4340, 1=Ti-6Al-4V (sparks!), 2=Al 6061-T6, 3=Oak Wood
  int tool_kind = 0;              // 0=5-Axis Phantom Endmill, 1=Helical Drill, 2=Lathe Turning Cutter
  double spindle_rpm = 5400.0;
  double depth_ap_mm = 2.6;
  double feed_mm_min = 680.0;
  bool coolant_on = false;
};

struct CncVoxelChipSummary {
  double sim_time_s = 0.0;
  double tool_x_m = 0.0, tool_y_m = 0.06, tool_z_m = 0.0;
  double tool_tilt_rad = 0.0;
  double cutting_force_n = 0.0;
  double shear_angle_deg = 28.0;       // Merchant / Oxley chip shear plane angle phi
  double chip_temp_k = 300.0;
  double roughness_ra_um = 1.2;        // Theoretical + chatter surface roughness Ra (um)
  double removed_vol_cm3 = 0.0;
  double mrr_cm3_min = 0.0;
  int active_chips = 0;
  int spark_count = 0;
  bool chatter_marks = false;
};

/// True 3D Subtractive Voxel Billet Milling/Turning Studio (Phantom Cutter + Curled Chips & Titanium Sparks).
class CncVoxelChip3DSolver {
 public:
  explicit CncVoxelChip3DSolver(const CncVoxelChipConfig& cfg = {});

  void configure(const CncVoxelChipConfig& cfg);
  void reset();
  void loadCustomGCode(std::string_view gcode_text);
  [[nodiscard]] CncVoxelChipSummary step(double dt_s);

  /// Analytical Merchant / Oxley shear angle phi = 45 - beta/2 + alpha/2 (deg) for V&V 4.0!
  [[nodiscard]] static double analyticalMerchantShearAngleDeg(double friction_deg, double rake_deg) noexcept;
  /// Analytical Brammertz/ISO 4287 surface roughness Ra = f^2 / (32 * r_nose) (um) for V&V 4.0!
  [[nodiscard]] static double analyticalSurfaceRoughnessRaUm(double feed_per_rev_mm, double nose_radius_mm) noexcept;

  [[nodiscard]] const CncVoxelChipConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CncBilletVoxel3D>& voxels() const noexcept { return voxels_; }
  [[nodiscard]] const std::vector<CncChipSpark3D>& chips() const noexcept { return chips_; }
  [[nodiscard]] const CncVoxelChipSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  struct Waypoint { double x, z, depth_m; };
  CncVoxelChipConfig cfg_;
  double time_s_ = 0.0;
  double path_u_ = 0.0;
  std::vector<Waypoint> path_;
  std::vector<CncBilletVoxel3D> voxels_;
  std::vector<CncChipSpark3D> chips_;
  CncVoxelChipSummary summary_{};
};

}  // namespace ms
