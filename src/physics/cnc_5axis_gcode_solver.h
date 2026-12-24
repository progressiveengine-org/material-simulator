// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

struct GCodeMove5Axis {
  int g_code = 1;  // 0=rapid, 1=linear, 2=CW arc, 3=CCW arc
  double x = 0.0, y = 0.0, z = 0.0;
  double a_deg = 0.0, b_deg = 0.0;
  double feed_mm_min = 600.0;
  double rpm = 4800.0;
};

struct CncVoxelCell {
  double x = 0.0, y = 0.0, z = 0.0;
  double height = 0.08;
  double temp_k = 293.15;
  double residual_mpa = 0.0;
  bool removed = false;
};

struct CncChipSpark {
  double x = 0.0, y = 0.0, z = 0.0;
  double temp_k = 900.0;
  bool is_spark = false;
};

struct Cnc5AxisConfig {
  int material_idx = 0;       // 0=AISI 4340 Steel, 1=Ti-6Al-4V, 2=Al 6061-T6, 3=Inconel 718
  double spindle_rpm = 4800.0;
  double depth_ap_mm = 2.4;   // Axial depth of cut [mm]
  double feed_mm_min = 640.0;
  double tool_diam_mm = 12.0;
};

struct Cnc5AxisSummary {
  double sim_time_s = 0.0;
  int parsed_moves = 0;
  int active_move_idx = 0;
  double tool_x = 0.0, tool_y = 0.0, tool_z = 0.0;
  double tool_tilt_a_deg = 0.0, tool_tilt_b_deg = 0.0;
  double cutting_force_n = 0.0;
  double shear_zone_temp_k = 300.0;
  double residual_surface_mpa = 0.0;
  double chatter_limit_ap_mm = 3.0;  // Altintas Stability Lobe Diagram critical a_lim!
  bool chatter_detected = false;
  double flank_wear_vb_mm = 0.0;     // Taylor/Usui tool wear VB [mm]
  double taylor_life_min = 60.0;
  double material_removed_pct = 0.0;
  int active_chips_sparks = 0;
};

/// Real 5-Axis ISO G-code CNC Milling Solver:
/// Parses G0/G1/G2/G3 X/Y/Z/A/B/F/S toolpaths, subtracts 3D billet voxels, evaluates Oxley/JC
/// cutting force & shear temperature, computes Altintas Chatter Stability Lobe critical depth,
/// and tracks Taylor/Usui flank wear + glowing helical chips & sparks (phantom cutter only).
class Cnc5AxisGCodeSolver {
 public:
  explicit Cnc5AxisGCodeSolver(const Cnc5AxisConfig& cfg = {});

  void configure(const Cnc5AxisConfig& cfg);
  int loadGCodeProgram(std::string_view gcode_text);
  void loadDefaultImpellerProgram();
  void reset();
  [[nodiscard]] Cnc5AxisSummary step(double dt_s);

  [[nodiscard]] const Cnc5AxisConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CncVoxelCell>& voxels() const noexcept { return vox_; }
  [[nodiscard]] const std::vector<CncChipSpark>& chips() const noexcept { return chips_; }
  [[nodiscard]] const Cnc5AxisSummary& lastSummary() const noexcept { return summary_; }

 private:
  Cnc5AxisConfig cfg_;
  double time_s_ = 0.0;
  std::vector<GCodeMove5Axis> moves_;
  std::vector<CncVoxelCell> vox_;
  std::vector<CncChipSpark> chips_;
  Cnc5AxisSummary summary_{};
};

}  // namespace ms
