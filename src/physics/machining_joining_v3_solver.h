// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class MachiningJoiningMode : std::uint8_t {
  DeepHoleDrilling = 0,  // 3D twist drill carving bore + thrust/torque + helical chip evacuation
  LatheTurningShaft = 1, // Rotating shaft OD turning with continuous glowing chip ribbon & sparks
  SurfaceGrinding = 2,   // Abrasive wheel micron pass + high-temp pyrophoric spark plume
  SolderMeniscus = 3,    // SAC305 reflow wetting: Young-Laplace capillary meniscus + Cu6Sn5 IMC layer
  TigWeldDistortion = 4, // Goldak double-ellipsoid weld pool + residual stress + angular plate warpage
};

struct MachiningNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.015, sy = 0.015, sz = 0.015;
  double temp_k = 293.15;
  double residual_mpa = 0.0;
  int kind = 0;  // 0=workpiece, 1=removed chip/spark, 2=molten solder/weld pool
};

struct MachiningJoiningConfig {
  MachiningJoiningMode mode = MachiningJoiningMode::SolderMeniscus;
  double power_or_speed = 160.0;  // Cutting speed [m/min] OR weld power [W*10] OR solder reflow temp [C]
  double depth_or_angle = 24.0;   // Drill depth [mm] OR solder wetting contact angle [deg]
  int material_idx = 0;           // 0=Steel 4340, 1=Ti-6Al-4V, 2=Al 6061, 3=Cu/SAC305
};

struct MachiningJoiningSummary {
  double sim_time_s = 0.0;
  double cutting_force_n = 0.0;
  double spindle_torque_nm = 0.0;
  double peak_temp_k = 293.15;
  double mrr_cm3_min = 0.0;
  // Solder Young-Laplace
  double contact_angle_deg = 24.0;
  double meniscus_height_mm = 0.0;
  double laplace_pressure_pa = 0.0;
  double imc_thickness_um = 0.0;
  // Weld Goldak & Distortion
  double weld_penetration_mm = 0.0;
  double residual_stress_mpa = 0.0;
  double angular_distortion_deg = 0.0;
  int active_sparks = 0;
};

[[nodiscard]] MachiningJoiningMode parseMachiningJoiningMode(std::string_view name) noexcept;

/// Virtual Machining, Drilling, Turning, Young-Laplace Soldering & Goldak Weld Distortion 3.0.
class MachiningJoiningV3Solver {
 public:
  explicit MachiningJoiningV3Solver(const MachiningJoiningConfig& cfg = {});

  void configure(const MachiningJoiningConfig& cfg);
  void reset();
  [[nodiscard]] MachiningJoiningSummary step(double dt_s);

  [[nodiscard]] const MachiningJoiningConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<MachiningNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const MachiningJoiningSummary& lastSummary() const noexcept { return summary_; }

 private:
  void rebuildScene();

  MachiningJoiningConfig cfg_;
  double time_s_ = 0.0;
  std::vector<MachiningNode3D> nodes_;
  MachiningJoiningSummary summary_{};
};

}  // namespace ms
