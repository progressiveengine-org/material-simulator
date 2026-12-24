// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SandboxEmitterKind : std::uint8_t {
  None = 0,
  HydraulicPress = 1,
  CannonStrike = 2,
  BlastCharge = 3,
  LaserTorch = 4,
  WaterJet = 5,
  NeodymiumMagnet = 6,
};

struct SandboxObject3D {
  int id = 0;
  std::string kind = "beam";
  std::string material_id = "steel_4340_drivetrain";
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sx = 0.16, sy = 0.08, sz = 0.10;
  double stress_mpa = 0.0;
  double strain_pct = 0.0;
  double temp_k = 293.15;
  double damage = 0.0;
  double safety_factor = 5.0;
  int side_ab = 0;  // 0=shared, 1=A-Side, 2=B-Side (for A/B Split-Screen Material Comparison!)
  bool failed = false;
};

struct VirtualSensorReading {
  double time_s = 0.0;
  double stress_a_mpa = 0.0;
  double stress_b_mpa = 0.0;
  double temp_a_k = 293.15;
  double strain_a_pct = 0.0;
};

struct UnifiedSandboxSummary {
  double sim_time_s = 0.0;
  int object_count = 0;
  int failed_count = 0;
  int sensor_samples = 0;
  double peak_stress_a_mpa = 0.0;
  double peak_stress_b_mpa = 0.0;
  double peak_temp_k = 293.15;
  double min_sf_a = 10.0;
  double min_sf_b = 10.0;
  std::string winner_ab;
};

[[nodiscard]] SandboxEmitterKind parseSandboxEmitterKind(std::string_view name) noexcept;

/// Unified Freeform 3D Multiphysics Sandbox + A/B Side-by-Side Material Comparison + Live Virtual Sensors.
class UnifiedSandboxSensorsSolver {
 public:
  UnifiedSandboxSensorsSolver();

  void loadTemplate(std::string_view template_id);
  void setAbMaterials(std::string_view mat_a, std::string_view mat_b);
  void setEmitter(SandboxEmitterKind emitter, double intensity);
  int addObject(std::string_view kind, std::string_view mat_id, double x, double y, double z);
  void reset();
  [[nodiscard]] UnifiedSandboxSummary step(double dt_s);

  [[nodiscard]] std::string sensorHistoryJson() const;
  [[nodiscard]] std::string exportSceneJson() const;
  [[nodiscard]] std::string exportSensorsCsv() const;

  [[nodiscard]] const std::vector<SandboxObject3D>& objects() const noexcept { return objs_; }
  [[nodiscard]] const std::vector<VirtualSensorReading>& history() const noexcept { return history_; }
  [[nodiscard]] SandboxEmitterKind emitter() const noexcept { return emitter_; }
  [[nodiscard]] const UnifiedSandboxSummary& lastSummary() const noexcept { return summary_; }

 private:
  std::string template_id_ = "ab_material_duel";
  std::string mat_a_ = "steel_4340_drivetrain";
  std::string mat_b_ = "ti_6al_4v";
  SandboxEmitterKind emitter_ = SandboxEmitterKind::HydraulicPress;
  double intensity_ = 1.0;
  double time_s_ = 0.0;
  int next_id_ = 1;
  std::vector<SandboxObject3D> objs_;
  std::vector<VirtualSensorReading> history_;
  UnifiedSandboxSummary summary_{};
};

}  // namespace ms
