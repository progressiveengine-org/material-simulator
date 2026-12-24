// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class AutomotiveStudioPreset : std::uint8_t {
  DiffBevelGearbox = 0,     // 3D bevel differential spider/side gears: ISO 6336 Hertz/bending + scuffing T
  EngineBlockCombustion = 1,// 4-cyl AlSi9Cu3/Iron block: 12 MPa combustion peak + piston thermal clearance + VDI 2230 bolts
  ConrodCrankFatigue = 2,   // Forged 4340 conrod: peak gas buckling + inertial tension + S-N motohours life
  SuspensionControlArm = 3, // Forged Al 6061 wishbone under 3g braking + 2g cornering + pothole impact
};

struct AutoComponentNode3D {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  double stress_mpa = 0.0;
  double temp_k = 350.0;
  double safety_factor = 3.0;
  bool critical = false;
  int role = 0;  // 0=structural body, 1=gear/piston moving, 2=bolt/bearing hot spot
};

struct AutomotiveStudioConfig {
  AutomotiveStudioPreset preset = AutomotiveStudioPreset::DiffBevelGearbox;
  double torque_or_boost = 480.0;     // Input torque [Nm] OR peak cylinder pressure [bar*40]
  double rpm = 4200.0;                // Engine / shaft RPM
  double oil_health = 1.0;            // 1.0 = healthy synthetic oil, 0.1 = oil starvation / scuffing
  double ambient_coolant_k = 363.15;  // Operating oil/coolant baseline [K] (90 C)
};

struct AutomotiveStudioSummary {
  double sim_time_s = 0.0;
  double peak_von_mises_mpa = 0.0;
  double hertz_contact_mpa = 0.0;
  double peak_temp_k = 363.15;
  double min_safety_factor = 10.0;
  double piston_clearance_um = 45.0;   // Hot running piston-to-bore clearance (< 5 um => seizure!)
  double head_bolt_margin = 2.0;       // VDI 2230 gasket clamping margin
  double fatigue_motohours = 10000.0;  // Predicted S-N operating life [hours]
  double power_loss_kw = 0.0;          // Friction/pumping thermal loss [kW]
  bool failure_predicted = false;
  bool scuffing_or_seizure = false;
};

[[nodiscard]] AutomotiveStudioPreset parseAutomotiveStudioPreset(std::string_view name) noexcept;

/// Dedicated Automotive Engineering Studio Solver:
///   - Bevel Differential & Gearbox (ISO 6336 contact/root stress + Blok flash temperature scuffing)
///   - 4-Cylinder Engine Block & Liner (peak combustion pressure, thermal expansion, VDI 2230 head bolts)
///   - Forged Connecting Rod & Crankshaft (combined inertial tension + gas buckling + S-N motohours)
///   - Suspension Double-Wishbone Control Arm (3g braking + 2g cornering + pothole impact)
class AutomotiveStudioSolver {
 public:
  explicit AutomotiveStudioSolver(const AutomotiveStudioConfig& cfg = {});

  void configure(const AutomotiveStudioConfig& cfg);
  [[nodiscard]] AutomotiveStudioSummary step(double dt_s);

  [[nodiscard]] const AutomotiveStudioConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<AutoComponentNode3D>& components() const noexcept { return comps_; }
  [[nodiscard]] const AutomotiveStudioSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] double crankAngleRad() const noexcept { return crank_angle_; }

 private:
  void evaluate();

  AutomotiveStudioConfig cfg_;
  double time_s_ = 0.0;
  double crank_angle_ = 0.0;
  std::vector<AutoComponentNode3D> comps_;
  AutomotiveStudioSummary summary_{};
};

}  // namespace ms
