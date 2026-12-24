// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class AutoWorkshopV2Preset : std::uint8_t {
  GearboxClutchDump = 0,  // Multi-stage 3D Gearbox + Diff under clutch-dump shock: pitting, root snap & oil heat
  BrakeDiscGlow850C = 1,  // Ventilated brake rotor decelerating from 250 km/h: 850 C glow, thermal cracks & fade
  EuroNcapCrashRail = 2,  // Frontal 64 km/h crash-box accordion buckling folds + laminated PVB windshield shatter
};

struct AutoWorkshopNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.05, sy = 0.05, sz = 0.05;
  double temp_k = 300.0;
  double stress_mpa = 0.0;
  double damage = 0.0;
  int role = 0;  // 0=rotor/gear/rail, 1=caliper/windshield/pinion, 2=barrier/housing
};

struct AutoWorkshopV2Config {
  AutoWorkshopV2Preset preset = AutoWorkshopV2Preset::BrakeDiscGlow850C;
  double speed_or_torque = 250.0;  // Braking speed [km/h] OR clutch-dump torque [Nm*4] OR crash speed [km/h]
  double mass_or_decel = 1850.0;   // Vehicle mass [kg]
  int material_opt = 0;            // 0=Cast Iron / Steel rail, 1=Carbon-Ceramic / Al 6061 crash rail
};

struct AutoWorkshopV2Summary {
  double sim_time_s = 0.0;
  double peak_temp_c = 25.0;
  double peak_stress_mpa = 0.0;
  double safety_factor = 3.0;
  // Brake Disc
  double friction_mu_eff = 0.42;    // Drops sharply above 650 C (brake fade!)
  double rotor_coning_mm = 0.0;
  bool thermal_cracks = false;
  // Euro NCAP Crash Rail
  double crush_distance_mm = 0.0;
  double peak_decel_g = 0.0;
  int accordion_folds = 0;
  double windshield_damage_pct = 0.0;
  bool failure_or_fade = false;
};

[[nodiscard]] AutoWorkshopV2Preset parseAutoWorkshopV2Preset(std::string_view name) noexcept;

/// Automotive Engineering Workshop 2.0 (Gearbox Clutch-Dump Shock, 850 C Brake Disc & Euro NCAP Crash-Box).
class AutomotiveWorkshopV2Solver {
 public:
  explicit AutomotiveWorkshopV2Solver(const AutoWorkshopV2Config& cfg = {});

  void configure(const AutoWorkshopV2Config& cfg);
  void reset();
  [[nodiscard]] AutoWorkshopV2Summary step(double dt_s);

  [[nodiscard]] const AutoWorkshopV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<AutoWorkshopNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const AutoWorkshopV2Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  AutoWorkshopV2Config cfg_;
  double time_s_ = 0.0;
  std::vector<AutoWorkshopNode3D> nodes_;
  AutoWorkshopV2Summary summary_{};
};

}  // namespace ms
