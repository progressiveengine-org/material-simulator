// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class PowertrainCutawayMode : std::uint8_t {
  GearboxSpurHelical = 0,     // Meshing 5-speed gear pair + ISO 6336 root bending & tooth shear-off!
  CenterDiffTorsen = 1,       // 3D open/Torsen center differential spider gears + split-mu torque bias
  EngineCranktrain4Cyl = 2,   // 4-cylinder firing pistons + conrods + oil starvation seizure!
};

struct PowertrainPart3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double stress_mpa = 0.0;
  double temp_c = 85.0;
  int kind = 0;       // 0=gear_body, 1=gear_tooth, 2=shaft/rod, 3=piston, 4=sheared_tooth_debris
  bool broken = false;
};

struct PowertrainCutawayConfig {
  PowertrainCutawayMode mode = PowertrainCutawayMode::GearboxSpurHelical;
  double torque_nm = 520.0;       // Input torque (50..2400 Nm; clutch dump shock > 1200 Nm!)
  double rpm = 3800.0;            // Shaft/crank speed (600..9000 RPM)
  double oil_health_01 = 1.0;     // 1.0 = fresh synthetic 5W-40, 0.1 = oil starvation seizure!
  int gear_ratio_idx = 2;         // 0=1st(3.6), 1=2nd(2.1), 2=3rd(1.4), 3=4th(1.0)
};

struct PowertrainCutawaySummary {
  double sim_time_s = 0.0;
  double shaft_angle_rad = 0.0;
  double hertz_contact_mpa = 0.0;     // ISO 6336-2 contact pitting stress sigma_H
  double lewis_root_mpa = 0.0;        // ISO 6336-3 tooth root bending stress sigma_F
  double oil_film_um = 4.2;           // Reynolds EHL minimum oil film thickness h_min
  double peak_temp_c = 88.0;          // Bearing / tooth flash temperature
  double safety_factor = 2.5;
  double power_kw = 0.0;
  int sheared_teeth = 0;
  bool bearing_seized = false;
  std::string status = "LUBRICATED / INTACT";
};

[[nodiscard]] PowertrainCutawayMode parsePowertrainCutawayMode(std::string_view name) noexcept;

/// Interactive 3D Automotive Powertrain Cutaway Studio (Gearbox, Center Differential & 4-Cyl Cranktrain).
class PowertrainCutaway3DSolver {
 public:
  explicit PowertrainCutaway3DSolver(const PowertrainCutawayConfig& cfg = {});

  void configure(const PowertrainCutawayConfig& cfg);
  void reset();
  [[nodiscard]] PowertrainCutawaySummary step(double dt_s);
  void triggerClutchDumpShock();

  [[nodiscard]] static double analyticalIso6336LewisMpa(
      double torque_nm, double pitch_r_m, double face_w_m, double module_m, double y_f = 2.42) noexcept;
  [[nodiscard]] static double analyticalHertzGearContactMpa(
      double ft_n, double face_w_m, double rho_eq_m, double e_star_gpa = 115.0) noexcept;

  [[nodiscard]] const PowertrainCutawayConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<PowertrainPart3D>& parts() const noexcept { return parts_; }
  [[nodiscard]] const PowertrainCutawaySummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  PowertrainCutawayConfig cfg_;
  double time_s_ = 0.0;
  double angle_rad_ = 0.0;
  double shock_timer_s_ = 0.0;
  double tooth_dmg_ = 0.0;
  double bearing_temp_c_ = 85.0;
  int sheared_teeth_ = 0;
  std::vector<PowertrainPart3D> parts_;
  PowertrainCutawaySummary summary_{};
};

}  // namespace ms
