// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/powertrain_cutaway_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
double clampV(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
}  // namespace

PowertrainCutawayMode parsePowertrainCutawayMode(std::string_view name) noexcept {
  if (name == "center_diff" || name == "diff" || name == "torsen") return PowertrainCutawayMode::CenterDiffTorsen;
  if (name == "cranktrain" || name == "engine" || name == "4cyl") return PowertrainCutawayMode::EngineCranktrain4Cyl;
  return PowertrainCutawayMode::GearboxSpurHelical;
}

double PowertrainCutaway3DSolver::analyticalIso6336LewisMpa(
    double torque_nm, double pitch_r_m, double face_w_m, double module_m, double y_f) noexcept {
  const double ft_n = std::abs(torque_nm) / std::max(0.005, pitch_r_m);
  return (ft_n / (std::max(0.004, face_w_m) * std::max(0.001, module_m))) * y_f * 1.0e-6;
}

double PowertrainCutaway3DSolver::analyticalHertzGearContactMpa(
    double ft_n, double face_w_m, double rho_eq_m, double e_star_gpa) noexcept {
  const double num = std::max(1.0, ft_n) * (e_star_gpa * 1.0e9);
  const double den = kPi * std::max(0.004, face_w_m) * std::max(0.002, rho_eq_m);
  return std::sqrt(num / den) * 1.0e-6;
}

PowertrainCutaway3DSolver::PowertrainCutaway3DSolver(const PowertrainCutawayConfig& cfg) : cfg_(cfg) {
  reset();
}

void PowertrainCutaway3DSolver::configure(const PowertrainCutawayConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void PowertrainCutaway3DSolver::triggerClutchDumpShock() {
  shock_timer_s_ = 1.2;
}

void PowertrainCutaway3DSolver::reset() {
  time_s_ = 0.0;
  angle_rad_ = 0.0;
  shock_timer_s_ = 0.0;
  tooth_dmg_ = 0.0;
  bearing_temp_c_ = 85.0;
  sheared_teeth_ = 0;
  parts_.clear();
  summary_ = {};
  (void)step(0.016);
}

PowertrainCutawaySummary PowertrainCutaway3DSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 0.002, 0.04);
  time_s_ += dt;
  const double rpm = clampV(cfg_.rpm, 400.0, 9500.0);
  const double oil = clampV(cfg_.oil_health_01, 0.08, 1.0);
  const double shock_mult = (shock_timer_s_ > 0.0) ? 2.4 : 1.0;
  shock_timer_s_ = std::max(0.0, shock_timer_s_ - dt);

  const double tq = clampV(cfg_.torque_nm, 40.0, 2600.0) * shock_mult;
  const double omega = rpm * (2.0 * kPi / 60.0);
  const bool seized = (bearing_temp_c_ > 440.0 && oil < 0.25);
  if (!seized) {
    angle_rad_ += clampV(omega * 0.015, 0.4, 8.0) * dt;  // Visual slow-mo rotation proportional to RPM
  }

  // ISO 6336 Gear Tooth Root Bending & Hertz Contact Pitting + Reynolds EHL Oil Film
  const double module_m = 0.004;   // 4 mm automotive transmission gear module
  const double r1 = 0.040;         // 20-tooth input pinion pitch radius
  const double r2 = 0.072;         // 36-tooth output gear pitch radius
  const double face_w = 0.028;     // 28 mm gear face width
  const double ft_n = tq / r1;
  const double rho_eq = (r1 * r2 * std::sin(20.0 * kPi / 180.0)) / (r1 + r2);

  const double sig_f = analyticalIso6336LewisMpa(tq, r1, face_w, module_m, 2.42);
  const double sig_h = analyticalHertzGearContactMpa(ft_n, face_w, rho_eq, 115.0) / std::sqrt(std::max(0.25, oil));
  const double oil_um = clampV(4.6 * oil * std::pow(rpm / 3000.0, 0.45) / std::pow(tq / 400.0, 0.15), 0.15, 14.0);

  const double heat_in = (1.0 - oil * 0.88) * (tq * omega * 0.00018);
  bearing_temp_c_ = clampV(bearing_temp_c_ + (heat_in - 0.12 * (bearing_temp_c_ - 82.0)) * dt * 18.0, 65.0, 560.0);

  // Carburized AISI 8620 allowable limits: sigma_FP = 680 MPa, sigma_HP = 1580 MPa
  const double sf = std::min(680.0 / std::max(1.0, sig_f), 1580.0 / std::max(1.0, sig_h));
  if (sf < 1.0) {
    tooth_dmg_ = clampV(tooth_dmg_ + (1.05 - sf) * dt * 2.2, 0.0, 1.0);
    if (tooth_dmg_ >= 0.98 && sheared_teeth_ < 3) {
      ++sheared_teeth_;
      tooth_dmg_ = 0.45;
    }
  }

  parts_.clear();
  if (cfg_.mode == PowertrainCutawayMode::GearboxSpurHelical) {
    // Pinion (12 visible teeth) + Driven Gear (18 visible teeth) + twin shafts + sheared tooth falling into oil pan!
    parts_.push_back({-0.095, 0.0, 0.0, 0.095, 0.095, 0.055, 0.0, 0.0, angle_rad_, sig_f * 0.4, bearing_temp_c_, 0, false});
    parts_.push_back({0.095, 0.0, 0.0, 0.145, 0.145, 0.055, 0.0, 0.0, -angle_rad_ * 0.555, sig_f * 0.35, bearing_temp_c_, 0, false});
    for (int i = 0; i < 12; ++i) {
      const double a = angle_rad_ + static_cast<double>(i) * (2.0 * kPi / 12.0);
      const bool sheared = (i < sheared_teeth_);
      const bool meshing = (std::cos(a) > 0.85);
      const double tx = sheared ? (-0.02 + 0.03 * i) : (-0.095 + 0.068 * std::cos(a));
      const double ty = sheared ? (-0.14 - 0.015 * std::sin(time_s_ * 5.0 + i)) : (0.068 * std::sin(a));
      parts_.push_back({tx, ty, 0.0, 0.026, 0.014, 0.052, 0.0, 0.0, a,
                        meshing ? sig_h : sig_f * 0.3, bearing_temp_c_ + (meshing ? 95.0 : 0.0), sheared ? 4 : 1, sheared});
    }
    for (int i = 0; i < 16; ++i) {
      const double a = -angle_rad_ * 0.555 + static_cast<double>(i) * (2.0 * kPi / 16.0);
      const bool meshing = (std::cos(a) < -0.85);
      parts_.push_back({0.095 + 0.094 * std::cos(a), 0.094 * std::sin(a), 0.0, 0.026, 0.014, 0.052, 0.0, 0.0, a,
                        meshing ? sig_h : sig_f * 0.25, bearing_temp_c_ + (meshing ? 80.0 : 0.0), 1, false});
    }
  } else if (cfg_.mode == PowertrainCutawayMode::CenterDiffTorsen) {
    // Rotating differential carrier + 4 spider bevel gears + left/right half-shafts
    parts_.push_back({0.0, 0.0, 0.0, 0.14, 0.14, 0.10, angle_rad_, 0.0, 0.0, sig_f * 0.5, bearing_temp_c_, 0, false});
    for (int s = -1; s <= 1; s += 2) {
      parts_.push_back({s * 0.14, 0.0, 0.0, 0.14, 0.030, 0.030, angle_rad_ * (s < 0 ? 1.3 : 0.7), 0.0, 0.0, sig_f * 0.7, bearing_temp_c_, 2, false});
      parts_.push_back({s * 0.06, 0.0, 0.0, 0.036, 0.068, 0.068, angle_rad_, 0.0, 0.0, sig_h, bearing_temp_c_ + 45.0, 1, false});
      parts_.push_back({0.0, s * 0.062 * std::cos(angle_rad_), s * 0.062 * std::sin(angle_rad_), 0.056, 0.032, 0.056, angle_rad_, 0.0, 0.0, sig_h * 0.9, bearing_temp_c_ + 60.0, 1, false});
    }
  } else {
    // 4-Cylinder Inline Cranktrain (1-3-4-2 firing order) + conrods + journal bearings!
    const double phases[4] = {0.0, kPi, kPi, 0.0};
    for (int c = 0; c < 4; ++c) {
      const double cx = -0.15 + static_cast<double>(c) * 0.10;
      const double th = angle_rad_ * 2.0 + phases[c];
      const double crank_y = 0.035 * std::sin(th);
      const double crank_z = 0.035 * std::cos(th);
      const double pist_y = 0.115 + crank_y;
      const double fire_t = (std::sin(th) > 0.75) ? (bearing_temp_c_ + 220.0) : bearing_temp_c_;
      parts_.push_back({cx, pist_y, 0.0, 0.066, 0.044, 0.066, 0.0, 0.0, 0.0, sig_f * 0.8, fire_t, 3, false});
      parts_.push_back({cx, 0.5 * (pist_y + crank_y), 0.5 * crank_z, 0.018, 0.095, 0.018, -crank_z * 3.0, 0.0, 0.0, sig_f, bearing_temp_c_ + 35.0, 2, false});
      parts_.push_back({cx, crank_y, crank_z, 0.042, 0.042, 0.042, th, 0.0, 0.0, sig_h * 0.65, bearing_temp_c_ + (oil < 0.35 ? 180.0 : 20.0), 0, seized});
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.shaft_angle_rad = angle_rad_;
  summary_.hertz_contact_mpa = sig_h;
  summary_.lewis_root_mpa = sig_f;
  summary_.oil_film_um = oil_um;
  summary_.peak_temp_c = bearing_temp_c_;
  summary_.safety_factor = sf;
  summary_.power_kw = (tq * omega) * 0.001;
  summary_.sheared_teeth = sheared_teeth_;
  summary_.bearing_seized = seized;
  if (seized) summary_.status = "OIL STARVATION BEARING SEIZURE!";
  else if (sheared_teeth_ > 0) summary_.status = "GEAR TOOTH ROOT FRACTURE — SHEARED INTO PAN!";
  else if (sf < 1.2 || oil_um < 0.8) summary_.status = "PITTING / SCUFFING LIMIT WARNING";
  else summary_.status = "EHL FILM INTACT / NOMINAL";
  return summary_;
}

std::string PowertrainCutaway3DSolver::statusJson() const {
  char buf[512];
  std::snprintf(
      buf, sizeof(buf),
      "{\"hertz_contact_mpa\":%.1f,\"lewis_root_mpa\":%.1f,\"oil_film_um\":%.2f,"
      "\"peak_temp_c\":%.1f,\"safety_factor\":%.2f,\"power_kw\":%.1f,"
      "\"sheared_teeth\":%d,\"bearing_seized\":%s,\"status\":\"%s\"}",
      summary_.hertz_contact_mpa, summary_.lewis_root_mpa, summary_.oil_film_um,
      summary_.peak_temp_c, summary_.safety_factor, summary_.power_kw,
      summary_.sheared_teeth, summary_.bearing_seized ? "true" : "false", summary_.status.c_str());
  return buf;
}

}  // namespace ms
