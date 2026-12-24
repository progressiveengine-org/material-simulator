// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/automotive_studio_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

AutomotiveStudioPreset parseAutomotiveStudioPreset(std::string_view name) noexcept {
  if (name == "engine_block" || name == "EngineBlockCombustion") {
    return AutomotiveStudioPreset::EngineBlockCombustion;
  }
  if (name == "conrod_crank" || name == "ConrodCrankFatigue") {
    return AutomotiveStudioPreset::ConrodCrankFatigue;
  }
  if (name == "control_arm" || name == "SuspensionControlArm") {
    return AutomotiveStudioPreset::SuspensionControlArm;
  }
  return AutomotiveStudioPreset::DiffBevelGearbox;
}

AutomotiveStudioSolver::AutomotiveStudioSolver(const AutomotiveStudioConfig& cfg) : cfg_(cfg) {
  evaluate();
}

void AutomotiveStudioSolver::configure(const AutomotiveStudioConfig& cfg) {
  cfg_ = cfg;
  evaluate();
}

void AutomotiveStudioSolver::evaluate() {
  comps_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;

  const double torque = clampVal(cfg_.torque_or_boost, 40.0, 2400.0);
  const double rpm = clampVal(cfg_.rpm, 500.0, 12000.0);
  const double omega = rpm * (2.0 * kPi / 60.0);
  const double oil = clampVal(cfg_.oil_health, 0.08, 1.0);
  const double t_base = clampVal(cfg_.ambient_coolant_k, 310.0, 430.0);

  if (cfg_.preset == AutomotiveStudioPreset::DiffBevelGearbox) {
    // Inter-axle bevel differential: 20MnCr5 / AISI 4340 case-hardened steel (sigma_lim ~ 1500 MPa Hertz, 680 MPa root)
    const double pitch_r = 0.052;       // m
    const double face_b = 0.024;        // m
    const double mod_m = 0.0042;        // m
    const double Ft = torque / pitch_r; // Tangential tooth load [N]
    const double E_star = 205.0e9 / (2.0 * (1.0 - 0.29 * 0.29));
    const double r_eq = 0.015;
    const double p_hertz_mpa = std::sqrt((Ft * E_star) / (kPi * face_b * r_eq)) * 1.0e-6;
    // ISO 6336-3 Lewis/Y_Fa root bending stress
    const double sigma_root_mpa = (Ft / (face_b * mod_m)) * 2.55 * 1.0e-6;

    // Blok flash temperature rise under oil film degradation
    const double mu_eff = 0.045 + 0.24 * (1.0 - oil) * (1.0 - oil);
    const double v_slide = 0.28 * omega * pitch_r;
    const double dT_flash = 0.62 * mu_eff * (p_hertz_mpa * 1.0e6) * std::sqrt(v_slide * 0.0004) / 14500.0;
    const double t_peak = clampVal(t_base + 18.0 + dT_flash, t_base, 1180.0);

    // Basquin life in operating hours
    const double sf_hertz = 1480.0 / std::max(1.0, p_hertz_mpa);
    const double sf_root = 660.0 / std::max(1.0, sigma_root_mpa);
    const double min_sf = std::min(sf_hertz, sf_root) * (t_peak > 540.0 ? 0.62 : 1.0);
    const double cycles = (min_sf >= 1.25) ? 1.0e9 : clampVal(1.0e7 * std::pow(min_sf, 7.5), 2.0e3, 1.0e9);
    const double hours = cycles / std::max(60.0, rpm * 60.0);

    summary_.peak_von_mises_mpa = std::max(sigma_root_mpa, 0.62 * p_hertz_mpa);
    summary_.hertz_contact_mpa = p_hertz_mpa;
    summary_.peak_temp_k = t_peak;
    summary_.min_safety_factor = min_sf;
    summary_.fatigue_motohours = clampVal(hours, 0.1, 50000.0);
    summary_.power_loss_kw = (Ft * v_slide * mu_eff) * 1.0e-3;
    summary_.scuffing_or_seizure = (t_peak > 535.0);
    summary_.failure_predicted = (min_sf < 1.05 || summary_.scuffing_or_seizure);

    // 4 bevel spider/side gears + differential carrier housing
    const double rad = 0.095;
    for (int i = 0; i < 4; ++i) {
      const double ang = static_cast<double>(i) * (0.5 * kPi);
      AutoComponentNode3D g{};
      g.id = i;
      g.x = rad * std::cos(ang);
      g.y = rad * std::sin(ang);
      g.z = 0.0;
      g.sx = 0.068; g.sy = 0.068; g.sz = 0.036;
      g.stress_mpa = (i % 2 == 0) ? p_hertz_mpa * 0.62 : sigma_root_mpa;
      g.temp_k = t_peak - (i % 2) * 28.0;
      g.safety_factor = min_sf;
      g.critical = summary_.failure_predicted;
      g.role = 1;
      comps_.push_back(g);
    }
    // Central cross-pin & hot contact mesh node
    AutoComponentNode3D pin{};
    pin.id = 4;
    pin.x = 0.0; pin.y = 0.0; pin.z = 0.0;
    pin.sx = 0.028; pin.sy = 0.18; pin.sz = 0.028;
    pin.stress_mpa = sigma_root_mpa * 0.72;
    pin.temp_k = t_base + 35.0;
    pin.safety_factor = min_sf * 1.25;
    pin.role = 0;
    comps_.push_back(pin);
  } else if (cfg_.preset == AutomotiveStudioPreset::EngineBlockCombustion) {
    // 4-cylinder inline engine block (AlSi9Cu3 block + iron liners + M11 10.9 head bolts)
    // Peak cylinder pressure scales from 65 bar (NA) up to 220 bar (heavy turbo/diesel boost)
    const double p_cyl_mpa = clampVal(4.5 + torque * 0.018, 4.5, 24.0);
    const double bore_m = 0.086;
    const double bore_area = 0.25 * kPi * bore_m * bore_m;
    const double f_gas_n = p_cyl_mpa * 1.0e6 * bore_area;  // up to ~140 kN per cylinder!

    // Lame thick-walled cylinder hoop stress in liner (wall thickness 4.5 mm)
    const double sigma_hoop_mpa = p_cyl_mpa * (bore_m / (2.0 * 0.0045)) * 1.15;
    // Piston crown vs liner differential thermal expansion (Al piston CTE 22e-6 vs Iron liner 11.5e-6)
    const double t_piston = clampVal(t_base + 145.0 + (p_cyl_mpa - 6.0) * 14.0 + (1.0 - oil) * 165.0, 420.0, 760.0);
    const double t_liner = clampVal(t_base + 55.0 + (p_cyl_mpa - 6.0) * 5.0, 360.0, 560.0);
    const double cold_clear_um = 58.0;
    const double d_piston_um = bore_m * 1.0e6 * 22.0e-6 * (t_piston - 293.15);
    const double d_liner_um = bore_m * 1.0e6 * 11.5e-6 * (t_liner - 293.15);
    const double hot_clear_um = cold_clear_um - 0.35 * (d_piston_um - d_liner_um);

    // VDI 2230 4x M11 10.9 head bolts around each cylinder (total preload ~ 4 * 58 kN = 232 kN)
    const double bolt_margin = 232000.0 / std::max(1.0, f_gas_n * 1.12);
    const double sf_block = 320.0 / std::max(1.0, sigma_hoop_mpa);
    const double min_sf = std::min(sf_block, bolt_margin);

    summary_.peak_von_mises_mpa = sigma_hoop_mpa;
    summary_.hertz_contact_mpa = p_cyl_mpa * 10.0;
    summary_.peak_temp_k = t_piston;
    summary_.piston_clearance_um = hot_clear_um;
    summary_.head_bolt_margin = bolt_margin;
    summary_.min_safety_factor = min_sf;
    summary_.fatigue_motohours = clampVal(12000.0 * std::pow(std::max(0.2, min_sf), 4.2), 1.0, 60000.0);
    summary_.power_loss_kw = 0.004 * rpm * (1.5 - oil);
    summary_.scuffing_or_seizure = (hot_clear_um < 6.0);
    summary_.failure_predicted = (min_sf < 1.1 || summary_.scuffing_or_seizure);

    // 4 cylinders (firing order 1-3-4-2) with animated pistons + 10 head bolts
    constexpr double kPhases[4] = {0.0, kPi, kPi, 0.0};
    for (int c = 0; c < 4; ++c) {
      const double cx = (static_cast<double>(c) - 1.5) * 0.105;
      const double stroke_y = 0.042 * std::cos(crank_angle_ + kPhases[c]);
      const bool firing = (std::cos(crank_angle_ + kPhases[c]) > 0.72);
      // Cylinder liner sleeve
      AutoComponentNode3D lin{};
      lin.id = c * 2;
      lin.x = cx; lin.y = 0.02; lin.z = 0.0;
      lin.sx = 0.088; lin.sy = 0.14; lin.sz = 0.088;
      lin.stress_mpa = firing ? sigma_hoop_mpa : sigma_hoop_mpa * 0.32;
      lin.temp_k = firing ? t_piston : t_liner;
      lin.safety_factor = sf_block;
      lin.critical = summary_.failure_predicted && firing;
      lin.role = 0;
      comps_.push_back(lin);

      // Reciprocating Al piston inside bore
      AutoComponentNode3D pis{};
      pis.id = c * 2 + 1;
      pis.x = cx; pis.y = stroke_y; pis.z = 0.0;
      pis.sx = 0.074; pis.sy = 0.046; pis.sz = 0.074;
      pis.stress_mpa = firing ? p_cyl_mpa * 12.0 : 25.0;
      pis.temp_k = t_piston;
      pis.safety_factor = (hot_clear_um < 6.0) ? 0.4 : min_sf;
      pis.critical = summary_.scuffing_or_seizure;
      pis.role = 1;
      comps_.push_back(pis);
    }
    // 6 deck head bolts showing VDI 2230 clamp margin
    for (int b = 0; b < 6; ++b) {
      AutoComponentNode3D blt{};
      blt.id = 8 + b;
      blt.x = (static_cast<double>(b % 3) - 1.0) * 0.14;
      blt.y = 0.11;
      blt.z = (b < 3) ? 0.068 : -0.068;
      blt.sx = 0.018; blt.sy = 0.045; blt.sz = 0.018;
      blt.stress_mpa = 780.0 / std::max(0.3, bolt_margin);
      blt.temp_k = t_liner;
      blt.safety_factor = bolt_margin;
      blt.critical = (bolt_margin < 1.15);
      blt.role = 2;
      comps_.push_back(blt);
    }
  } else if (cfg_.preset == AutomotiveStudioPreset::ConrodCrankFatigue) {
    // Forged AISI 4340 I-beam connecting rod: compressive gas buckling vs high-RPM tensile inertia
    const double p_cyl_mpa = clampVal(5.0 + torque * 0.017, 5.0, 23.0);
    const double f_comp_n = p_cyl_mpa * 1.0e6 * (0.25 * kPi * 0.086 * 0.086);
    const double m_recip = 0.52;  // kg (piston + pin + small end)
    const double r_crank = 0.043; // m
    const double f_tens_n = m_recip * r_crank * omega * omega * 1.28;  // Top-dead-center exhaust inertial pull!
    const double area_shank = 1.95e-4;  // m^2 (195 mm^2 forged I-beam cross section)
    const double sigma_comp_mpa = (f_comp_n / area_shank) * 1.0e-6;
    const double sigma_tens_mpa = (f_tens_n / area_shank) * 1.0e-6;
    const double sigma_alt_mpa = 0.5 * (sigma_comp_mpa + sigma_tens_mpa) * 1.35;  // K_t = 1.35 fillet
    // Euler-Johnson shank buckling limit ~ 780 MPa
    const double sf_buckle = 780.0 / std::max(1.0, sigma_comp_mpa);
    const double sf_fat = 480.0 / std::max(1.0, sigma_alt_mpa);
    const double min_sf = std::min(sf_buckle, sf_fat);
    const double t_bearing = clampVal(t_base + 24.0 + (1.0 - oil) * 240.0 + (rpm / 1000.0) * 6.0, t_base, 780.0);

    summary_.peak_von_mises_mpa = std::max(sigma_comp_mpa, sigma_tens_mpa);
    summary_.hertz_contact_mpa = (f_comp_n / (0.048 * 0.022)) * 1.0e-6;
    summary_.peak_temp_k = t_bearing;
    summary_.min_safety_factor = min_sf;
    summary_.fatigue_motohours = clampVal(15000.0 * std::pow(std::max(0.15, sf_fat), 6.5), 0.1, 60000.0);
    summary_.power_loss_kw = 0.0025 * rpm * (1.6 - oil);
    summary_.scuffing_or_seizure = (t_bearing > 495.0);
    summary_.failure_predicted = (min_sf < 1.05 || summary_.scuffing_or_seizure);

    // Big-end journal, I-beam shank (5 segments), and small-end piston pin
    const double sway = 0.025 * std::sin(crank_angle_);
    for (int i = 0; i < 7; ++i) {
      const double u = static_cast<double>(i) / 6.0;
      AutoComponentNode3D seg{};
      seg.id = i;
      seg.x = sway * (1.0 - u);
      seg.y = -0.10 + u * 0.22;
      seg.z = 0.0;
      seg.sx = (i == 0) ? 0.072 : (i == 6 ? 0.044 : 0.026);
      seg.sy = 0.036;
      seg.sz = (i == 0) ? 0.032 : 0.022;
      seg.stress_mpa = (i == 0 || i == 3) ? summary_.peak_von_mises_mpa : summary_.peak_von_mises_mpa * 0.65;
      seg.temp_k = (i == 0) ? t_bearing : t_base + 30.0;
      seg.safety_factor = min_sf;
      seg.critical = summary_.failure_predicted && (i == 0 || i == 3);
      seg.role = (i == 0) ? 2 : 1;
      comps_.push_back(seg);
    }
  } else {
    // Forged Al 6061-T6 Suspension Double-Wishbone Control Arm under 3g braking + 2g cornering + pothole jolt
    const double load_n = torque * 28.0;  // Up to ~67 kN extreme curb strike!
    const double sigma_arm_mpa = (load_n * 0.24) / 2.6e-5 * 1.0e-6;  // Bending + axial in ball-joint boss
    const double sf = 310.0 / std::max(1.0, sigma_arm_mpa);
    summary_.peak_von_mises_mpa = sigma_arm_mpa;
    summary_.hertz_contact_mpa = sigma_arm_mpa * 1.4;
    summary_.peak_temp_k = t_base - 40.0;
    summary_.min_safety_factor = sf;
    summary_.fatigue_motohours = clampVal(8000.0 * std::pow(std::max(0.15, sf), 5.0), 0.2, 40000.0);
    summary_.failure_predicted = (sf < 1.15);

    // A-arm front leg, rear leg, and outer ball-joint knuckle boss
    for (int i = 0; i < 6; ++i) {
      const double u = static_cast<double>(i % 3) / 2.0;
      const double side = (i < 3) ? 1.0 : -1.0;
      AutoComponentNode3D leg{};
      leg.id = i;
      leg.x = -0.14 + u * 0.28;
      leg.y = 0.0;
      leg.z = side * 0.14 * (1.0 - 0.85 * u);
      leg.sx = 0.09; leg.sy = 0.024; leg.sz = 0.032;
      leg.stress_mpa = sigma_arm_mpa * (0.45 + 0.55 * u);
      leg.temp_k = 305.0;
      leg.safety_factor = sf;
      leg.critical = (sf < 1.15 && u > 0.7);
      leg.role = (u > 0.8) ? 2 : 0;
      comps_.push_back(leg);
    }
  }
}

AutomotiveStudioSummary AutomotiveStudioSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.001, 0.05);
  time_s_ += dt;
  const double visual_omega = clampVal(cfg_.rpm / 600.0, 1.5, 14.0);
  crank_angle_ += visual_omega * dt;
  evaluate();
  return summary_;
}

}  // namespace ms
