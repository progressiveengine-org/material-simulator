// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cnc_5axis_gcode_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

Cnc5AxisGCodeSolver::Cnc5AxisGCodeSolver(const Cnc5AxisConfig& cfg) : cfg_(cfg) {
  loadDefaultImpellerProgram();
  reset();
}

void Cnc5AxisGCodeSolver::configure(const Cnc5AxisConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void Cnc5AxisGCodeSolver::loadDefaultImpellerProgram() {
  static constexpr const char* kDefaultGCode =
      "G0 X-110 Y-60 Z35 A0 B0 S4800 F640\n"
      "G1 X-90 Y-40 Z22 A12 B-8 F640\n"
      "G1 X-30 Y-25 Z16 A22 B-15 F640\n"
      "G2 X40 Y10 Z14 A18 B12 F600\n"
      "G1 X95 Y35 Z18 A-15 B20 F640\n"
      "G3 X35 Y55 Z12 A-24 B10 F580\n"
      "G1 X-45 Y30 Z10 A-10 B-18 F620\n"
      "G1 X-95 Y-10 Z14 A8 B-12 F640\n";
  (void)loadGCodeProgram(kDefaultGCode);
}

int Cnc5AxisGCodeSolver::loadGCodeProgram(std::string_view gcode_text) {
  moves_.clear();
  GCodeMove5Axis cur{};
  cur.feed_mm_min = cfg_.feed_mm_min;
  cur.rpm = cfg_.spindle_rpm;

  std::istringstream iss{std::string(gcode_text)};
  std::string line;
  while (std::getline(iss, line)) {
    bool has_motion = false;
    std::istringstream ls(line);
    std::string tok;
    while (ls >> tok) {
      if (tok.size() < 2) continue;
      if (tok[0] == ';' || tok[0] == '(') break;
      const char code = static_cast<char>(std::toupper(static_cast<unsigned char>(tok[0])));
      double val = 0.0;
      if (std::sscanf(tok.c_str() + 1, "%lf", &val) != 1) continue;
      if (code == 'G') {
        const int g = static_cast<int>(std::round(val));
        if (g >= 0 && g <= 3) { cur.g_code = g; has_motion = true; }
      } else if (code == 'X') { cur.x = val; has_motion = true; }
      else if (code == 'Y') { cur.y = val; has_motion = true; }
      else if (code == 'Z') { cur.z = val; has_motion = true; }
      else if (code == 'A') { cur.a_deg = val; has_motion = true; }
      else if (code == 'B') { cur.b_deg = val; has_motion = true; }
      else if (code == 'F') { cur.feed_mm_min = clampV(val, 50.0, 5000.0); }
      else if (code == 'S') { cur.rpm = clampV(val, 300.0, 28000.0); }
    }
    if (has_motion) moves_.push_back(cur);
  }
  if (moves_.empty()) loadDefaultImpellerProgram();
  return static_cast<int>(moves_.size());
}

void Cnc5AxisGCodeSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  vox_.clear();
  chips_.clear();

  // Build 12 x 8 3D billet voxel heightfield (240 x 160 x 80 mm)
  for (int iz = 0; iz < 8; ++iz) {
    for (int ix = 0; ix < 12; ++ix) {
      const double x = (static_cast<double>(ix) - 5.5) * 0.022;
      const double z = (static_cast<double>(iz) - 3.5) * 0.022;
      vox_.push_back({x, 0.0, z, 0.080, 293.15, 0.0, false});
    }
  }
  (void)step(0.15);
}

Cnc5AxisSummary Cnc5AxisGCodeSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 0.01, 0.15);
  time_s_ += dt;

  // Material properties: kc [MPa], Taylor C [m/min], Taylor n
  const int m = std::clamp(cfg_.material_idx, 0, 3);
  const double kc_mpa = (m == 1) ? 1680.0 : (m == 2 ? 760.0 : (m == 3 ? 2950.0 : 2150.0));
  const double c_tay = (m == 1) ? 75.0 : (m == 2 ? 850.0 : (m == 3 ? 45.0 : 240.0));
  const double n_tay = (m == 1) ? 0.18 : (m == 2 ? 0.38 : (m == 3 ? 0.16 : 0.25));

  const double rpm = clampV(cfg_.spindle_rpm, 400.0, 24000.0);
  const double diam_mm = clampV(cfg_.tool_diam_mm, 4.0, 32.0);
  const double ap_mm = clampV(cfg_.depth_ap_mm, 0.2, 12.0);
  const double vc_m_min = kPi * diam_mm * rpm * 1.0e-3;
  const double fz_mm = clampV(cfg_.feed_mm_min / (4.0 * rpm), 0.02, 0.40);

  // Oxley / Johnson-Cook cutting force F_c = kc * ap * fz * 1.45 & shear zone temperature
  const double fc_n = kc_mpa * ap_mm * fz_mm * 1.45;
  const double t_shear_k = clampV(310.0 + 0.36 * kc_mpa * std::sqrt(vc_m_min / 85.0), 350.0, 1720.0);

  // Altintas Stability Lobe Diagram (SLD) critical chatter depth a_lim(rpm)!
  // Lobes peak near harmonics of spindle natural frequency f_n = 820 Hz (4-flute -> 12,300 / k RPM)
  const double tooth_freq = (rpm * 4.0) / 60.0;
  const double ratio = 820.0 / std::max(10.0, tooth_freq);
  const double lobe_bonus = 1.0 + 1.35 * std::pow(0.5 + 0.5 * std::cos(2.0 * kPi * ratio), 2.0);
  const double a_lim_mm = clampV((2800.0 / kc_mpa) * lobe_bonus, 0.8, 10.5);
  const bool chatter = (ap_mm > a_lim_mm);

  // Taylor tool life T = (C / Vc)^(1/n) & Usui flank wear progression VB [mm]
  const double life_min = clampV(std::pow(c_tay / std::max(5.0, vc_m_min), 1.0 / n_tay), 0.8, 480.0);
  const double vb_mm = clampV(0.04 + (time_s_ / (life_min * 60.0)) * 0.30 * (chatter ? 2.4 : 1.0), 0.02, 0.85);
  const double res_mpa = clampV((t_shear_k - 350.0) * 0.42 + (chatter ? 140.0 : 0.0), 40.0, 680.0);

  // Interpolate 5-axis phantom tool along parsed ISO G-code segments
  const int n_mv = static_cast<int>(moves_.size());
  const double seg_f = std::fmod(time_s_ * 0.55, static_cast<double>(std::max(1, n_mv - 1)));
  const int i0 = std::clamp(static_cast<int>(seg_f), 0, std::max(0, n_mv - 2));
  const int i1 = std::min(n_mv - 1, i0 + 1);
  const double u = seg_f - static_cast<double>(i0);
  const auto& m0 = moves_[static_cast<std::size_t>(i0)];
  const auto& m1 = moves_[static_cast<std::size_t>(i1)];

  const double tx = (m0.x + (m1.x - m0.x) * u) * 0.0012;
  const double tz = (m0.y + (m1.y - m0.y) * u) * 0.0012;
  const double ty = clampV((m0.z + (m1.z - m0.z) * u) * 0.0022, 0.018, 0.078);
  const double ta = m0.a_deg + (m1.a_deg - m0.a_deg) * u;
  const double tb = m0.b_deg + (m1.b_deg - m0.b_deg) * u;

  // Subtract material from 3D billet voxels within phantom cutter sweep radius & deposit HAZ heat!
  const double r_tool = clampV(diam_mm * 0.0018, 0.015, 0.045);
  double removed_vol = 0.0;
  for (auto& v : vox_) {
    const double d = std::hypot(v.x - tx, v.z - tz);
    if (d < r_tool) {
      const double target_h = std::max(0.018, v.height - (ap_mm * 0.0035) * (1.0 - d / r_tool));
      if (target_h < v.height) {
        v.height = target_h;
        v.temp_k = std::max(v.temp_k, t_shear_k * (0.78 + 0.22 * (1.0 - d / r_tool)));
        v.residual_mpa = res_mpa;
        if (v.height < 0.032) v.removed = true;
      }
    } else {
      v.temp_k = std::max(293.15, v.temp_k - 45.0 * dt);
    }
    removed_vol += (0.080 - v.height) / 0.080;
  }

  // Spawn glowing helical chips & pyrophoric sparks from active tool tip
  chips_.clear();
  const int n_chips = chatter ? 32 : 20;
  for (int i = 0; i < n_chips; ++i) {
    const double ph = std::fmod(time_s_ * 3.1 + static_cast<double>(i) * 0.14, 1.0);
    const double ang = static_cast<double>(i) * 0.72 + time_s_ * 8.0;
    const double rad = 0.015 + ph * 0.14;
    const double cy = ty + 0.015 + ph * 0.11 - 0.14 * ph * ph;
    chips_.push_back({tx + rad * std::cos(ang), std::max(0.01, cy), tz + rad * std::sin(ang),
                      t_shear_k * (1.0 - 0.45 * ph), (i % 3 == 0)});
  }

  summary_.sim_time_s = time_s_;
  summary_.parsed_moves = n_mv;
  summary_.active_move_idx = i0;
  summary_.tool_x = tx; summary_.tool_y = ty; summary_.tool_z = tz;
  summary_.tool_tilt_a_deg = ta; summary_.tool_tilt_b_deg = tb;
  summary_.cutting_force_n = fc_n;
  summary_.shear_zone_temp_k = t_shear_k;
  summary_.residual_surface_mpa = res_mpa;
  summary_.chatter_limit_ap_mm = a_lim_mm;
  summary_.chatter_detected = chatter;
  summary_.flank_wear_vb_mm = vb_mm;
  summary_.taylor_life_min = life_min;
  summary_.material_removed_pct = clampV((removed_vol / std::max(1.0, static_cast<double>(vox_.size()))) * 100.0, 0.0, 95.0);
  summary_.active_chips_sparks = n_chips;
  return summary_;
}

}  // namespace ms
