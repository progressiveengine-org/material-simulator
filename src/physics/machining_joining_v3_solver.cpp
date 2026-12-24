// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/machining_joining_v3_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

MachiningJoiningMode parseMachiningJoiningMode(std::string_view name) noexcept {
  if (name == "deep_drilling" || name == "drill") return MachiningJoiningMode::DeepHoleDrilling;
  if (name == "lathe_turning" || name == "turning") return MachiningJoiningMode::LatheTurningShaft;
  if (name == "grinding_sparks" || name == "grinding") return MachiningJoiningMode::SurfaceGrinding;
  if (name == "tig_weld_distort" || name == "weld") return MachiningJoiningMode::TigWeldDistortion;
  return MachiningJoiningMode::SolderMeniscus;
}

MachiningJoiningV3Solver::MachiningJoiningV3Solver(const MachiningJoiningConfig& cfg) : cfg_(cfg) {
  reset();
}

void MachiningJoiningV3Solver::configure(const MachiningJoiningConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void MachiningJoiningV3Solver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  rebuildScene();
}

void MachiningJoiningV3Solver::rebuildScene() {
  nodes_.clear();
  const double p1 = clampVal(cfg_.power_or_speed, 20.0, 450.0);
  const double p2 = clampVal(cfg_.depth_or_angle, 4.0, 80.0);

  if (cfg_.mode == MachiningJoiningMode::SolderMeniscus) {
    // SAC305 Sn-3.0Ag-0.5Cu molten solder at 245 C on Cu pad:
    // Surface tension gamma = 0.495 N/m, density rho = 7380 kg/m^3 -> capillary length a = sqrt(2*gamma/(rho*g))
    const double gamma = 0.495;
    const double rho = 7380.0;
    const double theta_deg = clampVal(p2, 5.0, 82.0);
    const double theta = theta_deg * kPi / 180.0;
    const double h_cap_m = std::sqrt((2.0 * gamma / (rho * 9.81)) * std::max(0.02, 1.0 - std::sin(theta)));
    const double r_curv_m = std::max(0.00025, h_cap_m / std::max(0.15, std::cos(theta)));
    const double dp_laplace = gamma / r_curv_m;  // Young-Laplace capillary suction [Pa]
    // Arrhenius Cu6Sn5 intermetallic compound (IMC) growth thickness after reflow dwell [um]
    const double t_reflow_k = clampVal(220.0 + p1 * 0.25, 225.0, 290.0) + 273.15;
    const double imc_um = clampVal(1.2 + 4.8 * std::exp(-3800.0 / t_reflow_k) * 120.0, 0.8, 12.0);

    summary_.contact_angle_deg = theta_deg;
    summary_.meniscus_height_mm = h_cap_m * 1000.0;
    summary_.laplace_pressure_pa = dp_laplace;
    summary_.imc_thickness_um = imc_um;
    summary_.peak_temp_k = t_reflow_k;

    // Build Cu PCB pad + SMD chip lead + curved Young-Laplace meniscus fillet profile!
    nodes_.push_back({0.0, -0.02, 0.0, 0.24, 0.016, 0.16, t_reflow_k - 35.0, 0.0, 0});
    nodes_.push_back({-0.06, 0.045, 0.0, 0.08, 0.09, 0.10, t_reflow_k - 15.0, 0.0, 0});
    for (int i = 0; i < 18; ++i) {
      const double u = static_cast<double>(i) / 17.0;
      const double x = -0.015 + u * 0.11;
      const double y = 0.002 + (h_cap_m * 28.0) * std::pow(1.0 - u, 1.65);
      nodes_.push_back({x, y * 0.5, 0.0, 0.014, std::max(0.008, y), 0.085, t_reflow_k, dp_laplace * 1.0e-6, 2});
    }
  } else if (cfg_.mode == MachiningJoiningMode::TigWeldDistortion) {
    // Goldak double-ellipsoid heat source on 6 mm steel plate: penetration, residual tensile stress & butterfly distortion!
    const double power_w = clampVal(p1 * 12.0, 600.0, 5000.0);
    const double travel_mm_s = clampVal(p2 * 0.25, 1.5, 16.0);
    const double heat_input_kj_mm = (0.72 * power_w) / (travel_mm_s * 1000.0);
    const double pen_mm = clampVal(1.65 * std::sqrt(heat_input_kj_mm) * 2.2, 0.8, 12.0);
    const double t_peak = clampVal(1450.0 + heat_input_kj_mm * 720.0, 1550.0, 2950.0);
    const double res_mpa = clampVal(240.0 + heat_input_kj_mm * 190.0, 180.0, 620.0);
    const double ang_deg = clampVal(0.45 * heat_input_kj_mm * (pen_mm / 6.0), 0.15, 6.8);

    summary_.peak_temp_k = t_peak;
    summary_.weld_penetration_mm = pen_mm;
    summary_.residual_stress_mpa = res_mpa;
    summary_.angular_distortion_deg = ang_deg;

    const double melt_x = -0.14 + std::fmod(time_s_ * 0.12, 0.28);
    for (int iz = -4; iz <= 4; ++iz) {
      for (int ix = -5; ix <= 5; ++ix) {
        const double x = static_cast<double>(ix) * 0.028;
        const double z = static_cast<double>(iz) * 0.026;
        const double wing_lift = std::abs(z) * std::tan(ang_deg * kPi / 180.0) * 1.8;
        const double dist2 = (x - melt_x) * (x - melt_x) + z * z * 1.6;
        const double temp = 310.0 + (t_peak - 310.0) * std::exp(-dist2 / 0.0045);
        const int kind = (temp > 1700.0) ? 2 : 0;
        nodes_.push_back({x, wing_lift, z, 0.026, 0.014, 0.024, temp, res_mpa * std::exp(-z * z / 0.004), kind});
      }
    }
  } else {
    // 3D Deep Hole Drilling / Lathe Turning / Surface Grinding with Sparks!
    const double vc_m_min = p1;
    const double kc_mpa = (cfg_.material_idx == 1) ? 1680.0 : (cfg_.material_idx == 2 ? 780.0 : 2150.0);
    const double ap_mm = clampVal(p2 * 0.12, 0.4, 8.0);
    const double fz_mm = (cfg_.mode == MachiningJoiningMode::SurfaceGrinding) ? 0.03 : 0.16;
    const double fc_n = kc_mpa * ap_mm * fz_mm;
    const double torque_nm = fc_n * 0.008;
    const double mrr = vc_m_min * ap_mm * fz_mm * 0.15;
    const double t_peak = clampVal(360.0 + 0.34 * kc_mpa * std::sqrt(vc_m_min / 80.0), 420.0, 1650.0);

    summary_.cutting_force_n = fc_n;
    summary_.spindle_torque_nm = torque_nm;
    summary_.mrr_cm3_min = mrr;
    summary_.peak_temp_k = t_peak;
    summary_.active_sparks = (cfg_.mode == MachiningJoiningMode::SurfaceGrinding) ? 32 : 14;

    // Cylindrical billet / shaft + glowing evacuated helical chips & sparks
    for (int i = 0; i < 24; ++i) {
      const double a = static_cast<double>(i) * (2.0 * kPi / 24.0) + time_s_ * 3.5;
      const double r = (cfg_.mode == MachiningJoiningMode::LatheTurningShaft) ? 0.055 : 0.072;
      nodes_.push_back({r * std::cos(a), 0.0, r * std::sin(a), 0.026, 0.095, 0.026, 330.0 + 180.0 * (i % 3 == 0 ? 1.0 : 0.2), fc_n * 0.1, 0});
    }
    for (int s = 0; s < summary_.active_sparks; ++s) {
      const double ph = std::fmod(time_s_ * 2.4 + static_cast<double>(s) * 0.13, 1.0);
      const double ang = static_cast<double>(s) * 0.45 + time_s_ * 5.0;
      const double rx = 0.03 + ph * 0.18;
      const double ry = 0.05 + ph * 0.14 - 0.18 * ph * ph;
      nodes_.push_back({rx * std::cos(ang), ry, rx * std::sin(ang), 0.011, 0.011, 0.011, t_peak * (1.0 - 0.4 * ph), 0.0, 1});
    }
  }
  summary_.sim_time_s = time_s_;
}

MachiningJoiningSummary MachiningJoiningV3Solver::step(double dt_s) {
  time_s_ += clampVal(dt_s, 0.005, 0.05);
  rebuildScene();
  return summary_;
}

}  // namespace ms
