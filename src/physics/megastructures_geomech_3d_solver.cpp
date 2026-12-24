// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/megastructures_geomech_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

MegastructureScenario parseMegastructureScenario(std::string_view name) noexcept {
  if (name == "arch_dam" || name == "dam") return MegastructureScenario::ArchDamSeepagePiping;
  if (name == "tbm" || name == "tunnel") return MegastructureScenario::TunnelTbmRockburst;
  if (name == "tacoma" || name == "flutter") return MegastructureScenario::TacomaBridgeFlutter;
  return MegastructureScenario::SkyscraperKarmanTmd;
}

double MegastructuresGeomech3DSolver::analyticalStrouhalHz(double wind_m_s, double width_m, double st) noexcept {
  return (st * wind_m_s) / std::max(1.0, width_m);
}

double MegastructuresGeomech3DSolver::analyticalTerzaghiCriticalGradient(double gs, double void_ratio) noexcept {
  return (gs - 1.0) / (1.0 + std::max(0.1, void_ratio));
}

double MegastructuresGeomech3DSolver::analyticalPeckMaxSettlementMm(
    double vol_loss_pct, double radius_m, double trough_i_m) noexcept {
  const double vl = std::max(0.0, vol_loss_pct) * 0.01;
  const double v_s = vl * kPi * radius_m * radius_m;
  return (v_s / (std::sqrt(2.0 * kPi) * std::max(0.5, trough_i_m))) * 1000.0;
}

MegastructuresGeomech3DSolver::MegastructuresGeomech3DSolver(const MegastructureConfig& cfg) : cfg_(cfg) {
  reset();
}

void MegastructuresGeomech3DSolver::reset() {
  time_s_ = 0.0;
  sway_x_ = 0.0; sway_v_ = 0.0;
  tmd_x_ = 0.0; tmd_v_ = 0.0;
  summary_ = {};
  nodes_.clear();

  if (cfg_.scenario == MegastructureScenario::SkyscraperKarmanTmd) {
    for (int i = 0; i <= 24; ++i) {
      const double y = 4.5 * static_cast<double>(i) / 24.0;
      nodes_.push_back({0.0, y, 0.0, 0.0, 0.0, 0.0, 0.0, false});
    }
  } else if (cfg_.scenario == MegastructureScenario::ArchDamSeepagePiping) {
    for (int iy = 0; iy < 6; ++iy) {
      for (int ix = 0; ix < 9; ++ix) {
        const double u = -1.0 + 2.0 * static_cast<double>(ix) / 8.0;
        const double x = u * 2.2;
        const double z = -0.65 * (1.0 - u * u);
        const double y = 0.25 + 0.42 * static_cast<double>(iy);
        nodes_.push_back({x, y, z, 0.0, 0.0, 0.0, 0.0, false});
      }
    }
  } else if (cfg_.scenario == MegastructureScenario::TunnelTbmRockburst) {
    for (int i = 0; i < 24; ++i) {
      const double x = -3.0 + 6.0 * static_cast<double>(i) / 23.0;
      nodes_.push_back({x, 1.8, 0.0, 0.0, 0.0, 0.0, 0.0, false});
    }
  } else {
    for (int i = 0; i < 25; ++i) {
      const double x = -4.0 + 8.0 * static_cast<double>(i) / 24.0;
      nodes_.push_back({x, 1.2, 0.0, 0.0, 0.0, 0.0, 0.0, false});
    }
  }
  (void)step(0.04);
}

MegastructureSummary MegastructuresGeomech3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.005, 0.06);
  time_s_ += dt;

  if (cfg_.scenario == MegastructureScenario::SkyscraperKarmanTmd) {
    const double H = std::clamp(cfg_.primary_dim_m, 120.0, 850.0);
    const double D = H / 9.0;  // Aspect ratio 9:1
    const double U = std::clamp(cfg_.wind_or_head_val, 5.0, 85.0);
    const double f_n = 46.0 / H;  // Empirical supertall fundamental frequency [Hz]
    const double f_vortex = analyticalStrouhalHz(U, D, 0.14);
    const double U_lockin = f_n * D / 0.14;
    const double omega_n = 2.0 * kPi * f_n;
    const double omega_v = 2.0 * kPi * f_vortex;

    // 2-DOF Coupled Tower + 800-ton Den Hartog Pendulum TMD ODE
    const double mu = cfg_.mitigation_enabled ? 0.025 : 0.0;  // 2.5% generalized mass ratio
    const double zeta_s = 0.012;
    const double zeta_d = 0.095;
    const double f_lift = 0.5 * 1.225 * U * U * 0.42 * std::sin(omega_v * time_s_) / (1400.0 * (H / 450.0));
    for (int s = 0; s < 4; ++s) {
      const double sdt = dt * 0.25;
      const double a_tmd = cfg_.mitigation_enabled
          ? (-omega_n * omega_n * (tmd_x_ - sway_x_) - 2.0 * zeta_d * omega_n * (tmd_v_ - sway_v_))
          : 0.0;
      const double a_tower = f_lift - omega_n * omega_n * sway_x_ - 2.0 * zeta_s * omega_n * sway_v_ - mu * a_tmd;
      sway_v_ += a_tower * sdt; sway_x_ += sway_v_ * sdt;
      tmd_v_ += a_tmd * sdt; tmd_x_ += tmd_v_ * sdt;
    }
    const double detune = std::abs(f_vortex - f_n) / std::max(0.01, f_n);
    const double steady_sway = (0.14 + (U * U / 2500.0) / (0.18 + detune)) * (cfg_.mitigation_enabled ? 0.42 : 1.0);
    const double disp_m = std::max(std::abs(sway_x_), steady_sway * std::abs(std::sin(omega_v * time_s_ + 0.6)));
    const double accel_mg = (omega_n * omega_n * steady_sway / 9.81) * 1000.0;

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      const double h_frac = static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, nodes_.size() - 1));
      nodes_[i].dx = disp_m * h_frac * h_frac * std::sin(omega_v * time_s_ + 0.6);
      nodes_[i].stress_or_grad = 120.0 * (1.0 - h_frac) * (steady_sway / 0.8);
      nodes_[i].damaged = (steady_sway > 1.35);
    }
    summary_.vortex_or_flutter_hz = f_vortex;
    summary_.critical_velocity_m_s = U_lockin;
    summary_.peak_sway_or_settle_m = std::max(summary_.peak_sway_or_settle_m, steady_sway);
    summary_.tmd_accel_milli_g = accel_mg;
    summary_.safety_factor = std::clamp(1.25 / std::max(0.05, steady_sway), 0.2, 10.0);
    summary_.failure_triggered = (steady_sway > 1.35);
    summary_.status = cfg_.mitigation_enabled
        ? (summary_.failure_triggered ? "TMD_SATURATED_EXCESS_SWAY" : "TMD_DAMPING_ACTIVE_SAFE")
        : (summary_.failure_triggered ? "KARMAN_VORTEX_LOCKIN_HAZARD" : "UNCONTROLLED_SWAY");
  } else if (cfg_.scenario == MegastructureScenario::ArchDamSeepagePiping) {
    const double H_dam = std::clamp(cfg_.primary_dim_m, 40.0, 300.0);
    const double head_m = std::clamp(cfg_.wind_or_head_val * 4.8, 20.0, H_dam * 1.06);
    const double path_m = cfg_.mitigation_enabled ? (H_dam * 1.45) : (H_dam * 0.72);
    const double i_exit = head_m / std::max(10.0, path_m);
    const double void_e = std::clamp(1.15 - 0.65 * cfg_.soil_or_rock_quality, 0.35, 1.05);
    const double i_crit = analyticalTerzaghiCriticalGradient(2.65, void_e);
    const double sf_pipe = i_crit / std::max(0.01, i_exit);
    const bool overtop = (head_m > H_dam);

    for (auto& nd : nodes_) {
      const double y_norm = std::clamp(nd.y / 2.5, 0.0, 1.0);
      nd.dz = 0.14 * (head_m / H_dam) * (1.0 - 0.4 * y_norm);
      nd.stress_or_grad = i_exit * (1.2 - 0.5 * y_norm);
      nd.damaged = (sf_pipe < 1.0 && y_norm < 0.35) || (overtop && y_norm > 0.85);
    }
    summary_.seepage_gradient_i = i_exit;
    summary_.piping_critical_ic = i_crit;
    summary_.peak_sway_or_settle_m = 0.08 * (head_m / H_dam);
    summary_.safety_factor = sf_pipe;
    summary_.failure_triggered = (sf_pipe < 1.0 || overtop);
    summary_.status = overtop ? "DAM_OVERTOPPING_BREACH"
                    : (sf_pipe < 1.0 ? "TERZAGHI_PIPING_FAILURE" : "ARCH_DAM_SEEPAGE_SAFE");
  } else if (cfg_.scenario == MegastructureScenario::TunnelTbmRockburst) {
    const double depth_m = std::clamp(cfg_.wind_or_head_val * 12.0, 15.0, 1200.0);
    const double diam_m = std::clamp(cfg_.primary_dim_m * 0.025, 4.0, 16.0);
    const double radius_m = 0.5 * diam_m;
    const double vol_loss_pct = cfg_.mitigation_enabled ? 0.65 : 2.10;
    const double trough_i = 0.5 * std::max(8.0, depth_m * 0.25);
    const double s_max_mm = analyticalPeckMaxSettlementMm(vol_loss_pct, radius_m, trough_i);
    // Deep rockburst strain energy: E_burst = sigma_theta^2 / (2 E_rock)
    const double sigma_v_mpa = 0.0265 * depth_m;  // Overburden ~26.5 kPa/m
    const double sigma_theta_mpa = 2.4 * sigma_v_mpa;
    const double e_rock_mpa = 15000.0 + 45000.0 * cfg_.soil_or_rock_quality;
    const double ucs_mpa = 25.0 + 135.0 * cfg_.soil_or_rock_quality;
    const double burst_kj_m3 = (sigma_theta_mpa * sigma_theta_mpa / (2.0 * e_rock_mpa)) * 1000.0;
    const double sf = (ucs_mpa * (cfg_.mitigation_enabled ? 1.35 : 1.0)) / std::max(1.0, sigma_theta_mpa);

    for (auto& nd : nodes_) {
      const double g = std::exp(-0.5 * (nd.x * nd.x) / 1.1);
      nd.dy = -(s_max_mm * 0.015) * g;
      nd.stress_or_grad = sigma_theta_mpa * (0.4 + 0.6 * g);
      nd.damaged = (sf < 1.0 && std::abs(nd.x) < 1.2);
    }
    summary_.peak_sway_or_settle_m = s_max_mm * 1e-3;
    summary_.rockburst_energy_kj_m3 = burst_kj_m3;
    summary_.safety_factor = sf;
    summary_.failure_triggered = (sf < 1.0 || s_max_mm > 65.0);
    summary_.status = (sf < 1.0) ? "DEEP_ROCKBURST_SPALLING"
                    : (s_max_mm > 65.0 ? "EXCESSIVE_SURFACE_SUBSIDENCE" : "TBM_LINING_STABLE");
  } else {
    // Suspension Bridge Tacoma-Style Aeroelastic Flutter (Selberg formula)
    const double U = std::clamp(cfg_.wind_or_head_val, 5.0, 90.0);
    const double B = 12.0;  // Deck width [m]
    const double f_t = cfg_.mitigation_enabled ? 0.36 : 0.20;  // Torsional freq [Hz]
    const double f_h = 0.13;  // Vertical bending freq [Hz]
    const double u_crit = (cfg_.mitigation_enabled ? 1.55 : 0.92) * 3.72 * f_t * B * std::sqrt(std::max(0.1, 1.0 - (f_h / f_t) * (f_h / f_t)));
    const double ratio = U / std::max(5.0, u_crit);
    const double growth = (ratio > 1.0) ? std::min(1.6, 0.25 * std::exp(std::min(2.2, (ratio - 1.0) * 3.5 * time_s_))) : (0.04 * ratio * ratio);
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      const double s = static_cast<double>(i) / static_cast<double>(nodes_.size() - 1);
      const double mode = std::sin(2.0 * kPi * s);  // Classic antisymmetric 2-node torsional Tacoma mode
      nodes_[i].dy = growth * mode * std::sin(2.0 * kPi * f_t * 3.0 * time_s_);
      nodes_[i].dz = 0.55 * growth * mode * std::cos(2.0 * kPi * f_t * 3.0 * time_s_);
      nodes_[i].stress_or_grad = ratio * 100.0;
      nodes_[i].damaged = (ratio > 1.08 && std::abs(mode) > 0.55);
    }
    summary_.vortex_or_flutter_hz = f_t;
    summary_.critical_velocity_m_s = u_crit;
    summary_.peak_sway_or_settle_m = growth;
    summary_.safety_factor = u_crit / std::max(1.0, U);
    summary_.failure_triggered = (U >= u_crit);
    summary_.status = summary_.failure_triggered ? "AEROELASTIC_FLUTTER_DIVERGENCE" : "DECK_AERODYNAMICALLY_STABLE";
  }

  summary_.sim_time_s = time_s_;
  return summary_;
}

std::string MegastructuresGeomech3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(3)
    << "{\"f_hz\":" << summary_.vortex_or_flutter_hz
    << ",\"u_crit\":" << summary_.critical_velocity_m_s
    << ",\"disp_m\":" << summary_.peak_sway_or_settle_m
    << ",\"tmd_mg\":" << summary_.tmd_accel_milli_g
    << ",\"i_seep\":" << summary_.seepage_gradient_i
    << ",\"i_crit\":" << summary_.piping_critical_ic
    << ",\"burst_kj\":" << summary_.rockburst_energy_kj_m3
    << ",\"sf\":" << summary_.safety_factor
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
