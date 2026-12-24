// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/working_devices_v4_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

WorkingDeviceV4Mode parseWorkingDeviceV4Mode(std::string_view name) noexcept {
  if (name == "em_railgun" || name == "motor" || name == "railgun") return WorkingDeviceV4Mode::EmMotorRailgun;
  if (name == "crt4_scope" || name == "crt4") return WorkingDeviceV4Mode::CrtV4ShadowMaskScope;
  if (name == "tokamak_divertor" || name == "tokamak") return WorkingDeviceV4Mode::TokamakTungstenDivertor;
  return WorkingDeviceV4Mode::IceCylinderCranktrain;
}

WorkingDevicesV4Solver::WorkingDevicesV4Solver(const WorkingDeviceV4Config& cfg) : cfg_(cfg) {
  reset();
}

void WorkingDevicesV4Solver::configure(const WorkingDeviceV4Config& cfg) {
  cfg_ = cfg;
  reset();
}

void WorkingDevicesV4Solver::reset() {
  time_s_ = 0.0;
  evaluate();
}

void WorkingDevicesV4Solver::evaluate() {
  parts_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;

  if (cfg_.mode == WorkingDeviceV4Mode::IceCylinderCranktrain) {
    // 4-Stroke Internal Combustion Cylinder (Bore=86 mm, Stroke=86 mm, CR=10.5):
    // Wiebe heat-release xb(theta) = 1 - exp(-5 * ((theta - theta0)/dtheta)^3) + Reynolds journal bearing oil film!
    const double rpm = clampV(cfg_.drive_param, 800.0, 9500.0);
    const double boost = clampV(cfg_.load_param, 0.6, 2.6);
    const double theta = std::fmod(time_s_ * 140.0 + 368.0, 720.0);  // Start near firing TDC (360-380 deg)
    const double rad = theta * kPi / 180.0;
    const double cr = 10.5;
    // Normalized volume V(theta)/V_tdc = 1 + 0.5*(CR - 1)*(1 - cos(theta))
    const double vol_ratio = 1.0 + 0.5 * (cr - 1.0) * (1.0 - std::cos(rad));
    // Wiebe burn fraction across 345..410 deg CA
    double xb = 0.0;
    if (theta >= 345.0 && theta <= 480.0) {
      const double u = clampV((theta - 345.0) / 55.0, 0.0, 1.0);
      xb = 1.0 - std::exp(-5.0 * u * u * u);
    }
    const double p_motoring_bar = 1.0 * boost * std::pow(cr / vol_ratio, 1.32);
    const double p_comb_bar = (theta >= 345.0 && theta <= 540.0) ? (58.0 * boost * xb * std::pow(1.0 / vol_ratio, 1.25)) : 0.0;
    const double p_bar = clampV(p_motoring_bar + p_comb_bar, 0.8, 195.0);
    const double t_gas_k = clampV(320.0 * std::pow(cr / vol_ratio, 0.32) + 1950.0 * xb * std::pow(1.0 / vol_ratio, 0.25), 320.0, 2680.0);

    // Piston force + Conrod buckling/tensile stress + Reynolds hydrodynamic bearing minimum oil film thickness h_min!
    const double area_m2 = kPi * 0.043 * 0.043;
    const double f_gas_n = p_bar * 1.0e5 * area_m2;
    const double f_inert_n = 0.42 * 0.043 * std::pow(rpm * 2.0 * kPi / 60.0, 2.0);
    const double f_rod_n = std::max(f_gas_n, f_inert_n);
    const double sig_rod_mpa = (f_rod_n / 3.2e-4) * 1.0e-6;

    // Sommerfeld number S = (mu * N / P) * (R/c)^2 -> Ocvirk short-bearing h_min [um]!
    const double mu_oil = 0.0085;  // SAE 5W-30 at 105 C [Pa*s]
    const double n_rps = rpm / 60.0;
    const double p_brg = std::max(0.5e6, f_rod_n / (0.052 * 0.024));
    const double sommerfeld = (mu_oil * n_rps / p_brg) * (1000.0 * 1000.0);
    const double ecc = clampV(1.0 / std::sqrt(1.0 + 1.8 * sommerfeld), 0.15, 0.96);
    const double hmin_um = clampV(26.0 * (1.0 - ecc), 0.6, 24.0);

    summary_.crank_angle_deg = theta;
    summary_.cyl_pressure_bar = p_bar;
    summary_.gas_temp_k = t_gas_k;
    summary_.conrod_stress_mpa = sig_rod_mpa;
    summary_.oil_film_hmin_um = hmin_um;
    summary_.limit_exceeded = (hmin_um < 2.0 || sig_rod_mpa > 480.0);

    // 3D Cylinder block + moving piston + articulated conrod + glowing combustion dome + crankshaft journal oil film
    const double stroke_y = 0.08 * std::cos(rad);
    const double crank_x = 0.08 * std::sin(rad);
    parts_.push_back({0.0, 0.14, 0.0, 0.19, 0.24, 0.19, 390.0 + 0.08 * t_gas_k, p_bar, 0});  // Cylinder wall
    parts_.push_back({0.0, 0.22 + 0.5 * (0.08 - stroke_y), 0.0, 0.15, std::max(0.03, 0.12 - stroke_y), 0.15, t_gas_k, p_bar, 2});  // Gas dome
    parts_.push_back({0.0, 0.10 + stroke_y, 0.0, 0.16, 0.055, 0.16, 480.0 + 0.12 * t_gas_k, sig_rod_mpa, 1});  // Piston
    parts_.push_back({crank_x * 0.5, -0.02 + stroke_y * 0.5, 0.0, 0.035, 0.18, 0.035, 395.0, sig_rod_mpa, 1});  // Conrod
    parts_.push_back({crank_x, -0.14, 0.0, 0.075, 0.075, 0.09, 385.0, hmin_um, 2});  // Journal bearing & oil film!
  } else if (cfg_.mode == WorkingDeviceV4Mode::EmMotorRailgun) {
    // Electromagnetic Railgun & Induction Motor: F_Lorentz = 0.5 * L' * I^2 (L' = 0.48 uH/m) + Eddy Current Joule Heat!
    const double i_ka = clampV(cfg_.drive_param * 0.15, 20.0, 1200.0);
    const double l_prime = 0.48e-6;  // H/m inductance gradient
    const double i_a = i_ka * 1000.0;
    const double f_n = 0.5 * l_prime * i_a * i_a;
    const double f_kn = f_n * 1.0e-3;
    // Projectile mass 0.35 kg accelerated over 2.4 m rail length
    const double v_muzzle = std::sqrt(2.0 * (f_n / 0.35) * 2.4);
    const double eddy_kw = clampV(0.00018 * i_ka * i_ka * clampV(cfg_.load_param, 0.4, 3.0), 1.5, 850.0);
    const double hum_db = clampV(54.0 + 18.0 * std::log10(1.0 + f_kn), 50.0, 132.0);

    summary_.lorentz_force_kn = f_kn;
    summary_.muzzle_vel_m_s = v_muzzle;
    summary_.eddy_loss_kw = eddy_kw;
    summary_.magnetostriction_db = hum_db;
    summary_.limit_exceeded = (f_kn > 180.0);

    const double arm_x = -0.32 + std::fmod(time_s_ * 0.65, 0.68);
    // Two parallel CuCr1Zr rails + sliding plasma armature + magnetic B-field rings
    parts_.push_back({0.0, 0.0, -0.055, 0.72, 0.04, 0.026, 360.0 + eddy_kw * 0.9, f_kn, 0});
    parts_.push_back({0.0, 0.0,  0.055, 0.72, 0.04, 0.026, 360.0 + eddy_kw * 0.9, f_kn, 0});
    parts_.push_back({arm_x, 0.0, 0.0, 0.065, 0.055, 0.095, 1650.0, v_muzzle, 1});
    for (int k = 0; k < 6; ++k) {
      const double rx = -0.28 + k * 0.11;
      parts_.push_back({rx, 0.08, 0.0, 0.022, 0.022, 0.14, 750.0, f_kn, 2});
    }
  } else if (cfg_.mode == WorkingDeviceV4Mode::CrtV4ShadowMaskScope) {
    // CRT 4.0 Shadow-Mask Thermal Doming (Fe vs Invar 36) + Live Oscilloscope Phosphor Persistence!
    const double kv = clampV(cfg_.drive_param * 0.005, 10.0, 35.0);
    const double beam_ma = clampV(cfg_.load_param * 1.4, 0.2, 4.5);
    const double p_mask_w = kv * beam_ma * 0.80;  // 80% of beam intercepted by aperture grille / shadow mask!
    const double dT_mask = clampV(p_mask_w * 0.65, 2.0, 95.0);
    // Invar 36 CTE = 1.2e-6 vs mild steel 11.8e-6 -> thermal bow doming [um] & beam landing purity error [um]!
    const double cte = (cfg_.load_param > 1.8) ? 11.8e-6 : 1.5e-6;
    const double doming_um = 0.22 * std::sqrt(2.0 * cte * dT_mask) * 1.0e6 * 0.35;
    const double purity_um = doming_um * 0.52;

    summary_.mask_doming_um = doming_um;
    summary_.color_purity_err_um = purity_um;
    summary_.gas_temp_k = 298.15 + dT_mask;
    summary_.limit_exceeded = (purity_um > 65.0);

    // 16-point glowing P22 phosphor oscilloscope waveform + bowed shadow mask grid
    for (int i = 0; i < 16; ++i) {
      const double u = static_cast<double>(i) / 15.0;
      const double x = (u - 0.5) * 0.54;
      const double y = 0.11 * std::sin(u * 4.0 * kPi + time_s_ * 5.0) * std::cos(u * 1.5 * kPi);
      parts_.push_back({x, y, 0.12, 0.028, 0.028, 0.015, 650.0 + 400.0 * u, 1.0, 2});
    }
    parts_.push_back({0.0, 0.0, 0.06, 0.58, 0.38, 0.012, 298.15 + dT_mask, doming_um, 0});
    parts_.push_back({0.0, 0.0, -0.26, 0.10, 0.10, 0.22, 1150.0, kv, 1});
  } else {
    // Mini-Tokamak MHD Plasma Chamber + Tungsten Monoblock Divertor Melting & Ablation!
    const double b_tesla = clampV(cfg_.drive_param * 0.0012, 1.5, 14.0);
    const double p_heat_mw = clampV(cfg_.load_param * 25.0, 5.0, 120.0);
    // Plasma thermal pressure p_plasma ~ 0.45 MPa * (P_heat / 50); beta = 2*mu0*p / B^2 [%]
    const double p_plasma_pa = 0.42e6 * (p_heat_mw / 50.0);
    const double b_press_pa = (b_tesla * b_tesla) / (2.0 * 4.0e-7 * kPi);
    const double beta_pct = clampV((p_plasma_pa / std::max(1.0, b_press_pa)) * 100.0, 0.2, 18.0);
    // Strike-point parallel divertor heat flux q_div [MW/m^2] (ITER limit ~ 10-20 MW/m^2!)
    const double q_div_mw = clampV(p_heat_mw * 0.36, 2.0, 48.0);
    // Steady-state + ELM transient tungsten surface temperature (Tm_W = 3695 K!)
    const double t_w_k = clampV(580.0 + q_div_mw * 128.0, 580.0, 4850.0);
    const double ablation = (t_w_k > 3695.0) ? ((t_w_k - 3695.0) * 0.85) : 0.0;

    summary_.plasma_beta_pct = beta_pct;
    summary_.divertor_flux_mw_m2 = q_div_mw;
    summary_.tungsten_temp_k = t_w_k;
    summary_.ablation_um_s = ablation;
    summary_.limit_exceeded = (t_w_k >= 3695.0 || beta_pct > 6.5);

    // 18-segment glowing toroidal D-shaped MHD plasma ring + bottom tungsten divertor cassette
    for (int i = 0; i < 18; ++i) {
      const double a = static_cast<double>(i) * (2.0 * kPi / 18.0) + time_s_ * 1.4;
      const double R = 0.22;
      parts_.push_back({R * std::cos(a), 0.04, R * std::sin(a), 0.075, 0.11, 0.075, 2800.0, beta_pct, 1});
    }
    for (int d = -2; d <= 2; ++d) {
      parts_.push_back({static_cast<double>(d) * 0.08, -0.14, 0.0, 0.072, 0.045, 0.26, t_w_k, q_div_mw, 2});
    }
  }
}

WorkingDeviceV4Summary WorkingDevicesV4Solver::step(double dt_s) {
  time_s_ += clampV(dt_s, 0.005, 0.05);
  evaluate();
  return summary_;
}

}  // namespace ms
