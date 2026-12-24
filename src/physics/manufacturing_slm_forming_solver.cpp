// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/manufacturing_slm_forming_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

ManufacturingV2Mode parseManufacturingV2Mode(std::string_view name) noexcept {
  if (name == "fld" || name == "forming" || name == "SheetDeepDrawFld") {
    return ManufacturingV2Mode::SheetDeepDrawFld;
  }
  if (name == "wear" || name == "tool_wear" || name == "FiveAxisToolWearChip") {
    return ManufacturingV2Mode::FiveAxisToolWearChip;
  }
  return ManufacturingV2Mode::SlmLaserKeyhole;
}

ManufacturingSlmFormingSolver::ManufacturingSlmFormingSolver(
    const MaterialSpec& mat, const ManufacturingV2Config& cfg)
    : mat_(mat), cfg_(cfg) {
  reset();
}

void ManufacturingSlmFormingSolver::configure(const MaterialSpec& mat, const ManufacturingV2Config& cfg) {
  mat_ = mat;
  cfg_ = cfg;
  reset();
}

void ManufacturingSlmFormingSolver::reset() {
  time_s_ = 0.0;
  laser_x_mm_ = -1.4;
  summary_ = {};
  if (cfg_.mode == ManufacturingV2Mode::SlmLaserKeyhole) {
    evaluateSlmBed();
  } else if (cfg_.mode == ManufacturingV2Mode::SheetDeepDrawFld) {
    evaluateSheetDeepDraw();
  } else {
    evaluateToolWearAndChips();
  }
}

void ManufacturingSlmFormingSolver::evaluateSlmBed() {
  slm_grid_.clear();
  const double rho = std::max(1000.0, mat_.density_kg_m3);
  const double cp = std::max(250.0, mat_.specific_heat_j_kgk);
  const double k_th = std::max(5.0, mat_.thermal_conductivity_w_mk);
  const double alpha_th = k_th / (rho * cp);  // Thermal diffusivity [m^2/s]
  const double Tm = std::max(900.0, mat_.melting_or_decomp_k);
  const double Tb = Tm * 1.72;  // Boiling temperature estimate [K]
  const double T0 = clampVal(cfg_.preheat_k, 295.0, 850.0);

  const double P = clampVal(cfg_.laser_power_w, 40.0, 2000.0);
  const double v = clampVal(cfg_.scan_speed_mm_s, 100.0, 4000.0) * 1.0e-3;  // [m/s]
  const double r0 = clampVal(cfg_.spot_radius_um, 15.0, 200.0) * 1.0e-6;    // [m]
  const double eta = 0.42;  // Powder-bed laser absorptivity (multiple reflections)

  // Hann / King normalized enthalpy: dH / h_s = (eta * P) / (h_s * sqrt(pi * alpha * v * r0^3))
  const double h_s = rho * cp * (Tm - T0);
  const double denom_nh = h_s * std::sqrt(kPi * alpha_th * v * r0 * r0 * r0);
  const double norm_h = (eta * P) / std::max(1.0e-6, denom_nh);

  // Regime classification: <2.2 Lack-of-Fusion, 2.2..6.5 Conduction, >6.5 Keyhole
  int regime = 1;
  double porosity = 0.18;
  if (norm_h < 2.2) {
    regime = 0;
    porosity = clampVal(0.4 + 3.2 * (2.2 - norm_h), 0.2, 14.0);
  } else if (norm_h > 6.5) {
    regime = 2;
    porosity = clampVal(0.25 + 0.65 * (norm_h - 6.5), 0.2, 12.0);
  }

  // Recoil-pressure enhanced keyhole depth & Marangoni flow speed
  const double cond_depth_m = r0 * 0.72 * std::sqrt(std::max(0.2, norm_h));
  const double kh_extra_m = (norm_h > 5.0) ? r0 * 0.48 * (norm_h - 5.0) : 0.0;
  const double depth_m = clampVal(cond_depth_m + kh_extra_m, 15.0e-6, 900.0e-6);
  const double width_m = clampVal(2.1 * r0 * std::sqrt(std::max(0.4, 0.55 * norm_h)), 40.0e-6, 850.0e-6);

  // Marangoni surface flow velocity v_Ma ~ (|dgamma/dT| * dT) / mu_liquid
  const double T_peak = clampVal(T0 + (Tm - T0) * (0.65 + 0.42 * norm_h), Tm * 0.7, Tb * 1.18);
  const double dgamma_dT = 3.5e-4;  // N/(m*K)
  const double mu_liq = 4.0e-3;     // Pa*s
  const double v_ma = clampVal((dgamma_dT * std::max(0.0, T_peak - Tm)) / (mu_liq * 18.0), 0.05, 6.5);

  // Cooling rate at solidification tail: dT/dt = 2*pi*k*(Tm - T0)^2 * v / (eta * P)
  const double cooling_rate = clampVal(
      (2.0 * kPi * k_th * (Tm - T0) * (Tm - T0) * v) / std::max(1.0, eta * P),
      1.0e3, 8.0e7);
  // Primary dendrite arm spacing lambda_1 ~ A * (dT/dt)^(-0.33) [um]
  const double pdas_um = clampVal(95.0 * std::pow(cooling_rate, -0.33), 0.35, 18.0);

  // Mercelis-Kruth thermal-gradient residual stress & cantilever warpage
  const double E = std::max(10.0e9, mat_.youngs_modulus_pa);
  const double cte = std::max(4.0e-6, std::abs(mat_.thermal_expansion_1_k));
  const double sigma_y = std::max(150.0e6, mat_.yield_strength_pa);
  const double thermal_stress = E * cte * (Tm - T0) * 0.38;
  const double res_stress_pa = std::min(0.96 * sigma_y, thermal_stress * (1.0 - 0.12 * (T0 - 300.0) / 500.0));
  const double warp_mm = clampVal((res_stress_pa / E) * 65.0 * (1.0 + 0.08 * norm_h), 0.02, 2.8);

  // Populate 16 x 10 moving Rosenthal-Gaussian surface thermal/warpage bed
  const double lx_mm = 4.0;
  const double ly_mm = 2.4;
  for (int iy = 0; iy < slm_ny_; ++iy) {
    for (int ix = 0; ix < slm_nx_; ++ix) {
      SlmVoxelNode3D node{};
      node.ix = ix;
      node.iy = iy;
      node.x_mm = (static_cast<double>(ix) / (slm_nx_ - 1) - 0.5) * lx_mm;
      node.y_mm = (static_cast<double>(iy) / (slm_ny_ - 1) - 0.5) * ly_mm;

      const double dx_m = (node.x_mm - laser_x_mm_) * 1.0e-3;
      const double dy_m = node.y_mm * 1.0e-3;
      const double r_m = std::sqrt(dx_m * dx_m + dy_m * dy_m + r0 * r0);
      // Moving Rosenthal solution: dT = (eta*P)/(2*pi*k*r) * exp(-v*(r + dx)/(2*alpha))
      const double peclet_arg = clampVal(-v * (r_m + dx_m) / (2.0 * alpha_th), -40.0, 0.0);
      const double dT_ros = ((eta * P) / (2.0 * kPi * k_th * r_m)) * std::exp(peclet_arg);
      node.temperature_k = clampVal(T0 + dT_ros, T0, T_peak);
      node.melted = (node.temperature_k >= Tm) || (node.x_mm <= laser_x_mm_ && std::abs(node.y_mm) <= 0.65 * width_m * 1.0e3);
      node.melt_depth_um = node.melted ? (depth_m * 1.0e6 * std::exp(-(dy_m * dy_m) / std::max(1.0e-12, 0.5 * width_m * width_m))) : 0.0;
      const double behind_fac = (node.x_mm <= laser_x_mm_) ? 1.0 : 0.15;
      node.residual_stress_mpa = (res_stress_pa * 1.0e-6) * behind_fac * std::exp(-std::abs(node.y_mm) / 1.1);
      node.porosity_pct = node.melted ? porosity : 0.0;
      // Cantilever edge curl-up
      const double edge_r2 = (node.x_mm * node.x_mm) / (0.25 * lx_mm * lx_mm);
      node.z_warp_mm = warp_mm * 0.45 * edge_r2 * behind_fac;
      slm_grid_.push_back(node);
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.peak_melt_temp_k = T_peak;
  summary_.melt_pool_width_um = width_m * 1.0e6;
  summary_.keyhole_depth_um = depth_m * 1.0e6;
  summary_.marangoni_vel_m_s = v_ma;
  summary_.normalized_enthalpy = norm_h;
  summary_.cooling_rate_k_s = cooling_rate;
  summary_.dendrite_spacing_um = pdas_um;
  summary_.porosity_pct = porosity;
  summary_.peak_residual_stress_mpa = res_stress_pa * 1.0e-6;
  summary_.cantilever_warpage_mm = warp_mm;
  summary_.slm_regime = regime;
}

void ManufacturingSlmFormingSolver::evaluateSheetDeepDraw() {
  sheet_grid_.clear();
  const double t0 = clampVal(cfg_.sheet_thick_mm, 0.3, 6.0);
  const double stroke = clampVal(cfg_.punch_stroke_mm, 2.0, 65.0);
  const double bhf = clampVal(cfg_.blank_holder_kn, 2.0, 250.0);

  // Strain hardening exponent n and Keeler-Brazier FLC_0 plane-strain forming limit
  const double n_hard = (mat_.material_class == MaterialClass::MetalAlloy) ? 0.21 : 0.14;
  const double flc0 = (0.233 + 0.01413 * t0) * (n_hard / 0.21);

  // Optimal blank holder force scales with yield strength & thickness
  const double sigma_y_mpa = std::max(120.0, mat_.yield_strength_pa * 1.0e-6);
  const double bhf_opt = 0.095 * sigma_y_mpa * t0;  // kN
  const double friction_stretch = 1.0 + 0.42 * std::max(0.0, (bhf - bhf_opt) / std::max(10.0, bhf_opt));
  const double wrinkle_fac = std::max(0.0, (bhf_opt - bhf) / std::max(10.0, bhf_opt));

  const double blank_r_mm = 75.0;
  const double punch_r_mm = 38.0;
  double max_e1 = 0.0;
  double max_fld = 0.0;
  double max_wrinkle = 0.0;

  for (int iy = 0; iy < sheet_ny_; ++iy) {
    for (int ix = 0; ix < sheet_nx_; ++ix) {
      SheetFldNode3D n{};
      n.ix = ix;
      n.iy = iy;
      const double x0 = (static_cast<double>(ix) / (sheet_nx_ - 1) - 0.5) * 2.0 * blank_r_mm;
      const double y0 = (static_cast<double>(iy) / (sheet_ny_ - 1) - 0.5) * 2.0 * blank_r_mm;
      const double r = std::sqrt(x0 * x0 + y0 * y0);
      const double theta = std::atan2(y0, x0);

      n.x_mm = x0;
      n.y_mm = y0;
      if (r <= punch_r_mm) {
        // Punch cup bottom (equibiaxial stretch)
        n.z_mm = -stroke;
        const double stretch = 0.0042 * stroke * friction_stretch;
        n.eps_major = stretch * (0.7 + 0.55 * (r / punch_r_mm));
        n.eps_minor = 0.72 * n.eps_major;
      } else if (r <= punch_r_mm + 24.0) {
        // Cup wall / die shoulder (plane-strain tension — critical FLD tearing zone!)
        const double u = (r - punch_r_mm) / 24.0;
        n.z_mm = -stroke * (1.0 - u);
        const double wall_peak = std::sin(u * kPi);
        n.eps_major = (0.0085 * stroke * friction_stretch) * (0.65 + 0.65 * wall_peak);
        n.eps_minor = -0.12 * n.eps_major * u;
      } else {
        // Outer flange under blank holder (circumferential compression => wrinkling if BHF low)
        const double w_wave = wrinkle_fac * 3.8 * std::sin(6.0 * theta) * ((r - punch_r_mm - 24.0) / 30.0);
        n.z_mm = w_wave;
        n.eps_major = 0.0032 * stroke;
        n.eps_minor = -0.0055 * stroke * (r / blank_r_mm);
        n.wrinkle_index = wrinkle_fac * (stroke / 20.0) * (r / blank_r_mm);
      }

      // Keeler-Brazier two-branch FLC curve
      if (n.eps_minor >= 0.0) {
        n.flc_limit = flc0 + 0.62 * n.eps_minor;
      } else {
        n.flc_limit = flc0 - 0.78 * n.eps_minor;
      }
      n.fld_ratio = n.eps_major / std::max(0.05, n.flc_limit);

      max_e1 = std::max(max_e1, n.eps_major);
      max_fld = std::max(max_fld, n.fld_ratio);
      max_wrinkle = std::max(max_wrinkle, n.wrinkle_index);
      sheet_grid_.push_back(n);
    }
  }

  // Gardiner elastic springback angle after punch unloading: delta_theta ~ 3 * (sigma_y / E) * (R_die / t) * 90 deg
  const double E_mpa = std::max(10000.0, mat_.youngs_modulus_pa * 1.0e-6);
  const double springback = clampVal(3.0 * (sigma_y_mpa / E_mpa) * (12.0 / t0) * 68.0, 0.4, 24.0);

  summary_.sim_time_s = time_s_;
  summary_.max_major_strain = max_e1;
  summary_.flc0_limit = flc0;
  summary_.max_fld_ratio = max_fld;
  summary_.max_wrinkle_index = max_wrinkle;
  summary_.springback_deg = springback;
  summary_.sheet_split = (max_fld >= 1.0);
  summary_.sheet_wrinkled = (max_wrinkle >= 0.85);
}

void ManufacturingSlmFormingSolver::evaluateToolWearAndChips() {
  const double Vc = clampVal(cfg_.cutting_speed_m_min, 25.0, 650.0);
  const double fz = clampVal(cfg_.feed_mm_tooth, 0.03, 0.55);
  const double t_cut = clampVal(cfg_.machining_minutes, 0.5, 240.0);
  const double ap = 2.0;    // Axial depth of cut [mm]
  const double r_nose = 0.8;  // Tool nose radius [mm]

  // Specific cutting force K_c from material tensile strength (Merchant-Oxley)
  const double uts_mpa = std::max(250.0, mat_.ultimate_tensile_pa * 1.0e-6);
  const double kc_mpa = 2.65 * uts_mpa * std::pow(fz, -0.22);
  const double Fc = kc_mpa * ap * fz;

  // Loewen-Shaw tool-chip interface temperature rise
  const double k_th = std::max(6.0, mat_.thermal_conductivity_w_mk);
  const double rho_cp = std::max(1.0e6, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double peclet_fac = std::sqrt((Vc / 60.0) * (fz * 1.0e-3) / (k_th / rho_cp));
  const double T_tool = clampVal(300.0 + 0.34 * (kc_mpa * 1.0e6 / rho_cp) * std::min(3.5, 0.65 + 0.45 * peclet_fac),
                                 350.0, 1480.0);

  // Extended Taylor tool life: V * T^n * f^0.32 = C_T (carbide tool on steel/Ti)
  const double C_taylor = (k_th < 15.0) ? 145.0 : 340.0;  // Ti-6Al-4V wears much faster than steel
  const double n_taylor = (k_th < 15.0) ? 0.22 : 0.28;
  const double T_life = clampVal(std::pow(C_taylor / (Vc * std::pow(fz, 0.32)), 1.0 / n_taylor), 1.5, 480.0);

  // Usui diffusive/adhesive wear rate + flank wear land V_B progression (ISO 3685 limit = 0.30 mm)
  const double usui_acc = 0.085 * std::exp(-5200.0 / T_tool) * Vc;
  const double vb_mm = clampVal(0.045 + 0.255 * std::pow(t_cut / T_life, 1.15) + 0.012 * usui_acc * t_cut, 0.02, 0.85);

  // Surface roughness Ra = f^2 / (32 * r_nose) [mm -> um] + flank wear vibration penalty
  const double ra_um = ((fz * fz) / (32.0 * r_nose)) * 1000.0 + 3.8 * vb_mm;

  // Nakayama chip-breaking strain check (higher feed + chipbreaker curls & snaps chips)
  const double chip_strain = (0.45 * fz) / std::max(0.4, 2.6 - 0.002 * Vc);
  const bool broken = (chip_strain >= 0.024);

  summary_.sim_time_s = t_cut * 60.0;
  summary_.cutting_force_n = Fc * (1.0 + 0.85 * vb_mm);
  summary_.tool_temp_k = T_tool;
  summary_.taylor_life_min = T_life;
  summary_.flank_wear_vb_mm = vb_mm;
  summary_.surface_ra_um = ra_um;
  summary_.chips_broken = broken;
  summary_.tool_worn_out = (vb_mm >= 0.30);
}

ManufacturingV2Summary ManufacturingSlmFormingSolver::step(double dt_s) {
  time_s_ += std::max(0.001, dt_s);
  if (cfg_.mode == ManufacturingV2Mode::SlmLaserKeyhole) {
    // Advance laser scan along X track across 4 mm bed and wrap cleanly
    laser_x_mm_ += 0.45 * std::max(0.05, dt_s * 12.0);
    if (laser_x_mm_ > 1.75) laser_x_mm_ = -1.75;
    evaluateSlmBed();
  } else if (cfg_.mode == ManufacturingV2Mode::SheetDeepDrawFld) {
    evaluateSheetDeepDraw();
  } else {
    cfg_.machining_minutes = clampVal(cfg_.machining_minutes + 1.5, 0.5, 240.0);
    evaluateToolWearAndChips();
  }
  return summary_;
}

}  // namespace ms
