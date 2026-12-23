// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/multiphysics_continuum_extensions.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr double kStefanBoltzmann = 5.670374419e-8;  // CODATA 2022 [W/(m^2*K^4)]

double moistureStiffnessFactor(double mc_pct) noexcept {
  // FPL Wood Handbook moisture adjustment clamped to fiber saturation point (28%)
  const double mc = std::clamp(mc_pct, 4.0, 28.0);
  return std::clamp(1.0 - 0.015 * (mc - 12.0), 0.65, 1.15);
}

double moistureStrengthFactor(double mc_pct) noexcept {
  const double mc = std::clamp(mc_pct, 4.0, 28.0);
  return std::clamp(1.0 - 0.030 * (mc - 12.0), 0.45, 1.25);
}

}  // namespace

// ============================================================================
// 1. Orthotropic Timber / Wood Mechanics
// ============================================================================

OrthotropicStressResult evaluateOrthotropicTimberStress2D(
    const OrthotropicTimberSpec& spec,
    double eps_xx,
    double eps_yy,
    double gamma_xy) noexcept {
  const double k_stiff = moistureStiffnessFactor(spec.moisture_content_pct);
  const double k_str = moistureStrengthFactor(spec.moisture_content_pct);

  const double e_l = std::max(1.0e6, spec.e_longitudinal_pa * k_stiff);
  const double e_t = std::max(1.0e5, spec.e_transverse_pa * k_stiff);
  const double g_lt = std::max(1.0e5, spec.g_lt_pa * k_stiff);
  const double nu_lt = std::clamp(spec.nu_lt, 0.0, 0.49);
  const double nu_tl = nu_lt * (e_t / e_l);  // Reciprocal Maxwell symmetry: nu_LT / E_L = nu_TL / E_T
  const double denom = std::max(1e-6, 1.0 - nu_lt * nu_tl);

  // Material-frame reduced plane-stress stiffness matrix Q_0
  const double q11 = e_l / denom;
  const double q22 = e_t / denom;
  const double q12 = (nu_lt * e_t) / denom;
  const double q66 = g_lt;

  // Rotate global strains into principal grain frame (L, T)
  const double th = spec.grain_angle_deg * (kPi / 180.0);
  const double c = std::cos(th);
  const double s = std::sin(th);
  const double c2 = c * c;
  const double s2 = s * s;
  const double cs = c * s;

  const double eps_l = c2 * eps_xx + s2 * eps_yy + cs * gamma_xy;
  const double eps_t = s2 * eps_xx + c2 * eps_yy - cs * gamma_xy;
  const double gam_lt = -2.0 * cs * eps_xx + 2.0 * cs * eps_yy + (c2 - s2) * gamma_xy;

  // Local stresses in grain frame
  const double sig_l = q11 * eps_l + q12 * eps_t;
  const double sig_t = q12 * eps_l + q22 * eps_t;
  const double tau_lt = q66 * gam_lt;

  // Rotate stresses back to global (X, Y) frame
  const double sig_xx = c2 * sig_l + s2 * sig_t - 2.0 * cs * tau_lt;
  const double sig_yy = s2 * sig_l + c2 * sig_t + 2.0 * cs * tau_lt;
  const double tau_xy = cs * (sig_l - sig_t) + (c2 - s2) * tau_lt;

  // Exact transformed off-axis effective modulus E_x(theta) via compliance S_bar_11
  const double s11 = 1.0 / e_l;
  const double s22 = 1.0 / e_t;
  const double s12 = -nu_lt / e_l;
  const double s66 = 1.0 / g_lt;
  const double sbar11 = s11 * c2 * c2 + (2.0 * s12 + s66) * s2 * c2 + s22 * s2 * s2;
  const double e_x_eff = 1.0 / std::max(1e-18, sbar11);

  // Tsai-Hill / Tsai-Wu directional orthotropic failure index in grain coordinates
  const double f_l = std::max(1e4, spec.bending_strength_l_pa * k_str);
  const double f_t = std::max(1e4, spec.tensile_strength_t_pa * k_str);
  const double f_v = std::max(1e4, spec.shear_strength_lt_pa * k_str);
  const double idx = (sig_l * sig_l) / (f_l * f_l) -
                     (sig_l * sig_t) / (f_l * f_l) +
                     (sig_t * sig_t) / (f_t * f_t) +
                     (tau_lt * tau_lt) / (f_v * f_v);

  return OrthotropicStressResult{
      .effective_e_x_pa = e_x_eff,
      .effective_g_lt_pa = g_lt,
      .sigma_xx_pa = sig_xx,
      .sigma_yy_pa = sig_yy,
      .tau_xy_pa = tau_xy,
      .tsai_wu_failure_index = std::sqrt(std::max(0.0, idx)),
  };
}

TimberBeamResult evaluateOrthotropicTimberBeam(
    const OrthotropicTimberSpec& spec,
    double span_m,
    double width_m,
    double height_m,
    double distributed_load_n_m) noexcept {
  const auto probe = evaluateOrthotropicTimberStress2D(spec, 1e-4, 0.0, 0.0);
  const double e_eff = probe.effective_e_x_pa;
  const double g_eff = probe.effective_g_lt_pa;
  const double k_str = moistureStrengthFactor(spec.moisture_content_pct);

  const double L = std::max(0.05, span_m);
  const double b = std::max(0.005, width_m);
  const double h = std::max(0.005, height_m);
  const double area = b * h;
  const double inertia = (b * h * h * h) / 12.0;
  const double self_q = spec.density_kg_m3 * kGravity * area;
  const double q = std::max(0.0, distributed_load_n_m) + self_q;

  // Simply-supported Timoshenko deflection: w = 5 q L^4 / (384 E I) + q L^2 / (8 kappa G A)
  const double w_bend = (5.0 * q * L * L * L * L) / (384.0 * e_eff * inertia);
  const double w_shear = (q * L * L) / (8.0 * (5.0 / 6.0) * g_eff * area);

  // Peak midspan bending stress & end-support shear stress
  const double m_max = (q * L * L) / 8.0;
  const double sigma_b = (6.0 * m_max) / (b * h * h);
  const double v_max = 0.5 * q * L;
  const double tau_max = (1.5 * v_max) / area;

  // Hankinson grain-angle strength interpolation between f_L and f_T
  const double th = spec.grain_angle_deg * (kPi / 180.0);
  const double f_l = spec.bending_strength_l_pa * k_str;
  const double f_t = spec.tensile_strength_t_pa * k_str;
  const double f_v = spec.shear_strength_lt_pa * k_str;
  const double f_eff = (f_l * f_t) / std::max(1.0, f_l * std::sin(th) * std::sin(th) + f_t * std::cos(th) * std::cos(th));

  const double sf_b = (sigma_b > 1.0) ? (f_eff / sigma_b) : 100.0;
  const double sf_v = (tau_max > 1.0) ? (f_v / tau_max) : 100.0;
  const double sf = std::min(sf_b, sf_v);

  return TimberBeamResult{
      .effective_e_pa = e_eff,
      .max_deflection_m = w_bend + w_shear,
      .max_bending_stress_pa = sigma_b,
      .max_shear_stress_pa = tau_max,
      .safety_factor = sf,
      .failure_predicted = (sf < 1.0),
  };
}

// ============================================================================
// 2. Hyperelastic Neo-Hookean + Ogden-Roxburgh Mullins Elastomer
// ============================================================================

RubberUniaxialState evaluateMullinsRubberUniaxial(
    const HyperelasticRubberSpec& spec,
    double stretch_lambda,
    double& w_max_j_m3) noexcept {
  const double lam = std::clamp(stretch_lambda, 0.25, 8.0);
  const double mu = std::max(1.0e3, spec.mu_pa);

  // Incompressible Neo-Hookean strain energy W = (mu/2) * (lambda^2 + 2/lambda - 3)
  const double w = 0.5 * mu * (lam * lam + 2.0 / lam - 3.0);
  if (w > w_max_j_m3) {
    w_max_j_m3 = w;
  }

  // Ogden-Roxburgh (1999) Mullins softening factor eta in (0, 1]
  const double r = std::max(1.05, spec.mullins_r);
  const double denom = std::max(1.0, spec.mullins_m_pa + spec.mullins_beta * w_max_j_m3);
  const double arg = std::max(0.0, w_max_j_m3 - w) / denom;
  const double eta = std::clamp(1.0 - (1.0 / r) * std::erf(arg), 0.1, 1.0);

  // Nominal (1st Piola-Kirchhoff) & True (Cauchy) uniaxial stress
  const double p_nom = eta * mu * (lam - 1.0 / (lam * lam));
  const double sig_true = lam * p_nom;

  return RubberUniaxialState{
      .stretch_lambda = lam,
      .strain_energy_j_m3 = w,
      .mullins_eta = eta,
      .engineering_stress_pa = p_nom,
      .true_stress_pa = sig_true,
  };
}

std::array<double, 4> evaluateNeoHookeanPiola2D(
    const std::array<double, 4>& F,
    double mu_pa,
    double lambda_pa,
    double mullins_eta) noexcept {
  const double det = std::max(0.05, F[0] * F[3] - F[1] * F[2]);
  const double inv_det = 1.0 / det;
  // F^{-T} for 2x2 row-major matrix F = [f0, f1; f2, f3]
  const double fit0 = F[3] * inv_det;
  const double fit1 = -F[2] * inv_det;
  const double fit2 = -F[1] * inv_det;
  const double fit3 = F[0] * inv_det;

  const double ln_j = std::log(det);
  const double eta = std::clamp(mullins_eta, 0.05, 1.0);
  return {
      eta * (mu_pa * (F[0] - fit0) + lambda_pa * ln_j * fit0),
      eta * (mu_pa * (F[1] - fit1) + lambda_pa * ln_j * fit1),
      eta * (mu_pa * (F[2] - fit2) + lambda_pa * ln_j * fit2),
      eta * (mu_pa * (F[3] - fit3) + lambda_pa * ln_j * fit3),
  };
}

// ============================================================================
// 3. Coupled 2D Fourier Heat Conduction + Laser / Soldering Thermal Stress
// ============================================================================

CoupledThermomechanical2DSolver::CoupledThermomechanical2DSolver(
    const MaterialSpec& mat,
    const Thermomechanical2DConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.nx = std::max(4, cfg_.nx);
  cfg_.ny = std::max(4, cfg_.ny);
  dx_m_ = cfg_.width_m / static_cast<double>(cfg_.nx);
  dy_m_ = cfg_.height_m / static_cast<double>(cfg_.ny);
  const std::size_t n = static_cast<std::size_t>(cfg_.nx * cfg_.ny);
  temp_k_.assign(n, cfg_.ambient_temp_k);
  temp_next_k_.assign(n, cfg_.ambient_temp_k);
  stress_mpa_.assign(n, 0.0);
}

void CoupledThermomechanical2DSolver::setBeamPosition(double x_m, double y_m) noexcept {
  cfg_.beam_x_m = std::clamp(x_m, 0.0, cfg_.width_m);
  cfg_.beam_y_m = std::clamp(y_m, 0.0, cfg_.height_m);
}

double CoupledThermomechanical2DSolver::computeStableSubstepDt() const noexcept {
  const double k = std::max(0.1, mat_.thermal_conductivity_w_mk);
  const double rho_cp = std::max(1000.0, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double alpha_th = k / rho_cp;
  const double h2 = 1.0 / (1.0 / (dx_m_ * dx_m_) + 1.0 / (dy_m_ * dy_m_));
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.25 : 0.40;
  return cfl * h2 / std::max(1e-12, alpha_th);
}

ThermomechanicalSummary2D CoupledThermomechanical2DSolver::step(double dt_s) {
  const double dt_stable = computeStableSubstepDt();
  const int substeps = std::max(1, static_cast<int>(std::ceil(dt_s / dt_stable)));
  const double sdt = dt_s / static_cast<double>(substeps);

  const int nx = cfg_.nx;
  const int ny = cfg_.ny;
  const double k_th = std::max(0.1, mat_.thermal_conductivity_w_mk);
  const double rho_cp = std::max(1000.0, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double inv_dx2 = 1.0 / (dx_m_ * dx_m_);
  const double inv_dy2 = 1.0 / (dy_m_ * dy_m_);
  const double thick = std::max(1e-4, cfg_.thickness_m);
  const double r0 = std::max(2e-4, cfg_.spot_radius_m);
  const double inv_r02 = 1.0 / (r0 * r0);
  const double q_peak = (2.0 * cfg_.source_absorptivity * cfg_.source_power_w) / (kPi * r0 * r0 * thick);
  const double t_amb = cfg_.ambient_temp_k;
  const double t_amb4 = t_amb * t_amb * t_amb * t_amb;

  for (int sub = 0; sub < substeps; ++sub) {
    // Advance scanning beam position along X (wrapping softly if kept within plate)
    cfg_.beam_x_m += cfg_.scan_speed_x_m_s * sdt;
    if (cfg_.beam_x_m > cfg_.width_m - 0.5 * r0) {
      cfg_.beam_x_m = cfg_.width_m - 0.5 * r0;
    }

    for (int iy = 0; iy < ny; ++iy) {
      const double y = (static_cast<double>(iy) + 0.5) * dy_m_;
      const double dy_b = y - cfg_.beam_y_m;
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t id = static_cast<std::size_t>(iy * nx + ix);
        const double tc = temp_k_[id];

        // Insulated (zero-flux Neumann) edges at plate perimeter
        const double tl = temp_k_[static_cast<std::size_t>(iy * nx + std::max(0, ix - 1))];
        const double tr = temp_k_[static_cast<std::size_t>(iy * nx + std::min(nx - 1, ix + 1))];
        const double td = temp_k_[static_cast<std::size_t>(std::max(0, iy - 1) * nx + ix)];
        const double tu = temp_k_[static_cast<std::size_t>(std::min(ny - 1, iy + 1) * nx + ix)];

        const double lap = (tl - 2.0 * tc + tr) * inv_dx2 + (td - 2.0 * tc + tu) * inv_dy2;

        // Focused Beer-Lambert Gaussian laser / soldering iron heat input
        const double x = (static_cast<double>(ix) + 0.5) * dx_m_;
        const double dx_b = x - cfg_.beam_x_m;
        const double r2 = dx_b * dx_b + dy_b * dy_b;
        const double q_src = (r2 < 12.0 * r0 * r0) ? (q_peak * std::exp(-2.0 * r2 * inv_r02)) : 0.0;

        // Two-sided surface convection + Stefan-Boltzmann radiation loss
        const double tc4 = tc * tc * tc * tc;
        const double q_loss = (2.0 / thick) * (cfg_.convection_h_w_m2k * (tc - t_amb) +
                                               cfg_.surface_emissivity * kStefanBoltzmann * (tc4 - t_amb4));

        const double dT = ((k_th * lap + q_src - q_loss) / rho_cp) * sdt;
        temp_next_k_[id] = std::clamp(tc + dT, 200.0, 5000.0);
      }
    }
    temp_k_.swap(temp_next_k_);
    time_s_ += sdt;
  }

  // Couple live temperature field to biaxial constrained thermal stress
  const double E = std::max(1.0e6, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.0, 0.48);
  const double biaxial_coeff = ((E * cfg_.thermal_expansion_1_k) / (1.0 - nu)) * 1.0e-6;
  for (std::size_t i = 0; i < temp_k_.size(); ++i) {
    // Molten liquid relieves deviatoric thermal stress
    const double dt_eff = std::max(0.0, std::min(temp_k_[i], cfg_.melt_temp_k) - t_amb);
    stress_mpa_[i] = biaxial_coeff * dt_eff;
  }

  return summarize(substeps);
}

ThermomechanicalSummary2D CoupledThermomechanical2DSolver::summarize(int substeps) const noexcept {
  ThermomechanicalSummary2D out{};
  out.time_s = time_s_;
  out.substeps_executed = substeps;
  out.beam_x_m = cfg_.beam_x_m;
  out.beam_y_m = cfg_.beam_y_m;

  double sum_t = 0.0;
  for (std::size_t i = 0; i < temp_k_.size(); ++i) {
    const double tk = temp_k_[i];
    sum_t += tk;
    out.peak_temp_k = std::max(out.peak_temp_k, tk);
    out.peak_thermal_stress_mpa = std::max(out.peak_thermal_stress_mpa, stress_mpa_[i]);
    if (tk >= cfg_.melt_temp_k) ++out.melted_cells;
  }
  if (!temp_k_.empty()) {
    out.mean_temp_k = sum_t / static_cast<double>(temp_k_.size());
  }
  out.melt_pool_active = (out.melted_cells > 0);
  out.pcb_delamination_risk = (out.peak_temp_k >= 413.15);
  return out;
}

}  // namespace ms
