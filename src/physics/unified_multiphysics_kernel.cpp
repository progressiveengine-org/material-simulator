// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/unified_multiphysics_kernel.h"

#include <algorithm>
#include <cmath>

namespace ms {

UnifiedMultiphysicsKernel::UnifiedMultiphysicsKernel(
    const MaterialSpec& mat,
    const UnifiedMultiphysicsConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.nx = std::clamp(cfg_.nx, 8, 96);
  cfg_.ny = std::clamp(cfg_.ny, 6, 64);
  cfg_.length_m = std::max(0.02, cfg_.length_m);
  cfg_.height_m = std::max(0.01, cfg_.height_m);
  cfg_.em_power_w = std::clamp(cfg_.em_power_w, 0.0, 25000.0);
  cfg_.mechanical_load_mpa = std::clamp(cfg_.mechanical_load_mpa, 0.0, 2500.0);
  dx_ = cfg_.length_m / static_cast<double>(cfg_.nx);
  dy_ = cfg_.height_m / static_cast<double>(cfg_.ny);
  reset();
}

void UnifiedMultiphysicsKernel::reset() {
  const std::size_t n = static_cast<std::size_t>(cfg_.nx * cfg_.ny);
  temp_k_.assign(n, PhysicalInvariants::kDefaultAmbientK);
  temp_next_k_ = temp_k_;
  stress_mpa_.assign(n, 0.0);
  damage_.assign(n, 0.0);
  state_ = UnifiedMultiphysicsState{};
}

UnifiedMultiphysicsState UnifiedMultiphysicsKernel::step(double dt_s) {
  const int nx = cfg_.nx;
  const int ny = cfg_.ny;
  const double rho_cp = std::max(1.0e5, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double k0 = std::max(0.5, mat_.thermal_conductivity_w_mk);
  const double alpha_th = k0 / rho_cp;
  const double h_min = std::min(dx_, dy_);
  const double dt_diff = 0.20 * (h_min * h_min) / std::max(1e-9, alpha_th);
  const double dt_target = std::max(1.0e-5, dt_s);
  const int sub_mult = (cfg_.mode == SimulationMode::HighPrecision) ? 4 : 1;
  const int n_sub = std::clamp(static_cast<int>(std::ceil(dt_target / dt_diff)) * sub_mult, 1, 240);
  const double dt = dt_target / static_cast<double>(n_sub);

  const double t_melt = std::max(500.0, mat_.melting_or_decomp_k);
  const double t_amb = PhysicalInvariants::kDefaultAmbientK;
  const double e0_pa = std::max(1.0e8, mat_.youngs_modulus_pa);
  const double sy0_pa = std::max(1.0e6, mat_.yield_strength_pa);
  const double alpha_exp = 1.2e-5;  // Thermal expansion coefficient [1/K]
  const double thick_z = 0.008;
  const double r0 = 0.18 * cfg_.length_m;
  const double cx = 0.5 * cfg_.length_m;
  const double cy = 0.65 * cfg_.height_m;
  const double q_peak = (2.0 * 0.62 * cfg_.em_power_w) / (3.14159265358979323846 * r0 * r0 * thick_z);

  auto idx = [nx](int ix, int iy) -> std::size_t {
    return static_cast<std::size_t>(iy * nx + ix);
  };

  for (int s = 0; s < n_sub; ++s) {
    temp_next_k_ = temp_k_;
    for (int iy = 0; iy < ny; ++iy) {
      const double y = (static_cast<double>(iy) + 0.5) * dy_;
      // Normalized bending fiber lever arm (top/bottom faces carry highest bending stress)
      const double bend_fac = 0.65 + 0.70 * std::abs((y / cfg_.height_m) - 0.5) * 2.0;
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t id = idx(ix, iy);
        const double x = (static_cast<double>(ix) + 0.5) * dx_;
        const double tc = temp_k_[id];
        const double dmg = damage_[id];

        // 1. Damage-degraded thermal conductivity k_eff = (1 - 0.9*D)^2 * k0 (cracks block heat flow!)
        const double deg = std::max(0.08, (1.0 - 0.9 * dmg) * (1.0 - 0.9 * dmg));
        const double tl = temp_k_[idx(std::max(0, ix - 1), iy)];
        const double tr = temp_k_[idx(std::min(nx - 1, ix + 1), iy)];
        const double td = temp_k_[idx(ix, std::max(0, iy - 1))];
        const double tu = temp_k_[idx(ix, std::min(ny - 1, iy + 1))];
        const double lap = (tl - 2.0 * tc + tr) / (dx_ * dx_) + (td - 2.0 * tc + tu) / (dy_ * dy_);

        // 2. Electromagnetic Joule/Eddy volumetric heating modulated by temperature resistivity & damage
        const double r2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
        const double t_res_fac = 1.0 / (1.0 + 0.0012 * std::max(0.0, tc - t_amb));
        const double q_em = q_peak * std::exp(-2.0 * r2 / (r0 * r0)) * deg * t_res_fac;
        const double q_loss = (2.0 / thick_z) * (22.0 * (tc - t_amb) + 0.35 * 5.670374e-8 * (std::pow(tc, 4) - std::pow(t_amb, 4)));

        const double t_new = std::clamp(tc + ((k0 * deg * lap + q_em - q_loss) / rho_cp) * dt, 250.0, t_melt + 300.0);
        temp_next_k_[id] = t_new;

        // 3. Coupled Thermo-Mechanical Stress with Thermal Softening E(T) & Johnson-Cook sigma_y(T)
        const double t_star = std::clamp((t_new - t_amb) / std::max(100.0, t_melt - t_amb), 0.0, 0.98);
        const double e_eff = e0_pa * (1.0 - 0.45 * t_star) * deg;
        const double sy_eff = sy0_pa * (1.0 - std::pow(t_star, 1.05));

        const double sig_mech = cfg_.mechanical_load_mpa * 1.0e6 * bend_fac * (1.0 + 0.35 * std::exp(-r2 / (r0 * r0)));
        const double sig_therm = 0.38 * e_eff * alpha_exp * std::max(0.0, t_new - t_amb);
        const double sig_vm = std::hypot(sig_mech, sig_therm);
        stress_mpa_[id] = sig_vm * 1e-6;

        // 4. Irreversible Fracture / Creep-Damage Coupling when sigma_vm exceeds thermally softened yield
        if (sig_vm > sy_eff) {
          const double over = (sig_vm - sy_eff) / std::max(1.0e6, sy_eff);
          damage_[id] = std::clamp(dmg + 1.8 * over * dt, 0.0, 0.99);
        }
        state_.total_em_energy_j += q_em * (dx_ * dy_ * thick_z) * dt;
      }
    }
    temp_k_.swap(temp_next_k_);
    state_.time_s += dt;
    ++state_.coupled_steps;
  }

  // Summarize coupled multiphysics field state
  state_.peak_temp_k = t_amb;
  state_.max_von_mises_mpa = 0.0;
  state_.max_damage = 0.0;
  state_.fractured_cells = 0;
  double deg_sum = 0.0;
  double mean_strain = 0.0;
  for (std::size_t i = 0; i < temp_k_.size(); ++i) {
    state_.peak_temp_k = std::max(state_.peak_temp_k, temp_k_[i]);
    state_.max_von_mises_mpa = std::max(state_.max_von_mises_mpa, stress_mpa_[i]);
    state_.max_damage = std::max(state_.max_damage, damage_[i]);
    if (damage_[i] >= 0.50) ++state_.fractured_cells;
    const double d_rem = std::max(0.05, (1.0 - damage_[i]) * (1.0 - damage_[i]));
    deg_sum += d_rem;
    mean_strain += (stress_mpa_[i] * 1.0e6) / std::max(1.0e8, e0_pa * d_rem)
                 + alpha_exp * std::max(0.0, temp_k_[i] - t_amb);
  }
  const double inv_n = 1.0 / static_cast<double>(std::max<std::size_t>(1, temp_k_.size()));
  state_.degraded_stiffness_pct = 100.0 * (deg_sum * inv_n);
  state_.max_displacement_mm = (mean_strain * inv_n) * cfg_.length_m * 1000.0;
  return state_;
}

UnifiedMultiphysicsState UnifiedMultiphysicsKernel::runToHorizon() {
  reset();
  const int chunks = (cfg_.mode == SimulationMode::HighPrecision) ? 16 : 8;
  const double dt = cfg_.total_time_s / static_cast<double>(chunks);
  UnifiedMultiphysicsState st{};
  for (int k = 0; k < chunks; ++k) st = step(dt);
  return st;
}

std::size_t UnifiedMultiphysicsKernel::packCoupledField(float* out_buf, std::size_t max_cells) const noexcept {
  if (out_buf == nullptr || max_cells == 0) return 0;
  const std::size_t count = std::min(max_cells, temp_k_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t o = i * 3;
    out_buf[o + 0] = static_cast<float>(temp_k_[i]);
    out_buf[o + 1] = static_cast<float>(stress_mpa_[i]);
    out_buf[o + 2] = static_cast<float>(damage_[i]);
  }
  return count;
}

FidelityErrorReport evaluateMultiphysicsErrorBounds(
    const MaterialSpec& mat,
    const UnifiedMultiphysicsConfig& base_cfg) {
  FidelityErrorReport rep{};

  UnifiedMultiphysicsConfig rt_cfg = base_cfg;
  rt_cfg.mode = SimulationMode::RealTime;
  UnifiedMultiphysicsKernel rt_kernel(mat, rt_cfg);
  rep.realtime_state = rt_kernel.runToHorizon();

  UnifiedMultiphysicsConfig hp_cfg = base_cfg;
  hp_cfg.mode = SimulationMode::HighPrecision;
  hp_cfg.nx = std::min(64, base_cfg.nx * 2);
  hp_cfg.ny = std::min(40, base_cfg.ny * 2);
  UnifiedMultiphysicsKernel hp_kernel(mat, hp_cfg);
  rep.precision_state = hp_kernel.runToHorizon();

  // Compute rigorous relative error percentages & 2nd-order Richardson extrapolated value
  const double dt_rt = std::max(1.0, rep.realtime_state.peak_temp_k - PhysicalInvariants::kDefaultAmbientK);
  const double dt_hp = std::max(1.0, rep.precision_state.peak_temp_k - PhysicalInvariants::kDefaultAmbientK);
  rep.temp_rel_error_pct = 100.0 * std::abs(dt_rt - dt_hp) / std::max(1.0, dt_hp);

  const double s_hp = std::max(1.0, rep.precision_state.max_von_mises_mpa);
  rep.stress_rel_error_pct = 100.0 * std::abs(rep.realtime_state.max_von_mises_mpa - s_hp) / s_hp;
  rep.damage_abs_error = std::abs(rep.realtime_state.max_damage - rep.precision_state.max_damage);
  rep.max_combined_error_pct = std::max(rep.temp_rel_error_pct, rep.stress_rel_error_pct);

  // 2nd-order spatial Richardson extrapolation: T_exact ~ (4*T_fine - T_coarse) / 3
  rep.richardson_extrapolated_temp_k =
      (4.0 * rep.precision_state.peak_temp_k - rep.realtime_state.peak_temp_k) / 3.0;

  if (rep.max_combined_error_pct < 3.0) {
    rep.confidence_tier = "VERIFIED (<3%)";
  } else if (rep.max_combined_error_pct < 10.0) {
    rep.confidence_tier = "ACCEPTABLE (<10%)";
  } else {
    rep.confidence_tier = "REFINE RECOMMENDED (>=10%)";
  }
  return rep;
}

}  // namespace ms
