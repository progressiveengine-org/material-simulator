// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/manufacturing_fibers_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

// ============================================================================
// 1. Realistic Metal Milling & Merchant-Oxley Chip Formation
// ============================================================================

MetalCuttingResult evaluateMetalCutting(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const MetalCuttingSpec& spec) noexcept {
  MetalCuttingResult out{};
  constexpr double kDeg = std::numbers::pi / 180.0;
  constexpr double kSqrt3 = 1.7320508075688772;

  const double v_c = std::max(0.05, spec.cutting_speed_m_s);
  const double h_u = std::max(1e-5, spec.feed_per_tooth_m);
  const double b = std::max(1e-4, spec.axial_depth_m);
  const double gamma = std::clamp(spec.rake_angle_deg, -15.0, 28.0) * kDeg;
  const double mu = std::clamp(spec.friction_coeff, 0.05, 1.2);
  const double beta = std::atan(mu);

  // Merchant minimum-energy shear plane angle phi
  const double phi = std::clamp(0.25 * std::numbers::pi + 0.5 * gamma - 0.5 * beta, 12.0 * kDeg, 48.0 * kDeg);
  const double sin_phi = std::sin(phi);
  const double cos_pg = std::max(0.15, std::cos(phi - gamma));

  out.shear_angle_deg = phi / kDeg;
  out.chip_compression_ratio = sin_phi / cos_pg;

  // Primary shear zone strain & adiabatic strain rate
  const double gamma_sh = std::cos(gamma) / std::max(1e-4, sin_phi * cos_pg);
  const double eps_eq = gamma_sh / kSqrt3;
  const double shear_zone_thick = std::max(5e-6, 0.15 * h_u);
  const double eps_dot = (v_c * std::cos(gamma)) / (shear_zone_thick * cos_pg);
  out.shear_strain = gamma_sh;
  out.shear_strain_rate_s1 = eps_dot;

  // Boothroyd / Loewen-Shaw thermal partition fraction R_th entering the chip
  const double rho = std::max(100.0, mat.density_kg_m3);
  const double cp = std::max(100.0, mat.specific_heat_j_kgk);
  const double k_th = std::max(0.5, mat.thermal_conductivity_w_mk);
  const double alpha_th = k_th / (rho * cp);
  const double thermal_num = (v_c * h_u) / std::max(1e-9, alpha_th);
  const double r_part = 1.0 / (1.0 + 1.328 * std::sqrt(std::max(1e-6, gamma_sh / std::max(1e-3, thermal_num))));

  // Coupled iterative Johnson-Cook flow stress & Taylor-Quinney adiabatic shear heating
  double t_shear = PhysicalInvariants::kDefaultAmbientK;
  double k_ab = jc.flowStressPa(eps_eq, eps_dot, t_shear) / kSqrt3;
  for (int it = 0; it < 5; ++it) {
    const double dt_sh = (0.90 * r_part * k_ab * gamma_sh) / (rho * cp);
    t_shear = std::min(jc.T_melt_k - 15.0, PhysicalInvariants::kDefaultAmbientK + dt_sh);
    k_ab = std::max(20.0e6, jc.flowStressPa(eps_eq, eps_dot, t_shear) / kSqrt3);
  }
  out.shear_zone_temp_k = t_shear;

  // Tangential cutting force F_c and thrust force F_t
  const double denom_m = std::max(0.15, sin_phi * std::cos(phi + beta - gamma));
  const double f_c = (k_ab * b * h_u * std::cos(beta - gamma)) / denom_m;
  const double f_t = f_c * std::tan(beta - gamma);

  out.cutting_force_n = std::max(0.0, f_c);
  out.thrust_force_n = f_t;
  out.cutting_power_w = out.cutting_force_n * v_c;
  out.specific_cutting_energy_j_m3 = out.cutting_force_n / (b * h_u);

  // Secondary tool-chip sliding friction flash temperature rise
  const double v_chip = v_c * out.chip_compression_ratio;
  const double f_friction = f_c * std::sin(gamma) + std::abs(f_t) * std::cos(gamma);
  const double contact_len = std::max(2e-4, 2.2 * h_u / std::max(0.2, out.chip_compression_ratio));
  const double dt_sec =
      (0.65 * std::max(0.0, f_friction) * v_chip) /
      (b * std::sqrt(std::max(1.0, k_th * rho * cp * v_chip * contact_len)));
  out.tool_chip_temp_k = std::min(jc.T_melt_k, t_shear + dt_sec);

  // Recht (1964) adiabatic shear instability / saw-tooth chip segmentation index
  const double dt_norm = (t_shear - PhysicalInvariants::kDefaultAmbientK) / std::max(100.0, jc.T_melt_k - PhysicalInvariants::kDefaultAmbientK);
  const double diff_guard = std::clamp(std::sqrt(alpha_th / 1.0e-5), 0.35, 3.0);
  out.serration_index = (dt_norm * 2.8) / diff_guard;
  out.serrated_chip = (out.serration_index >= 0.85);
  out.spark_emission = (out.tool_chip_temp_k >= 950.0) && (jc.T_melt_k >= 1300.0);

  // Altintas-Budak analytical chatter stability critical axial depth b_lim
  const double k_t = std::max(1.0e8, out.specific_cutting_energy_j_m3);
  const double flutes_eff = std::max(1.0, 0.5 * static_cast<double>(std::max(1, spec.flute_count)));
  out.chatter_limit_depth_m =
      (2.0 * std::max(1e5, spec.spindle_stiffness_n_m) * std::max(0.005, spec.damping_ratio) * (1.0 + spec.damping_ratio)) /
      (k_t * flutes_eff);
  out.chatter_unstable = (b > out.chatter_limit_depth_m);

  // Extended Taylor carbide flank tool-life equation V * T^n = C (v in m/min)
  const double v_m_min = v_c * 60.0;
  const double c_taylor = (jc.A_pa > 900e6) ? 140.0 : ((jc.A_pa > 600e6) ? 260.0 : 650.0);
  const double n_taylor = (jc.A_pa > 900e6) ? 0.22 : 0.28;
  out.taylor_tool_life_min = std::clamp(std::pow(c_taylor / std::max(5.0, v_m_min), 1.0 / n_taylor), 0.5, 480.0);
  return out;
}

MetalMillingWorkpieceSolver::MetalMillingWorkpieceSolver(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const MetalCuttingSpec& spec,
    double width_m,
    double height_m,
    int nx)
    : mat_(mat),
      jc_(jc),
      spec_(spec),
      width_m_(std::max(0.02, width_m)),
      initial_height_m_(std::max(0.01, height_m)) {
  const int n = std::clamp(nx, 24, 200);
  dx_m_ = width_m_ / static_cast<double>(n);
  tool_x_m_ = 0.008;
  tool_bottom_y_m_ = std::max(0.004, initial_height_m_ - std::max(0.001, spec_.axial_depth_m));
  heights_m_.assign(static_cast<std::size_t>(n), initial_height_m_);
  temps_k_.assign(static_cast<std::size_t>(n), PhysicalInvariants::kDefaultAmbientK);
  plastic_strain_.assign(static_cast<std::size_t>(n), 0.0);
  last_cut_ = evaluateMetalCutting(mat_, jc_, spec_);
}

MillingWorkpieceSummary MetalMillingWorkpieceSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 1e-4, 0.1);
  last_cut_ = evaluateMetalCutting(mat_, jc_, spec_);

  // Feed velocity v_f = f_z * z * (v_c / (pi * D))
  const double rpm_rps = spec_.cutting_speed_m_s / (std::numbers::pi * std::max(0.002, spec_.tool_diameter_m));
  const double feed_v = std::max(0.002, spec_.feed_per_tooth_m * static_cast<double>(std::max(1, spec_.flute_count)) * rpm_rps);
  const double r_tool = 0.5 * std::max(0.002, spec_.tool_diameter_m);

  tool_x_m_ += feed_v * dt;
  if (tool_x_m_ > width_m_ - r_tool) {
    tool_x_m_ = width_m_ - r_tool;
  }

  // Physically carve metal columns intersecting the phantom end-mill envelope
  double step_removed = 0.0;
  const std::size_t n = heights_m_.size();
  for (std::size_t i = 0; i < n; ++i) {
    const double cx = (static_cast<double>(i) + 0.5) * dx_m_;
    const double dx = cx - tool_x_m_;
    if (std::abs(dx) <= r_tool) {
      const double y_cut = tool_bottom_y_m_;
      if (heights_m_[i] > y_cut) {
        const double dh = heights_m_[i] - y_cut;
        heights_m_[i] = y_cut;
        step_removed += dh * dx_m_ * spec_.axial_depth_m;
        // Partition residual cutting heat into freshly milled surface (fraction 1 - R_th ~ 25%)
        const double target_surf_t =
            PhysicalInvariants::kDefaultAmbientK + 0.35 * (last_cut_.tool_chip_temp_k - PhysicalInvariants::kDefaultAmbientK);
        temps_k_[i] = std::max(temps_k_[i], target_surf_t);
        plastic_strain_[i] = std::max(plastic_strain_[i], 0.30 * last_cut_.shear_strain);
      }
    }
  }
  removed_volume_m3_ += step_removed;

  // 1D Fourier surface thermal conduction along machined workpiece + convective cooling
  const double alpha = mat_.thermal_conductivity_w_mk / std::max(1000.0, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double dt_diff = 0.4 * dx_m_ * dx_m_ / std::max(1e-7, alpha);
  const int sub = std::clamp(static_cast<int>(std::ceil(dt / dt_diff)), 1, 20);
  const double sdt = dt / static_cast<double>(sub);
  std::vector<double> next_t = temps_k_;
  for (int s = 0; s < sub; ++s) {
    for (std::size_t i = 0; i < n; ++i) {
      const double tl = temps_k_[i > 0 ? i - 1 : 0];
      const double tr = temps_k_[i + 1 < n ? i + 1 : n - 1];
      const double tc = temps_k_[i];
      const double lap = (tl - 2.0 * tc + tr) / (dx_m_ * dx_m_);
      const double cool = 3.5 * (tc - PhysicalInvariants::kDefaultAmbientK);
      next_t[i] = std::max(PhysicalInvariants::kDefaultAmbientK, tc + (alpha * lap - cool) * sdt);
    }
    temps_k_.swap(next_t);
  }

  // Spawn curling chips & sparks whenever metal is actively removed
  if (step_removed > 0.0) {
    chip_accum_ += 1.0;
    const int spawn_n = std::clamp(static_cast<int>(chip_accum_), 1, 3);
    chip_accum_ = 0.0;
    for (int k = 0; k < spawn_n; ++k) {
      MillingChipParticle c{};
      c.x_m = tool_x_m_ + 0.4 * r_tool;
      c.y_m = tool_bottom_y_m_ + 0.002;
      const double ang = 0.45 + 0.25 * static_cast<double>(k);
      const double spd = 0.45 * spec_.cutting_speed_m_s * (1.0 + 0.15 * static_cast<double>(k));
      c.vx_m_s = spd * std::cos(ang);
      c.vy_m_s = spd * std::sin(ang);
      c.temperature_k = last_cut_.tool_chip_temp_k;
      c.serrated = last_cut_.serrated_chip;
      c.is_spark = last_cut_.spark_emission && (k == spawn_n - 1);
      chips_.push_back(c);
    }
  }

  // Advect ballistic chips with gravity & air drag
  for (auto& c : chips_) {
    c.vy_m_s -= PhysicalInvariants::kDefaultGravityMS2 * dt;
    c.vx_m_s *= std::exp(-1.5 * dt);
    c.x_m += c.vx_m_s * dt;
    c.y_m += c.vy_m_s * dt;
    c.temperature_k = std::max(PhysicalInvariants::kDefaultAmbientK, c.temperature_k - 180.0 * dt);
  }
  if (chips_.size() > 120) {
    chips_.erase(chips_.begin(), chips_.begin() + static_cast<std::ptrdiff_t>(chips_.size() - 120));
  }

  MillingWorkpieceSummary sum{};
  sum.tool_x_m = tool_x_m_;
  sum.tool_bottom_y_m = tool_bottom_y_m_;
  sum.removed_volume_mm3 = removed_volume_m3_ * 1.0e9;
  sum.active_chips = chips_.size();
  sum.cutting = last_cut_;
  for (std::size_t i = 0; i < n; ++i) {
    sum.peak_workpiece_temp_k = std::max(sum.peak_workpiece_temp_k, temps_k_[i]);
    sum.max_surface_plastic_strain = std::max(sum.max_surface_plastic_strain, plastic_strain_[i]);
  }
  return sum;
}

// ============================================================================
// 2. Press Brake V-Die Sheet Metal Springback & Forming Limit
// ============================================================================

PressBrakeResult evaluatePressBrakeSpringback(
    const MaterialSpec& mat,
    const PressBrakeSpec& spec) noexcept {
  PressBrakeResult out{};
  const double t = std::max(1e-4, spec.sheet_thickness_m);
  const double ri = std::max(0.2 * t, spec.inside_radius_m);
  const double L = std::max(0.01, spec.bend_length_m);
  const double W = std::max(4.0 * t, spec.v_die_opening_m);
  const double theta = std::clamp(spec.target_angle_deg, 5.0, 175.0);

  out.outer_fiber_strain = t / (2.0 * ri + t);
  out.crack_risk_index = out.outer_fiber_strain / std::max(0.02, spec.fracture_strain);
  out.outer_bend_cracked = (out.crack_risk_index >= 1.0);

  // Gardiner springback formula: K_s = 4*(R_i*sigma_y/(E*t))^3 - 3*(R_i*sigma_y/(E*t)) + 1
  const double term = std::clamp((ri * mat.yield_strength_pa) / (std::max(1e6, mat.youngs_modulus_pa) * t), 0.0, 0.30);
  out.springback_factor_ks = std::clamp(4.0 * term * term * term - 3.0 * term + 1.0, 0.45, 1.0);
  out.springback_angle_deg = theta * (1.0 - out.springback_factor_ks) / out.springback_factor_ks;
  out.required_overbend_deg = theta + out.springback_angle_deg;

  // Air-bending tonnage: F = 1.33 * sigma_uts * L * t^2 / W
  out.bending_force_n = (1.33 * mat.ultimate_tensile_pa * L * t * t) / W;
  return out;
}

// ============================================================================
// 3. Discrete Cosserat Elastic Rod Rope & Anisotropic Paper
// ============================================================================

CosseratRopeSolver::CosseratRopeSolver(
    double length_m,
    double radius_m,
    double youngs_pa,
    double breaking_tension_n,
    int num_nodes)
    : breaking_tension_n_(std::max(10.0, breaking_tension_n)) {
  const int n = std::clamp(num_nodes, 6, 64);
  const double L = std::max(0.2, length_m);
  const double r = std::max(0.001, radius_m);
  rest_seg_m_ = L / static_cast<double>(n - 1);
  const double area = std::numbers::pi * r * r;
  const double inertia = 0.25 * std::numbers::pi * r * r * r * r;
  ea_n_ = std::max(100.0, youngs_pa * area);
  ei_nm2_ = std::max(1e-4, youngs_pa * inertia);
  gj_nm2_ = 0.75 * ei_nm2_;

  const double seg_mass = std::max(1e-3, 1150.0 * area * rest_seg_m_);
  nodes_.resize(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    auto& nd = nodes_[static_cast<std::size_t>(i)];
    nd.x = static_cast<double>(i) * rest_seg_m_;
    nd.y = 0.0;
    nd.inv_mass = (i == 0 || i == n - 1) ? 0.0 : (1.0 / seg_mass);
  }
}

CosseratRopeSummary CosseratRopeSolver::step(double dt_s, double center_load_n, double end_twist_rad) {
  const int sub = 16;
  const double sdt = std::clamp(dt_s, 1e-4, 0.05) / static_cast<double>(sub);
  const std::size_t n = nodes_.size();
  const std::size_t mid = n / 2;
  double max_tension = 0.0;

  for (int s = 0; s < sub; ++s) {
    std::vector<double> prev_x(n), prev_y(n);
    for (std::size_t i = 0; i < n; ++i) {
      prev_x[i] = nodes_[i].x;
      prev_y[i] = nodes_[i].y;
    }
    // External gravity + hanging load
    for (std::size_t i = 1; i + 1 < n; ++i) {
      if (nodes_[i].inv_mass <= 0.0) continue;
      double fy = -PhysicalInvariants::kDefaultGravityMS2 / nodes_[i].inv_mass;
      if (i == mid) fy -= center_load_n;
      nodes_[i].vy += fy * nodes_[i].inv_mass * sdt;
      nodes_[i].vx *= 0.992;
      nodes_[i].vy *= 0.992;
      nodes_[i].x += nodes_[i].vx * sdt;
      nodes_[i].y += nodes_[i].vy * sdt;
    }

    // XPBD axial stretch projection
    const double alpha_stretch = rest_seg_m_ / (ea_n_ * sdt * sdt);
    for (int iter = 0; iter < 8; ++iter) {
      for (std::size_t i = 0; i + 1 < n; ++i) {
        if (snapped_ && i == mid) continue;
        auto& a = nodes_[i];
        auto& b = nodes_[i + 1];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double dist = std::hypot(dx, dy);
        if (dist < 1e-9) continue;
        const double c = dist - rest_seg_m_;
        const double w_sum = a.inv_mass + b.inv_mass;
        if (w_sum <= 0.0) continue;
        const double dl = -c / (w_sum + alpha_stretch);
        const double nx = dx / dist;
        const double ny = dy / dist;
        a.x -= a.inv_mass * dl * nx;
        a.y -= a.inv_mass * dl * ny;
        b.x += b.inv_mass * dl * nx;
        b.y += b.inv_mass * dl * ny;
      }
    }

    // Update XPBD velocities and evaluate converged physical segment tension
    for (std::size_t i = 1; i + 1 < n; ++i) {
      nodes_[i].vx = (nodes_[i].x - prev_x[i]) / sdt;
      nodes_[i].vy = (nodes_[i].y - prev_y[i]) / sdt;
    }
    for (std::size_t i = 0; i + 1 < n; ++i) {
      if (snapped_ && i == mid) continue;
      const double dist = std::hypot(nodes_[i + 1].x - nodes_[i].x, nodes_[i + 1].y - nodes_[i].y);
      const double tension = std::max(0.0, ea_n_ * ((dist - rest_seg_m_) / rest_seg_m_));
      max_tension = std::max(max_tension, tension);
      if (tension > breaking_tension_n_) snapped_ = true;
    }
  }

  CosseratRopeSummary out{};
  out.max_tension_n = max_tension;
  out.snapped = snapped_;
  const double total_len = rest_seg_m_ * static_cast<double>(n - 1);
  out.twist_energy_j = 0.5 * gj_nm2_ * (end_twist_rad * end_twist_rad) / std::max(0.1, total_len);
  for (const auto& nd : nodes_) {
    out.max_sag_m = std::max(out.max_sag_m, -nd.y);
  }
  return out;
}

AnisotropicPaperResult evaluateAnisotropicPaperTear(const AnisotropicPaperSpec& spec) noexcept {
  AnisotropicPaperResult out{};
  constexpr double kDeg = std::numbers::pi / 180.0;
  const double rh = std::clamp(spec.relative_humidity_pct, 10.0, 95.0);
  // Cellulose hydrogen-bond moisture softening above 30% RH
  out.moisture_softening_factor = std::clamp(1.0 - 0.0085 * std::max(0.0, rh - 30.0), 0.35, 1.05);

  const double th = spec.tear_direction_deg * kDeg;
  const double c2 = std::cos(th) * std::cos(th);
  const double s2 = std::sin(th) * std::sin(th);
  const double e_md = std::max(1e8, spec.e_md_pa) * out.moisture_softening_factor;
  const double e_cd = std::max(1e8, spec.e_cd_pa) * out.moisture_softening_factor;
  out.effective_modulus_pa = 1.0 / ((c2 / e_md) + (s2 / e_cd));

  // Elmendorf Mode-III tearing resistance (stronger tearing across MD fibers than along MD)
  const double base_tear_per_mm = (5.2 + 1.8 * s2) * out.moisture_softening_factor;
  out.elmendorf_tear_force_n = base_tear_per_mm * (std::max(1e-5, spec.thickness_m) * 1000.0);

  // Permanent elastoplastic fold crease retention increases with fold angle and humidity
  const double fold = std::clamp(spec.fold_angle_deg, 0.0, 180.0);
  const double plast_frac = std::clamp(0.32 + 0.004 * std::max(0.0, rh - 30.0) + 0.002 * fold, 0.25, 0.88);
  out.permanent_crease_angle_deg = fold * plast_frac;
  return out;
}

}  // namespace ms
