// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/progressive_fracture_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace ms {

MasonryWallSimulator::MasonryWallSimulator(const MaterialSpec& brick_mat, const MasonryWallConfig& cfg)
    : mat_(brick_mat), cfg_(cfg) {
  const int cols = std::max(1, cfg_.cols);
  const int rows = std::max(1, cfg_.rows);
  const double brick_vol = cfg_.brick_length_m * cfg_.brick_height_m * cfg_.brick_depth_m;
  const double brick_mass = brick_vol * mat_.density_kg_m3;

  bricks_.reserve(static_cast<std::size_t>(cols * rows));
  initial_y_.reserve(static_cast<std::size_t>(cols * rows));

  for (int r = 0; r < rows; ++r) {
    const double stagger = (r % 2 == 1) ? (0.5 * cfg_.brick_length_m) : 0.0;
    for (int c = 0; c < cols; ++c) {
      const double cx = (static_cast<double>(c) + 0.5) * cfg_.brick_length_m + stagger;
      const double cy = (static_cast<double>(r) + 0.5) * cfg_.brick_height_m;
      bricks_.push_back(MasonryBrickState{
          .col = c,
          .row = r,
          .x_m = cx,
          .y_m = cy,
          .mass_kg = brick_mass,
          .grounded = (r == 0),
      });
      initial_y_.push_back(cy);
    }
  }

  const auto idx = [cols](int c, int r) -> std::size_t {
    return static_cast<std::size_t>(r * cols + c);
  };

  // Horizontal head joints within each row + vertical bed joints between adjacent rows
  const double head_area = cfg_.brick_height_m * cfg_.brick_depth_m;
  const double bed_area = cfg_.brick_length_m * cfg_.brick_depth_m;

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      if (c + 1 < cols) {
        bonds_.push_back(MortarBond{
            .brick_a = idx(c, r),
            .brick_b = idx(c + 1, r),
            .is_bed_joint = false,
            .contact_area_m2 = head_area,
            .tensile_strength_pa = cfg_.mortar_tensile_pa,
            .shear_cohesion_pa = cfg_.mortar_cohesion_pa,
            .friction_coeff = cfg_.mortar_friction,
        });
      }
      if (r + 1 < rows) {
        // Staggered running-bond overlap with brick directly above and offset neighbor
        bonds_.push_back(MortarBond{
            .brick_a = idx(c, r),
            .brick_b = idx(c, r + 1),
            .is_bed_joint = true,
            .contact_area_m2 = 0.5 * bed_area,
            .tensile_strength_pa = cfg_.mortar_tensile_pa,
            .shear_cohesion_pa = cfg_.mortar_cohesion_pa,
            .friction_coeff = cfg_.mortar_friction,
        });
        const int neighbor_c = (r % 2 == 0) ? (c - 1) : (c + 1);
        if (neighbor_c >= 0 && neighbor_c < cols) {
          bonds_.push_back(MortarBond{
              .brick_a = idx(c, r),
              .brick_b = idx(neighbor_c, r + 1),
              .is_bed_joint = true,
              .contact_area_m2 = 0.5 * bed_area,
              .tensile_strength_pa = cfg_.mortar_tensile_pa,
              .shear_cohesion_pa = cfg_.mortar_cohesion_pa,
              .friction_coeff = cfg_.mortar_friction,
          });
        }
      }
    }
  }
}

void MasonryWallSimulator::removeSupportBrick(int col, int row) {
  for (std::size_t i = 0; i < bricks_.size(); ++i) {
    if (bricks_[i].col == col && bricks_[i].row == row) {
      bricks_[i].crushed = true;
      bricks_[i].damage = 1.0;
      bricks_[i].grounded = false;
      for (auto& b : bonds_) {
        if (b.brick_a == i || b.brick_b == i) {
          b.broken = true;
          b.damage = 1.0;
        }
      }
    }
  }
}

MasonryStepSummary MasonryWallSimulator::step(double dt_s) {
  const double dt = std::clamp(dt_s, 1e-5, 0.05);
  const double g = PhysicalInvariants::kDefaultGravityMS2;
  const double bed_area = cfg_.brick_length_m * cfg_.brick_depth_m;
  const int rows = std::max(1, cfg_.rows);
  const int n_bricks = static_cast<int>(bricks_.size());

  // 1. Propagate vertical gravitational + top surcharge load from top row downward
  //    across intact bed joints (exact load path redistribution around broken joints).
  std::vector<double> vertical_force_n(static_cast<std::size_t>(n_bricks), 0.0);
  std::vector<double> lateral_force_n(static_cast<std::size_t>(n_bricks), 0.0);

  for (int i = 0; i < n_bricks; ++i) {
    if (bricks_[i].crushed) continue;
    double f_v = bricks_[i].mass_kg * g;
    if (bricks_[i].row == rows - 1 && cfg_.top_surcharge_pa > 0.0) {
      f_v += cfg_.top_surcharge_pa * bed_area;
    }
    vertical_force_n[i] = f_v;
    lateral_force_n[i] = bricks_[i].mass_kg * cfg_.lateral_accel_m_s2;
  }

  // Sweep top-down so upper brick loads transfer strictly through intact supporting bed joints
  for (int r = rows - 1; r >= 1; --r) {
    for (int i = 0; i < n_bricks; ++i) {
      if (bricks_[i].row != r || bricks_[i].crushed) continue;
      // Find intact supporting bed joints below brick i
      std::vector<std::size_t> supports;
      double total_area = 0.0;
      for (const auto& bond : bonds_) {
        if (bond.broken || !bond.is_bed_joint) continue;
        if (bond.brick_b == static_cast<std::size_t>(i) && !bricks_[bond.brick_a].crushed) {
          supports.push_back(bond.brick_a);
          total_area += bond.contact_area_m2;
        }
      }
      if (supports.empty() || total_area <= 0.0) {
        // Unsupported brick cantilevers via head joints (inducing tension/shear in head joints)
        continue;
      }
      for (const auto& bond : bonds_) {
        if (bond.broken || !bond.is_bed_joint) continue;
        if (bond.brick_b == static_cast<std::size_t>(i) && !bricks_[bond.brick_a].crushed) {
          const double w = bond.contact_area_m2 / total_area;
          vertical_force_n[bond.brick_a] += vertical_force_n[i] * w;
          lateral_force_n[bond.brick_a] += lateral_force_n[i] * w;
        }
      }
    }
  }

  // 2. Evaluate per-brick compressive/shear stress, safety factors, and crushing failure
  double min_sf = std::numeric_limits<double>::infinity();
  double max_comp = 0.0;
  std::size_t crushed_count = 0;

  for (int i = 0; i < n_bricks; ++i) {
    auto& br = bricks_[i];
    if (br.crushed) {
      br.safety_factor = 0.0;
      ++crushed_count;
      continue;
    }
    br.compressive_stress_pa = vertical_force_n[i] / bed_area;
    br.shear_stress_pa = std::abs(lateral_force_n[i]) / bed_area;
    max_comp = std::max(max_comp, br.compressive_stress_pa);

    const double sf_comp = (br.compressive_stress_pa > 0.0)
                               ? (mat_.compressive_strength_pa / br.compressive_stress_pa)
                               : 1000.0;
    const double sf_shear = (br.shear_stress_pa > 0.0)
                                ? (mat_.ultimate_tensile_pa / br.shear_stress_pa)
                                : 1000.0;
    br.safety_factor = std::min(sf_comp, sf_shear);
    min_sf = std::min(min_sf, br.safety_factor);

    if (br.safety_factor < 1.0) {
      // Progressive damage accumulation proportional to overstress ratio
      const double overstress = (1.0 / std::max(1e-4, br.safety_factor)) - 1.0;
      br.damage = std::min(1.0, br.damage + std::max(0.35, overstress));
      if (br.damage >= 1.0) {
        br.crushed = true;
        ++crushed_count;
      }
    }
  }

  // 3. Evaluate Mohr-Coulomb shear & tension rupture on every intact mortar bond
  std::size_t intact_bonds = 0;
  std::size_t broken_bonds = 0;
  for (auto& bond : bonds_) {
    if (bond.broken) {
      ++broken_bonds;
      continue;
    }
    const auto& a = bricks_[bond.brick_a];
    const auto& b = bricks_[bond.brick_b];
    if (a.crushed || b.crushed) {
      bond.broken = true;
      bond.damage = 1.0;
      ++broken_bonds;
      continue;
    }
    const double sigma_n = bond.is_bed_joint ? (0.5 * (a.compressive_stress_pa + b.compressive_stress_pa)) : 0.0;
    const double tau = bond.is_bed_joint
                           ? std::abs(lateral_force_n[bond.brick_b]) / std::max(1e-6, bond.contact_area_m2)
                           : std::abs(vertical_force_n[bond.brick_a] - vertical_force_n[bond.brick_b]) /
                                 std::max(1e-6, 4.0 * bond.contact_area_m2);
    const double mohr_coulomb_limit = bond.shear_cohesion_pa + bond.friction_coeff * std::max(0.0, sigma_n);

    // Check relative separation stretch for tensile debonding
    const double rest_dx = std::abs(initial_y_[bond.brick_b] - initial_y_[bond.brick_a]);
    const double cur_dy = std::abs(b.y_m - a.y_m);
    const bool tensile_tear = bond.is_bed_joint && (cur_dy > rest_dx + 0.004);

    if (tau > mohr_coulomb_limit || tensile_tear) {
      bond.damage = std::min(1.0, bond.damage + 0.65);
      if (bond.damage >= 1.0) {
        bond.broken = true;
        ++broken_bonds;
        continue;
      }
    }
    ++intact_bonds;
  }

  // 4. Dual-mode XPBD/Gauss-Seidel kinematic update for unsupported / falling bricks
  const int sub_iters = (cfg_.mode == SimulationMode::HighPrecision) ? 40 : 8;
  const double sub_dt = dt / static_cast<double>(sub_iters);

  // Mark bricks still supported via an intact vertical path to grounded row 0
  std::vector<bool> supported(static_cast<std::size_t>(n_bricks), false);
  for (int i = 0; i < n_bricks; ++i) {
    if (bricks_[i].grounded && !bricks_[i].crushed) {
      supported[i] = true;
    }
  }
  bool changed = true;
  while (changed) {
    changed = false;
    for (const auto& bond : bonds_) {
      if (bond.broken) continue;
      if (supported[bond.brick_a] && !supported[bond.brick_b] && !bricks_[bond.brick_b].crushed) {
        supported[bond.brick_b] = true;
        changed = true;
      } else if (supported[bond.brick_b] && !supported[bond.brick_a] && !bricks_[bond.brick_a].crushed) {
        supported[bond.brick_a] = true;
        changed = true;
      }
    }
  }

  for (int it = 0; it < sub_iters; ++it) {
    for (int i = 0; i < n_bricks; ++i) {
      auto& br = bricks_[i];
      if (supported[i]) continue;
      // Unsupported or crushed debris accelerates under gravity & lateral acceleration
      br.vy_m_s -= g * sub_dt;
      br.vx_m_s += cfg_.lateral_accel_m_s2 * sub_dt;
      br.y_m += br.vy_m_s * sub_dt;
      br.x_m += br.vx_m_s * sub_dt;

      // Ground plane collision at y = 0.5 * brick_height with restitution & Coulomb friction
      const double floor_y = 0.5 * cfg_.brick_height_m;
      if (br.y_m < floor_y) {
        br.y_m = floor_y;
        if (br.vy_m_s < 0.0) {
          br.vy_m_s = -0.15 * br.vy_m_s;
        }
        br.vx_m_s *= 0.85;
      }
    }
  }

  double disp_sum = 0.0;
  for (int i = 0; i < n_bricks; ++i) {
    disp_sum += std::abs(initial_y_[i] - bricks_[i].y_m);
  }

  return MasonryStepSummary{
      .total_bricks = bricks_.size(),
      .crushed_bricks = crushed_count,
      .intact_bonds = intact_bonds,
      .broken_bonds = broken_bonds,
      .min_safety_factor = std::isfinite(min_sf) ? min_sf : 0.0,
      .max_compressive_stress_pa = max_comp,
      .mean_y_displacement_m = disp_sum / static_cast<double>(std::max(1, n_bricks)),
      .collapse_initiated = (broken_bonds > 0 || crushed_count > 0),
  };
}

// ============================================================================
// Hydraulic Press Specimen Crushing / Barreling / Adiabatic Heating Solver
// ============================================================================

HydraulicPressSpecimenSolver::HydraulicPressSpecimenSolver(
    const MaterialSpec& mat,
    const JohnsonCookParams* jc_opt,
    const HydraulicPressConfig& cfg)
    : mat_(mat), jc_(jc_opt), cfg_(cfg) {
  state_.current_radius_m = cfg_.specimen_radius_m;
  state_.temperature_k = cfg_.ambient_temp_k;
}

HydraulicPressState HydraulicPressSpecimenSolver::step(double dt_s) {
  const int substeps = (cfg_.mode == SimulationMode::HighPrecision) ? 20 : 4;
  const double sub_dt = std::clamp(dt_s, 1e-5, 0.05) / static_cast<double>(substeps);

  const double h0 = std::max(1e-4, cfg_.specimen_height_m);
  const double r0 = std::max(1e-4, cfg_.specimen_radius_m);

  for (int s = 0; s < substeps; ++s) {
    state_.time_s += sub_dt;

    // Limit compression to 85% max compaction
    const double max_disp = 0.85 * h0;
    if (state_.platen_displacement_m >= max_disp || state_.platen_stalled_at_tonnage_limit) {
      break;
    }

    const double d_disp = cfg_.platen_speed_m_s * sub_dt;
    const double next_disp = std::min(max_disp, state_.platen_displacement_m + d_disp);
    const double eng_strain = next_disp / h0;
    const double h_cur = std::max(1e-4, h0 - next_disp);
    const double strain_rate = cfg_.platen_speed_m_s / h_cur;

    // Instantaneous cross-sectional area (volume-preserving plastic barreling vs elastic Poisson)
    const double r_cur = state_.yielded
                             ? (r0 * std::sqrt(h0 / h_cur))
                             : (r0 * (1.0 + mat_.poissons_ratio * eng_strain));
    const double area_cur = std::numbers::pi * r_cur * r_cur;

    if (state_.fractured_or_shattered) {
      // Post-shatter fragmented rubble carries small residual friction compaction resistance
      state_.platen_displacement_m = next_disp;
      state_.engineering_strain = eng_strain;
      state_.current_radius_m = r_cur;
      state_.barreling_ratio = r_cur / r0;
      state_.true_stress_pa = 0.03 * mat_.compressive_strength_pa;
      state_.platen_force_n = state_.true_stress_pa * area_cur;
      continue;
    }

    const double elastic_trial_stress = mat_.youngs_modulus_pa * eng_strain;

    if (jc_ != nullptr) {
      // Ductile Johnson-Cook metal with adiabatic Taylor-Quinney heating
      const double flow_sigma = jc_->flowStressPa(state_.true_plastic_strain, strain_rate, state_.temperature_k);
      double sigma = elastic_trial_stress;
      double d_eps_p = 0.0;
      if (elastic_trial_stress >= flow_sigma) {
        state_.yielded = true;
        sigma = flow_sigma;
        const double next_true_strain = -std::log(h_cur / h0);
        const double yield_strain = flow_sigma / mat_.youngs_modulus_pa;
        const double target_ep = std::max(0.0, next_true_strain - yield_strain);
        d_eps_p = std::max(0.0, target_ep - state_.true_plastic_strain);
      }

      const double required_force = sigma * area_cur;
      if (required_force > cfg_.max_force_n) {
        // Hydraulic press reached tonnage ceiling — platen stalls cleanly!
        state_.platen_force_n = cfg_.max_force_n;
        state_.true_stress_pa = cfg_.max_force_n / area_cur;
        state_.platen_stalled_at_tonnage_limit = true;
        break;
      }

      state_.platen_displacement_m = next_disp;
      state_.engineering_strain = eng_strain;
      state_.true_plastic_strain += d_eps_p;
      state_.current_radius_m = r_cur;
      state_.barreling_ratio = r_cur / r0;
      state_.true_stress_pa = sigma;
      state_.platen_force_n = required_force;

      if (d_eps_p > 0.0) {
        // Adiabatic plastic work heating: Delta T = beta * sigma * d_eps_p / (rho * c_p)
        const double dT =
            (cfg_.taylor_quinney_beta * sigma * d_eps_p) / (mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
        state_.temperature_k = std::min(jc_->T_melt_k, state_.temperature_k + dT);

        // Uniaxial compression triaxiality sigma* = -1/3
        const double eps_f = jc_->fractureStrain(-1.0 / 3.0, strain_rate, state_.temperature_k);
        state_.damage = std::min(1.0, state_.damage + d_eps_p / std::max(1e-3, eps_f));
        if (state_.damage >= 1.0) {
          state_.fractured_or_shattered = true;
        }
      }
    } else {
      // Brittle solid (clay brick, concrete, soda-lime glass, SiC ceramic)
      const double required_force = elastic_trial_stress * area_cur;
      if (required_force > cfg_.max_force_n && elastic_trial_stress < mat_.compressive_strength_pa) {
        state_.platen_force_n = cfg_.max_force_n;
        state_.true_stress_pa = cfg_.max_force_n / area_cur;
        state_.platen_stalled_at_tonnage_limit = true;
        break;
      }
      state_.platen_displacement_m = next_disp;
      state_.engineering_strain = eng_strain;
      state_.current_radius_m = r_cur;
      state_.barreling_ratio = r_cur / r0;

      if (elastic_trial_stress >= mat_.compressive_strength_pa) {
        // Catastrophic brittle shatter / crushing failure
        state_.damage = 1.0;
        state_.fractured_or_shattered = true;
        state_.true_stress_pa = 0.03 * mat_.compressive_strength_pa;
        state_.platen_force_n = state_.true_stress_pa * area_cur;
      } else {
        state_.damage = std::min(0.99, std::pow(elastic_trial_stress / mat_.compressive_strength_pa, 4.0));
        state_.true_stress_pa = elastic_trial_stress;
        state_.platen_force_n = required_force;
      }
    }
  }

  return state_;
}

}  // namespace ms
