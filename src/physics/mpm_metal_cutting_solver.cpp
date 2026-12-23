// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/mpm_metal_cutting_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

MlsMpmMetalCuttingSolver::MlsMpmMetalCuttingSolver(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const MpmMetalCuttingConfig& cfg)
    : mat_(mat), jc_(jc), cfg_(cfg) {
  cfg_.grid_n = std::clamp(cfg_.grid_n, 32, 96);
  cfg_.tool_radius_m = std::clamp(cfg_.tool_radius_m, 0.0020, 0.0060);
  cfg_.flute_count = std::clamp(cfg_.flute_count, 2, 6);
  dx_m_ = cfg_.domain_size_m / static_cast<double>(cfg_.grid_n);
  inv_dx_ = 1.0 / dx_m_;

  const double E = std::max(1.0e7, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.05, 0.46);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  bulk_k_pa_ = lambda_pa_ + (2.0 / 3.0) * mu_pa_;

  // Explicit dynamic mass scaling preserves quasi-static plastic flow & cutting forces
  // while permitting interactive CFL steps in WebAssembly & High-Precision tests.
  mass_scale_ = (cfg_.mode == SimulationMode::HighPrecision) ? 400.0 : 1600.0;
  sim_tool_speed_ = (cfg_.mode == SimulationMode::HighPrecision) ? 18.0 : 12.0;

  const std::size_t gsize = static_cast<std::size_t>(cfg_.grid_n * cfg_.grid_n);
  grid_mass_.assign(gsize, 0.0);
  grid_vx_.assign(gsize, 0.0);
  grid_vy_.assign(gsize, 0.0);
  grid_temp_.assign(gsize, 0.0);

  reset();
}

void MlsMpmMetalCuttingSolver::reset() {
  particles_.clear();
  billet_x0_ = 0.0035;
  billet_x1_ = 0.0175;
  billet_bottom_y_ = 0.0020;
  billet_top_y_ = 0.0085;

  const double doc = std::clamp(cfg_.depth_of_cut_m, 0.0006, 0.0036);
  tool_start_x_ = (cfg_.tool_mode == CuttingToolMode::RotatingEndMill4Flute)
      ? (billet_x1_ + cfg_.tool_radius_m * 0.75)
      : (billet_x1_ + 0.0005);
  tool_tip_x_ = tool_start_x_;
  tool_tip_y_ = billet_top_y_ - doc;
  tool_angle_rad_ = 0.0;
  last_fc_n_ = 0.0;
  last_ft_n_ = 0.0;

  const int nx_p = (cfg_.mode == SimulationMode::HighPrecision) ? 40 : 30;
  const int ny_p = (cfg_.mode == SimulationMode::HighPrecision) ? 20 : 16;
  const double pw = (billet_x1_ - billet_x0_) / static_cast<double>(nx_p);
  const double ph = (billet_top_y_ - billet_bottom_y_) / static_cast<double>(ny_p);
  const double vol0 = pw * ph;
  const double mass_eff = vol0 * std::max(100.0, mat_.density_kg_m3) * mass_scale_;

  particles_.reserve(static_cast<std::size_t>(nx_p * ny_p));
  for (int iy = 0; iy < ny_p; ++iy) {
    for (int ix = 0; ix < nx_p; ++ix) {
      MpmCuttingParticle p{};
      p.x = billet_x0_ + (static_cast<double>(ix) + 0.5) * pw;
      p.y = billet_bottom_y_ + (static_cast<double>(iy) + 0.5) * ph;
      p.mass = mass_eff;
      p.vol0 = vol0;
      p.temperature_k = PhysicalInvariants::kDefaultAmbientK;
      particles_.push_back(p);
    }
  }
}

double MlsMpmMetalCuttingSolver::computeStableDt() const noexcept {
  const double rho_eff = std::max(100.0, mat_.density_kg_m3) * mass_scale_;
  const double c_wave = std::sqrt((lambda_pa_ + 2.0 * mu_pa_) / rho_eff);
  const double tip_v = (cfg_.tool_mode == CuttingToolMode::RotatingEndMill4Flute)
      ? (sim_tool_speed_ * 2.8)
      : sim_tool_speed_;
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.16 : 0.20;
  return cfl * dx_m_ / std::max(1.0, c_wave + tip_v);
}

void MlsMpmMetalCuttingSolver::stepSingle(
    double dt,
    double tool_vx,
    double tool_omega,
    double& out_imp_x,
    double& out_imp_y) {
  const int n = cfg_.grid_n;
  std::fill(grid_mass_.begin(), grid_mass_.end(), 0.0);
  std::fill(grid_vx_.begin(), grid_vx_.end(), 0.0);
  std::fill(grid_vy_.begin(), grid_vy_.end(), 0.0);
  std::fill(grid_temp_.begin(), grid_temp_.end(), 0.0);

  out_imp_x = 0.0;
  out_imp_y = 0.0;

  const double rho_cp = std::max(1e5, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double k_th = std::max(0.5, mat_.thermal_conductivity_w_mk);
  const double alpha_th = k_th / rho_cp;
  const double diff_blend = std::clamp(0.18 * (alpha_th / 5.0e-5), 0.004, 0.28);

  const double d_inv = 4.0 * inv_dx_ * inv_dx_;
  const double strain_rate_phys = std::max(100.0, cfg_.physical_cutting_speed_m_s / std::max(1e-4, 0.2 * cfg_.depth_of_cut_m));
  const double eps_f_shear = (jc_.A_pa > 900.0e6) ? 0.65 : ((jc_.A_pa > 600.0e6) ? 1.05 : 1.60);

  // 1. P2G: Update F, exact 2D SVD Hencky Johnson-Cook plasticity + thermal softening -> grid
  for (auto& p : particles_) {
    const double a00 = 1.0 + dt * p.C[0], a01 = dt * p.C[1];
    const double a10 = dt * p.C[2],       a11 = 1.0 + dt * p.C[3];
    const double f00 = a00 * p.F[0] + a01 * p.F[2];
    const double f01 = a00 * p.F[1] + a01 * p.F[3];
    const double f10 = a10 * p.F[0] + a11 * p.F[2];
    const double f11 = a10 * p.F[1] + a11 * p.F[3];

    const double r_a = f00 + f11;
    const double r_b = f10 - f01;
    const double r_n = std::hypot(r_a, r_b);
    const double rc = (r_n > 1e-12) ? (r_a / r_n) : 1.0;
    const double rs = (r_n > 1e-12) ? (r_b / r_n) : 0.0;

    const double s00 = rc * f00 + rs * f10;
    const double s11 = -rs * f01 + rc * f11;
    const double s01 = 0.5 * ((rc * f01 + rs * f11) + (-rs * f00 + rc * f10));

    const double mid = 0.5 * (s00 + s11);
    const double diff = 0.5 * (s00 - s11);
    const double rad = std::hypot(diff, s01);
    double sig1 = std::clamp(mid + rad, 0.25, 4.0);
    double sig2 = std::clamp(mid - rad, 0.25, 4.0);

    const double phi = (rad > 1e-12) ? (0.5 * std::atan2(s01, diff)) : 0.0;
    const double qc = std::cos(phi);
    const double qs = std::sin(phi);
    const double uc = rc * qc - rs * qs;
    const double us = rs * qc + rc * qs;

    double eps1 = std::log(sig1);
    double eps2 = std::log(sig2);
    const double eps_m = 0.5 * (eps1 + eps2);
    const double dev1 = eps1 - eps_m;
    const double dev2 = eps2 - eps_m;
    const double dev_norm = std::hypot(dev1, dev2);

    const double flow_y = std::max(
        20.0e6,
        jc_.flowStressPa(p.equiv_plastic_strain, strain_rate_phys, p.temperature_k) * (1.0 - 0.78 * p.damage));
    if (dev_norm > 1e-12) {
      const double yield_dev = flow_y / (2.0 * mu_pa_ * std::numbers::sqrt2);
      if (dev_norm > yield_dev) {
        const double d_ep = dev_norm - yield_dev;
        const double ratio = yield_dev / dev_norm;
        eps1 = eps_m + dev1 * ratio;
        eps2 = eps_m + dev2 * ratio;
        sig1 = std::exp(eps1);
        sig2 = std::exp(eps2);
        p.equiv_plastic_strain += d_ep;
        const double dT = (cfg_.taylor_quinney_beta * flow_y * d_ep) / rho_cp;
        p.temperature_k = std::min(jc_.T_melt_k - 10.0, p.temperature_k + dT);
        const double t_star = std::clamp(
            (p.temperature_k - PhysicalInvariants::kDefaultAmbientK) /
                std::max(100.0, jc_.T_melt_k - PhysicalInvariants::kDefaultAmbientK),
            0.0, 1.0);
        p.damage = std::min(1.0, p.damage + (d_ep / eps_f_shear) * (1.0 + 1.5 * t_star));
        if (p.damage >= 0.80) {
          p.detached_chip = true;
          if (p.temperature_k > 820.0 && jc_.T_melt_k >= 1300.0) p.is_spark = true;
        }
      }
    }

    p.F = {
        uc * sig1 * qc + (-us) * sig2 * (-qs),
        uc * sig1 * qs + (-us) * sig2 * qc,
        us * sig1 * qc + uc * sig2 * (-qs),
        us * sig1 * qs + uc * sig2 * qc,
    };

    const double tr_eps = eps1 + eps2;
    const double deg = 1.0 - 0.88 * p.damage;
    double tau1 = (2.0 * mu_pa_ * eps1 + lambda_pa_ * tr_eps) * deg;
    double tau2 = (2.0 * mu_pa_ * eps2 + lambda_pa_ * tr_eps) * deg;
    if (p.damage > 0.72) {
      if (tau1 > 0.0) tau1 *= 0.04;
      if (tau2 > 0.0) tau2 *= 0.04;
    }

    const double t00 = uc * uc * tau1 + us * us * tau2;
    const double t11 = us * us * tau1 + uc * uc * tau2;
    const double t01 = uc * us * (tau1 - tau2);

    const double s_fac = -dt * d_inv * p.vol0;
    const double aff00 = s_fac * t00 + p.mass * p.C[0];
    const double aff01 = s_fac * t01 + p.mass * p.C[1];
    const double aff10 = s_fac * t01 + p.mass * p.C[2];
    const double aff11 = s_fac * t11 + p.mass * p.C[3];

    const double gx = p.x * inv_dx_;
    const double gy = p.y * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, n - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, n - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * n + (bx + di));
        grid_mass_[gid] += w * p.mass;
        grid_vx_[gid] += w * (p.mass * p.vx + aff00 * dpx + aff01 * dpy);
        grid_vy_[gid] += w * (p.mass * p.vy + aff10 * dpx + aff11 * dpy);
        grid_temp_[gid] += w * p.mass * p.temperature_k;
      }
    }
  }

  // 2. Grid velocity update + Vise Clamping + Phantom Tool Contact (Linear Wedge OR 4-Flute Rotating End-Mill)
  constexpr double kDeg = std::numbers::pi / 180.0;
  constexpr double kTwoPi = 2.0 * std::numbers::pi;
  const double gamma_rad = std::clamp(cfg_.rake_angle_deg, -10.0, 25.0) * kDeg;
  const double alpha_rad = std::clamp(cfg_.clearance_angle_deg, 3.0, 20.0) * kDeg;
  const double n_rake_x = -std::cos(gamma_rad);
  const double n_rake_y = std::sin(gamma_rad);
  const double n_flank_x = std::sin(alpha_rad);
  const double n_flank_y = -std::cos(alpha_rad);
  const double rake_slope = std::tan(gamma_rad);
  const double flank_slope = std::tan(alpha_rad);
  const double tool_width_x = 0.0055;
  const double tool_height_y = 0.0095;
  const double clamp_y = billet_bottom_y_ + 1.6 * dx_m_;

  const bool is_endmill = (cfg_.tool_mode == CuttingToolMode::RotatingEndMill4Flute);
  const double mill_cx = tool_tip_x_;
  const double mill_cy = tool_tip_y_ + cfg_.tool_radius_m;
  const double r_outer = cfg_.tool_radius_m;
  const double r_core = 0.50 * r_outer;
  const double flute_sector = kTwoPi / static_cast<double>(cfg_.flute_count);
  const double flute_tooth_arc = 0.44 * flute_sector;  // 44% solid tooth, 56% open chip gullet

  for (int iy = 0; iy < n; ++iy) {
    const double y = static_cast<double>(iy) * dx_m_;
    for (int ix = 0; ix < n; ++ix) {
      const std::size_t gid = static_cast<std::size_t>(iy * n + ix);
      const double gm = grid_mass_[gid];
      if (gm <= 1e-12) continue;

      double vx = std::clamp(grid_vx_[gid] / gm, -70.0, 70.0);
      double vy = std::clamp(grid_vy_[gid] / gm, -70.0, 70.0);
      grid_temp_[gid] = std::clamp(grid_temp_[gid] / gm, PhysicalInvariants::kDefaultAmbientK, jc_.T_melt_k - 10.0);

      const double x = static_cast<double>(ix) * dx_m_;
      if (y <= clamp_y || (x <= billet_x0_ + 0.5 * dx_m_ && y < billet_top_y_ - 0.0005)) {
        vx = 0.0;
        vy = 0.0;
      }
      if (ix < 2 && vx < 0.0) vx = 0.0;
      if (ix > n - 3 && vx > 0.0) vx = 0.0;
      if (iy < 2 && vy < 0.0) vy = 0.0;
      if (iy > n - 3 && vy > 0.0) vy = 0.0;

      if (is_endmill) {
        // Rotating 4-flute phantom end-mill: flutes scoop crescent chips & fling them tangentially
        const double rx = x - mill_cx;
        const double ry = y - mill_cy;
        const double r = std::hypot(rx, ry);
        if (r > 1e-7 && r <= r_outer + 0.35 * dx_m_) {
          double ang = std::atan2(ry, rx) - tool_angle_rad_;
          ang = std::fmod(ang, kTwoPi);
          if (ang < 0.0) ang += kTwoPi;
          const double sector_ang = std::fmod(ang, flute_sector);
          const bool hit_core = (r <= r_core + 0.25 * dx_m_);
          const bool hit_flute_tooth = (sector_ang <= flute_tooth_arc);

          if (hit_core || hit_flute_tooth) {
            // Local rigid-body velocity of rotating cutting flute at (rx, ry)
            // Negative tool_omega rotates clockwise: bottom teeth sweep leftward-upward lifting chips!
            const double v_tx = tool_vx - tool_omega * ry;
            const double v_ty = tool_omega * rx;
            // Contact normal pushes radially outward on core or tangentially forward along tooth rake
            const double rad_nx = rx / r;
            const double rad_ny = ry / r;
            const double tan_nx = (tool_omega < 0.0) ? rad_ny : -rad_ny;
            const double tan_ny = (tool_omega < 0.0) ? -rad_nx : rad_nx;
            const bool leading_face = (!hit_core && (tool_omega < 0.0
                ? (sector_ang < 0.45 * flute_tooth_arc)
                : (sector_ang > 0.55 * flute_tooth_arc)));
            const double nx = leading_face ? (0.45 * rad_nx + 0.89 * tan_nx) : rad_nx;
            const double ny = leading_face ? (0.45 * rad_ny + 0.89 * tan_ny) : rad_ny;
            const double nlen = std::max(1e-9, std::hypot(nx, ny));
            const double unx = nx / nlen;
            const double uny = ny / nlen;

            const double vrx = vx - v_tx;
            const double vry = vy - v_ty;
            const double vn = vrx * unx + vry * uny;
            if (vn < 0.0) {
              const double vx_old = vx;
              const double vy_old = vy;
              const double tx = -uny;
              const double ty = unx;
              const double vt = vrx * tx + vry * ty;
              const double vt_after = (std::abs(vt) <= cfg_.tool_friction_mu * (-vn))
                  ? 0.0
                  : (vt - std::copysign(cfg_.tool_friction_mu * (-vn), vt));
              vx = v_tx + vt_after * tx;
              vy = v_ty + vt_after * ty;
              out_imp_x += gm * (vx_old - vx);
              out_imp_y += gm * (vy_old - vy);
            }
          }
        }
      } else {
        // Linear orthogonal phantom cutting wedge
        const double rx = x - tool_tip_x_;
        const double ry = y - tool_tip_y_;
        const double d_rake = rx * n_rake_x + ry * n_rake_y;
        const double d_flank = rx * n_flank_x + ry * n_flank_y;
        const bool in_wedge_box = (rx >= -0.35 * dx_m_ && rx <= tool_width_x && ry >= -0.35 * dx_m_ && ry <= tool_height_y);
        const bool inside_wedge = in_wedge_box && (d_rake <= 0.35 * dx_m_) && (d_flank <= 0.35 * dx_m_) &&
                                  (rx >= ry * rake_slope - 0.35 * dx_m_) && (ry >= rx * flank_slope - 0.35 * dx_m_);

        if (inside_wedge) {
          const bool hit_rake = (d_rake >= d_flank);
          const double nx = hit_rake ? n_rake_x : n_flank_x;
          const double ny = hit_rake ? n_rake_y : n_flank_y;

          const double vrx = vx - tool_vx;
          const double vry = vy;
          const double vn = vrx * nx + vry * ny;
          if (vn < 0.0) {
            const double vx_old = vx;
            const double vy_old = vy;
            const double tx = -ny;
            const double ty = nx;
            const double vt = vrx * tx + vry * ty;
            const double vt_after = (std::abs(vt) <= cfg_.tool_friction_mu * (-vn))
                ? 0.0
                : (vt - std::copysign(cfg_.tool_friction_mu * (-vn), vt));
            vx = tool_vx + vt_after * tx;
            vy = vt_after * ty;
            out_imp_x += gm * (vx_old - vx);
            out_imp_y += gm * (vy_old - vy);
          }
        }
      }

      grid_vx_[gid] = vx;
      grid_vy_[gid] = vy;
    }
  }

  // 3. G2P: Gather velocities, APIC C, diffuse thermal field across metal, and advect
  // Keep gx, gy inside [2.0, n - 3.0] so floor(g - 0.5) stays in [1, n - 4] and
  // quadratic B-spline weights remain strictly non-negative partition-of-unity.
  const double min_pos = 2.0 * dx_m_;
  const double max_pos = static_cast<double>(n - 3) * dx_m_;
  for (auto& p : particles_) {
    const double gx = p.x * inv_dx_;
    const double gy = p.y * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, n - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, n - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    double nvx = 0.0, nvy = 0.0, ntemp = 0.0;
    double c00 = 0.0, c01 = 0.0, c10 = 0.0, c11 = 0.0;
    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * n + (bx + di));
        const double gvx = grid_vx_[gid];
        const double gvy = grid_vy_[gid];
        nvx += w * gvx;
        nvy += w * gvy;
        ntemp += w * grid_temp_[gid];
        c00 += w * gvx * dpx;
        c01 += w * gvx * dpy;
        c10 += w * gvy * dpx;
        c11 += w * gvy * dpy;
      }
    }
    p.vx = std::clamp(nvx, -70.0, 70.0);
    p.vy = std::clamp(nvy, -70.0, 70.0);
    p.C = {d_inv * c00, d_inv * c01, d_inv * c10, d_inv * c11};
    p.temperature_k = std::clamp(
        (1.0 - diff_blend) * p.temperature_k + diff_blend * ntemp,
        PhysicalInvariants::kDefaultAmbientK,
        jc_.T_melt_k - 10.0);
    p.x = std::clamp(p.x + dt * p.vx, min_pos, max_pos);
    p.y = std::clamp(p.y + dt * p.vy, min_pos, max_pos);
    if (p.y > billet_top_y_ + 0.0005 && p.equiv_plastic_strain > 0.08) {
      p.detached_chip = true;
    }
  }

  tool_tip_x_ += tool_vx * dt;
  tool_angle_rad_ += tool_omega * dt;
}

MpmMetalCuttingSummary MlsMpmMetalCuttingSolver::advanceCut(double distance_m) {
  const double dist = std::clamp(distance_m, 1e-5, 0.012);
  const double total_dt = dist / sim_tool_speed_;
  const double dt_stable = computeStableDt();
  const int substeps = std::max(1, static_cast<int>(std::ceil(total_dt / dt_stable)));
  const double sdt = total_dt / static_cast<double>(substeps);

  // Clockwise spindle rotation (-omega) sweeps bottom teeth leftward & upward, flinging crescent chips!
  const double tool_omega = (cfg_.tool_mode == CuttingToolMode::RotatingEndMill4Flute)
      ? (-(sim_tool_speed_ * 2.4) / std::max(0.0015, cfg_.tool_radius_m))
      : 0.0;

  double sum_imp_x = 0.0;
  double sum_imp_y = 0.0;
  for (int s = 0; s < substeps; ++s) {
    if (tool_tip_x_ <= billet_x0_ + 0.0015) break;
    double ix = 0.0, iy = 0.0;
    stepSingle(sdt, -sim_tool_speed_, tool_omega, ix, iy);
    sum_imp_x += ix;
    sum_imp_y += iy;
  }

  const double fc_n = std::abs(sum_imp_x / std::max(1e-9, total_dt)) * cfg_.out_of_plane_width_m;
  const double ft_n = std::abs(sum_imp_y / std::max(1e-9, total_dt)) * cfg_.out_of_plane_width_m;
  if (fc_n > 1.0) {
    last_fc_n_ = fc_n;
    last_ft_n_ = ft_n;
  }
  return summarize(substeps, last_fc_n_, last_ft_n_);
}

std::size_t MlsMpmMetalCuttingSolver::packParticlesForRender(
    float* out_buf,
    std::size_t max_particles) const noexcept {
  if (out_buf == nullptr || max_particles == 0) return 0;
  const std::size_t count = std::min(max_particles, particles_.size());
  const double t_span = std::max(100.0, jc_.T_melt_k - PhysicalInvariants::kDefaultAmbientK);
  for (std::size_t i = 0; i < count; ++i) {
    const auto& p = particles_[i];
    const std::size_t o = i * 5;
    out_buf[o + 0] = static_cast<float>(p.x);
    out_buf[o + 1] = static_cast<float>(p.y);
    out_buf[o + 2] = static_cast<float>(std::clamp((p.temperature_k - PhysicalInvariants::kDefaultAmbientK) / t_span, 0.0, 1.0));
    out_buf[o + 3] = static_cast<float>(p.equiv_plastic_strain);
    out_buf[o + 4] = static_cast<float>(p.damage);
  }
  return count;
}

MpmMetalCuttingSummary MlsMpmMetalCuttingSolver::summarize(
    int substeps,
    double fc_n,
    double ft_n) const noexcept {
  MpmMetalCuttingSummary out{};
  out.tool_tip_x_m = tool_tip_x_;
  out.tool_tip_y_m = tool_tip_y_;
  out.tool_angle_rad = tool_angle_rad_;
  out.cut_distance_mm = std::max(0.0, (tool_start_x_ - tool_tip_x_) * 1000.0);
  out.measured_cutting_force_n = fc_n;
  out.measured_thrust_force_n = ft_n;
  out.particle_count = particles_.size();
  out.substeps_executed = substeps;

  double max_y = billet_top_y_;
  for (const auto& p : particles_) {
    out.peak_temperature_k = std::max(out.peak_temperature_k, p.temperature_k);
    out.max_plastic_strain = std::max(out.max_plastic_strain, p.equiv_plastic_strain);
    out.max_chip_speed_m_s = std::max(out.max_chip_speed_m_s, std::hypot(p.vx, p.vy));
    max_y = std::max(max_y, p.y);
    if (p.detached_chip || p.y > billet_top_y_ + 0.0005) ++out.chip_particles;
    if (p.damage > 0.25 && p.temperature_k > 420.0) ++out.shear_band_particles;
    if (p.is_spark) ++out.spark_particles;
  }
  out.chip_max_height_mm = std::max(0.0, (max_y - billet_top_y_) * 1000.0);
  return out;
}

}  // namespace ms
