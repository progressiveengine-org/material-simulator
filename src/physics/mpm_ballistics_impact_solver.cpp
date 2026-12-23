// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/mpm_ballistics_impact_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

BallisticImpactPreset parseBallisticPreset(std::string_view preset_id) noexcept {
  if (preset_id == "apfsds_rha" || preset_id == "tank_rha_400") {
    return BallisticImpactPreset::ApfsdsVsRha;
  }
  if (preset_id == "bullet_glass" || preset_id == "glass_shatter") {
    return BallisticImpactPreset::BulletVsGlass;
  }
  if (preset_id == "ap_lvl4" || preset_id == "body_lvl4" || preset_id == "body_soft") {
    return BallisticImpactPreset::ApVsBodyArmorLvl4;
  }
  return BallisticImpactPreset::ApfsdsVsChobhamEra;
}

MlsMpmBallisticsImpactSolver::PhaseMaterial MlsMpmBallisticsImpactSolver::phaseProps(
    BallisticPhase phase) noexcept {
  PhaseMaterial m{};
  auto setLame = [&](double E, double nu) {
    m.mu = E / (2.0 * (1.0 + nu));
    m.lambda = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  };
  switch (phase) {
    case BallisticPhase::Penetrator:
      m.rho = 17600.0;  // Tungsten Heavy Alloy (WHA)
      setLame(340.0e9, 0.28);
      m.yield_pa = 1350.0e6;
      m.tensile_cutoff_pa = 1500.0e6;
      m.cp = 134.0;
      m.t_melt_k = 1750.0;
      m.eps_f = 0.90;
      m.brittle_jh2 = false;
      break;
    case BallisticPhase::RhaSteel:
      m.rho = 7850.0;
      setLame(205.0e9, 0.29);
      m.yield_pa = 950.0e6;
      m.tensile_cutoff_pa = 1150.0e6;
      m.cp = 475.0;
      m.t_melt_k = 1793.0;
      m.eps_f = 0.62;
      m.brittle_jh2 = false;
      break;
    case BallisticPhase::CeramicSiC:
      m.rho = 3160.0;
      setLame(380.0e9, 0.16);
      m.yield_pa = 3900.0e6;
      m.tensile_cutoff_pa = 370.0e6;
      m.cp = 750.0;
      m.t_melt_k = 2800.0;
      m.eps_f = 0.08;
      m.brittle_jh2 = true;
      m.jh2_p_hel = 11.7e9;
      m.jh2_a = 0.96;
      m.jh2_b = 0.35;
      m.jh2_n = 0.65;
      m.jh2_m = 1.0;
      break;
    case BallisticPhase::TemperedGlass:
      m.rho = 2500.0;
      setLame(72.0e9, 0.22);
      m.yield_pa = 950.0e6;
      m.tensile_cutoff_pa = 65.0e6;  // Classic brittle glass tensile shatter limit
      m.cp = 840.0;
      m.t_melt_k = 1200.0;
      m.eps_f = 0.035;
      m.brittle_jh2 = true;
      m.jh2_p_hel = 5.95e9;
      m.jh2_a = 0.93;
      m.jh2_b = 0.088;
      m.jh2_n = 0.77;
      m.jh2_m = 0.35;
      break;
    case BallisticPhase::EraExplosive:
      m.rho = 4200.0;
      setLame(95.0e9, 0.30);
      m.yield_pa = 550.0e6;
      m.tensile_cutoff_pa = 400.0e6;
      m.cp = 900.0;
      m.t_melt_k = 1500.0;
      m.eps_f = 0.30;
      m.brittle_jh2 = false;
      break;
    case BallisticPhase::BackerUhmwpe:
      m.rho = 1100.0;
      setLame(28.0e9, 0.35);
      m.yield_pa = 1450.0e6;
      m.tensile_cutoff_pa = 2200.0e6;
      m.cp = 1850.0;
      m.t_melt_k = 420.0;
      m.eps_f = 1.80;
      m.brittle_jh2 = false;
      break;
  }
  return m;
}

MlsMpmBallisticsImpactSolver::MlsMpmBallisticsImpactSolver(const MpmBallisticsConfig& cfg)
    : cfg_(cfg) {
  configure(cfg);
}

void MlsMpmBallisticsImpactSolver::configure(const MpmBallisticsConfig& cfg) {
  cfg_ = cfg;
  cfg_.grid_nx = std::clamp(cfg_.grid_nx, 40, 96);
  cfg_.grid_ny = std::clamp(cfg_.grid_ny, 32, 72);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 75.0);
  cfg_.impact_velocity_m_s = std::clamp(cfg_.impact_velocity_m_s, 180.0, 2600.0);
  cfg_.armor_thickness_scale = std::clamp(cfg_.armor_thickness_scale, 0.5, 1.8);

  dx_m_ = cfg_.domain_width_m / static_cast<double>(cfg_.grid_nx);
  cfg_.domain_height_m = dx_m_ * static_cast<double>(cfg_.grid_ny);
  inv_dx_ = 1.0 / dx_m_;

  const std::size_t gsize = static_cast<std::size_t>(cfg_.grid_nx * cfg_.grid_ny);
  grid_mass_.assign(gsize, 0.0);
  grid_vx_.assign(gsize, 0.0);
  grid_vy_.assign(gsize, 0.0);
  reset();
}

void MlsMpmBallisticsImpactSolver::addSlopedLayer(
    double local_x0,
    double local_x1,
    double plate_height,
    double spacing,
    BallisticPhase phase) {
  constexpr double kDeg = std::numbers::pi / 180.0;
  const double theta = cfg_.obliquity_deg * kDeg;
  const double cs = std::cos(theta);
  const double sn = std::sin(theta);

  const double thickness = std::max(spacing, local_x1 - local_x0);
  const int nx = std::max(2, static_cast<int>(std::round(thickness / spacing)));
  const int ny = std::max(8, static_cast<int>(std::round(plate_height / spacing)));
  const double px_step = thickness / static_cast<double>(nx);
  const double py_step = plate_height / static_cast<double>(ny);
  const double vol0 = px_step * py_step;
  const double rho = phaseProps(phase).rho;

  const double min_x = 2.5 * dx_m_;
  const double max_x = static_cast<double>(cfg_.grid_nx - 3.5) * dx_m_;
  const double min_y = 2.5 * dx_m_;
  const double max_y = static_cast<double>(cfg_.grid_ny - 3.5) * dx_m_;

  for (int iy = 0; iy < ny; ++iy) {
    const double ly = -0.5 * plate_height + (static_cast<double>(iy) + 0.5) * py_step;
    const bool clamp_edge = (std::abs(ly) > 0.43 * plate_height);
    for (int ix = 0; ix < nx; ++ix) {
      const double lx = local_x0 + (static_cast<double>(ix) + 0.5) * px_step;
      // Rotate target layer clockwise by obliquity angle so top tilts away (+x)
      const double wx = target_cx_ + lx * cs + ly * sn;
      const double wy = target_cy_ - lx * sn + ly * cs;
      if (wx < min_x || wx > max_x || wy < min_y || wy > max_y) continue;
      MpmBallisticParticle p{};
      p.x = wx;
      p.y = wy;
      p.mass = vol0 * rho;
      p.vol0 = vol0;
      p.phase = phase;
      p.clamped = clamp_edge;
      particles_.push_back(p);
      if (std::abs(ly) <= 0.045) {
        target_back_x_ = std::max(target_back_x_, wx);
      }
    }
  }
}

void MlsMpmBallisticsImpactSolver::reset() {
  particles_.clear();
  time_s_ = 0.0;
  peak_pressure_gpa_ = 0.0;
  era_detonated_ = false;
  era_detonation_time_s_ = -1.0;

  target_cx_ = 0.50 * cfg_.domain_width_m;
  target_cy_ = 0.50 * cfg_.domain_height_m;
  target_back_x_ = target_cx_;

  const double spacing = (cfg_.mode == SimulationMode::HighPrecision) ? (0.45 * dx_m_) : (0.58 * dx_m_);
  const double plate_h = 0.58 * cfg_.domain_height_m;
  const double t_scale = cfg_.armor_thickness_scale;

  double rod_len = 0.14;
  double rod_diam = 0.022;
  double rod_v0 = cfg_.impact_velocity_m_s;
  double target_front_local_x = -0.04;

  switch (cfg_.preset) {
    case BallisticImpactPreset::ApfsdsVsRha: {
      const double t = 0.075 * t_scale;
      target_front_local_x = -0.5 * t;
      addSlopedLayer(-0.5 * t, 0.5 * t, plate_h, spacing, BallisticPhase::RhaSteel);
      rod_len = 0.145;
      rod_diam = 0.020;
      break;
    }
    case BallisticImpactPreset::ApfsdsVsChobhamEra: {
      const double t_era = 0.022 * t_scale;
      const double t_sic = 0.036 * t_scale;
      const double t_rha = 0.056 * t_scale;
      const double tot = t_era + t_sic + t_rha;
      double x0 = -0.5 * tot;
      target_front_local_x = x0;
      addSlopedLayer(x0, x0 + t_era, plate_h, spacing, BallisticPhase::EraExplosive);
      x0 += t_era + 0.004;
      addSlopedLayer(x0, x0 + t_sic, plate_h, spacing, BallisticPhase::CeramicSiC);
      x0 += t_sic;
      addSlopedLayer(x0, x0 + t_rha, plate_h, spacing, BallisticPhase::RhaSteel);
      rod_len = 0.145;
      rod_diam = 0.020;
      break;
    }
    case BallisticImpactPreset::BulletVsGlass: {
      const double t = 0.080 * t_scale;
      target_front_local_x = -0.5 * t;
      addSlopedLayer(-0.5 * t, 0.5 * t, plate_h, spacing, BallisticPhase::TemperedGlass);
      rod_len = 0.048;
      rod_diam = 0.024;
      rod_v0 = std::min(cfg_.impact_velocity_m_s, 1100.0);
      break;
    }
    case BallisticImpactPreset::ApVsBodyArmorLvl4: {
      const double t_sic = 0.032 * t_scale;
      const double t_pe = 0.042 * t_scale;
      const double tot = t_sic + t_pe;
      target_front_local_x = -0.5 * tot;
      addSlopedLayer(-0.5 * tot, -0.5 * tot + t_sic, plate_h, spacing, BallisticPhase::CeramicSiC);
      addSlopedLayer(-0.5 * tot + t_sic, 0.5 * tot, plate_h, spacing, BallisticPhase::BackerUhmwpe);
      rod_len = 0.060;
      rod_diam = 0.022;
      rod_v0 = std::min(cfg_.impact_velocity_m_s, 1050.0);
      break;
    }
  }

  // Spawn incoming penetrator / bullet cleanly ahead of the target strike face
  init_penetrator_vx_ = rod_v0;
  const double nose_x = std::max(0.06 + rod_len, target_cx_ + target_front_local_x - 0.028);
  const double tail_x = nose_x - rod_len;
  const int p_nx = std::max(4, static_cast<int>(std::round(rod_len / spacing)));
  const int p_ny = std::max(2, static_cast<int>(std::round(rod_diam / spacing)));
  const double pdx = rod_len / static_cast<double>(p_nx);
  const double pdy = rod_diam / static_cast<double>(p_ny);
  const double pvol = pdx * pdy;
  const double prho = (cfg_.preset == BallisticImpactPreset::BulletVsGlass)
      ? 11340.0  // Lead/brass FMJ core
      : phaseProps(BallisticPhase::Penetrator).rho;

  for (int iy = 0; iy < p_ny; ++iy) {
    const double py = target_cy_ - 0.5 * rod_diam + (static_cast<double>(iy) + 0.5) * pdy;
    for (int ix = 0; ix < p_nx; ++ix) {
      MpmBallisticParticle p{};
      p.x = tail_x + (static_cast<double>(ix) + 0.5) * pdx;
      p.y = py;
      p.vx = rod_v0;
      p.vy = 0.0;
      p.mass = pvol * prho;
      p.vol0 = pvol;
      p.phase = BallisticPhase::Penetrator;
      particles_.push_back(p);
    }
  }
}

double MlsMpmBallisticsImpactSolver::computeStableDt() const noexcept {
  // Elastic longitudinal wave speed ceiling across stiffest armor layer (SiC ~ 11,500 m/s)
  const double max_wave_speed = 12200.0 + init_penetrator_vx_;
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.22 : 0.28;
  return cfl * dx_m_ / std::max(1000.0, max_wave_speed);
}

void MlsMpmBallisticsImpactSolver::stepSingle(double dt) {
  const int nx = cfg_.grid_nx;
  const int ny = cfg_.grid_ny;
  std::fill(grid_mass_.begin(), grid_mass_.end(), 0.0);
  std::fill(grid_vx_.begin(), grid_vx_.end(), 0.0);
  std::fill(grid_vy_.begin(), grid_vy_.end(), 0.0);

  const double d_inv = 4.0 * inv_dx_ * inv_dx_;
  constexpr double kDeg = std::numbers::pi / 180.0;
  const double theta = cfg_.obliquity_deg * kDeg;
  // Outward front normal of the sloped ERA flyer plate (pointing left & slightly downward)
  const double era_nx = -std::cos(theta);
  const double era_ny = std::sin(theta);

  // 1. P2G: Exact 2D SVD Hencky strain -> J2 ductile OR JH-2 brittle ceramic/glass stress -> grid
  for (auto& p : particles_) {
    const PhaseMaterial pm = phaseProps(p.phase);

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
    double sig1 = std::clamp(mid + rad, 0.30, 3.2);
    double sig2 = std::clamp(mid - rad, 0.30, 3.2);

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

    const double tr_eps = eps1 + eps2;
    const double trial_p = -(pm.lambda + pm.mu) * tr_eps;  // Positive in compression [Pa]
    p.pressure_pa = trial_p;
    peak_pressure_gpa_ = std::max(peak_pressure_gpa_, std::max(0.0, trial_p) * 1.0e-9);

    // Constitutive yield & fracture update
    double flow_y = pm.yield_pa;
    if (pm.brittle_jh2) {
      // Johnson-Holmquist-2 pressure-dependent intact/fractured ceramic & glass strength
      const double p_star = std::max(0.0, trial_p / pm.jh2_p_hel);
      const double t_star = pm.tensile_cutoff_pa / pm.jh2_p_hel;
      const double s_intact = pm.jh2_a * std::pow(p_star + t_star, pm.jh2_n);
      const double s_frac = pm.jh2_b * std::pow(std::max(1e-5, p_star), pm.jh2_m);
      const double s_star = (1.0 - p.damage) * s_intact + p.damage * s_frac;
      flow_y = std::max(15.0e6, s_star * pm.yield_pa);
      // Immediate brittle tensile shatter when tension exceeds tensile cut-off
      if (trial_p < -pm.tensile_cutoff_pa) {
        p.damage = std::min(1.0, p.damage + 0.55);
      }
    } else {
      const double t_star = std::clamp(
          (p.temperature_k - PhysicalInvariants::kDefaultAmbientK) /
              std::max(100.0, pm.t_melt_k - PhysicalInvariants::kDefaultAmbientK),
          0.0, 0.95);
      flow_y = std::max(30.0e6, pm.yield_pa * (1.0 - t_star) * (1.0 - 0.78 * p.damage));
      // Spall tensile damage on rear free-surface reflection wave
      if (trial_p < -pm.tensile_cutoff_pa) {
        p.damage = std::min(1.0, p.damage + 0.30);
      }
    }

    if (dev_norm > 1e-12) {
      const double yield_dev = flow_y / (2.0 * pm.mu * std::numbers::sqrt2);
      if (dev_norm > yield_dev) {
        const double d_ep = dev_norm - yield_dev;
        const double ratio = yield_dev / dev_norm;
        eps1 = eps_m + dev1 * ratio;
        eps2 = eps_m + dev2 * ratio;
        sig1 = std::exp(eps1);
        sig2 = std::exp(eps2);
        p.equiv_plastic_strain += d_ep;
        const double dT = (0.90 * flow_y * d_ep) / std::max(1e5, pm.rho * pm.cp);
        p.temperature_k = std::min(pm.t_melt_k - 10.0, p.temperature_k + dT);
        p.damage = std::min(1.0, p.damage + d_ep / std::max(0.015, pm.eps_f));
      }
    }

    // Trigger ERA explosive disruption when shock wave hits ERA layer
    if (p.phase == BallisticPhase::EraExplosive && !era_detonated_) {
      if (trial_p > 1.2e9 || p.equiv_plastic_strain > 0.04) {
        era_detonated_ = true;
        era_detonation_time_s_ = time_s_;
      }
    }

    p.F = {
        uc * sig1 * qc + (-us) * sig2 * (-qs),
        uc * sig1 * qs + (-us) * sig2 * qc,
        us * sig1 * qc + uc * sig2 * (-qs),
        us * sig1 * qs + uc * sig2 * qc,
    };

    const double tr_new = eps1 + eps2;
    const double deg = 1.0 - (pm.brittle_jh2 ? 0.92 : 0.85) * p.damage;
    double tau1 = (2.0 * pm.mu * eps1 + pm.lambda * tr_new) * deg;
    double tau2 = (2.0 * pm.mu * eps2 + pm.lambda * tr_new) * deg;
    // Fractured ceramic/glass/spall rubble carries compression only (zero tensile cohesion -> shards fly!)
    if (p.damage > 0.65) {
      if (tau1 > 0.0) tau1 *= 0.02;
      if (tau2 > 0.0) tau2 *= 0.02;
    }

    // Active ERA flyer blast impulse for 25 microseconds post-detonation
    double extra_vx = 0.0;
    double extra_vy = 0.0;
    if (p.phase == BallisticPhase::EraExplosive && era_detonated_) {
      const double age = time_s_ - era_detonation_time_s_;
      if (age >= 0.0 && age < 2.5e-5) {
        const double accel = 3.2e7;  // Launches flyer plate at ~800 m/s oblique
        extra_vx = era_nx * accel * dt;
        extra_vy = era_ny * accel * dt;
        p.temperature_k = std::min(pm.t_melt_k - 10.0, p.temperature_k + 25.0);
        p.damage = std::min(1.0, p.damage + 0.08);
      }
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
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, nx - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, ny - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    const double pvx = p.clamped ? 0.0 : (p.vx + extra_vx);
    const double pvy = p.clamped ? 0.0 : (p.vy + extra_vy);

    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * nx + (bx + di));
        grid_mass_[gid] += w * p.mass;
        grid_vx_[gid] += w * (p.mass * pvx + aff00 * dpx + aff01 * dpy);
        grid_vy_[gid] += w * (p.mass * pvy + aff10 * dpx + aff11 * dpy);
      }
    }
  }

  // 2. Grid velocity normalization & open-box boundary reflection suppression
  const double v_cap = std::max(2800.0, init_penetrator_vx_ * 1.8);
  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      const std::size_t gid = static_cast<std::size_t>(iy * nx + ix);
      const double gm = grid_mass_[gid];
      if (gm <= 1e-12) continue;
      double vx = std::clamp(grid_vx_[gid] / gm, -v_cap, v_cap);
      double vy = std::clamp(grid_vy_[gid] / gm, -v_cap, v_cap);
      if (ix < 2 && vx < 0.0) vx = 0.0;
      if (ix > nx - 3 && vx > 0.0) vx = 0.0;
      if (iy < 2 && vy < 0.0) vy = 0.0;
      if (iy > ny - 3 && vy > 0.0) vy = 0.0;
      grid_vx_[gid] = vx;
      grid_vy_[gid] = vy;
    }
  }

  // 3. G2P: Gather velocities, APIC C, and advect within strict B-spline safe bounds
  const double min_x = 2.0 * dx_m_;
  const double max_x = static_cast<double>(nx - 3) * dx_m_;
  const double min_y = 2.0 * dx_m_;
  const double max_y = static_cast<double>(ny - 3) * dx_m_;

  for (auto& p : particles_) {
    if (p.clamped) {
      p.vx = 0.0;
      p.vy = 0.0;
      p.C = {0.0, 0.0, 0.0, 0.0};
      continue;
    }
    const double gx = p.x * inv_dx_;
    const double gy = p.y * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, nx - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, ny - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    double nvx = 0.0, nvy = 0.0;
    double c00 = 0.0, c01 = 0.0, c10 = 0.0, c11 = 0.0;
    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * nx + (bx + di));
        const double gvx = grid_vx_[gid];
        const double gvy = grid_vy_[gid];
        nvx += w * gvx;
        nvy += w * gvy;
        c00 += w * gvx * dpx;
        c01 += w * gvx * dpy;
        c10 += w * gvy * dpx;
        c11 += w * gvy * dpy;
      }
    }
    p.vx = std::clamp(nvx, -v_cap, v_cap);
    p.vy = std::clamp(nvy, -v_cap, v_cap);
    p.C = {d_inv * c00, d_inv * c01, d_inv * c10, d_inv * c11};
    p.x = std::clamp(p.x + dt * p.vx, min_x, max_x);
    p.y = std::clamp(p.y + dt * p.vy, min_y, max_y);
  }
  time_s_ += dt;
}

MpmBallisticsSummary MlsMpmBallisticsImpactSolver::step(double dt_s) {
  const double total_dt = std::clamp(dt_s, 1e-7, 6.0e-4);
  const double dt_stable = computeStableDt();
  const int substeps = std::max(1, static_cast<int>(std::ceil(total_dt / dt_stable)));
  const double sdt = total_dt / static_cast<double>(substeps);
  for (int s = 0; s < substeps; ++s) {
    stepSingle(sdt);
  }
  return summarize(substeps);
}

std::size_t MlsMpmBallisticsImpactSolver::packParticlesForRender(
    float* out_buf,
    std::size_t max_particles) const noexcept {
  if (out_buf == nullptr || max_particles == 0) return 0;
  const std::size_t count = std::min(max_particles, particles_.size());
  const double v_ref = std::max(400.0, init_penetrator_vx_);
  for (std::size_t i = 0; i < count; ++i) {
    const auto& p = particles_[i];
    const std::size_t o = i * 5;
    out_buf[o + 0] = static_cast<float>(p.x);
    out_buf[o + 1] = static_cast<float>(p.y);
    out_buf[o + 2] = static_cast<float>(static_cast<int>(p.phase));
    const double heat = std::clamp((p.temperature_k - PhysicalInvariants::kDefaultAmbientK) / 1100.0, 0.0, 1.0);
    out_buf[o + 3] = static_cast<float>(std::max(p.damage, heat));
    out_buf[o + 4] = static_cast<float>(std::clamp(std::hypot(p.vx, p.vy) / v_ref, 0.0, 1.0));
  }
  return count;
}

MpmBallisticsSummary MlsMpmBallisticsImpactSolver::summarize(int substeps) const noexcept {
  MpmBallisticsSummary out{};
  out.time_us = time_s_ * 1.0e6;
  out.target_back_x_m = target_back_x_;
  out.peak_pressure_gpa = peak_pressure_gpa_;
  out.era_detonated = era_detonated_;
  out.particle_count = particles_.size();
  out.substeps_executed = substeps;

  double pen_vx_sum = 0.0;
  double pen_vy_sum = 0.0;
  std::size_t pen_n = 0;
  std::size_t pen_past_back = 0;

  for (const auto& p : particles_) {
    out.peak_temperature_k = std::max(out.peak_temperature_k, p.temperature_k);
    if (p.phase == BallisticPhase::Penetrator) {
      pen_vx_sum += p.vx;
      pen_vy_sum += p.vy;
      ++pen_n;
      out.penetrator_front_x_m = std::max(out.penetrator_front_x_m, p.x);
      if (p.x > target_back_x_ + 0.008) ++pen_past_back;
    } else {
      if (p.damage >= 0.45) ++out.shattered_target_particles;
      if (p.x > target_back_x_ + 0.005 && p.vx > 35.0) ++out.spall_fragment_count;
    }
  }

  if (pen_n > 0) {
    out.penetrator_vx_m_s = pen_vx_sum / static_cast<double>(pen_n);
    out.penetrator_vy_m_s = pen_vy_sum / static_cast<double>(pen_n);
  }
  out.perforated = (pen_past_back >= 3) || (out.spall_fragment_count >= 10 && out.penetrator_front_x_m > target_back_x_);
  out.ricocheted = (!out.perforated && cfg_.obliquity_deg >= 58.0 && std::abs(out.penetrator_vy_m_s) > 120.0);
  return out;
}

}  // namespace ms
