// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/surface_tension_oobleck_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

}  // namespace

double capillaryLengthMm(double gamma_mn_m, double rho_kg_m3) noexcept {
  const double gamma = std::max(1.0, gamma_mn_m) * 1.0e-3;
  const double rho = std::max(100.0, rho_kg_m3);
  return std::sqrt(gamma / (rho * kGravity)) * 1.0e3;
}

double oobleckViscosityPaS(double shear_rate_s, double conc_pct) noexcept {
  // Wyart-Cates / Cross Discontinuous Shear-Thickening (DST) model for cornstarch-water suspensions
  const double gd = std::max(0.0, shear_rate_s);
  const double phi = clampD(conc_pct, 35.0, 62.0);
  // Critical shear rate drops sharply as cornstarch approaches jamming fraction (~56-58%)
  const double gd_c = std::max(8.0, 95.0 - 1.45 * (phi - 35.0));
  const double eta_0 = 0.08 + 0.012 * std::max(0.0, phi - 40.0);
  const double eta_inf = 12.0 + 9.5 * std::max(0.0, phi - 42.0);  // Up to ~200 Pa*s when jammed!
  if (gd < 1.0e-4) return eta_0;
  const double ratio = std::pow(gd / gd_c, 3.2);
  return eta_0 + (eta_inf - eta_0) * (ratio / (1.0 + ratio));
}

double honeyArrheniusViscosityPaS(double temp_c) noexcept {
  // Real floral honey Arrhenius viscosity law: ~12 Pa*s at 20 C -> ~0.7 Pa*s at 50 C!
  const double t_k = clampD(temp_c, 5.0, 85.0) + 273.15;
  constexpr double t_ref = 293.15;  // 20 C
  constexpr double ea_over_r = 9200.0;  // K (E_a ~ 76.5 kJ/mol)
  return 11.5 * std::exp(ea_over_r * (1.0 / t_k - 1.0 / t_ref));
}

SurfaceFluidScenario parseSurfaceFluidScenario(std::string_view name) noexcept {
  if (name == "lotus_wetting" || name == "lotus") return SurfaceFluidScenario::LotusVsGlassWetting;
  if (name == "oobleck_impact" || name == "oobleck") return SurfaceFluidScenario::OobleckShearThicken;
  if (name == "honey_coiling" || name == "honey") return SurfaceFluidScenario::HoneyRopeCoiling;
  return SurfaceFluidScenario::WorthingtonCrownJet;
}

SurfaceTensionOobleck3DSolver::SurfaceTensionOobleck3DSolver(const SurfaceFluidConfig& cfg) {
  reset(cfg);
}

void SurfaceTensionOobleck3DSolver::reset(const SurfaceFluidConfig& cfg) {
  cfg_ = cfg;
  cfg_.surface_tension_mn_m = clampD(cfg_.surface_tension_mn_m, 15.0, 485.0);
  cfg_.contact_angle_deg = clampD(cfg_.contact_angle_deg, 12.0, 168.0);
  cfg_.impact_speed_ms = clampD(cfg_.impact_speed_ms, 0.4, 7.0);
  cfg_.temperature_c = clampD(cfg_.temperature_c, 10.0, 70.0);
  cfg_.oobleck_conc_pct = clampD(cfg_.oobleck_conc_pct, 35.0, 62.0);

  constexpr std::size_t n2 = static_cast<std::size_t>(kGridN) * static_cast<std::size_t>(kGridN);
  eta_.assign(n2, 0.0);
  eta_vel_.assign(n2, 0.0);
  jam_field_.assign(n2, 0.0);
  droplets_.clear();
  coil_nodes_.clear();

  time_s_ = 0.0;
  impact_time_s_ = -1.0;
  peak_jet_m_ = 0.0;
  crown_rad_m_ = 0.0;
  lotus_peak_y_m_ = 0.0;
  glass_diam_m_ = 0.14;
  ball_depth_m_ = 0.0;
  peak_shear_s_ = 0.0;
  ball_impacted_ = false;
  oobleck_jammed_ = false;
  rng_ = 0x71C3A529u;

  if (cfg_.scenario == SurfaceFluidScenario::WorthingtonCrownJet) {
    // Primary falling crystal water droplet right above tank surface
    FluidDroplet3D main_drop{};
    main_drop.x = 0.0; main_drop.y = 0.78; main_drop.z = 0.0;
    main_drop.vy = -cfg_.impact_speed_ms;
    main_drop.radius_m = 0.072;
    droplets_.push_back(main_drop);
    eff_visc_pas_ = 0.001;
  } else if (cfg_.scenario == SurfaceFluidScenario::LotusVsGlassWetting) {
    // Left droplet -> Superhydrophobic Lotus Leaf (theta_c ~ 158 deg)
    FluidDroplet3D d_lotus{};
    d_lotus.x = -0.44; d_lotus.y = 0.62; d_lotus.z = 0.0;
    d_lotus.vy = -cfg_.impact_speed_ms * 0.55;
    d_lotus.radius_m = 0.095;
    droplets_.push_back(d_lotus);
    // Right droplet -> Clean Hydrophilic Glass Slide (theta_c ~ 18 deg)
    FluidDroplet3D d_glass{};
    d_glass.x = +0.44; d_glass.y = 0.62; d_glass.z = 0.0;
    d_glass.vy = -cfg_.impact_speed_ms * 0.55;
    d_glass.radius_m = 0.095;
    droplets_.push_back(d_glass);
    eff_visc_pas_ = 0.001;
  } else if (cfg_.scenario == SurfaceFluidScenario::OobleckShearThicken) {
    // Chrome steel impactor sphere dropping onto 55% cornstarch Oobleck basin!
    FluidDroplet3D ball{};
    ball.x = 0.0; ball.y = 0.90; ball.z = 0.0;
    ball.vy = -cfg_.impact_speed_ms;
    ball.radius_m = 0.115;
    ball.is_steel_ball = true;
    droplets_.push_back(ball);
    eff_visc_pas_ = oobleckViscosityPaS(0.0, cfg_.oobleck_conc_pct);
  } else {
    // Golden Arrhenius Honey Coiling: initialize nozzle stream + coiling heap
    eff_visc_pas_ = honeyArrheniusViscosityPaS(cfg_.temperature_c);
  }

  updateSummary();
}

void SurfaceTensionOobleck3DSolver::triggerDrop() {
  reset(cfg_);
}

void SurfaceTensionOobleck3DSolver::stepSurfaceWavePde(
    double dt, double gamma_n_m, double rho, double visc_pas) {
  constexpr int N = kGridN;
  const double dx = (2.0 * kTankHalfW) / static_cast<double>(N - 1);
  const double inv_dx2 = 1.0 / (dx * dx);
  const double c2 = kGravity * kRestWaterY * 0.85;  // Shallow-to-deep gravity wave speed^2
  const double cap_k = (gamma_n_m / std::max(100.0, rho)) * 18.0;  // Scaled capillary stiffness for macro tank
  const double damp = clampD(0.55 + visc_pas * 2.8, 0.45, 22.0);

  std::vector<double> lap(static_cast<std::size_t>(N * N), 0.0);
  for (int j = 1; j < N - 1; ++j) {
    for (int i = 1; i < N - 1; ++i) {
      const std::size_t idx = static_cast<std::size_t>(j * N + i);
      lap[idx] = (eta_[idx - 1] + eta_[idx + 1] + eta_[idx - N] + eta_[idx + N] - 4.0 * eta_[idx]) * inv_dx2;
    }
  }

  for (int j = 1; j < N - 1; ++j) {
    for (int i = 1; i < N - 1; ++i) {
      const std::size_t idx = static_cast<std::size_t>(j * N + i);
      const double bih = (lap[idx - 1] + lap[idx + 1] + lap[idx - N] + lap[idx + N] - 4.0 * lap[idx]) * inv_dx2;
      const double local_damp = damp + jam_field_[idx] * 28.0;
      const double acc = c2 * lap[idx] - cap_k * clampD(bih, -4000.0, 4000.0) - local_damp * eta_vel_[idx];
      eta_vel_[idx] = clampD(eta_vel_[idx] + acc * dt, -4.5, 4.5);
    }
  }

  // Neumann free-slip wall reflection at borosilicate glass boundaries
  for (int j = 0; j < N; ++j) {
    for (int i = 0; i < N; ++i) {
      const std::size_t idx = static_cast<std::size_t>(j * N + i);
      if (i == 0 || i == N - 1 || j == 0 || j == N - 1) {
        const int ci = std::clamp(i, 1, N - 2);
        const int cj = std::clamp(j, 1, N - 2);
        eta_[idx] = eta_[static_cast<std::size_t>(cj * N + ci)] * 0.96;
        eta_vel_[idx] = 0.0;
      } else {
        eta_[idx] = clampD(eta_[idx] + eta_vel_[idx] * dt, -0.22, 0.36);
      }
      jam_field_[idx] *= std::exp(-2.6 * dt);
    }
  }
}

void SurfaceTensionOobleck3DSolver::stepWorthington(double dt) {
  constexpr int N = kGridN;
  const double gamma = cfg_.surface_tension_mn_m * 1.0e-3;
  const double rho = 998.0;

  // 1. Track primary falling droplet -> impact cavity -> splash crown & central Worthington rebound jet!
  if (!droplets_.empty() && droplets_[0].active && impact_time_s_ < 0.0) {
    auto& d = droplets_[0];
    d.vy -= kGravity * dt;
    d.y += d.vy * dt;
    if (d.y - d.radius_m * 0.45 <= kRestWaterY) {
      impact_time_s_ = time_s_;
      d.active = false;

      // Carve initial hemispherical impact crater + outward radial splash crown impulse into PDE!
      const double we_gain = clampD(cfg_.impact_speed_ms / 3.2, 0.45, 2.2);
      for (int j = 1; j < N - 1; ++j) {
        const double z = ((static_cast<double>(j) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
        for (int i = 1; i < N - 1; ++i) {
          const double x = ((static_cast<double>(i) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
          const double r = std::hypot(x, z);
          const std::size_t idx = static_cast<std::size_t>(j * N + i);
          const double crater = -0.155 * we_gain * std::exp(-(r * r) / (0.115 * 0.115));
          const double crown = +0.115 * we_gain * std::exp(-std::pow((r - 0.165) / 0.052, 2.0));
          eta_[idx] += crater * 0.38;
          eta_vel_[idx] += (crater * 5.8 + crown * 9.5);
        }
      }

      // Spawn 16 Plateau-Rayleigh rim crown satellite micro-droplets bursting upward in a symmetric ring!
      const int n_sat = 16;
      for (int k = 0; k < n_sat; ++k) {
        const double ang = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(n_sat) + 0.08 * (nextRand01(rng_) - 0.5);
        const double v_r = (0.72 + 0.25 * nextRand01(rng_)) * we_gain;
        const double v_y = (1.85 + 0.55 * nextRand01(rng_)) * we_gain;
        FluidDroplet3D sat{};
        sat.x = std::cos(ang) * 0.145;
        sat.z = std::sin(ang) * 0.145;
        sat.y = kRestWaterY + 0.09;
        sat.vx = std::cos(ang) * v_r;
        sat.vz = std::sin(ang) * v_r;
        sat.vy = v_y;
        sat.radius_m = 0.018 + 0.011 * nextRand01(rng_);
        droplets_.push_back(sat);
      }
    }
  }

  // 2. Drive axisymmetric central Worthington Rebound Jet during cavity collapse (t_imp in [0.06..0.28 s])!
  if (impact_time_s_ >= 0.0) {
    const double tau = time_s_ - impact_time_s_;
    const double we_gain = clampD(cfg_.impact_speed_ms / 3.2, 0.5, 2.0);
    if (tau > 0.05 && tau < 0.24) {
      const double pulse = std::sin(((tau - 0.05) / 0.19) * kPi) * we_gain;
      for (int j = 1; j < N - 1; ++j) {
        const double z = ((static_cast<double>(j) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
        for (int i = 1; i < N - 1; ++i) {
          const double x = ((static_cast<double>(i) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
          const double r = std::hypot(x, z);
          if (r < 0.11) {
            const double bell = std::exp(-(r * r) / (0.046 * 0.046));
            eta_vel_[static_cast<std::size_t>(j * N + i)] += 16.5 * pulse * bell * dt;
          }
        }
      }
    }
    // Pinch off 3 rising Plateau-Rayleigh jet-tip beads at apex of Worthington jet!
    if (tau > 0.21 && droplets_.size() < 20u) {
      FluidDroplet3D tip{};
      tip.x = (nextRand01(rng_) - 0.5) * 0.014;
      tip.z = (nextRand01(rng_) - 0.5) * 0.014;
      tip.y = kRestWaterY + 0.26;
      tip.vy = 1.65 * we_gain;
      tip.radius_m = 0.032;
      droplets_.push_back(tip);
    }
  }

  stepSurfaceWavePde(dt, gamma, rho, 0.001);

  // Measure live peak Worthington jet height & splash crown radius!
  double max_h = 0.0;
  double best_crown_r = crown_rad_m_;
  for (int j = 1; j < N - 1; ++j) {
    const double z = ((static_cast<double>(j) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
    for (int i = 1; i < N - 1; ++i) {
      const double x = ((static_cast<double>(i) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
      const double h = eta_[static_cast<std::size_t>(j * N + i)];
      if (h > max_h) max_h = h;
      const double r = std::hypot(x, z);
      if (r > 0.08 && h > 0.025) best_crown_r = std::max(best_crown_r, r);
    }
  }
  peak_jet_m_ = std::max(peak_jet_m_, max_h);
  crown_rad_m_ = best_crown_r;

  // Integrate airborne satellite droplets (re-coalesce with tank ripples on landing!)
  for (std::size_t k = 1; k < droplets_.size(); ++k) {
    auto& d = droplets_[k];
    if (!d.active) continue;
    d.vy -= kGravity * dt;
    d.x += d.vx * dt;
    d.y += d.vy * dt;
    d.z += d.vz * dt;
    d.x = clampD(d.x, -kTankHalfW + 0.03, kTankHalfW - 0.03);
    d.z = clampD(d.z, -kTankHalfW + 0.03, kTankHalfW - 0.03);
    if (d.y <= kRestWaterY + 0.01 && d.vy < 0.0) {
      d.active = false;
      // Inject gentle secondary splash ring on landing
      const int gi = std::clamp(static_cast<int>(((d.x / kTankHalfW) * 0.5 + 0.5) * (N - 1)), 2, N - 3);
      const int gj = std::clamp(static_cast<int>(((d.z / kTankHalfW) * 0.5 + 0.5) * (N - 1)), 2, N - 3);
      eta_vel_[static_cast<std::size_t>(gj * N + gi)] -= 1.8;
    }
  }
}

void SurfaceTensionOobleck3DSolver::stepLotusVsGlass(double dt) {
  if (droplets_.size() < 2u) return;
  const double surface_y = 0.08;
  const double gamma_scale = clampD(cfg_.surface_tension_mn_m / 72.8, 0.35, 2.6);

  // Left Droplet: Superhydrophobic Lotus Leaf (contact angle theta_c = cfg_.contact_angle_deg ~ 158 deg)
  {
    auto& d = droplets_[0];
    d.vy -= kGravity * dt;
    d.y += d.vy * dt;
    const double eff_r = d.radius_m * d.squash_y;
    if (d.y - eff_r <= surface_y) {
      d.y = surface_y + eff_r;
      // Young-Dupre restitution: high contact angle (>140 deg) stores & releases capillary pancake energy -> BOUNCE!
      const double hydro_01 = clampD((cfg_.contact_angle_deg - 90.0) / 75.0, 0.0, 1.0);
      const double e_rest = clampD(0.18 + 0.68 * hydro_01 * std::sqrt(gamma_scale), 0.12, 0.88);
      if (d.vy < -0.18) {
        d.vy = -d.vy * e_rest;
        d.squash_y = clampD(0.46 + 0.25 * (1.0 - hydro_01), 0.42, 0.78);
        d.spread_xz = 1.0 / std::sqrt(d.squash_y);
      } else {
        d.vy = 0.0;
        // Equilibrium superhydrophobic spherical bead (tiny flattened contact foot!)
        const double target_sq = clampD(0.74 + 0.24 * hydro_01, 0.55, 0.98);
        d.squash_y += (target_sq - d.squash_y) * std::min(1.0, 8.0 * dt);
        d.spread_xz = 1.0 / std::sqrt(d.squash_y);
      }
    } else {
      // Capillary Rayleigh harmonic oscillation Y_2^0 in mid-air: omega ~ sqrt(8*gamma / (rho*R^3))
      const double osc = 1.0 + 0.18 * std::sin(time_s_ * 26.0 * std::sqrt(gamma_scale)) * std::exp(-time_s_ * 1.4);
      d.squash_y += (osc - d.squash_y) * std::min(1.0, 12.0 * dt);
      d.spread_xz = 1.0 / std::sqrt(std::max(0.5, d.squash_y));
      lotus_peak_y_m_ = std::max(lotus_peak_y_m_, d.y - surface_y);
    }
  }

  // Right Droplet: Clean Hydrophilic Glass Slide (theta_c = 18 deg -> flat spreading meniscus, ZERO bounce!)
  {
    auto& d = droplets_[1];
    d.vy -= kGravity * dt;
    d.y += d.vy * dt;
    const double eff_r = d.radius_m * d.squash_y;
    if (d.y - eff_r <= surface_y) {
      d.y = surface_y + eff_r;
      d.vy = 0.0;  // Complete viscous wetting dissipation on hydrophilic glass!
      // Spread flat into thin spherical cap (contact diameter grows 2.2x!)
      d.squash_y += (0.20 - d.squash_y) * std::min(1.0, 6.5 * dt);
      d.spread_xz = std::min(2.25, 1.0 / std::sqrt(std::max(0.18, d.squash_y)));
      glass_diam_m_ = std::max(glass_diam_m_, 2.0 * d.radius_m * d.spread_xz);
    }
  }
}

void SurfaceTensionOobleck3DSolver::stepOobleck(double dt) {
  constexpr int N = kGridN;
  if (droplets_.empty()) return;
  auto& ball = droplets_[0];

  const double rho_ball = 7850.0;
  const double rho_fluid = 1220.0;  // 55% cornstarch-water suspension
  const double vol_ball = (4.0 / 3.0) * kPi * std::pow(ball.radius_m, 3.0);
  const double mass_ball = rho_ball * vol_ball;

  // Compute local strain rate gamma_dot = |v| / R when steel ball touches Oobleck!
  const double submergence = clampD((kRestWaterY - (ball.y - ball.radius_m)) / (2.0 * ball.radius_m), 0.0, 1.0);
  double shear_rate = 0.0;
  if (submergence > 0.0) {
    ball_impacted_ = true;
    shear_rate = (std::abs(ball.vy) / std::max(0.02, ball.radius_m)) * 6.5;
    peak_shear_s_ = std::max(peak_shear_s_, shear_rate);
  }
  eff_visc_pas_ = oobleckViscosityPaS(shear_rate, cfg_.oobleck_conc_pct);
  const bool jammed_now = (eff_visc_pas_ > 25.0);
  if (jammed_now) oobleck_jammed_ = true;

  // Forces on steel ball: gravity + buoyancy + nonlinear Stokes/DST drag + jammed elastic rebound!
  double fy = -mass_ball * kGravity;
  if (submergence > 0.0) {
    const double buoy = rho_fluid * vol_ball * submergence * kGravity;
    // When shear-thickened (eta > 25 Pa*s), hydrocluster network behaves as a transient elastic solid!
    const double k_jam = jammed_now ? (eff_visc_pas_ * 38.0) : (eff_visc_pas_ * 2.5);
    const double pen_m = std::max(0.0, kRestWaterY - (ball.y - ball.radius_m));
    const double f_elastic = k_jam * pen_m;
    const double c_drag = 6.0 * kPi * eff_visc_pas_ * ball.radius_m * (0.4 + 2.8 * submergence);
    const double f_drag = -c_drag * ball.vy;
    fy += buoy + f_elastic + f_drag;

    // Excite radial solidification ripples & jamming zone inside the Oobleck surface!
    for (int j = 1; j < N - 1; ++j) {
      const double z = ((static_cast<double>(j) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
      for (int i = 1; i < N - 1; ++i) {
        const double x = ((static_cast<double>(i) / (N - 1)) * 2.0 - 1.0) * kTankHalfW;
        const double r = std::hypot(x, z);
        const std::size_t idx = static_cast<std::size_t>(j * N + i);
        if (r < 0.24) {
          const double w = std::exp(-(r * r) / (0.12 * 0.12));
          jam_field_[idx] = std::max(jam_field_[idx], jammed_now ? w : 0.2 * w);
          eta_vel_[idx] += ball.vy * 1.45 * w * dt * 14.0;
        }
      }
    }
  }

  ball.vy += (fy / mass_ball) * dt;
  ball.y += ball.vy * dt;
  if (ball.y - ball.radius_m < 0.02) {
    ball.y = 0.02 + ball.radius_m;
    if (ball.vy < 0.0) ball.vy *= -0.1;
  }
  ball_depth_m_ = std::max(0.0, kRestWaterY - (ball.y - ball.radius_m));

  stepSurfaceWavePde(dt, 62.0e-3, rho_fluid, clampD(eff_visc_pas_ * 0.08, 0.08, 6.0));
}

void SurfaceTensionOobleck3DSolver::stepHoneyCoiling(double dt) {
  // Golden Arrhenius viscoelastic honey pouring from y = 0.96 onto stone plinth at y = 0.06
  eff_visc_pas_ = honeyArrheniusViscosityPaS(cfg_.temperature_c);
  // Viscous coiling frequency rises as viscosity drops (warmer honey coils faster & tighter!)
  const double coil_omega = clampD(14.0 * std::pow(11.5 / std::max(0.3, eff_visc_pas_), 0.42), 5.0, 28.0);
  const double coil_rad = clampD(0.055 + 0.032 * std::pow(eff_visc_pas_ / 11.5, 0.25), 0.032, 0.12);
  summary_.coil_freq_hz = coil_omega / (2.0 * kPi);

  // Build smooth 3D helical liquid rope coiling stack + falling vertical thread from nozzle (y=0.96)
  constexpr int kMaxNodes = 140;
  coil_nodes_.clear();
  coil_nodes_.reserve(kMaxNodes);

  const double stack_h = std::min(0.24, 0.02 + 0.065 * time_s_);
  const int n_coil = 96;
  for (int i = 0; i < n_coil; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(n_coil - 1);  // 0=base, 1=top of coil heap
    const double phase = u * (2.5 + 3.8 * std::min(time_s_, 3.5)) * kPi - time_s_ * coil_omega;
    const double taper = 1.0 - 0.55 * u;
    const double r = coil_rad * taper * (0.85 + 0.15 * std::sin(u * 12.0));
    const double x = r * std::cos(phase);
    const double z = r * std::sin(phase);
    const double y = 0.068 + u * stack_h;
    const float rad = static_cast<float>(0.026 * (1.28 - 0.50 * u));
    coil_nodes_.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), rad});
  }
  // Vertical tapering honey stream connecting nozzle (0, 0.96, 0) smoothly to top of active coil
  const auto& top = coil_nodes_.back();
  const int n_stream = 32;
  for (int i = 1; i <= n_stream; ++i) {
    const double v = static_cast<double>(i) / static_cast<double>(n_stream);
    const double ease = (1.0 - v) * (1.0 - v);
    const float x = static_cast<float>(top[0] * ease);
    const float z = static_cast<float>(top[2] * ease);
    const float y = static_cast<float>(top[1] + v * (0.96 - top[1]));
    const float rad = static_cast<float>(0.013 + 0.008 * v);
    coil_nodes_.push_back({x, y, z, rad});
  }
}

SurfaceFluidSummary SurfaceTensionOobleck3DSolver::step(double dt_s) {
  const double frame_dt = clampD(dt_s, 1e-4, 0.033);
  constexpr int kSub = 6;
  const double dt = frame_dt / static_cast<double>(kSub);

  for (int s = 0; s < kSub; ++s) {
    time_s_ += dt;
    switch (cfg_.scenario) {
      case SurfaceFluidScenario::WorthingtonCrownJet:
        stepWorthington(dt);
        break;
      case SurfaceFluidScenario::LotusVsGlassWetting:
        stepLotusVsGlass(dt);
        break;
      case SurfaceFluidScenario::OobleckShearThicken:
        stepOobleck(dt);
        break;
      case SurfaceFluidScenario::HoneyRopeCoiling:
        stepHoneyCoiling(dt);
        break;
    }
  }

  updateSummary();
  return summary_;
}

void SurfaceTensionOobleck3DSolver::updateSummary() {
  summary_.sim_time_s = time_s_;
  const double gamma = cfg_.surface_tension_mn_m * 1.0e-3;
  const double rho = (cfg_.scenario == SurfaceFluidScenario::OobleckShearThicken) ? 1220.0
                   : (cfg_.scenario == SurfaceFluidScenario::HoneyRopeCoiling)    ? 1420.0
                                                                                  : 998.0;
  const double d_char = 0.014;  // 14 mm reference droplet diameter
  summary_.capillary_length_mm = capillaryLengthMm(cfg_.surface_tension_mn_m, rho);
  summary_.weber_number = (rho * cfg_.impact_speed_ms * cfg_.impact_speed_ms * d_char) / std::max(1e-4, gamma);
  summary_.ohnesorge_number = eff_visc_pas_ / std::sqrt(std::max(1e-6, rho * gamma * d_char));
  summary_.effective_viscosity_pas = eff_visc_pas_;
  summary_.peak_shear_rate_s = peak_shear_s_;
  summary_.peak_jet_height_cm = peak_jet_m_ * 100.0;
  summary_.crown_radius_cm = crown_rad_m_ * 100.0;
  summary_.lotus_rebound_cm = lotus_peak_y_m_ * 100.0;
  summary_.glass_wetting_diam_cm = glass_diam_m_ * 100.0;
  summary_.ball_depth_cm = ball_depth_m_ * 100.0;
  summary_.oobleck_jammed = oobleck_jammed_;

  int sat_active = 0;
  for (std::size_t i = 1; i < droplets_.size(); ++i) {
    if (droplets_[i].active) ++sat_active;
  }
  summary_.satellite_droplets = sat_active;

  if (cfg_.scenario == SurfaceFluidScenario::WorthingtonCrownJet) {
    summary_.scenario_name = "Worthington Splash Crown & Rebound Jet (Borosilicate Glass Tank)";
    summary_.regime_label = (summary_.weber_number > 80.0) ? "SPLASH CROWN + WORTHINGTON JET" : "CAPILLARY RIPPLE COALESCENCE";
    summary_.outcome = "CRYSTAL SPLASH CROWN + 65K-PHOTON QUASIRAY++ CAUSTICS READY";
  } else if (cfg_.scenario == SurfaceFluidScenario::LotusVsGlassWetting) {
    summary_.scenario_name = "Superhydrophobic Lotus Leaf (158 deg) vs Hydrophilic Glass (18 deg)";
    summary_.regime_label = (cfg_.contact_angle_deg >= 140.0) ? "CASSIE-BAXTER LOTUS BOUNCE" : "WENZEL PARTIAL WETTING";
    summary_.outcome = "LOTUS DROPLET REBOUNDS ELASTICALLY WHILE GLASS DROPLET WETS FLAT";
  } else if (cfg_.scenario == SurfaceFluidScenario::OobleckShearThicken) {
    summary_.scenario_name = "Non-Newtonian 55% Cornstarch Oobleck (Discontinuous Shear Thickening)";
    summary_.regime_label = oobleck_jammed_ ? "HYDROCLUSTER JAMMING SOLID (DST!)" : "CREAMY LIQUID RELAXATION";
    summary_.outcome = oobleck_jammed_
                           ? "OOBLECK SOLIDIFIED UNDER IMPACT -- STEEL BALL BOUNCED OFF LIQUID!"
                           : "LOW SHEAR RATE -- VISCOSITY RELAXED, STEEL BALL SLOWLY SINKING";
  } else {
    summary_.scenario_name = "Viscoelastic Golden Honey Liquid Rope Coiling (Arrhenius)";
    summary_.regime_label = "VISCOUS HELICAL BUCKLE COILING";
    summary_.outcome = "GOLDEN HONEY HELICAL ROPE COILING STABILIZED";
  }
}

FluidSurfaceMeshData SurfaceTensionOobleck3DSolver::buildFluidSurfaceMesh() const {
  FluidSurfaceMeshData m{};
  if (cfg_.scenario == SurfaceFluidScenario::LotusVsGlassWetting ||
      cfg_.scenario == SurfaceFluidScenario::HoneyRopeCoiling) {
    return m;
  }
  constexpr int N = kGridN;
  const bool is_oobleck = (cfg_.scenario == SurfaceFluidScenario::OobleckShearThicken);
  m.positions.reserve(static_cast<std::size_t>(N * N) * 3u);
  m.normals.reserve(static_cast<std::size_t>(N * N) * 3u);
  m.uvs.reserve(static_cast<std::size_t>(N * N) * 2u);
  m.colors.reserve(static_cast<std::size_t>(N * N) * 3u);

  for (int j = 0; j < N; ++j) {
    const float v = static_cast<float>(j) / static_cast<float>(N - 1);
    const float z = (v * 2.0f - 1.0f) * static_cast<float>(kTankHalfW);
    for (int i = 0; i < N; ++i) {
      const float u = static_cast<float>(i) / static_cast<float>(N - 1);
      const float x = (u * 2.0f - 1.0f) * static_cast<float>(kTankHalfW);
      const std::size_t idx = static_cast<std::size_t>(j * N + i);
      const float h = static_cast<float>(eta_[idx]);
      m.positions.push_back(x);
      m.positions.push_back(static_cast<float>(kRestWaterY) + h);
      m.positions.push_back(z);
      m.normals.push_back(0.0f); m.normals.push_back(1.0f); m.normals.push_back(0.0f);
      m.uvs.push_back(u); m.uvs.push_back(v);

      if (is_oobleck) {
        const float jam = static_cast<float>(clampD(jam_field_[idx], 0.0, 1.0));
        // Creamy ivory Oobleck shifting toward crisp porcelain-amber under hydrocluster jamming!
        m.colors.push_back(0.92f + 0.06f * jam);
        m.colors.push_back(0.88f - 0.14f * jam);
        m.colors.push_back(0.76f - 0.36f * jam);
      } else {
        const float crest = static_cast<float>(clampD(h * 5.0 + 0.35, 0.0, 1.0));
        m.colors.push_back(0.14f + 0.58f * crest);
        m.colors.push_back(0.66f + 0.30f * crest);
        m.colors.push_back(0.94f + 0.06f * crest);
      }
    }
  }
  for (int j = 0; j < N - 1; ++j) {
    for (int i = 0; i < N - 1; ++i) {
      const std::uint32_t a = static_cast<std::uint32_t>(j * N + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(N);
      const std::uint32_t d = c + 1u;
      m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
      m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }
  }
  return m;
}

FluidSurfaceMeshData SurfaceTensionOobleck3DSolver::buildHoneyRibbonMesh() const {
  FluidSurfaceMeshData m{};
  if (cfg_.scenario != SurfaceFluidScenario::HoneyRopeCoiling || coil_nodes_.size() < 4u) return m;
  constexpr int kSides = 10;
  const std::size_t n = coil_nodes_.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto& p = coil_nodes_[i];
    const auto& pn = coil_nodes_[std::min(n - 1u, i + 1u)];
    const auto& pp = coil_nodes_[i > 0u ? i - 1u : 0u];
    float tx = pn[0] - pp[0], ty = pn[1] - pp[1], tz = pn[2] - pp[2];
    const float tl = std::sqrt(tx * tx + ty * ty + tz * tz);
    if (tl > 1e-6f) { tx /= tl; ty /= tl; tz /= tl; } else { ty = 1.0f; }
    // Orthonormal ring frame
    float ux = (std::abs(ty) < 0.9f) ? 0.0f : 1.0f;
    float uy = (std::abs(ty) < 0.9f) ? 1.0f : 0.0f;
    float uz = 0.0f;
    float bx = uy * tz - uz * ty, by = uz * tx - ux * tz, bz = ux * ty - uy * tx;
    const float bl = std::sqrt(bx * bx + by * by + bz * bz);
    if (bl > 1e-6f) { bx /= bl; by /= bl; bz /= bl; }
    const float nx = ty * bz - tz * by, ny = tz * bx - tx * bz, nz = tx * by - ty * bx;
    const float rad = p[3];
    for (int s = 0; s < kSides; ++s) {
      const float a = (2.0f * static_cast<float>(kPi) * static_cast<float>(s)) / static_cast<float>(kSides);
      const float ca = std::cos(a), sa = std::sin(a);
      const float ox = bx * ca + nx * sa;
      const float oy = by * ca + ny * sa;
      const float oz = bz * ca + nz * sa;
      m.positions.push_back(p[0] + ox * rad);
      m.positions.push_back(p[1] + oy * rad);
      m.positions.push_back(p[2] + oz * rad);
      m.normals.push_back(ox); m.normals.push_back(oy); m.normals.push_back(oz);
      m.uvs.push_back(static_cast<float>(s) / static_cast<float>(kSides));
      m.uvs.push_back(static_cast<float>(i) / static_cast<float>(n));
      m.colors.push_back(0.95f); m.colors.push_back(0.62f); m.colors.push_back(0.08f);
    }
  }
  for (std::size_t i = 0; i + 1u < n; ++i) {
    for (int s = 0; s < kSides; ++s) {
      const int sn = (s + 1) % kSides;
      const std::uint32_t a = static_cast<std::uint32_t>(i * kSides + s);
      const std::uint32_t b = static_cast<std::uint32_t>(i * kSides + sn);
      const std::uint32_t c = static_cast<std::uint32_t>((i + 1u) * kSides + s);
      const std::uint32_t d = static_cast<std::uint32_t>((i + 1u) * kSides + sn);
      m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
      m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }
  }
  return m;
}

FluidSurfaceMeshData SurfaceTensionOobleck3DSolver::buildCausticPatternMesh() const {
  // Real-time analytical refractive caustic convergence map projected onto tank floor (WebGL2 preview)
  // computed from the negative Laplacian (focusing curvature) of the live capillary wave surface!
  FluidSurfaceMeshData m{};
  if (cfg_.scenario != SurfaceFluidScenario::WorthingtonCrownJet) return m;
  constexpr int N = kGridN;
  for (int j = 0; j < N; ++j) {
    const float v = static_cast<float>(j) / static_cast<float>(N - 1);
    const float z = (v * 2.0f - 1.0f) * static_cast<float>(kTankHalfW * 0.96);
    for (int i = 0; i < N; ++i) {
      const float u = static_cast<float>(i) / static_cast<float>(N - 1);
      const float x = (u * 2.0f - 1.0f) * static_cast<float>(kTankHalfW * 0.96);
      const int ci = std::clamp(i, 1, N - 2);
      const int cj = std::clamp(j, 1, N - 2);
      const std::size_t idx = static_cast<std::size_t>(cj * N + ci);
      const double curv = -(eta_[idx - 1] + eta_[idx + 1] + eta_[idx - N] + eta_[idx + N] - 4.0 * eta_[idx]);
      const float foc = static_cast<float>(clampD(0.28 + curv * 65.0, 0.08, 1.0));
      m.positions.push_back(x);
      m.positions.push_back(0.012f);
      m.positions.push_back(z);
      m.normals.push_back(0.0f); m.normals.push_back(1.0f); m.normals.push_back(0.0f);
      m.uvs.push_back(u); m.uvs.push_back(v);
      m.colors.push_back(0.45f * foc);
      m.colors.push_back(0.88f * foc);
      m.colors.push_back(1.00f * foc);
    }
  }
  for (int j = 0; j < N - 1; ++j) {
    for (int i = 0; i < N - 1; ++i) {
      const std::uint32_t a = static_cast<std::uint32_t>(j * N + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(N);
      const std::uint32_t d = c + 1u;
      m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
      m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }
  }
  return m;
}

void SurfaceTensionOobleck3DSolver::buildQuasiRayFluidDensityGrid(
    std::vector<float>& out_density,
    std::array<float, 3>& out_min,
    std::array<float, 3>& out_max) const {
  // Packs live 3D free-surface + Worthington jet + airborne droplets into QuasiRay++ 36^3 fluidDensity grid!
  constexpr int R = kVoxelRes;
  out_min = {static_cast<float>(-kTankHalfW), 0.01f, static_cast<float>(-kTankHalfW)};
  out_max = {static_cast<float>(+kTankHalfW), static_cast<float>(kTankHeight + 0.14), static_cast<float>(+kTankHalfW)};
  out_density.assign(static_cast<std::size_t>(R * R * R), 0.0f);

  const float sx = (out_max[0] - out_min[0]) / static_cast<float>(R - 1);
  const float sy = (out_max[1] - out_min[1]) / static_cast<float>(R - 1);
  const float sz = (out_max[2] - out_min[2]) / static_cast<float>(R - 1);

  for (int kz = 0; kz < R; ++kz) {
    const float wz = out_min[2] + static_cast<float>(kz) * sz;
    const int gj = std::clamp(static_cast<int>(((wz / kTankHalfW) * 0.5 + 0.5) * (kGridN - 1)), 0, kGridN - 1);
    for (int kx = 0; kx < R; ++kx) {
      const float wx = out_min[0] + static_cast<float>(kx) * sx;
      const int gi = std::clamp(static_cast<int>(((wx / kTankHalfW) * 0.5 + 0.5) * (kGridN - 1)), 0, kGridN - 1);
      const float surf_y = (cfg_.scenario == SurfaceFluidScenario::WorthingtonCrownJet ||
                            cfg_.scenario == SurfaceFluidScenario::OobleckShearThicken)
                               ? static_cast<float>(kRestWaterY + eta_[static_cast<std::size_t>(gj * kGridN + gi)])
                               : 0.0f;
      for (int ky = 0; ky < R; ++ky) {
        const float wy = out_min[1] + static_cast<float>(ky) * sy;
        float d = 0.0f;
        if (surf_y > 0.01f) {
          // Smooth signed-distance ramp across air-liquid interface (iso = 0.5 in QuasiRay++!)
          const float signed_h = surf_y - wy;
          d = static_cast<float>(clampD(0.5 + signed_h * 26.0, 0.0, 1.0));
        }
        // Splat airborne droplets (and Lotus/Glass droplets!) as smooth metaballs
        for (const auto& dr : droplets_) {
          if (!dr.active || dr.is_steel_ball) continue;
          const float dx = (wx - static_cast<float>(dr.x)) / static_cast<float>(dr.radius_m * dr.spread_xz);
          const float dy = (wy - static_cast<float>(dr.y)) / static_cast<float>(dr.radius_m * dr.squash_y);
          const float dz = (wz - static_cast<float>(dr.z)) / static_cast<float>(dr.radius_m * dr.spread_xz);
          const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
          const float m_val = static_cast<float>(clampD(0.5 + (1.0 - dist) * 2.4, 0.0, 1.0));
          d = std::max(d, m_val);
        }
        out_density[static_cast<std::size_t>(kx + ky * R + kz * R * R)] = d;
      }
    }
  }
}

std::string SurfaceTensionOobleck3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.3f,\"scenario_name\":\"%s\",\"regime_label\":\"%s\",\"outcome\":\"%s\","
      "\"weber_number\":%.1f,\"ohnesorge_number\":%.4f,\"capillary_length_mm\":%.2f,"
      "\"effective_viscosity_pas\":%.3f,\"peak_shear_rate_s\":%.1f,\"peak_jet_height_cm\":%.2f,"
      "\"crown_radius_cm\":%.2f,\"lotus_rebound_cm\":%.2f,\"glass_wetting_diam_cm\":%.2f,"
      "\"ball_depth_cm\":%.2f,\"coil_freq_hz\":%.2f,\"oobleck_jammed\":%s,\"satellite_droplets\":%d}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.regime_label.c_str(),
      summary_.outcome.c_str(), summary_.weber_number, summary_.ohnesorge_number,
      summary_.capillary_length_mm, summary_.effective_viscosity_pas, summary_.peak_shear_rate_s,
      summary_.peak_jet_height_cm, summary_.crown_radius_cm, summary_.lotus_rebound_cm,
      summary_.glass_wetting_diam_cm, summary_.ball_depth_cm, summary_.coil_freq_hz,
      summary_.oobleck_jammed ? "true" : "false", summary_.satellite_droplets);
  return std::string(buf);
}

std::string SurfaceTensionOobleck3DSolver::rheologyJson() const {
  // Returns shear-rate vs viscosity curve (log-spaced 0.5..300 s^-1) for live 2D rheology plot!
  std::string out = "{\"gamma_dot\":[";
  std::vector<double> gds;
  for (int i = 0; i < 24; ++i) {
    const double g = 0.5 * std::pow(600.0, static_cast<double>(i) / 23.0);
    gds.push_back(g);
    if (i) out.push_back(',');
    char b[32];
    std::snprintf(b, sizeof(b), "%.2f", g);
    out += b;
  }
  out += "],\"eta_oobleck\":[";
  for (std::size_t i = 0; i < gds.size(); ++i) {
    if (i) out.push_back(',');
    char b[32];
    std::snprintf(b, sizeof(b), "%.3f", oobleckViscosityPaS(gds[i], cfg_.oobleck_conc_pct));
    out += b;
  }
  out += "],\"cur_shear\":";
  char b2[64];
  std::snprintf(b2, sizeof(b2), "%.2f,\"cur_eta\":%.3f,\"honey_eta\":%.3f}",
                peak_shear_s_, eff_visc_pas_, honeyArrheniusViscosityPaS(cfg_.temperature_c));
  out += b2;
  return out;
}

}  // namespace ms
