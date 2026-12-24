// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/fluid_3d_phase_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

// Physical thermodynamic constants for H2O (SI)
constexpr double kTFreeze = 273.15;
constexpr double kTBoil = 373.15;
constexpr double kCpIce = 2108.0;       // J/(kg*K)
constexpr double kCpWater = 4184.0;     // J/(kg*K)
constexpr double kCpSteam = 2010.0;     // J/(kg*K)
constexpr double kLatentFusion = 334000.0;      // J/kg
constexpr double kLatentVapor = 2257000.0;      // J/kg
// Enthalpy milestones (reference H=0 at 273.15 K solid ice):
constexpr double kHSolidMelt = 0.0;
constexpr double kHLiquidZero = kLatentFusion;
constexpr double kHLiquidBoil = kHLiquidZero + kCpWater * (kTBoil - kTFreeze);
constexpr double kHSteamBoil = kHLiquidBoil + kLatentVapor;

double enthalpyFromTemp(double temp_k) noexcept {
  if (temp_k < kTFreeze) {
    return (temp_k - kTFreeze) * kCpIce;
  }
  if (temp_k <= kTBoil) {
    return kHLiquidZero + (temp_k - kTFreeze) * kCpWater;
  }
  return kHSteamBoil + (temp_k - kTBoil) * kCpSteam;
}

}  // namespace

Fluid3DPreset parseFluid3DPreset(std::string_view name) noexcept {
  if (name == "phase_change" || name == "boiling_freeze" || name == "boil" || name == "ice") {
    return Fluid3DPreset::BoilingFreezePhase3D;
  }
  if (name == "splash" || name == "crown_splash" || name == "droplet") {
    return Fluid3DPreset::CrownSplash3D;
  }
  return Fluid3DPreset::DamBreakPillar3D;
}

Fluid3DPhaseSolver::Fluid3DPhaseSolver(const Fluid3DConfig& cfg) : cfg_(cfg) {
  reset();
}

void Fluid3DPhaseSolver::updatePhaseFromEnthalpy(Fluid3DParticle& p) const noexcept {
  const double h = p.enthalpy_j_kg;
  if (h <= kHSolidMelt) {
    p.temperature_k = std::max(120.0, kTFreeze + h / kCpIce);
    p.ice_fraction = 1.0;
    p.vapor_fraction = 0.0;
    p.phase = FluidPhaseState::IceSolid;
  } else if (h < kHLiquidZero) {
    p.temperature_k = kTFreeze;
    p.ice_fraction = 1.0 - (h / kLatentFusion);
    p.vapor_fraction = 0.0;
    p.phase = (p.ice_fraction >= 0.5) ? FluidPhaseState::IceSolid : FluidPhaseState::LiquidWater;
  } else if (h <= kHLiquidBoil) {
    p.temperature_k = kTFreeze + (h - kHLiquidZero) / kCpWater;
    p.ice_fraction = 0.0;
    p.vapor_fraction = 0.0;
    p.phase = FluidPhaseState::LiquidWater;
  } else if (h < kHSteamBoil) {
    p.temperature_k = kTBoil;
    p.ice_fraction = 0.0;
    p.vapor_fraction = (h - kHLiquidBoil) / kLatentVapor;
    p.phase = (p.vapor_fraction >= 0.35) ? FluidPhaseState::SteamVapor : FluidPhaseState::LiquidWater;
  } else {
    p.temperature_k = std::min(1200.0, kTBoil + (h - kHSteamBoil) / kCpSteam);
    p.ice_fraction = 0.0;
    p.vapor_fraction = 1.0;
    p.phase = FluidPhaseState::SteamVapor;
  }
}

void Fluid3DPhaseSolver::reset() {
  time_s_ = 0.0;
  particles_.clear();

  const int scale = std::clamp(cfg_.resolution_scale, 1, 3);
  const double spacing = (scale == 1) ? 0.036 : (scale == 2 ? 0.025 : 0.019);
  cfg_.smoothing_h_m = spacing * 1.48;
  particle_mass_kg_ = cfg_.rest_density_kg_m3 * spacing * spacing * spacing;

  obs_min_ = {cfg_.domain_lx_m * 0.58, 0.0, cfg_.domain_lz_m * 0.32};
  obs_max_ = {cfg_.domain_lx_m * 0.72, cfg_.domain_ly_m * 0.68, cfg_.domain_lz_m * 0.68};

  auto addBlock = [&](double x0, double x1, double y0, double y1, double z0, double z1,
                      double temp_k, double vx, double vy, double vz) {
    for (double x = x0; x <= x1 + 1e-6; x += spacing) {
      for (double y = y0; y <= y1 + 1e-6; y += spacing) {
        for (double z = z0; z <= z1 + 1e-6; z += spacing) {
          Fluid3DParticle p;
          p.x = x;
          p.y = y;
          p.z = z;
          p.vx = vx;
          p.vy = vy;
          p.vz = vz;
          p.density_kg_m3 = cfg_.rest_density_kg_m3;
          p.temperature_k = temp_k;
          p.enthalpy_j_kg = enthalpyFromTemp(temp_k);
          updatePhaseFromEnthalpy(p);
          particles_.push_back(p);
        }
      }
    }
  };

  if (cfg_.preset == Fluid3DPreset::DamBreakPillar3D) {
    // Tall 3D water column on left side poised to collapse onto the concrete pillar
    addBlock(0.03, cfg_.domain_lx_m * 0.36, 0.03, cfg_.domain_ly_m * 0.72, 0.04, cfg_.domain_lz_m - 0.04,
             293.15, 0.25, 0.0, 0.0);
  } else if (cfg_.preset == Fluid3DPreset::BoilingFreezePhase3D) {
    // Pool resting over heated or cryogenic base plate
    const double initT = (cfg_.base_heater_temp_k > 350.0) ? 358.0 : ((cfg_.base_heater_temp_k < 270.0) ? 276.0 : 298.0);
    addBlock(0.06, cfg_.domain_lx_m - 0.06, 0.03, cfg_.domain_ly_m * 0.36, 0.06, cfg_.domain_lz_m - 0.06,
             initT, 0.0, 0.0, 0.0);
  } else {
    // Shallow pool + falling high-speed sphere droplet
    addBlock(0.04, cfg_.domain_lx_m - 0.04, 0.025, 0.11, 0.04, cfg_.domain_lz_m - 0.04,
             293.15, 0.0, 0.0, 0.0);
    const double cx = 0.5 * cfg_.domain_lx_m;
    const double cy = 0.30;
    const double cz = 0.5 * cfg_.domain_lz_m;
    const double r = 0.075;
    for (double x = cx - r; x <= cx + r; x += spacing * 0.92) {
      for (double y = cy - r; y <= cy + r; y += spacing * 0.92) {
        for (double z = cz - r; z <= cz + r; z += spacing * 0.92) {
          if ((x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz) <= r * r) {
            Fluid3DParticle p;
            p.x = x;
            p.y = y;
            p.z = z;
            p.vy = -2.8;
            p.density_kg_m3 = cfg_.rest_density_kg_m3;
            p.temperature_k = 295.0;
            p.enthalpy_j_kg = enthalpyFromTemp(295.0);
            updatePhaseFromEnthalpy(p);
            particles_.push_back(p);
          }
        }
      }
    }
  }

  refreshSummary(0.0);
}

Fluid3DSummary Fluid3DPhaseSolver::step(double dt_s) {
  const double total_dt = std::clamp(dt_s, 1e-4, 0.025);
  const int substeps = std::max(1, static_cast<int>(std::ceil(total_dt / 0.0025)));
  const double dt = total_dt / static_cast<double>(substeps);

  const std::size_t n = particles_.size();
  if (n == 0) return summary_;

  const double h = cfg_.smoothing_h_m;
  const double h2 = h * h;
  const double poly6 = 315.0 / (64.0 * kPi * std::pow(h, 9));
  const double spikyGrad = -45.0 / (kPi * std::pow(h, 6));
  const double viscLap = 45.0 / (kPi * std::pow(h, 6));
  const double c0 = 7.5;  // Weakly-compressible speed of sound (keeps density drift < 3%)
  const double B = cfg_.rest_density_kg_m3 * c0 * c0 / 7.0;

  // Spatial uniform hash grid dimensions
  const int gx = std::max(4, static_cast<int>(std::ceil(cfg_.domain_lx_m / h)) + 1);
  const int gy = std::max(4, static_cast<int>(std::ceil(cfg_.domain_ly_m / h)) + 1);
  const int gz = std::max(4, static_cast<int>(std::ceil(cfg_.domain_lz_m / h)) + 1);
  std::vector<std::vector<int>> cells(static_cast<std::size_t>(gx * gy * gz));

  auto cellIndex = [&](double x, double y, double z) -> std::array<int, 3> {
    return {
        std::clamp(static_cast<int>(std::floor(x / h)), 0, gx - 1),
        std::clamp(static_cast<int>(std::floor(y / h)), 0, gy - 1),
        std::clamp(static_cast<int>(std::floor(z / h)), 0, gz - 1),
    };
  };

  std::vector<std::array<double, 3>> acc(n);
  std::vector<double> dH(n, 0.0);
  double peak_obs_force_n = 0.0;

  for (int sub = 0; sub < substeps; ++sub) {
    for (auto& c : cells) c.clear();
    for (std::size_t i = 0; i < n; ++i) {
      const auto c = cellIndex(particles_[i].x, particles_[i].y, particles_[i].z);
      cells[static_cast<std::size_t>(c[0] + gx * (c[1] + gy * c[2]))].push_back(static_cast<int>(i));
    }

    // Pass 1: Density + Tait Equation of State pressure
    for (std::size_t i = 0; i < n; ++i) {
      auto& pi = particles_[i];
      const auto ci = cellIndex(pi.x, pi.y, pi.z);
      double rho = 0.0;
      for (int dz = -1; dz <= 1; ++dz) {
        const int nz = ci[2] + dz;
        if (nz < 0 || nz >= gz) continue;
        for (int dy = -1; dy <= 1; ++dy) {
          const int ny = ci[1] + dy;
          if (ny < 0 || ny >= gy) continue;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = ci[0] + dx;
            if (nx < 0 || nx >= gx) continue;
            for (int j : cells[static_cast<std::size_t>(nx + gx * (ny + gy * nz))]) {
              const auto& pj = particles_[static_cast<std::size_t>(j)];
              const double rx = pi.x - pj.x;
              const double ry = pi.y - pj.y;
              const double rz = pi.z - pj.z;
              const double r2 = rx * rx + ry * ry + rz * rz;
              if (r2 < h2) {
                const double diff = h2 - r2;
                rho += particle_mass_kg_ * poly6 * diff * diff * diff;
              }
            }
          }
        }
      }
      pi.density_kg_m3 = std::max(cfg_.rest_density_kg_m3 * 0.55, rho);
      const double ratio = pi.density_kg_m3 / cfg_.rest_density_kg_m3;
      const double r3 = ratio * ratio * ratio;
      const double r7 = r3 * r3 * ratio;
      pi.pressure_pa = std::max(0.0, B * (r7 - 1.0));
    }

    // Pass 2: Pressure gradient + viscosity + Akinci cohesion surface tension + heat conduction
    for (std::size_t i = 0; i < n; ++i) {
      const auto& pi = particles_[i];
      const auto ci = cellIndex(pi.x, pi.y, pi.z);
      double fx = 0.0, fy = 0.0, fz = 0.0;
      double q_cond = 0.0;

      // Temperature-dependent dynamic viscosity + ice solid stiffness
      const double mu_eff = (pi.phase == FluidPhaseState::IceSolid)
          ? 2.2
          : (pi.phase == FluidPhaseState::SteamVapor ? 0.00025 : cfg_.viscosity_pa_s * 18.0);

      for (int dz = -1; dz <= 1; ++dz) {
        const int nz = ci[2] + dz;
        if (nz < 0 || nz >= gz) continue;
        for (int dy = -1; dy <= 1; ++dy) {
          const int ny = ci[1] + dy;
          if (ny < 0 || ny >= gy) continue;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = ci[0] + dx;
            if (nx < 0 || nx >= gx) continue;
            for (int j : cells[static_cast<std::size_t>(nx + gx * (ny + gy * nz))]) {
              if (static_cast<std::size_t>(j) == i) continue;
              const auto& pj = particles_[static_cast<std::size_t>(j)];
              const double rx = pi.x - pj.x;
              const double ry = pi.y - pj.y;
              const double rz = pi.z - pj.z;
              const double r2 = rx * rx + ry * ry + rz * rz;
              if (r2 >= h2 || r2 < 1e-12) continue;
              const double r = std::sqrt(r2);
              const double hr = h - r;

              // Symmetric SPH pressure force
              const double pTerm = -particle_mass_kg_ *
                  (pi.pressure_pa / (pi.density_kg_m3 * pi.density_kg_m3) +
                   pj.pressure_pa / (pj.density_kg_m3 * pj.density_kg_m3)) *
                  spikyGrad * hr * hr / r;
              fx += pTerm * rx;
              fy += pTerm * ry;
              fz += pTerm * rz;

              // Viscosity force
              const double vTerm = mu_eff * particle_mass_kg_ * viscLap * hr /
                  (pi.density_kg_m3 * pj.density_kg_m3);
              fx += vTerm * (pj.vx - pi.vx);
              fy += vTerm * (pj.vy - pi.vy);
              fz += vTerm * (pj.vz - pi.vz);

              // Surface tension cohesion (strongest for liquid water)
              if (pi.phase == FluidPhaseState::LiquidWater && pj.phase == FluidPhaseState::LiquidWater) {
                const double coh = -cfg_.surface_tension_n_m * 0.45 * (r / h) * (1.0 - r / h) / r;
                fx += coh * rx;
                fy += coh * ry;
                fz += coh * rz;
              }

              // Inter-particle thermal conduction
              q_cond += 950.0 * (pj.temperature_k - pi.temperature_k) * (hr / h);
            }
          }
        }
      }

      // Gravity vs Thermal Buoyancy (Steam rises rapidly; ice & water sink)
      double g_eff = -kGravity;
      if (pi.phase == FluidPhaseState::SteamVapor) {
        g_eff = +4.8 * (0.4 + 0.6 * pi.vapor_fraction);
      } else if (pi.phase == FluidPhaseState::LiquidWater && pi.temperature_k > 310.0) {
        g_eff = -kGravity * (1.0 - 0.0025 * (pi.temperature_k - 300.0));
      }

      acc[i] = {fx, fy + g_eff, fz};

      // Base thermal plate heat transfer (conductive boundary layer at y < 0.08 m)
      double q_plate = 0.0;
      if (std::abs(cfg_.base_heater_temp_k - 293.15) > 2.0 && pi.y < 0.085) {
        const double prox = 1.0 - (pi.y / 0.085);
        // Strong convective boiling/freezing flux (W/kg) tuned for visible lab-timescale phase change
        q_plate = 18500.0 * prox * (cfg_.base_heater_temp_k - pi.temperature_k);
      }
      // Ambient upper radiative/convective cooling
      const double q_amb = -320.0 * (pi.temperature_k - 293.15) * (pi.y / std::max(0.1, cfg_.domain_ly_m));
      dH[i] = q_cond + q_plate + q_amb;
    }

    // Pass 3: Symplectic Euler integration + boundary & rigid pillar obstacle collision (FSI impulse)
    double sub_obs_impulse = 0.0;
    const double pad = 0.014;
    for (std::size_t i = 0; i < n; ++i) {
      auto& p = particles_[i];

      // Update enthalpy & phase state
      p.enthalpy_j_kg += dH[i] * dt;
      updatePhaseFromEnthalpy(p);

      if (p.phase == FluidPhaseState::IceSolid && p.y < 0.06) {
        // Frozen ice sheet adheres rigidly to cryogenic floor
        p.vx *= 0.85;
        p.vy *= 0.85;
        p.vz *= 0.85;
      } else {
        p.vx += acc[i][0] * dt;
        p.vy += acc[i][1] * dt;
        p.vz += acc[i][2] * dt;
      }

      // Clamp extreme velocities for numerical stability
      const double spd = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
      if (spd > 12.0) {
        const double s = 12.0 / spd;
        p.vx *= s;
        p.vy *= s;
        p.vz *= s;
      }

      p.x += p.vx * dt;
      p.y += p.vy * dt;
      p.z += p.vz * dt;

      // Tank wall collisions
      constexpr double kRest = 0.25;
      if (p.x < pad) { p.x = pad; p.vx = std::abs(p.vx) * kRest; }
      if (p.x > cfg_.domain_lx_m - pad) { p.x = cfg_.domain_lx_m - pad; p.vx = -std::abs(p.vx) * kRest; }
      if (p.y < pad) { p.y = pad; p.vy = std::abs(p.vy) * kRest; p.vx *= 0.96; p.vz *= 0.96; }
      if (p.y > cfg_.domain_ly_m - pad) { p.y = cfg_.domain_ly_m - pad; p.vy = -std::abs(p.vy) * kRest; }
      if (p.z < pad) { p.z = pad; p.vz = std::abs(p.vz) * kRest; }
      if (p.z > cfg_.domain_lz_m - pad) { p.z = cfg_.domain_lz_m - pad; p.vz = -std::abs(p.vz) * kRest; }

      // Rigid concrete pier obstacle AABB FSI impulse
      if (hasObstacle()) {
        const double m = 0.012;
        if (p.x > obs_min_[0] - m && p.x < obs_max_[0] + m &&
            p.y > obs_min_[1] - m && p.y < obs_max_[1] + m &&
            p.z > obs_min_[2] - m && p.z < obs_max_[2] + m) {
          const double dLeft = std::abs(p.x - (obs_min_[0] - m));
          const double dRight = std::abs((obs_max_[0] + m) - p.x);
          const double dTop = std::abs((obs_max_[1] + m) - p.y);
          const double dFront = std::abs(p.z - (obs_min_[2] - m));
          const double dBack = std::abs((obs_max_[2] + m) - p.z);
          const double dMin = std::min({dLeft, dRight, dTop, dFront, dBack});
          const double oldVx = p.vx, oldVy = p.vy, oldVz = p.vz;
          if (dMin == dLeft) { p.x = obs_min_[0] - m; p.vx = -std::abs(p.vx) * 0.35; }
          else if (dMin == dRight) { p.x = obs_max_[0] + m; p.vx = std::abs(p.vx) * 0.35; }
          else if (dMin == dTop) { p.y = obs_max_[1] + m; p.vy = std::abs(p.vy) * 0.35; }
          else if (dMin == dFront) { p.z = obs_min_[2] - m; p.vz = -std::abs(p.vz) * 0.35; }
          else { p.z = obs_max_[2] + m; p.vz = std::abs(p.vz) * 0.35; }
          const double dv = std::sqrt(
              (p.vx - oldVx) * (p.vx - oldVx) +
              (p.vy - oldVy) * (p.vy - oldVy) +
              (p.vz - oldVz) * (p.vz - oldVz));
          sub_obs_impulse += particle_mass_kg_ * dv;
        }
      }
    }
    peak_obs_force_n = std::max(peak_obs_force_n, sub_obs_impulse / dt);
    time_s_ += dt;
  }

  refreshSummary(peak_obs_force_n);
  return summary_;
}

void Fluid3DPhaseSolver::refreshSummary(double obs_force_n) {
  Fluid3DSummary s{};
  s.sim_time_s = time_s_;
  s.particle_count = static_cast<int>(particles_.size());
  s.obstacle_impact_force_n = obs_force_n;
  if (particles_.empty()) {
    summary_ = s;
    return;
  }
  double sumT = 0.0;
  s.min_temp_k = 1e9;
  s.max_temp_k = 0.0;
  for (const auto& p : particles_) {
    if (p.phase == FluidPhaseState::IceSolid) ++s.ice_count;
    else if (p.phase == FluidPhaseState::SteamVapor) ++s.steam_count;
    else ++s.liquid_count;
    const double spd = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
    s.peak_speed_m_s = std::max(s.peak_speed_m_s, spd);
    s.peak_pressure_kpa = std::max(s.peak_pressure_kpa, p.pressure_pa * 1e-3);
    s.min_temp_k = std::min(s.min_temp_k, p.temperature_k);
    s.max_temp_k = std::max(s.max_temp_k, p.temperature_k);
    sumT += p.temperature_k;
  }
  s.mean_temp_k = sumT / static_cast<double>(particles_.size());
  summary_ = s;
}

}  // namespace ms
