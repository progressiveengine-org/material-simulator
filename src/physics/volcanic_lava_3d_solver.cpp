// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/volcanic_lava_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kRhoLava = 2650.0;       // Molten basalt density (kg/m^3)
constexpr double kCpLava = 1150.0;        // Specific heat capacity (J/(kg*K))
constexpr double kStefanBoltz = 5.670374419e-8;
constexpr double kEmissivity = 0.92;
constexpr double kSolidusC = 920.0;       // Basalt solidus temperature (C)
constexpr double kLiquidusC = 1180.0;     // Basalt liquidus temperature (C)
constexpr double kAmbientC = 22.0;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float clampF(float v, float lo, float hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

inline double terrainNoise(double x, double z) noexcept {
  return 0.045 * std::sin(x * 2.1 + z * 1.4) +
         0.025 * std::cos(x * 4.3 - z * 3.1) +
         0.014 * std::sin(x * 7.8 + z * 6.5);
}

}  // namespace

LavaScenarioKind parseLavaScenario(std::string_view name) noexcept {
  if (name == "aa_viscous_breakout" || name == "aa") return LavaScenarioKind::AaViscousBreakout;
  if (name == "lava_ocean_quench" || name == "ocean") return LavaScenarioKind::LavaOceanQuench;
  if (name == "fissure_dam_breach" || name == "dam") return LavaScenarioKind::FissureDamBreach;
  return LavaScenarioKind::PahoehoeChannel;
}

VolcanicLava3DSolver::VolcanicLava3DSolver(const LavaFlowConfig& cfg) {
  reset(cfg);
}

void VolcanicLava3DSolver::reset(const LavaFlowConfig& cfg) {
  cfg_ = cfg;
  cfg_.eruption_temp_c = clampD(cfg_.eruption_temp_c, 960.0, 1250.0);
  cfg_.silica_pct = clampD(cfg_.silica_pct, 46.0, 64.0);
  cfg_.eruption_rate = clampD(cfg_.eruption_rate, 0.0, 2.5);
  cfg_.slope_deg = clampD(cfg_.slope_deg, 4.0, 28.0);
  cfg_.ambient_cool = clampD(cfg_.ambient_cool, 0.2, 3.0);

  dx_ = kDomainX / static_cast<double>(kNx);
  dz_ = kDomainZ / static_cast<double>(kNz);

  const std::size_t n = static_cast<std::size_t>(kNx * kNz);
  bed_.assign(n, 0.0f);
  h_.assign(n, 0.0f);
  h_next_.assign(n, 0.0f);
  t_core_.assign(n, static_cast<float>(kAmbientC));
  t_core_next_.assign(n, static_cast<float>(kAmbientC));
  t_surf_.assign(n, static_cast<float>(kAmbientC));
  crust_.assign(n, 0.0f);
  crack_.assign(n, 0.0f);
  speed_.assign(n, 0.0f);
  flow_u_.assign(n, 0.0f);
  flow_w_.assign(n, 0.0f);
  obs_.assign(n, 0u);

  sim_time_s_ = 0.0;
  surge_timer_s_ = 0.0;
  steam_flux_kgs_ = 0.0;
  rad_power_mw_ = 0.0;
  rng_ = 0x1A7A9911u;

  buildTerrainAndObstacles();

  // Seed initial active crater pool at upper volcanic vent so flow launches cleanly from frame 0!
  const double vent_x = -1.62;
  for (int k = 1; k < kNz - 1; ++k) {
    const double z = cellZ(k);
    for (int i = 1; i < kNx - 1; ++i) {
      const double x = cellX(i);
      const std::size_t id = idx(i, k);
      if (obs_[id]) continue;
      const double d = (cfg_.scenario == LavaScenarioKind::FissureDamBreach)
                           ? std::hypot((x - vent_x) * 1.4, z * 0.55)
                           : std::hypot(x - vent_x, z);
      if (d < 0.42) {
        const double w = std::exp(-(d * d) / (0.24 * 0.24));
        h_[id] = static_cast<float>(0.24 * w);
        t_core_[id] = static_cast<float>(cfg_.eruption_temp_c);
        t_surf_[id] = static_cast<float>(cfg_.eruption_temp_c - 35.0 * (1.0 - w));
        crack_[id] = static_cast<float>(0.85 * w);
      }
    }
  }

  spatter_.clear();
  spatter_.resize(kSpatterCount);
  for (auto& sp : spatter_) {
    sp.life = 10.0f;
    sp.max_life = 1.2f;
  }

  // Embedded 3D Navier-Stokes + Vorticity-Confinement Air-Mass CFD for volcanic smoke & ocean laze steam!
  AirFluidConfig acfg{};
  acfg.scenario = AirFluidScenario::BuoyantPlumeVortices;
  acfg.nx = 22; acfg.ny = 24; acfg.nz = 16;
  acfg.domain_w = kDomainX; acfg.domain_h = 3.4; acfg.domain_d = kDomainZ;
  acfg.buoyancy_strength = 3.2;
  acfg.vorticity_eps = 3.3;
  acfg.crosswind_ms = 0.35;
  acfg.smoke_dissipation = 0.990;
  acfg.use_maccormack = true;
  acfg.obstacle_enabled = false;
  air_cfd_.reset(acfg);

  updateSummary();
}

void VolcanicLava3DSolver::updateLiveControls(const LavaFlowConfig& cfg) {
  const bool geom_changed =
      (std::abs(cfg.slope_deg - cfg_.slope_deg) > 0.2) ||
      (cfg.dam_enabled != cfg_.dam_enabled) ||
      (cfg.ocean_enabled != cfg_.ocean_enabled);
  cfg_.eruption_temp_c = clampD(cfg.eruption_temp_c, 960.0, 1250.0);
  cfg_.silica_pct = clampD(cfg.silica_pct, 46.0, 64.0);
  cfg_.eruption_rate = clampD(cfg.eruption_rate, 0.0, 2.5);
  cfg_.slope_deg = clampD(cfg.slope_deg, 4.0, 28.0);
  cfg_.ambient_cool = clampD(cfg.ambient_cool, 0.2, 3.0);
  cfg_.dam_enabled = cfg.dam_enabled;
  cfg_.ocean_enabled = cfg.ocean_enabled;
  if (geom_changed) buildTerrainAndObstacles();
}

void VolcanicLava3DSolver::triggerEruptionSurge() {
  surge_timer_s_ = 3.5;
  // Launch a burst of incandescent lava spatter bombs from the crater rim!
  int fired = 0;
  for (auto& sp : spatter_) {
    if (fired >= 70) break;
    const double ang = nextRand01(rng_) * 2.0 * kPi;
    const double spd = 1.6 + nextRand01(rng_) * 2.4;
    sp.x = -1.62f + static_cast<float>((nextRand01(rng_) - 0.5) * 0.28);
    sp.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.28);
    sp.y = static_cast<float>(bed_[idx(kNx / 6, kNz / 2)] + 0.22);
    sp.vx = static_cast<float>(std::cos(ang) * spd * 0.65 + 0.75);
    sp.vy = static_cast<float>(2.4 + nextRand01(rng_) * 2.2);
    sp.vz = static_cast<float>(std::sin(ang) * spd * 0.65);
    sp.temp_c = static_cast<float>(cfg_.eruption_temp_c);
    sp.life = 0.0f;
    sp.max_life = 0.85f + static_cast<float>(nextRand01(rng_) * 0.85);
    ++fired;
  }
}

void VolcanicLava3DSolver::buildTerrainAndObstacles() {
  const double slope_tan = std::tan(cfg_.slope_deg * kPi / 180.0);
  const bool has_ocean = cfg_.ocean_enabled || (cfg_.scenario == LavaScenarioKind::LavaOceanQuench);
  const bool has_dam = cfg_.dam_enabled || (cfg_.scenario == LavaScenarioKind::FissureDamBreach);
  water_y_ = 0.32;
  shore_x_ = 0.42;

  for (int k = 0; k < kNz; ++k) {
    const double z = cellZ(k);
    for (int i = 0; i < kNx; ++i) {
      const double x = cellX(i);
      const std::size_t id = idx(i, k);

      // Sloped volcanic basalt flank descending from left (-2.3 m) to right (+2.3 m)
      double y = 0.34 + (0.95 - x) * slope_tan;

      // Gently carved natural lava channel meandering along z = 0.16 * sin(x * 1.4)
      const double ch_center = 0.14 * std::sin(x * 1.45);
      const double dz_ch = std::abs(z - ch_center);
      const double bank_raise = 0.28 * std::pow(clampD((dz_ch - 0.52) / 0.95, 0.0, 1.0), 1.65);
      y += bank_raise;

      // Raised volcanic crater cone rim behind the vent (x < -1.55)
      const double d_vent = std::hypot(x + 1.62, z);
      if (d_vent > 0.36 && d_vent < 0.95) {
        const double rim = std::exp(-std::pow((d_vent - 0.56) / 0.22, 2.0));
        // Leave downstream breach open (+X side of rim) so magma cascades out!
        const double breach_mask = clampD(1.0 - std::exp(-std::pow((x + 1.24) / 0.34, 2.0)) *
                                                    std::exp(-std::pow(z / 0.42, 2.0)),
                                          0.0, 1.0);
        y += 0.26 * rim * breach_mask;
      }

      // Natural rocky basalt outcrops & surface roughness
      y += terrainNoise(x, z);

      // Crisp volcanic sea cliff dropping straight into deep ocean at x = shore_x -> instant quench & obsidian!
      if (has_ocean) {
        const double drop = clampD((x - (shore_x_ - 0.12)) / 0.36, 0.0, 1.0);
        y = y * (1.0 - 0.72 * drop) - 0.18 * drop;
        if (x > shore_x_ + 0.06) y = std::min(y, water_y_ - 0.16);
      }

      // Concrete volcanic diversion dam barrier across channel at x = +0.25 m (Grindavik-style chevron dike!)
      obs_[id] = 0u;
      if (has_dam) {
        const double dam_x = 0.22 + 0.18 * std::abs(z);
        if (std::abs(x - dam_x) < 0.11 && std::abs(z) < 0.92) {
          y += 0.34;  // Physical raised dam crest (lava piles up behind it and can overtop if high enough!)
        }
      }

      // Two mid-slope basalt boulders in 'A'a scenario to split the creeping viscous lobe
      if (cfg_.scenario == LavaScenarioKind::AaViscousBreakout) {
        const double db1 = std::hypot(x + 0.18, z - 0.30);
        const double db2 = std::hypot(x - 0.52, z + 0.26);
        if (db1 < 0.24) y += 0.22 * (1.0 - db1 / 0.24);
        if (db2 < 0.26) y += 0.24 * (1.0 - db2 / 0.26);
      }

      bed_[id] = static_cast<float>(std::max(0.02, y));
    }
  }
}

double VolcanicLava3DSolver::effectiveViscosityPaS(double temp_c) const noexcept {
  // Vogel-Fulcher-Tammann + Einstein-Roscoe crystal-suspension viscosity law!
  // Fluid basalt (SiO2=49%, 1160 C) -> ~110 Pa*s; viscous andesite (SiO2=60%, 1040 C) -> ~2500+ Pa*s!
  const double si_factor = std::exp(0.24 * (cfg_.silica_pct - 49.0));
  const double dt_cool = std::max(0.0, 1180.0 - temp_c);
  const double arrh = std::exp(0.0175 * dt_cool);
  // Crystal fraction phi grows sharply below 1120 C toward solidus 920 C
  const double phi = clampD((1130.0 - temp_c) / (1130.0 - kSolidusC) * 0.62, 0.0, 0.60);
  const double crystal_mult = std::pow(std::max(0.04, 1.0 - phi / 0.64), -2.2);
  return clampD(95.0 * si_factor * arrh * crystal_mult, 45.0, 2.5e6);
}

double VolcanicLava3DSolver::binghamYieldPa(double temp_c) const noexcept {
  // Yield stress climbs from ~25 Pa (fluid molten basalt) to >6000 Pa (solidified basalt crust)!
  const double si_mult = 1.0 + 0.42 * std::max(0.0, cfg_.silica_pct - 49.0);
  const double phi = clampD((1140.0 - temp_c) / (1140.0 - kSolidusC), 0.0, 1.25);
  return (22.0 + 4800.0 * phi * phi * phi) * si_mult;
}

void VolcanicLava3DSolver::stepRheologyAndHeat(double dt) {
  const bool has_ocean = cfg_.ocean_enabled || (cfg_.scenario == LavaScenarioKind::LavaOceanQuench);
  const double surge_boost = (surge_timer_s_ > 0.0) ? 2.25 : 1.0;
  const double eff_rate = cfg_.eruption_rate * surge_boost;

  // 1. Inject molten magma at upper crater vent (or linear volcanic fissure!)
  if (eff_rate > 1e-4) {
    const double vent_x = -1.62;
    for (int k = 1; k < kNz - 1; ++k) {
      const double z = cellZ(k);
      for (int i = 1; i < kNx - 1; ++i) {
        const double x = cellX(i);
        const double d = (cfg_.scenario == LavaScenarioKind::FissureDamBreach)
                             ? std::hypot((x - vent_x) * 1.5, z * 0.48)
                             : std::hypot(x - vent_x, z);
        if (d > 0.38) continue;
        const std::size_t id = idx(i, k);
        const double w = std::exp(-(d * d) / (0.20 * 0.20));
        const double dh = 0.22 * eff_rate * w * dt;
        const double h_old = h_[id];
        const double h_new = std::min(0.62, h_old + dh);
        if (h_new > 1e-5) {
          t_core_[id] = static_cast<float>((t_core_[id] * h_old + cfg_.eruption_temp_c * (h_new - h_old)) / h_new);
          t_surf_[id] = static_cast<float>(std::max<double>(t_surf_[id], cfg_.eruption_temp_c - 30.0 * (1.0 - w)));
          crust_[id] *= static_cast<float>(clampD(1.0 - 1.8 * w * dt, 0.0, 1.0));
          crack_[id] = static_cast<float>(std::max<double>(crack_[id], 0.92 * w));
        }
        h_[id] = static_cast<float>(h_new);
      }
    }
  }

  // 2. Non-Newtonian Bingham-Arrhenius shallow viscoplastic flux integration!
  h_next_ = h_;
  t_core_next_ = t_core_;
  std::fill(flow_u_.begin(), flow_u_.end(), 0.0f);
  std::fill(flow_w_.begin(), flow_w_.end(), 0.0f);

  // Adaptive visual timescale acceleration so full volcanic channel flows reach ocean & dam vividly!
  const double flow_scale = 18.0;

  for (int k = 1; k < kNz - 1; ++k) {
    for (int i = 1; i < kNx - 1; ++i) {
      const std::size_t id = idx(i, k);
      const double hi = h_[id];
      if (hi < 1e-4) continue;
      const double eta_surf_i = static_cast<double>(bed_[id]) + hi;

      // Evaluate fluxes across +X, -X, +Z, -Z faces (symmetrized upwind conservative transfer!)
      const int di[4] = {1, -1, 0, 0};
      const int dk[4] = {0, 0, 1, -1};
      const double ds[4] = {dx_, dx_, dz_, dz_};

      double out_sum = 0.0;
      double q_out[4] = {0.0, 0.0, 0.0, 0.0};

      for (int f = 0; f < 4; ++f) {
        const int ni = i + di[f], nk = k + dk[f];
        const std::size_t nid = idx(ni, nk);
        const double eta_surf_n = static_cast<double>(bed_[nid]) + static_cast<double>(h_[nid]);
        const double grad = (eta_surf_i - eta_surf_n) / ds[f];
        if (grad <= 1e-4) continue;

        // Basal shear stress tau = rho * g * h * |grad(eta)| vs Bingham yield stress tau_y(T_core)!
        const double tau = kRhoLava * kGravity * hi * grad;
        const double t_eff = 0.78 * static_cast<double>(t_core_[id]) + 0.22 * static_cast<double>(t_surf_[id]);
        const double tau_y = binghamYieldPa(t_eff);
        if (tau <= tau_y) continue;  // Physically stalled on slope by Bingham yield threshold!

        const double bingham_fac = clampD(1.0 - tau_y / tau, 0.0, 1.0);
        const double visc = effectiveViscosityPaS(t_eff);
        // Lubrication discharge q = (rho * g * h^3 / (3 * eta)) * bingham_fac * grad
        const double q_phys = (kRhoLava * kGravity * hi * hi * hi / (3.0 * visc)) * bingham_fac * grad;
        const double q = q_phys * flow_scale;
        q_out[f] = q * (dt / ds[f]);
        out_sum += q_out[f];
      }

      // CFL limiter: never drain more than 36% of cell depth in one substep (strict positivity & mass conservation!)
      const double max_drain = 0.36 * hi;
      const double scale = (out_sum > max_drain && out_sum > 1e-9) ? (max_drain / out_sum) : 1.0;

      for (int f = 0; f < 4; ++f) {
        if (q_out[f] <= 0.0) continue;
        const double dh = q_out[f] * scale;
        const int ni = i + di[f], nk = k + dk[f];
        const std::size_t nid = idx(ni, nk);

        h_next_[id] -= static_cast<float>(dh);
        const double h_nb_before = static_cast<double>(h_next_[nid]);
        const double h_nb_after = h_nb_before + dh;
        h_next_[nid] = static_cast<float>(h_nb_after);

        // Thermal energy advection into downstream neighbor (upwind enthalpy mix!)
        if (h_nb_after > 1e-5) {
          const double t_nb = (h_nb_before < 1e-4)
                                  ? static_cast<double>(t_core_[id])
                                  : ((static_cast<double>(t_core_next_[nid]) * h_nb_before +
                                      static_cast<double>(t_core_[id]) * dh) / h_nb_after);
          t_core_next_[nid] = static_cast<float>(t_nb);
          // Advancing glowing toe breaks through dark crust!
          if (h_nb_before < 0.03) {
            t_surf_[nid] = static_cast<float>(std::max<double>(t_surf_[nid], t_nb - 45.0));
            crack_[nid] = static_cast<float>(std::max<double>(crack_[nid], 0.88));
          }
        }

        const double v_face = (hi > 1e-3) ? ((dh * ds[f]) / (dt * hi)) : 0.0;
        flow_u_[id] += static_cast<float>(di[f] * v_face);
        flow_w_[id] += static_cast<float>(dk[f] * v_face);
      }
    }
  }

  // Open outflow at right boundary if not ocean
  for (int k = 0; k < kNz; ++k) {
    h_next_[idx(kNx - 1, k)] *= 0.90f;
    h_next_[idx(0, k)] *= 0.95f;
  }
  for (int i = 0; i < kNx; ++i) {
    h_next_[idx(i, 0)] *= 0.92f;
    h_next_[idx(i, kNz - 1)] *= 0.92f;
  }

  h_.swap(h_next_);
  t_core_.swap(t_core_next_);

  // 3. Radiative Stefan-Boltzmann Cooling, Crust Growth, Strain-Rate Cracking & Ocean Leidenfrost Quench!
  double steam_sum = 0.0;
  double rad_sum_w = 0.0;
  const double cell_area = dx_ * dz_;

  for (int k = 1; k < kNz - 1; ++k) {
    for (int i = 1; i < kNx - 1; ++i) {
      const std::size_t id = idx(i, k);
      const double hi = h_[id];
      if (hi < 0.004) {
        t_surf_[id] = static_cast<float>(kAmbientC);
        t_core_[id] = static_cast<float>(kAmbientC);
        crust_[id] = 0.0f;
        crack_[id] = 0.0f;
        speed_[id] = 0.0f;
        continue;
      }

      const double spd = std::hypot(flow_u_[id], flow_w_[id]);
      speed_[id] = static_cast<float>(spd);

      // Compute local velocity gradient magnitude -> mechanical stretching tears cooled dark crust open!
      const double dudx = (flow_u_[idx(i + 1, k)] - flow_u_[idx(i - 1, k)]) / (2.0 * dx_);
      const double dwdz = (flow_w_[idx(i, k + 1)] - flow_w_[idx(i, k - 1)]) / (2.0 * dz_);
      const double dudz = (flow_u_[idx(i, k + 1)] - flow_u_[idx(i, k - 1)]) / (2.0 * dz_);
      const double dwdx = (flow_w_[idx(i + 1, k)] - flow_w_[idx(i - 1, k)]) / (2.0 * dx_);
      const double strain_rate = std::sqrt(dudx * dudx + dwdz * dwdz + 0.5 * (dudz + dwdx) * (dudz + dwdx));

      const bool submerged = has_ocean && (static_cast<double>(bed_[id]) < water_y_ + 0.04);
      const double ts_k = static_cast<double>(t_surf_[id]) + 273.15;
      const double ta_k = kAmbientC + 273.15;

      // Stefan-Boltzmann radiation + air convection (or massive Leidenfrost ocean water quench!)
      const double q_rad = kEmissivity * kStefanBoltz * (std::pow(ts_k, 4.0) - std::pow(ta_k, 4.0));
      rad_sum_w += q_rad * cell_area;
      const double h_conv = submerged ? 580.0 : (18.0 * cfg_.ambient_cool);
      const double q_conv = h_conv * std::max(0.0, static_cast<double>(t_surf_[id]) - kAmbientC);
      const double q_loss = (q_rad * cfg_.ambient_cool + q_conv);

      // Core-to-surface conductive heat transfer (strongly insulated by solidified basalt skin!)
      const double c_th = std::max(0.024, static_cast<double>(crust_[id]) + 0.018);
      const double q_core_to_surf = 0.32 * (static_cast<double>(t_core_[id]) - static_cast<double>(t_surf_[id])) / c_th;

      // Thin radiating basalt skin (1.4 cm) cools rapidly into dark crust while thick molten core retains 1100+ C!
      const double skin_cap = kRhoLava * kCpLava * 0.014;
      const double core_cap = kRhoLava * kCpLava * std::max(0.045, hi);

      const double cool_boost = 9.5;
      double ts_new = static_cast<double>(t_surf_[id]) + ((q_core_to_surf - q_loss) / skin_cap) * dt * cool_boost;
      double tc_new = static_cast<double>(t_core_[id]) - ((std::max(0.0, q_core_to_surf) * 0.45 + q_loss * 0.16) / core_cap) * dt * cool_boost;

      // Mechanical tearing rips dark crust open at high strain-rate zones, partially exposing hot core!
      const double tear_target = clampD(strain_rate * 0.50 + spd * 0.38, 0.0, 1.0) * (submerged ? 0.30 : 1.0);
      double cr_open = static_cast<double>(crack_[id]);
      cr_open += (tear_target - cr_open) * clampD(3.2 * dt, 0.0, 1.0);
      if (cr_open > 0.45 && !submerged) {
        ts_new = ts_new + (tc_new - ts_new) * clampD((cr_open - 0.45) * 0.55 * dt * 2.0, 0.0, 0.35);
      }

      // Basalt crust thickness grows rapidly once surface drops below solidus (920 C)
      double delta_c = static_cast<double>(crust_[id]);
      if (ts_new < kSolidusC) {
        const double grow = (submerged ? 0.028 : 0.0068) * ((kSolidusC - ts_new) / 420.0) * cfg_.ambient_cool * dt;
        delta_c = std::min(hi * 0.95, delta_c + grow);
      } else {
        delta_c = std::max(0.0, delta_c - 0.004 * dt);
      }
      delta_c *= (1.0 - 0.10 * cr_open * dt);

      if (submerged && static_cast<double>(t_surf_[id]) > 140.0) {
        // Latent heat of water vaporization (2.26 MJ/kg) -> steam generation rate (kg/s)!
        const double q_boil_w = q_conv * cell_area * 12.0;  // Scaled physical lava-shore interaction area
        steam_sum += q_boil_w / 2.26e6;
      }

      t_surf_[id] = clampF(static_cast<float>(ts_new), static_cast<float>(kAmbientC), static_cast<float>(cfg_.eruption_temp_c));
      t_core_[id] = clampF(static_cast<float>(tc_new), static_cast<float>(kAmbientC), static_cast<float>(cfg_.eruption_temp_c));
      crust_[id] = clampF(static_cast<float>(delta_c), 0.0f, 0.50f);
      crack_[id] = clampF(static_cast<float>(cr_open), 0.0f, 1.0f);
    }
  }

  steam_flux_kgs_ = steam_sum;
  rad_power_mw_ = (rad_sum_w * 45.0) * 1e-6;  // Scaled to real volcano channel width (~15 m)
}

void VolcanicLava3DSolver::stepSpatterAndCfd(double dt) {
  const bool has_ocean = cfg_.ocean_enabled || (cfg_.scenario == LavaScenarioKind::LavaOceanQuench);
  if (surge_timer_s_ > 0.0) surge_timer_s_ = std::max(0.0, surge_timer_s_ - dt);

  // 1. Inject hot volcanic volcanic gas/smoke above crater & active incandescent channel, plus MASSIVE white steam at ocean quench!
  const double vent_y = static_cast<double>(bed_[idx(kNx / 6, kNz / 2)]) + 0.16;
  const double vent_smoke = (cfg_.eruption_rate > 0.05) ? (0.85 + (surge_timer_s_ > 0.0 ? 0.9 : 0.0)) : 0.25;
  air_cfd_.injectThermalSmokeSource(-1.60, vent_y, 0.0, 0.34, 240.0 * dt * 6.0,
                                    vent_smoke * dt * 5.2, 0.35 * dt, 1.45 * dt, 0.0);

  // Subtle sulfur/heat shimmer smoke rising along mid-channel active lava
  const double mid_y = static_cast<double>(bed_[idx(kNx / 2, kNz / 2)]) + 0.12;
  if (summary_.peak_temp_c > 750.0) {
    air_cfd_.injectThermalSmokeSource(-0.20, mid_y, 0.0, 0.42, 165.0 * dt * 5.0,
                                      0.52 * dt * 4.5, 0.30 * dt, 0.95 * dt, 0.0);
  }

  // Hydrothermal Ocean Quench: massive rising white laze steam column right where molten lava hits sea water!
  if (has_ocean && steam_flux_kgs_ > 0.05) {
    const double st_gain = clampD(steam_flux_kgs_ * 0.95, 0.6, 2.8);
    air_cfd_.injectThermalSmokeSource(shore_x_ + 0.18, water_y_ + 0.14, 0.0, 0.44,
                                      190.0 * dt * 6.5, 2.35 * st_gain * dt * 7.5,
                                      0.40 * dt, 1.95 * dt, 0.0);
    air_cfd_.injectThermalSmokeSource(shore_x_ + 0.35, water_y_ + 0.16, 0.32, 0.30,
                                      150.0 * dt * 5.5, 1.85 * st_gain * dt * 6.5,
                                      0.35 * dt, 1.65 * dt, 0.12 * dt);
    air_cfd_.injectThermalSmokeSource(shore_x_ + 0.35, water_y_ + 0.16, -0.32, 0.30,
                                      150.0 * dt * 5.5, 1.85 * st_gain * dt * 6.5,
                                      0.35 * dt, 1.65 * dt, -0.12 * dt);
  }
  (void)air_cfd_.step(dt, false);

  // 2. Incandescent ballistic lava spatter & glowing bombs popping out of crater vent & ocean steam explosions!
  const float fdt = static_cast<float>(dt);
  for (auto& sp : spatter_) {
    sp.life += fdt;
    if (sp.life < sp.max_life) {
      sp.vy -= 5.8f * fdt;
      sp.x += sp.vx * fdt;
      sp.y += sp.vy * fdt;
      sp.z += sp.vz * fdt;
      sp.temp_c = std::max(550.0f, sp.temp_c - 320.0f * fdt);
      if (sp.y < 0.05f) sp.life = sp.max_life + 1.0f;
    } else if ((cfg_.eruption_rate > 0.1 || surge_timer_s_ > 0.0) && nextRand01(rng_) < 0.14) {
      const bool ocean_pop = (has_ocean && steam_flux_kgs_ > 0.1 && nextRand01(rng_) < 0.35);
      const double ang = nextRand01(rng_) * 2.0 * kPi;
      const double spd = 0.65 + nextRand01(rng_) * 1.35;
      sp.x = ocean_pop ? static_cast<float>(shore_x_ + 0.15 + (nextRand01(rng_) - 0.5) * 0.45)
                       : static_cast<float>(-1.62 + (nextRand01(rng_) - 0.5) * 0.30);
      sp.z = static_cast<float>((nextRand01(rng_) - 0.5) * (ocean_pop ? 0.80 : 0.32));
      sp.y = static_cast<float>(ocean_pop ? (water_y_ + 0.08) : (vent_y + 0.06));
      sp.vx = static_cast<float>(std::cos(ang) * spd * 0.55 + (ocean_pop ? 0.0 : 0.45));
      sp.vy = static_cast<float>((ocean_pop ? 1.55 : 1.85) + nextRand01(rng_) * 1.45);
      sp.vz = static_cast<float>(std::sin(ang) * spd * 0.55);
      sp.temp_c = static_cast<float>(cfg_.eruption_temp_c);
      sp.life = 0.0f;
      sp.max_life = 0.65f + static_cast<float>(nextRand01(rng_) * 0.65);
    }
  }
}

LavaFlowSummary VolcanicLava3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 1e-4, 0.035);
  sim_time_s_ += dt;
  // Substep rheology twice for rock-solid Bingham-Arrhenius stability
  stepRheologyAndHeat(dt * 0.5);
  stepRheologyAndHeat(dt * 0.5);
  stepSpatterAndCfd(dt);
  updateSummary();
  return summary_;
}

void VolcanicLava3DSolver::updateSummary() {
  const bool has_ocean = cfg_.ocean_enabled || (cfg_.scenario == LavaScenarioKind::LavaOceanQuench);
  const bool has_dam = cfg_.dam_enabled || (cfg_.scenario == LavaScenarioKind::FissureDamBreach);
  const double cell_area = dx_ * dz_;

  double peak_t = kAmbientC, sum_ts = 0.0, sum_cr = 0.0, sum_crack = 0.0;
  double max_h = 0.0, max_spd = 0.0, vol = 0.0, obs_area = 0.0;
  double max_x = -1.62, dam_h = 0.0;
  bool overtop = false;
  int wet_cnt = 0;

  for (int k = 1; k < kNz - 1; ++k) {
    const double z = cellZ(k);
    for (int i = 1; i < kNx - 1; ++i) {
      const std::size_t id = idx(i, k);
      const double hi = h_[id];
      if (hi < 0.008) continue;
      const double x = cellX(i);
      vol += hi * cell_area;
      if (hi > max_h) max_h = hi;
      if (t_core_[id] > peak_t) peak_t = t_core_[id];
      if (speed_[id] > max_spd) max_spd = speed_[id];
      if (x > max_x) max_x = x;
      sum_ts += t_surf_[id];
      sum_cr += crust_[id];
      sum_crack += crack_[id];
      ++wet_cnt;

      if (has_ocean && static_cast<double>(bed_[id]) < water_y_ + 0.04 && t_surf_[id] < 650.0f) {
        obs_area += cell_area;
      }
      if (has_dam) {
        const double dam_x = 0.22 + 0.18 * std::abs(z);
        if (x > dam_x - 0.35 && x < dam_x - 0.05 && std::abs(z) < 0.85) {
          if (hi > dam_h) dam_h = hi;
        }
        if (x > dam_x + 0.18 && std::abs(z) < 0.80 && hi > 0.025) overtop = true;
      }
    }
  }

  const double mean_ts = (wet_cnt > 0) ? (sum_ts / wet_cnt) : kAmbientC;
  summary_.sim_time_s = sim_time_s_;
  summary_.peak_temp_c = peak_t;
  summary_.mean_crust_temp_c = mean_ts;
  summary_.mean_crust_mm = (wet_cnt > 0) ? ((sum_cr / wet_cnt) * 1000.0) : 0.0;
  summary_.max_depth_m = max_h;
  summary_.front_advance_m = std::max(0.0, max_x - (-1.62));
  summary_.peak_speed_ms = max_spd;
  summary_.eff_viscosity_pas = effectiveViscosityPaS(0.65 * peak_t + 0.35 * mean_ts);
  summary_.total_volume_m3 = vol;
  summary_.radiative_power_mw = rad_power_mw_;
  summary_.steam_flux_kgs = steam_flux_kgs_;
  summary_.obsidian_area_m2 = obs_area;
  summary_.crack_fraction_pct = (wet_cnt > 0) ? clampD((sum_crack / wet_cnt) * 100.0, 0.0, 100.0) : 0.0;
  summary_.dam_pileup_m = dam_h;
  summary_.dam_overtopped = overtop;
  summary_.flow_stalled = (cfg_.eruption_rate < 0.05 && max_spd < 0.03);

  if (cfg_.scenario == LavaScenarioKind::PahoehoeChannel) {
    summary_.scenario_name = "Hawaiian Basalt Pahoehoe Channel (1160 C, Ropy Crust & Glowing Cracks)";
  } else if (cfg_.scenario == LavaScenarioKind::AaViscousBreakout) {
    summary_.scenario_name = "Viscous Andesite 'A'a Flow (1040 C, Thick Clinker Crust & Breakout Front)";
  } else if (cfg_.scenario == LavaScenarioKind::LavaOceanQuench) {
    summary_.scenario_name = "Lava-Ocean Hydrothermal Quench (Obsidian Pillows & 3D Laze Steam Plume)";
  } else {
    summary_.scenario_name = "Volcanic Fissure Eruption & Diversion Dam Retention / Overtopping";
  }

  if (summary_.flow_stalled) {
    summary_.flow_regime = "BINGHAM SOLIDIFICATION: BASALT CRUST FROZEN ON SLOPE";
    summary_.outcome = "RADIATIVE COOLING RAISED YIELD STRESS ABOVE GRAVITY -> LAVA FLOW FROZE SOLID!";
  } else if (has_ocean && steam_flux_kgs_ > 0.12) {
    summary_.flow_regime = "LEIDENFROST OCEAN QUENCH + OBSIDIAN GLASS FORMATION";
    summary_.outcome = "1160 C BASALT HITTING SEA WATER -> GLASSY PILLOW OBSIDIAN & MASSIVE 3D STEAM PLUME!";
  } else if (has_dam) {
    summary_.flow_regime = overtop ? "DIVERSION DAM OVERTOPPED BY MAGMA HEAD!" : "DIVERSION BARRIER CONTAINING LAVA PILE-UP";
    summary_.outcome = overtop ? "HYDROSTATIC MAGMA HEAD BREACHED BARRIER CREST -- SPILLING DOWN-SLOPE!"
                               : "DIVERSION DIKE HOLDING BACK MOLTEN MAGMA -- POOL DEPTH RISING BEHIND WALL!";
  } else if (cfg_.silica_pct > 55.0) {
    summary_.flow_regime = "HIGH-VISCOSITY 'A'A LOBE + THICK CLINKER CRUST";
    summary_.outcome = "SILICA-RICH MAGMA CREEPING UNDER HEAVY DARK CRUST WITH INCANDESCENT BREAKOUTS!";
  } else {
    summary_.flow_regime = "FLUID PAHOEHOE CHANNEL + RADIATING BASALT LEVEES";
    summary_.outcome = "1160 C MOLTEN CORE TEARING DARK BASALT CRUST INTO INCANDESCENT VEINS!";
  }
}

LavaMeshData VolcanicLava3DSolver::buildTerrainMesh() const {
  LavaMeshData m{};
  const std::size_t nv = static_cast<std::size_t>(kNx * kNz);
  m.positions.reserve(nv * 3u);
  m.normals.reserve(nv * 3u);
  m.uvs.reserve(nv * 2u);
  m.indices.reserve(static_cast<std::size_t>((kNx - 1) * (kNz - 1) * 6));

  for (int k = 0; k < kNz; ++k) {
    const float z = static_cast<float>(cellZ(k));
    const float v = static_cast<float>(k) / static_cast<float>(kNz - 1);
    for (int i = 0; i < kNx; ++i) {
      const float x = static_cast<float>(cellX(i));
      const float u = static_cast<float>(i) / static_cast<float>(kNx - 1);
      const float y = bed_[idx(i, k)];
      m.positions.push_back(x); m.positions.push_back(y); m.positions.push_back(z);
      m.uvs.push_back(u); m.uvs.push_back(v);

      const int il = std::max(0, i - 1), ir = std::min(kNx - 1, i + 1);
      const int kd = std::max(0, k - 1), ku = std::min(kNz - 1, k + 1);
      const float dydx = (bed_[idx(ir, k)] - bed_[idx(il, k)]) / static_cast<float>((ir - il) * dx_);
      const float dydz = (bed_[idx(i, ku)] - bed_[idx(i, kd)]) / static_cast<float>((ku - kd) * dz_);
      const float len = std::sqrt(dydx * dydx + 1.0f + dydz * dydz);
      m.normals.push_back(-dydx / len); m.normals.push_back(1.0f / len); m.normals.push_back(-dydz / len);
    }
  }
  for (int k = 0; k < kNz - 1; ++k) {
    for (int i = 0; i < kNx - 1; ++i) {
      const std::uint32_t a = static_cast<std::uint32_t>(k * kNx + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNx);
      const std::uint32_t d = c + 1u;
      m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
      m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }
  }

  // Add solid 3D geological bedrock cutaway skirts down to y = 0 on all 4 sides so volcano is a chunky 3D block!
  auto addSkirtQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1, float nx, float nz) {
    const std::uint32_t base = static_cast<std::uint32_t>(m.positions.size() / 3u);
    const float pts[4][3] = {{x0, y0, z0}, {x1, y1, z1}, {x1, 0.0f, z1}, {x0, 0.0f, z0}};
    const float uvs[4][2] = {{0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}};
    for (int p = 0; p < 4; ++p) {
      m.positions.push_back(pts[p][0]); m.positions.push_back(pts[p][1]); m.positions.push_back(pts[p][2]);
      m.normals.push_back(nx); m.normals.push_back(0.0f); m.normals.push_back(nz);
      m.uvs.push_back(uvs[p][0]); m.uvs.push_back(uvs[p][1]);
    }
    m.indices.push_back(base); m.indices.push_back(base + 1u); m.indices.push_back(base + 2u);
    m.indices.push_back(base); m.indices.push_back(base + 2u); m.indices.push_back(base + 3u);
  };
  for (int i = 0; i < kNx - 1; ++i) {
    const float x0 = static_cast<float>(cellX(i)), x1 = static_cast<float>(cellX(i + 1));
    const float zf = static_cast<float>(cellZ(kNz - 1)), zb = static_cast<float>(cellZ(0));
    addSkirtQuad(x0, bed_[idx(i, kNz - 1)], zf, x1, bed_[idx(i + 1, kNz - 1)], zf, 0.0f, 1.0f);
    addSkirtQuad(x1, bed_[idx(i + 1, 0)], zb, x0, bed_[idx(i, 0)], zb, 0.0f, -1.0f);
  }
  for (int k = 0; k < kNz - 1; ++k) {
    const float z0 = static_cast<float>(cellZ(k)), z1 = static_cast<float>(cellZ(k + 1));
    const float xl = static_cast<float>(cellX(0)), xr = static_cast<float>(cellX(kNx - 1));
    addSkirtQuad(xl, bed_[idx(0, k)], z0, xl, bed_[idx(0, k + 1)], z1, -1.0f, 0.0f);
    addSkirtQuad(xr, bed_[idx(kNx - 1, k + 1)], z1, xr, bed_[idx(kNx - 1, k)], z0, 1.0f, 0.0f);
  }
  return m;
}

LavaMeshData VolcanicLava3DSolver::buildLavaSurfaceMesh() const {
  LavaMeshData m{};
  const std::size_t nv = static_cast<std::size_t>(kNx * kNz);
  m.positions.resize(nv * 3u, 0.0f);
  m.normals.resize(nv * 3u, 0.0f);
  m.uvs.resize(nv * 2u, 0.0f);
  m.indices.reserve(static_cast<std::size_t>((kNx - 1) * (kNz - 1) * 6));

  std::vector<float> surf_y(nv, 0.0f);
  for (int k = 0; k < kNz; ++k) {
    for (int i = 0; i < kNx; ++i) {
      const std::size_t id = idx(i, k);
      const float hi = h_[id];
      // Tuck dry cells slightly below basalt terrain so wet lava edge forms a steep, crisp 3D molten lobe front!
      surf_y[id] = (hi > 0.005f) ? (bed_[id] + hi + 0.012f) : (bed_[id] - 0.032f);
    }
  }

  for (int k = 0; k < kNz; ++k) {
    const float z = static_cast<float>(cellZ(k));
    const float v = (static_cast<float>(k) + 0.5f) / static_cast<float>(kNz);
    for (int i = 0; i < kNx; ++i) {
      const std::size_t id = idx(i, k);
      const float x = static_cast<float>(cellX(i));
      const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(kNx);
      m.positions[id * 3u + 0u] = x;
      m.positions[id * 3u + 1u] = surf_y[id];
      m.positions[id * 3u + 2u] = z;
      m.uvs[id * 2u + 0u] = u;
      m.uvs[id * 2u + 1u] = v;

      const int il = std::max(0, i - 1), ir = std::min(kNx - 1, i + 1);
      const int kd = std::max(0, k - 1), ku = std::min(kNz - 1, k + 1);
      const float dydx = (surf_y[idx(ir, k)] - surf_y[idx(il, k)]) / static_cast<float>((ir - il) * dx_);
      const float dydz = (surf_y[idx(i, ku)] - surf_y[idx(i, kd)]) / static_cast<float>((ku - kd) * dz_);
      const float len = std::sqrt(dydx * dydx + 1.0f + dydz * dydz);
      m.normals[id * 3u + 0u] = -dydx / len;
      m.normals[id * 3u + 1u] = 1.0f / len;
      m.normals[id * 3u + 2u] = -dydz / len;
    }
  }

  // Only emit triangles touching at least one active wet lava cell (crisp shoreline & zero z-fighting on dry rock!)
  for (int k = 0; k < kNz - 1; ++k) {
    for (int i = 0; i < kNx - 1; ++i) {
      const std::uint32_t a = static_cast<std::uint32_t>(k * kNx + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNx);
      const std::uint32_t d = c + 1u;
      if (h_[a] > 0.005f || h_[b] > 0.005f || h_[c] > 0.005f) {
        m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
      }
      if (h_[b] > 0.005f || h_[c] > 0.005f || h_[d] > 0.005f) {
        m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
      }
    }
  }
  return m;
}

std::string VolcanicLava3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"flow_regime\":\"%s\",\"outcome\":\"%s\","
      "\"peak_temp_c\":%.0f,\"mean_crust_temp_c\":%.0f,\"mean_crust_mm\":%.1f,"
      "\"max_depth_m\":%.2f,\"front_advance_m\":%.2f,\"peak_speed_ms\":%.2f,"
      "\"eff_viscosity_pas\":%.0f,\"total_volume_m3\":%.3f,\"radiative_power_mw\":%.2f,"
      "\"steam_flux_kgs\":%.2f,\"obsidian_area_m2\":%.2f,\"crack_fraction_pct\":%.1f,"
      "\"dam_pileup_m\":%.2f,\"dam_overtopped\":%s,\"flow_stalled\":%s}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.flow_regime.c_str(),
      summary_.outcome.c_str(), summary_.peak_temp_c, summary_.mean_crust_temp_c,
      summary_.mean_crust_mm, summary_.max_depth_m, summary_.front_advance_m,
      summary_.peak_speed_ms, summary_.eff_viscosity_pas, summary_.total_volume_m3,
      summary_.radiative_power_mw, summary_.steam_flux_kgs, summary_.obsidian_area_m2,
      summary_.crack_fraction_pct, summary_.dam_pileup_m,
      summary_.dam_overtopped ? "true" : "false", summary_.flow_stalled ? "true" : "false");
  return std::string(buf);
}

std::string VolcanicLava3DSolver::profileJson() const {
  // Down-slope centerline profile: Core Temp (C), Surface Crust Temp (C), and Lava Depth (cm)!
  const int kc = kNz / 2;
  std::string out = "{\"x\":[";
  for (int i = 0; i < kNx; i += 2) {
    if (i) out.push_back(',');
    char b[20]; std::snprintf(b, sizeof(b), "%.2f", cellX(i) + 1.62); out += b;
  }
  out += "],\"t_core\":[";
  for (int i = 0; i < kNx; i += 2) {
    if (i) out.push_back(',');
    char b[20]; std::snprintf(b, sizeof(b), "%.0f", t_core_[idx(i, kc)]); out += b;
  }
  out += "],\"t_surf\":[";
  for (int i = 0; i < kNx; i += 2) {
    if (i) out.push_back(',');
    char b[20]; std::snprintf(b, sizeof(b), "%.0f", t_surf_[idx(i, kc)]); out += b;
  }
  out += "],\"depth_cm\":[";
  for (int i = 0; i < kNx; i += 2) {
    if (i) out.push_back(',');
    char b[20]; std::snprintf(b, sizeof(b), "%.1f", h_[idx(i, kc)] * 100.0f); out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
