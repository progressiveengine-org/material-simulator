// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/fire_pyrolysis_collapse_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kStefanBoltzmann = 5.670374419e-8;  // W / (m^2 K^4)

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

double interpTable(double x, const double* xs, const double* ys, int n) noexcept {
  if (x <= xs[0]) return ys[0];
  if (x >= xs[n - 1]) return ys[n - 1];
  for (int i = 0; i < n - 1; ++i) {
    if (x <= xs[i + 1]) {
      const double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
      return ys[i] + t * (ys[i + 1] - ys[i]);
    }
  }
  return ys[n - 1];
}

}  // namespace

double eurocode3SteelKy(double temp_c) noexcept {
  // Exact EN 1993-1-2 Table 3.1 effective yield strength reduction factor k_{y,theta}
  static constexpr double kT[13] = {
      20, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200};
  static constexpr double kKy[13] = {
      1.00, 1.00, 1.00, 1.00, 1.00, 0.78, 0.47, 0.23, 0.11, 0.06, 0.04, 0.02, 0.00};
  return interpTable(temp_c, kT, kKy, 13);
}

double eurocode3SteelKe(double temp_c) noexcept {
  // Exact EN 1993-1-2 Table 3.1 Young's modulus reduction factor k_{E,theta}
  static constexpr double kT[13] = {
      20, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200};
  static constexpr double kKe[13] = {
      1.00, 1.00, 0.90, 0.80, 0.70, 0.60, 0.31, 0.13, 0.09, 0.0675, 0.045, 0.0225, 0.00};
  return interpTable(temp_c, kT, kKe, 13);
}

double eurocode2ConcreteKc(double temp_c) noexcept {
  // Exact EN 1992-1-2 Table 3.1 siliceous concrete compressive strength factor k_{c,theta}
  static constexpr double kT[13] = {
      20, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200};
  static constexpr double kKc[13] = {
      1.00, 1.00, 0.95, 0.85, 0.75, 0.60, 0.45, 0.30, 0.15, 0.08, 0.04, 0.01, 0.00};
  return interpTable(temp_c, kT, kKc, 13);
}

double iso834StandardFireTempC(double minutes) noexcept {
  return 20.0 + 345.0 * std::log10(8.0 * std::max(0.0, minutes) + 1.0);
}

FireCollapseScenario parseFireCollapseScenario(std::string_view name) noexcept {
  if (name == "sfrm_protected_frame" || name == "sfrm") return FireCollapseScenario::SfrmProtectedFrame;
  if (name == "concrete_spall_tunnel" || name == "concrete") return FireCollapseScenario::ConcreteSpallTunnel;
  if (name == "mass_timber_clt" || name == "timber") return FireCollapseScenario::MassTimberCltFrame;
  return FireCollapseScenario::BareSteelWarehouse;
}

FirePyrolysisCollapse3DSolver::FirePyrolysisCollapse3DSolver(const FireCollapseConfig& cfg) {
  reset(cfg);
}

void FirePyrolysisCollapse3DSolver::buildStructure() {
  members_.clear();
  int next_id = 1;

  // Two-bay structural frame: x in [-4.8, 0.0, +4.8], z in [-2.6, +2.6], roof height y = 4.2 m
  // Fire origin is centered in West Bay (x = -2.4, z = 0.0)!
  static constexpr float kColX[3] = {-4.8f, 0.0f, +4.8f};
  static constexpr float kColZ[2] = {-2.6f, +2.6f};

  // 6 Main Vertical Columns (height 4.2 m)
  for (int ix = 0; ix < 3; ++ix) {
    for (int iz = 0; iz < 2; ++iz) {
      FireStructuralMember3D col{};
      col.id = next_id++;
      col.is_column = true;
      col.bay_index = (ix <= 1) ? 0 : 1;
      col.x0 = col.x = kColX[ix];
      col.y0 = col.y = 2.10f;
      col.z0 = col.z = kColZ[iz];
      col.sx = (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) ? 0.42f : 0.30f;
      col.sy = 4.20f;
      col.sz = (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) ? 0.42f : 0.30f;
      members_.push_back(col);
    }
  }

  // 4 Articulated Multi-Segment Roof Girders (2 bays x front/rear, 5 segments each -> true smooth catenary sag!)
  for (int bay = 0; bay < 2; ++bay) {
    const float x_start = (bay == 0) ? -4.8f : 0.0f;
    const float seg_len = 4.8f / 5.0f;
    for (int iz = 0; iz < 2; ++iz) {
      for (int s = 0; s < 5; ++s) {
        FireStructuralMember3D bm{};
        bm.id = next_id++;
        bm.bay_index = bay;
        bm.seg_index = s;
        bm.x0 = bm.x = x_start + (static_cast<float>(s) + 0.5f) * seg_len;
        bm.y0 = bm.y = 4.25f;
        bm.z0 = bm.z = kColZ[iz];
        bm.sx = seg_len * 1.03f;
        bm.sy = (cfg_.scenario == FireCollapseScenario::MassTimberCltFrame) ? 0.40f : 0.34f;
        bm.sz = (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) ? 0.36f : 0.24f;
        members_.push_back(bm);
      }
    }
  }

  // 3 Transverse Cross-Beams at x = -2.4 (directly above fire!), x = 0.0, and x = +2.4
  static constexpr float kCrossX[3] = {-2.4f, 0.0f, +2.4f};
  for (int cx = 0; cx < 3; ++cx) {
    for (int s = 0; s < 3; ++s) {
      FireStructuralMember3D cb{};
      cb.id = next_id++;
      cb.bay_index = (cx == 2) ? 1 : 0;
      cb.seg_index = s + 1;
      cb.x0 = cb.x = kCrossX[cx];
      cb.y0 = cb.y = 4.22f;
      cb.z0 = cb.z = -1.73f + static_cast<float>(s) * 1.73f;
      cb.sx = 0.24f;
      cb.sy = 0.30f;
      cb.sz = 1.76f;
      members_.push_back(cb);
    }
  }

  // 4 Overhead Roof/Floor Deck Slabs (2 in West Fire Bay, 2 in East Bay -> tilt and plunge on collapse!)
  static constexpr float kSlabX[4] = {-3.6f, -1.2f, +1.2f, +3.6f};
  for (int i = 0; i < 4; ++i) {
    FireStructuralMember3D sl{};
    sl.id = next_id++;
    sl.is_slab = true;
    sl.bay_index = (i < 2) ? 0 : 1;
    sl.seg_index = (i % 2 == 0) ? 1 : 3;
    sl.x0 = sl.x = kSlabX[i];
    sl.y0 = sl.y = 4.50f;
    sl.z0 = sl.z = 0.0f;
    sl.sx = 2.34f;
    sl.sy = 0.16f;
    sl.sz = 5.30f;
    members_.push_back(sl);
  }
}

void FirePyrolysisCollapse3DSolver::reset(const FireCollapseConfig& cfg) {
  cfg_ = cfg;
  cfg_.fire_hrr_mw = clampD(cfg_.fire_hrr_mw, 4.0, 45.0);
  cfg_.fireproofing_mm = clampD(cfg_.fireproofing_mm, 0.0, 40.0);
  cfg_.live_load_ratio = clampD(cfg_.live_load_ratio, 0.20, 0.85);
  cfg_.ventilation_factor = clampD(cfg_.ventilation_factor, 0.20, 1.00);
  cfg_.timelapse_min_per_s = clampD(cfg_.timelapse_min_per_s, 0.5, 10.0);

  fire_min_ = 0.0;
  gas_temp_c_ = 20.0;
  current_hrr_mw_ = 1.5;
  flashover_boost_ = 0.0;
  collapse_time_min_ = -1.0;
  spall_count_ = 0;
  glass_intact_ = {true, true, true, true, true, true};
  history_.clear();
  rng_ = 0xF17E3C03u;

  buildStructure();

  // Initialize flame, smoke, sprinkler mist, and debris pools
  flames_.resize(static_cast<std::size_t>(kFlameParticles));
  for (auto& p : flames_) {
    const double a = nextRand01(rng_) * 2.0 * kPi;
    const double r = std::sqrt(nextRand01(rng_)) * 1.45;
    p.x = static_cast<float>(-2.4 + std::cos(a) * r);
    p.y = static_cast<float>(0.15 + nextRand01(rng_) * 2.4);
    p.z = static_cast<float>(std::sin(a) * r);
    p.age_s = static_cast<float>(nextRand01(rng_) * 1.1);
    p.max_age_s = 0.75f + static_cast<float>(nextRand01(rng_) * 0.65);
    p.temp_norm = 0.85f;
    p.is_smoke = false;
  }

  smoke_.resize(static_cast<std::size_t>(kSmokeParticles));
  for (auto& p : smoke_) {
    const double a = nextRand01(rng_) * 2.0 * kPi;
    const double r = std::sqrt(nextRand01(rng_)) * 1.8;
    p.x = static_cast<float>(-2.4 + std::cos(a) * r);
    p.y = static_cast<float>(2.4 + nextRand01(rng_) * 3.8);
    p.z = static_cast<float>(std::sin(a) * r);
    p.age_s = static_cast<float>(nextRand01(rng_) * 2.4);
    p.max_age_s = 1.8f + static_cast<float>(nextRand01(rng_) * 1.6);
    p.temp_norm = 0.12f;
    p.is_smoke = true;
  }

  mist_.resize(static_cast<std::size_t>(kWaterParticles));
  for (auto& p : mist_) {
    p.x = static_cast<float>(-4.2 + nextRand01(rng_) * 8.4);
    p.y = static_cast<float>(0.3 + nextRand01(rng_) * 3.8);
    p.z = static_cast<float>(-2.2 + nextRand01(rng_) * 4.4);
    p.vy = -3.8f;
    p.is_water_mist = true;
  }

  debris_.assign(static_cast<std::size_t>(kMaxDebris), FireDebrisChip3D{});
  updateSummary();
}

void FirePyrolysisCollapse3DSolver::updateLiveControls(const FireCollapseConfig& cfg) {
  cfg_.fire_hrr_mw = clampD(cfg.fire_hrr_mw, 4.0, 45.0);
  cfg_.fireproofing_mm = clampD(cfg.fireproofing_mm, 0.0, 40.0);
  cfg_.live_load_ratio = clampD(cfg.live_load_ratio, 0.20, 0.85);
  cfg_.ventilation_factor = clampD(cfg.ventilation_factor, 0.20, 1.00);
  cfg_.timelapse_min_per_s = clampD(cfg.timelapse_min_per_s, 0.5, 10.0);
  cfg_.sprinklers_active = cfg.sprinklers_active;
}

void FirePyrolysisCollapse3DSolver::triggerFlashoverSurge() {
  flashover_boost_ = 1.0;
  cfg_.sprinklers_active = false;
  // Shatter front fire-bay glass facade immediately on backdraft pressure pulse!
  for (int i = 0; i < 3; ++i) {
    if (glass_intact_[static_cast<std::size_t>(i)]) {
      glass_intact_[static_cast<std::size_t>(i)] = false;
      spawnDebrisBurst(-4.0f + i * 1.6f, 2.2f, 2.65f, 10, true, 0.15f);
    }
  }
}

void FirePyrolysisCollapse3DSolver::spawnDebrisBurst(
    float ox, float oy, float oz, int count, bool is_glass, float glow) {
  int spawned = 0;
  for (auto& d : debris_) {
    if (d.active) continue;
    d.active = true;
    d.x = ox + static_cast<float>((nextRand01(rng_) - 0.5) * 0.9);
    d.y = oy + static_cast<float>((nextRand01(rng_) - 0.5) * 0.6);
    d.z = oz + static_cast<float>((nextRand01(rng_) - 0.5) * 0.6);
    const double ang = nextRand01(rng_) * 2.0 * kPi;
    const double spd = is_glass ? (2.2 + nextRand01(rng_) * 3.8) : (1.2 + nextRand01(rng_) * 2.8);
    d.vx = static_cast<float>(std::cos(ang) * spd);
    d.vy = static_cast<float>(0.6 + nextRand01(rng_) * 2.4);
    d.vz = static_cast<float>((is_glass ? 2.6 : 0.0) + std::sin(ang) * spd);
    d.rx = static_cast<float>(nextRand01(rng_) * 6.28);
    d.ry = static_cast<float>(nextRand01(rng_) * 6.28);
    d.rz = static_cast<float>(nextRand01(rng_) * 6.28);
    d.size = is_glass ? (0.09f + 0.07f * static_cast<float>(nextRand01(rng_)))
                      : (0.06f + 0.08f * static_cast<float>(nextRand01(rng_)));
    d.glow = glow;
    d.is_glass = is_glass;
    if (++spawned >= count) break;
  }
}

void FirePyrolysisCollapse3DSolver::stepPlumesAndDebris(double dt_real_s) {
  const double intensity = clampD(current_hrr_mw_ / 22.0, 0.04, 1.8);
  const float f_dt = static_cast<float>(dt_real_s);

  // Buoyant turbulent fire plume (accelerated by Boussinesq buoyancy g * dT / T_0!)
  for (auto& p : flames_) {
    p.age_s += f_dt;
    const double buoy = (2.4 + 4.8 * intensity) * (cfg_.sprinklers_active ? 0.35 : 1.0);
    const float swirl = std::sin(p.y * 2.4f + static_cast<float>(fire_min_) * 4.0f) * 0.85f;
    p.x += (p.vx + swirl * 0.35f) * f_dt;
    p.y += static_cast<float>(buoy) * f_dt;
    p.z += (p.vz + std::cos(p.y * 2.1f + p.x) * 0.35f) * f_dt;
    // Spread horizontally as ceiling jet under roof slabs (y ~ 4.0 m)
    if (p.y > 3.85f) {
      const float dx = p.x - (-2.4f);
      p.vx += (dx >= 0.0f ? 2.4f : -1.8f) * f_dt;
      p.y = std::min(p.y, 4.18f);
    }
    p.temp_norm = static_cast<float>(clampD(1.0 - (p.age_s / std::max(0.2f, p.max_age_s)) * 0.85, 0.15, 1.0) *
                                     clampD(intensity, 0.15, 1.15));
    if (p.age_s >= p.max_age_s || p.y > 4.4f) {
      const double a = nextRand01(rng_) * 2.0 * kPi;
      const double r = std::sqrt(nextRand01(rng_)) * (1.15 + 0.55 * intensity);
      p.x = static_cast<float>(-2.4 + std::cos(a) * r);
      p.y = 0.12f;
      p.z = static_cast<float>(std::sin(a) * r * 0.9);
      p.vx = static_cast<float>((nextRand01(rng_) - 0.5) * 0.9);
      p.vz = static_cast<float>((nextRand01(rng_) - 0.5) * 0.9);
      p.age_s = 0.0f;
      p.max_age_s = 0.55f + static_cast<float>(nextRand01(rng_) * 0.70);
    }
  }

  // Rising buoyant black smoke column & upper-layer mushroom canopy
  for (auto& p : smoke_) {
    p.age_s += f_dt;
    const double rise = 1.6 + 2.2 * intensity;
    p.x += (p.vx + 0.45f) * f_dt;  // Slight east drift toward Bay 1!
    p.y += static_cast<float>(rise) * f_dt;
    p.z += p.vz * f_dt;
    p.temp_norm = static_cast<float>(clampD(0.32 * intensity * (1.0 - p.age_s / p.max_age_s), 0.02, 0.45));
    if (p.age_s >= p.max_age_s || p.y > 7.6f) {
      const double a = nextRand01(rng_) * 2.0 * kPi;
      const double r = std::sqrt(nextRand01(rng_)) * (1.4 + 0.7 * intensity);
      p.x = static_cast<float>(-2.4 + std::cos(a) * r);
      p.y = static_cast<float>(2.5 + nextRand01(rng_) * 1.4);
      p.z = static_cast<float>(std::sin(a) * r);
      p.vx = static_cast<float>((nextRand01(rng_) - 0.35) * 1.2);
      p.vz = static_cast<float>((nextRand01(rng_) - 0.5) * 1.1);
      p.age_s = 0.0f;
      p.max_age_s = 1.6f + static_cast<float>(nextRand01(rng_) * 1.5);
    }
  }

  // Overhead sprinkler water deluge mist
  if (cfg_.sprinklers_active) {
    for (auto& p : mist_) {
      p.y += p.vy * f_dt;
      if (p.y < 0.08f) {
        p.x = static_cast<float>(-4.4 + nextRand01(rng_) * 8.8);
        p.y = 4.05f;
        p.z = static_cast<float>(-2.3 + nextRand01(rng_) * 4.6);
        p.vy = -3.6f - static_cast<float>(nextRand01(rng_) * 1.8);
      }
    }
  }

  // Ballistic spalling concrete chunks & shattered glass facade shards
  for (auto& d : debris_) {
    if (!d.active) continue;
    d.vy -= 9.81f * f_dt;
    d.x += d.vx * f_dt;
    d.y += d.vy * f_dt;
    d.z += d.vz * f_dt;
    d.rx += 2.8f * f_dt;
    d.ry += 1.9f * f_dt;
    d.glow = std::max(0.0f, d.glow - 0.14f * f_dt);
    if (d.y < d.size * 0.5f) {
      d.y = d.size * 0.5f;
      d.vy = -d.vy * 0.25f;
      d.vx *= 0.65f;
      d.vz *= 0.65f;
    }
  }
}

FireCollapseSummary FirePyrolysisCollapse3DSolver::step(double dt_real_s) {
  const double dt_r = clampD(dt_real_s, 1e-4, 0.033);
  const double dt_min = dt_r * cfg_.timelapse_min_per_s;
  const double dt_fire_s = dt_min * 60.0;
  fire_min_ += dt_min;

  // 1. 2-Way Ventilation & Pyrolysis Feedback into Heat Release Rate (MW) & Gas Temp (C)
  int broken_panes = 0;
  for (bool intact : glass_intact_) {
    if (!intact) ++broken_panes;
  }
  const double eff_vent = clampD(cfg_.ventilation_factor + 0.07 * broken_panes, 0.20, 1.25);

  // Timber pyrolysis adds volatile gas heat release when charring!
  double pyrolysis_bonus_mw = 0.0;
  if (cfg_.scenario == FireCollapseScenario::MassTimberCltFrame && gas_temp_c_ > 280.0) {
    pyrolysis_bonus_mw = 5.5 * clampD((gas_temp_c_ - 280.0) / 500.0, 0.0, 1.0);
  }

  // t-squared ultra-fast fire ramp -> Kawagoe ventilation-controlled plateau + flashover jump!
  const double ramp = clampD(fire_min_ / 4.0, 0.08, 1.0);
  double target_hrr = (cfg_.fire_hrr_mw * ramp + pyrolysis_bonus_mw) * (0.55 + 0.55 * eff_vent);
  if (flashover_boost_ > 0.01) {
    target_hrr *= (1.0 + 0.45 * flashover_boost_);
    flashover_boost_ = std::max(0.0, flashover_boost_ - 0.08 * dt_min);
  }
  if (cfg_.sprinklers_active) {
    // Overhead deluge quenches flame HRR by 90% and cools compartment gas rapidly!
    target_hrr *= 0.08;
  }
  current_hrr_mw_ += (target_hrr - current_hrr_mw_) * clampD(dt_min * 0.85, 0.0, 1.0);

  // Compartment upper-layer gas temperature (ISO-834 / Hydrocarbon curve scaled by HRR & ventilation)
  const double iso_t = iso834StandardFireTempC(fire_min_);
  const double hrr_scale = clampD(std::pow(current_hrr_mw_ / 16.0, 0.34), 0.22, 1.38);
  double target_gas_c = 20.0 + (iso_t - 20.0) * hrr_scale;
  if (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) {
    // Hydrocarbon tunnel curve heats far faster (1100 C within 8 min!)
    target_gas_c = 20.0 + 1080.0 * (1.0 - 0.325 * std::exp(-0.167 * fire_min_) - 0.675 * std::exp(-2.5 * fire_min_)) *
                              clampD(current_hrr_mw_ / 18.0, 0.15, 1.15);
  }
  if (cfg_.sprinklers_active) {
    target_gas_c = std::min(target_gas_c, 95.0 + 35.0 * (current_hrr_mw_ / 10.0));
  }
  gas_temp_c_ += (target_gas_c - gas_temp_c_) * clampD(dt_min * 0.95, 0.0, 1.0);

  // Thermal shatter of glazing panes at 320..500 C -> 2-way fresh O2 boost!
  for (int i = 0; i < 6; ++i) {
    if (!glass_intact_[static_cast<std::size_t>(i)]) continue;
    const double threshold_c = (i < 3) ? (340.0 + i * 35.0) : (560.0 + (i - 3) * 45.0);
    if (gas_temp_c_ > threshold_c) {
      glass_intact_[static_cast<std::size_t>(i)] = false;
      const float gx = -4.0f + static_cast<float>(i) * 1.6f;
      spawnDebrisBurst(gx, 2.2f, 2.62f, 8, true, 0.08f);
    }
  }

  // 2. Transient Heat Transfer (Stefan-Boltzmann + Convection + SFRM Insulation) into Every 3D Member!
  const double d_p_m = cfg_.fireproofing_mm * 0.001;
  const double lambda_p = 0.12;  // SFRM vermiculite thermal conductivity [W/(m*K)]
  const double h_conv = 35.0;    // Fire convective coefficient [W/(m^2*K)]
  const double eps_m = 0.72;     // Effective emissivity (EN 1993-1-2)

  // Track West Bay girder collapse to drive coupled catenary column pull-in and slab collapse!
  double west_girder_min_strength = 1.0;
  bool west_bay_collapsing = false;

  for (auto& m : members_) {
    // Spatial thermal field: West bay directly over fire receives 100% gas temp; East bay receives 55% plume temp
    const double dx_f = static_cast<double>(m.x0) - (-2.4);
    const double dist_att = std::exp(-(dx_f * dx_f) / (4.4 * 4.4));
    const double local_gas_c = 20.0 + (gas_temp_c_ - 20.0) * (0.34 + 0.66 * dist_att);

    const double tg_k = local_gas_c + 273.15;
    const double ts_k = static_cast<double>(m.temp_c) + 273.15;
    const double q_rad = eps_m * kStefanBoltzmann * (std::pow(tg_k, 4.0) - std::pow(ts_k, 4.0));
    const double q_conv = h_conv * (local_gas_c - static_cast<double>(m.temp_c));
    double q_net = q_rad + q_conv;

    // SFRM / intumescent insulation resistance (EN 1993-1-2 eq. 4.27)!
    if (d_p_m > 1e-4 && q_net > 0.0) {
      const double q_ins = (lambda_p / d_p_m) * (local_gas_c - static_cast<double>(m.temp_c));
      q_net = std::min(q_net, q_ins);
    }

    // Specific heat capacity * mass / exposed surface area (A_m/V section factor ~ 150 m^-1 for bare I-beam)
    double thermal_inertia = (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) ? 1.85e5
                           : (cfg_.scenario == FireCollapseScenario::MassTimberCltFrame)  ? 1.40e5
                                                                                          : 2.85e4;
    if (m.is_slab) thermal_inertia *= 1.65;
    if (cfg_.sprinklers_active && m.temp_c > 85.0f) {
      // Water deluge evaporative cooling!
      q_net -= 420.0 * (static_cast<double>(m.temp_c) - 65.0);
    }

    const double dT = (q_net / thermal_inertia) * dt_fire_s;
    m.temp_c = static_cast<float>(clampD(static_cast<double>(m.temp_c) + dT, 20.0, 1180.0));

    // Material-specific Eurocode 2 / 3 / 5 degradation + spalling / charring!
    if (cfg_.scenario == FireCollapseScenario::MassTimberCltFrame) {
      // Eurocode 5 Arrhenius timber charring front (beta_0 = 0.65 mm/min above 300 C!)
      if (local_gas_c > 300.0 && !cfg_.sprinklers_active) {
        const double beta_mm_min = 0.65 * clampD((local_gas_c - 260.0) / 520.0, 0.2, 1.5);
        m.char_depth_mm = static_cast<float>(std::min(165.0, static_cast<double>(m.char_depth_mm) + beta_mm_min * dt_min));
      }
      const double rem_frac = clampD(1.0 - (static_cast<double>(m.char_depth_mm) / 145.0), 0.04, 1.0);
      m.strength_frac = static_cast<float>(rem_frac * rem_frac);  // Bending modulus scales with d^2!
    } else if (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) {
      // Eurocode 2 concrete strength loss + explosive moisture steam spalling above 320 C!
      if (m.temp_c > 320.0f && m.char_depth_mm < 78.0f && !cfg_.sprinklers_active) {
        const double spall_rate = 1.45 * clampD((static_cast<double>(m.temp_c) - 310.0) / 380.0, 0.1, 1.6);
        m.char_depth_mm = static_cast<float>(std::min(78.0, static_cast<double>(m.char_depth_mm) + spall_rate * dt_min));
        if (nextRand01(rng_) < 0.28 * dt_min && m.bay_index == 0) {
          spawnDebrisBurst(m.x, m.y - 0.15f, m.z, 3, false, 0.85f);
          spall_count_ += 3;
        }
      }
      const double spall_loss = clampD(1.0 - static_cast<double>(m.char_depth_mm) / 170.0, 0.35, 1.0);
      m.strength_frac = static_cast<float>(eurocode2ConcreteKc(m.temp_c) * spall_loss);
    } else {
      // Eurocode 3 Structural Steel S355 exact k_y(T)!
      m.strength_frac = static_cast<float>(eurocode3SteelKy(m.temp_c));
    }

    if (!m.is_column && !m.is_slab && m.bay_index == 0) {
      west_girder_min_strength = std::min<double>(west_girder_min_strength, m.strength_frac);
      if (static_cast<double>(m.strength_frac) < cfg_.live_load_ratio) {
        m.buckled = true;
        west_bay_collapsing = true;
      }
    }
  }

  // 3. Structural Mechanics: Elastic-Plastic Thermal Sag, Catenary Column Buckling & Progressive Collapse!
  const double sag_factor = clampD(1.0 - west_girder_min_strength / std::max(0.1, cfg_.live_load_ratio), 0.0, 1.0);
  const float f_dt = static_cast<float>(dt_r);

  for (auto& m : members_) {
    const double ke = (cfg_.scenario == FireCollapseScenario::BareSteelWarehouse ||
                       cfg_.scenario == FireCollapseScenario::SfrmProtectedFrame)
                          ? eurocode3SteelKe(m.temp_c)
                          : static_cast<double>(m.strength_frac);
    const double load_over = cfg_.live_load_ratio / std::max(0.03, static_cast<double>(m.strength_frac));

    if (!m.is_column && !m.is_slab) {
      // Multi-segment roof girder: elastic deflection ~ 1/k_E(T), plastic runaway sag when load_over > 1.0!
      const double span_shape = std::sin(kPi * (static_cast<double>(m.seg_index) + 0.5) / 5.0);
      const double elastic_sag = 0.045 * span_shape * (1.0 / std::max(0.12, ke) - 1.0);
      if (load_over > 1.0 || (m.bay_index == 0 && west_bay_collapsing)) {
        m.buckled = true;
        const double plast_rate = (0.35 + 1.65 * clampD(load_over - 1.0, 0.0, 2.5)) * span_shape;
        m.sag_m = static_cast<float>(std::min(3.55, static_cast<double>(m.sag_m) + plast_rate * dt_r));
        if (m.sag_m > 1.35f) m.collapsed = true;
      } else {
        m.sag_m = static_cast<float>(std::max<double>(m.sag_m, std::min(0.65, elastic_sag)));
      }
      m.y = std::max(0.28f, m.y0 - m.sag_m);
      // Slope angle rz follows catenary derivative!
      const double slope = (static_cast<double>(m.seg_index) - 2.0) * 0.24 * static_cast<double>(m.sag_m);
      m.rz = static_cast<float>(clampD(slope, -0.78, 0.78));
    } else if (m.is_slab) {
      // Overhead deck slabs follow girder catenary sag and plunge into compartment!
      if (m.bay_index == 0 && (west_bay_collapsing || load_over > 1.05)) {
        m.buckled = true;
        m.vy -= static_cast<float>(2.8 * (0.25 + sag_factor)) * f_dt;
        m.y = std::max(0.45f, m.y + m.vy * f_dt);
        m.sag_m = m.y0 - m.y;
        const float tilt_dir = (m.x0 < -2.4f) ? -1.0f : 1.0f;
        m.rz = static_cast<float>(clampD(tilt_dir * m.sag_m * 0.22, -0.62, 0.62));
        if (m.sag_m > 1.25f) {
          if (!m.collapsed) {
            spawnDebrisBurst(m.x, m.y, m.z, 12, false, 0.92f);
            spall_count_ += 12;
          }
          m.collapsed = true;
        }
      }
    } else if (m.is_column) {
      // Columns first expand outward thermally, then buckle inward under catenary roof pull-in!
      const double exp_m = 1.2e-5 * (static_cast<double>(m.temp_c) - 20.0) * 4.2;
      if (load_over > 1.08 || (m.bay_index == 0 && sag_factor > 0.45)) {
        m.buckled = true;
        const float pull_dir = (m.x0 < -2.4f) ? 1.0f : -1.0f;
        m.sag_m = static_cast<float>(std::min(1.15, static_cast<double>(m.sag_m) + 0.55 * sag_factor * dt_r));
        m.rz = pull_dir * m.sag_m * 0.32f;
        m.x = m.x0 + pull_dir * m.sag_m * 0.45f;
        m.y = m.y0 - m.sag_m * 0.38f;
        if (m.sag_m > 0.65f) m.collapsed = true;
      } else {
        m.y = m.y0 + static_cast<float>(exp_m * 0.5);
      }
    }
  }

  stepPlumesAndDebris(dt_r);
  updateSummary();

  if (summary_.structural_collapsed && collapse_time_min_ < 0.0) {
    collapse_time_min_ = fire_min_;
    summary_.collapse_time_min = collapse_time_min_;
  }
  if (history_.size() < 200u && (history_.empty() || (fire_min_ - history_.back().time_min) >= 0.45)) {
    history_.push_back({fire_min_, gas_temp_c_, summary_.peak_member_temp_c, summary_.eurocode_ky_pct});
  }
  return summary_;
}

void FirePyrolysisCollapse3DSolver::updateSummary() {
  summary_.fire_minutes = fire_min_;
  summary_.gas_temp_c = gas_temp_c_;
  summary_.current_hrr_mw = current_hrr_mw_;
  const double tg_k = gas_temp_c_ + 273.15;
  summary_.radiant_flux_kw_m2 =
      0.85 * kStefanBoltzmann * (std::pow(tg_k, 4.0) - std::pow(293.15, 4.0)) * 0.001;

  double max_t = 20.0;
  double max_sag = 0.0;
  double max_char = 0.0;
  double min_strength = 1.0;
  int buckled = 0;
  int collapsed = 0;
  for (const auto& m : members_) {
    max_t = std::max<double>(max_t, m.temp_c);
    max_sag = std::max<double>(max_sag, m.sag_m);
    max_char = std::max<double>(max_char, m.char_depth_mm);
    if (!m.is_slab) min_strength = std::min<double>(min_strength, m.strength_frac);
    if (m.buckled) ++buckled;
    if (m.collapsed) ++collapsed;
  }

  int intact_g = 0;
  for (bool b : glass_intact_) if (b) ++intact_g;

  summary_.peak_member_temp_c = max_t;
  summary_.eurocode_ky_pct = 100.0 * min_strength;
  summary_.eurocode_ke_pct = 100.0 * eurocode3SteelKe(max_t);
  summary_.max_beam_sag_mm = max_sag * 1000.0;
  summary_.max_char_or_spall_mm = max_char;
  summary_.thermal_expansion_mm = 1.2e-5 * (max_t - 20.0) * 4800.0;  // 4.8 m bay steel expansion (mm)
  summary_.collapse_time_min = collapse_time_min_;
  summary_.members_buckled = buckled;
  summary_.members_collapsed = collapsed;
  summary_.spall_chunks_ejected = spall_count_;
  summary_.glass_panes_intact = intact_g;
  summary_.flashover_reached = (gas_temp_c_ >= 580.0 && !cfg_.sprinklers_active);
  summary_.structural_collapsed = (collapsed >= 3 || max_sag >= 1.20);
  summary_.fire_suppressed = (cfg_.sprinklers_active && gas_temp_c_ < 200.0);

  if (cfg_.scenario == FireCollapseScenario::BareSteelWarehouse) {
    summary_.scenario_name = "Bare S355 Steel Portal Frame (Unprotected, 18 MW Pool Fire)";
  } else if (cfg_.scenario == FireCollapseScenario::SfrmProtectedFrame) {
    summary_.scenario_name = "SFRM Fireproofed S355 Steel Frame (25 mm Vermiculite Insulation)";
  } else if (cfg_.scenario == FireCollapseScenario::ConcreteSpallTunnel) {
    summary_.scenario_name = "High-Moisture C50/60 Concrete Frame (1100 C Tunnel Fire Spalling)";
  } else {
    summary_.scenario_name = "Cross-Laminated Timber (CLT) Frame (Eurocode 5 Pyrolysis & Charring)";
  }

  if (summary_.structural_collapsed) {
    summary_.fire_stage = "PROGRESSIVE STRUCTURAL COLLAPSE";
    summary_.outcome = "EUROCODE CRITICAL TEMP EXCEEDED -- CATENARY ROOF SAG & BAY COLLAPSE!";
  } else if (summary_.fire_suppressed) {
    summary_.fire_stage = "SPRINKLER DELUGE SUPPRESSED";
    summary_.outcome = "WATER DELUGE QUENCHED FIRE -- STRUCTURE REMAINS LOAD-BEARING & SAFE!";
  } else if (buckled >= 2) {
    summary_.fire_stage = "PLASTIC RUNAWAY YIELD & BUCKLING";
    summary_.outcome = "YIELD STRENGTH k_y(T) DROPPED BELOW LIVE LOAD -- ACTIVE THERMAL SAG!";
  } else if (summary_.flashover_reached) {
    summary_.fire_stage = "POST-FLASHOVER FULLY DEVELOPED FIRE";
    summary_.outcome = "COMPARTMENT FLASHOVER (>600 C) -- RADIANT FLUX HEATING FRAME MEMBERS";
  } else {
    summary_.fire_stage = "INCIPIENT GROWTH & BUOYANT PLUME";
    summary_.outcome = "FIRE PLUME HEATING CEILING BAY -- MONITORING EUROCODE RETENTION";
  }
}

std::string FirePyrolysisCollapse3DSolver::statusJson() const {
  char buf[896];
  std::snprintf(
      buf, sizeof(buf),
      "{\"fire_minutes\":%.1f,\"scenario_name\":\"%s\",\"fire_stage\":\"%s\",\"outcome\":\"%s\","
      "\"gas_temp_c\":%.1f,\"peak_member_temp_c\":%.1f,\"current_hrr_mw\":%.2f,\"radiant_flux_kw_m2\":%.1f,"
      "\"eurocode_ky_pct\":%.1f,\"eurocode_ke_pct\":%.1f,\"max_beam_sag_mm\":%.0f,"
      "\"max_char_or_spall_mm\":%.1f,\"thermal_expansion_mm\":%.1f,\"collapse_time_min\":%.1f,"
      "\"members_buckled\":%d,\"members_collapsed\":%d,\"spall_chunks_ejected\":%d,"
      "\"glass_panes_intact\":%d,\"flashover_reached\":%s,\"structural_collapsed\":%s,\"fire_suppressed\":%s}",
      summary_.fire_minutes, summary_.scenario_name.c_str(), summary_.fire_stage.c_str(),
      summary_.outcome.c_str(), summary_.gas_temp_c, summary_.peak_member_temp_c,
      summary_.current_hrr_mw, summary_.radiant_flux_kw_m2, summary_.eurocode_ky_pct,
      summary_.eurocode_ke_pct, summary_.max_beam_sag_mm, summary_.max_char_or_spall_mm,
      summary_.thermal_expansion_mm, summary_.collapse_time_min, summary_.members_buckled,
      summary_.members_collapsed, summary_.spall_chunks_ejected, summary_.glass_panes_intact,
      summary_.flashover_reached ? "true" : "false",
      summary_.structural_collapsed ? "true" : "false",
      summary_.fire_suppressed ? "true" : "false");
  return std::string(buf);
}

std::string FirePyrolysisCollapse3DSolver::historyJson() const {
  std::string out = "{\"t\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].time_min); out += b;
  }
  out += "],\"gas\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.0f", history_[i].gas_temp_c); out += b;
  }
  out += "],\"core\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.0f", history_[i].core_temp_c); out += b;
  }
  out += "],\"ky\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].strength_pct); out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
