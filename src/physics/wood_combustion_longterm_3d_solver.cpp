// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/wood_combustion_longterm_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGasR = 8.314462618e-3;       // kJ / (mol * K)
constexpr double kStefan = 5.670374419e-8;     // W / (m^2 * K^4)

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

}  // namespace

double woodDryDensityKgM3(WoodSpeciesKind species) noexcept {
  switch (species) {
    case WoodSpeciesKind::SeasonedOak: return 720.0;
    case WoodSpeciesKind::DryPine: return 480.0;
    case WoodSpeciesKind::GreenWetBirch: return 640.0;
    case WoodSpeciesKind::OakForgeEmbers: return 720.0;
  }
  return 680.0;
}

double woodCharYieldFrac(WoodSpeciesKind species) noexcept {
  // Dense high-lignin hardwood (Oak) yields ~30% charcoal; light resinous Pine ~21%
  switch (species) {
    case WoodSpeciesKind::SeasonedOak: return 0.31;
    case WoodSpeciesKind::DryPine: return 0.21;
    case WoodSpeciesKind::GreenWetBirch: return 0.26;
    case WoodSpeciesKind::OakForgeEmbers: return 0.33;
  }
  return 0.28;
}

double woodAshFraction(WoodSpeciesKind species) noexcept {
  switch (species) {
    case WoodSpeciesKind::SeasonedOak: return 0.018;
    case WoodSpeciesKind::DryPine: return 0.008;
    case WoodSpeciesKind::GreenWetBirch: return 0.014;
    case WoodSpeciesKind::OakForgeEmbers: return 0.020;
  }
  return 0.015;
}

double arrheniusRatePerMin(double pre_exp, double ea_kj_mol, double temp_c) noexcept {
  const double tk = std::max(273.15, temp_c + 273.15);
  return pre_exp * std::exp(-ea_kj_mol / (kGasR * tk));
}

WoodSpeciesKind parseWoodSpeciesKind(std::string_view name) noexcept {
  if (name == "dry_pine_fast" || name == "pine") return WoodSpeciesKind::DryPine;
  if (name == "green_wet_birch" || name == "birch") return WoodSpeciesKind::GreenWetBirch;
  if (name == "oak_forge_embers" || name == "embers") return WoodSpeciesKind::OakForgeEmbers;
  return WoodSpeciesKind::SeasonedOak;
}

WoodCombustionLongterm3DSolver::WoodCombustionLongterm3DSolver(const WoodBurningConfig& cfg) {
  reset(cfg);
}

void WoodCombustionLongterm3DSolver::reset(const WoodBurningConfig& cfg) {
  cfg_ = cfg;
  cfg_.moisture_pct = clampD(cfg_.moisture_pct, 4.0, 65.0);
  cfg_.log_diameter_cm = clampD(cfg_.log_diameter_cm, 8.0, 24.0);
  cfg_.airflow_ms = clampD(cfg_.airflow_ms, 0.10, 4.0);
  cfg_.ambient_o2_pct = clampD(cfg_.ambient_o2_pct, 10.0, 28.0);
  cfg_.timelapse_min_per_s = clampD(cfg_.timelapse_min_per_s, 0.5, 18.0);

  burn_min_ = 0.0;
  volatile_flux_gs_ = 0.0;
  char_burn_gs_ = 0.0;
  steam_flux_gs_ = 0.0;
  bellows_boost_ms_ = 0.0;
  ash_mound_h_ = 0.028;
  ember_bed_glow_ = 0.35;
  snap_progress_ = 0.0;
  snap_time_min_ = -1.0;
  log_snapped_ = false;
  history_.clear();
  rng_ = 0xB017F17Eu;

  const double r0_m = (cfg_.log_diameter_cm * 0.01) * 0.5;
  const double vol_m3 = kPi * r0_m * r0_m * kLogLengthM;
  init_dry_mass_g_ = woodDryDensityKgM3(cfg_.species) * vol_m3 * 1000.0;
  init_water_mass_g_ = init_dry_mass_g_ * (cfg_.moisture_pct * 0.01);

  for (int i = 0; i < kRadialShells; ++i) {
    auto& sh = shells_[static_cast<std::size_t>(i)];
    sh.r_frac = (static_cast<double>(i) + 0.5) / static_cast<double>(kRadialShells);
    sh.temp_c = 24.0;
    sh.water_frac = cfg_.moisture_pct * 0.01;
    sh.wood_frac = 1.0;
    sh.char_frac = 0.0;
    sh.ash_frac = 0.0;
  }

  // If OakForgeEmbers preset: start already in mature glowing charcoal stage (t = 48 min!)
  if (cfg_.species == WoodSpeciesKind::OakForgeEmbers) {
    burn_min_ = 48.0;
    for (int i = 0; i < kRadialShells; ++i) {
      auto& sh = shells_[static_cast<std::size_t>(i)];
      sh.water_frac = 0.0;
      const double outer = sh.r_frac;
      sh.wood_frac = std::max(0.0, 0.16 * (1.0 - outer));
      sh.char_frac = woodCharYieldFrac(cfg_.species) * (0.85 - 0.30 * outer);
      sh.ash_frac = woodAshFraction(cfg_.species) * (0.4 + 0.6 * outer);
      sh.temp_c = 660.0 + 260.0 * outer;
    }
    ash_mound_h_ = 0.085;
    ember_bed_glow_ = 0.92;
  }

  // Initialize 16 axial segments along horizontal fire-grate log
  for (int a = 0; a < kAxialRings; ++a) {
    const double u = (static_cast<double>(a) / (kAxialRings - 1) - 0.5);  // [-0.5 .. +0.5]
    auto& rg = rings_[static_cast<std::size_t>(a)];
    rg.x = static_cast<float>(u * kLogLengthM);
    rg.y = static_cast<float>(0.18 + r0_m * 1.15);
    rg.z = 0.0f;
    rg.rz = 0.0f;
    rg.radius_m = static_cast<float>(r0_m * 1.35);  // Magnified macro studio display scale
    rg.burn_factor = static_cast<float>(0.52 + 0.48 * std::exp(-6.5 * u * u));
    rg.surface_temp_c = static_cast<float>(shells_.back().temp_c);
    rg.core_temp_c = static_cast<float>(shells_.front().temp_c);
    rg.char_cover = (cfg_.species == WoodSpeciesKind::OakForgeEmbers) ? 0.98f : 0.0f;
    rg.crack_glow = (cfg_.species == WoodSpeciesKind::OakForgeEmbers) ? 0.95f : 0.0f;
    rg.ash_cover = (cfg_.species == WoodSpeciesKind::OakForgeEmbers) ? 0.35f : 0.0f;
  }

  flames_.resize(static_cast<std::size_t>(kFlameCount));
  for (auto& p : flames_) {
    p.x = static_cast<float>((nextRand01(rng_) - 0.5) * 0.72);
    p.y = static_cast<float>(0.18 + nextRand01(rng_) * 0.45);
    p.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.24);
    p.life = static_cast<float>(nextRand01(rng_) * 0.8);
    p.max_life = 0.55f + static_cast<float>(nextRand01(rng_) * 0.55);
  }
  smoke_.resize(static_cast<std::size_t>(kSmokeCount));
  for (auto& p : smoke_) {
    p.x = static_cast<float>((nextRand01(rng_) - 0.5) * 0.90);
    p.y = static_cast<float>(0.32 + nextRand01(rng_) * 1.25);
    p.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.35);
    p.life = static_cast<float>(nextRand01(rng_) * 1.8);
    p.max_life = 1.4f + static_cast<float>(nextRand01(rng_) * 1.4);
  }
  sparks_.resize(static_cast<std::size_t>(kSparkCount));
  for (auto& p : sparks_) {
    p.life = 10.0f;
    p.max_life = 1.2f;
  }

  // Initialize embedded 3D Navier-Stokes + Vorticity-Confinement Air-Mass CFD around the campfire log!
  AirFluidConfig acfg{};
  acfg.scenario = AirFluidScenario::BuoyantPlumeVortices;
  acfg.nx = 20; acfg.ny = 24; acfg.nz = 16;
  acfg.domain_w = 2.2; acfg.domain_h = 2.1; acfg.domain_d = 1.6;
  acfg.buoyancy_strength = 3.2;
  acfg.vorticity_eps = 3.4;
  acfg.crosswind_ms = cfg_.airflow_ms * 0.45;
  acfg.smoke_dissipation = 0.988;
  acfg.use_maccormack = true;
  acfg.obstacle_enabled = false;
  air_cfd_.reset(acfg);
  // Add the physical burning log as a solid 3D CFD obstacle so rising smoke & hot air curl naturally around it!
  air_cfd_.addBoxObstacle(0.0, 0.25, 0.0, 0.56, 0.08, 0.09);

  updateSummary();
}

void WoodCombustionLongterm3DSolver::updateLiveControls(const WoodBurningConfig& cfg) {
  cfg_.airflow_ms = clampD(cfg.airflow_ms, 0.10, 4.0);
  cfg_.ambient_o2_pct = clampD(cfg.ambient_o2_pct, 10.0, 28.0);
  cfg_.timelapse_min_per_s = clampD(cfg.timelapse_min_per_s, 0.5, 18.0);
  cfg_.show_cutaway_zones = cfg.show_cutaway_zones;
}

void WoodCombustionLongterm3DSolver::blowBellowsGust() {
  bellows_boost_ms_ = 2.8;
  spawnSparkBurst(55, 0.0f, 0.24f, 0.0f);
}

void WoodCombustionLongterm3DSolver::pokeAndCrackLog() {
  // Knock loose outer insulating ash blanket, exposing bright glowing charcoal & spawning crackling embers!
  for (auto& sh : shells_) {
    sh.ash_frac *= 0.30;
  }
  ash_mound_h_ = std::min(0.18, ash_mound_h_ + 0.015);
  spawnSparkBurst(75, 0.0f, 0.25f, 0.0f);
}

void WoodCombustionLongterm3DSolver::spawnSparkBurst(int count, float ox, float oy, float oz) {
  int n = 0;
  for (auto& s : sparks_) {
    if (s.life < s.max_life) continue;
    s.x = ox + static_cast<float>((nextRand01(rng_) - 0.5) * 0.65);
    s.y = oy + static_cast<float>((nextRand01(rng_) - 0.5) * 0.14);
    s.z = oz + static_cast<float>((nextRand01(rng_) - 0.5) * 0.22);
    const double a = nextRand01(rng_) * 2.0 * kPi;
    const double r = 0.25 + nextRand01(rng_) * 0.75;
    s.vx = static_cast<float>(std::cos(a) * r);
    s.vy = static_cast<float>(0.85 + nextRand01(rng_) * 1.45);
    s.vz = static_cast<float>(std::sin(a) * r);
    s.life = 0.0f;
    s.max_life = 0.85f + static_cast<float>(nextRand01(rng_) * 1.15);
    s.intensity = 1.0f;
    if (++n >= count) break;
  }
}

void WoodCombustionLongterm3DSolver::stepParticles(double dt_real_s) {
  const float fdt = static_cast<float>(dt_real_s);
  const double flame_h = clampD(summary_.flame_height_cm * 0.01, 0.0, 0.95);
  const double air = cfg_.airflow_ms + bellows_boost_ms_;
  const double steam_w = clampD(steam_flux_gs_ * 0.65, 0.0, 1.0);

  // Step embedded real 3D Eulerian Navier-Stokes + Vorticity-Confinement air-mass CFD!
  AirFluidConfig ac = air_cfd_.config();
  ac.crosswind_ms = clampD((air - 0.55) * 0.55, 0.0, 2.2);
  air_cfd_.updateLiveControls(ac);
  const double heat_in = clampD(summary_.heat_release_kw * 8.0 + 85.0, 65.0, 420.0);
  const double smoke_in = clampD(volatile_flux_gs_ * 0.55 + steam_w * 0.95 + 0.42, 0.25, 2.1);
  // Inject central campfire plume ABOVE the burning log (y = 0.44 m) so foreground log & hearth stay crystal clear!
  air_cfd_.injectThermalSmokeSource(0.0, 0.44, 0.0, 0.20, heat_in * dt_real_s * 5.0,
                                    smoke_in * dt_real_s * 6.8, ac.crosswind_ms * dt_real_s,
                                    (0.95 + 1.15 * flame_h) * dt_real_s, 0.0);
  if (steam_w > 0.14) {
    air_cfd_.injectThermalSmokeSource(-0.62, 0.28, 0.0, 0.12, 65.0 * dt_real_s * 3.0,
                                      1.85 * steam_w * dt_real_s * 7.5, -0.95 * dt_real_s, 0.55 * dt_real_s, 0.0);
    air_cfd_.injectThermalSmokeSource(+0.62, 0.28, 0.0, 0.12, 65.0 * dt_real_s * 3.0,
                                      1.85 * steam_w * dt_real_s * 7.5, +0.95 * dt_real_s, 0.55 * dt_real_s, 0.0);
  }
  (void)air_cfd_.step(dt_real_s, false);

  // 1. Cohesive dancing volatile gas flame tongues advected by REAL 3D Navier-Stokes crosswind & curl!
  for (auto& p : flames_) {
    p.life += fdt;
    const float age01 = static_cast<float>(clampD(p.life / std::max(0.15f, p.max_life), 0.0, 1.0));
    double vu = 0, vv = 0, vw = 0, tc = 22.0, dn = 0.0, lt = 1.0;
    air_cfd_.sampleVelocityAndFields(p.x, p.y, p.z, vu, vv, vw, tc, dn, lt);
    p.x += static_cast<float>(vu * 0.55 - p.x * 0.65 * age01) * fdt;
    p.y += static_cast<float>(clampD(vv * 0.48 + 0.45 + 0.55 * flame_h, 0.48, 1.35)) * fdt;
    p.z += static_cast<float>(vw * 0.55 - p.z * 0.72 * age01) * fdt;
    p.intensity = static_cast<float>(clampD((1.0 - age01) * clampD(flame_h / 0.28, 0.0, 1.15), 0.0, 1.1));
    if (p.life >= p.max_life || p.y > 0.20f + static_cast<float>(flame_h) * 0.82f) {
      const int tongue = static_cast<int>(nextRand01(rng_) * 3.0);
      const float tx = (tongue == 0) ? -0.22f : (tongue == 1 ? 0.0f : 0.22f);
      p.x = tx + static_cast<float>((nextRand01(rng_) - 0.5) * 0.20);
      p.y = 0.16f + static_cast<float>(nextRand01(rng_) * 0.07);
      p.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.14);
      p.life = 0.0f;
      p.max_life = 0.36f + static_cast<float>(nextRand01(rng_) * 0.40);
    }
  }

  // 2. Real 3D Navier-Stokes RK2-Advected Rolling Smoke & End-Grain Steam with Beer-Lambert Self-Shadowing!
  const double smoke_w = clampD(volatile_flux_gs_ * 0.45 + steam_w * 0.9 + 0.22, 0.12, 1.0);
  for (auto& p : smoke_) {
    p.life += fdt;
    double vu = 0, vv = 0, vw = 0, tc = 22.0, dn = 0.0, lt = 1.0;
    air_cfd_.sampleVelocityAndFields(p.x, p.y, p.z, vu, vv, vw, tc, dn, lt);
    const double mx = p.x + 0.5 * vu * dt_real_s;
    const double my = p.y + 0.5 * vv * dt_real_s;
    const double mz = p.z + 0.5 * vw * dt_real_s;
    air_cfd_.sampleVelocityAndFields(mx, my, mz, vu, vv, vw, tc, dn, lt);
    p.x += static_cast<float>(vu * 0.82 * dt_real_s);
    p.y += static_cast<float>(clampD(vv * 0.72, 0.14, 1.35) * dt_real_s);
    p.z += static_cast<float>(vw * 0.82 * dt_real_s);
    p.light_shade = static_cast<float>(lt);
    p.fire_scatter = static_cast<float>(clampD((tc - 165.0) / 380.0, 0.0, 1.0) * (p.y < 0.78f ? 1.0 : 0.25));
    const float age_frac = p.life / std::max(0.2f, p.max_life);
    const float fade_in = std::min(1.0f, age_frac * 5.0f);
    p.intensity = static_cast<float>(smoke_w * fade_in * (1.0f - age_frac));
    if (p.life >= p.max_life || p.y > 1.92f || std::abs(p.x) > 1.05f || std::abs(p.z) > 0.78f) {
      const bool end_steam = (steam_w > 0.20 && nextRand01(rng_) < 0.36);
      p.x = end_steam ? ((nextRand01(rng_) < 0.5 ? -0.58f : 0.58f))
                      : static_cast<float>((nextRand01(rng_) - 0.5) * 0.44);
      p.y = end_steam ? 0.27f : static_cast<float>(0.32 + flame_h * 0.32 + nextRand01(rng_) * 0.16);
      p.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.14);
      p.life = 0.0f;
      p.max_life = 1.9f + static_cast<float>(nextRand01(rng_) * 1.9);
    }
  }

  // 3. Crackling glowing sparks swirling inside the real 3D vorticity-confined air currents!
  const double spark_prob = (cfg_.species == WoodSpeciesKind::DryPine ? 35.0 : 12.0) *
                            (0.4 + 0.5 * air) * (summary_.surface_temp_c > 420.0 ? 1.0 : 0.0);
  if (nextRand01(rng_) < spark_prob * dt_real_s) {
    spawnSparkBurst(2, static_cast<float>((nextRand01(rng_) - 0.5) * 0.6), 0.25f, 0.0f);
  }
  for (auto& s : sparks_) {
    if (s.life >= s.max_life) continue;
    s.life += fdt;
    double vu = 0, vv = 0, vw = 0, tc = 22.0, dn = 0.0, lt = 1.0;
    air_cfd_.sampleVelocityAndFields(s.x, s.y, s.z, vu, vv, vw, tc, dn, lt);
    // Light ember sparks couple strongly to real 3D turbulent eddies (drag relaxation toward air velocity!)
    s.vx += static_cast<float>((vu - s.vx) * 4.5 * dt_real_s);
    s.vy += static_cast<float>(((vv + 0.25) - s.vy) * 3.8 * dt_real_s - 0.55 * dt_real_s);
    s.vz += static_cast<float>((vw - s.vz) * 4.5 * dt_real_s);
    s.x += s.vx * fdt;
    s.y += s.vy * fdt;
    s.z += s.vz * fdt;
    s.intensity = static_cast<float>(clampD(1.0 - s.life / s.max_life, 0.0, 1.0));
  }
}

WoodBurningSummary WoodCombustionLongterm3DSolver::step(double dt_real_s) {
  const double dt_r = clampD(dt_real_s, 1e-4, 0.033);
  const double dt_min = dt_r * cfg_.timelapse_min_per_s;
  burn_min_ += dt_min;

  if (bellows_boost_ms_ > 0.02) {
    bellows_boost_ms_ *= std::exp(-0.9 * dt_r);
  } else {
    bellows_boost_ms_ = 0.0;
  }

  const double eff_air = cfg_.airflow_ms + bellows_boost_ms_;
  const double o2_factor = clampD((cfg_.ambient_o2_pct - 9.0) / 11.9, 0.05, 1.65);
  const double char_yield = woodCharYieldFrac(cfg_.species);
  const double ash_yield = woodAshFraction(cfg_.species);
  const double diam_scale = 14.0 / std::max(8.0, cfg_.log_diameter_cm);

  // Substep radial 1D heat conduction, drying plateau, 3-component Arrhenius pyrolysis & char smoldering!
  constexpr int kSub = 8;
  const double dtm = dt_min / static_cast<double>(kSub);

  double vol_g_acc = 0.0;
  double char_g_acc = 0.0;
  double steam_g_acc = 0.0;

  // Radial shell volume weights w_i proportional to (r_out^2 - r_in^2)
  std::array<double, kRadialShells> w_shell{};
  for (int i = 0; i < kRadialShells; ++i) {
    const double r_in = static_cast<double>(i) / kRadialShells;
    const double r_out = static_cast<double>(i + 1) / kRadialShells;
    w_shell[static_cast<std::size_t>(i)] = r_out * r_out - r_in * r_in;
  }

  for (int sub = 0; sub < kSub; ++sub) {
    // 1. External hearth coal-bed radiant/convective heating + volatile flame envelope feedback onto outer shell
    auto& outer = shells_.back();
    const double ash_insul = 1.0 / (1.0 + 30.0 * outer.ash_frac);  // Fluffy ash insulates embers!
    // Glowing campfire coal bed beneath the grate sustains ~650 C radiative base (520 C for soaking wet wood)
    const double bed_c = (cfg_.species == WoodSpeciesKind::GreenWetBirch) ? 560.0 : 680.0;
    const double flame_c = 280.0 + 540.0 * clampD(volatile_flux_gs_ / 1.8, 0.0, 1.35);
    const double env_temp_c = std::max(bed_c, flame_c);

    // 2. Radial heat conduction between concentric cylindrical shells
    const double species_diff = (cfg_.species == WoodSpeciesKind::DryPine) ? 1.32 : 1.0;
    std::array<double, kRadialShells> new_t{};
    for (int i = 0; i < kRadialShells; ++i) {
      const auto& sh = shells_[static_cast<std::size_t>(i)];
      double dT = 0.0;
      const double k_cond = (0.72 + 0.30 * (1.0 - sh.wood_frac)) * species_diff * diam_scale * diam_scale;
      if (i > 0) dT += k_cond * (shells_[static_cast<std::size_t>(i - 1)].temp_c - sh.temp_c);
      if (i + 1 < kRadialShells) {
        dT += k_cond * (shells_[static_cast<std::size_t>(i + 1)].temp_c - sh.temp_c);
      } else {
        // Outer boundary: hearth radiation + flame convection + refractory pit net radiative loss!
        const double tg_k = env_temp_c + 273.15;
        const double ts_k = sh.temp_c + 273.15;
        const double q_ext = (0.65 * kStefan * (std::pow(tg_k, 4.0) - std::pow(ts_k, 4.0)) +
                              18.0 * (env_temp_c - sh.temp_c)) * 0.0042 * ash_insul;
        const double q_rad_loss = 0.85 * kStefan * (std::pow(ts_k, 4.0) - std::pow(295.15, 4.0)) * 0.00055 * ash_insul;
        dT += (q_ext - q_rad_loss) * diam_scale;
      }
      new_t[static_cast<std::size_t>(i)] = sh.temp_c + dT * dtm;
    }

    // 3. Stage 1 (Drying 100 C plateau), Stage 2 (Arrhenius Pyrolysis), Stage 4 (Heterogeneous Char Smoldering!)
    for (int i = 0; i < kRadialShells; ++i) {
      auto& sh = shells_[static_cast<std::size_t>(i)];
      sh.temp_c = clampD(new_t[static_cast<std::size_t>(i)], 20.0, 1180.0);
      const double shell_dry_g = init_dry_mass_g_ * w_shell[static_cast<std::size_t>(i)];

      // Stage 1: Moisture boiling at 100 C absorbs huge latent heat L_v = 2260 kJ/kg!
      if (sh.water_frac > 1e-4 && sh.temp_c > 98.0) {
        const double excess_c = sh.temp_c - 98.0;
        const double evap = std::min(sh.water_frac, excess_c * 0.0042 * dtm);
        sh.water_frac -= evap;
        // Evaporative latent heat pins core near 100 C boiling plateau!
        sh.temp_c = std::max(99.0, sh.temp_c - evap * 820.0);
        steam_g_acc += evap * shell_dry_g;
      }

      // Stage 2: 3-component Arrhenius wood pyrolysis (Hemicellulose + Cellulose + Lignin -> volatiles + charcoal!)
      if (sh.wood_frac > 1e-4 && sh.temp_c > 215.0) {
        const double k_hemi = arrheniusRatePerMin(2.4e7, 88.0, sh.temp_c);
        const double k_cell = arrheniusRatePerMin(1.6e10, 128.0, sh.temp_c);
        const double k_lign = arrheniusRatePerMin(1.2e5, 76.0, sh.temp_c);
        // Pine pyrolyzes faster due to lower density & volatile resin!
        const double sp_mult = (cfg_.species == WoodSpeciesKind::DryPine) ? 1.38 : 0.92;
        const double k_pyr = clampD((0.35 * k_hemi + 0.45 * k_cell + 0.20 * k_lign) * sp_mult, 0.0, 0.95);
        const double d_wood = std::min(sh.wood_frac, sh.wood_frac * k_pyr * dtm);
        sh.wood_frac -= d_wood;
        sh.char_frac += d_wood * char_yield;
        const double vol_frac = d_wood * (1.0 - char_yield);
        vol_g_acc += vol_frac * shell_dry_g;
        // Mildly endothermic cellulose depolymerization + exothermic secondary char condensation
        sh.temp_c += d_wood * 35.0;
      }

      // Stage 4: Long-term heterogeneous char smoldering (C + O2 -> CO2/CO) from exposed outer shells inward!
      // Oxygen penetrates deepest where outer shells have already oxidized / cracked!
      double o2_access = 1.0;
      for (int j = i + 1; j < kRadialShells; ++j) {
        o2_access *= (0.18 + 0.82 * (1.0 - shells_[static_cast<std::size_t>(j)].wood_frac));
        o2_access *= (1.0 - 0.55 * clampD(shells_[static_cast<std::size_t>(j)].char_frac / char_yield, 0.0, 1.0));
      }
      if (sh.char_frac > 1e-4 && sh.temp_c > 350.0 && o2_access > 0.02) {
        const double k_ox = arrheniusRatePerMin(6.5e4, 72.0, sh.temp_c);
        const double mass_tx = (0.35 + 0.65 * std::sqrt(eff_air)) * o2_factor * o2_access;
        const double ash_block = 1.0 / (1.0 + 26.0 * sh.ash_frac);
        const double ox_rate = clampD(std::min(k_ox, 0.042 * mass_tx) * ash_block, 0.0, 0.14);
        const double d_char = std::min(sh.char_frac, sh.char_frac * ox_rate * dtm);
        sh.char_frac -= d_char;
        sh.ash_frac += d_char * (ash_yield / std::max(0.1, char_yield));
        char_g_acc += d_char * shell_dry_g;
        // Strongly exothermic glowing charcoal oxidation (32.8 MJ/kg C!) sustains 650-1120 C embers!
        const double t_target_ember = clampD(580.0 + 275.0 * std::sqrt(eff_air) * o2_factor, 520.0, 1140.0);
        sh.temp_c += (t_target_ember - sh.temp_c) * clampD(d_char * 220.0 + ox_rate * dtm * 3.2, 0.0, 0.45);
      }
    }
  }

  const double dt_s_burn = std::max(1e-3, dt_min * 60.0);
  volatile_flux_gs_ = vol_g_acc / dt_s_burn;
  char_burn_gs_ = char_g_acc / dt_s_burn;
  steam_flux_gs_ = steam_g_acc / dt_s_burn;

  // Accumulate fallen white ash & glowing coal bed beneath the fire grate
  ash_mound_h_ = std::min(0.17, ash_mound_h_ + char_g_acc * 1.4e-5);
  const double target_bed = clampD((shells_.back().temp_c - 320.0) / 620.0 * (0.55 + 0.35 * std::sqrt(eff_air)), 0.05, 1.35);
  ember_bed_glow_ += (target_bed - ember_bed_glow_) * clampD(dt_r * 2.5, 0.0, 1.0);

  // Compute remaining dry wood + char fraction and update 16 deformable axial log segments!
  double rem_wood = 0.0, rem_char = 0.0, rem_ash = 0.0;
  for (int i = 0; i < kRadialShells; ++i) {
    rem_wood += shells_[static_cast<std::size_t>(i)].wood_frac * w_shell[static_cast<std::size_t>(i)];
    rem_char += shells_[static_cast<std::size_t>(i)].char_frac * w_shell[static_cast<std::size_t>(i)];
    rem_ash += shells_[static_cast<std::size_t>(i)].ash_frac * w_shell[static_cast<std::size_t>(i)];
  }
  const double solid_vol_frac = clampD(rem_wood + rem_char * 1.15 + rem_ash * 1.6, 0.06, 1.0);
  // Real wood bending stiffness comes from virgin cellulose/lignin fiber; brittle cracked charcoal carries ~18%!
  const double bending_strength = rem_wood + 0.18 * rem_char;
  const double r0_vis = (cfg_.log_diameter_cm * 0.01) * 0.5 * 1.35;

  // Trigger mechanical snap-in-two when load-bearing fiber drops below 28% (log sags & cracks in two!)
  if (!log_snapped_ && bending_strength < 0.28 && burn_min_ > 10.0) {
    log_snapped_ = true;
    snap_time_min_ = burn_min_;
    spawnSparkBurst(95, 0.0f, 0.24f, 0.0f);
  }
  if (log_snapped_) {
    snap_progress_ = std::min(1.0, snap_progress_ + 0.85 * dt_r);
  }

  for (int a = 0; a < kAxialRings; ++a) {
    auto& rg = rings_[static_cast<std::size_t>(a)];
    const double u = (static_cast<double>(a) / (kAxialRings - 1) - 0.5);  // [-0.5 .. +0.5]
    const double local_burn = static_cast<double>(rg.burn_factor);
    const double local_vol = clampD(1.0 - (1.0 - solid_vol_frac) * (0.48 + 0.62 * local_burn), 0.14, 1.0);
    rg.radius_m = static_cast<float>(r0_vis * std::sqrt(local_vol));
    rg.surface_temp_c = static_cast<float>(24.0 + (shells_.back().temp_c - 24.0) * (0.55 + 0.45 * local_burn));
    rg.core_temp_c = static_cast<float>(shells_.front().temp_c);
    rg.char_cover = static_cast<float>(clampD((1.0 - shells_.back().wood_frac) * (0.65 + 0.45 * local_burn), 0.0, 1.0));
    rg.crack_glow = static_cast<float>(clampD((rg.surface_temp_c - 380.0) / 480.0, 0.0, 1.25) * rg.char_cover);
    rg.ash_cover = static_cast<float>(clampD(shells_.back().ash_frac / std::max(1e-4, ash_yield) * 0.85, 0.0, 0.92));

    // Smooth sag -> snap-in-two V-collapse into glowing ember bed!
    const double base_y = 0.18 + r0_vis * 0.85;
    const double center_w = std::max(0.0, 1.0 - std::abs(u) * 2.1);
    const double sag_y = (0.04 * (1.0 - solid_vol_frac) + 0.14 * snap_progress_) * center_w;
    rg.y = static_cast<float>(std::max(0.11, base_y - sag_y));
    rg.rz = static_cast<float>((u < 0.0 ? -1.0 : 1.0) * 0.34 * snap_progress_);
  }

  updateSummary();
  stepParticles(dt_r);

  if (history_.size() < 220u && (history_.empty() || (burn_min_ - history_.back().time_min) >= 0.85)) {
    history_.push_back({burn_min_, summary_.virgin_wood_pct, summary_.charcoal_pct,
                        summary_.surface_temp_c, summary_.core_temp_c, summary_.heat_release_kw});
  }
  return summary_;
}

WoodMeshData WoodCombustionLongterm3DSolver::buildBurningLogMesh() const {
  WoodMeshData out{};
  constexpr int kCirc = 36;
  const int n_rings = kAxialRings;
  const int stride = kCirc + 1;

  // High-res 44x36 cylindrical bark -> pitch-black carved alligator-skin char -> glowing orange cracks -> white ash!
  for (int a = 0; a < n_rings; ++a) {
    const auto& rg = rings_[static_cast<std::size_t>(a)];
    const bool is_gap = (log_snapped_ && snap_progress_ > 0.35 && (a == n_rings / 2 - 1 || a == n_rings / 2));
    const double ax_pos = static_cast<double>(a) / static_cast<double>(n_rings - 1);
    for (int c = 0; c <= kCirc; ++c) {
      const double ang = (static_cast<double>(c) / kCirc) * 2.0 * kPi;
      const double ca = std::cos(ang), sa = std::sin(ang);

      // Organic rough bark ridges + deep carved rectangular alligator-skin char fissures!
      const double bark_bump = 0.032 * std::sin(ang * 11.0 + ax_pos * 4.5) +
                               0.018 * std::cos(ang * 23.0 - ax_pos * 9.0);
      const double cell_a = std::abs(std::sin(ax_pos * 26.0 + 0.35 * std::sin(ang * 3.0)));
      const double cell_c = std::abs(std::sin(ang * 7.5 + 0.40 * std::cos(ax_pos * 18.0)));
      const double fissure = (cell_a < 0.20 || cell_c < 0.17) ? 1.0 : 0.0;
      const double r_mod = rg.radius_m * (1.0 + bark_bump * (1.0 - 0.5 * rg.char_cover) - 0.15 * fissure * rg.char_cover) *
                           (is_gap ? 0.52 : 1.0);

      const float px = rg.x;
      const float py = rg.y + static_cast<float>(sa * r_mod);
      const float pz = rg.z + static_cast<float>(ca * r_mod);

      out.positions.push_back(px); out.positions.push_back(py); out.positions.push_back(pz);
      out.normals.push_back(0.0f); out.normals.push_back(static_cast<float>(sa)); out.normals.push_back(static_cast<float>(ca));

      // Species-authentic bark texture (birch white/dark lenticels, oak deep furrowed brown, pine warm amber)
      const double bark_stripe = 0.5 + 0.5 * std::sin(ang * 13.0 + ax_pos * 3.0);
      float wood_r = 0.38f + 0.12f * static_cast<float>(bark_stripe);
      float wood_g = 0.26f + 0.08f * static_cast<float>(bark_stripe);
      float wood_b = 0.15f + 0.05f * static_cast<float>(bark_stripe);
      if (cfg_.species == WoodSpeciesKind::GreenWetBirch) {
        const float lenticel = (std::abs(std::sin(ax_pos * 42.0 + std::sin(ang * 4.0))) < 0.12) ? 0.22f : 0.86f;
        wood_r = lenticel; wood_g = lenticel * 0.96f; wood_b = lenticel * 0.90f;
      } else if (cfg_.species == WoodSpeciesKind::DryPine) {
        wood_r = 0.56f + 0.14f * static_cast<float>(bark_stripe);
        wood_g = 0.36f + 0.09f * static_cast<float>(bark_stripe);
        wood_b = 0.18f + 0.05f * static_cast<float>(bark_stripe);
      }

      // Transition sharply to matte pitch-black charcoal blocks as outer wood pyrolyzes!
      const float ch = static_cast<float>(clampD(rg.char_cover * 1.15, 0.0, 1.0));
      float r = wood_r * (1.0f - ch) + 0.045f * ch;
      float g = wood_g * (1.0f - ch) + 0.042f * ch;
      float b = wood_b * (1.0f - ch) + 0.048f * ch;

      // Powdery white-grey mineral ash clings to the tops of black char plates (NOT inside glowing cracks!)
      const float ash = rg.ash_cover * (1.0f - static_cast<float>(fissure)) *
                        static_cast<float>(clampD(0.50 + 0.50 * sa, 0.15, 1.0));
      r = r * (1.0f - ash) + 0.78f * ash;
      g = g * (1.0f - ash) + 0.78f * ash;
      b = b * (1.0f - ash) + 0.80f * ash;

      // Blazing incandescent orange-yellow ONLY inside alligator fissures & fire-facing underside!
      const float under_glow = (sa < -0.10) ? static_cast<float>(clampD((-sa - 0.10) * 1.1, 0.0, 0.85)) : 0.0f;
      const float crack_hot = static_cast<float>(clampD(rg.crack_glow * (fissure * 1.15 + under_glow * 0.85), 0.0, 1.35));
      if (crack_hot > 0.04f) {
        r = std::min(1.0f, r + 1.00f * crack_hot);
        g = std::min(1.0f, g + 0.38f * crack_hot * crack_hot);
        b = std::min(1.0f, b + 0.06f * crack_hot * crack_hot * crack_hot);
      }
      out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
    }
  }

  for (int a = 0; a < n_rings - 1; ++a) {
    // Open physical gap in the middle when log snaps into two halves!
    if (log_snapped_ && snap_progress_ > 0.45 && a == n_rings / 2 - 1) continue;
    for (int c = 0; c < kCirc; ++c) {
      const std::uint32_t i0 = static_cast<std::uint32_t>(a * stride + c);
      const std::uint32_t i1 = i0 + 1u;
      const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(stride);
      const std::uint32_t i3 = i2 + 1u;
      out.indices.push_back(i0); out.indices.push_back(i2); out.indices.push_back(i1);
      out.indices.push_back(i1); out.indices.push_back(i2); out.indices.push_back(i3);
    }
  }

  // Concentric Radial Cross-Section End-Caps (shows live Core Moisture -> Pyrolysis -> Glowing Char -> Ash!)
  auto addRadialCap = [&](int ring_idx, float nx_sign) {
    const auto& rg = rings_[static_cast<std::size_t>(ring_idx)];
    const std::uint32_t ctr_idx = static_cast<std::uint32_t>(out.positions.size() / 3u);
    out.positions.push_back(rg.x); out.positions.push_back(rg.y); out.positions.push_back(rg.z);
    out.normals.push_back(nx_sign); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
    // Core color (wet pale wood -> dark torrefied -> glowing ember)
    const auto& sh0 = shells_.front();
    const float c_glow = static_cast<float>(clampD((sh0.temp_c - 380.0) / 480.0, 0.0, 1.0));
    out.colors.push_back(std::min(1.0f, 0.78f * static_cast<float>(sh0.wood_frac) + 0.95f * c_glow));
    out.colors.push_back(std::min(1.0f, 0.62f * static_cast<float>(sh0.wood_frac) + 0.35f * c_glow));
    out.colors.push_back(std::min(1.0f, 0.38f * static_cast<float>(sh0.wood_frac) + 0.06f * c_glow));

    const int n_sh = kRadialShells;
    for (int s = 0; s < n_sh; ++s) {
      const auto& sh = shells_[static_cast<std::size_t>(s)];
      const float r_sh = rg.radius_m * static_cast<float>(s + 1) / static_cast<float>(n_sh);
      const float gl = static_cast<float>(clampD((sh.temp_c - 380.0) / 480.0, 0.0, 1.15));
      const float wf = static_cast<float>(sh.wood_frac);
      // Concentric annual wood growth rings inside unburned core + dark brown pyrolysis zone + black/orange char rim!
      const float ring_shade = (s % 2 == 0) ? 1.0f : 0.80f;
      const float toast = static_cast<float>(clampD((sh.temp_c - 180.0) / 160.0, 0.0, 1.0));
      const float wr = (0.82f * (1.0f - 0.52f * toast)) * ring_shade;
      const float wg = (0.64f * (1.0f - 0.62f * toast)) * ring_shade;
      const float wb = (0.38f * (1.0f - 0.70f * toast)) * ring_shade;
      const float cr = std::min(1.0f, wr * wf + 0.05f * (1.0f - wf) + 1.0f * gl);
      const float cg = std::min(1.0f, wg * wf + 0.04f * (1.0f - wf) + 0.36f * gl * gl);
      const float cb = std::min(1.0f, wb * wf + 0.04f * (1.0f - wf) + 0.06f * gl * gl);
      for (int c = 0; c <= kCirc; ++c) {
        const double ang = (static_cast<double>(c) / kCirc) * 2.0 * kPi;
        out.positions.push_back(rg.x);
        out.positions.push_back(rg.y + static_cast<float>(std::sin(ang) * r_sh));
        out.positions.push_back(rg.z + static_cast<float>(std::cos(ang) * r_sh));
        out.normals.push_back(nx_sign); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    // Innermost fan triangles
    const std::uint32_t first_ring = ctr_idx + 1u;
    for (int c = 0; c < kCirc; ++c) {
      if (nx_sign > 0.0f) {
        out.indices.push_back(ctr_idx); out.indices.push_back(first_ring + c); out.indices.push_back(first_ring + c + 1);
      } else {
        out.indices.push_back(ctr_idx); out.indices.push_back(first_ring + c + 1); out.indices.push_back(first_ring + c);
      }
    }
    for (int s = 0; s < n_sh - 1; ++s) {
      const std::uint32_t r0 = first_ring + static_cast<std::uint32_t>(s * stride);
      const std::uint32_t r1 = r0 + static_cast<std::uint32_t>(stride);
      for (int c = 0; c < kCirc; ++c) {
        if (nx_sign > 0.0f) {
          out.indices.push_back(r0 + c); out.indices.push_back(r1 + c); out.indices.push_back(r0 + c + 1);
          out.indices.push_back(r0 + c + 1); out.indices.push_back(r1 + c); out.indices.push_back(r1 + c + 1);
        } else {
          out.indices.push_back(r0 + c); out.indices.push_back(r0 + c + 1); out.indices.push_back(r1 + c);
          out.indices.push_back(r0 + c + 1); out.indices.push_back(r1 + c + 1); out.indices.push_back(r1 + c);
        }
      }
    }
  };

  addRadialCap(0, -1.0f);
  addRadialCap(n_rings - 1, +1.0f);
  if (log_snapped_ && snap_progress_ > 0.45) {
    addRadialCap(n_rings / 2 - 1, +1.0f);
    addRadialCap(n_rings / 2, -1.0f);
  }
  return out;
}

void WoodCombustionLongterm3DSolver::updateSummary() {
  double wood_tot = 0.0, char_tot = 0.0, ash_tot = 0.0, water_tot = 0.0;
  int charred_shells = 0;
  for (int i = 0; i < kRadialShells; ++i) {
    const double r_in = static_cast<double>(i) / kRadialShells;
    const double r_out = static_cast<double>(i + 1) / kRadialShells;
    const double w = r_out * r_out - r_in * r_in;
    const auto& sh = shells_[static_cast<std::size_t>(i)];
    wood_tot += sh.wood_frac * w;
    char_tot += sh.char_frac * w;
    ash_tot += sh.ash_frac * w;
    water_tot += sh.water_frac * w;
    if (sh.wood_frac < 0.5) ++charred_shells;
  }

  const double dry_mass_now_g = init_dry_mass_g_ * (wood_tot + char_tot + ash_tot);
  const double water_now_g = init_dry_mass_g_ * water_tot;
  const double total_init_g = init_dry_mass_g_ + init_water_mass_g_;

  summary_.burn_minutes = burn_min_;
  summary_.surface_temp_c = shells_.back().temp_c;
  summary_.core_temp_c = shells_.front().temp_c;
  summary_.remaining_mass_pct = 100.0 * (dry_mass_now_g + water_now_g) / std::max(1.0, total_init_g);
  summary_.moisture_remaining_pct = 100.0 * water_now_g / std::max(1.0, init_water_mass_g_);
  summary_.virgin_wood_pct = 100.0 * wood_tot;
  summary_.charcoal_pct = 100.0 * char_tot;
  summary_.ash_mass_g = init_dry_mass_g_ * ash_tot;
  summary_.char_depth_mm = (static_cast<double>(charred_shells) / kRadialShells) * (cfg_.log_diameter_cm * 5.0);
  summary_.log_diameter_now_cm = cfg_.log_diameter_cm * std::sqrt(clampD(wood_tot + char_tot * 1.55 + ash_tot * 2.2, 0.05, 1.0));
  summary_.crack_index_pct = 100.0 * clampD(1.0 - shells_.back().wood_frac, 0.0, 1.0);

  // Heat release: flaming volatile gas (~15.5 kJ/g) + glowing char smoldering (~32.8 kJ/g)
  const double q_flame_kw = volatile_flux_gs_ * 15.5;
  const double q_char_kw = char_burn_gs_ * 32.8;
  summary_.heat_release_kw = q_flame_kw + q_char_kw;
  summary_.radiant_ember_kw = q_char_kw * 0.72 + q_flame_kw * 0.25;
  // Heskestad empirical flame height correlation L_f ~ 0.235 * Q^(2/5)
  summary_.flame_height_cm = (q_flame_kw > 0.35) ? clampD(22.0 * std::pow(q_flame_kw, 0.42), 4.0, 88.0) : 0.0;
  summary_.flaming_active = (summary_.flame_height_cm >= 10.0);
  summary_.smoldering_embers = (!summary_.flaming_active && summary_.surface_temp_c > 420.0 && summary_.charcoal_pct > 1.0);
  summary_.log_snapped = log_snapped_;
  summary_.snap_time_min = snap_time_min_;

  if (cfg_.species == WoodSpeciesKind::SeasonedOak) {
    summary_.species_name = "Seasoned White Oak (720 kg/m3, Dense Hardwood)";
  } else if (cfg_.species == WoodSpeciesKind::DryPine) {
    summary_.species_name = "Kiln-Dried Pine (480 kg/m3, Resinous Softwood)";
  } else if (cfg_.species == WoodSpeciesKind::GreenWetBirch) {
    summary_.species_name = "Fresh Wet Birch (640 kg/m3, High Moisture Steam)";
  } else {
    summary_.species_name = "Oak Charcoal Forge Bed (Forced Bellows Embers)";
  }

  if (summary_.remaining_mass_pct < 6.0) {
    summary_.burn_phase = "STAGE 5: WHITE MINERAL ASH & COOLING BED";
    summary_.outcome = "COMPLETE BURNOUT -- ONLY POWDERY MINERAL ASH REMAINS IN HEARTH";
  } else if (summary_.smoldering_embers) {
    summary_.burn_phase = "STAGE 4: LONG-TERM GLOWING CHARCOAL SMOLDERING";
    summary_.outcome = "VOLATILES DEPLETED -- DEEP RADIANT CHARCOAL EMBERS BURNING SLOWLY!";
  } else if (summary_.flaming_active) {
    summary_.burn_phase = log_snapped_ ? "STAGE 3B: LOG SNAPPED -- EXPOSED CORE FLAMING"
                                       : "STAGE 2-3: ARRHENIUS PYROLYSIS & ALLIGATOR CHARRING";
    summary_.outcome = "CELLULOSE VOLATILES IGNITED -- FLAMING ENVELOPE & GLOWING CHAR FISSURES!";
  } else if (summary_.moisture_remaining_pct > 55.0) {
    summary_.burn_phase = "STAGE 1: 100 C MOISTURE BOILING & STEAM VENTING";
    summary_.outcome = "LATENT VAPORIZATION PINS CORE AT 100 C -- WHITE STEAM HISSING FROM LOG ENDS!";
  } else {
    summary_.burn_phase = "THERMAL HEATING & CHARRING TRANSITION";
    summary_.outcome = "SURFACE CHARRING & DEGASIFICATION ADVANCING INWARD";
  }
}

std::string WoodCombustionLongterm3DSolver::statusJson() const {
  char buf[896];
  std::snprintf(
      buf, sizeof(buf),
      "{\"burn_minutes\":%.1f,\"species_name\":\"%s\",\"burn_phase\":\"%s\",\"outcome\":\"%s\","
      "\"surface_temp_c\":%.0f,\"core_temp_c\":%.0f,\"flame_height_cm\":%.1f,"
      "\"heat_release_kw\":%.2f,\"radiant_ember_kw\":%.2f,\"remaining_mass_pct\":%.1f,"
      "\"moisture_remaining_pct\":%.1f,\"virgin_wood_pct\":%.1f,\"charcoal_pct\":%.1f,"
      "\"ash_mass_g\":%.1f,\"char_depth_mm\":%.1f,\"log_diameter_now_cm\":%.1f,"
      "\"crack_index_pct\":%.0f,\"snap_time_min\":%.1f,\"log_snapped\":%s,"
      "\"flaming_active\":%s,\"smoldering_embers\":%s}",
      summary_.burn_minutes, summary_.species_name.c_str(), summary_.burn_phase.c_str(),
      summary_.outcome.c_str(), summary_.surface_temp_c, summary_.core_temp_c,
      summary_.flame_height_cm, summary_.heat_release_kw, summary_.radiant_ember_kw,
      summary_.remaining_mass_pct, summary_.moisture_remaining_pct, summary_.virgin_wood_pct,
      summary_.charcoal_pct, summary_.ash_mass_g, summary_.char_depth_mm,
      summary_.log_diameter_now_cm, summary_.crack_index_pct, summary_.snap_time_min,
      summary_.log_snapped ? "true" : "false",
      summary_.flaming_active ? "true" : "false",
      summary_.smoldering_embers ? "true" : "false");
  return std::string(buf);
}

std::string WoodCombustionLongterm3DSolver::historyJson() const {
  std::string out = "{\"t\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].time_min); out += b;
  }
  out += "],\"wood\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].wood_pct); out += b;
  }
  out += "],\"char\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].char_pct); out += b;
  }
  out += "],\"surf\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.0f", history_[i].surface_c); out += b;
  }
  out += "],\"core\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.0f", history_[i].core_c); out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
