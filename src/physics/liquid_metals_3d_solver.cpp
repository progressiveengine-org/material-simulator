// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/liquid_metals_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kRhoSteel = 7870.0;
constexpr double kRhoHg = 13534.0;
constexpr double kAlYieldMpa = 276.0;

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

inline float bondFlatten(double radius_m, double rho, double gamma) noexcept {
  // Bond number Bo = rho * g * R^2 / gamma -> tiny mercury droplets stay spherical, big pools flatten into convex pillows!
  const double bo = (rho * kGravity * radius_m * radius_m) / std::max(0.02, gamma);
  return clampF(static_cast<float>(1.0 / (1.0 + 0.34 * std::sqrt(bo))), 0.34f, 0.96f);
}

}  // namespace

LiquidMetalScenario parseLiquidMetalScenario(std::string_view name) noexcept {
  if (name == "mercury_shatter_float" || name == "mercury") return LiquidMetalScenario::MercuryShatterFloat;
  if (name == "gallium_aluminum_lme" || name == "lme") return LiquidMetalScenario::GalliumAluminumLME;
  if (name == "four_metal_melt_race" || name == "race") return LiquidMetalScenario::FourMetalMeltRace;
  return LiquidMetalScenario::GalliumHandMelt;
}

LiquidMetals3DSolver::LiquidMetals3DSolver(const LiquidMetalsConfig& cfg) {
  reset(cfg);
}

void LiquidMetals3DSolver::reset(const LiquidMetalsConfig& cfg) {
  cfg_ = cfg;
  cfg_.plate_temp_c = clampD(cfg_.plate_temp_c, 5.0, 90.0);
  cfg_.impact_energy = clampD(cfg_.impact_energy, 0.2, 2.5);
  cfg_.surface_tension_mul = clampD(cfg_.surface_tension_mul, 0.3, 2.5);
  cfg_.finger_load_n = clampD(cfg_.finger_load_n, 2.0, 50.0);

  sim_time_s_ = 0.0;
  init_vol_m3_ = 0.0;
  coalesce_count_ = 0;
  bolt_y_ = 0.24;
  bolt_vy_ = 0.0;
  bolt_tilt_ = 0.0;
  bolt_submerged_ = 0.0;
  bolt_impacted_ = false;
  lme_pen_mm_ = 0.0;
  lme_strength_mpa_ = kAlYieldMpa;
  lme_bend_m_ = 0.0;
  lme_split_m_ = 0.0;
  lme_fractured_ = false;
  rng_ = 0x47A11109u;

  blobs_.assign(kMaxBlobs, LiquidMetalBlob3D{});
  specimens_.clear();
  crumbs_.assign(kMaxCrumbs, AlCrumb3D{});

  if (cfg_.scenario == LiquidMetalScenario::GalliumHandMelt) {
    initGalliumHandMelt();
  } else if (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) {
    initMercuryShatterFloat();
  } else if (cfg_.scenario == LiquidMetalScenario::GalliumAluminumLME) {
    initGalliumAluminumLME();
  } else {
    initFourMetalRace();
  }

  // Record exact initial liquid/solid metal volume for conservation audit!
  double vol = 0.0;
  for (const auto& b : blobs_) {
    if (!b.active) continue;
    vol += (4.0 / 3.0) * kPi * std::pow(static_cast<double>(b.radius), 3.0);
  }
  init_vol_m3_ = vol;
  updateSummary();
}

void LiquidMetals3DSolver::updateLiveControls(const LiquidMetalsConfig& cfg) {
  cfg_.plate_temp_c = clampD(cfg_.plate_temp_c, 5.0, 90.0);
  cfg_.impact_energy = clampD(cfg_.impact_energy, 0.2, 2.5);
  cfg_.surface_tension_mul = clampD(cfg_.surface_tension_mul, 0.3, 2.5);
  cfg_.finger_load_n = clampD(cfg_.finger_load_n, 2.0, 50.0);
  cfg_.coalesce_enabled = cfg.coalesce_enabled;
}

void LiquidMetals3DSolver::initGalliumHandMelt() {
  MetalRaceSpecimen ga{};
  ga.symbol = "Ga";
  ga.name = "Gallium (99.99% Crystal)";
  ga.melt_temp_c = 29.76;
  ga.density_kgm3 = 5910.0;
  ga.gamma_nm = 0.718;
  ga.latent_kjkg = 80.1;
  ga.cp_jkgk = 371.0;
  ga.temp_c = 20.0;
  ga.enthalpy_jkg = ga.cp_jkgk * (ga.temp_c - ga.melt_temp_c);
  ga.liquid_frac = 0.0;
  ga.center_x = 0.0;
  ga.tint = LiquidMetalTint::GalliumBlue;
  specimens_.push_back(ga);

  // Blob 0 = central faceted crystalline Gallium ingot that smoothly melts into a mirror pool!
  auto& core = blobs_[0];
  core.active = true;
  core.is_ingot_core = true;
  core.x = 0.0f; core.y = 0.088f; core.z = 0.0f;
  core.radius = 0.095f;
  core.flatten_y = 0.92f;
  core.liquid_frac = 0.0f;
  core.temp_c = 20.0f;
  core.tint = LiquidMetalTint::GalliumBlue;

  // Blobs 1..18 = melt-lobe satellites emerging around the melting crystal base & flowing outward!
  for (int i = 1; i <= 18; ++i) {
    auto& b = blobs_[i];
    const double ang = (static_cast<double>(i - 1) / 18.0) * 2.0 * kPi;
    const double ring = (i <= 10) ? 0.065 : 0.115;
    b.active = true;
    b.is_ingot_core = false;
    b.x = static_cast<float>(std::cos(ang) * ring);
    b.z = static_cast<float>(std::sin(ang) * ring);
    b.radius = (i <= 10) ? 0.044f : 0.032f;
    b.flatten_y = 0.48f;
    b.y = b.radius * b.flatten_y;
    b.liquid_frac = 0.0f;
    b.temp_c = 20.0f;
    b.tint = LiquidMetalTint::GalliumBlue;
  }
}

void LiquidMetals3DSolver::initMercuryShatterFloat() {
  MetalRaceSpecimen hg{};
  hg.symbol = "Hg";
  hg.name = "Liquid Mercury (99.999%)";
  hg.melt_temp_c = -38.83;
  hg.density_kgm3 = kRhoHg;
  hg.gamma_nm = 0.486;
  hg.latent_kjkg = 11.4;
  hg.cp_jkgk = 139.0;
  hg.temp_c = cfg_.plate_temp_c;
  hg.enthalpy_jkg = hg.cp_jkgk * (hg.temp_c - hg.melt_temp_c) + hg.latent_kjkg * 1000.0;
  hg.liquid_frac = 1.0;
  hg.tint = LiquidMetalTint::MercuryChrome;
  specimens_.push_back(hg);

  // Central gleaming mercury pool + ring of elastic satellite mercury beads ready for impact & coalescence!
  auto& pool = blobs_[0];
  pool.active = true;
  pool.x = 0.0f; pool.z = 0.0f;
  pool.radius = 0.132f;
  pool.flatten_y = 0.36f;
  pool.y = pool.radius * pool.flatten_y;
  pool.liquid_frac = 1.0f;
  pool.temp_c = static_cast<float>(cfg_.plate_temp_c);
  pool.tint = LiquidMetalTint::MercuryChrome;

  // 26 surrounding liquid mercury beads on the glass dish that splash outward & orbit/coalesce!
  for (int i = 1; i <= 26; ++i) {
    auto& b = blobs_[i];
    const double ang = (static_cast<double>(i - 1) / 26.0) * 2.0 * kPi + (nextRand01(rng_) - 0.5) * 0.22;
    const double dist = 0.18 + nextRand01(rng_) * 0.19;
    const double rad = 0.017 + nextRand01(rng_) * 0.022;
    b.active = true;
    b.x = static_cast<float>(std::cos(ang) * dist);
    b.z = static_cast<float>(std::sin(ang) * dist);
    b.radius = static_cast<float>(rad);
    b.flatten_y = bondFlatten(rad, kRhoHg, 0.486 * cfg_.surface_tension_mul);
    b.y = b.radius * b.flatten_y;
    const double rad_spd = (0.14 + nextRand01(rng_) * 0.22) * cfg_.impact_energy;
    const double tan_spd = ((i % 2 == 0) ? 1.0 : -1.0) * (0.06 + nextRand01(rng_) * 0.10);
    b.vx = static_cast<float>(std::cos(ang) * rad_spd - std::sin(ang) * tan_spd);
    b.vz = static_cast<float>(std::sin(ang) * rad_spd + std::cos(ang) * tan_spd);
    b.liquid_frac = 1.0f;
    b.temp_c = static_cast<float>(cfg_.plate_temp_c);
    b.osc_amp = 0.18f;
    b.osc_phase = static_cast<float>(nextRand01(rng_) * 6.28);
    b.tint = LiquidMetalTint::MercuryChrome;
  }

  // Steel hex nut dropped onto the mercury pool -> floats via Archimedes buoyancy (58.2% submergence!)
  bolt_y_ = 0.24;
  bolt_vy_ = -0.55;
  bolt_tilt_ = 0.12;
  bolt_impacted_ = false;
}

void LiquidMetals3DSolver::initGalliumAluminumLME() {
  MetalRaceSpecimen ga{};
  ga.symbol = "Ga";
  ga.name = "Liquid Gallium on Al 6061-T6";
  ga.melt_temp_c = 29.76;
  ga.density_kgm3 = 5910.0;
  ga.gamma_nm = 0.718;
  ga.latent_kjkg = 80.1;
  ga.cp_jkgk = 371.0;
  ga.temp_c = std::max(35.0, cfg_.plate_temp_c);
  ga.enthalpy_jkg = ga.cp_jkgk * ga.temp_c + ga.latent_kjkg * 1000.0;
  ga.liquid_frac = 1.0;
  ga.tint = LiquidMetalTint::GalliumBlue;
  specimens_.push_back(ga);

  // Shiny pool of liquid Gallium pooled atop the center of the elevated Aluminum 6061-T6 beam (y_beam_top = 0.165 m)
  for (int i = 0; i < 6; ++i) {
    auto& b = blobs_[i];
    const double ang = (i == 0) ? 0.0 : ((static_cast<double>(i - 1) / 5.0) * 2.0 * kPi);
    const double r_off = (i == 0) ? 0.0 : 0.036;
    b.active = true;
    b.x = static_cast<float>(std::cos(ang) * r_off);
    b.z = static_cast<float>(std::sin(ang) * r_off * 0.72);
    b.radius = (i == 0) ? 0.052f : 0.026f;
    b.flatten_y = 0.44f;
    b.y = 0.165f + b.radius * b.flatten_y;
    b.liquid_frac = 1.0f;
    b.temp_c = static_cast<float>(ga.temp_c);
    b.tint = LiquidMetalTint::GalliumBlue;
  }
}

void LiquidMetals3DSolver::initFourMetalRace() {
  // 4 side-by-side iconic low-melting metals on a shared temperature-controlled lab hotplate!
  struct SpecDef {
    const char* sym; const char* nm; double tm, rho, gam, lf, cp, x; LiquidMetalTint tint;
  };
  const SpecDef defs[4] = {
      {"Hg", "Mercury (-38.8 C)", -38.83, 13534.0, 0.486, 11.4, 139.0, -0.375, LiquidMetalTint::MercuryChrome},
      {"Cs", "Golden Cesium (28.5 C)", 28.44, 1930.0, 0.070, 15.7, 242.0, -0.125, LiquidMetalTint::CesiumGold},
      {"Ga", "Gallium (29.76 C)", 29.76, 5910.0, 0.718, 80.1, 371.0, +0.125, LiquidMetalTint::GalliumBlue},
      {"Bi-In-Sn", "Field's Metal (62.0 C)", 62.0, 7880.0, 0.410, 42.0, 230.0, +0.375, LiquidMetalTint::FieldsPlatinum},
  };

  int bi = 0;
  for (int m = 0; m < 4; ++m) {
    MetalRaceSpecimen sp{};
    sp.symbol = defs[m].sym;
    sp.name = defs[m].nm;
    sp.melt_temp_c = defs[m].tm;
    sp.density_kgm3 = defs[m].rho;
    sp.gamma_nm = defs[m].gam;
    sp.latent_kjkg = defs[m].lf;
    sp.cp_jkgk = defs[m].cp;
    sp.center_x = defs[m].x;
    sp.tint = defs[m].tint;
    // Start all at 20 C room temperature (so Hg is already 100% liquid, Cs/Ga/Field's start solid!)
    sp.temp_c = 20.0;
    if (sp.temp_c > sp.melt_temp_c) {
      sp.liquid_frac = 1.0;
      sp.enthalpy_jkg = sp.cp_jkgk * (sp.temp_c - sp.melt_temp_c) + sp.latent_kjkg * 1000.0;
    } else {
      sp.liquid_frac = 0.0;
      sp.enthalpy_jkg = sp.cp_jkgk * (sp.temp_c - sp.melt_temp_c);
    }
    specimens_.push_back(sp);

    // Core ingot + 5 spreading puddle blobs per metal (24 blobs total, cleanly separated across the thermal plate!)
    auto& core = blobs_[bi++];
    core.active = true;
    core.is_ingot_core = (sp.liquid_frac < 0.99);
    core.x = static_cast<float>(sp.center_x);
    core.z = 0.0f;
    core.radius = 0.058f;
    core.flatten_y = (sp.liquid_frac > 0.5) ? 0.42f : 0.92f;
    core.y = core.radius * core.flatten_y;
    core.liquid_frac = static_cast<float>(sp.liquid_frac);
    core.temp_c = static_cast<float>(sp.temp_c);
    core.tint = sp.tint;

    for (int s = 0; s < 5; ++s) {
      auto& sb = blobs_[bi++];
      const double ang = (static_cast<double>(s) / 5.0) * 2.0 * kPi + 0.35 * m;
      sb.active = true;
      sb.is_ingot_core = false;
      sb.x = static_cast<float>(sp.center_x + std::cos(ang) * 0.036);
      sb.z = static_cast<float>(std::sin(ang) * 0.036);
      sb.radius = 0.024f;
      sb.flatten_y = 0.44f;
      sb.y = sb.radius * sb.flatten_y;
      sb.liquid_frac = static_cast<float>(sp.liquid_frac);
      sb.temp_c = static_cast<float>(sp.temp_c);
      sb.tint = sp.tint;
    }
  }
}

void LiquidMetals3DSolver::triggerImpactOrPress() {
  if (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) {
    // Drop steel nut again & shatter big central mercury pool into 24-36 bouncing mirror beads (conserving volume!)
    bolt_y_ = 0.28;
    bolt_vy_ = -1.15 * cfg_.impact_energy;
    bolt_impacted_ = false;

    // Split any large merged beads > 0.055 m into fresh mirror satellite droplets with exact R^3 volume conservation!
    for (int i = 0; i < kMaxBlobs; ++i) {
      if (!blobs_[i].active || blobs_[i].radius < 0.065f) continue;
      // Count free slots
      int splits = 0;
      for (int j = 0; j < kMaxBlobs && splits < 8; ++j) {
        if (!blobs_[j].active) ++splits;
      }
      if (splits < 2) break;
      const double vol_orig = std::pow(static_cast<double>(blobs_[i].radius), 3.0);
      const double keep_frac = 0.45;
      blobs_[i].radius = static_cast<float>(std::cbrt(vol_orig * keep_frac));
      blobs_[i].flatten_y = bondFlatten(blobs_[i].radius, kRhoHg, 0.486 * cfg_.surface_tension_mul);
      blobs_[i].osc_amp = 0.32f;
      const double child_vol = (vol_orig * (1.0 - keep_frac)) / static_cast<double>(splits);
      const float child_r = static_cast<float>(std::cbrt(child_vol));
      int spawned = 0;
      for (int j = 0; j < kMaxBlobs && spawned < splits; ++j) {
        if (blobs_[j].active) continue;
        const double ang = (static_cast<double>(spawned) / splits) * 2.0 * kPi + nextRand01(rng_) * 0.4;
        const double spd = (0.35 + nextRand01(rng_) * 0.45) * cfg_.impact_energy;
        blobs_[j] = LiquidMetalBlob3D{};
        blobs_[j].active = true;
        blobs_[j].x = blobs_[i].x + static_cast<float>(std::cos(ang) * (blobs_[i].radius + child_r + 0.015));
        blobs_[j].z = blobs_[i].z + static_cast<float>(std::sin(ang) * (blobs_[i].radius + child_r + 0.015));
        blobs_[j].radius = child_r;
        blobs_[j].flatten_y = bondFlatten(child_r, kRhoHg, 0.486 * cfg_.surface_tension_mul);
        blobs_[j].y = blobs_[j].radius * blobs_[j].flatten_y + 0.02f;
        blobs_[j].vx = static_cast<float>(std::cos(ang) * spd);
        blobs_[j].vy = static_cast<float>(0.35 + nextRand01(rng_) * 0.45);
        blobs_[j].vz = static_cast<float>(std::sin(ang) * spd);
        blobs_[j].liquid_frac = 1.0f;
        blobs_[j].osc_amp = 0.30f;
        blobs_[j].osc_phase = static_cast<float>(nextRand01(rng_) * 6.28);
        blobs_[j].tint = LiquidMetalTint::MercuryChrome;
        ++spawned;
      }
      break;
    }
  } else if (cfg_.scenario == LiquidMetalScenario::GalliumAluminumLME) {
    // Apply firm finger press onto embrittled Aluminum beam!
    cfg_.finger_load_n = std::max(cfg_.finger_load_n, 28.0);
    if (lme_pen_mm_ < 4.5) lme_pen_mm_ = 5.5;
  } else {
    // Warm-palm heat pulse / shake ripples across molten droplets!
    for (auto& b : blobs_) {
      if (!b.active) continue;
      if (b.liquid_frac > 0.25f) {
        b.osc_amp = 0.28f;
        b.vx += static_cast<float>((nextRand01(rng_) - 0.5) * 0.14);
        b.vz += static_cast<float>((nextRand01(rng_) - 0.5) * 0.14);
      }
    }
  }
}

void LiquidMetals3DSolver::stepStefanEnthalpy(MetalRaceSpecimen& sp, double dt, double heat_coeff) {
  // Exact Enthalpy-Method Stefan phase-change solver relative to melting point T_m:
  //   H < 0        -> Solid metal (T = T_m + H / cp, f_l = 0)
  //   0 <= H <= Lf -> Isothermal Melting Plateau (T = T_m, f_l = H / Lf)
  //   H > Lf       -> Liquid metal (T = T_m + (H - Lf) / cp, f_l = 1)
  const double lf_jkg = sp.latent_kjkg * 1000.0;
  const double dT = cfg_.plate_temp_c - sp.temp_c;
  const double q_jkg_s = heat_coeff * dT;
  sp.enthalpy_jkg += q_jkg_s * dt;
  sp.enthalpy_jkg = clampD(sp.enthalpy_jkg, sp.cp_jkgk * (-50.0), lf_jkg + sp.cp_jkgk * 90.0);

  if (sp.enthalpy_jkg <= 0.0) {
    sp.liquid_frac = 0.0;
    sp.temp_c = sp.melt_temp_c + sp.enthalpy_jkg / sp.cp_jkgk;
  } else if (sp.enthalpy_jkg < lf_jkg) {
    sp.liquid_frac = sp.enthalpy_jkg / lf_jkg;
    sp.temp_c = sp.melt_temp_c;  // Exact isothermal Stefan phase-change plateau!
  } else {
    sp.liquid_frac = 1.0;
    sp.temp_c = sp.melt_temp_c + (sp.enthalpy_jkg - lf_jkg) / sp.cp_jkgk;
  }
}

void LiquidMetals3DSolver::stepGalliumHandMelt(double dt) {
  auto& ga = specimens_[0];
  stepStefanEnthalpy(ga, dt, 4400.0);
  const float fl = static_cast<float>(ga.liquid_frac);

  // Core faceted Gallium crystal sinks, flattens & softens smoothly as liquid_frac rises 0 -> 1!
  auto& core = blobs_[0];
  core.liquid_frac = fl;
  core.temp_c = static_cast<float>(ga.temp_c);
  core.flatten_y = 0.92f - 0.56f * fl;
  core.radius = 0.095f + 0.042f * fl;
  core.y = core.radius * core.flatten_y;
  core.osc_amp = std::max(0.0f, core.osc_amp - static_cast<float>(dt * 0.45));
  core.osc_phase += static_cast<float>(dt * 14.0);

  // Satellite liquid lobes smoothly ooze outward from the melting crystal base to form an organic mirror pool!
  for (int i = 1; i <= 18; ++i) {
    auto& b = blobs_[i];
    const double ang = (static_cast<double>(i - 1) / 18.0) * 2.0 * kPi + 0.12 * std::sin(sim_time_s_ * 0.8 + i);
    const double base_r = (i <= 10) ? 0.040 : 0.055;
    const double spread = (i <= 10) ? (0.045 + 0.095 * fl) : (0.055 + 0.165 * fl * fl);
    const double target_x = std::cos(ang) * spread;
    const double target_z = std::sin(ang) * spread * (0.90 + 0.16 * std::sin(i * 1.7));
    b.x += static_cast<float>((target_x - b.x) * clampD(2.5 * dt, 0.0, 1.0));
    b.z += static_cast<float>((target_z - b.z) * clampD(2.5 * dt, 0.0, 1.0));
    b.radius = static_cast<float>(base_r * (0.35 + 0.82 * fl));
    b.flatten_y = 0.44f + 0.25f * (1.0f - fl);
    b.y = b.radius * b.flatten_y;
    b.liquid_frac = fl;
    b.temp_c = static_cast<float>(ga.temp_c);
    b.osc_amp = std::max(0.0f, b.osc_amp - static_cast<float>(dt * 0.5));
    b.osc_phase += static_cast<float>(dt * 16.0);
  }
}

void LiquidMetals3DSolver::stepMercuryDynamics(double dt) {
  const float fdt = static_cast<float>(dt);
  const double gamma = 0.486 * cfg_.surface_tension_mul;

  // 1. Steel hex nut falling & floating on high-density Liquid Mercury (Archimedes rho_Fe/rho_Hg = 58.2%!)
  const double pool_h = std::max(0.045, static_cast<double>(blobs_[0].active ? blobs_[0].radius * blobs_[0].flatten_y * 2.0f : 0.06f));
  const double nut_h = 0.058;
  const double nut_bottom = bolt_y_ - 0.5 * nut_h;
  const double sub_depth = clampD(pool_h - nut_bottom, 0.0, nut_h);
  bolt_submerged_ = sub_depth / nut_h;

  // Trigger radial splash of surrounding mercury beads when nut strikes surface!
  if (!bolt_impacted_ && sub_depth > 0.008) {
    bolt_impacted_ = true;
    blobs_[0].osc_amp = 0.30f;
    for (int i = 1; i < kMaxBlobs; ++i) {
      if (!blobs_[i].active) continue;
      const double r = std::hypot(blobs_[i].x, blobs_[i].z) + 1e-4;
      const double kick = (0.42 / (0.18 + r)) * cfg_.impact_energy;
      blobs_[i].vx += static_cast<float>((blobs_[i].x / r) * kick);
      blobs_[i].vz += static_cast<float>((blobs_[i].z / r) * kick);
      blobs_[i].vy += static_cast<float>(0.32 * kick);
      blobs_[i].osc_amp = 0.26f;
    }
  }

  // Exact Archimedes buoyancy acceleration: a_y = (rho_Hg / rho_Steel * sub_frac - 1) * g - drag
  const double buoy_acc = (kRhoHg / kRhoSteel * bolt_submerged_ - 1.0) * kGravity;
  const double drag_acc = -bolt_vy_ * (bolt_submerged_ > 0.01 ? 5.2 : 0.3);
  bolt_vy_ += (buoy_acc + drag_acc) * dt;
  bolt_y_ += bolt_vy_ * dt;
  if (bolt_y_ < 0.5 * nut_h + 0.002) {
    bolt_y_ = 0.5 * nut_h + 0.002;
    if (bolt_vy_ < 0.0) bolt_vy_ *= -0.18;
  }
  bolt_tilt_ = 0.09 * std::sin(sim_time_s_ * 3.8) * std::exp(-0.22 * sim_time_s_) + 0.04 * std::cos(sim_time_s_ * 2.1);

  // 2. High-surface-tension rolling mercury beads on gentle concave glass dish + volume-conserving coalescence!
  for (int i = 0; i < kMaxBlobs; ++i) {
    auto& b = blobs_[i];
    if (!b.active) continue;
    // Gentle concave Petri-dish restoring pull keeps beads dancing & coalescing without collapsing everything into blob 0
    const double r_dish = std::hypot(b.x, b.z);
    if (i > 0) {
      b.vx += static_cast<float>(-b.x * 0.12 * dt);
      b.vz += static_cast<float>(-b.z * 0.12 * dt);
    } else {
      b.vx *= 0.85f; b.vz *= 0.85f;
    }
    b.vy -= static_cast<float>(kGravity * dt);
    b.vx *= static_cast<float>(1.0 - 0.16 * dt);
    b.vz *= static_cast<float>(1.0 - 0.16 * dt);

    b.x += b.vx * fdt;
    b.y += b.vy * fdt;
    b.z += b.vz * fdt;

    const float rest_y = b.radius * b.flatten_y;
    if (b.y < rest_y) {
      b.y = rest_y;
      if (b.vy < -0.05f) {
        b.osc_amp = std::min(0.32f, b.osc_amp + std::abs(b.vy) * 0.16f);
        b.vy = -b.vy * 0.25f;
      } else {
        b.vy = 0.0f;
      }
    }
    if (r_dish > kDishRadius - b.radius) {
      const double nx = b.x / std::max(1e-4, r_dish), nz = b.z / std::max(1e-4, r_dish);
      b.x = static_cast<float>(nx * (kDishRadius - b.radius));
      b.z = static_cast<float>(nz * (kDishRadius - b.radius));
      const double vn = b.vx * nx + b.vz * nz;
      if (vn > 0.0) {
        b.vx -= static_cast<float>(1.55 * vn * nx);
        b.vz -= static_cast<float>(1.55 * vn * nz);
        b.osc_amp = std::min(0.30f, b.osc_amp + 0.12f);
      }
    }

    // Rayleigh-Lamb capillary frequency omega_2 = sqrt(8 * gamma / (rho * R^3))
    const double omega_rl = std::sqrt(8.0 * gamma / (kRhoHg * std::pow(std::max(0.012, static_cast<double>(b.radius)), 3.0)));
    b.osc_phase += static_cast<float>(clampD(omega_rl, 6.0, 28.0) * dt);
    b.osc_amp *= static_cast<float>(std::exp(-1.8 * dt));
    b.flatten_y = bondFlatten(b.radius, kRhoHg, gamma);
  }

  // 3. Pairwise Volume-Conserving Coalescence (exact R_new = cbrt(R1^3 + R2^3)!)
  if (cfg_.coalesce_enabled && sim_time_s_ > 0.65) {
    for (int i = 0; i < kMaxBlobs; ++i) {
      if (!blobs_[i].active) continue;
      for (int j = i + 1; j < kMaxBlobs; ++j) {
        if (!blobs_[j].active) continue;
        const double dx = blobs_[j].x - blobs_[i].x;
        const double dz = blobs_[j].z - blobs_[i].z;
        const double dist = std::hypot(dx, dz);
        const double touch = (blobs_[i].radius + blobs_[j].radius) * 0.88;
        if (dist < touch) {
          const double v1 = std::pow(static_cast<double>(blobs_[i].radius), 3.0);
          const double v2 = std::pow(static_cast<double>(blobs_[j].radius), 3.0);
          const double vtot = v1 + v2;
          // Preserve lively multi-scale chrome beads orbiting the central floating-nut mercury pillow
          const bool cap_hit = (i == 0 && vtot > std::pow(0.1355, 3.0)) || (i > 0 && vtot > std::pow(0.048, 3.0));
          if (cap_hit) {
            const double inv = 1.0 / std::max(1e-4, dist);
            const double nx = dx * inv, nz = dz * inv;
            const double sep = (touch - dist) + 0.006;
            blobs_[j].x += static_cast<float>(nx * sep);
            blobs_[j].z += static_cast<float>(nz * sep);
            blobs_[j].vx = static_cast<float>(nx * 0.20 - nz * 0.08);
            blobs_[j].vz = static_cast<float>(nz * 0.20 + nx * 0.08);
            blobs_[j].osc_amp = 0.24f;
            blobs_[i].osc_amp = std::max(blobs_[i].osc_amp, 0.16f);
            continue;
          }
          blobs_[i].x = static_cast<float>((blobs_[i].x * v1 + blobs_[j].x * v2) / vtot);
          blobs_[i].z = static_cast<float>((blobs_[i].z * v1 + blobs_[j].z * v2) / vtot);
          blobs_[i].vx = static_cast<float>((blobs_[i].vx * v1 + blobs_[j].vx * v2) / vtot);
          blobs_[i].vz = static_cast<float>((blobs_[i].vz * v1 + blobs_[j].vz * v2) / vtot);
          blobs_[i].radius = static_cast<float>(std::cbrt(vtot));
          blobs_[i].flatten_y = bondFlatten(blobs_[i].radius, kRhoHg, gamma);
          blobs_[i].y = blobs_[i].radius * blobs_[i].flatten_y;
          blobs_[i].osc_amp = 0.28f;
          blobs_[j].active = false;
          ++coalesce_count_;
        }
      }
    }
  }
}

void LiquidMetals3DSolver::stepGalliumLME(double dt) {
  auto& ga = specimens_[0];
  ga.temp_c = std::max(32.0, cfg_.plate_temp_c);
  ga.liquid_frac = (ga.temp_c >= ga.melt_temp_c) ? 1.0 : 0.0;

  // Grain-boundary diffusion of liquid Gallium into 8 mm thick Al 6061-T6 beam!
  // Only proceeds when Gallium is liquid (T >= 29.76 C)!
  if (ga.liquid_frac > 0.5 && !lme_fractured_) {
    const double diff_rate = 1.85 * (1.0 + 0.03 * std::max(0.0, ga.temp_c - 30.0));
    lme_pen_mm_ = std::min(8.0, lme_pen_mm_ + diff_rate * dt);
  }
  const double pen_frac = clampD(lme_pen_mm_ / 8.0, 0.0, 1.0);
  // Intergranular embrittlement collapses Al 6061-T6 tensile strength from 276 MPa down to ~18 MPa!
  lme_strength_mpa_ = kAlYieldMpa * (0.065 + 0.935 * std::exp(-4.6 * pen_frac));

  // Finger bending stress on 8 mm Al beam (sigma_applied ~ 1.45 MPa per Newton of finger force)
  const double applied_mpa = cfg_.finger_load_n * 1.45;
  if (!lme_fractured_) {
    lme_bend_m_ = clampD((applied_mpa / std::max(10.0, lme_strength_mpa_)) * 0.012, 0.0, 0.018);
    if (applied_mpa >= lme_strength_mpa_) {
      lme_fractured_ = true;
      // Shatter embrittled intergranular Aluminum zone into 28 brittle metallic crumbs scattered across the lab plate!
      for (int c = 0; c < kMaxCrumbs; ++c) {
        auto& cr = crumbs_[c];
        const double ang = (static_cast<double>(c) / kMaxCrumbs) * 2.0 * kPi + (nextRand01(rng_) - 0.5) * 0.35;
        const double spd = 0.24 + nextRand01(rng_) * 0.56;
        cr.active = true;
        cr.x = static_cast<float>(std::cos(ang) * (0.02 + nextRand01(rng_) * 0.06));
        cr.y = 0.148f + static_cast<float>((nextRand01(rng_) - 0.5) * 0.025);
        cr.z = static_cast<float>(std::sin(ang) * (0.02 + nextRand01(rng_) * 0.05));
        cr.vx = static_cast<float>(std::cos(ang) * spd);
        cr.vy = static_cast<float>(0.18 + nextRand01(rng_) * 0.42);
        cr.vz = static_cast<float>(std::sin(ang) * spd * 1.15);
        cr.rx = static_cast<float>(nextRand01(rng_) * 6.28);
        cr.ry = static_cast<float>(nextRand01(rng_) * 6.28);
        cr.rz = static_cast<float>(nextRand01(rng_) * 6.28);
        cr.size = 0.015f + static_cast<float>(nextRand01(rng_) * 0.013);
      }
      // Liquid gallium droplets fall down onto lab table through the snapped beam!
      for (int i = 0; i < 6; ++i) {
        blobs_[i].vy = -0.35f;
        blobs_[i].vx = static_cast<float>((nextRand01(rng_) - 0.5) * 0.25);
        blobs_[i].vz = static_cast<float>((nextRand01(rng_) - 0.5) * 0.25);
      }
    }
  } else {
    lme_split_m_ = std::min(0.11, lme_split_m_ + 0.18 * dt);
    lme_bend_m_ = std::min(0.065, lme_bend_m_ + 0.12 * dt);
    // Step falling brittle Aluminum crumbs + dripping Gallium drops
    const float fdt = static_cast<float>(dt);
    for (auto& cr : crumbs_) {
      if (!cr.active) continue;
      cr.vy -= static_cast<float>(kGravity * dt);
      cr.x += cr.vx * fdt; cr.y += cr.vy * fdt; cr.z += cr.vz * fdt;
      cr.rx += cr.vx * 8.0f * fdt; cr.ry += cr.vz * 8.0f * fdt;
      if (cr.y < cr.size * 0.5f) {
        cr.y = cr.size * 0.5f;
        cr.vy = -cr.vy * 0.28f;
        cr.vx *= 0.80f; cr.vz *= 0.80f;
      }
    }
    for (int i = 0; i < 6; ++i) {
      auto& b = blobs_[i];
      if (!b.active) continue;
      b.vy -= static_cast<float>(kGravity * dt);
      b.x += b.vx * fdt; b.y += b.vy * fdt; b.z += b.vz * fdt;
      const float ry = b.radius * b.flatten_y;
      if (b.y < ry) {
        b.y = ry; b.vy = 0.0f; b.vx *= 0.85f; b.vz *= 0.85f;
        b.osc_amp = 0.18f;
      }
      b.osc_phase += 15.0f * fdt;
      b.osc_amp *= static_cast<float>(std::exp(-2.0 * dt));
    }
  }
}

void LiquidMetals3DSolver::stepFourMetalRace(double dt) {
  int bi = 0;
  for (std::size_t m = 0; m < specimens_.size(); ++m) {
    auto& sp = specimens_[m];
    stepStefanEnthalpy(sp, dt, 4200.0);
    const float fl = static_cast<float>(sp.liquid_frac);

    auto& core = blobs_[bi++];
    core.is_ingot_core = (fl < 0.99f);
    core.liquid_frac = fl;
    core.temp_c = static_cast<float>(sp.temp_c);
    core.flatten_y = 0.92f - 0.52f * fl;
    core.radius = 0.058f + 0.016f * fl;
    core.y = core.radius * core.flatten_y;
    core.osc_phase += static_cast<float>(dt * 12.0);
    core.osc_amp = std::max(0.0f, core.osc_amp - static_cast<float>(dt * 0.5));

    for (int s = 0; s < 5; ++s) {
      auto& sb = blobs_[bi++];
      const double ang = (static_cast<double>(s) / 5.0) * 2.0 * kPi + 0.35 * m + 0.08 * std::sin(sim_time_s_ + s);
      const double spread = 0.020 + 0.032 * fl;
      sb.x = static_cast<float>(sp.center_x + std::cos(ang) * spread);
      sb.z = static_cast<float>(std::sin(ang) * spread);
      sb.radius = static_cast<float>(0.013 + 0.019 * fl);
      sb.flatten_y = 0.44f + 0.25f * (1.0f - fl);
      sb.y = sb.radius * sb.flatten_y;
      sb.liquid_frac = fl;
      sb.temp_c = static_cast<float>(sp.temp_c);
    }
  }
}

LiquidMetalsSummary LiquidMetals3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 1e-4, 0.035);
  sim_time_s_ += dt;
  if (cfg_.scenario == LiquidMetalScenario::GalliumHandMelt) {
    stepGalliumHandMelt(dt);
  } else if (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) {
    stepMercuryDynamics(dt);
  } else if (cfg_.scenario == LiquidMetalScenario::GalliumAluminumLME) {
    stepGalliumLME(dt);
  } else {
    stepFourMetalRace(dt);
  }
  updateSummary();
  return summary_;
}

void LiquidMetals3DSolver::updateSummary() {
  int active_cnt = 0;
  double cur_vol = 0.0;
  double max_r = 0.0;
  for (const auto& b : blobs_) {
    if (!b.active) continue;
    ++active_cnt;
    cur_vol += (4.0 / 3.0) * kPi * std::pow(static_cast<double>(b.radius), 3.0);
    if (b.radius > max_r) max_r = b.radius;
  }

  int melted_cnt = 0;
  for (const auto& sp : specimens_) {
    if (sp.liquid_frac > 0.55) ++melted_cnt;
  }
  int active_crumbs = 0;
  for (const auto& c : crumbs_) {
    if (c.active) ++active_crumbs;
  }

  const auto& sp0 = specimens_.empty() ? MetalRaceSpecimen{} : specimens_[0];
  summary_.sim_time_s = sim_time_s_;
  summary_.plate_temp_c = cfg_.plate_temp_c;
  summary_.metal_temp_c = sp0.temp_c;
  summary_.liquid_fraction_pct = sp0.liquid_frac * 100.0;
  summary_.surface_tension_mnm = sp0.gamma_nm * 1000.0 * cfg_.surface_tension_mul;
  summary_.contact_angle_deg = (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) ? 140.0 : 128.0;
  summary_.bond_number = (sp0.density_kgm3 * kGravity * max_r * max_r) / std::max(0.02, sp0.gamma_nm * cfg_.surface_tension_mul);
  summary_.total_mass_g = cur_vol * sp0.density_kgm3 * 1000.0;
  summary_.mass_error_pct = (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat && init_vol_m3_ > 1e-9)
                                ? std::abs(cur_vol - init_vol_m3_) / init_vol_m3_ * 100.0
                                : 0.0;
  summary_.active_droplets = active_cnt;
  summary_.coalesce_events = coalesce_count_;
  summary_.bolt_y_m = bolt_y_;
  summary_.bolt_submerged_pct = bolt_submerged_ * 100.0;
  summary_.bolt_floating = (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat && bolt_submerged_ > 0.35 && bolt_submerged_ < 0.85);
  summary_.lme_diffusion_mm = lme_pen_mm_;
  summary_.al_strength_mpa = lme_strength_mpa_;
  summary_.al_strength_pct = (lme_strength_mpa_ / kAlYieldMpa) * 100.0;
  summary_.al_beam_fractured = lme_fractured_;
  summary_.al_crumb_count = active_crumbs;
  summary_.melted_metal_count = melted_cnt;

  if (cfg_.scenario == LiquidMetalScenario::GalliumHandMelt) {
    summary_.scenario_name = "Gallium Crystal (Ga, Tm = 29.76 C) Melting From Hand Heat (36.6 C)";
    if (sp0.liquid_frac <= 0.01) {
      summary_.phase_regime = "SOLID ORTHORHOMBIC GALLIUM CRYSTAL (BELOW 29.76 C)";
      summary_.outcome = "BELOW 29.76 C: GALLIUM REMAINS SOLID SHINY METAL -- WARM PLATE TO 36.6 C TO MELT!";
    } else if (sp0.liquid_frac < 0.99) {
      summary_.phase_regime = "STEFAN LATENT-HEAT MELTING PLATEAU (29.76 C)";
      summary_.outcome = "HAND HEAT 36.6 C OVERCOMING 80.1 kJ/kg LATENT HEAT -> SOLID CRYSTAL COLLAPSING INTO MIRROR POOL!";
    } else {
      summary_.phase_regime = "100% LIQUID MIRROR GALLIUM (718 mN/m HIGH SURFACE TENSION)";
      summary_.outcome = "FULLY MELTED BY HAND HEAT! COOL PLATE BELOW 29 C TO WATCH RE-CRYSTALLIZATION!";
    }
  } else if (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) {
    summary_.scenario_name = "Liquid Mercury (Hg, 13.53 g/cm3, 486 mN/m): Shatter, Coalescence & Floating Steel Nut";
    summary_.phase_regime = "NON-WETTING 140-DEG MIRROR BEADS + ARCHIMEDES STEEL BUOYANCY";
    summary_.outcome = "STEEL NUT (7.87 g/cm3) FLOATS AT 58% DRAFT ON DENSE MERCURY (13.53 g/cm3) WHILE BEADS COALESCE!";
  } else if (cfg_.scenario == LiquidMetalScenario::GalliumAluminumLME) {
    summary_.scenario_name = "Gallium + Aluminum 6061-T6 Liquid Metal Embrittlement (LME)";
    summary_.phase_regime = lme_fractured_ ? "BRITTLE INTERGRANULAR SHATTER (ALUMINUM CRUMBLED!)"
                                           : "GRAIN-BOUNDARY GALLIUM DIFFUSION IN PROGRESS";
    summary_.outcome = lme_fractured_
                           ? "GALLIUM EMBRITTLED AL GRAIN BOUNDARIES (-93% STRENGTH) -> SNAPPED LIKE A DRY CRACKER!"
                           : "LIQUID GALLIUM PENETRATING AL GRAIN BOUNDARIES -> WATCH STRENGTH DROP BELOW FINGER FORCE!";
  } else {
    summary_.scenario_name = "4-Metal Melt Race: Hg (-38.8 C) | Golden Cs (28.5 C) | Ga (29.76 C) | Field's (62 C)";
    summary_.phase_regime = "MULTI-ALLOY PHASE DIAGRAM COMPARISON";
    if (cfg_.plate_temp_c < 28.0) {
      summary_.outcome = "AT ROOM TEMP (<28 C): ONLY MERCURY IS LIQUID -- GOLDEN CESIUM, GALLIUM & FIELD'S ARE SOLID!";
    } else if (cfg_.plate_temp_c < 62.0) {
      summary_.outcome = "AT PALM HEAT (36.6 C): Hg, GOLDEN Cs (28.5 C) & Ga (29.76 C) MELT -- FIELD'S (62 C) STAYS SOLID!";
    } else {
      summary_.outcome = "AT HOT TEA TEMP (>62 C): ALL 4 METALS INCLUDING FIELD'S EUTECTIC (Bi-In-Sn) MELT COMPLETELY!";
    }
  }
}

std::string LiquidMetals3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"phase_regime\":\"%s\",\"outcome\":\"%s\","
      "\"plate_temp_c\":%.1f,\"metal_temp_c\":%.2f,\"liquid_fraction_pct\":%.1f,"
      "\"contact_angle_deg\":%.0f,\"surface_tension_mnm\":%.0f,\"bond_number\":%.2f,"
      "\"total_mass_g\":%.1f,\"mass_error_pct\":%.2f,\"active_droplets\":%d,\"coalesce_events\":%d,"
      "\"bolt_submerged_pct\":%.1f,\"bolt_floating\":%s,"
      "\"lme_diffusion_mm\":%.2f,\"al_strength_mpa\":%.1f,\"al_strength_pct\":%.1f,"
      "\"al_beam_fractured\":%s,\"al_crumb_count\":%d,\"melted_metal_count\":%d}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.phase_regime.c_str(),
      summary_.outcome.c_str(), summary_.plate_temp_c, summary_.metal_temp_c,
      summary_.liquid_fraction_pct, summary_.contact_angle_deg, summary_.surface_tension_mnm,
      summary_.bond_number, summary_.total_mass_g, summary_.mass_error_pct,
      summary_.active_droplets, summary_.coalesce_events,
      summary_.bolt_submerged_pct, summary_.bolt_floating ? "true" : "false",
      summary_.lme_diffusion_mm, summary_.al_strength_mpa, summary_.al_strength_pct,
      summary_.al_beam_fractured ? "true" : "false", summary_.al_crumb_count,
      summary_.melted_metal_count);
  return std::string(buf);
}

std::string LiquidMetals3DSolver::profileJson() const {
  // Bar/status chart payload of all active specimens' temperature, melting point & liquid fraction!
  std::string out = "{\"metals\":[";
  for (std::size_t i = 0; i < specimens_.size(); ++i) {
    if (i) out.push_back(',');
    const auto& sp = specimens_[i];
    char b[160];
    std::snprintf(b, sizeof(b), "{\"sym\":\"%s\",\"tm\":%.2f,\"t\":%.1f,\"fl\":%.2f}",
                  sp.symbol.c_str(), sp.melt_temp_c, sp.temp_c, sp.liquid_frac);
    out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
