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
  if (name == "oxide_film_trail" || name == "film" || name == "trail") return LiquidMetalScenario::OxideFilmTrail;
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
  film_thick_.assign(static_cast<std::size_t>(kFilmN * kFilmN), 0.0f);
  film_crease_.assign(static_cast<std::size_t>(kFilmN * kFilmN), 0.0f);
  film_fresh_.assign(static_cast<std::size_t>(kFilmN * kFilmN), 0.0f);
  film_rgba_.assign(static_cast<std::size_t>(kFilmN * kFilmN * 4), 0u);
  smear_boost_ = 0.0;

  if (cfg_.scenario == LiquidMetalScenario::GalliumHandMelt) {
    initGalliumHandMelt();
  } else if (cfg_.scenario == LiquidMetalScenario::MercuryShatterFloat) {
    initMercuryShatterFloat();
  } else if (cfg_.scenario == LiquidMetalScenario::GalliumAluminumLME) {
    initGalliumAluminumLME();
  } else if (cfg_.scenario == LiquidMetalScenario::FourMetalMeltRace) {
    initFourMetalRace();
  } else {
    initOxideFilmTrail();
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
  cfg_.oxide_skin_enabled = cfg.oxide_skin_enabled;
}

double LiquidMetals3DSolver::palmSurfaceY(double x, double z) const noexcept {
  // Exact cupped palmar valley matching sdOpenHand(p) v2 in kLiquidMetalFS!
  const double dx = x + 0.005;
  const double dz = z - 0.002;
  const double r2 = std::min(0.019, dx * dx + dz * dz);
  const double cup_y = 0.212 - std::sqrt(std::max(0.005, 0.170 * 0.170 - r2));
  return clampD(cup_y, 0.042, 0.064);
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

void LiquidMetals3DSolver::initOxideFilmTrail() {
  // Side-by-side comparison right on a sculpted 36.6 C warm human palm:
  //   - Specimen 0: Gallium (Ga, Tm = 29.76 C) forms instant ~2.4 nm Ga2O3 oxide skin in air -> sticky metallic grey film trail!
  //   - Specimen 1: Mercury (Hg, Tm = -38.83 C) forms NO adhesive oxide skin -> rolls cleanly leaving ZERO stain on skin!
  MetalRaceSpecimen ga{};
  ga.symbol = "Ga";
  ga.name = "Gallium (Ga2O3 Oxide Skin)";
  ga.melt_temp_c = 29.76;
  ga.density_kgm3 = 5910.0;
  ga.gamma_nm = 0.718;
  ga.latent_kjkg = 80.1;
  ga.cp_jkgk = 371.0;
  ga.temp_c = std::max(34.0, cfg_.plate_temp_c);
  ga.liquid_frac = (ga.temp_c >= ga.melt_temp_c) ? 1.0 : 0.0;
  ga.enthalpy_jkg = (ga.liquid_frac > 0.5)
                        ? (ga.cp_jkgk * (ga.temp_c - ga.melt_temp_c) + ga.latent_kjkg * 1000.0)
                        : (ga.cp_jkgk * (ga.temp_c - ga.melt_temp_c));
  ga.tint = LiquidMetalTint::GalliumBlue;
  specimens_.push_back(ga);

  MetalRaceSpecimen hg{};
  hg.symbol = "Hg";
  hg.name = "Mercury (Zero Oxide Film)";
  hg.melt_temp_c = -38.83;
  hg.density_kgm3 = kRhoHg;
  hg.gamma_nm = 0.486;
  hg.latent_kjkg = 11.4;
  hg.cp_jkgk = 139.0;
  hg.temp_c = cfg_.plate_temp_c;
  hg.liquid_frac = 1.0;
  hg.enthalpy_jkg = hg.cp_jkgk * (hg.temp_c - hg.melt_temp_c) + hg.latent_kjkg * 1000.0;
  hg.tint = LiquidMetalTint::MercuryChrome;
  specimens_.push_back(hg);

  // Blobs 0..5: Heavy organic mirror Gallium puddle nestled in the deep cupped palm valley + oxide-pinned trailing lobes!
  const double gx0 = -0.055, gz0 = +0.016;
  const double gy0 = palmSurfaceY(gx0, gz0);
  for (int i = 0; i < 6; ++i) {
    auto& b = blobs_[i];
    b.active = true;
    b.is_ingot_core = (i == 0 && ga.liquid_frac < 0.95);
    b.x = static_cast<float>(gx0 - i * 0.007);
    b.z = static_cast<float>(gz0);
    b.radius = (i == 0) ? 0.044f : static_cast<float>(0.032 - 0.0038 * i);
    b.flatten_y = cfg_.oxide_skin_enabled ? 0.30f : 0.72f;
    b.y = static_cast<float>(gy0 + b.radius * b.flatten_y * 0.50);
    b.liquid_frac = static_cast<float>(ga.liquid_frac);
    b.temp_c = static_cast<float>(ga.temp_c);
    b.tint = LiquidMetalTint::GalliumBlue;
  }

  // Blob 6: Clean chrome Mercury reference bead rolling parallel on the outer hypothenar palm pad (ZERO smear trail!)
  {
    auto& b = blobs_[6];
    const double hx = -0.055, hz = -0.060;
    b.active = true;
    b.x = static_cast<float>(hx);
    b.z = static_cast<float>(hz);
    b.radius = 0.021f;
    b.flatten_y = 0.78f;
    b.y = static_cast<float>(palmSurfaceY(hx, hz) + b.radius * b.flatten_y * 0.52);
    b.liquid_frac = 1.0f;
    b.temp_c = static_cast<float>(hg.temp_c);
    b.tint = LiquidMetalTint::MercuryChrome;
  }

  // Blobs 7..9: Tiny detached shimmering gallium micro-beads stranded along the sticky smeared palm trail (vanish in HCl!)
  for (int k = 0; k < 3; ++k) {
    auto& sb = blobs_[7 + k];
    const double sx = -0.035 + 0.055 * k;
    const double sz = +0.025 + ((k == 1) ? 0.022 : -0.010);
    sb.active = cfg_.oxide_skin_enabled;
    sb.x = static_cast<float>(sx);
    sb.z = static_cast<float>(sz);
    sb.radius = static_cast<float>(0.0085 + 0.0025 * (k % 2));
    sb.flatten_y = 0.44f;
    sb.y = static_cast<float>(palmSurfaceY(sx, sz) + sb.radius * sb.flatten_y * 0.45);
    sb.liquid_frac = static_cast<float>(ga.liquid_frac);
    sb.temp_c = static_cast<float>(ga.temp_c);
    sb.tint = LiquidMetalTint::GalliumBlue;
  }
}

void LiquidMetals3DSolver::depositFilmStamp(double wx, double wz, double rad, double intensity) {
  const double inv_dx = static_cast<double>(kFilmN - 1) / (kFilmMaxX - kFilmMinX);
  const double inv_dz = static_cast<double>(kFilmN - 1) / (kFilmMaxZ - kFilmMinZ);
  const int ix0 = std::max(0, static_cast<int>(std::floor((wx - rad - kFilmMinX) * inv_dx)));
  const int ix1 = std::min(kFilmN - 1, static_cast<int>(std::ceil((wx + rad - kFilmMinX) * inv_dx)));
  const int iz0 = std::max(0, static_cast<int>(std::floor((wz - rad - kFilmMinZ) * inv_dz)));
  const int iz1 = std::min(kFilmN - 1, static_cast<int>(std::ceil((wz + rad - kFilmMinZ) * inv_dz)));
  const double inv_r2 = 1.0 / std::max(1e-6, rad * rad);

  for (int iz = iz0; iz <= iz1; ++iz) {
    const double pz = kFilmMinZ + (static_cast<double>(iz) / (kFilmN - 1)) * (kFilmMaxZ - kFilmMinZ);
    for (int ix = ix0; ix <= ix1; ++ix) {
      const double px = kFilmMinX + (static_cast<double>(ix) / (kFilmN - 1)) * (kFilmMaxX - kFilmMinX);
      const double d2 = (px - wx) * (px - wx) + (pz - wz) * (pz - wz);
      if (d2 >= rad * rad) continue;
      // Soft core + slightly heightened pinned coffee-ring oxide edge where Ga2O3 skin ruptures!
      const double u = std::sqrt(d2 * inv_r2);
      const double prof = (1.0 - u * u) * (0.78 + 0.38 * std::exp(-std::pow((u - 0.68) / 0.22, 2.0)));
      const std::size_t idx = static_cast<std::size_t>(iz * kFilmN + ix);
      const float add = static_cast<float>(intensity * prof);
      film_thick_[idx] = clampF(film_thick_[idx] + add * (1.0f - 0.55f * film_thick_[idx]), 0.0f, 1.0f);
      film_crease_[idx] = clampF(film_crease_[idx] + add * 1.15f * (1.0f - 0.45f * film_crease_[idx]), 0.0f, 1.0f);
      film_fresh_[idx] = clampF(film_fresh_[idx] + add * 1.45f, 0.0f, 1.0f);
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
  } else if (cfg_.scenario == LiquidMetalScenario::OxideFilmTrail) {
    // Vigorous palm tilt & rub sweep -> stretches fresh silvery-grey Ga2O3 oxide smear across the palm!
    smear_boost_ = 1.65 * cfg_.impact_energy;
    blobs_[0].osc_amp = 0.28f;
    blobs_[6].osc_amp = 0.26f;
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

void LiquidMetals3DSolver::stepOxideFilmTrail(double dt) {
  auto& ga = specimens_[0];
  auto& hg = specimens_[1];
  stepStefanEnthalpy(ga, dt, 4400.0);
  hg.temp_c = cfg_.plate_temp_c;
  hg.liquid_frac = 1.0;

  smear_boost_ = std::max(0.0, smear_boost_ - 0.75 * dt);
  const float fl = static_cast<float>(ga.liquid_frac);
  const bool sticky_oxide = cfg_.oxide_skin_enabled && (fl > 0.35f);

  // Smooth organic palm-rocking figure-8 sweep across the cupped warm palm hollow!
  const double rate = (0.72 + 0.55 * smear_boost_) * (0.65 + 0.35 * cfg_.impact_energy);
  const double ph = sim_time_s_ * rate;
  const double prev_gx = blobs_[0].x;
  const double prev_gz = blobs_[0].z;

  // Target path of heavy organic liquid Gallium puddle across the deep cupped palmar valley & finger-base pad!
  if (fl > 0.25f) {
    const double tgt_gx = -0.002 + 0.092 * std::sin(ph * 1.10 - 0.45);
    const double tgt_gz = +0.018 + 0.042 * std::sin(ph * 2.20) * 0.85 + 0.012 * std::cos(ph * 0.80);
    const double follow = sticky_oxide ? 3.2 : 6.2;  // Oxide skin adds sticky drag vs effortless HCl rolling!
    blobs_[0].x += static_cast<float>((tgt_gx - blobs_[0].x) * clampD(follow * dt, 0.0, 1.0));
    blobs_[0].z += static_cast<float>((tgt_gz - blobs_[0].z) * clampD(follow * dt, 0.0, 1.0));
  }
  const double vx = (blobs_[0].x - prev_gx) / std::max(1e-4, dt);
  const double vz = (blobs_[0].z - prev_gz) / std::max(1e-4, dt);
  const double spd = std::hypot(vx, vz);

  blobs_[0].is_ingot_core = (fl < 0.95f);
  blobs_[0].liquid_frac = fl;
  blobs_[0].temp_c = static_cast<float>(ga.temp_c);
  blobs_[0].radius = sticky_oxide ? 0.044f : 0.036f;
  // In air: heavy kidney-bean pool nestled in cupped palm; in HCl: snaps into tight chrome sphere!
  const float target_fy = (fl < 0.5f) ? 0.90f : (sticky_oxide ? 0.30f : 0.74f);
  blobs_[0].flatten_y += (target_fy - blobs_[0].flatten_y) * static_cast<float>(clampD(7.0 * dt, 0.0, 1.0));
  blobs_[0].y = static_cast<float>(palmSurfaceY(blobs_[0].x, blobs_[0].z) + blobs_[0].radius * blobs_[0].flatten_y * 0.50);
  blobs_[0].osc_phase += static_cast<float>(dt * 15.0);
  blobs_[0].osc_amp = std::max(0.0f, blobs_[0].osc_amp - static_cast<float>(dt * 0.7));

  // Organic amoeba/kidney-bean puddle lobes + oxide-pinned trailing tail (snaps cleanly into sphere under HCl!)
  for (int i = 1; i <= 5; ++i) {
    auto& tb = blobs_[i];
    const auto& lead = blobs_[i - 1];
    const double lag = sticky_oxide ? clampD(7.0 * dt, 0.0, 1.0) : clampD(22.0 * dt, 0.0, 1.0);
    const double back_x = sticky_oxide ? (-vx * 0.048 * (0.55 + 0.16 * i)) : 0.0;
    const double back_z = sticky_oxide ? (-vz * 0.048 * (0.55 + 0.16 * i) + 0.008 * std::sin(i * 1.9 + sim_time_s_)) : 0.0;
    tb.x += static_cast<float>((lead.x + back_x - tb.x) * lag);
    tb.z += static_cast<float>((lead.z + back_z - tb.z) * lag);
    const float tr = sticky_oxide ? static_cast<float>((0.033 - 0.0040 * i) * fl) : static_cast<float>(0.011 * fl);
    tb.radius += (tr - tb.radius) * static_cast<float>(clampD(9.0 * dt, 0.0, 1.0));
    tb.flatten_y = sticky_oxide ? 0.27f : 0.74f;
    tb.y = static_cast<float>(palmSurfaceY(tb.x, tb.z) + tb.radius * tb.flatten_y * 0.46);
    tb.liquid_frac = fl;
    tb.temp_c = static_cast<float>(ga.temp_c);
  }

  // Reference bare Mercury bead (Blob 6) rolling cleanly along outer palm pad: crisp 140-deg chrome bead, ZERO film!
  {
    auto& mb = blobs_[6];
    const double tgt_hx = -0.020 + 0.062 * std::sin(ph * 1.10 - 0.30);
    const double tgt_hz = -0.060 + 0.009 * std::cos(ph * 1.75);
    mb.x += static_cast<float>((tgt_hx - mb.x) * clampD(6.5 * dt, 0.0, 1.0));
    mb.z += static_cast<float>((tgt_hz - mb.z) * clampD(6.5 * dt, 0.0, 1.0));
    mb.radius = 0.021f;
    mb.flatten_y = 0.78f;
    mb.y = static_cast<float>(palmSurfaceY(mb.x, mb.z) + mb.radius * mb.flatten_y * 0.50);
    mb.osc_phase += static_cast<float>(dt * 18.0);
    mb.osc_amp = std::max(0.0f, mb.osc_amp - static_cast<float>(dt * 0.8));
  }

  // Tiny detached micro-droplets stuck inside the smeared Ga2O3 trail (instantly coalesce back in HCl!)
  for (int k = 0; k < 3; ++k) {
    auto& sb = blobs_[7 + k];
    sb.active = sticky_oxide;
    if (sticky_oxide) {
      sb.y = static_cast<float>(palmSurfaceY(sb.x, sb.z) + sb.radius * sb.flatten_y * 0.42);
      sb.liquid_frac = fl;
    }
  }

  // Deposit irregular torn silvery-foil Ga2O3 oxide film along rolling Gallium path in Air (or dissolve cleanly in HCl!)
  if (sticky_oxide) {
    const double dep = clampD((0.48 + 7.2 * spd) * dt * (1.0 + 0.5 * smear_boost_), 0.0, 0.62);
    depositFilmStamp(blobs_[0].x, blobs_[0].z, blobs_[0].radius * 1.10, dep);
    depositFilmStamp(blobs_[2].x, blobs_[2].z, blobs_[2].radius * 1.22, dep * 0.85);
    depositFilmStamp(blobs_[4].x, blobs_[4].z, blobs_[4].radius * 1.32, dep * 0.68);
  }

  // Update fresh sheen oxidation decay & HCl acid stripping + pack GPU RGBA8 texture
  const float fresh_decay = static_cast<float>(std::exp(-0.38 * dt));
  const float hcl_strip = cfg_.oxide_skin_enabled ? 1.0f : static_cast<float>(std::exp(-2.2 * dt));
  const std::size_t n2 = static_cast<std::size_t>(kFilmN * kFilmN);
  for (std::size_t i = 0; i < n2; ++i) {
    film_fresh_[i] *= fresh_decay;
    if (!cfg_.oxide_skin_enabled) {
      film_thick_[i] *= hcl_strip;
      film_crease_[i] *= static_cast<float>(std::exp(-1.5 * dt));
      film_fresh_[i] *= hcl_strip;
    }
    const std::size_t o = i * 4u;
    film_rgba_[o + 0u] = static_cast<std::uint8_t>(clampF(film_thick_[i], 0.0f, 1.0f) * 255.0f);
    film_rgba_[o + 1u] = static_cast<std::uint8_t>(clampF(film_crease_[i], 0.0f, 1.0f) * 255.0f);
    film_rgba_[o + 2u] = static_cast<std::uint8_t>(clampF(film_fresh_[i], 0.0f, 1.0f) * 255.0f);
    film_rgba_[o + 3u] = 255u;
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
  } else if (cfg_.scenario == LiquidMetalScenario::FourMetalMeltRace) {
    stepFourMetalRace(dt);
  } else {
    stepOxideFilmTrail(dt);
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

  // Quantify persistent Ga2O3 oxide smear thickness & stained palm area (Scenario 4)
  double max_film = 0.0;
  int stained_cells = 0;
  for (float f : film_thick_) {
    if (f > max_film) max_film = f;
    if (f > 0.08f) ++stained_cells;
  }
  // Map macro studio palm scale (~2.6x life-size) back to realistic human palm cm2!
  const double cell_cm2 = ((kFilmMaxX - kFilmMinX) * (kFilmMaxZ - kFilmMinZ) / (kFilmN * kFilmN)) * (10000.0 / (2.6 * 2.6));
  summary_.oxide_film_nm = max_film * 32.0;  // 0..32 nm multi-layer Ga2O3 + micro-Ga smear coating
  summary_.stained_area_cm2 = static_cast<double>(stained_cells) * cell_cm2;
  summary_.hg_trail_nm = 0.0;
  if (cfg_.scenario == LiquidMetalScenario::OxideFilmTrail) {
    const bool sticky = cfg_.oxide_skin_enabled && sp0.liquid_frac > 0.35;
    summary_.receding_angle_deg = sticky ? 38.0 : 152.0;
    summary_.oxide_yield_nm = sticky ? 0.50 : 0.00;
    summary_.contact_angle_deg = sticky ? 52.0 : 152.0;
  } else {
    summary_.receding_angle_deg = summary_.contact_angle_deg;
    summary_.oxide_yield_nm = 0.0;
  }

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
  } else if (cfg_.scenario == LiquidMetalScenario::FourMetalMeltRace) {
    summary_.scenario_name = "4-Metal Melt Race: Hg (-38.8 C) | Golden Cs (28.5 C) | Ga (29.76 C) | Field's (62 C)";
    summary_.phase_regime = "MULTI-ALLOY PHASE DIAGRAM COMPARISON";
    if (cfg_.plate_temp_c < 28.0) {
      summary_.outcome = "AT ROOM TEMP (<28 C): ONLY MERCURY IS LIQUID -- GOLDEN CESIUM, GALLIUM & FIELD'S ARE SOLID!";
    } else if (cfg_.plate_temp_c < 62.0) {
      summary_.outcome = "AT PALM HEAT (36.6 C): Hg, GOLDEN Cs (28.5 C) & Ga (29.76 C) MELT -- FIELD'S (62 C) STAYS SOLID!";
    } else {
      summary_.outcome = "AT HOT TEA TEMP (>62 C): ALL 4 METALS INCLUDING FIELD'S EUTECTIC (Bi-In-Sn) MELT COMPLETELY!";
    }
  } else {
    summary_.scenario_name = "Warm Human Palm (36.6 C): Sticky Ga2O3 Oxide Film Stain vs Clean Bare Mercury (Hg)";
    if (!cfg_.oxide_skin_enabled) {
      summary_.phase_regime = "HCl OXIDE-STRIPPED MODE (BARE Ga, theta = 152 deg, ZERO STAIN)";
      summary_.outcome = "HCl DISSOLVED Ga2O3 OXIDE SKIN -> GALLIUM SNAPS INTO CLEAN MIRROR SPHERE & LEAVES ZERO FILM!";
    } else if (sp0.liquid_frac < 0.35) {
      summary_.phase_regime = "SOLID GALLIUM ON COOL SKIN (NO SMEAR BELOW 29.76 C)";
      summary_.outcome = "WARM PALM TO 36.6 C SO GALLIUM MELTS & COATS SKIN WITH METALLIC Ga2O3 OXIDE FILM!";
    } else {
      summary_.phase_regime = "AIR O2 -> NATIVE Ga2O3 SKIN (0.50 N/m) PAINTING METALLIC FILM ON PALM";
      summary_.outcome = "GALLIUM OXIDE SKIN SMEARS SILVERY-GREY FILM INTO PALM CREASES -- WHILE MERCURY BESIDE IT LEAVES 0.0 nm!";
    }
  }
}

std::string LiquidMetals3DSolver::statusJson() const {
  char buf[1280];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"phase_regime\":\"%s\",\"outcome\":\"%s\","
      "\"plate_temp_c\":%.1f,\"metal_temp_c\":%.2f,\"liquid_fraction_pct\":%.1f,"
      "\"contact_angle_deg\":%.0f,\"surface_tension_mnm\":%.0f,\"bond_number\":%.2f,"
      "\"total_mass_g\":%.1f,\"mass_error_pct\":%.2f,\"active_droplets\":%d,\"coalesce_events\":%d,"
      "\"bolt_submerged_pct\":%.1f,\"bolt_floating\":%s,"
      "\"lme_diffusion_mm\":%.2f,\"al_strength_mpa\":%.1f,\"al_strength_pct\":%.1f,"
      "\"al_beam_fractured\":%s,\"al_crumb_count\":%d,\"melted_metal_count\":%d,"
      "\"oxide_film_nm\":%.1f,\"stained_area_cm2\":%.2f,\"receding_angle_deg\":%.0f,"
      "\"oxide_yield_nm\":%.2f,\"hg_trail_nm\":%.1f,\"oxide_skin_enabled\":%s}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.phase_regime.c_str(),
      summary_.outcome.c_str(), summary_.plate_temp_c, summary_.metal_temp_c,
      summary_.liquid_fraction_pct, summary_.contact_angle_deg, summary_.surface_tension_mnm,
      summary_.bond_number, summary_.total_mass_g, summary_.mass_error_pct,
      summary_.active_droplets, summary_.coalesce_events,
      summary_.bolt_submerged_pct, summary_.bolt_floating ? "true" : "false",
      summary_.lme_diffusion_mm, summary_.al_strength_mpa, summary_.al_strength_pct,
      summary_.al_beam_fractured ? "true" : "false", summary_.al_crumb_count,
      summary_.melted_metal_count,
      summary_.oxide_film_nm, summary_.stained_area_cm2, summary_.receding_angle_deg,
      summary_.oxide_yield_nm, summary_.hg_trail_nm, cfg_.oxide_skin_enabled ? "true" : "false");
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
