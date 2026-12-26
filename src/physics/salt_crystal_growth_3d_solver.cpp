// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/salt_crystal_growth_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

}  // namespace

double saltSolubilityGPer100g(SaltSpeciesKind species, double temp_c) noexcept {
  const double t = clampD(temp_c, 0.0, 100.0);
  switch (species) {
    case SaltSpeciesKind::NaClHalite:
      // Real CRC Handbook NaCl solubility: 35.7 g/100g (0 C) -> 39.2 g/100g (100 C) (nearly flat -> evaporation driven!)
      return 35.65 + 0.0085 * t + 0.00027 * t * t;
    case SaltSpeciesKind::CuSO4Sapphire:
      // Real CuSO4*5H2O aqueous solubility (g anhydrous-equiv / 100g -> pentahydrate basis ~21 -> 88 g/100g!)
      return 14.3 + 0.34 * t + 0.0042 * t * t;
    case SaltSpeciesKind::AlumOctahedron:
      // Real KAl(SO4)2*12H2O steep curve: 5.8 g/100g (10 C) -> 109 g/100g (90 C)!
      return 3.0 + 0.14 * t + 0.0115 * t * t;
    case SaltSpeciesKind::NH4ClDendrite:
      // Real NH4Cl solubility: 29.4 g/100g (0 C) -> 77.3 g/100g (100 C)
      return 29.4 + 0.41 * t + 0.00072 * t * t;
  }
  return 36.0;
}

double saltDensityGPerCm3(SaltSpeciesKind species) noexcept {
  switch (species) {
    case SaltSpeciesKind::NaClHalite: return 2.165;
    case SaltSpeciesKind::CuSO4Sapphire: return 2.286;
    case SaltSpeciesKind::AlumOctahedron: return 1.757;
    case SaltSpeciesKind::NH4ClDendrite: return 1.527;
  }
  return 2.165;
}

double bcfGrowthVelocityUmPerHr(double sigma, double k_g, double sigma_1) noexcept {
  if (sigma <= 0.0) return 0.0;
  const double s1 = std::max(1e-4, sigma_1);
  return k_g * (sigma * sigma / s1) * std::tanh(s1 / sigma);
}

SaltSpeciesKind parseSaltSpeciesKind(std::string_view name) noexcept {
  if (name == "nacl_halite" || name == "nacl") return SaltSpeciesKind::NaClHalite;
  if (name == "alum_octahedron" || name == "alum") return SaltSpeciesKind::AlumOctahedron;
  if (name == "nh4cl_dendrite" || name == "dendrite") return SaltSpeciesKind::NH4ClDendrite;
  return SaltSpeciesKind::CuSO4Sapphire;
}

SaltCrystalGrowth3DSolver::SaltCrystalGrowth3DSolver(const SaltCrystalConfig& cfg) {
  reset(cfg);
}

void SaltCrystalGrowth3DSolver::reset(const SaltCrystalConfig& cfg) {
  cfg_ = cfg;
  cfg_.start_temp_c = clampD(cfg_.start_temp_c, 22.0, 92.0);
  cfg_.target_temp_c = clampD(cfg_.target_temp_c, 5.0, cfg_.start_temp_c);
  cfg_.cooling_rate_c_hr = clampD(cfg_.cooling_rate_c_hr, 0.2, 25.0);
  cfg_.evap_rate_pct_hr = clampD(cfg_.evap_rate_pct_hr, 0.0, 4.0);
  cfg_.initial_conc_mult = clampD(cfg_.initial_conc_mult, 0.85, 1.45);
  cfg_.timelapse_hrs_per_s = clampD(cfg_.timelapse_hrs_per_s, 0.5, 12.0);

  crystals_.clear();
  crystals_.reserve(192u);
  trajectory_.clear();
  sim_hours_ = 0.0;
  temp_c_ = cfg_.start_temp_c;
  init_water_g_ = 250.0;
  water_g_ = init_water_g_;
  water_top_y_ = kInitWaterTopY;
  nuc_accum_ = 0.0;
  next_id_ = 1;
  nucleated_total_ = 0;
  ostwald_dissolved_ = 0;
  dendrite_branches_ = 0;
  rng_ = 0xC4157A11u;

  const double c_sat0 = saltSolubilityGPer100g(cfg_.species, temp_c_);
  dissolved_salt_g_ = (c_sat0 * cfg_.initial_conc_mult) * (water_g_ / 100.0);

  // Place primary hanging seed crystal on nylon thread in center of beaker (or floor cluster if disabled)
  double seed_mass = 0.0;
  if (cfg_.seed_on_string) {
    SaltCrystalUnit3D seed{};
    seed.id = next_id_++;
    seed.x = 0.0f; seed.y = 0.44f; seed.z = 0.0f;
    seed.rx = 0.14f; seed.ry = 0.38f; seed.rz = -0.10f;
    seed.radius_m = 0.048f;
    seed.mass_g = 0.65f;
    seed.gem_clarity = 0.98f;
    seed.is_primary_seed = true;
    crystals_.push_back(seed);
    seed_mass += seed.mass_g;
  }
  // Add 3 small pre-existing micro-seeds on the beaker bottom (lets Ostwald ripening show clearly!)
  for (int i = 0; i < 3; ++i) {
    const double ang = 0.8 + i * 2.1;
    const double rad = 0.14 + 0.12 * nextRand01(rng_);
    SaltCrystalUnit3D ms_c{};
    ms_c.id = next_id_++;
    ms_c.x = static_cast<float>(std::cos(ang) * rad);
    ms_c.y = 0.052f;
    ms_c.z = static_cast<float>(std::sin(ang) * rad);
    ms_c.rx = static_cast<float>(nextRand01(rng_) * 0.5);
    ms_c.ry = static_cast<float>(nextRand01(rng_) * 6.28);
    ms_c.rz = static_cast<float>(nextRand01(rng_) * 0.5);
    ms_c.radius_m = 0.015f + 0.008f * static_cast<float>(nextRand01(rng_));
    ms_c.mass_g = 0.05f;
    ms_c.gem_clarity = 0.94f;
    crystals_.push_back(ms_c);
    seed_mass += ms_c.mass_g;
  }
  init_total_salt_g_ = dissolved_salt_g_ + seed_mass;

  // Initialize 720 suspended brine solute & Schlieren depletion plume particles inside the beaker!
  ions_.resize(static_cast<std::size_t>(kIonCount));
  for (auto& p : ions_) {
    const double a = nextRand01(rng_) * 2.0 * kPi;
    const double r = std::sqrt(nextRand01(rng_)) * (kBeakerRadiusM - 0.03);
    p.x = static_cast<float>(std::cos(a) * r);
    p.y = static_cast<float>(0.05 + nextRand01(rng_) * (water_top_y_ - 0.08));
    p.z = static_cast<float>(std::sin(a) * r);
    p.depletion = static_cast<float>(nextRand01(rng_) * 0.35);
    p.age_s = static_cast<float>(nextRand01(rng_) * 2.0);
  }

  updateSummary();
}

void SaltCrystalGrowth3DSolver::updateLiveControls(const SaltCrystalConfig& cfg) {
  cfg_.target_temp_c = clampD(cfg.target_temp_c, 5.0, cfg_.start_temp_c);
  cfg_.cooling_rate_c_hr = clampD(cfg.cooling_rate_c_hr, 0.2, 25.0);
  cfg_.evap_rate_pct_hr = clampD(cfg.evap_rate_pct_hr, 0.0, 4.0);
  cfg_.timelapse_hrs_per_s = clampD(cfg.timelapse_hrs_per_s, 0.5, 12.0);
  cfg_.show_ion_plume = cfg.show_ion_plume;
}

void SaltCrystalGrowth3DSolver::dropFreshSeed() {
  if (crystals_.size() >= 180u) return;
  const double a = nextRand01(rng_) * 2.0 * kPi;
  const double r = 0.06 + nextRand01(rng_) * (kBeakerRadiusM - 0.14);
  SaltCrystalUnit3D c{};
  c.id = next_id_++;
  c.x = static_cast<float>(std::cos(a) * r);
  c.y = 0.055f;
  c.z = static_cast<float>(std::sin(a) * r);
  c.rx = static_cast<float>(nextRand01(rng_) * 0.6);
  c.ry = static_cast<float>(nextRand01(rng_) * 6.28);
  c.rz = static_cast<float>(nextRand01(rng_) * 0.6);
  c.radius_m = 0.022f;
  c.mass_g = 0.12f;
  init_total_salt_g_ += c.mass_g;
  crystals_.push_back(c);
}

void SaltCrystalGrowth3DSolver::spawnSecondaryNucleus(bool at_meniscus) {
  if (crystals_.size() >= 165u) return;
  const double a = nextRand01(rng_) * 2.0 * kPi;
  const double r = at_meniscus
                       ? (0.12 + nextRand01(rng_) * (kBeakerRadiusM - 0.16))
                       : (0.04 + std::sqrt(nextRand01(rng_)) * (kBeakerRadiusM - 0.09));
  SaltCrystalUnit3D c{};
  c.id = next_id_++;
  c.x = static_cast<float>(std::cos(a) * r);
  c.z = static_cast<float>(std::sin(a) * r);
  // 28% nucleate on the hanging nylon seed string, rest on beaker floor or evaporating meniscus rim!
  if (!at_meniscus && cfg_.seed_on_string && nextRand01(rng_) < 0.28) {
    const double sr = 0.025 + nextRand01(rng_) * 0.065;
    c.x = static_cast<float>(std::cos(a) * sr);
    c.z = static_cast<float>(std::sin(a) * sr);
    c.y = static_cast<float>(0.36 + nextRand01(rng_) * 0.26);
  } else if (at_meniscus) {
    c.y = static_cast<float>(std::max(0.14, water_top_y_ - 0.015));
  } else {
    c.y = 0.048f;
  }
  c.rx = static_cast<float>((nextRand01(rng_) - 0.5) * 1.2);
  c.ry = static_cast<float>(nextRand01(rng_) * 6.28);
  c.rz = static_cast<float>((nextRand01(rng_) - 0.5) * 1.2);
  c.radius_m = 0.014f;
  c.mass_g = 0.035f;
  c.gem_clarity = 0.88f;
  if (dissolved_salt_g_ > c.mass_g + 0.5) {
    dissolved_salt_g_ -= c.mass_g;
    crystals_.push_back(c);
    ++nucleated_total_;
  }
}

void SaltCrystalGrowth3DSolver::spawnDendriteBranch(SaltCrystalUnit3D parent) {
  if (crystals_.size() >= 185u) return;
  // 6 crystallographic <100> orthogonal growth directions rotated by parent orientation
  static constexpr float kDirs[6][3] = {
      {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
  };
  const int d_idx = static_cast<int>(nextRand01(rng_) * 6.0) % 6;
  const float step = std::max(0.028f, parent.radius_m * 1.24f);
  const float nx = parent.x + kDirs[d_idx][0] * step;
  const float ny = parent.y + kDirs[d_idx][1] * step;
  const float nz = parent.z + kDirs[d_idx][2] * step;
  if (std::hypot(nx, nz) > static_cast<float>(kBeakerRadiusM - 0.05) ||
      ny < 0.05f || ny > static_cast<float>(water_top_y_ - 0.04)) {
    return;
  }
  SaltCrystalUnit3D br{};
  br.id = next_id_++;
  br.x = nx; br.y = ny; br.z = nz;
  br.rx = parent.rx + static_cast<float>((nextRand01(rng_) - 0.5) * 0.25);
  br.ry = parent.ry + static_cast<float>((nextRand01(rng_) - 0.5) * 0.25);
  br.rz = parent.rz + static_cast<float>((nextRand01(rng_) - 0.5) * 0.25);
  br.radius_m = std::max(0.018f, parent.radius_m * 0.68f);
  br.mass_g = 0.055f;
  br.gem_clarity = 0.72f;
  br.is_dendrite_arm = true;
  if (dissolved_salt_g_ > br.mass_g + 0.5) {
    dissolved_salt_g_ -= br.mass_g;
    crystals_.push_back(br);
    ++dendrite_branches_;
  }
}

void SaltCrystalGrowth3DSolver::stepIonPlume(double dt_real_s) {
  // Simulate rising low-density solutal depletion convection plume around the primary crystal
  // and gently descending high-density evaporating brine streams near the beaker glass walls!
  const double top_y = std::max(0.22, water_top_y_ - 0.02);
  for (auto& p : ions_) {
    p.age_s += static_cast<float>(dt_real_s);
    const double r_axis = std::hypot(p.x, p.z);
    const double near_seed = std::exp(-(r_axis * r_axis) / (0.14 * 0.14));
    // Rising solutal buoyancy jet right above the growing central crystal, gentle return downdraft near walls
    const double vy = 0.14 * near_seed - 0.045 * (1.0 - near_seed);
    const double swirl = 0.08 * near_seed;
    const double vx = (r_axis > 1e-4) ? (-p.z / r_axis * swirl - p.x * 0.06 * (p.y < 0.35 ? 1.0 : -0.8)) : 0.0;
    const double vz = (r_axis > 1e-4) ? (+p.x / r_axis * swirl - p.z * 0.06 * (p.y < 0.35 ? 1.0 : -0.8)) : 0.0;
    p.x += static_cast<float>(vx * dt_real_s);
    p.y += static_cast<float>(vy * dt_real_s);
    p.z += static_cast<float>(vz * dt_real_s);
    p.depletion = static_cast<float>(clampD(near_seed * (p.y > 0.38 ? 0.95 : 0.45), 0.05, 1.0));

    if (p.y > top_y || p.y < 0.045 || std::hypot(p.x, p.z) > kBeakerRadiusM - 0.025 || p.age_s > 4.5f) {
      const double a = nextRand01(rng_) * 2.0 * kPi;
      const double r = std::sqrt(nextRand01(rng_)) * (kBeakerRadiusM - 0.04);
      p.x = static_cast<float>(std::cos(a) * r);
      p.z = static_cast<float>(std::sin(a) * r);
      p.y = static_cast<float>(0.06 + nextRand01(rng_) * (top_y - 0.08));
      p.age_s = 0.0f;
    }
  }
}

SaltGrowthSummary SaltCrystalGrowth3DSolver::step(double dt_real_s) {
  const double dt_r = clampD(dt_real_s, 1e-4, 0.033);
  const double dt_hr = dt_r * cfg_.timelapse_hrs_per_s;
  sim_hours_ += dt_hr;

  // 1. Exponential-approach room cooling & steady meniscus water evaporation
  if (temp_c_ > cfg_.target_temp_c) {
    temp_c_ = std::max(cfg_.target_temp_c, temp_c_ - cfg_.cooling_rate_c_hr * dt_hr);
  }
  const double evap_g = init_water_g_ * (cfg_.evap_rate_pct_hr * 0.01) * dt_hr;
  water_g_ = std::max(init_water_g_ * 0.32, water_g_ - evap_g);
  water_top_y_ = 0.14 + (kInitWaterTopY - 0.14) * (water_g_ / init_water_g_);

  // 2. Compute bulk brine concentration & supersaturation sigma = (C - C_sat(T)) / C_sat(T)
  const double c_bulk = (dissolved_salt_g_ / water_g_) * 100.0;
  const double c_sat = saltSolubilityGPer100g(cfg_.species, temp_c_);
  const double sigma = (c_bulk - c_sat) / std::max(0.5, c_sat);

  // 3. Classical Nucleation Theory (CNT) when sigma exceeds species Metastable Zone Width (MSZW)!
  const double mszw = (cfg_.species == SaltSpeciesKind::NH4ClDendrite) ? 0.07
                    : (cfg_.species == SaltSpeciesKind::NaClHalite)    ? 0.05
                                                                       : 0.14;
  if (sigma > mszw && dissolved_salt_g_ > 1.5) {
    const double excess = sigma - mszw;
    // CNT nucleation barrier exp(-B / ln^2(1 + sigma))
    const double ln_s = std::log(1.0 + sigma);
    const double rate_hr = 8.5 * std::exp(-0.022 / std::max(1e-4, ln_s * ln_s)) * (1.0 + 4.0 * excess);
    nuc_accum_ += rate_hr * dt_hr;
    while (nuc_accum_ >= 1.0) {
      nuc_accum_ -= 1.0;
      const bool menisc = (cfg_.species == SaltSpeciesKind::NaClHalite && nextRand01(rng_) < 0.35);
      spawnSecondaryNucleus(menisc);
    }
  }

  // 4. BCF Facet Growth + Gibbs-Thomson Ostwald Ripening + Hopper/Dendrite Kinetics!
  const double rho_c = saltDensityGPerCm3(cfg_.species);
  const double k_g = (cfg_.species == SaltSpeciesKind::NH4ClDendrite) ? 1450.0
                   : (cfg_.species == SaltSpeciesKind::CuSO4Sapphire) ? 1050.0
                   : (cfg_.species == SaltSpeciesKind::AlumOctahedron)? 1120.0
                                                                      : 860.0;

  // Compute mean radius for Gibbs-Thomson Ostwald ripening reference
  double r_sum = 0.0;
  int active_n = 0;
  for (const auto& c : crystals_) {
    if (c.active) { r_sum += c.radius_m; ++active_n; }
  }
  const double r_mean = (active_n > 0) ? (r_sum / static_cast<double>(active_n)) : 0.03;

  const std::size_t n_cur = crystals_.size();
  for (std::size_t i = 0; i < n_cur; ++i) {
    auto& c = crystals_[i];
    if (!c.active) continue;

    // Gibbs-Thomson capillary elevation of local equilibrium solubility: small crystals need higher sigma!
    const double gt_shift = 0.0024 / std::max(0.008, static_cast<double>(c.radius_m)) -
                            0.0024 / std::max(0.012, r_mean);
    const double sigma_local = sigma - gt_shift;

    if (sigma_local > 0.001 && dissolved_salt_g_ > 0.1) {
      const double v_um_hr = bcfGrowthVelocityUmPerHr(sigma_local, k_g, 0.14);
      // Visual studio scale: 1 mm real crystal ~ 0.0068 m in magnified beaker viewport
      const double dr_m = (v_um_hr * 1.0e-6) * 14.0 * dt_hr;
      const double r_max = c.is_primary_seed ? 0.195 : (c.is_dendrite_arm ? 0.052 : 0.095);
      const double r_new = std::min(r_max, static_cast<double>(c.radius_m) + dr_m);
      const double d_vol_cm3 = (4.0 / 3.0) * kPi * (std::pow(r_new * 12.0, 3.0) - std::pow(c.radius_m * 12.0, 3.0));
      const double dm_g = clampD(d_vol_cm3 * rho_c, 0.0, dissolved_salt_g_ * 0.15);
      if (dm_g > 1e-6) {
        dissolved_salt_g_ -= dm_g;
        c.mass_g += static_cast<float>(dm_g);
        c.radius_m = static_cast<float>(r_new);
        // Keep floor crystals resting cleanly on beaker floor (y = 0.035 + radius_m)
        if (!c.is_primary_seed && !c.is_dendrite_arm && c.y < 0.22f) {
          c.y = 0.038f + c.radius_m * 0.72f;
        }
        // Track NaCl Hopper terraced concavity & gem optical clarity (fast growth -> hoppering & cloudy inclusions!)
        if (cfg_.species == SaltSpeciesKind::NaClHalite && sigma_local > 0.08) {
          c.hopper_depth = static_cast<float>(clampD(c.hopper_depth + 0.18 * sigma_local * dt_hr, 0.0, 1.0));
        }
        if (sigma_local > 0.24) {
          c.gem_clarity = static_cast<float>(std::max(0.42, c.gem_clarity - 0.045 * sigma_local * dt_hr));
        }
        // Mullins-Sekerka dendritic side-branching at high supersaturation (especially NH4Cl!)
        const double dend_thresh = (cfg_.species == SaltSpeciesKind::NH4ClDendrite) ? 0.11 : 0.36;
        const double dend_prob = (cfg_.species == SaltSpeciesKind::NH4ClDendrite) ? 1.15 : 0.55;
        if (sigma_local > dend_thresh && c.radius_m > 0.022f && nextRand01(rng_) < dend_prob * dt_hr) {
          spawnDendriteBranch(c);
        }
      }
    } else if (sigma_local < -0.004 && !c.is_primary_seed) {
      // Ostwald Ripening / Undersaturation Dissolution: small crystal dissolves back into brine!
      const double dm_diss = std::min<double>(c.mass_g, 0.14 * std::abs(sigma_local) * dt_hr + 0.008 * dt_hr);
      c.mass_g -= static_cast<float>(dm_diss);
      dissolved_salt_g_ += dm_diss;
      c.radius_m = static_cast<float>(std::max(0.004, c.radius_m * std::cbrt(std::max(0.01, c.mass_g / (c.mass_g + dm_diss + 1e-6)))));
      if (c.mass_g <= 0.006f) {
        dissolved_salt_g_ += c.mass_g;
        c.mass_g = 0.0f;
        c.active = false;
        ++ostwald_dissolved_;
      }
    }
  }

  stepIonPlume(dt_r);
  updateSummary();

  if (trajectory_.size() < 200u &&
      (trajectory_.empty() || std::abs(temp_c_ - trajectory_.back().temp_c) > 0.45 ||
       std::abs(summary_.total_crystal_mass_g - trajectory_.back().crystal_g) > 0.35)) {
    trajectory_.push_back({temp_c_, summary_.concentration_g_100g, summary_.solubility_g_100g, summary_.total_crystal_mass_g});
  }
  return summary_;
}

void SaltCrystalGrowth3DSolver::updateSummary() {
  summary_.sim_hours = sim_hours_;
  summary_.temp_c = temp_c_;
  summary_.water_mass_g = water_g_;
  summary_.water_level_pct = 100.0 * (water_g_ / init_water_g_);
  summary_.solubility_g_100g = saltSolubilityGPer100g(cfg_.species, temp_c_);
  summary_.concentration_g_100g = (dissolved_salt_g_ / std::max(1.0, water_g_)) * 100.0;
  summary_.supersaturation_sigma = (summary_.concentration_g_100g - summary_.solubility_g_100g) /
                                   std::max(0.5, summary_.solubility_g_100g);

  const double ln_s = std::log(1.0 + std::max(0.005, summary_.supersaturation_sigma));
  summary_.critical_radius_nm = clampD(0.42 / ln_s, 0.35, 45.0);

  double total_cryst_g = 0.0;
  double max_r_m = 0.0;
  double clarity_sum = 0.0;
  int act = 0;
  for (const auto& c : crystals_) {
    if (!c.active) continue;
    ++act;
    total_cryst_g += c.mass_g;
    max_r_m = std::max<double>(max_r_m, c.radius_m);
    clarity_sum += c.gem_clarity;
  }
  summary_.total_crystal_mass_g = total_cryst_g;
  summary_.primary_crystal_mm = max_r_m * 280.0;  // Studio display scale -> real crystal diameter in mm!
  summary_.gem_clarity_pct = (act > 0) ? (100.0 * clarity_sum / static_cast<double>(act)) : 100.0;
  summary_.active_crystals = act;
  summary_.nucleated_total = nucleated_total_;
  summary_.ostwald_dissolved = ostwald_dissolved_;
  summary_.dendrite_branches = dendrite_branches_;
  summary_.mass_conservation_err_pct =
      100.0 * std::abs((dissolved_salt_g_ + total_cryst_g) - init_total_salt_g_) / std::max(1.0, init_total_salt_g_);

  if (cfg_.species == SaltSpeciesKind::NaClHalite) {
    summary_.species_name = "NaCl Halite (Cubic {100} & Skeletal Hopper Cubes)";
  } else if (cfg_.species == SaltSpeciesKind::CuSO4Sapphire) {
    summary_.species_name = "CuSO4*5H2O Chalcanthite (Sapphire Triclinic Prism)";
  } else if (cfg_.species == SaltSpeciesKind::AlumOctahedron) {
    summary_.species_name = "KAl(SO4)2*12H2O Potassium Alum (Diamond-Clear Octahedra)";
  } else {
    summary_.species_name = "NH4Cl Ammonium Chloride (3D Fractal Salt Dendrites)";
  }

  const double s = summary_.supersaturation_sigma;
  if (s < -0.01) {
    summary_.growth_regime = "UNDERSATURATED DISSOLUTION / OSTWALD RIPENING";
    summary_.outcome = "BRINE UNDERSATURATED -- MICRO-CRYSTALS DISSOLVING INTO SOLUTION";
  } else if (dendrite_branches_ >= 8 || s > 0.32) {
    summary_.growth_regime = "MULLINS-SEKERKA DENDRITIC / HOPPER INSTABILITY";
    summary_.outcome = "HIGH SUPERSATURATION -- RAPID 3D DENDRITIC & HOPPER BRANCHING!";
  } else if (s > 0.14) {
    summary_.growth_regime = "LABILE ZONE -- SPONTANEOUS CNT NUCLEATION";
    summary_.outcome = "METASTABLE ZONE CROSSED -- SECONDARY SALT CRYSTALS NUCLEATING!";
  } else {
    summary_.growth_regime = "METASTABLE BCF SPIRAL FACETED GEM GROWTH";
    summary_.outcome = "PRISTINE GEM-QUALITY SALT FACETS GROWING WITH SOLUTAL PLUME!";
  }
}

std::string SaltCrystalGrowth3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_hours\":%.2f,\"species_name\":\"%s\",\"growth_regime\":\"%s\",\"outcome\":\"%s\","
      "\"temp_c\":%.1f,\"water_mass_g\":%.1f,\"water_level_pct\":%.1f,"
      "\"concentration_g_100g\":%.2f,\"solubility_g_100g\":%.2f,\"supersaturation_sigma\":%.3f,"
      "\"critical_radius_nm\":%.2f,\"primary_crystal_mm\":%.1f,\"total_crystal_mass_g\":%.2f,"
      "\"mass_conservation_err_pct\":%.4f,\"gem_clarity_pct\":%.1f,"
      "\"active_crystals\":%d,\"nucleated_total\":%d,\"ostwald_dissolved\":%d,\"dendrite_branches\":%d}",
      summary_.sim_hours, summary_.species_name.c_str(), summary_.growth_regime.c_str(),
      summary_.outcome.c_str(), summary_.temp_c, summary_.water_mass_g, summary_.water_level_pct,
      summary_.concentration_g_100g, summary_.solubility_g_100g, summary_.supersaturation_sigma,
      summary_.critical_radius_nm, summary_.primary_crystal_mm, summary_.total_crystal_mass_g,
      summary_.mass_conservation_err_pct, summary_.gem_clarity_pct,
      summary_.active_crystals, summary_.nucleated_total, summary_.ostwald_dissolved,
      summary_.dendrite_branches);
  return std::string(buf);
}

std::string SaltCrystalGrowth3DSolver::phaseDiagramJson() const {
  std::string out = "{\"t_grid\":[";
  for (int i = 0; i <= 16; ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%d", 5 + i * 5); out += b;
  }
  out += "],\"c_sat\":[";
  for (int i = 0; i <= 16; ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.2f", saltSolubilityGPer100g(cfg_.species, 5.0 + i * 5.0)); out += b;
  }
  out += "],\"cur_t\":";
  char b2[96];
  std::snprintf(b2, sizeof(b2), "%.2f,\"cur_c\":%.2f,\"mszw\":%.2f}",
                temp_c_, summary_.concentration_g_100g,
                (cfg_.species == SaltSpeciesKind::NH4ClDendrite) ? 1.07 : 1.14);
  out += b2;
  return out;
}

}  // namespace ms
