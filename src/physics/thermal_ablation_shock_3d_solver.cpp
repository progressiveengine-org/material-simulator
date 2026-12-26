// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/thermal_ablation_shock_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiT = 3.14159265358979323846;
constexpr double kSigmaSb = 5.670374419e-8;
}  // namespace

ThermMaterialKind parseThermMaterialKind(std::string_view name) noexcept {
  if (name == "silica_aerogel" || name == "aerogel") return ThermMaterialKind::SilicaAerogelTile;
  if (name == "steel_burnthrough" || name == "steel" || name == "laser") return ThermMaterialKind::SteelBurnthrough;
  if (name == "glass_thermal_shock" || name == "thermal_shock" || name == "quench") return ThermMaterialKind::GlassThermalShock;
  return ThermMaterialKind::PicaTpsAblator;
}

ThermalAblationShock3DSolver::ThermalAblationShock3DSolver(const ThermConfig& cfg) {
  configure(cfg);
}

double ThermalAblationShock3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

double ThermalAblationShock3DSolver::slabVisualThicknessM() const noexcept {
  return std::clamp(cfg_.thickness_mm * 1e-3 * 5.2, 0.10, 0.34);
}

ThermalAblationShock3DSolver::MatProps ThermalAblationShock3DSolver::matProps() const noexcept {
  MatProps m{};
  if (cfg_.material == ThermMaterialKind::PicaTpsAblator) {
    // NASA PICA Carbon-Phenolic Re-entry Heat Shield: ablates endothermically, protects hull!
    m.rho = 270.0; m.cp = 1550.0; m.k_cond = 0.22;
    m.t_ablate_k = 1950.0; m.latent_mj_kg = 18.5; m.emissivity = 0.88;
    m.young_gpa = 4.5; m.cte_1e6 = 2.4; m.poisson = 0.20; m.sigma_f_mpa = 75.0;
    m.ablative = true; m.is_quench = false;
  } else if (cfg_.material == ThermMaterialKind::SilicaAerogelTile) {
    // Space Shuttle LI-900 / Silica Aerogel Super-Insulator: extreme low k, near-zero backface heating!
    m.rho = 144.0; m.cp = 1050.0; m.k_cond = 0.032;
    m.t_ablate_k = 2050.0; m.latent_mj_kg = 12.0; m.emissivity = 0.90;
    m.young_gpa = 0.8; m.cte_1e6 = 0.55; m.poisson = 0.18; m.sigma_f_mpa = 38.0;
    m.ablative = false; m.is_quench = false;
  } else if (cfg_.material == ThermMaterialKind::SteelBurnthrough) {
    // Structural Mild Steel under Fiber Laser / Thermite: high k, melts & burns clean through!
    m.rho = 7850.0; m.cp = 520.0; m.k_cond = 42.0;
    m.t_ablate_k = 1720.0; m.latent_mj_kg = 1.65; m.emissivity = 0.62;
    m.young_gpa = 205.0; m.cte_1e6 = 12.5; m.poisson = 0.29; m.sigma_f_mpa = 450.0;
    m.ablative = true; m.is_quench = false;
  } else {
    // Borosilicate Glass / Alumina Ceramic Thermal Shock Quench!
    m.rho = 2500.0; m.cp = 840.0; m.k_cond = 1.35;
    m.t_ablate_k = 1450.0; m.latent_mj_kg = 4.0; m.emissivity = 0.85;
    m.young_gpa = 72.0; m.cte_1e6 = 7.8; m.poisson = 0.22; m.sigma_f_mpa = 68.0;
    m.ablative = false; m.is_quench = true;
  }
  return m;
}

void ThermalAblationShock3DSolver::configure(const ThermConfig& cfg) {
  cfg_ = cfg;
  cfg_.heat_flux_mw_m2 = std::clamp(cfg_.heat_flux_mw_m2, 1.0, 15.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 8.0, 60.0);
  cfg_.spot_radius_mm = std::clamp(cfg_.spot_radius_mm, 40.0, 180.0);
  cfg_.quench_delta_k = std::clamp(cfg_.quench_delta_k, 200.0, 900.0);
  reset();
}

void ThermalAblationShock3DSolver::reset() {
  active_ = false;
  time_s_ = 0.0;
  rng_ = 0x74686572u;

  const auto mp = matProps();
  const double init_t = mp.is_quench ? (295.0 + cfg_.quench_delta_k) : 295.0;
  temp_.assign(static_cast<std::size_t>(kNY * kNX * kNZ), init_t);
  recess_.assign(static_cast<std::size_t>(kNX * kNZ), 0.0);
  char_frac_.assign(static_cast<std::size_t>(kNX * kNZ), 0.0);
  burned_cell_.assign(static_cast<std::size_t>((kNX - 1) * (kNZ - 1)), 0u);
  particles_.clear();
  cracks_.clear();
  history_.clear();

  summary_ = ThermSummary{};
  summary_.material_name = (cfg_.material == ThermMaterialKind::PicaTpsAblator)    ? "PICA Carbon-Phenolic TPS"
                         : (cfg_.material == ThermMaterialKind::SilicaAerogelTile) ? "Silica Aerogel LI-900 Tile"
                         : (cfg_.material == ThermMaterialKind::SteelBurnthrough)  ? "Structural Steel (Laser/Thermite)"
                                                                                   : "Glass / Ceramic Thermal Shock";
  summary_.heat_flux_mw_m2 = cfg_.heat_flux_mw_m2;
  summary_.thickness_mm = cfg_.thickness_mm;
  summary_.front_temp_k = init_t;
  summary_.back_temp_k = init_t;
  summary_.fracture_strength_mpa = mp.sigma_f_mpa;
  summary_.cutaway_mode = cfg_.cutaway_mode;
  summary_.regime_label = "ARMED";
  summary_.outcome = mp.is_quench ? "RED-HOT CERAMIC/GLASS PLATE READY FOR COLD QUENCH SHOCK"
                                  : "THERMAL PROTECTION TEST CHAMBER ARMED";
}

void ThermalAblationShock3DSolver::ignite() {
  reset();
  active_ = true;
  const auto mp = matProps();
  summary_.regime_label = mp.is_quench ? "COLD QUENCH JET ACTIVE" : "HIGH-FLUX THERMAL EXPOSURE";
}

void ThermalAblationShock3DSolver::spawnThermalParticles(int count, bool quench_mode) {
  const double top_y = kSlabBaseY + slabVisualThicknessM();
  for (int i = 0; i < count; ++i) {
    ThermParticle3D p{};
    const double ang = nextRand() * 2.0 * kPiT;
    const double r = (0.02 + 0.14 * std::sqrt(nextRand())) * (cfg_.spot_radius_mm / 95.0);
    p.x = r * std::cos(ang);
    p.z = r * std::sin(ang);
    p.y = top_y + (quench_mode ? 0.03 : 0.01);
    const double spd = quench_mode ? (0.45 + 0.85 * nextRand()) : (0.55 + 1.15 * nextRand());
    p.vx = std::cos(ang) * spd * 0.75;
    p.vz = std::sin(ang) * spd * 0.75;
    p.vy = quench_mode ? (0.55 + 0.75 * nextRand()) : (0.75 + 1.35 * nextRand());
    p.temp_k = quench_mode ? 340.0 : (1650.0 + 950.0 * nextRand());
    p.radius_m = quench_mode ? (0.012 + 0.010 * nextRand()) : (0.009 + 0.011 * nextRand());
    p.active = true;
    p.is_quench_drop = quench_mode;
    if (particles_.size() < 110u) {
      particles_.push_back(p);
    } else {
      particles_[rng_ % particles_.size()] = p;
    }
  }
}

void ThermalAblationShock3DSolver::generateThermalShockCracks() {
  if (!cracks_.empty()) return;
  const double top_y = kSlabBaseY + slabVisualThicknessM() + 0.004;
  const double r_max = std::min(0.44, cfg_.spot_radius_mm * 1e-3 * 3.1);
  // 14 radial craze cracks + 2 concentric thermal-shock fracture rings!
  constexpr int kRays = 14;
  for (int i = 0; i < kRays; ++i) {
    const double a0 = (2.0 * kPiT * static_cast<double>(i)) / static_cast<double>(kRays) + (nextRand() - 0.5) * 0.18;
    double px = 0.015 * std::cos(a0), pz = 0.015 * std::sin(a0);
    for (int s = 1; s <= 5; ++s) {
      const double frac = static_cast<double>(s) / 5.0;
      const double jitter = (nextRand() - 0.5) * 0.16;
      const double nx = r_max * frac * std::cos(a0 + jitter);
      const double nz = r_max * frac * std::sin(a0 + jitter);
      cracks_.push_back({static_cast<float>(px), static_cast<float>(top_y), static_cast<float>(pz),
                         static_cast<float>(nx), static_cast<float>(top_y), static_cast<float>(nz)});
      px = nx; pz = nz;
    }
  }
  for (double rr : {r_max * 0.36, r_max * 0.68}) {
    constexpr int kSeg = 18;
    for (int i = 0; i < kSeg; ++i) {
      const double a0 = 2.0 * kPiT * static_cast<double>(i) / static_cast<double>(kSeg);
      const double a1 = 2.0 * kPiT * static_cast<double>(i + 1) / static_cast<double>(kSeg);
      cracks_.push_back({static_cast<float>(rr * std::cos(a0)), static_cast<float>(top_y), static_cast<float>(rr * std::sin(a0)),
                         static_cast<float>(rr * std::cos(a1)), static_cast<float>(top_y), static_cast<float>(rr * std::sin(a1))});
    }
  }
}

void ThermalAblationShock3DSolver::tempToRgb(double temp_k, bool is_char, float& r, float& g, float& b) noexcept {
  // Physically inspired blackbody incandescence + cool-blue thermal gradient colormap!
  if (temp_k < 360.0) {
    const float u = static_cast<float>(std::clamp((temp_k - 285.0) / 75.0, 0.0, 1.0));
    r = 0.12f + 0.12f * u;
    g = 0.24f + 0.16f * u;
    b = 0.52f - 0.08f * u;
  } else if (temp_k < 750.0) {
    const float u = static_cast<float>((temp_k - 360.0) / 390.0);
    r = 0.24f + 0.44f * u;
    g = 0.40f - 0.22f * u;
    b = 0.44f - 0.30f * u;
  } else if (temp_k < 1350.0) {
    const float u = static_cast<float>((temp_k - 750.0) / 600.0);
    r = 0.68f + 0.28f * u;
    g = 0.18f + 0.36f * u;
    b = 0.14f - 0.08f * u;
  } else if (temp_k < 2150.0) {
    const float u = static_cast<float>((temp_k - 1350.0) / 800.0);
    r = 0.96f + 0.04f * u;
    g = 0.54f + 0.38f * u;
    b = 0.06f + 0.34f * u;
  } else {
    const float u = static_cast<float>(std::clamp((temp_k - 2150.0) / 850.0, 0.0, 1.0));
    r = 1.00f;
    g = 0.92f + 0.08f * u;
    b = 0.40f + 0.58f * u;
  }
  if (is_char && temp_k < 1650.0) {
    // Darkened carbonized char rim around cooling ablator crater
    r *= 0.55f; g *= 0.50f; b *= 0.48f;
  }
}

ThermSummary ThermalAblationShock3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.025);
  if (!active_ || dt <= 0.0) return summary_;

  const double phys_dt = dt * 5.2;  // 5.2x accelerated thermal time (~14 s thermal soak in ~2.7 s!)
  time_s_ += phys_dt;
  summary_.sim_time_s = time_s_;
  summary_.cutaway_mode = cfg_.cutaway_mode;

  const auto mp = matProps();
  const double thick_m = cfg_.thickness_mm * 1e-3;
  const double dy = thick_m / static_cast<double>(kNY - 1);
  const double dx = kSlabSpanM / static_cast<double>(kNX - 1);
  const double alpha_diff = mp.k_cond / (mp.rho * mp.cp);  // True SI thermal diffusivity (m^2/s)
  const double spot_r_m = cfg_.spot_radius_mm * 1e-3;
  const double half_s = 0.5 * kSlabSpanM;

  // Explicit CFL-safe substeps for 3D Fourier heat equation (handles high-k steel AND ultra-low-k aerogel!)
  const double max_rate = alpha_diff * (2.0 / (dy * dy) + 4.0 / (dx * dx));
  const int n_sub = std::clamp(static_cast<int>(std::ceil(phys_dt * max_rate * 2.6)) + 1, 2, 28);
  const double sub_dt = phys_dt / static_cast<double>(n_sub);

  std::vector<double> t_next = temp_;
  auto tidx = [](int iy, int ix, int iz) noexcept -> int { return (iy * kNX + ix) * kNZ + iz; };

  for (int sub = 0; sub < n_sub; ++sub) {
    for (int iy = 0; iy < kNY; ++iy) {
      for (int ix = 0; ix < kNX; ++ix) {
        const double wx = -half_s + static_cast<double>(ix) * dx;
        for (int iz = 0; iz < kNZ; ++iz) {
          const double wz = -half_s + static_cast<double>(iz) * dx;
          const int id = tidx(iy, ix, iz);
          const double tc = temp_[id];

          const double t_xm = temp_[tidx(iy, std::max(0, ix - 1), iz)];
          const double t_xp = temp_[tidx(iy, std::min(kNX - 1, ix + 1), iz)];
          const double t_zm = temp_[tidx(iy, ix, std::max(0, iz - 1))];
          const double t_zp = temp_[tidx(iy, ix, std::min(kNZ - 1, iz + 1))];
          const double t_ym = temp_[tidx(std::max(0, iy - 1), ix, iz)];
          const double t_yp = temp_[tidx(std::min(kNY - 1, iy + 1), ix, iz)];

          const double lap_xz = (t_xm + t_xp + t_zm + t_zp - 4.0 * tc) / (dx * dx);
          const double lap_y = (t_ym + t_yp - 2.0 * tc) / (dy * dy);
          double dT = alpha_diff * (lap_y + lap_xz) * sub_dt;

          // Top surface (iy == kNY - 1): incident plasma/laser/thermite flux OR cold water quench!
          if (iy == kNY - 1) {
            const double r2 = wx * wx + wz * wz;
            const double gauss = std::exp(-r2 / (spot_r_m * spot_r_m));
            if (mp.is_quench) {
              // Violent convective boiling quench (h = 42,000 W/m2/K toward 285 K cold water!)
              const double h_quench = 42000.0 * gauss + 65.0;
              const double q_out = h_quench * (tc - 285.0);
              dT -= (q_out / (mp.rho * mp.cp * dy)) * sub_dt;
            } else {
              const double q_in = (cfg_.heat_flux_mw_m2 * 1e6) * gauss;
              const double q_rad = mp.emissivity * kSigmaSb * (std::pow(tc, 4.0) - std::pow(295.0, 4.0));
              double q_net = q_in - q_rad;

              // Endothermic Pyrolysis / Stefan Ablation & Melting Recession!
              const int id2 = ix * kNZ + iz;
              if (mp.ablative && tc >= mp.t_ablate_k && q_net > 0.0) {
                const double abl_share = (cfg_.material == ThermMaterialKind::SteelBurnthrough) ? 0.88 : 0.76;
                const double q_abl = q_net * abl_share;
                q_net -= q_abl;
                const double d_rec = (q_abl / (mp.rho * mp.latent_mj_kg * 1e6)) * sub_dt *
                                     ((cfg_.material == ThermMaterialKind::SteelBurnthrough) ? 11.5 : 1.15);
                recess_[id2] = std::min(thick_m * 1.05, recess_[id2] + d_rec);
                char_frac_[id2] = std::min(1.0, char_frac_[id2] + d_rec / std::max(0.002, thick_m * 0.35));
              }
              dT += (q_net / (mp.rho * mp.cp * dy)) * sub_dt;
            }
          } else if (iy == 0) {
            // Backface gentle natural convection cooling to 295 K cabin air
            const double q_back = 18.0 * (tc - 295.0);
            dT -= (q_back / (mp.rho * mp.cp * dy)) * sub_dt;
          }

          t_next[id] = std::clamp(tc + dT, 285.0, 3450.0);
        }
      }
    }
    temp_.swap(t_next);
  }

  // Gather peak temperatures, thermal gradient, ablation recession & burn-through cells!
  double max_front_k = 285.0, min_front_k = 4000.0, max_back_k = 285.0, max_rec_m = 0.0;
  double rec_sum_m = 0.0;
  int burned_cnt = 0;
  for (int ix = 0; ix < kNX; ++ix) {
    for (int iz = 0; iz < kNZ; ++iz) {
      const double tf = temp_[tidx(kNY - 1, ix, iz)];
      const double tb = temp_[tidx(0, ix, iz)];
      if (tf > max_front_k) max_front_k = tf;
      if (tf < min_front_k) min_front_k = tf;
      if (tb > max_back_k) max_back_k = tb;
      const double rc = recess_[ix * kNZ + iz];
      if (rc > max_rec_m) max_rec_m = rc;
      rec_sum_m += rc;
      if (ix < kNX - 1 && iz < kNZ - 1 && rc >= thick_m * 0.96) {
        burned_cell_[ix * (kNZ - 1) + iz] = 1u;
      }
    }
  }
  for (std::uint8_t bc : burned_cell_) if (bc) ++burned_cnt;

  summary_.front_temp_k = mp.is_quench ? min_front_k : max_front_k;
  summary_.back_temp_k = max_back_k;
  summary_.recession_mm = max_rec_m * 1000.0;
  summary_.mass_ablated_pct = std::clamp(100.0 * rec_sum_m / (static_cast<double>(kNX * kNZ) * thick_m), 0.0, 100.0);
  summary_.burned_through = (burned_cnt > 0);

  // Compute Hasselman thermal shock stress sigma_th = E * alpha * deltaT / (1 - nu)
  const double center_top_k = temp_[tidx(kNY - 1, kNX / 2, kNZ / 2)];
  const double center_core_k = temp_[tidx(kNY / 2, kNX / 2, kNZ / 2)];
  const double delta_t_shock = mp.is_quench ? std::max(0.0, center_core_k - center_top_k)
                                            : std::max(0.0, max_front_k - max_back_k) * 0.25;
  summary_.max_grad_k_mm = std::abs(max_front_k - max_back_k) / std::max(1.0, cfg_.thickness_mm);
  summary_.thermal_stress_mpa =
      (mp.young_gpa * 1000.0) * (mp.cte_1e6 * 1e-6) * delta_t_shock / std::max(0.2, 1.0 - mp.poisson);
  summary_.hasselman_ratio = summary_.thermal_stress_mpa / std::max(1.0, mp.sigma_f_mpa);

  if (mp.is_quench && summary_.hasselman_ratio >= 1.0 && !summary_.thermal_shock_cracked) {
    summary_.thermal_shock_cracked = true;
    generateThermalShockCracks();
    spawnThermalParticles(36, true);
  }
  summary_.crack_count = static_cast<int>(cracks_.size());

  // Continuous pyrolysis outgassing / molten slag sparks / boiling steam mist
  if (static_cast<int>(time_s_ * 12.0) % 2 == 0) {
    if (mp.is_quench) spawnThermalParticles(4, true);
    else if (max_front_k > 1100.0) spawnThermalParticles(5, false);
  }
  for (auto& p : particles_) {
    if (!p.active) continue;
    p.vy -= (p.is_quench_drop ? 1.4 : -0.35) * dt;  // Hot plasma/pyrolysis plume rises, quench droplets arc!
    p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
    if (p.y > 2.85 || p.y < 0.05) p.active = false;
  }

  if (history_.empty() || (time_s_ - history_.back().time_s) >= 0.14) {
    if (history_.size() < 120u) {
      history_.push_back({time_s_, summary_.front_temp_k, summary_.back_temp_k, summary_.recession_mm});
    }
  }

  if (summary_.burned_through) {
    summary_.regime_label = "BURN-THROUGH PERFORATION!";
    summary_.outcome = "STEFAN MELT FRONT BURNED CLEAN THROUGH STEEL PLATE!";
  } else if (summary_.thermal_shock_cracked) {
    summary_.regime_label = "HASSELMAN THERMAL SHOCK SHATTER!";
    summary_.outcome = "THERMAL SHOCK FRACTURE! QUENCH GRADIENT EXCEEDED GLASS/CERAMIC STRENGTH";
  } else if (cfg_.material == ThermMaterialKind::PicaTpsAblator && summary_.recession_mm > 1.0) {
    summary_.regime_label = "ENDOTHERMIC PYROLYSIS & CHARRING";
    summary_.outcome = "PICA TPS ABLATING AT >2000 K WHILE HULL BACKFACE STAYS COOL!";
  } else if (cfg_.material == ThermMaterialKind::SilicaAerogelTile) {
    summary_.regime_label = "SUPER-INSULATION EQUILIBRIUM";
    summary_.outcome = "AEROGEL FRONT GLOWING WHITE-ORANGE WHILE BACKFACE STAYS ROOM TEMP!";
  } else {
    summary_.regime_label = "TRANSIENT 3D CONDUCTION";
    summary_.outcome = "3D FOURIER HEAT WAVE DIFFUSING THROUGH THERMAL SLAB";
  }
  return summary_;
}

ThermMeshData ThermalAblationShock3DSolver::buildThermalSlabMesh() const {
  // Watertight 3D cutaway thermal slab: top ablating/cratered face + bottom backface + z = 0 thermal cross-section wall!
  ThermMeshData out{};
  const bool cut = cfg_.cutaway_mode;
  const int iz_max = cut ? (kNZ / 2) : (kNZ - 1);
  const int nz = iz_max + 1;
  const double half_s = 0.5 * kSlabSpanM;
  const double dx = kSlabSpanM / static_cast<double>(kNX - 1);
  const double t_vis = slabVisualThicknessM();
  const double thick_m = cfg_.thickness_mm * 1e-3;
  auto tidx = [](int iy, int ix, int iz) noexcept -> int { return (iy * kNX + ix) * kNZ + iz; };

  auto topHeight = [&](int ix, int iz) -> double {
    const double rec_frac = std::clamp(recess_[ix * kNZ + iz] / std::max(0.004, thick_m), 0.0, 0.98);
    return kSlabBaseY + t_vis * (1.0 - rec_frac);
  };

  // 1. Top Hot Face (recedes dynamically into an ablation/melting crater!)
  {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int ix = 0; ix < kNX; ++ix) {
      const double wx = -half_s + static_cast<double>(ix) * dx;
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        const double ty = topHeight(ix, iz);
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(static_cast<float>(ty));
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(0.0f); out.normals.push_back(+1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kNX - 1));
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kNZ - 1));
        float r, g, b;
        tempToRgb(temp_[tidx(kNY - 1, ix, iz)], char_frac_[ix * kNZ + iz] > 0.25, r, g, b);
        out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int ix = 0; ix < kNX - 1; ++ix) {
      for (int iz = 0; iz < iz_max; ++iz) {
        if (burned_cell_[ix * (kNZ - 1) + iz] != 0u) continue;
        const std::uint32_t a = base + static_cast<std::uint32_t>(ix) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u, c = a + st_z, d = c + 1u;
        out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
      }
    }
  }

  // 2. Bottom Protected Backface (y = kSlabBaseY)
  {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int ix = 0; ix < kNX; ++ix) {
      const double wx = -half_s + static_cast<double>(ix) * dx;
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(static_cast<float>(kSlabBaseY));
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(0.0f); out.normals.push_back(-1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kNX - 1));
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kNZ - 1));
        float r, g, b;
        tempToRgb(temp_[tidx(0, ix, iz)], false, r, g, b);
        out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int ix = 0; ix < kNX - 1; ++ix) {
      for (int iz = 0; iz < iz_max; ++iz) {
        if (burned_cell_[ix * (kNZ - 1) + iz] != 0u) continue;
        const std::uint32_t a = base + static_cast<std::uint32_t>(ix) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u, c = a + st_z, d = c + 1u;
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
      }
    }
  }

  // 3. Front Cross-Section Wall (at z = iz_max -- exposes the FULL 10-layer 3D temperature isotherm gradient!)
  {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double wz = -half_s + static_cast<double>(iz_max) * dx;
    for (int iy = 0; iy < kNY; ++iy) {
      const double fy = static_cast<double>(iy) / static_cast<double>(kNY - 1);
      for (int ix = 0; ix < kNX; ++ix) {
        const double wx = -half_s + static_cast<double>(ix) * dx;
        const double ty = kSlabBaseY + fy * (topHeight(ix, iz_max) - kSlabBaseY);
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(static_cast<float>(ty));
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
        out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kNX - 1));
        out.uvs.push_back(static_cast<float>(fy));
        float r, g, b;
        tempToRgb(temp_[tidx(iy, ix, iz_max)], iy >= kNY - 2 && char_frac_[ix * kNZ + iz_max] > 0.35, r, g, b);
        out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
      }
    }
    const std::uint32_t st_x = static_cast<std::uint32_t>(kNX);
    for (int iy = 0; iy < kNY - 1; ++iy) {
      for (int ix = 0; ix < kNX - 1; ++ix) {
        if (burned_cell_[ix * (kNZ - 1) + std::max(0, iz_max - 1)] != 0u) continue;
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy) * st_x + static_cast<std::uint32_t>(ix);
        const std::uint32_t b = a + 1u, c = a + st_x, d = c + 1u;
        out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
      }
    }
  }

  // 4. Left (-X) and Right (+X) Side Walls so slab reads as a solid 3D engineering block!
  for (int side : {0, kNX - 1}) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double wx = -half_s + static_cast<double>(side) * dx;
    const float nx = (side == 0) ? -1.0f : +1.0f;
    for (int iy = 0; iy < kNY; ++iy) {
      const double fy = static_cast<double>(iy) / static_cast<double>(kNY - 1);
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        const double ty = kSlabBaseY + fy * (topHeight(side, iz) - kSlabBaseY);
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(static_cast<float>(ty));
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(nx); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kNZ - 1));
        out.uvs.push_back(static_cast<float>(fy));
        float r, g, b;
        tempToRgb(temp_[tidx(iy, side, iz)], false, r, g, b);
        out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kNY - 1; ++iy) {
      for (int iz = 0; iz < iz_max; ++iz) {
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u, c = a + st_z, d = c + 1u;
        if (side == 0) {
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        }
      }
    }
  }
  return out;
}

std::string ThermalAblationShock3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_s\":" << std::setprecision(2) << summary_.sim_time_s << ","
     << std::setprecision(1)
     << "\"material_name\":\"" << summary_.material_name << "\","
     << "\"regime_label\":\"" << summary_.regime_label << "\","
     << "\"heat_flux_mw_m2\":" << summary_.heat_flux_mw_m2 << ","
     << "\"thickness_mm\":" << summary_.thickness_mm << ","
     << "\"front_temp_k\":" << summary_.front_temp_k << ","
     << "\"back_temp_k\":" << summary_.back_temp_k << ","
     << "\"max_grad_k_mm\":" << summary_.max_grad_k_mm << ","
     << "\"recession_mm\":" << summary_.recession_mm << ","
     << "\"mass_ablated_pct\":" << summary_.mass_ablated_pct << ","
     << "\"thermal_stress_mpa\":" << summary_.thermal_stress_mpa << ","
     << "\"fracture_strength_mpa\":" << summary_.fracture_strength_mpa << ","
     << "\"hasselman_ratio\":" << std::setprecision(2) << summary_.hasselman_ratio << ","
     << "\"crack_count\":" << summary_.crack_count << ","
     << "\"burned_through\":" << (summary_.burned_through ? "true" : "false") << ","
     << "\"thermal_shock_cracked\":" << (summary_.thermal_shock_cracked ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string ThermalAblationShock3DSolver::tempHistoryJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1) << "{\"pts\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) os << ",";
    os << "[" << std::setprecision(2) << history_[i].time_s << "," << std::setprecision(0)
       << history_[i].front_temp_k << "," << history_[i].back_temp_k << "," << std::setprecision(1)
       << history_[i].recession_mm << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
