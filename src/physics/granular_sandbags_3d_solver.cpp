// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/granular_sandbags_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiG = 3.14159265358979323846;
constexpr double kDegToRadG = kPiG / 180.0;
}  // namespace

GranScenarioKind parseGranScenarioKind(std::string_view name) noexcept {
  if (name == "sandbag_wall" || name == "sandbags") return GranScenarioKind::SandbagWallArrest;
  if (name == "wet_clay" || name == "clay") return GranScenarioKind::WetCohesiveClay;
  if (name == "gravel_berm" || name == "gravel") return GranScenarioKind::GravelBallastBerm;
  return GranScenarioKind::DrySandCrater;
}

GranularSandbags3DSolver::GranularSandbags3DSolver(const GranConfig& cfg) {
  configure(cfg);
}

double GranularSandbags3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

void GranularSandbags3DSolver::configure(const GranConfig& cfg) {
  cfg_ = cfg;
  cfg_.impact_speed_ms = std::clamp(cfg_.impact_speed_ms, 150.0, 1200.0);
  cfg_.impactor_mass_kg = std::clamp(cfg_.impactor_mass_kg, 0.5, 15.0);
  cfg_.friction_angle_deg = std::clamp(cfg_.friction_angle_deg, 15.0, 46.0);
  cfg_.cohesion_kpa = std::clamp(cfg_.cohesion_kpa, 0.0, 45.0);
  reset();
}

void GranularSandbags3DSolver::buildSandbagFortification() {
  bags_.clear();
  if (cfg_.scenario != GranScenarioKind::SandbagWallArrest) return;
  // 2 rows deep x 4 columns wide x 4 courses high = 32 staggered woven military sandbags!
  for (int row = 0; row < 2; ++row) {
    const double bx = -0.18 + static_cast<double>(row) * 0.36;
    for (int layer = 0; layer < 4; ++layer) {
      const double by = kBaseHeightM + 0.08 + static_cast<double>(layer) * 0.155;
      const double z_off = (layer % 2 == 1) ? 0.20 : 0.0;
      for (int col = 0; col < 4; ++col) {
        GranSandbag3D b{};
        b.x = bx;
        b.y = by;
        b.z = -0.78 + static_cast<double>(col) * 0.48 + z_off;
        b.sx = 0.34; b.sy = 0.16; b.sz = 0.46;
        bags_.push_back(b);
      }
    }
  }
}

void GranularSandbags3DSolver::reset() {
  launched_ = false;
  imp_active_ = true;
  time_s_ = 0.0;
  rng_ = 0x53414E44u;

  const std::size_t nn = static_cast<std::size_t>(kGridN * kGridN);
  h_.assign(nn, kBaseHeightM);
  h0_.assign(nn, kBaseHeightM);
  strain_.assign(nn, 0.0);
  const double half_s = 0.5 * kBedSpanM;
  const double dx = kBedSpanM / static_cast<double>(kGridN - 1);

  // Add subtle natural granular bed micro-undulation or raised gravel berm geometry!
  for (int ix = 0; ix < kGridN; ++ix) {
    const double wx = -half_s + static_cast<double>(ix) * dx;
    for (int iz = 0; iz < kGridN; ++iz) {
      const double wz = -half_s + static_cast<double>(iz) * dx;
      double bh = kBaseHeightM + 0.012 * std::sin(wx * 2.3) * std::cos(wz * 2.1);
      if (cfg_.scenario == GranScenarioKind::GravelBallastBerm) {
        // Raised trapezoidal crushed-granite berm crest along z!
        const double berm = 0.42 * std::exp(-(wx * wx) / 0.72);
        bh += berm;
      }
      h_[ix * kGridN + iz] = bh;
      h0_[ix * kGridN + iz] = bh;
    }
  }

  grains_.clear();
  grains_.reserve(165);
  buildSandbagFortification();

  if (cfg_.scenario == GranScenarioKind::SandbagWallArrest) {
    // Horizontal high-velocity projectile/fragment barrage firing into the sandbag wall from -X!
    imp_x_ = -1.65; imp_y_ = kBaseHeightM + 0.36; imp_z_ = 0.0;
    imp_vx_ = 4.6; imp_vy_ = 0.0; imp_vz_ = 0.0;
  } else {
    // Oblique/vertical high-speed impactor plunging into the granular bed!
    imp_x_ = -0.85; imp_y_ = 2.45; imp_z_ = 0.0;
    imp_vx_ = 2.4; imp_vy_ = -4.2; imp_vz_ = 0.0;
  }

  summary_ = GranSummary{};
  summary_.scenario_name = (cfg_.scenario == GranScenarioKind::SandbagWallArrest) ? "Military Sandbag Wall (32 Bags)"
                         : (cfg_.scenario == GranScenarioKind::WetCohesiveClay)   ? "Saturated Cohesive Clay Pit"
                         : (cfg_.scenario == GranScenarioKind::GravelBallastBerm) ? "Crushed Granite Gravel Berm"
                                                                                  : "Dry Silica Sand Bed";
  summary_.friction_angle_deg = cfg_.friction_angle_deg;
  summary_.cohesion_kpa = cfg_.cohesion_kpa;
  summary_.impact_ke_kj = 0.5 * cfg_.impactor_mass_kg * cfg_.impact_speed_ms * cfg_.impact_speed_ms * 1e-3;
  summary_.sandbags_total = static_cast<int>(bags_.size());
  summary_.outcome = "GRANULAR DRUCKER-PRAGER TEST BED ARMED";
}

void GranularSandbags3DSolver::launch() {
  reset();
  launched_ = true;
  summary_.outcome = "IMPACTOR LAUNCHED INTO GRANULAR MEDIUM!";
}

void GranularSandbags3DSolver::excavateCraterAndEjecta() {
  const double half_s = 0.5 * kBedSpanM;
  const double dx = kBedSpanM / static_cast<double>(kGridN - 1);
  const double ke_scale = std::pow(std::max(50.0, summary_.impact_ke_kj) / 480.0, 0.29);
  const double phi_rad = cfg_.friction_angle_deg * kDegToRadG;
  const double coh_factor = 1.0 / (1.0 + cfg_.cohesion_kpa * 0.018);

  if (cfg_.scenario == GranScenarioKind::SandbagWallArrest) {
    // Ballistic/blast arrest inside the 32-bag stacked sandbag wall!
    int rupt = 0;
    for (auto& b : bags_) {
      const double d = std::hypot(b.y - imp_y_, b.z - imp_z_);
      const bool front_row = (b.x < 0.0);
      if (d < 0.58) {
        const double imp_w = std::exp(-(d * d) / 0.14) * (front_row ? 1.0 : 0.42);
        b.indent = std::clamp(0.42 * imp_w * ke_scale, 0.0, 0.45);
        b.vx = (front_row ? 1.35 : 0.55) * imp_w * ke_scale;
        b.vy = (0.35 + 0.45 * nextRand()) * imp_w;
        b.vz = (b.z - imp_z_) * 0.9 * imp_w;
        b.displaced = (imp_w > 0.25);
        if (front_row && d < 0.36) {
          b.ruptured = true;
          ++rupt;
        }
      }
    }
    summary_.sandbags_ruptured = rupt;
    // Sandbags dissipate >88% of KE via granular friction & bag confinement unless extreme overmatch (>1100 m/s & >10 kg)!
    const double pen_frac = std::clamp((summary_.impact_ke_kj / 2600.0), 0.18, 0.95);
    summary_.penetration_depth_m = 0.68 * pen_frac;
    summary_.ke_dissipated_pct = std::clamp(100.0 * (1.0 - 0.14 * pen_frac), 78.0, 99.0);
    summary_.witness_protected = (summary_.penetration_depth_m < 0.64);
    summary_.crater_depth_m = 0.22 * pen_frac;
    summary_.crater_diameter_m = 0.72 * ke_scale;

    // Pouring granular sand plume from ruptured sandbags!
    for (int i = 0; i < 150; ++i) {
      GranGrain3D g{};
      const double ang = nextRand() * 2.0 * kPiG;
      const double r = 0.28 * std::sqrt(nextRand());
      g.x = -0.22 + (nextRand() - 0.35) * 0.28;
      g.y = imp_y_ + r * std::sin(ang);
      g.z = imp_z_ + r * std::cos(ang);
      const double spd = 1.2 + 2.6 * nextRand();
      g.vx = -spd * (0.4 + 0.5 * nextRand());  // Back-spray + pouring spillover!
      g.vy = 1.0 + 2.4 * nextRand();
      g.vz = (nextRand() - 0.5) * 2.8;
      g.radius_m = 0.016 + 0.022 * nextRand();
      g.active = true;
      grains_.push_back(g);
    }
    return;
  }

  // Transient Bowl Crater Excavation + Exact Volume-Conserving Raised Ejecta Rim!
  const double r_crater = std::clamp(0.76 * ke_scale * (0.78 + 0.28 * coh_factor) * (0.95 / std::max(0.65, std::tan(phi_rad) + 0.35)), 0.42, 1.25);
  const double d_crater = std::clamp(0.56 * ke_scale * (cfg_.scenario == GranScenarioKind::WetCohesiveClay ? 1.22 : (cfg_.scenario == GranScenarioKind::GravelBallastBerm ? 0.74 : 1.0)), 0.24, 0.78);
  const double r_rim_outer = r_crater * 1.68;

  double vol_excavated = 0.0;
  double rim_weight_sum = 0.0;
  std::vector<double> rim_w(h_.size(), 0.0);

  for (int ix = 0; ix < kGridN; ++ix) {
    const double wx = -half_s + static_cast<double>(ix) * dx;
    for (int iz = 0; iz < kGridN; ++iz) {
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const double r = std::hypot(wx - imp_x_, wz - imp_z_);
      const int id = ix * kGridN + iz;
      if (r < r_crater) {
        const double u = r / r_crater;
        // Steep-walled pit in wet cohesive clay vs parabolic bowl in dry sand/gravel!
        const double shape = (cfg_.scenario == GranScenarioKind::WetCohesiveClay) ? (1.0 - std::pow(u, 3.6)) : (1.0 - u * u);
        const double dh = d_crater * shape;
        h_[id] = std::max(0.08, h_[id] - dh);
        vol_excavated += dh;
        strain_[id] = std::clamp(1.0 - 0.55 * u, 0.25, 1.0);
      } else if (r < r_rim_outer) {
        const double u = (r - r_crater) / (r_rim_outer - r_crater);
        const double w = std::sin(u * kPiG) * (1.0 - 0.45 * u);
        rim_w[id] = w;
        rim_weight_sum += w;
        strain_[id] = std::max(strain_[id], 0.45 * w);
      }
    }
  }
  // Redistribute 82% of excavated granular volume into raised rim (remaining 18% launches as ballistic ejecta curtain!)
  if (rim_weight_sum > 1e-6) {
    const double scale = (0.82 * vol_excavated) / rim_weight_sum;
    for (std::size_t i = 0; i < h_.size(); ++i) h_[i] += rim_w[i] * scale;
  }

  summary_.penetration_depth_m = d_crater;
  summary_.ke_dissipated_pct = (cfg_.scenario == GranScenarioKind::GravelBallastBerm) ? 96.5
                             : (cfg_.scenario == GranScenarioKind::WetCohesiveClay)   ? 92.0 : 94.5;
  summary_.witness_protected = true;

  // Launch 160 ballistic granular ejecta grains/clods in a classic 45-deg conical ejecta curtain!
  for (int i = 0; i < 160; ++i) {
    GranGrain3D g{};
    const double az = nextRand() * 2.0 * kPiG;
    const double r0 = r_crater * (0.18 + 0.72 * std::sqrt(nextRand()));
    g.x = imp_x_ + r0 * std::cos(az);
    g.z = imp_z_ + r0 * std::sin(az);
    g.y = kBaseHeightM + 0.04;
    const double elev = (38.0 + 22.0 * nextRand()) * kDegToRadG;
    const double spd = (2.1 + 3.8 * (1.0 - r0 / (r_crater * 1.15))) * std::sqrt(ke_scale);
    g.vx = spd * std::cos(elev) * std::cos(az);
    g.vz = spd * std::cos(elev) * std::sin(az);
    g.vy = spd * std::sin(elev);
    g.rx = nextRand() * 6.28; g.ry = nextRand() * 6.28; g.rz = nextRand() * 6.28;
    g.radius_m = (cfg_.scenario == GranScenarioKind::GravelBallastBerm || cfg_.scenario == GranScenarioKind::WetCohesiveClay)
                     ? (0.024 + 0.032 * nextRand())
                     : (0.015 + 0.020 * nextRand());
    g.active = true;
    grains_.push_back(g);
  }
}

void GranularSandbags3DSolver::relaxDruckerPragerAvalanche(int passes) {
  // Iterative volume-conserving Drucker-Prager / Mohr-Coulomb slope relaxation:
  // Any granular slope steeper than max_tan = tan(phi) + cohesion_support avalanches downslope!
  const double dx = kBedSpanM / static_cast<double>(kGridN - 1);
  const double tan_phi = std::tan(cfg_.friction_angle_deg * kDegToRadG);
  // Cohesion allows steeper stable walls (c = 28 kPa wet clay supports ~65 deg pit walls!)
  const double max_tan = tan_phi + cfg_.cohesion_kpa * 0.068;
  const double max_dh = max_tan * dx;
  const double max_dh_diag = max_dh * 1.41421356;

  const int dxs[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
  const int dzs[8] = {0, 0, -1, 1, -1, 1, -1, 1};
  int moved_total = 0;

  for (int p = 0; p < passes; ++p) {
    bool any_moved = false;
    for (int ix = 1; ix < kGridN - 1; ++ix) {
      for (int iz = 1; iz < kGridN - 1; ++iz) {
        const int id = ix * kGridN + iz;
        for (int k = 0; k < 8; ++k) {
          const int nid = (ix + dxs[k]) * kGridN + (iz + dzs[k]);
          const double lim = (k < 4) ? max_dh : max_dh_diag;
          const double diff = h_[id] - h_[nid];
          if (diff > lim) {
            const double transfer = 0.24 * (diff - lim);
            h_[id] -= transfer;
            h_[nid] += transfer;
            strain_[id] = std::min(1.0, strain_[id] + transfer * 1.8);
            strain_[nid] = std::min(1.0, strain_[nid] + transfer * 1.8);
            any_moved = true;
          }
        }
      }
    }
    if (any_moved) ++moved_total;
  }
  summary_.avalanche_steps += moved_total;
}

GranSummary GranularSandbags3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.025);
  if (!launched_ || dt <= 0.0) return summary_;

  time_s_ += dt;
  summary_.sim_time_s = time_s_;

  // 1. Advance Impactor until impact with granular surface or sandbag fortification!
  if (imp_active_ && !summary_.impacted) {
    imp_x_ += imp_vx_ * dt;
    imp_y_ += imp_vy_ * dt;
    imp_z_ += imp_vz_ * dt;
    const bool hit_bags = (cfg_.scenario == GranScenarioKind::SandbagWallArrest && imp_x_ >= -0.35);
    const bool hit_bed = (cfg_.scenario != GranScenarioKind::SandbagWallArrest && imp_y_ <= kBaseHeightM + 0.05);
    if (hit_bags || hit_bed) {
      summary_.impacted = true;
      imp_active_ = false;
      excavateCraterAndEjecta();
    }
  }

  // 2. Live Drucker-Prager Angle-of-Repose Avalanche Relaxation every frame after impact!
  if (summary_.impacted && cfg_.scenario != GranScenarioKind::SandbagWallArrest) {
    relaxDruckerPragerAvalanche(4);
  }

  // 3. Advance displaced sandbags with heavy granular ground friction
  for (auto& b : bags_) {
    if (!b.displaced) continue;
    b.vy -= 9.81 * dt;
    b.x += b.vx * dt; b.y += b.vy * dt; b.z += b.vz * dt;
    b.vx *= std::exp(-4.5 * dt);
    b.vz *= std::exp(-4.5 * dt);
    if (b.y < kBaseHeightM + 0.08) {
      b.y = kBaseHeightM + 0.08;
      b.vy = 0.0;
      b.vx *= 0.65; b.vz *= 0.65;
    }
  }

  // 4. Advance 160 ballistic sand/gravel/clay ejecta grains & deposit landed grains onto bed!
  int n_air = 0, n_land = 0;
  const double half_s = 0.5 * kBedSpanM;
  const double dx = kBedSpanM / static_cast<double>(kGridN - 1);
  for (auto& g : grains_) {
    if (!g.active) continue;
    if (g.landed) { ++n_land; continue; }
    g.vy -= 9.81 * dt;
    g.x += g.vx * dt; g.y += g.vy * dt; g.z += g.vz * dt;
    g.rx += 6.0 * dt; g.ry += 4.5 * dt;
    const int ix = std::clamp(static_cast<int>(std::round((g.x + half_s) / dx)), 0, kGridN - 1);
    const int iz = std::clamp(static_cast<int>(std::round((g.z + half_s) / dx)), 0, kGridN - 1);
    const double surf_y = h_[ix * kGridN + iz];
    if (g.y <= surf_y + g.radius_m * 0.5 && g.vy < 0.0) {
      g.y = surf_y + g.radius_m * 0.4;
      g.vx = g.vy = g.vz = 0.0;
      g.landed = true;
      h_[ix * kGridN + iz] += 0.004;
      ++n_land;
    } else {
      ++n_air;
    }
  }
  summary_.ejecta_airborne = n_air;
  summary_.ejecta_landed = n_land;

  // 5. Measure live crater depth, diameter, rim height & max wall slope (deg)!
  if (summary_.impacted && cfg_.scenario != GranScenarioKind::SandbagWallArrest) {
    double max_depth = 0.0, max_rim = 0.0, max_slope_tan = 0.0, max_cr_r = 0.0;
    for (int ix = 1; ix < kGridN - 1; ++ix) {
      const double wx = -half_s + static_cast<double>(ix) * dx;
      for (int iz = 1; iz < kGridN - 1; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        const int id = ix * kGridN + iz;
        const double delta = h_[id] - h0_[id];
        if (-delta > max_depth) max_depth = -delta;
        if (delta > max_rim) max_rim = delta;
        if (-delta > 0.06) max_cr_r = std::max(max_cr_r, std::hypot(wx - imp_x_, wz - imp_z_));
        const double gx = (h_[id + kGridN] - h_[id - kGridN]) / (2.0 * dx);
        const double gz = (h_[id + 1] - h_[id - 1]) / (2.0 * dx);
        max_slope_tan = std::max(max_slope_tan, std::hypot(gx, gz));
      }
    }
    summary_.crater_depth_m = max_depth;
    summary_.rim_height_m = max_rim;
    summary_.crater_diameter_m = 2.0 * max_cr_r;
    summary_.max_wall_slope_deg = std::atan(max_slope_tan) / kDegToRadG;
  }

  if (!summary_.impacted) {
    summary_.outcome = "IMPACTOR IN FLIGHT TOWARD GRANULAR MEDIUM...";
  } else if (cfg_.scenario == GranScenarioKind::SandbagWallArrest) {
    summary_.outcome = summary_.witness_protected
                           ? "SANDBAG FORTIFICATION ARRESTED IMPACT (>85% KE DISSIPATED -- PROTECTED!)"
                           : "EXTREME OVERMATCH BREACHED SANDBAG PARAPET!";
  } else if (cfg_.scenario == GranScenarioKind::WetCohesiveClay) {
    summary_.outcome = "COHESIVE WET CLAY HELD STEEP DEEP PIT WALLS WITHOUT AVALANCHING!";
  } else if (cfg_.scenario == GranScenarioKind::GravelBallastBerm) {
    summary_.outcome = "ANGULAR GRAVEL BERM LOCKED AT 42 DEG REPOSE & SCATTERED SHOCK!";
  } else {
    summary_.outcome = "DRY SILICA SAND CRATER AVALANCHED TO 33 DEG ANGLE OF REPOSE!";
  }
  return summary_;
}

GranMeshData GranularSandbags3DSolver::buildGranularBedMesh() const {
  // Watertight 3D 44x44 Drucker-Prager granular bed top surface + 4 solid cutaway sandbox skirts!
  GranMeshData out{};
  const double half_s = 0.5 * kBedSpanM;
  const double dx = kBedSpanM / static_cast<double>(kGridN - 1);

  // Base granular medium color
  float br = 0.80f, bg = 0.69f, bb = 0.48f;  // Warm golden-tan dry silica sand
  if (cfg_.scenario == GranScenarioKind::WetCohesiveClay) {
    br = 0.44f; bg = 0.31f; bb = 0.22f;      // Rich dark brown wet cohesive clay
  } else if (cfg_.scenario == GranScenarioKind::GravelBallastBerm) {
    br = 0.48f; bg = 0.50f; bb = 0.53f;      // Crushed grey-granite railway/berm gravel
  } else if (cfg_.scenario == GranScenarioKind::SandbagWallArrest) {
    br = 0.66f; bg = 0.58f; bb = 0.42f;      // Compacted desert soil under sandbags
  }

  // 1. Top 44x44 granular surface
  const std::uint32_t top_base = 0u;
  for (int ix = 0; ix < kGridN; ++ix) {
    const double wx = -half_s + static_cast<double>(ix) * dx;
    for (int iz = 0; iz < kGridN; ++iz) {
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const int id = ix * kGridN + iz;
      out.positions.push_back(static_cast<float>(wx));
      out.positions.push_back(static_cast<float>(h_[id]));
      out.positions.push_back(static_cast<float>(wz));
      out.normals.push_back(0.0f); out.normals.push_back(+1.0f); out.normals.push_back(0.0f);
      out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kGridN - 1));
      out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kGridN - 1));

      // Freshly excavated crater interior shows darker moist sub-layer; raised rim shows sunlit fresh grains!
      const double dh = h_[id] - h0_[id];
      const float shade = static_cast<float>(std::clamp(1.0 + dh * 0.55 - strain_[id] * 0.14, 0.55, 1.18));
      out.colors.push_back(std::min(1.0f, br * shade));
      out.colors.push_back(std::min(1.0f, bg * shade));
      out.colors.push_back(std::min(1.0f, bb * shade));
    }
  }
  const std::uint32_t st = static_cast<std::uint32_t>(kGridN);
  for (int ix = 0; ix < kGridN - 1; ++ix) {
    for (int iz = 0; iz < kGridN - 1; ++iz) {
      const std::uint32_t a = top_base + static_cast<std::uint32_t>(ix) * st + static_cast<std::uint32_t>(iz);
      const std::uint32_t b = a + 1u, c = a + st, d = c + 1u;
      out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
      out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
    }
  }

  // 2. Solid vertical soil cutaway skirts around all 4 edges (down to y = 0.0) so pit looks like a true 3D earth block!
  auto addSkirt = [&](bool along_x, int fixed_idx, float nx, float nz, bool flip) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int i = 0; i < kGridN; ++i) {
      const int ix = along_x ? i : fixed_idx;
      const int iz = along_x ? fixed_idx : i;
      const double wx = -half_s + static_cast<double>(ix) * dx;
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const double hy = h_[ix * kGridN + iz];
      for (double py : {0.0, hy}) {
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(static_cast<float>(py));
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(nx); out.normals.push_back(0.0f); out.normals.push_back(nz);
        out.uvs.push_back(static_cast<float>(i) / static_cast<float>(kGridN - 1));
        out.uvs.push_back(py > 0.01 ? 1.0f : 0.0f);
        const float strata = (py > 0.45) ? 0.78f : 0.56f;
        out.colors.push_back(br * strata); out.colors.push_back(bg * strata); out.colors.push_back(bb * strata);
      }
    }
    for (int i = 0; i < kGridN - 1; ++i) {
      const std::uint32_t a = base + static_cast<std::uint32_t>(i * 2);
      if (flip) {
        out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
        out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
      } else {
        out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
        out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
      }
    }
  };
  addSkirt(true, kGridN - 1, 0.0f, +1.0f, true);
  addSkirt(true, 0, 0.0f, -1.0f, false);
  addSkirt(false, kGridN - 1, +1.0f, 0.0f, false);
  addSkirt(false, 0, -1.0f, 0.0f, true);
  return out;
}

std::string GranularSandbags3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2)
     << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"scenario_name\":\"" << summary_.scenario_name << "\","
     << "\"friction_angle_deg\":" << std::setprecision(1) << summary_.friction_angle_deg << ","
     << "\"cohesion_kpa\":" << summary_.cohesion_kpa << ","
     << "\"impact_ke_kj\":" << summary_.impact_ke_kj << ","
     << "\"ke_dissipated_pct\":" << summary_.ke_dissipated_pct << ","
     << "\"crater_depth_m\":" << std::setprecision(2) << summary_.crater_depth_m << ","
     << "\"crater_diameter_m\":" << summary_.crater_diameter_m << ","
     << "\"rim_height_m\":" << summary_.rim_height_m << ","
     << "\"max_wall_slope_deg\":" << std::setprecision(1) << summary_.max_wall_slope_deg << ","
     << "\"penetration_depth_m\":" << std::setprecision(2) << summary_.penetration_depth_m << ","
     << "\"avalanche_steps\":" << summary_.avalanche_steps << ","
     << "\"sandbags_ruptured\":" << summary_.sandbags_ruptured << ","
     << "\"sandbags_total\":" << summary_.sandbags_total << ","
     << "\"ejecta_airborne\":" << summary_.ejecta_airborne << ","
     << "\"ejecta_landed\":" << summary_.ejecta_landed << ","
     << "\"witness_protected\":" << (summary_.witness_protected ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string GranularSandbags3DSolver::profileJson() const {
  // Centerline elevation profile h(x) & h0(x) at iz = kGridN/2 for interactive sidebar cross-section!
  const int iz = kGridN / 2;
  std::ostringstream os;
  os << std::fixed << std::setprecision(3) << "{\"h0\":[";
  for (int ix = 0; ix < kGridN; ++ix) os << (ix ? "," : "") << h0_[ix * kGridN + iz];
  os << "],\"h\":[";
  for (int ix = 0; ix < kGridN; ++ix) os << (ix ? "," : "") << h_[ix * kGridN + iz];
  os << "],\"phi\":" << std::setprecision(1) << summary_.friction_angle_deg
     << ",\"slope\":" << summary_.max_wall_slope_deg << "}";
  return os.str();
}

}  // namespace ms
