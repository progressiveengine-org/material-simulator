// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/building_izba_collapse_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

BuildingSystemType parseBuildingSystemType(std::string_view name) noexcept {
  if (name == "brick" || name == "masonry") return BuildingSystemType::BrickMasonryHouse;
  if (name == "balcony" || name == "slab" || name == "rc") return BuildingSystemType::RcBalconyAndSlabs;
  if (name == "highrise" || name == "demolition" || name == "collapse") return BuildingSystemType::HighRiseDemolition;
  return BuildingSystemType::TimberIzbaLogCabin;
}

SoilProfileType parseSoilProfileType(std::string_view name) noexcept {
  if (name == "sand") return SoilProfileType::DenseSand;
  if (name == "peat" || name == "bog") return SoilProfileType::PeatBog;
  if (name == "bedrock" || name == "rock") return SoilProfileType::Bedrock;
  return SoilProfileType::SoftClay;
}

double BuildingIzbaCollapse3DSolver::analyticalEurocode7PileCapacityKn(
    SoilProfileType soil, double diameter_m, double length_m) noexcept {
  constexpr double kPi = 3.14159265358979323846;
  const double d = std::clamp(diameter_m, 0.15, 1.5);
  const double L = std::clamp(length_m, 1.0, 30.0);
  double qs_kpa = 45.0;   // unit shaft friction
  double qb_kpa = 850.0;  // unit end bearing
  switch (soil) {
    case SoilProfileType::DenseSand: qs_kpa = 72.0; qb_kpa = 2400.0; break;
    case SoilProfileType::SoftClay:  qs_kpa = 28.0; qb_kpa = 480.0;  break;
    case SoilProfileType::PeatBog:   qs_kpa = 10.0; qb_kpa = 140.0;  break;
    case SoilProfileType::Bedrock:   qs_kpa = 180.0; qb_kpa = 8500.0; break;
  }
  const double a_base = 0.25 * kPi * d * d;
  const double a_shaft = kPi * d * L;
  return qs_kpa * a_shaft + qb_kpa * a_base;
}

double BuildingIzbaCollapse3DSolver::analyticalHankinsonTimberMpa(
    double f0_mpa, double f90_mpa, double theta_deg) noexcept {
  const double rad = std::clamp(theta_deg, 0.0, 90.0) * (3.14159265358979323846 / 180.0);
  const double s = std::sin(rad);
  const double c = std::cos(rad);
  return (f0_mpa * f90_mpa) / std::max(1e-6, f0_mpa * s * s + f90_mpa * c * c);
}

BuildingIzbaCollapse3DSolver::BuildingIzbaCollapse3DSolver(const BuildingIzbaConfig& cfg) {
  configure(cfg);
}

void BuildingIzbaCollapse3DSolver::configure(const BuildingIzbaConfig& cfg) {
  cfg_ = cfg;
  cfg_.stories = std::clamp(cfg_.stories, 1, 6);
  cfg_.pile_count = std::clamp(cfg_.pile_count, 2, 12);
  cfg_.pile_length_m = std::clamp(cfg_.pile_length_m, 1.5, 18.0);
  cfg_.balcony_slab_mm = std::clamp(cfg_.balcony_slab_mm, 80.0, 350.0);
  cfg_.snow_live_kpa = std::clamp(cfg_.snow_live_kpa, 0.0, 30.0);
  cfg_.seismic_pga_g = std::clamp(cfg_.seismic_pga_g, 0.0, 1.4);
  reset();
}

void BuildingIzbaCollapse3DSolver::updateLiveLoading(
    double snow_live_kpa, double seismic_pga_g, double balcony_slab_mm) {
  cfg_.snow_live_kpa = std::clamp(snow_live_kpa, 0.0, 30.0);
  cfg_.seismic_pga_g = std::clamp(seismic_pga_g, 0.0, 1.4);
  cfg_.balcony_slab_mm = std::clamp(balcony_slab_mm, 80.0, 350.0);
  for (auto& b : blocks_) {
    if (b.kind == 2 && !b.collapsed) {
      b.sy = std::clamp(cfg_.balcony_slab_mm / 1000.0, 0.08, 0.35);
    }
  }
}

void BuildingIzbaCollapse3DSolver::reset() {
  time_s_ = 0.0;
  demolition_triggered_ = false;
  summary_ = {};
  buildStructure();
}

void BuildingIzbaCollapse3DSolver::buildStructure() {
  blocks_.clear();
  int id = 0;

  // 1. Eurocode 7 Foundation Piles below y = 0.0
  const int np = cfg_.pile_count;
  const double pile_vis_h = std::clamp(cfg_.pile_length_m * 0.25, 0.5, 2.4);
  for (int i = 0; i < np; ++i) {
    const double u = (np > 1) ? (static_cast<double>(i) / static_cast<double>(np - 1) - 0.5) : 0.0;
    const double z_side = (i % 2 == 0) ? -1.4 : 1.4;
    StructureBlock3D p{};
    p.id = id++;
    p.kind = 0;
    p.floor_idx = -1;
    p.x = u * 4.4;
    p.y = -0.5 * pile_vis_h;
    p.z = z_side;
    p.sx = 0.34;
    p.sy = pile_vis_h;
    p.sz = 0.34;
    blocks_.push_back(p);
  }

  const double slab_h = cfg_.balcony_slab_mm / 1000.0;

  if (cfg_.system == BuildingSystemType::TimberIzbaLogCabin) {
    // Interlocking horizontal pine logs (7 courses) + pitched roof rafters
    const int courses = 5 + cfg_.stories;
    for (int c = 0; c < courses; ++c) {
      const double y = 0.16 + c * 0.30;
      for (int side = 0; side < 4; ++side) {
        StructureBlock3D log{};
        log.id = id++;
        log.kind = 1;
        log.floor_idx = c / 3;
        if (side == 0 || side == 1) {
          log.x = 0.0;
          log.y = y;
          log.z = (side == 0) ? -1.6 : 1.6;
          log.sx = 4.6; log.sy = 0.26; log.sz = 0.26;
        } else {
          log.x = (side == 2) ? -2.0 : 2.0;
          log.y = y + 0.13;
          log.z = 0.0;
          log.sx = 0.26; log.sy = 0.26; log.sz = 3.6;
        }
        blocks_.push_back(log);
      }
    }
    // Pitched Izba Roof Slopes
    const double roof_y = 0.30 + courses * 0.30;
    for (int s = 0; s < 2; ++s) {
      StructureBlock3D rf{};
      rf.id = id++;
      rf.kind = 3;
      rf.floor_idx = cfg_.stories;
      rf.x = 0.0;
      rf.y = roof_y + 0.45;
      rf.z = (s == 0) ? -1.05 : 1.05;
      rf.rx = (s == 0) ? 0.55 : -0.55;
      rf.sx = 5.1; rf.sy = 0.16; rf.sz = 2.3;
      blocks_.push_back(rf);
    }
  } else if (cfg_.system == BuildingSystemType::RcBalconyAndSlabs) {
    // RC Frame with prominent Cantilever Balcony extending to +x = +3.3 m
    for (int fl = 0; fl < cfg_.stories; ++fl) {
      const double y_base = fl * 1.45;
      for (int cx = 0; cx < 3; ++cx) {
        for (int cz = 0; cz < 2; ++cz) {
          StructureBlock3D col{};
          col.id = id++;
          col.kind = 1;
          col.floor_idx = fl;
          col.x = -2.2 + cx * 1.9;
          col.y = y_base + 0.65;
          col.z = (cz == 0) ? -1.4 : 1.4;
          col.sx = 0.32; col.sy = 1.28; col.sz = 0.32;
          blocks_.push_back(col);
        }
      }
      // Main Floor Slab
      StructureBlock3D main_slab{};
      main_slab.id = id++;
      main_slab.kind = 2;
      main_slab.floor_idx = fl;
      main_slab.x = -0.3;
      main_slab.y = y_base + 1.35;
      main_slab.z = 0.0;
      main_slab.sx = 4.2; main_slab.sy = slab_h; main_slab.sz = 3.2;
      blocks_.push_back(main_slab);

      // Cantilever Balcony Slab (+1.85 m overhang!)
      StructureBlock3D balc{};
      balc.id = id++;
      balc.kind = 2;
      balc.floor_idx = fl;
      balc.x = 2.75;
      balc.y = y_base + 1.35;
      balc.z = 0.0;
      balc.sx = 1.90; balc.sy = slab_h; balc.sz = 2.6;
      blocks_.push_back(balc);
    }
  } else {
    // Brick Masonry House OR 5-Story High-Rise Progressive Demolition Frame
    const int n_floors = (cfg_.system == BuildingSystemType::HighRiseDemolition) ? std::max(4, cfg_.stories) : cfg_.stories;
    for (int fl = 0; fl < n_floors; ++fl) {
      const double y_base = fl * 1.35;
      const int n_cols = (cfg_.system == BuildingSystemType::BrickMasonryHouse) ? 5 : 4;
      for (int cx = 0; cx < n_cols; ++cx) {
        const double x = -2.2 + static_cast<double>(cx) * (4.4 / std::max(1, n_cols - 1));
        for (int cz = 0; cz < 2; ++cz) {
          StructureBlock3D c{};
          c.id = id++;
          c.kind = 1;
          c.floor_idx = fl;
          c.x = x;
          c.y = y_base + 0.60;
          c.z = (cz == 0) ? -1.4 : 1.4;
          c.sx = (cfg_.system == BuildingSystemType::BrickMasonryHouse) ? 0.85 : 0.34;
          c.sy = 1.15;
          c.sz = 0.32;
          blocks_.push_back(c);
        }
      }
      StructureBlock3D slab{};
      slab.id = id++;
      slab.kind = 2;
      slab.floor_idx = fl;
      slab.x = 0.0;
      slab.y = y_base + 1.25;
      slab.z = 0.0;
      slab.sx = 5.0; slab.sy = slab_h; slab.sz = 3.2;
      blocks_.push_back(slab);
    }
  }
  summary_.total_blocks = static_cast<int>(blocks_.size());
  summary_.intact_blocks = summary_.total_blocks;
}

bool BuildingIzbaCollapse3DSolver::demolishElement(int block_id) {
  for (auto& b : blocks_) {
    if (b.id == block_id && !b.removed_by_user) {
      b.removed_by_user = true;
      b.collapsed = true;
      b.damage_01 = 1.0;
      demolition_triggered_ = true;
      return true;
    }
  }
  return false;
}

void BuildingIzbaCollapse3DSolver::triggerColumnDemolition() {
  demolition_triggered_ = true;
  // Remove ground-floor load-bearing columns on right side (+x > 0) to trigger true progressive collapse
  for (auto& b : blocks_) {
    if (b.kind == 1 && b.floor_idx == 0 && b.x >= 0.0) {
      b.removed_by_user = true;
      b.collapsed = true;
      b.damage_01 = 1.0;
      b.vx = 1.8;
      b.vy = -0.5;
    }
  }
}

BuildingIzbaSummary BuildingIzbaCollapse3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.06);
  time_s_ += dt;

  // 1. Eurocode 7 Pile Foundation Capacity & Settlement
  const double one_pile_kn = analyticalEurocode7PileCapacityKn(cfg_.soil, 0.35, cfg_.pile_length_m);
  int intact_piles = 0;
  int intact_ground_cols = 0;
  int total_ground_cols = 0;
  for (const auto& b : blocks_) {
    if (b.kind == 0 && !b.collapsed && !b.removed_by_user) ++intact_piles;
    if (b.kind == 1 && b.floor_idx == 0) {
      ++total_ground_cols;
      if (!b.collapsed && !b.removed_by_user) ++intact_ground_cols;
    }
  }
  const double total_pile_cap = one_pile_kn * std::max(0, intact_piles);
  const double area_m2 = 24.0;
  const double unit_dead_kpa = (cfg_.system == BuildingSystemType::TimberIzbaLogCabin) ? 3.2 : 8.5;
  const double total_w_kn = area_m2 * (unit_dead_kpa * cfg_.stories + cfg_.snow_live_kpa * 2.2);
  const double soil_sf = total_pile_cap / std::max(10.0, total_w_kn);
  const double settlement_mm = (total_w_kn / std::max(10.0, total_pile_cap)) *
                               (cfg_.soil == SoilProfileType::PeatBog ? 85.0 :
                                (cfg_.soil == SoilProfileType::SoftClay ? 32.0 : 8.0));

  // 2. Cantilever Balcony Hogging Moment & Eurocode 2 Slab Resistance
  const double L_balc = 1.90;
  const double q_balc = (25.0 * (cfg_.balcony_slab_mm * 0.001) + cfg_.snow_live_kpa * 1.4) * (1.0 + cfg_.seismic_pga_g);
  const double m_hog_knm = 0.5 * q_balc * L_balc * L_balc * 2.6;
  // RC moment capacity scales as d^2 (effective depth d = h - 35 mm)
  const double d_eff_m = std::max(0.04, cfg_.balcony_slab_mm * 0.001 - 0.035);
  const double m_cap_knm = 1480.0 * d_eff_m * d_eff_m * 2.6;
  const double balc_sf = m_cap_knm / std::max(1.0, m_hog_knm);

  // 3. Evaluate progressive load redistribution & 6-DOF pancake collapse
  const double col_loss_ratio = (total_ground_cols > 0)
      ? (1.0 - static_cast<double>(intact_ground_cols) / static_cast<double>(total_ground_cols))
      : 1.0;
  const double seismic_amp = 1.0 + 2.4 * cfg_.seismic_pga_g;
  const double sway_x = (cfg_.seismic_pga_g > 0.01) ? (0.045 * cfg_.seismic_pga_g * std::sin(time_s_ * 14.0)) : 0.0;

  double min_sf = std::min(soil_sf, balc_sf);
  int collapsed = 0;
  int newly_collapsed = 0;

  for (auto& b : blocks_) {
    if (b.removed_by_user) {
      ++collapsed;
      continue;
    }
    if (b.collapsed) {
      b.vy -= 9.81 * dt;
      b.x += b.vx * dt;
      b.y += b.vy * dt;
      b.z += b.vz * dt;
      b.rx += (b.kind == 2 ? 1.8 : 3.2) * dt;
      b.rz += (b.x >= 0.0 ? -2.4 : 2.1) * dt;
      const double floor_y = 0.14 + 0.08 * (b.id % 4);
      if (b.y < floor_y) {
        b.y = floor_y;
        b.vy = -b.vy * 0.18;
        b.vx *= 0.65;
        b.vz *= 0.65;
      }
      ++collapsed;
      continue;
    }

    double sf = 3.0;
    if (b.kind == 0) {
      sf = soil_sf / seismic_amp;
    } else if (b.kind == 2 && b.x > 1.5) {
      sf = balc_sf / seismic_amp;
    } else {
      // Load redistribution when adjacent columns fail (dynamic amplification 1.85x!)
      const double redistr = 1.0 + col_loss_ratio * 2.8 + (demolition_triggered_ && b.x >= -0.2 ? 2.1 : 0.0);
      const double mat_strength = (cfg_.system == BuildingSystemType::TimberIzbaLogCabin)
          ? analyticalHankinsonTimberMpa(24.0, 4.5, 18.0) / 14.0
          : 1.0;
      const double base_sf = (2.8 * mat_strength) / (seismic_amp * (1.0 + cfg_.snow_live_kpa / 16.0));
      sf = base_sf / redistr;
    }

    b.safety_factor = std::clamp(sf, 0.05, 10.0);
    b.load_kn = total_w_kn / std::max(1, static_cast<int>(blocks_.size())) * (3.0 / std::max(0.2, b.safety_factor));
    min_sf = std::min(min_sf, b.safety_factor);

    if (b.kind != 0 && sway_x != 0.0) {
      b.x += sway_x * (b.floor_idx + 1) * dt * 6.0;
    }

    if (b.safety_factor < 1.0) {
      b.damage_01 = std::min(1.0, b.damage_01 + (1.0 - b.safety_factor) * dt * 2.4);
      if (b.damage_01 >= 0.95) {
        b.collapsed = true;
        b.vx = (b.x >= 0.0 ? 0.9 : -0.6) + 0.4 * cfg_.seismic_pga_g;
        b.vy = -0.3;
        b.vz = (b.z >= 0.0 ? 0.4 : -0.4);
        ++newly_collapsed;
        ++collapsed;
      }
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.total_blocks = static_cast<int>(blocks_.size());
  summary_.collapsed_blocks = collapsed;
  summary_.intact_blocks = summary_.total_blocks - collapsed;
  summary_.total_weight_kn = total_w_kn;
  summary_.pile_capacity_kn = total_pile_cap;
  summary_.pile_settlement_mm = settlement_mm;
  summary_.min_safety_factor = std::clamp(min_sf, 0.05, 10.0);
  summary_.balcony_hogging_knm = m_hog_knm;
  summary_.punching_util_01 = std::clamp(m_hog_knm / std::max(1.0, m_cap_knm), 0.0, 2.5);
  summary_.rebar_pullout_kn = (collapsed > 0) ? (42.0 * std::min(12, collapsed)) : 0.0;
  summary_.progressive_collapse = (collapsed >= 3);
  summary_.fracture_impulse = (newly_collapsed > 0) ? std::min(1.0, 0.3 + 0.14 * newly_collapsed) : 0.0;
  summary_.modal_freq_hz = (cfg_.system == BuildingSystemType::TimberIzbaLogCabin) ? 95.0 : 145.0;
  if (summary_.progressive_collapse) {
    summary_.status = "PROGRESSIVE PANCAKE COLLAPSE IN PROGRESS";
  } else if (min_sf < 1.0) {
    summary_.status = "CRITICAL OVERLOAD — CRACKING / YIELDING";
  } else if (min_sf < 1.5) {
    summary_.status = "LOW SAFETY MARGIN (EUROCODE WARNING)";
  } else {
    summary_.status = "STRUCTURALLY STABLE (EUROCODE PASS)";
  }
  return summary_;
}

std::string BuildingIzbaCollapse3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"system\":%d,\"soil\":%d,\"total_blocks\":%d,\"intact\":%d,\"collapsed\":%d,"
      "\"weight_kn\":%.1f,\"pile_cap_kn\":%.1f,\"settlement_mm\":%.1f,\"min_sf\":%.2f,"
      "\"balcony_m_knm\":%.1f,\"punching_util\":%.2f,\"rebar_pullout_kn\":%.1f,"
      "\"modal_freq_hz\":%.1f,\"fracture_impulse\":%.3f,\"progressive_collapse\":%s,\"status\":\"%s\"}",
      static_cast<int>(cfg_.system),
      static_cast<int>(cfg_.soil),
      summary_.total_blocks,
      summary_.intact_blocks,
      summary_.collapsed_blocks,
      summary_.total_weight_kn,
      summary_.pile_capacity_kn,
      summary_.pile_settlement_mm,
      summary_.min_safety_factor,
      summary_.balcony_hogging_knm,
      summary_.punching_util_01,
      summary_.rebar_pullout_kn,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.progressive_collapse ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
