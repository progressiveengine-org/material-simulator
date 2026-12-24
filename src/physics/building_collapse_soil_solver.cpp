// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/building_collapse_soil_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

BuildingCollapsePreset parseBuildingCollapsePreset(std::string_view name) noexcept {
  if (name == "brick_seismic" || name == "brick") return BuildingCollapsePreset::BrickHouseSeismic;
  if (name == "timber_soil" || name == "cabin") return BuildingCollapsePreset::TimberCabinSnowSoil;
  if (name == "bridge_liquefaction" || name == "bridge") return BuildingCollapsePreset::BridgeLiquefaction;
  return BuildingCollapsePreset::SkyscraperPancake;
}

BuildingCollapseSoilSolver::BuildingCollapseSoilSolver(const BuildingCollapseConfig& cfg) : cfg_(cfg) {
  reset();
}

void BuildingCollapseSoilSolver::configure(const BuildingCollapseConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void BuildingCollapseSoilSolver::knockoutMember(int member_id) {
  for (auto& m : mems_) {
    if (m.id == member_id) {
      m.knocked_out = true;
      m.collapsed = true;
      m.damage = 1.0;
    }
  }
}

void BuildingCollapseSoilSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  mems_.clear();
  int id = 0;

  // Foundation piles in Cam-Clay / sand soil (y < 0)
  for (int ix = -1; ix <= 1; ix += 2) {
    for (int iz = -1; iz <= 1; iz += 2) {
      mems_.push_back({id++, 0, 2, ix * 0.18, -0.09, iz * 0.14, 0.0, 0.045, 0.16, 0.045, 4.0, 2.5, 0.0, false, false});
    }
  }

  const int n_stories = (cfg_.preset == BuildingCollapsePreset::SkyscraperPancake) ? 6
                      : ((cfg_.preset == BuildingCollapsePreset::BridgeLiquefaction) ? 2 : 4);
  for (int st = 0; st < n_stories; ++st) {
    const double y0 = 0.05 + static_cast<double>(st) * 0.11;
    // 4 perimeter columns/walls per story
    for (int ix = -1; ix <= 1; ix += 2) {
      for (int iz = -1; iz <= 1; iz += 2) {
        const bool ko = (cfg_.knockout_col_idx >= 0 && st == 0 && ix == -1 && iz == -1);
        mems_.push_back({id++, st + 1, 0, ix * 0.18, y0, iz * 0.14, 0.0, 0.042, 0.095, 0.042, 8.0, 2.2,
                         ko ? 1.0 : 0.0, ko, ko});
      }
    }
    // Floor slab / roof deck
    mems_.push_back({id++, st + 1, 1, 0.0, y0 + 0.052, 0.0, 0.0, 0.44, 0.024, 0.36, 5.0, 2.6, 0.0, false, false});
  }
  (void)step(0.05);
}

BuildingCollapseSummary BuildingCollapseSoilSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 0.005, 0.06);
  time_s_ += dt;

  const double pga = clampV(cfg_.seismic_pga_g, 0.0, 1.5);
  const double ov = clampV(cfg_.overload_factor, 0.5, 4.0);
  const double sat = clampV(cfg_.soil_saturation, 0.0, 1.0);

  // Seed-Idriss Cyclic Stress Ratio (CSR = 0.65 * PGA * r_d) vs CRR -> excess pore-pressure ratio r_u!
  const double csr = 0.65 * pga * 0.92;
  const double crr = (cfg_.preset == BuildingCollapsePreset::BridgeLiquefaction) ? 0.14 : 0.24;
  const double ru = clampV((csr / std::max(0.05, crr)) * sat * std::min(1.0, time_s_ * 1.4 + 0.35), 0.0, 1.0);
  const bool liquefied = (ru >= 0.88);

  // Cam-Clay consolidation + liquefaction loss of bearing stiffness -> pile settlement [mm]
  const double settle_mm = clampV(8.0 * ov + (liquefied ? 185.0 * (ru - 0.5) : 32.0 * ru * ov), 2.0, 320.0);

  int ko_count = 0;
  for (const auto& m : mems_) if (m.knocked_out) ++ko_count;

  double min_sf = 12.0;
  int failed = 0;
  int col_stories = 0;
  double debris_kj = 0.0;

  // Dynamic amplification factor when a lower column is knocked out (UFC 4-023-03 alternate load path = 2.0x!)
  const double alt_path_mult = (ko_count > 0) ? (1.0 + 0.95 * static_cast<double>(ko_count)) : 1.0;
  const double base_cap_mpa = (cfg_.preset == BuildingCollapsePreset::BrickHouseSeismic) ? 14.0
                            : ((cfg_.preset == BuildingCollapsePreset::TimberCabinSnowSoil) ? 18.0 : 32.0);

  for (auto& m : mems_) {
    if (m.knocked_out) {
      ++failed;
      continue;
    }
    const double weight_mult = std::max(1.0, 7.0 - static_cast<double>(m.story));
    const double seismic_shear = pga * 24.0 * (1.0 + 0.25 * static_cast<double>(m.story));
    const double soil_tilt_pen = liquefied ? 1.85 : (1.0 + 0.45 * ru);
    const double stress = (4.2 * weight_mult * ov * alt_path_mult + seismic_shear) * soil_tilt_pen;
    const double sf = clampV(base_cap_mpa / std::max(0.5, stress), 0.12, 12.0);

    m.axial_mpa = stress;
    m.safety_factor = sf;
    min_sf = std::min(min_sf, sf);

    if (sf < 1.0 && (m.kind == 0 || m.kind == 1)) {
      // Progressive cascade delay up the stories as lower floor slams & pulls down upper floors!
      const double cascade_t = static_cast<double>(std::max(0, m.story - 1)) * 0.14;
      if (time_s_ >= cascade_t) {
        m.damage = clampV(m.damage + (1.0 - sf) * 2.4 * dt + 0.25, 0.0, 1.0);
        if (m.damage >= 0.72) {
          m.collapsed = true;
        }
      }
    }

    if (m.kind == 2) {
      // Foundation pile settles downward into softening/liquefied soil
      m.y = -0.09 - (settle_mm * 0.00045);
    } else if (m.collapsed) {
      ++failed;
      m.vy -= 9.81 * dt;
      const double floor_y = 0.02 + static_cast<double>(m.story) * 0.014;
      m.y = std::max(floor_y, m.y + m.vy * dt);
      debris_kj += 0.5 * 4500.0 * (m.vy * m.vy) * 1.0e-3;
      if (m.kind == 1) ++col_stories;
    } else {
      // Elastic seismic lateral sway
      m.x += 0.008 * pga * std::sin(time_s_ * 9.0) * static_cast<double>(m.story) * dt;
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.total_members = static_cast<int>(mems_.size());
  summary_.failed_members = failed;
  summary_.collapsed_stories = col_stories;
  summary_.min_safety_factor = min_sf;
  summary_.pile_settlement_mm = settle_mm;
  summary_.liquefaction_ru = ru;
  summary_.debris_impact_kj = debris_kj;
  summary_.progressive_collapse = (col_stories >= 2 || failed >= 6);
  summary_.soil_liquefied = liquefied;
  return summary_;
}

}  // namespace ms
