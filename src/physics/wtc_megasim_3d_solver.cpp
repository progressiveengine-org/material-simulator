// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/wtc_megasim_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline std::size_t idxPerim(int fl, int col) noexcept {
  return static_cast<std::size_t>(fl) * kWtcPerimCols + static_cast<std::size_t>(col);
}
inline std::size_t idxCore(int fl, int col) noexcept {
  return static_cast<std::size_t>(fl) * kWtcCoreCols + static_cast<std::size_t>(col);
}
inline std::size_t idxSec(int fl, int sec) noexcept {
  return static_cast<std::size_t>(fl) * kWtcFloorSectors + static_cast<std::size_t>(sec);
}

int findFloorIndex(const WtcTowerBlueprint& bp, double y_m) noexcept {
  if (y_m < bp.floor_y_m[0] || y_m >= bp.floor_y_m[kWtcFloors]) {
    return -1;
  }
  const auto it = std::upper_bound(bp.floor_y_m.begin(), bp.floor_y_m.end(), y_m);
  const int idx = static_cast<int>(it - bp.floor_y_m.begin()) - 1;
  return (idx >= 0 && idx < kWtcFloors) ? idx : -1;
}

}  // namespace

WtcMegasimScenario parseWtcMegasimScenario(std::string_view name) noexcept {
  if (name == "wtc2_south_ua175" || name == "wtc2" || name == "south") {
    return WtcMegasimScenario::Wtc2SouthUA175;
  }
  if (name == "impact_only_no_fire" || name == "impact_only" || name == "no_fire") {
    return WtcMegasimScenario::ImpactOnlyNoFire;
  }
  if (name == "intact_sfrm_fireproofing" || name == "intact_sfrm" || name == "sfrm") {
    return WtcMegasimScenario::IntactSfrmFireproofing;
  }
  if (name == "subsonic_707_design_basis" || name == "design_basis_707" || name == "b707") {
    return WtcMegasimScenario::DesignBasisB707_1964;
  }
  if (name == "reinforced_arrest_demo" || name == "arrest_demo" || name == "arrest") {
    return WtcMegasimScenario::ReinforcedArrestDemo;
  }
  return WtcMegasimScenario::Wtc1NorthAA11;
}

WtcMegasimConfig defaultConfigForWtcScenario(WtcMegasimScenario scenario) noexcept {
  WtcMegasimConfig cfg{};
  cfg.scenario = scenario;
  cfg.dt_fire_s = 30.0;
  cfg.max_fire_min = 180.0;
  cfg.stage4_strength_scale = 1.0;
  cfg.playback_speed = 1.0;
  switch (scenario) {
    case WtcMegasimScenario::Wtc1NorthAA11:
      cfg.tower_id = WtcTowerId::Wtc1North;
      cfg.aircraft_type = WtcAircraftType::Boeing767_200ER;
      cfg.impact_speed_m_s = 198.0;  // 443 mph (NIST NCSTAR 1-2B)
      cfg.impact_floor_1idx = 96;    // Floors 93-99
      cfg.lateral_offset_m = -0.5;
      cfg.pitch_deg = -10.6;
      cfg.roll_deg = -25.0;
      cfg.yaw_deg = 0.0;
      cfg.fuel_mass_kg = 30000.0;    // ~10,000 gal Jet-A
      cfg.base_sfrm_truss_mm = 28.0;
      cfg.fire_enabled = true;
      cfg.sfrm_intact_override = false;
      break;
    case WtcMegasimScenario::Wtc2SouthUA175:
      cfg.tower_id = WtcTowerId::Wtc2South;
      cfg.aircraft_type = WtcAircraftType::Boeing767_200ER;
      cfg.impact_speed_m_s = 242.0;  // 542 mph (NIST NCSTAR 1-2B)
      cfg.impact_floor_1idx = 81;    // Floors 77-85
      cfg.lateral_offset_m = 7.2;    // Offset toward Southeast corner/core
      cfg.pitch_deg = -6.0;
      cfg.roll_deg = -38.0;
      cfg.yaw_deg = 13.0;
      cfg.fuel_mass_kg = 27500.0;    // ~9,100 gal Jet-A
      cfg.base_sfrm_truss_mm = 19.05;// Original 3/4 in Blaze-Shield DC/F
      cfg.fire_enabled = true;
      cfg.sfrm_intact_override = false;
      break;
    case WtcMegasimScenario::ImpactOnlyNoFire:
      cfg.tower_id = WtcTowerId::Wtc2South;
      cfg.aircraft_type = WtcAircraftType::Boeing767_200ER;
      cfg.impact_speed_m_s = 242.0;
      cfg.impact_floor_1idx = 81;
      cfg.lateral_offset_m = 7.2;
      cfg.pitch_deg = -6.0;
      cfg.roll_deg = -38.0;
      cfg.yaw_deg = 13.0;
      cfg.fuel_mass_kg = 27500.0;
      cfg.base_sfrm_truss_mm = 19.05;
      cfg.fire_enabled = false;
      cfg.sfrm_intact_override = false;
      break;
    case WtcMegasimScenario::IntactSfrmFireproofing:
      cfg.tower_id = WtcTowerId::Wtc1North;
      cfg.aircraft_type = WtcAircraftType::Boeing767_200ER;
      cfg.impact_speed_m_s = 198.0;
      cfg.impact_floor_1idx = 96;
      cfg.lateral_offset_m = -0.5;
      cfg.pitch_deg = -10.6;
      cfg.roll_deg = -25.0;
      cfg.yaw_deg = 0.0;
      cfg.fuel_mass_kg = 30000.0;
      cfg.base_sfrm_truss_mm = 28.0;
      cfg.fire_enabled = true;
      cfg.sfrm_intact_override = true;
      break;
    case WtcMegasimScenario::DesignBasisB707_1964:
      cfg.tower_id = WtcTowerId::Wtc1North;
      cfg.aircraft_type = WtcAircraftType::Boeing707_320;
      cfg.impact_speed_m_s = 80.5;   // 180 mph lost-in-fog approach
      cfg.impact_floor_1idx = 80;
      cfg.lateral_offset_m = 0.0;
      cfg.pitch_deg = -2.0;
      cfg.roll_deg = 0.0;
      cfg.yaw_deg = 0.0;
      cfg.fuel_mass_kg = 8000.0;
      cfg.base_sfrm_truss_mm = 22.0;
      cfg.fire_enabled = true;
      cfg.sfrm_intact_override = false;
      break;
    case WtcMegasimScenario::ReinforcedArrestDemo:
      cfg.tower_id = WtcTowerId::Wtc1North;
      cfg.aircraft_type = WtcAircraftType::Boeing767_200ER;
      cfg.impact_speed_m_s = 198.0;
      cfg.impact_floor_1idx = 96;
      cfg.lateral_offset_m = -0.5;
      cfg.pitch_deg = -10.6;
      cfg.roll_deg = -25.0;
      cfg.yaw_deg = 0.0;
      cfg.fuel_mass_kg = 30000.0;
      cfg.base_sfrm_truss_mm = 28.0;
      cfg.fire_enabled = true;
      cfg.sfrm_intact_override = false;
      cfg.stage4_strength_scale = 2.2;  // Demonstrates genuine emergent structural arrest mid-tower!
      break;
  }
  return cfg;
}

WtcMegasim3DSolver::WtcMegasim3DSolver(const WtcMegasimConfig& cfg) {
  particles_.resize(kMaxParticles);
  reset(cfg);
}

void WtcMegasim3DSolver::setPlaybackSpeed(double speed) noexcept {
  cfg_.playback_speed = std::clamp(speed, 0.1, 4.0);
}

void WtcMegasim3DSolver::reset(const WtcMegasimConfig& cfg) {
  cfg_ = cfg;
  cfg_.impact_speed_m_s = std::clamp(cfg_.impact_speed_m_s, 40.0, 320.0);
  cfg_.impact_floor_1idx = std::clamp(cfg_.impact_floor_1idx, 40, 105);
  cfg_.lateral_offset_m = std::clamp(cfg_.lateral_offset_m, -20.0, 20.0);
  cfg_.fuel_mass_kg = std::clamp(cfg_.fuel_mass_kg, 0.0, 45000.0);
  cfg_.base_sfrm_truss_mm = std::clamp(cfg_.base_sfrm_truss_mm, 0.0, 75.0);
  cfg_.dt_fire_s = std::clamp(cfg_.dt_fire_s, 5.0, 60.0);
  cfg_.max_fire_min = std::clamp(cfg_.max_fire_min, 30.0, 240.0);
  cfg_.stage4_strength_scale = std::clamp(cfg_.stage4_strength_scale, 0.5, 6.0);
  cfg_.playback_speed = std::clamp(cfg_.playback_speed, 0.1, 4.0);

  bp_ = buildWtcTowerBlueprint(cfg_.tower_id);
  ac_ = buildAircraftCatalogModel(cfg_.aircraft_type, cfg_.fuel_mass_kg);

  const std::size_t n_perim_tot = static_cast<std::size_t>(kWtcFloors) * kWtcPerimCols;
  const std::size_t n_core_tot = static_cast<std::size_t>(kWtcFloors) * kWtcCoreCols;
  const std::size_t n_sec_tot = static_cast<std::size_t>(kWtcFloors) * kWtcFloorSectors;

  perim_state_.assign(n_perim_tot, 1.0f);
  core_state_.assign(n_core_tot, 1.0f);
  perim_severed_.assign(n_perim_tot, 0);
  core_severed_.assign(n_core_tot, 0);
  perim_buckled_.assign(n_perim_tot, 0);
  core_buckled_.assign(n_core_tot, 0);

  perim_sfrm_mm_.assign(n_perim_tot, 22.0f);
  core_sfrm_mm_.assign(n_core_tot, 36.0f);
  truss_sfrm_mm_.assign(n_sec_tot, static_cast<float>(cfg_.base_sfrm_truss_mm));
  ceiling_intact_.assign(n_sec_tot, 1.0f);
  truss_damage_.assign(n_sec_tot, 0.0f);
  sector_fuel_kg_.assign(n_sec_tot, 0.0f);
  window_open_.assign(n_sec_tot, 0.10f);

  perim_temp_c_.assign(n_perim_tot, 20.0f);
  core_temp_c_.assign(n_core_tot, 20.0f);
  perim_creep_.assign(n_perim_tot, 0.0f);
  core_creep_.assign(n_core_tot, 0.0f);
  truss_bot_temp_c_.assign(n_sec_tot, 20.0f);
  truss_top_temp_c_.assign(n_sec_tot, 20.0f);
  truss_sag_m_.assign(n_sec_tot, 0.0f);
  truss_pull_kn_.assign(n_sec_tot, 0.0f);
  truss_seat_failed_.assign(n_sec_tot, 0);

  impact_fl_lo_ = std::max(0, cfg_.impact_floor_1idx - 6);
  impact_fl_hi_ = std::min(kWtcFloors - 1, cfg_.impact_floor_1idx + 4);
  tilt_dir_x_ = 0.0;
  tilt_dir_z_ = 0.0;

  history_.clear();
  snapshots_.clear();
  collapse_frames_.clear();
  summary_ = WtcMegasimSummary{};
  switch (cfg_.scenario) {
    case WtcMegasimScenario::Wtc1NorthAA11:
      summary_.scenario_name = "WTC 1 (North Tower) + AA Flight 11 (B767-200ER)";
      break;
    case WtcMegasimScenario::Wtc2SouthUA175:
      summary_.scenario_name = "WTC 2 (South Tower) + UA Flight 175 (B767-200ER)";
      break;
    case WtcMegasimScenario::ImpactOnlyNoFire:
      summary_.scenario_name = "Counterfactual: WTC 2 Impact Only (Fires Disabled)";
      break;
    case WtcMegasimScenario::IntactSfrmFireproofing:
      summary_.scenario_name = "Counterfactual: WTC 1 Impact + Fire (Intact SFRM)";
      break;
    case WtcMegasimScenario::DesignBasisB707_1964:
      summary_.scenario_name = "1964 Design Basis: Boeing 707-320 @ 180 mph";
      break;
    case WtcMegasimScenario::ReinforcedArrestDemo:
      summary_.scenario_name = "Counterfactual: WTC 1 + 2.2x Lower Steel (Honest Arrest Test)";
      break;
  }
  summary_.tower_steel_mass_t = bp_.total_steel_mass_kg * 1.0e-3;
  summary_.tower_total_mass_t = bp_.total_service_mass_kg * 1.0e-3;
  summary_.aircraft_mass_t = ac_.total_mass_kg * 1.0e-3;
  summary_.impact_ke_mj = 0.5 * ac_.total_mass_kg * cfg_.impact_speed_m_s * cfg_.impact_speed_m_s * 1.0e-6;

  runFullUnscriptedPhysics();

  // Reset live playback cursor to clear approach flight so Boeing 767 is unmistakably visible!
  for (auto& p : particles_) p.active = false;
  particle_cursor_ = 0;
  play_clock_s_ = 1.15;  // Mid-approach (~75 m clear of facade across blue sky!)
  interpolateLiveSnapshot();
}

void WtcMegasim3DSolver::runFullUnscriptedPhysics() {
  runStage1Impact();
  runStage2And3ThermalStructural();
  runStage4CollapseOrArrest();
}

void WtcMegasim3DSolver::runStage1Impact() {
  const bool is_north_impact = (cfg_.tower_id == WtcTowerId::Wtc1North);
  const double entry_sign_z = is_north_impact ? 1.0 : -1.0;
  const int impact_face = is_north_impact ? 0 : 2;
  const double z_entry = is_north_impact ? -kWtcHalfWidthM : kWtcHalfWidthM;
  const double y_impact = 0.5 * (bp_.floor_y_m[cfg_.impact_floor_1idx - 1] +
                                 bp_.floor_y_m[cfg_.impact_floor_1idx]);
  p_impact_ = {cfg_.lateral_offset_m, y_impact, z_entry};

  const double yaw_r = cfg_.yaw_deg * (kPi / 180.0);
  const double pitch_r = cfg_.pitch_deg * (kPi / 180.0);
  const double roll_r = cfg_.roll_deg * (kPi / 180.0);

  f_hat_ = {std::sin(yaw_r) * std::cos(pitch_r),
            std::sin(pitch_r),
            entry_sign_z * std::cos(yaw_r) * std::cos(pitch_r)};
  const double fn = std::sqrt(f_hat_[0] * f_hat_[0] + f_hat_[1] * f_hat_[1] + f_hat_[2] * f_hat_[2]);
  for (double& c : f_hat_) c /= std::max(fn, 1.0e-9);

  // r0 = world_up x f_hat = (f_z, 0, -f_x)
  std::array<double, 3> r0 = {f_hat_[2], 0.0, -f_hat_[0]};
  const double r0n = std::sqrt(r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]);
  for (double& c : r0) c /= std::max(r0n, 1.0e-9);
  // u0 = f_hat x r0
  std::array<double, 3> u0 = {
      f_hat_[1] * r0[2] - f_hat_[2] * r0[1],
      f_hat_[2] * r0[0] - f_hat_[0] * r0[2],
      f_hat_[0] * r0[1] - f_hat_[1] * r0[0],
  };
  const double cr = std::cos(roll_r);
  const double sr = std::sin(roll_r);
  for (int a = 0; a < 3; ++a) {
    r_hat_[a] = r0[a] * cr + u0[a] * sr;
    u_hat_[a] = -r0[a] * sr + u0[a] * cr;
  }

  std::vector<double> perim_hit_e(static_cast<std::size_t>(kWtcFloors) * kWtcPerimCols, 0.0);
  std::vector<double> core_hit_e(static_cast<std::size_t>(kWtcFloors) * kWtcCoreCols, 0.0);

  double e_steel_mj = 0.0;
  double e_slab_mj = 0.0;
  double e_exit_mj = 0.0;
  double max_eng_pen = 0.0;
  bool eng_exited = false;
  double mom_in_mns = ac_.total_mass_kg * cfg_.impact_speed_m_s * 1.0e-6;
  double mom_exit_mns = 0.0;

  for (const auto& elem : ac_.elements) {
    std::array<double, 3> p0{};
    for (int a = 0; a < 3; ++a) {
      p0[a] = p_impact_[a] + elem.lx_m * r_hat_[a] + elem.ly_m * u_hat_[a] + elem.lz_m * f_hat_[a];
    }
    const double t_to_entry = (z_entry - p0[2]) / ((std::abs(f_hat_[2]) > 1.0e-6) ? f_hat_[2] : 1.0);
    std::array<double, 3> p_entry = {
        p0[0] + t_to_entry * f_hat_[0],
        p0[1] + t_to_entry * f_hat_[1],
        p0[2] + t_to_entry * f_hat_[2],
    };

    double m_e = elem.mass_kg;
    double v_e = cfg_.impact_speed_m_s;
    const double rad = elem.radius_m;
    const AircraftElementKind kind = elem.kind;

    // 1. Exterior impacted wall interaction
    if (std::abs(p_entry[0]) <= kWtcHalfWidthM + rad) {
      const int fl_idx = findFloorIndex(bp_, p_entry[1]);
      if (fl_idx >= 0) {
        const int face_start = impact_face * kWtcPerimPerFace;
        for (int k = 0; k < kWtcPerimPerFace; ++k) {
          const int cidx = face_start + k;
          const double dx = std::abs(p_entry[0] - bp_.perim_x_m[cidx]);
          if (dx <= rad + 0.22) {
            const double overlap = std::max(0.15, 1.0 - dx / (rad + 0.25));
            const double ke_av = 0.5 * m_e * v_e * v_e;
            const double e_req =
                computeColumnSeveranceEnergyJ(bp_.perimSection(fl_idx, cidx), cfg_.impact_speed_m_s) * 1.18;
            double eff = 0.40;
            if (kind == AircraftElementKind::EngineCore || kind == AircraftElementKind::LandingGear) {
              eff = 0.92;
            } else if (kind == AircraftElementKind::WingBox || kind == AircraftElementKind::Fuselage ||
                       kind == AircraftElementKind::EngineFan) {
              eff = 0.76;
            } else if (kind == AircraftElementKind::JetAFuel) {
              eff = 0.56;
            }
            const double e_del = std::min(ke_av * eff * std::min(1.0, overlap), e_req * 1.05);
            perim_hit_e[idxPerim(fl_idx, cidx)] += e_del;
            window_open_[idxSec(fl_idx, bp_.perim_sector[cidx])] = 0.95f;
            if (std::abs(p_entry[1] - bp_.floor_y_m[fl_idx]) < rad && fl_idx > 0) {
              perim_hit_e[idxPerim(fl_idx - 1, cidx)] += 0.35 * e_del;
            } else if (std::abs(p_entry[1] - bp_.floor_y_m[fl_idx + 1]) < rad && fl_idx + 1 < kWtcFloors) {
              perim_hit_e[idxPerim(fl_idx + 1, cidx)] += 0.35 * e_del;
            }
            v_e = std::sqrt(2.0 * std::max(0.0, ke_av - e_del) / std::max(m_e, 1.0e-6));
            e_steel_mj += e_del * 1.0e-6;
          }
        }
        if (kind == AircraftElementKind::JetAFuel) {
          m_e *= 0.80;  // 20% external entry fireball consumption
        }
      }
    }

    // 2. Interior floor slab slicing, SFRM stripping, fuel deposition & 47-core-column impact
    std::array<double, 3> pos = p_entry;
    double s_dist = 0.0;
    constexpr double ds = 1.2;
    const double max_dist = kWtcPlanWidthM / std::max(0.4, std::abs(f_hat_[2])) + 2.0;

    while (s_dist < max_dist && v_e > 15.0) {
      const std::array<double, 3> pos_next = {
          pos[0] + f_hat_[0] * ds,
          pos[1] + f_hat_[1] * ds,
          pos[2] + f_hat_[2] * ds,
      };
      s_dist += ds;
      if (std::abs(pos_next[0]) > kWtcHalfWidthM + 1.0 || std::abs(pos_next[2]) > kWtcHalfWidthM + 1.0) {
        if (kind == AircraftElementKind::EngineCore && v_e > 25.0) {
          eng_exited = true;
        }
        break;
      }
      const int fl_idx = findFloorIndex(bp_, pos_next[1]);
      if (fl_idx < 0) break;

      // Nearest of the 16 spatial floor sectors
      int best_sec = 0;
      double best_d2 = 1.0e18;
      for (int sec = 0; sec < kWtcFloorSectors; ++sec) {
        const double dxs = bp_.sector_x_m[sec] - pos_next[0];
        const double dzs = bp_.sector_z_m[sec] - pos_next[2];
        const double d2 = dxs * dxs + dzs * dzs;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_sec = sec;
        }
      }

      double ke_curr = 0.5 * m_e * v_e * v_e;
      const int fl_prev = findFloorIndex(bp_, pos[1]);
      double slab_drag = 0.0;
      if (fl_prev != fl_idx) {
        const double base_slice =
            (kind == AircraftElementKind::Fuselage || kind == AircraftElementKind::WingBox) ? 2.8e6 : 0.9e6;
        slab_drag += base_slice * (rad / 0.9);
      }
      double drag_c = 0.082;
      double f_crush_min_n = 1.1e5;  // Minimum interior structural/partition crushing resistance [N]
      if (kind == AircraftElementKind::EngineCore || kind == AircraftElementKind::LandingGear) {
        drag_c = 0.016;
        f_crush_min_n = 1.65e5;      // Heavy engine/gear shaft plowing through ducts, beams & slabs
      } else if (kind == AircraftElementKind::Fuselage || kind == AircraftElementKind::WingBox ||
                 kind == AircraftElementKind::EngineFan) {
        drag_c = 0.052;
        f_crush_min_n = 1.4e5;
      }
      slab_drag = std::min(ke_curr * 0.95, slab_drag + ke_curr * drag_c * ds + f_crush_min_n * ds);
      e_slab_mj += slab_drag * 1.0e-6;

      if (!cfg_.sfrm_intact_override && ke_curr > 0.55e6) {
        const double strip_f = std::min(1.0, slab_drag / 2.0e6);
        const std::size_t sidx = idxSec(fl_idx, best_sec);
        truss_sfrm_mm_[sidx] = static_cast<float>(std::max(0.0, truss_sfrm_mm_[sidx] * (1.0 - 0.52 * strip_f)));
        ceiling_intact_[sidx] = static_cast<float>(std::max(0.0, ceiling_intact_[sidx] - 0.65 * strip_f));
        truss_damage_[sidx] = static_cast<float>(std::min(0.85, truss_damage_[sidx] + 0.03 * strip_f));
      }

      if (kind == AircraftElementKind::JetAFuel) {
        const double m_dep = m_e * std::min(1.0, 0.075 * ds);
        sector_fuel_kg_[idxSec(fl_idx, best_sec)] += static_cast<float>(m_dep);
        if (fl_idx > 0) {
          sector_fuel_kg_[idxSec(fl_idx - 1, best_sec)] += static_cast<float>(0.14 * m_dep);
        }
        m_e -= m_dep;
        if (m_e < 5.0) break;
      }

      ke_curr = std::max(0.0, ke_curr - slab_drag);
      v_e = std::sqrt(2.0 * ke_curr / std::max(m_e, 1.0e-6));

      // Check all 47 core columns
      for (int j = 0; j < kWtcCoreCols; ++j) {
        const double dxc = pos_next[0] - bp_.core_x_m[j];
        const double dzc = pos_next[2] - bp_.core_z_m[j];
        if (std::hypot(dxc, dzc) <= rad + 0.32) {
          const double e_req_c =
              computeColumnSeveranceEnergyJ(bp_.coreSection(fl_idx, j), cfg_.impact_speed_m_s) * 1.15;
          double eff_c = 0.22;
          if (kind == AircraftElementKind::EngineCore || kind == AircraftElementKind::LandingGear) {
            eff_c = 0.88;
          } else if (kind == AircraftElementKind::Fuselage || kind == AircraftElementKind::WingBox ||
                     kind == AircraftElementKind::EngineFan) {
            eff_c = 0.48;
          }
          const double e_hit = std::min(ke_curr * eff_c, e_req_c * 0.90);
          core_hit_e[idxCore(fl_idx, j)] += e_hit;
          if (!cfg_.sfrm_intact_override && e_hit > 0.35e6) {
            core_sfrm_mm_[idxCore(fl_idx, j)] =
                static_cast<float>(std::max(6.0, core_sfrm_mm_[idxCore(fl_idx, j)] * 0.30));
          }
          ke_curr = std::max(0.0, ke_curr - e_hit);
          v_e = std::sqrt(2.0 * ke_curr / std::max(m_e, 1.0e-6));
          e_steel_mj += e_hit * 1.0e-6;
        }
      }
      pos = pos_next;
    }
    if (kind == AircraftElementKind::EngineCore) {
      max_eng_pen = std::max(max_eng_pen, s_dist);
    }
    e_exit_mj += 0.5 * m_e * v_e * v_e * 1.0e-6;
    mom_exit_mns += m_e * v_e * 1.0e-6;
  }

  // Evaluate severance of every perimeter & core column purely from fracture energy ratio
  std::array<bool, kWtcPerimCols> ext_any_sev{};
  std::array<bool, kWtcCoreCols> core_any_sev{};
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    for (int c = 0; c < kWtcPerimCols; ++c) {
      const double eh = perim_hit_e[idxPerim(fl, c)];
      if (eh <= 0.0) continue;
      const double e_req = computeColumnSeveranceEnergyJ(bp_.perimSection(fl, c), cfg_.impact_speed_m_s);
      const double dmg = eh / std::max(e_req, 1.0);
      if (dmg >= 1.0) {
        perim_severed_[idxPerim(fl, c)] = 1;
        perim_state_[idxPerim(fl, c)] = 0.0f;
        ext_any_sev[c] = true;
        if (!cfg_.sfrm_intact_override) perim_sfrm_mm_[idxPerim(fl, c)] = 0.0f;
      } else if (dmg > 0.35) {
        perim_state_[idxPerim(fl, c)] = static_cast<float>(std::max(0.25, 1.0 - 0.65 * dmg));
        if (!cfg_.sfrm_intact_override) {
          perim_sfrm_mm_[idxPerim(fl, c)] *= static_cast<float>(1.0 - 0.70 * dmg);
        }
      }
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      const double eh = core_hit_e[idxCore(fl, j)];
      if (eh <= 0.0) continue;
      const double e_req = computeColumnSeveranceEnergyJ(bp_.coreSection(fl, j), cfg_.impact_speed_m_s) * 1.15;
      const double dmg = eh / std::max(e_req, 1.0);
      if (dmg >= 1.0) {
        core_severed_[idxCore(fl, j)] = 1;
        core_state_[idxCore(fl, j)] = 0.0f;
        core_any_sev[j] = true;
        if (!cfg_.sfrm_intact_override) core_sfrm_mm_[idxCore(fl, j)] = 0.0f;
      } else if (dmg > 0.30) {
        core_state_[idxCore(fl, j)] = static_cast<float>(std::max(0.35, 1.0 - 0.55 * dmg));
        if (!cfg_.sfrm_intact_override) {
          core_sfrm_mm_[idxCore(fl, j)] *= static_cast<float>(1.0 - 0.75 * dmg);
        }
      }
    }
  }

  // High-energy debris corridor SFRM stripping (proportional strictly to excess impact KE above 1,000 MJ)
  if (!cfg_.sfrm_intact_override && summary_.impact_ke_mj > 1000.0) {
    const double debris_intensity = std::min(1.0, (summary_.impact_ke_mj - 1000.0) / 1300.0);
    const int fl0 = std::max(0, cfg_.impact_floor_1idx - 4);
    const int fl1 = std::min(kWtcFloors - 1, cfg_.impact_floor_1idx + 2);
    for (int fl = fl0; fl <= fl1; ++fl) {
      for (int sec = 0; sec < kWtcFloorSectors; ++sec) {
        const double rx = bp_.sector_x_m[sec] - cfg_.lateral_offset_m;
        const double rz = bp_.sector_z_m[sec] - z_entry;
        const double proj = rx * f_hat_[0] + rz * f_hat_[2];
        const double perp = std::abs(rx * f_hat_[2] - rz * f_hat_[0]);
        if (proj > 0.0 && perp < 32.0) {
          const double cfac = std::max(0.0, 1.0 - std::pow(perp / 32.0, 1.6)) * debris_intensity;
          const float target_t =
              static_cast<float>(std::max(2.0, cfg_.base_sfrm_truss_mm * (1.0 - 0.90 * cfac)));
          truss_sfrm_mm_[idxSec(fl, sec)] = std::min(truss_sfrm_mm_[idxSec(fl, sec)], target_t);
          ceiling_intact_[idxSec(fl, sec)] =
              std::min(ceiling_intact_[idxSec(fl, sec)], static_cast<float>(std::max(0.0, 1.0 - 0.95 * cfac)));
          if (perp < 24.0) {
            const float target_p = static_cast<float>(std::max(5.0, 22.0 * (1.0 - 0.72 * cfac)));
            for (int c = 0; c < kWtcPerimCols; ++c) {
              if (bp_.perim_sector[c] == sec) {
                perim_sfrm_mm_[idxPerim(fl, c)] = std::min(perim_sfrm_mm_[idxPerim(fl, c)], target_p);
              }
            }
          }
        }
      }
      for (int j = 0; j < kWtcCoreCols; ++j) {
        const double rx = bp_.core_x_m[j] - cfg_.lateral_offset_m;
        const double rz = bp_.core_z_m[j] - z_entry;
        const double perp = std::abs(rx * f_hat_[2] - rz * f_hat_[0]);
        if (perp < 19.0) {
          const float target_c = static_cast<float>(12.0 + 18.0 * (perp / 19.0));
          core_sfrm_mm_[idxCore(fl, j)] = std::min(core_sfrm_mm_[idxCore(fl, j)], target_c);
        }
      }
    }
  }

  int ext_cnt = 0;
  for (bool b : ext_any_sev) ext_cnt += b ? 1 : 0;
  int core_cnt = 0;
  for (bool b : core_any_sev) core_cnt += b ? 1 : 0;

  summary_.ext_cols_severed = ext_cnt;
  summary_.core_cols_severed = core_cnt;
  summary_.impact_energy_steel_mj = e_steel_mj;
  summary_.impact_energy_slab_mj = e_slab_mj;
  summary_.impact_energy_exit_mj = e_exit_mj;
  summary_.max_engine_penetration_m = max_eng_pen;
  summary_.engine_exited_tower = eng_exited;
  summary_.impact_momentum_in_mns = mom_in_mns;
  summary_.impact_momentum_exit_mns = mom_exit_mns;
}

void WtcMegasim3DSolver::countMultiStoryUnbraced(
    int fl,
    std::array<double, kWtcFloorSectors>& out_unb,
    std::array<double, kWtcFloorSectors>& out_pull_sum) const {
  for (int s = 0; s < kWtcFloorSectors; ++s) {
    out_unb[s] = 1.0;
    out_pull_sum[s] = static_cast<double>(truss_pull_kn_[idxSec(fl, s)]);
    if (truss_seat_failed_[idxSec(fl, s)] == 0 && truss_sag_m_[idxSec(fl, s)] <= 0.50f) {
      continue;
    }
    int cnt = 2;
    for (int d : {1, 2}) {
      if (fl - d >= 0 &&
          (truss_seat_failed_[idxSec(fl - d, s)] != 0 || truss_sag_m_[idxSec(fl - d, s)] > 0.50f)) {
        ++cnt;
        out_pull_sum[s] += static_cast<double>(truss_pull_kn_[idxSec(fl - d, s)]) * 0.72;
      } else {
        break;
      }
    }
    for (int u : {1, 2}) {
      if (fl + u < kWtcFloors &&
          (truss_seat_failed_[idxSec(fl + u, s)] != 0 || truss_sag_m_[idxSec(fl + u, s)] > 0.50f)) {
        ++cnt;
        out_pull_sum[s] += static_cast<double>(truss_pull_kn_[idxSec(fl + u, s)]) * 0.72;
      } else {
        break;
      }
    }
    out_unb[s] = static_cast<double>(std::min(5, cnt));
  }
}

WtcMegasim3DSolver::EquilibriumResult WtcMegasim3DSolver::solveStoryEquilibrium(
    int fl,
    std::array<double, kWtcPerimCols>& out_pp,
    std::array<double, kWtcCoreCols>& out_pc) {
  EquilibriumResult res{};
  const double W = bp_.weight_above_n[fl];
  const double h = bp_.story_h_m[fl];
  res.weight_n = W;

  std::array<double, kWtcFloorSectors> sec_unb{};
  std::array<double, kWtcFloorSectors> sec_pull_sum{};
  countMultiStoryUnbraced(fl, sec_unb, sec_pull_sum);

  // Precompute story-level material properties & multi-story buckling bounds
  std::array<double, kWtcPerimCols> ep{}, fyp{}, p_eul_p{}, p_cr_p{}, mp_p{}, m_pull_p{}, delta_tot_p{};
  for (int i = 0; i < kWtcPerimCols; ++i) {
    const auto& sec = bp_.perimSection(fl, i);
    const double T = static_cast<double>(perim_temp_c_[idxPerim(fl, i)]);
    ep[i] = 200.0e9 * nistSteelKe(T);
    fyp[i] = static_cast<double>(sec.fy_pa) * nistSteelKy(T);
    const int sidx = bp_.perim_sector[i];
    const double l_eff = 0.80 * sec_unb[sidx] * h;
    p_eul_p[i] = (kPi * kPi) * ep[i] * static_cast<double>(sec.i_min_m4) / (l_eff * l_eff);
    const double py = fyp[i] * static_cast<double>(sec.area_m2);
    const double lam2 = py / std::max(p_eul_p[i], 1.0);
    p_cr_p[i] = (lam2 <= 2.25) ? (std::pow(0.658, lam2) * py) : (0.877 * p_eul_p[i]);
    mp_p[i] = static_cast<double>(sec.zp_m3) * fyp[i];

    const double h_tot = sec_pull_sum[sidx] * 1.0e3;
    m_pull_p[i] = h_tot * l_eff / 10.0;
    const double dT_grad = std::max(0.0, (T - 20.0) * 0.35);
    const double delta_th = 1.2e-5 * dT_grad * (l_eff * l_eff) / (8.0 * kWtcPerimBoxOuterM);
    const double delta_pull = h_tot * (l_eff * l_eff * l_eff) /
                              (240.0 * std::max(ep[i] * static_cast<double>(sec.i_min_m4), 1.0));
    delta_tot_p[i] = delta_th + delta_pull + 0.015;
  }

  std::array<double, kWtcCoreCols> ec{}, p_cr_c{};
  for (int j = 0; j < kWtcCoreCols; ++j) {
    const auto& sec = bp_.coreSection(fl, j);
    const double T = static_cast<double>(core_temp_c_[idxCore(fl, j)]);
    ec[j] = 200.0e9 * nistSteelKe(T);
    const double fyc = static_cast<double>(sec.fy_pa) * nistSteelKy(T);
    const double l_eff = 0.85 * h;
    const double p_eul = (kPi * kPi) * ec[j] * static_cast<double>(sec.i_min_m4) / (l_eff * l_eff);
    const double py = fyc * static_cast<double>(sec.area_m2);
    const double lam2 = py / std::max(p_eul, 1.0);
    p_cr_c[j] = (lam2 <= 2.25) ? (std::pow(0.658, lam2) * py) : (0.877 * p_eul);
  }

  out_pp.fill(0.0);
  out_pc.fill(0.0);

  // Iterative nonlinear load-shedding equilibrium (up to 14 cascade iterations, pure static W!)
  for (int iter = 0; iter < 14; ++iter) {
    std::array<double, kWtcPerimCols> st_p{}, pp_cap{}, kp{};
    std::array<double, kWtcCoreCols> st_c{}, pc_cap{}, kc{};
    double k_sum = 0.0;
    double kx_sum = 0.0;
    double kz_sum = 0.0;

    for (int i = 0; i < kWtcPerimCols; ++i) {
      // 3D vertical column-line continuity (spandrel transfer 28% per story distance)
      double eff = static_cast<double>(perim_state_[idxPerim(fl, i)]);
      for (int dist : {1, 2}) {
        if (fl - dist >= 0) {
          eff = std::min(eff, static_cast<double>(perim_state_[idxPerim(fl - dist, i)]) + dist * 0.28);
        }
        if (fl + dist < kWtcFloors) {
          eff = std::min(eff, static_cast<double>(perim_state_[idxPerim(fl + dist, i)]) + dist * 0.28);
        }
      }
      st_p[i] = std::clamp(eff, 0.0, 1.0);
      if (st_p[i] > 0.02) {
        pp_cap[i] = p_cr_p[i] * st_p[i];
        const double creep_rel = 1.0 + 35.0 * static_cast<double>(perim_creep_[idxPerim(fl, i)]);
        kp[i] = (ep[i] * static_cast<double>(bp_.perimSection(fl, i).area_m2) / h) * st_p[i] / creep_rel;
        k_sum += kp[i];
        kx_sum += kp[i] * bp_.perim_x_m[i];
        kz_sum += kp[i] * bp_.perim_z_m[i];
      }
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      // 3D vertical core-column continuity (core girder transfer 22% per story distance)
      double eff = static_cast<double>(core_state_[idxCore(fl, j)]);
      for (int dist : {1, 2}) {
        if (fl - dist >= 0) {
          eff = std::min(eff, static_cast<double>(core_state_[idxCore(fl - dist, j)]) + dist * 0.22);
        }
        if (fl + dist < kWtcFloors) {
          eff = std::min(eff, static_cast<double>(core_state_[idxCore(fl + dist, j)]) + dist * 0.22);
        }
      }
      st_c[j] = std::clamp(eff, 0.0, 1.0);
      if (st_c[j] > 0.02) {
        pc_cap[j] = p_cr_c[j] * st_c[j];
        const double creep_rel = 1.0 + 55.0 * static_cast<double>(core_creep_[idxCore(fl, j)]);
        kc[j] = (ec[j] * static_cast<double>(bp_.coreSection(fl, j).area_m2) / h) * st_c[j] / creep_rel;
        k_sum += kc[j];
        kx_sum += kc[j] * bp_.core_x_m[j];
        kz_sum += kc[j] * bp_.core_z_m[j];
      }
    }

    if (k_sum < 1.0e3) {
      res.stable = false;
      res.max_active_dcr = 99.0;
      res.sum_cap_n = 0.0;
      return res;
    }

    const double xc = kx_sum / k_sum;
    const double zc = kz_sum / k_sum;
    double ixx = 0.0;
    double izz = 0.0;
    double ixz = 0.0;
    for (int i = 0; i < kWtcPerimCols; ++i) {
      if (kp[i] <= 0.0) continue;
      const double dx = bp_.perim_x_m[i] - xc;
      const double dz = bp_.perim_z_m[i] - zc;
      ixx += kp[i] * dz * dz;
      izz += kp[i] * dx * dx;
      ixz += kp[i] * dx * dz;
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      if (kc[j] <= 0.0) continue;
      const double dx = bp_.core_x_m[j] - xc;
      const double dz = bp_.core_z_m[j] - zc;
      ixx += kc[j] * dz * dz;
      izz += kc[j] * dx * dx;
      ixz += kc[j] * dx * dz;
    }
    const double det = std::max(izz * ixx - ixz * ixz, 1.0);
    const double ax = (ixx * (-W * xc) - ixz * (-W * zc)) / det;
    const double az = (-ixz * (-W * xc) + izz * (-W * zc)) / det;
    const double a0 = W / k_sum;

    double p_tot = 0.0;
    for (int i = 0; i < kWtcPerimCols; ++i) {
      const double dx = bp_.perim_x_m[i] - xc;
      const double dz = bp_.perim_z_m[i] - zc;
      out_pp[i] = std::max(0.0, kp[i] * (a0 + ax * dx + az * dz));
      p_tot += out_pp[i];
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      const double dx = bp_.core_x_m[j] - xc;
      const double dz = bp_.core_z_m[j] - zc;
      out_pc[j] = std::max(0.0, kc[j] * (a0 + ax * dx + az * dz));
      p_tot += out_pc[j];
    }
    if (p_tot > 1.0) {
      const double norm = W / p_tot;
      for (double& p : out_pp) p *= norm;
      for (double& p : out_pc) p *= norm;
    }

    int n_new_buckled = 0;
    double sum_cap = 0.0;
    double r_sum = 0.0;
    double rx_sum = 0.0;
    double rz_sum = 0.0;
    double max_bow = 0.0;
    double max_dcr = 0.0;

    for (int i = 0; i < kWtcPerimCols; ++i) {
      const double amp = 1.0 / std::max(0.06, 1.0 - out_pp[i] / std::max(p_eul_p[i], 1.0));
      const double m_tot = (m_pull_p[i] + out_pp[i] * delta_tot_p[i]) * amp;
      const double m_ratio = m_tot / std::max(mp_p[i], 1.0);
      const bool active = (perim_state_[idxPerim(fl, i)] > 0.15f) && (st_p[i] > 0.15);
      if (active) {
        const double dcr = (out_pp[i] / std::max(pp_cap[i], 1.0)) + 0.85 * m_ratio;
        max_dcr = std::max(max_dcr, dcr);
        max_bow = std::max(max_bow, std::min(1.8, delta_tot_p[i] * amp));
        if (dcr >= 1.0) {
          perim_buckled_[idxPerim(fl, i)] = 1;
          perim_state_[idxPerim(fl, i)] = std::min(perim_state_[idxPerim(fl, i)], 0.08f);
          ++n_new_buckled;
        }
      }
      if (st_p[i] > 0.02) {
        const double eff_cap = std::max(0.0, pp_cap[i] * std::max(0.0, 1.0 - 0.85 * m_ratio));
        sum_cap += eff_cap;
        const double r_i = std::min(out_pp[i], eff_cap);
        r_sum += r_i;
        rx_sum += r_i * bp_.perim_x_m[i];
        rz_sum += r_i * bp_.perim_z_m[i];
      }
    }

    for (int j = 0; j < kWtcCoreCols; ++j) {
      const bool active = (core_state_[idxCore(fl, j)] > 0.15f) && (st_c[j] > 0.15);
      if (active) {
        const double dcr = out_pc[j] / std::max(pc_cap[j], 1.0);
        max_dcr = std::max(max_dcr, dcr);
        if (dcr >= 1.0) {
          core_buckled_[idxCore(fl, j)] = 1;
          core_state_[idxCore(fl, j)] = std::min(core_state_[idxCore(fl, j)], 0.10f);
          ++n_new_buckled;
        }
      }
      if (st_c[j] > 0.02) {
        sum_cap += pc_cap[j];
        const double r_j = std::min(out_pc[j], pc_cap[j]);
        r_sum += r_j;
        rx_sum += r_j * bp_.core_x_m[j];
        rz_sum += r_j * bp_.core_z_m[j];
      }
    }

    res.sum_cap_n = sum_cap;
    res.max_active_dcr = max_dcr;
    res.max_bow_m = max_bow;
    res.tilt_to_x = -rx_sum / std::max(r_sum, 1.0);
    res.tilt_to_z = -rz_sum / std::max(r_sum, 1.0);

    if (n_new_buckled > 0) {
      if (sum_cap < W) {
        res.stable = false;
        return res;
      }
    } else {
      break;
    }
  }

  res.stable = (res.sum_cap_n >= W * 1.01) && (res.max_active_dcr < 1.0);
  return res;
}

WtcRenderSnapshot WtcMegasim3DSolver::captureSnapshot(double time_min,
                                                      const std::vector<float>& gas_temp_c) const {
  WtcRenderSnapshot snap{};
  snap.time_min = time_min;
  snap.floor_peak_temp_c.fill(20.0f);
  snap.floor_fire_intensity.fill(0.0f);
  snap.floor_bow_m.fill(0.0f);
  snap.face_temp_c.fill(20.0f);
  snap.face_loss_frac.fill(0.0f);
  snap.face_bow_m.fill(0.0f);
  snap.face_truss_sag_m.fill(0.0f);
  snap.core_temp_c.fill(20.0f);
  snap.core_loss_frac.fill(0.0f);

  for (int fl = 0; fl < kWtcFloors; ++fl) {
    float fl_peak_t = 20.0f;
    float fl_fire = 0.0f;
    float fl_bow = 0.0f;
    std::array<double, kWtcFloorSectors> sec_unb{};
    std::array<double, kWtcFloorSectors> sec_pull{};
    countMultiStoryUnbraced(fl, sec_unb, sec_pull);

    for (int f = 0; f < 4; ++f) {
      float f_t = 20.0f;
      int lost = 0;
      for (int k = 0; k < kWtcPerimPerFace; ++k) {
        const int c = f * kWtcPerimPerFace + k;
        f_t = std::max(f_t, perim_temp_c_[idxPerim(fl, c)]);
        if (perim_state_[idxPerim(fl, c)] < 0.25f) ++lost;
      }
      float sag_max = 0.0f;
      float pull_max = 0.0f;
      float gas_max = 20.0f;
      for (int sub = 0; sub < 4; ++sub) {
        const int sec = f * 4 + sub;
        sag_max = std::max(sag_max, truss_sag_m_[idxSec(fl, sec)]);
        pull_max = std::max(pull_max, static_cast<float>(sec_pull[sec]));
        if (!gas_temp_c.empty()) {
          gas_max = std::max(gas_max, gas_temp_c[idxSec(fl, sec)]);
        }
      }
      const float bow_est = std::min(1.5f, sag_max * 0.22f + pull_max * 0.0025f);
      snap.face_temp_c[static_cast<std::size_t>(fl) * 4 + static_cast<std::size_t>(f)] =
          std::max(f_t, gas_max * 0.72f);
      snap.face_loss_frac[static_cast<std::size_t>(fl) * 4 + static_cast<std::size_t>(f)] =
          static_cast<float>(lost) / static_cast<float>(kWtcPerimPerFace);
      snap.face_bow_m[static_cast<std::size_t>(fl) * 4 + static_cast<std::size_t>(f)] = bow_est;
      snap.face_truss_sag_m[static_cast<std::size_t>(fl) * 4 + static_cast<std::size_t>(f)] = sag_max;
      fl_peak_t = std::max(fl_peak_t, std::max(f_t, gas_max));
      fl_fire = std::max(fl_fire, std::clamp((gas_max - 220.0f) / 760.0f, 0.0f, 1.0f));
      fl_bow = std::max(fl_bow, bow_est);
    }

    float c_t_sum = 0.0f;
    int c_lost = 0;
    for (int j = 0; j < kWtcCoreCols; ++j) {
      c_t_sum += core_temp_c_[idxCore(fl, j)];
      if (core_state_[idxCore(fl, j)] < 0.25f) ++c_lost;
    }
    snap.core_temp_c[fl] = c_t_sum / static_cast<float>(kWtcCoreCols);
    snap.core_loss_frac[fl] = static_cast<float>(c_lost) / static_cast<float>(kWtcCoreCols);
    snap.floor_peak_temp_c[fl] = fl_peak_t;
    snap.floor_fire_intensity[fl] = fl_fire;
    snap.floor_bow_m[fl] = fl_bow;
  }
  return snap;
}

void WtcMegasim3DSolver::runStage2And3ThermalStructural() {
  std::array<double, kWtcPerimCols> pp{};
  std::array<double, kWtcCoreCols> pc{};

  // --- STAGE 2: Post-Impact Static Equilibrium BEFORE Fire ---
  double worst_dcr = 0.0;
  double min_sf = 10.0;
  for (int pass = 0; pass < 4; ++pass) {
    bool any_unstable = false;
    for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
      const auto eq = solveStoryEquilibrium(fl, pp, pc);
      worst_dcr = std::max(worst_dcr, eq.max_active_dcr);
      min_sf = std::min(min_sf, eq.sum_cap_n / std::max(eq.weight_n, 1.0));
      if (!eq.stable) any_unstable = true;
    }
    if (!any_unstable) break;
  }

  bool post_impact_stable = true;
  int fail_floor = -1;
  for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
    const auto eq = solveStoryEquilibrium(fl, pp, pc);
    min_sf = std::min(min_sf, eq.sum_cap_n / std::max(eq.weight_n, 1.0));
    if (eq.sum_cap_n < eq.weight_n) {
      post_impact_stable = false;
      fail_floor = fl;
      tilt_dir_x_ = eq.tilt_to_x;
      tilt_dir_z_ = eq.tilt_to_z;
    }
  }
  summary_.post_impact_stable = post_impact_stable;
  summary_.post_impact_worst_dcr = worst_dcr;
  summary_.post_impact_min_sf = min_sf;

  const std::size_t n_sec_tot = static_cast<std::size_t>(kWtcFloors) * kWtcFloorSectors;
  std::vector<float> gas_temp_c(n_sec_tot, 20.0f);
  snapshots_.push_back(captureSnapshot(0.0, gas_temp_c));

  WtcHistorySample h0{};
  h0.time_min = 0.0;
  h0.cap_to_weight_ratio = min_sf;
  h0.max_active_dcr = worst_dcr;
  h0.perim_cols_lost = summary_.ext_cols_severed;
  h0.core_cols_lost = summary_.core_cols_severed;
  history_.push_back(h0);

  if (!post_impact_stable) {
    summary_.collapse_initiated = true;
    summary_.collapse_init_time_min = 0.0;
    summary_.collapse_init_floor_1idx = fail_floor + 1;
    return;
  }

  // --- STAGE 3: NIST NCSTAR 1-5 Traveling Fire, Suspended Ceiling Lag, SFRM Conduction & Creep ---
  std::vector<float> sec_fuel_rem(n_sec_tot, 5400.0f);
  std::vector<std::uint8_t> sec_ignited(n_sec_tot, 0);
  std::vector<float> sec_burn_t(n_sec_tot, 0.0f);
  std::vector<float> sec_glass_heat(n_sec_tot, 0.0f);

  if (cfg_.fire_enabled) {
    for (std::size_t i = 0; i < n_sec_tot; ++i) {
      if (sector_fuel_kg_[i] > 35.0f) {
        sec_ignited[i] = 1;
      }
    }
  }

  const double dt_fire = cfg_.dt_fire_s;
  const double max_fire_s = cfg_.max_fire_min * 60.0;
  double t_sim = 0.0;
  double next_snap_min = 2.0;

  while (!summary_.collapse_initiated && t_sim < max_fire_s) {
    t_sim += dt_fire;
    const double t_min = t_sim / 60.0;

    if (!cfg_.fire_enabled) {
      if (t_min >= next_snap_min || t_sim >= max_fire_s) {
        WtcHistorySample hs = h0;
        hs.time_min = t_min;
        history_.push_back(hs);
        snapshots_.push_back(captureSnapshot(t_min, gas_temp_c));
        next_snap_min += 12.0;
      }
      continue;
    }

    // 1. Traveling fire spread (~18 min per 15.8 m sector -> ~0.88 m/min, NIST NCSTAR 1-5)
    std::vector<std::uint8_t> new_ign = sec_ignited;
    for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
      for (int s = 0; s < kWtcFloorSectors; ++s) {
        const std::size_t si = idxSec(fl, s);
        if (sec_ignited[si] != 0) {
          sec_burn_t[si] += static_cast<float>(dt_fire);
          if (sec_burn_t[si] >= 1080.0f) {
            new_ign[idxSec(fl, (s + 1) % kWtcFloorSectors)] = 1;
            new_ign[idxSec(fl, (s + kWtcFloorSectors - 1) % kWtcFloorSectors)] = 1;
          }
          if (sec_burn_t[si] >= 1200.0f && truss_damage_[si] > 0.04f && fl + 1 < kWtcFloors) {
            new_ign[idxSec(fl + 1, s)] = 1;
          }
        }
      }
    }
    sec_ignited.swap(new_ign);

    // 2. Kawagoe ventilation-controlled compartment gas temperatures + window breakage + ceiling dropout
    std::fill(gas_temp_c.begin(), gas_temp_c.end(), 20.0f);
    for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
      for (int s = 0; s < kWtcFloorSectors; ++s) {
        const std::size_t si = idxSec(fl, s);
        if (sec_ignited[si] == 0) continue;
        if (sec_fuel_rem[si] > 0.0f) {
          const double vent = static_cast<double>(window_open_[si]);
          const double burn_rate = 0.85 + 1.65 * vent;
          const double burned = std::min(static_cast<double>(sec_fuel_rem[si]), burn_rate * dt_fire);
          sec_fuel_rem[si] -= static_cast<float>(burned);
          const double ramp = std::min(1.0, static_cast<double>(sec_burn_t[si]) / 720.0);
          double t_target = (500.0 + 480.0 * vent) * ramp;
          if (sector_fuel_kg_[si] > 220.0f && sec_burn_t[si] < 480.0f) {
            t_target += 110.0 * std::sin(kPi * static_cast<double>(sec_burn_t[si]) / 480.0);
          }
          const double tg = 20.0 + t_target;
          gas_temp_c[si] = static_cast<float>(tg);
          if (tg > 500.0 && ceiling_intact_[si] > 0.0f) {
            ceiling_intact_[si] = static_cast<float>(std::max(0.0, ceiling_intact_[si] - dt_fire / 780.0));
          }
          if (tg > 350.0 && window_open_[si] < 0.88f) {
            sec_glass_heat[si] += static_cast<float>((tg - 350.0) * dt_fire);
            if (sec_glass_heat[si] > 1.8e5f) {
              window_open_[si] = std::min(0.90f, window_open_[si] + 0.35f);
            }
          }
        } else {
          const double decay = std::exp(-std::max(0.0, static_cast<double>(sec_burn_t[si]) - 2400.0) / 1600.0);
          gas_temp_c[si] = static_cast<float>(std::max(140.0, 560.0 * decay));
        }
      }
    }

    // 3. SFRM + acoustic ceiling plenum heat transfer into trusses, perimeter & core columns
    for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
      for (int s = 0; s < kWtcFloorSectors; ++s) {
        const std::size_t si = idxSec(fl, s);
        const double tg = static_cast<double>(gas_temp_c[si]);
        const double d_eff_truss = static_cast<double>(truss_sfrm_mm_[si]) +
                                   kWtcAcousticCeilingEqMm * static_cast<double>(ceiling_intact_[si]);

        const double t_bot = stepSteelTemperatureC(truss_bot_temp_c_[si], tg, 145.0, d_eff_truss, dt_fire, 0.50, 4.0);
        const double t_top =
            stepSteelTemperatureC(truss_top_temp_c_[si], 0.85 * tg + 3.0, 38.0, d_eff_truss + 8.0, dt_fire, 0.44, 6.0);
        truss_bot_temp_c_[si] = static_cast<float>(t_bot);
        truss_top_temp_c_[si] = static_cast<float>(t_top);
        summary_.peak_truss_temp_c = std::max(summary_.peak_truss_temp_c, t_bot);

        // Composite open-web floor truss flexural-to-catenary mechanics (NIST NCSTAR 1-6)
        const bool is_long = bp_.sector_is_long_span[s];
        const double l_span = is_long ? kWtcLongSpanM : kWtcShortSpanM;
        const double w_truss = 9750.0;  // N/m
        const double m_dem = (w_truss * l_span * l_span) / 8.0;
        const double m_cap0 = is_long ? 740.0e3 : 490.0e3;
        const double ke_b = nistSteelKe(t_bot);
        const double ky_b = nistSteelKy(t_bot);
        const double ky_top = nistSteelKy(t_top);
        const double m_cap_t = m_cap0 * ky_b * std::max(0.30, 1.0 - 0.55 * static_cast<double>(truss_damage_[si]));
        const double m_def = std::max(0.0, m_dem - m_cap_t);
        const double util_t = m_dem / std::max(m_cap_t, 1.0);

        const double delta_el = (5.0 * w_truss * std::pow(l_span, 4)) / (384.0 * 200.0e9 * ke_b * 3.8e-4);
        const double excess = std::max(0.0, util_t - 0.88);
        const double dsag = (excess > 0.0)
                                ? (2.0e-4 * std::pow(excess, 1.30) * (l_span / kWtcLongSpanM) * dt_fire)
                                : 0.0;
        const double sag = std::min(l_span / 13.0, std::max(static_cast<double>(truss_sag_m_[si]) + dsag,
                                                            std::min(0.16, delta_el)));
        truss_sag_m_[si] = static_cast<float>(sag);
        summary_.max_truss_sag_m = std::max(summary_.max_truss_sag_m, sag);

        const double t_avg = 0.5 * (t_bot + t_top);
        const double delta_slack =
            std::sqrt(std::max(1.0e-4, 0.375 * l_span * l_span * 1.2e-5 * std::max(0.0, t_avg - 20.0)));
        if (m_def > 0.0 && sag > delta_slack * 0.90 && truss_seat_failed_[si] == 0) {
          const double cat_ramp =
              std::clamp((sag - 0.90 * delta_slack) / std::max(0.18, 0.28 * delta_slack), 0.0, 1.0);
          const double h_cat = cat_ramp * (m_def / std::max(sag, 0.42));
          const double h_seat_cap = 418.0e3 * nistSteelKy(0.75 * t_top + 0.25 * t_bot);
          const double h_memb_cap = 3.2e-3 * 344.7e6 * ky_top;
          const double h_truss = std::min(h_cat, std::min(h_seat_cap, h_memb_cap));
          if (h_cat > h_seat_cap * 1.08) {
            truss_seat_failed_[si] = 1;
            truss_pull_kn_[si] = 0.0f;
          } else {
            const double pull_kn = std::min(72.0, 0.5 * h_truss * 1.0e-3);
            truss_pull_kn_[si] = static_cast<float>(pull_kn);
            summary_.max_pull_in_kn = std::max(summary_.max_pull_in_kn, pull_kn);
          }
        } else {
          truss_pull_kn_[si] = 0.0f;
        }
      }

      // Perimeter columns: heated on interior face + webs, cooled on exterior aluminum facade by 20 C wind
      for (int i = 0; i < kWtcPerimCols; ++i) {
        const double tg_p = static_cast<double>(gas_temp_c[idxSec(fl, bp_.perim_sector[i])]);
        const double hp_a = (1.9 * kWtcPerimBoxOuterM) /
                            std::max(static_cast<double>(bp_.perimSection(fl, i).area_m2), 1.0e-4);
        const double tp = stepSteelTemperatureC(perim_temp_c_[idxPerim(fl, i)], tg_p, hp_a,
                                                perim_sfrm_mm_[idxPerim(fl, i)], dt_fire, 0.44, 24.0);
        perim_temp_c_[idxPerim(fl, i)] = static_cast<float>(tp);
        summary_.peak_perim_temp_c = std::max(summary_.peak_perim_temp_c, tp);
      }

      // Core columns: enclosed inside core shafts/corridors
      for (int j = 0; j < kWtcCoreCols; ++j) {
        const int ns = bp_.core_nearest_sector[j];
        const double tg_c = 0.50 * static_cast<double>(gas_temp_c[idxSec(fl, ns)]) +
                            0.25 * static_cast<double>(gas_temp_c[idxSec(fl, (ns + 1) % kWtcFloorSectors)]) +
                            0.25 * static_cast<double>(gas_temp_c[idxSec(fl, (ns + kWtcFloorSectors - 1) % kWtcFloorSectors)]);
        const double hp_a_c = 1.25 / std::max(static_cast<double>(bp_.coreSection(fl, j).area_m2), 1.0e-4);
        const double tc = stepSteelTemperatureC(core_temp_c_[idxCore(fl, j)], tg_c, hp_a_c,
                                                core_sfrm_mm_[idxCore(fl, j)], dt_fire, 0.36, 9.0);
        core_temp_c_[idxCore(fl, j)] = static_cast<float>(tc);
        summary_.peak_core_temp_c = std::max(summary_.peak_core_temp_c, tc);
      }
    }

    // 4. Nonlinear 3D equilibrium & Fields-Fields thermal creep
    double step_min_cap_ratio = 10.0;
    double step_max_dcr = 0.0;
    double step_max_bow = 0.0;
    for (int fl = impact_fl_lo_; fl <= impact_fl_hi_; ++fl) {
      const auto eq = solveStoryEquilibrium(fl, pp, pc);
      step_min_cap_ratio = std::min(step_min_cap_ratio, eq.sum_cap_n / std::max(eq.weight_n, 1.0));
      step_max_dcr = std::max(step_max_dcr, eq.max_active_dcr);
      step_max_bow = std::max(step_max_bow, eq.max_bow_m);
      summary_.max_wall_bow_m = std::max(summary_.max_wall_bow_m, eq.max_bow_m);

      if (eq.sum_cap_n < eq.weight_n) {
        summary_.collapse_initiated = true;
        summary_.collapse_init_time_min = t_min;
        summary_.collapse_init_floor_1idx = fl + 1;
        tilt_dir_x_ = eq.tilt_to_x;
        tilt_dir_z_ = eq.tilt_to_z;
        break;
      }

      // Advance Fields & Fields thermal creep under actual redistributed column axial stresses
      for (int j = 0; j < kWtcCoreCols; ++j) {
        if (core_state_[idxCore(fl, j)] > 0.05f && core_temp_c_[idxCore(fl, j)] > 360.0f) {
          const auto& sec = bp_.coreSection(fl, j);
          const double sig = pc[j] / std::max(static_cast<double>(sec.area_m2), 1.0e-5);
          const double rate = nistFieldsFieldsCreepRate(
              core_temp_c_[idxCore(fl, j)], sig, sec.fy_pa, core_creep_[idxCore(fl, j)]);
          core_creep_[idxCore(fl, j)] += static_cast<float>(rate * dt_fire);
        }
      }
      for (int i = 0; i < kWtcPerimCols; ++i) {
        if (perim_state_[idxPerim(fl, i)] > 0.05f && perim_temp_c_[idxPerim(fl, i)] > 360.0f) {
          const auto& sec = bp_.perimSection(fl, i);
          const double sig = pp[i] / std::max(static_cast<double>(sec.area_m2), 1.0e-5);
          const double rate = nistFieldsFieldsCreepRate(
              perim_temp_c_[idxPerim(fl, i)], sig, sec.fy_pa, perim_creep_[idxPerim(fl, i)]);
          perim_creep_[idxPerim(fl, i)] += static_cast<float>(rate * dt_fire);
        }
      }
    }

    if (summary_.collapse_initiated || t_min >= next_snap_min || t_sim >= max_fire_s) {
      int p_lost = 0;
      int c_lost = 0;
      const int rep_fl = summary_.collapse_initiated ? (summary_.collapse_init_floor_1idx - 1)
                                                     : (cfg_.impact_floor_1idx - 1);
      for (int i = 0; i < kWtcPerimCols; ++i) {
        if (perim_state_[idxPerim(rep_fl, i)] < 0.25f) ++p_lost;
      }
      for (int j = 0; j < kWtcCoreCols; ++j) {
        if (core_state_[idxCore(rep_fl, j)] < 0.25f) ++c_lost;
      }
      WtcHistorySample hs{};
      hs.time_min = t_min;
      hs.cap_to_weight_ratio = step_min_cap_ratio;
      hs.max_active_dcr = step_max_dcr;
      hs.peak_truss_temp_c = summary_.peak_truss_temp_c;
      hs.peak_perim_temp_c = summary_.peak_perim_temp_c;
      hs.peak_core_temp_c = summary_.peak_core_temp_c;
      hs.max_truss_sag_m = summary_.max_truss_sag_m;
      hs.max_pull_in_kn = summary_.max_pull_in_kn;
      hs.max_wall_bow_m = step_max_bow;
      hs.perim_cols_lost = p_lost;
      hs.core_cols_lost = c_lost;
      hs.collapse_active = summary_.collapse_initiated;
      history_.push_back(hs);
      snapshots_.push_back(captureSnapshot(t_min, gas_temp_c));
      next_snap_min += (summary_.collapse_initiated ? 1.0 : 4.0);
    }
  }
}

void WtcMegasim3DSolver::runStage4CollapseOrArrest() {
  if (!summary_.collapse_initiated) {
    summary_.outcome = WtcCollapseOutcome::Survived;
    summary_.outcome_label = "STRUCTURALLY STABLE -- TOWER SURVIVED";
    return;
  }

  const int init_fl = std::clamp(summary_.collapse_init_floor_1idx - 1, 0, kWtcFloors - 1);
  double m_upper = 0.0;
  for (int fl = init_fl; fl < kWtcFloors; ++fl) {
    m_upper += bp_.floor_total_mass_kg[fl];
  }
  const double h_upper = bp_.floor_y_m[kWtcFloors] - bp_.floor_y_m[init_fl];
  const double i_rot = m_upper * (kWtcPlanWidthM * kWtcPlanWidthM + h_upper * h_upper) / 12.0;
  const double tilt_mag = std::hypot(tilt_dir_x_, tilt_dir_z_);
  summary_.tilt_azimuth_deg =
      (tilt_mag > 1.0e-4) ? (std::atan2(tilt_dir_x_, tilt_dir_z_) * (180.0 / kPi)) : 0.0;

  double theta_rad = 0.0;
  double omega_rad_s = 0.0;
  double v_down = 0.0;
  double y_drop = 0.0;
  double m_mov = m_upper;
  double t_col = 0.0;
  constexpr double dt_c = 0.01;
  int curr_fl = init_fl;
  double prog = 0.0;
  double next_rec = 0.0;

  double pe_gj = 0.0;
  double plastic_gj = 0.0;
  double accr_gj = 0.0;

  collapse_frames_.push_back({0.0, 0.0, 0.0, 0.0, curr_fl + 1});

  while (curr_fl >= 0 && t_col < 35.0) {
    const double h_s = bp_.story_h_m[curr_fl];
    double mp_sum = 0.0;
    double p_stat = 0.0;
    for (int i = 0; i < kWtcPerimCols; ++i) {
      const auto& sec = bp_.perimSection(curr_fl, i);
      const double st = static_cast<double>(perim_state_[idxPerim(curr_fl, i)]);
      mp_sum += static_cast<double>(sec.zp_m3) * static_cast<double>(sec.fy_pa) * st;
      p_stat += static_cast<double>(sec.area_m2) * static_cast<double>(sec.fy_pa) * st;
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      const auto& sec = bp_.coreSection(curr_fl, j);
      const double st = static_cast<double>(core_state_[idxCore(curr_fl, j)]);
      mp_sum += static_cast<double>(sec.zp_m3) * static_cast<double>(sec.fy_pa) * st;
      p_stat += static_cast<double>(sec.area_m2) * static_cast<double>(sec.fy_pa) * st;
    }
    p_stat *= 0.68;

    const double e_story_plastic = (5.2 * mp_sum + 95.0e6) * cfg_.stage4_strength_scale;
    const double f_res = (curr_fl == init_fl) ? std::min(e_story_plastic / h_s, m_upper * kWtcGravity * 0.55)
                                              : (e_story_plastic / h_s);
    p_stat *= cfg_.stage4_strength_scale;

    if (curr_fl >= init_fl - 3) {
      const double tau_tilt = m_upper * kWtcGravity * std::min(14.0, tilt_mag * 2.4) * std::cos(theta_rad);
      omega_rad_s += (tau_tilt / std::max(i_rot, 1.0)) * dt_c;
      theta_rad += omega_rad_s * dt_c;
      summary_.max_upper_tilt_deg = std::max(summary_.max_upper_tilt_deg, theta_rad * (180.0 / kPi));
    }

    const double f_air = 0.5 * 1.225 * (kWtcPlanWidthM * kWtcPlanWidthM) * 0.85 * v_down * v_down;
    const double v_new = v_down + (kWtcGravity - (f_res + f_air) / m_mov) * dt_c;
    const double dy = std::max(0.0, 0.5 * (v_down + std::max(0.0, v_new)) * dt_c);

    // Honest Arrest Check!
    if (v_new <= 0.0 && p_stat > m_mov * kWtcGravity) {
      summary_.outcome = WtcCollapseOutcome::ArrestedAtLowerFloor;
      summary_.arrested_floor_1idx = curr_fl + 1;
      summary_.collapse_duration_s = t_col;
      summary_.outcome_label = "COLLAPSE ARRESTED AT FLOOR " + std::to_string(curr_fl + 1);
      collapse_frames_.push_back({t_col, y_drop, theta_rad * (180.0 / kPi), 0.0, curr_fl + 1});
      break;
    }

    v_down = std::max(0.0, v_new);
    y_drop += dy;
    prog += dy;
    pe_gj += m_mov * kWtcGravity * dy * 1.0e-9;
    plastic_gj += f_res * dy * 1.0e-9;
    t_col += dt_c;

    if (prog >= h_s) {
      prog -= h_s;
      const double m_acc = 0.82 * bp_.floor_total_mass_kg[curr_fl];
      const double v_before = v_down;
      v_down = (m_mov / (m_mov + m_acc)) * v_before;
      accr_gj += 0.5 * (m_mov * m_acc / (m_mov + m_acc)) * v_before * v_before * 1.0e-9;
      m_mov += m_acc;
      --curr_fl;
    }

    if (t_col >= next_rec) {
      collapse_frames_.push_back({t_col, y_drop, theta_rad * (180.0 / kPi), v_down, std::max(0, curr_fl + 1)});
      next_rec += 0.12;
    }
  }

  if (curr_fl < 0) {
    summary_.outcome = WtcCollapseOutcome::ProgressiveCollapseToGrade;
    summary_.collapse_duration_s = t_col;
    summary_.outcome_label = "PROGRESSIVE COLLAPSE TO GRADE";
    collapse_frames_.push_back({t_col, y_drop, summary_.max_upper_tilt_deg, v_down, 0});
  }

  summary_.stage4_pe_released_gj = pe_gj;
  summary_.stage4_plastic_hinge_gj = plastic_gj;
  summary_.stage4_accretion_gj = accr_gj;
}

void WtcMegasim3DSolver::jumpToPhase(int phase_idx) {
  for (auto& p : particles_) p.active = false;
  particle_cursor_ = 0;
  if (phase_idx <= 0) {
    play_clock_s_ = 1.0;   // Sleek 3D Boeing 767 clearly visible approaching tower across blue sky!
  } else if (phase_idx == 1) {
    play_clock_s_ = 4.6;   // Mid-impact fireball & penetration
  } else if (phase_idx == 2) {
    play_clock_s_ = 17.5;  // Peak multi-floor traveling fire & bowing
  } else {
    if (summary_.outcome == WtcCollapseOutcome::ArrestedAtLowerFloor) {
      play_clock_s_ = 21.5 + summary_.collapse_duration_s + 0.4;  // Show arrested upper block halted mid-tower!
    } else {
      play_clock_s_ = 25.0;  // Dramatic mid-collapse tilted upper block + dust cloud OR post-burnout survival
    }
  }
  interpolateLiveSnapshot();
  // Pre-seed volumetric plume particles so the very first frame after a phase jump is fully developed!
  if (phase_idx >= 1) {
    for (int k = 0; k < 22; ++k) {
      stepVisualParticles(0.055);
    }
  }
}

WtcMegasimSummary WtcMegasim3DSolver::step(double dt_real_s) {
  const double dt = std::clamp(dt_real_s, 1.0e-4, 0.08);
  const double total_cycle = summary_.collapse_initiated
                                 ? (21.5 + std::max(8.0, summary_.collapse_duration_s) + 4.5)
                                 : 27.0;
  play_clock_s_ += dt * cfg_.playback_speed;
  if (play_clock_s_ > total_cycle) {
    play_clock_s_ = total_cycle;
  }
  interpolateLiveSnapshot();
  stepVisualParticles(dt);
  return summary_;
}

void WtcMegasim3DSolver::interpolateLiveSnapshot() {
  // Timeline mapping:
  //   [0.0 .. 3.2 s]   Phase 0: Approach (impact_s = -0.60 .. 0.0 s -> 120 m approach across blue sky!)
  //   [3.2 .. 7.2 s]   Phase 1: Sub-second impact penetration & fireball (impact_s = 0.0 .. 0.65 s)
  //   [7.2 .. 21.5 s]  Phase 2-3: Multi-floor fire, thermal softening, creep & bowing timelapse
  //   [21.5 s .. end]  Phase 4: Emergent collapse / arrest dynamics OR post-burnout stable survival
  if (play_clock_s_ < 3.2) {
    summary_.current_visual_stage = 0;
    summary_.phase_label = "STAGE 0: AIRCRAFT FINAL APPROACH";
    summary_.playback_impact_s = -0.60 * (1.0 - play_clock_s_ / 3.2);
    summary_.playback_time_min = 0.0;
    summary_.playback_collapse_s = 0.0;
    summary_.live_upper_drop_m = 0.0;
    summary_.live_upper_tilt_deg = 0.0;
    summary_.live_crush_floor_1idx = kWtcFloors;
    summary_.live_peak_temp_c = 20.0;
    summary_.live_cap_ratio = 2.6;
    summary_.live_wall_bow_m = 0.0;
    if (!snapshots_.empty()) {
      live_snap_ = snapshots_.front();
      live_snap_.floor_peak_temp_c.fill(20.0f);
      live_snap_.floor_fire_intensity.fill(0.0f);
      live_snap_.face_temp_c.fill(20.0f);
      live_snap_.face_loss_frac.fill(0.0f);
      live_snap_.core_loss_frac.fill(0.0f);
    }
    return;
  }

  if (play_clock_s_ < 7.2) {
    const double u = (play_clock_s_ - 3.2) / 4.0;
    summary_.current_visual_stage = 1;
    summary_.phase_label = "STAGE 1: 3D IMPACT, SEVERANCE & JET-A FIREBALL";
    summary_.playback_impact_s = 0.65 * u;
    summary_.playback_time_min = 0.0;
    summary_.playback_collapse_s = 0.0;
    summary_.live_upper_drop_m = 0.0;
    summary_.live_upper_tilt_deg = 0.0;
    summary_.live_crush_floor_1idx = kWtcFloors;
    summary_.live_peak_temp_c = 20.0 + 380.0 * std::sin(kPi * std::min(1.0, u));
    summary_.live_cap_ratio = summary_.post_impact_min_sf;
    summary_.live_wall_bow_m = 0.0;
    if (!snapshots_.empty()) {
      live_snap_ = snapshots_.front();
      const float reveal = static_cast<float>(std::clamp(u * 1.4, 0.0, 1.0));
      for (float& v : live_snap_.face_loss_frac) v *= reveal;
      for (float& v : live_snap_.core_loss_frac) v *= reveal;
    }
    return;
  }

  const double fire_end_min = summary_.collapse_initiated
                                  ? std::max(1.0, summary_.collapse_init_time_min)
                                  : cfg_.max_fire_min;
  const double u_fire = std::clamp((play_clock_s_ - 7.2) / 14.3, 0.0, 1.0);
  const double target_min = u_fire * fire_end_min;
  summary_.playback_impact_s = 0.65;
  summary_.playback_time_min = target_min;

  // Interpolate render snapshot from recorded Stage 3 trajectory
  if (!snapshots_.empty()) {
    std::size_t hi = 0;
    while (hi + 1 < snapshots_.size() && snapshots_[hi].time_min < target_min) {
      ++hi;
    }
    const std::size_t lo = (hi > 0) ? (hi - 1) : 0;
    const double dt_s = std::max(1.0e-6, snapshots_[hi].time_min - snapshots_[lo].time_min);
    const float w = (hi == lo) ? 0.0f : static_cast<float>(std::clamp((target_min - snapshots_[lo].time_min) / dt_s, 0.0, 1.0));
    live_snap_.time_min = target_min;
    for (int fl = 0; fl < kWtcFloors; ++fl) {
      live_snap_.floor_peak_temp_c[fl] =
          snapshots_[lo].floor_peak_temp_c[fl] * (1.0f - w) + snapshots_[hi].floor_peak_temp_c[fl] * w;
      live_snap_.floor_fire_intensity[fl] =
          snapshots_[lo].floor_fire_intensity[fl] * (1.0f - w) + snapshots_[hi].floor_fire_intensity[fl] * w;
      live_snap_.floor_bow_m[fl] =
          snapshots_[lo].floor_bow_m[fl] * (1.0f - w) + snapshots_[hi].floor_bow_m[fl] * w;
      live_snap_.core_temp_c[fl] =
          snapshots_[lo].core_temp_c[fl] * (1.0f - w) + snapshots_[hi].core_temp_c[fl] * w;
      live_snap_.core_loss_frac[fl] =
          snapshots_[lo].core_loss_frac[fl] * (1.0f - w) + snapshots_[hi].core_loss_frac[fl] * w;
      for (int f = 0; f < 4; ++f) {
        const std::size_t fi = static_cast<std::size_t>(fl) * 4 + static_cast<std::size_t>(f);
        live_snap_.face_temp_c[fi] = snapshots_[lo].face_temp_c[fi] * (1.0f - w) + snapshots_[hi].face_temp_c[fi] * w;
        live_snap_.face_loss_frac[fi] =
            snapshots_[lo].face_loss_frac[fi] * (1.0f - w) + snapshots_[hi].face_loss_frac[fi] * w;
        live_snap_.face_bow_m[fi] = snapshots_[lo].face_bow_m[fi] * (1.0f - w) + snapshots_[hi].face_bow_m[fi] * w;
        live_snap_.face_truss_sag_m[fi] =
            snapshots_[lo].face_truss_sag_m[fi] * (1.0f - w) + snapshots_[hi].face_truss_sag_m[fi] * w;
      }
    }
  }

  // Interpolate history telemetry scalars
  if (!history_.empty()) {
    std::size_t hi = 0;
    while (hi + 1 < history_.size() && history_[hi].time_min < target_min) ++hi;
    const std::size_t lo = (hi > 0) ? (hi - 1) : 0;
    const double dt_h = std::max(1.0e-6, history_[hi].time_min - history_[lo].time_min);
    const double w = (hi == lo) ? 0.0 : std::clamp((target_min - history_[lo].time_min) / dt_h, 0.0, 1.0);
    summary_.live_peak_temp_c =
        history_[lo].peak_truss_temp_c * (1.0 - w) + history_[hi].peak_truss_temp_c * w;
    summary_.live_cap_ratio =
        history_[lo].cap_to_weight_ratio * (1.0 - w) + history_[hi].cap_to_weight_ratio * w;
    summary_.live_wall_bow_m =
        history_[lo].max_wall_bow_m * (1.0 - w) + history_[hi].max_wall_bow_m * w;
  }

  if (play_clock_s_ < 21.5) {
    summary_.current_visual_stage = 2;
    summary_.phase_label = cfg_.fire_enabled
                               ? "STAGE 3: TRAVELING FIRE, CREEP & TRUSS PULL-IN"
                               : "STAGE 2: POST-IMPACT STATIC EQUILIBRIUM (NO FIRE)";
    summary_.playback_collapse_s = 0.0;
    summary_.live_upper_drop_m = 0.0;
    summary_.live_upper_tilt_deg = 0.0;
    summary_.live_crush_floor_1idx = kWtcFloors;
    return;
  }

  // Phase 4: Emergent Collapse / Arrest OR Honest Survival
  summary_.current_visual_stage = 3;
  if (!summary_.collapse_initiated || collapse_frames_.empty()) {
    summary_.phase_label = "STAGE 4: STABLE EQUILIBRIUM -- TOWER SURVIVED";
    summary_.playback_collapse_s = 0.0;
    summary_.live_upper_drop_m = 0.0;
    summary_.live_upper_tilt_deg = 0.0;
    summary_.live_crush_floor_1idx = kWtcFloors;
    return;
  }

  const double col_t = play_clock_s_ - 21.5;
  summary_.playback_collapse_s = std::min(col_t, summary_.collapse_duration_s);
  std::size_t hi = 0;
  while (hi + 1 < collapse_frames_.size() && collapse_frames_[hi].t_s < summary_.playback_collapse_s) {
    ++hi;
  }
  const std::size_t lo = (hi > 0) ? (hi - 1) : 0;
  const double dt_f = std::max(1.0e-6, collapse_frames_[hi].t_s - collapse_frames_[lo].t_s);
  const double w =
      (hi == lo) ? 0.0 : std::clamp((summary_.playback_collapse_s - collapse_frames_[lo].t_s) / dt_f, 0.0, 1.0);
  summary_.live_upper_drop_m =
      collapse_frames_[lo].drop_m * (1.0 - w) + collapse_frames_[hi].drop_m * w;
  summary_.live_upper_tilt_deg =
      collapse_frames_[lo].tilt_deg * (1.0 - w) + collapse_frames_[hi].tilt_deg * w;
  summary_.live_crush_floor_1idx = static_cast<int>(
      std::round(static_cast<double>(collapse_frames_[lo].crush_floor_1idx) * (1.0 - w) +
                 static_cast<double>(collapse_frames_[hi].crush_floor_1idx) * w));
  summary_.phase_label = (summary_.outcome == WtcCollapseOutcome::ArrestedAtLowerFloor)
                             ? "STAGE 4: EMERGENT COLLAPSE ARRESTED"
                             : "STAGE 4: EMERGENT PROGRESSIVE COLLAPSE";
}

WtcMegasim3DSolver::AircraftPose3D WtcMegasim3DSolver::liveAircraftPose() const noexcept {
  AircraftPose3D pose{};
  pose.fx = static_cast<float>(f_hat_[0]);
  pose.fy = static_cast<float>(f_hat_[1]);
  pose.fz = static_cast<float>(f_hat_[2]);
  pose.rx = static_cast<float>(r_hat_[0]);
  pose.ry = static_cast<float>(r_hat_[1]);
  pose.rz = static_cast<float>(r_hat_[2]);
  pose.ux = static_cast<float>(u_hat_[0]);
  pose.uy = static_cast<float>(u_hat_[1]);
  pose.uz = static_cast<float>(u_hat_[2]);

  if (summary_.current_visual_stage >= 2) {
    pose.visible = false;
    pose.intact_frac = 0.0f;
    return pose;
  }
  // At playback_impact_s == 0.0, aircraft nose (lz = +24.25 m) touches p_impact_!
  const double dist_cg = summary_.playback_impact_s * cfg_.impact_speed_m_s - 24.25;
  pose.cx = static_cast<float>(p_impact_[0] + dist_cg * f_hat_[0]);
  pose.cy = static_cast<float>(p_impact_[1] + dist_cg * f_hat_[1]);
  pose.cz = static_cast<float>(p_impact_[2] + dist_cg * f_hat_[2]);
  if (summary_.playback_impact_s <= 0.0) {
    pose.intact_frac = 1.0f;
    pose.visible = true;
  } else {
    const double pen = summary_.playback_impact_s * cfg_.impact_speed_m_s / ac_.length_m;
    pose.intact_frac = static_cast<float>(std::clamp(1.0 - pen, 0.0, 1.0));
    pose.visible = (pose.intact_frac > 0.04f);
  }
  return pose;
}

float WtcMegasim3DSolver::nextRand01() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<float>((rng_ >> 8) & 0x00FFFFFFu) / 16777216.0f;
}

void WtcMegasim3DSolver::spawnParticle(float x, float y, float z,
                                       float vx, float vy, float vz,
                                       float rad, float temp_norm,
                                       float max_age, std::uint8_t kind) {
  auto& p = particles_[static_cast<std::size_t>(particle_cursor_)];
  particle_cursor_ = (particle_cursor_ + 1) % kMaxParticles;
  p.x = x;
  p.y = y;
  p.z = z;
  p.vx = vx;
  p.vy = vy;
  p.vz = vz;
  p.radius = rad;
  p.temp_norm = temp_norm;
  p.age_s = 0.0f;
  p.max_age_s = max_age;
  p.kind = kind;
  p.active = true;
}

void WtcMegasim3DSolver::stepVisualParticles(double dt_real_s) {
  const float dt = static_cast<float>(dt_real_s);
  const float ix = static_cast<float>(p_impact_[0]);
  const float iy = static_cast<float>(p_impact_[1]);
  const float iz = static_cast<float>(p_impact_[2]);

  // Spawn physically contextual plumes based on current stage
  if (summary_.current_visual_stage == 1 && cfg_.fuel_mass_kg > 500.0) {
    // Jet-A fireball bursting out of impacted & opposite faces + structural debris
    for (int k = 0; k < 14; ++k) {
      const float ang = nextRand01() * 6.283185f;
      const float spd = 12.0f + 36.0f * nextRand01();
      const float ex_z = (cfg_.tower_id == WtcTowerId::Wtc1North) ? -1.0f : 1.0f;
      spawnParticle(ix + (nextRand01() - 0.5f) * 26.0f,
                    iy + (nextRand01() - 0.5f) * 14.0f,
                    iz + ex_z * (2.0f + 6.0f * nextRand01()),
                    std::cos(ang) * spd * 0.65f,
                    6.0f + 22.0f * nextRand01(),
                    ex_z * (18.0f + 28.0f * nextRand01()),
                    3.2f + 4.5f * nextRand01(),
                    0.72f + 0.28f * nextRand01(),
                    1.6f + 1.0f * nextRand01(),
                    0);
    }
    for (int k = 0; k < 5; ++k) {
      spawnParticle(ix + (nextRand01() - 0.5f) * 22.0f,
                    iy + (nextRand01() - 0.5f) * 12.0f,
                    iz,
                    static_cast<float>(f_hat_[0]) * 45.0f + (nextRand01() - 0.5f) * 24.0f,
                    (nextRand01() - 0.5f) * 18.0f,
                    static_cast<float>(f_hat_[2]) * 45.0f + (nextRand01() - 0.5f) * 24.0f,
                    1.1f + 1.2f * nextRand01(),
                    0.15f,
                    2.6f,
                    2);
    }
  } else if (summary_.current_visual_stage == 2 && cfg_.fire_enabled) {
    // Buoyant turbulent black/amber smoke plume drifting SE with NYC morning breeze + flames in windows
    for (int k = 0; k < 10; ++k) {
      const bool is_flame = (k < 3);
      const float ox = (nextRand01() - 0.5f) * 54.0f;
      const float oz = (nextRand01() - 0.5f) * 54.0f;
      const float oy = iy + (nextRand01() - 0.5f) * 24.0f;
      spawnParticle(ox, oy, oz,
                    11.0f + 7.0f * nextRand01(),
                    is_flame ? (8.0f + 9.0f * nextRand01()) : (14.0f + 14.0f * nextRand01()),
                    8.0f + 6.0f * nextRand01(),
                    is_flame ? (2.2f + 2.0f * nextRand01()) : (4.5f + 5.5f * nextRand01()),
                    is_flame ? (0.65f + 0.30f * nextRand01()) : (0.04f + 0.08f * nextRand01()),
                    is_flame ? 0.9f : (3.2f + 1.6f * nextRand01()),
                    is_flame ? 0 : 1);
    }
  } else if (summary_.current_visual_stage == 3 && summary_.collapse_initiated) {
    // Pyroclastic concrete dust & steel debris billowing radially from the moving crush front!
    const int cfl = std::clamp(summary_.live_crush_floor_1idx, 0, kWtcFloors - 1);
    const float cy = static_cast<float>(bp_.floor_y_m[cfl]);
    const bool still_falling = (summary_.playback_collapse_s < summary_.collapse_duration_s + 1.2);
    const int n_spawn = still_falling ? 16 : 6;
    for (int k = 0; k < n_spawn; ++k) {
      const float ang = nextRand01() * 6.283185f;
      const float r_ring = 28.0f + 14.0f * nextRand01();
      const float v_rad = still_falling ? (16.0f + 26.0f * nextRand01()) : (8.0f + 12.0f * nextRand01());
      const bool is_deb = (k % 5 == 0);
      spawnParticle(std::cos(ang) * r_ring,
                    std::max(4.0f, cy + (nextRand01() - 0.3f) * 18.0f),
                    std::sin(ang) * r_ring,
                    std::cos(ang) * v_rad,
                    is_deb ? (-14.0f - 18.0f * nextRand01()) : (3.0f + 11.0f * nextRand01()),
                    std::sin(ang) * v_rad,
                    is_deb ? (1.4f + 1.5f * nextRand01()) : (6.5f + 9.0f * nextRand01()),
                    is_deb ? 0.12f : 0.02f,
                    is_deb ? 2.4f : (3.6f + 1.8f * nextRand01()),
                    is_deb ? 2 : 3);
    }
  }

  for (auto& p : particles_) {
    if (!p.active) continue;
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) {
      p.active = false;
      continue;
    }
    if (p.kind == 0) {
      // Rising fireball / flame cools toward dark smoke
      p.vy += 12.0f * dt;
      p.vx *= (1.0f - 0.45f * dt);
      p.vz *= (1.0f - 0.45f * dt);
      p.radius += 3.8f * dt;
      p.temp_norm = std::max(0.05f, p.temp_norm - 0.48f * dt);
    } else if (p.kind == 1) {
      // Buoyant smoke plume expands & drifts downwind
      p.vy += 3.2f * dt;
      p.vx += 2.4f * dt;
      p.radius += 4.2f * dt;
    } else if (p.kind == 2) {
      // Ballistic steel / concrete debris under gravity
      p.vy -= 9.81f * dt;
      if (p.y < 1.0f) {
        p.y = 1.0f;
        p.vy *= -0.15f;
        p.vx *= 0.5f;
        p.vz *= 0.5f;
      }
    } else {
      // Dense pyroclastic concrete dust cloud bills outward & settles slowly near plaza
      p.vy -= 1.8f * dt;
      p.vx *= (1.0f - 0.25f * dt);
      p.vz *= (1.0f - 0.25f * dt);
      p.radius += 6.0f * dt;
      if (p.y < p.radius * 0.45f) {
        p.y = p.radius * 0.45f;
        p.vy = std::max(0.0f, p.vy);
      }
    }
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
  }
}

std::string WtcMegasim3DSolver::statusJson() const {
  char buf[1600];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"phase\":\"%s\",\"outcome\":\"%s\",\"tower\":%d,"
      "\"steel_mass_t\":%.0f,\"total_mass_t\":%.0f,\"aircraft_mass_t\":%.1f,\"impact_ke_mj\":%.0f,"
      "\"ext_severed\":%d,\"core_severed\":%d,\"e_steel_mj\":%.0f,\"e_slab_mj\":%.0f,"
      "\"eng_pen_m\":%.1f,\"eng_exit\":%s,"
      "\"post_impact_stable\":%s,\"post_impact_dcr\":%.3f,\"post_impact_sf\":%.2f,"
      "\"peak_truss_c\":%.0f,\"peak_perim_c\":%.0f,\"peak_core_c\":%.0f,"
      "\"max_sag_m\":%.2f,\"max_pull_kn\":%.1f,\"max_bow_cm\":%.1f,"
      "\"collapsed\":%s,\"init_min\":%.1f,\"init_floor\":%d,\"arrest_floor\":%d,"
      "\"collapse_dur_s\":%.1f,\"max_tilt_deg\":%.1f,\"tilt_az_deg\":%.0f,"
      "\"pe_gj\":%.1f,\"plastic_gj\":%.1f,\"accretion_gj\":%.1f,"
      "\"stage\":%d,\"live_min\":%.1f,\"live_drop_m\":%.1f,\"live_tilt_deg\":%.1f,"
      "\"live_crush_fl\":%d,\"live_temp_c\":%.0f,\"live_cap_ratio\":%.2f,\"stage4_scale\":%.2f}",
      summary_.scenario_name.c_str(), summary_.phase_label.c_str(), summary_.outcome_label.c_str(),
      static_cast<int>(cfg_.tower_id),
      summary_.tower_steel_mass_t, summary_.tower_total_mass_t, summary_.aircraft_mass_t, summary_.impact_ke_mj,
      summary_.ext_cols_severed, summary_.core_cols_severed,
      summary_.impact_energy_steel_mj, summary_.impact_energy_slab_mj,
      summary_.max_engine_penetration_m, summary_.engine_exited_tower ? "true" : "false",
      summary_.post_impact_stable ? "true" : "false", summary_.post_impact_worst_dcr, summary_.post_impact_min_sf,
      summary_.peak_truss_temp_c, summary_.peak_perim_temp_c, summary_.peak_core_temp_c,
      summary_.max_truss_sag_m, summary_.max_pull_in_kn, summary_.max_wall_bow_m * 100.0,
      summary_.collapse_initiated ? "true" : "false", summary_.collapse_init_time_min,
      summary_.collapse_init_floor_1idx, summary_.arrested_floor_1idx,
      summary_.collapse_duration_s, summary_.max_upper_tilt_deg, summary_.tilt_azimuth_deg,
      summary_.stage4_pe_released_gj, summary_.stage4_plastic_hinge_gj, summary_.stage4_accretion_gj,
      summary_.current_visual_stage, summary_.playback_time_min,
      summary_.live_upper_drop_m, summary_.live_upper_tilt_deg,
      summary_.live_crush_floor_1idx, summary_.live_peak_temp_c, summary_.live_cap_ratio,
      cfg_.stage4_strength_scale);
  return std::string(buf);
}

std::string WtcMegasim3DSolver::plotJson() const {
  std::ostringstream os;
  os << "{\"history\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i > 0) os << ',';
    const auto& h = history_[i];
    char row[220];
    std::snprintf(row, sizeof(row),
                  "{\"t\":%.1f,\"sf\":%.2f,\"tt\":%.0f,\"tp\":%.0f,\"tc\":%.0f,\"sag\":%.2f,\"pull\":%.1f}",
                  h.time_min, h.cap_to_weight_ratio, h.peak_truss_temp_c,
                  h.peak_perim_temp_c, h.peak_core_temp_c, h.max_truss_sag_m, h.max_pull_in_kn);
    os << row;
  }
  os << "],\"collapse\":[";
  for (std::size_t i = 0; i < collapse_frames_.size(); i += std::max<std::size_t>(1, collapse_frames_.size() / 48)) {
    if (i > 0) os << ',';
    const auto& cf = collapse_frames_[i];
    char row[128];
    std::snprintf(row, sizeof(row), "{\"t\":%.2f,\"drop\":%.1f,\"tilt\":%.1f,\"fl\":%d}",
                  cf.t_s, cf.drop_m, cf.tilt_deg, cf.crush_floor_1idx);
    os << row;
  }
  os << "]}";
  return os.str();
}

std::string WtcMegasim3DSolver::floorPlanJson() const {
  const int rep_fl = std::clamp(
      summary_.collapse_initiated ? (summary_.collapse_init_floor_1idx - 1) : (cfg_.impact_floor_1idx - 1),
      0, kWtcFloors - 1);
  std::ostringstream os;
  char hdr[320];
  std::snprintf(
      hdr, sizeof(hdr),
      "{\"floor\":%d,\"tower\":%d,\"width_m\":%.2f,\"p_imp\":[%.2f,%.2f],\"f_hat\":[%.3f,%.3f],"
      "\"wingspan_m\":%.1f,\"eng_pen_m\":%.1f,\"eng_exit\":%s,\"impact_fl\":%d,\"crush_fl\":%d,"
      "\"arrest_fl\":%d,\"perim\":[",
      rep_fl + 1, static_cast<int>(cfg_.tower_id), kWtcPlanWidthM,
      p_impact_[0], p_impact_[2], f_hat_[0], f_hat_[2],
      ac_.wingspan_m, summary_.max_engine_penetration_m, summary_.engine_exited_tower ? "true" : "false",
      cfg_.impact_floor_1idx, summary_.live_crush_floor_1idx, summary_.arrested_floor_1idx);
  os << hdr;
  for (int i = 0; i < kWtcPerimCols; ++i) {
    if (i > 0) os << ',';
    const std::size_t idx = idxPerim(rep_fl, i);
    const int st = (perim_severed_[idx] != 0) ? 1 : ((perim_buckled_[idx] != 0) ? 2 : 0);
    char r[80];
    std::snprintf(r, sizeof(r), "[%.2f,%.2f,%d,%.0f,%.2f]",
                  bp_.perim_x_m[i], bp_.perim_z_m[i], st, perim_temp_c_[idx],
                  bp_.perimSection(rep_fl, i).plate_t_mm);
    os << r;
  }
  os << "],\"core\":[";
  for (int j = 0; j < kWtcCoreCols; ++j) {
    if (j > 0) os << ',';
    const std::size_t idx = idxCore(rep_fl, j);
    const int st = (core_severed_[idx] != 0) ? 1 : ((core_buckled_[idx] != 0) ? 2 : 0);
    char r[80];
    std::snprintf(r, sizeof(r), "[%.2f,%.2f,%d,%.0f,%.1f]",
                  bp_.core_x_m[j], bp_.core_z_m[j], st, core_temp_c_[idx],
                  bp_.coreSection(rep_fl, j).plate_t_mm);
    os << r;
  }
  os << "],\"sectors\":[";
  for (int s = 0; s < kWtcFloorSectors; ++s) {
    if (s > 0) os << ',';
    const std::size_t idx = idxSec(rep_fl, s);
    char r[96];
    std::snprintf(r, sizeof(r), "[%.1f,%.1f,%.2f,%.1f,%.1f,%.0f]",
                  bp_.sector_x_m[s], bp_.sector_z_m[s], truss_sag_m_[idx],
                  truss_pull_kn_[idx], truss_sfrm_mm_[idx], truss_bot_temp_c_[idx]);
    os << r;
  }
  os << "],\"profile\":[";
  bool first_p = true;
  for (int fl = 0; fl < kWtcFloors; fl += 5) {
    if (!first_p) os << ',';
    first_p = false;
    char r[72];
    std::snprintf(r, sizeof(r), "[%d,%.2f,%.1f,%.0f]",
                  fl + 1, bp_.perimSection(fl, 29).plate_t_mm,
                  bp_.coreSection(fl, 0).plate_t_mm, bp_.weight_above_n[fl] * 1.0e-6);
    os << r;
  }
  os << "]}";
  return os.str();
}

std::string WtcMegasim3DSolver::exportVtk3D() const {
  // ParaView Legacy VTK 4.2 PolyData of all 110 stories x (236 perimeter + 47 core) = 31,130 column nodes!
  constexpr int kColsPerFloor = kWtcPerimCols + kWtcCoreCols;
  constexpr int kTotalPts = kWtcFloors * kColsPerFloor;
  std::ostringstream os;
  os << "# vtk DataFile Version 4.2\n"
     << "WTC Millimeter Structural Multiphysics (NIST NCSTAR 1) - " << summary_.scenario_name << "\n"
     << "ASCII\n"
     << "DATASET POLYDATA\n"
     << "POINTS " << kTotalPts << " float\n";
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    const float y = static_cast<float>(0.5 * (bp_.floor_y_m[fl] + bp_.floor_y_m[fl + 1]));
    for (int i = 0; i < kWtcPerimCols; ++i) {
      os << static_cast<float>(bp_.perim_x_m[i]) << ' ' << y << ' ' << static_cast<float>(bp_.perim_z_m[i]) << '\n';
    }
    for (int j = 0; j < kWtcCoreCols; ++j) {
      os << static_cast<float>(bp_.core_x_m[j]) << ' ' << y << ' ' << static_cast<float>(bp_.core_z_m[j]) << '\n';
    }
  }
  os << "POINT_DATA " << kTotalPts << "\n"
     << "SCALARS temperature_C float 1\nLOOKUP_TABLE default\n";
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    for (int i = 0; i < kWtcPerimCols; ++i) os << perim_temp_c_[idxPerim(fl, i)] << '\n';
    for (int j = 0; j < kWtcCoreCols; ++j) os << core_temp_c_[idxCore(fl, j)] << '\n';
  }
  os << "SCALARS remaining_state float 1\nLOOKUP_TABLE default\n";
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    for (int i = 0; i < kWtcPerimCols; ++i) os << perim_state_[idxPerim(fl, i)] << '\n';
    for (int j = 0; j < kWtcCoreCols; ++j) os << core_state_[idxCore(fl, j)] << '\n';
  }
  os << "SCALARS plate_thickness_mm float 1\nLOOKUP_TABLE default\n";
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    for (int i = 0; i < kWtcPerimCols; ++i) os << bp_.perimSection(fl, i).plate_t_mm << '\n';
    for (int j = 0; j < kWtcCoreCols; ++j) os << bp_.coreSection(fl, j).plate_t_mm << '\n';
  }
  return os.str();
}

}  // namespace ms
