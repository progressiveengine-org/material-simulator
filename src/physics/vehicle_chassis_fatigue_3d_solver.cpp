// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/vehicle_chassis_fatigue_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

VehicleTestProtocol parseVehicleTestProtocol(std::string_view name) noexcept {
  if (name == "side_pole" || name == "pole") return VehicleTestProtocol::EuroNcapSidePole32;
  if (name == "fatigue" || name == "pothole") return VehicleTestProtocol::SuspensionPotholeFatigue;
  if (name == "curb" || name == "curb_strike") return VehicleTestProtocol::CurbStrikeBuckling45;
  return VehicleTestProtocol::EuroNcapOdb64;
}

ChassisAlloyKind parseChassisAlloyKind(std::string_view name) noexcept {
  if (name == "al6061" || name == "aluminum") return ChassisAlloyKind::Al6061Spaceframe;
  if (name == "cfrp" || name == "carbon") return ChassisAlloyKind::CfrpMonocoque;
  if (name == "4130" || name == "chromoly") return ChassisAlloyKind::Chromoly4130Rollcage;
  return ChassisAlloyKind::Dp600AhssSteel;
}

double VehicleChassisFatigue3DSolver::analyticalRailCrushForceKn(
    double flow_stress_mpa, double wall_mm, double side_mm) noexcept {
  // Abramowicz & Jones (1984) progressive axial folding of square box column:
  // P_m = 13.06 * sigma_0 * t^(5/3) * b^(1/3)
  const double t_m = std::max(0.5, wall_mm) * 1e-3;
  const double b_m = std::max(20.0, side_mm) * 1e-3;
  const double p_n = 13.06 * (flow_stress_mpa * 1e6) * std::pow(t_m, 5.0 / 3.0) * std::pow(b_m, 1.0 / 3.0);
  return p_n * 1e-3;
}

VehicleChassisFatigue3DSolver::VehicleChassisFatigue3DSolver(const VehicleChassisConfig& cfg) : cfg_(cfg) {
  reset();
}

void VehicleChassisFatigue3DSolver::buildChassisSkeleton() {
  members_.clear();
  int id = 1;
  auto add = [&](const char* zone, double x0, double y0, double z0, double x1, double y1, double z1) {
    members_.push_back({id++, zone, x0, y0, z0, x1, y1, z1, 0.0, 0.0, 0.0, false});
  };
  // Front longitudinal crash rails (L/R)
  add("front_rail_L", 1.20, 0.42, -0.52, 2.15, 0.42, -0.52);
  add("front_rail_R", 1.20, 0.42, 0.52, 2.15, 0.42, 0.52);
  add("front_bumper", 2.15, 0.42, -0.68, 2.15, 0.42, 0.68);
  // Firewall & cabin floor rocker sills
  add("firewall_bar", 1.15, 0.45, -0.76, 1.15, 0.92, 0.76);
  add("rocker_sill_L", -1.25, 0.28, -0.78, 1.15, 0.28, -0.78);
  add("rocker_sill_R", -1.25, 0.28, 0.78, 1.15, 0.28, 0.78);
  // A-pillars, B-pillars, roof rails (cabin safety cell)
  add("a_pillar_L", 1.15, 0.92, -0.74, 0.45, 1.44, -0.60);
  add("a_pillar_R", 1.15, 0.92, 0.74, 0.45, 1.44, 0.60);
  add("b_pillar_L", -0.15, 0.28, -0.76, -0.15, 1.44, -0.60);
  add("b_pillar_R", -0.15, 0.28, 0.76, -0.15, 1.44, 0.60);
  add("roof_rail_L", 0.45, 1.44, -0.60, -1.05, 1.42, -0.60);
  add("roof_rail_R", 0.45, 1.44, 0.60, -1.05, 1.42, 0.60);
  add("roof_cross", -0.15, 1.44, -0.60, -0.15, 1.44, 0.60);
  // Double-wishbone front suspension arms + coilover struts
  add("wishbone_FL_low", 1.45, 0.30, -0.45, 1.45, 0.28, -0.86);
  add("wishbone_FL_up", 1.45, 0.56, -0.46, 1.45, 0.54, -0.82);
  add("wishbone_FR_low", 1.45, 0.30, 0.45, 1.45, 0.28, 0.86);
  add("wishbone_FR_up", 1.45, 0.56, 0.46, 1.45, 0.54, 0.82);
  // Rear subframe rails
  add("rear_rail_L", -1.25, 0.40, -0.52, -2.05, 0.42, -0.52);
  add("rear_rail_R", -1.25, 0.40, 0.52, -2.05, 0.42, 0.52);
  if (cfg_.roll_cage_installed) {
    add("rollcage_diag", -0.15, 1.42, -0.58, -0.15, 0.32, 0.72);
    add("rollcage_brace", -0.15, 1.42, 0.58, -1.05, 0.44, 0.54);
  }
}

void VehicleChassisFatigue3DSolver::reset() {
  time_s_ = 0.0;
  crush_m_ = 0.0;
  cur_vel_m_s_ = std::clamp(cfg_.impact_speed_kmh, 10.0, 140.0) / 3.6;
  summary_ = {};
  buildChassisSkeleton();
  (void)step(0.01);
}

VehicleChassisSummary VehicleChassisFatigue3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 0.02);
  time_s_ += dt;

  double flow_mpa = 520.0, endurance_mpa = 240.0;
  if (cfg_.alloy == ChassisAlloyKind::Al6061Spaceframe) { flow_mpa = 295.0; endurance_mpa = 105.0; }
  else if (cfg_.alloy == ChassisAlloyKind::CfrpMonocoque) { flow_mpa = 780.0; endurance_mpa = 380.0; }
  else if (cfg_.alloy == ChassisAlloyKind::Chromoly4130Rollcage) { flow_mpa = 640.0; endurance_mpa = 310.0; }

  const double rail_pm_kn = analyticalRailCrushForceKn(flow_mpa, cfg_.rail_wall_mm, 85.0);
  const double cage_factor = cfg_.roll_cage_installed ? 1.28 : 1.0;
  const double v0 = std::clamp(cfg_.impact_speed_kmh, 10.0, 140.0) / 3.6;
  const double ke_total_kj = 0.5 * cfg_.vehicle_mass_kg * v0 * v0 * 1e-3;

  if (cfg_.protocol == VehicleTestProtocol::EuroNcapOdb64 || cfg_.protocol == VehicleTestProtocol::EuroNcapSidePole32) {
    const double n_active_rails = (cfg_.protocol == VehicleTestProtocol::EuroNcapOdb64) ? 1.45 : 0.95;
    const double f_resist_kn = rail_pm_kn * n_active_rails * cage_factor * (1.0 + 0.35 * crush_m_);
    const double decel_m_s2 = (f_resist_kn * 1000.0) / std::max(500.0, cfg_.vehicle_mass_kg);
    if (cur_vel_m_s_ > 0.0) {
      const double dv = std::min(cur_vel_m_s_, decel_m_s2 * dt);
      crush_m_ += (cur_vel_m_s_ - 0.5 * dv) * dt;
      cur_vel_m_s_ -= dv;
    }
    const double peak_g = decel_m_s2 / 9.81;
    const double pulse_s = std::clamp(0.015, 0.005, 0.036);
    const double hic15 = pulse_s * std::pow(std::max(1.0, peak_g * 0.82), 2.5);
    const double avail_crush_m = (cfg_.protocol == VehicleTestProtocol::EuroNcapOdb64) ? 0.62 : 0.24;
    const double intrusion_mm = std::max(0.0, (crush_m_ - avail_crush_m) * 1000.0);

    int buckled = 0;
    for (auto& m : members_) {
      if (cfg_.protocol == VehicleTestProtocol::EuroNcapOdb64 &&
          (m.zone.find("front_") != std::string::npos || m.zone == "firewall_bar")) {
        m.x1 = std::max(1.15, m.x1 - 0.55 * crush_m_ * dt * 8.0);
        m.stress_mpa = flow_mpa * (0.85 + 0.35 * std::min(1.0, crush_m_ / 0.5));
        m.plastic_strain = std::clamp(crush_m_ / 0.65, 0.0, 0.85);
        m.buckled = (crush_m_ > 0.14);
      } else if (cfg_.protocol == VehicleTestProtocol::EuroNcapSidePole32 &&
                 (m.zone == "b_pillar_L" || m.zone == "rocker_sill_L")) {
        m.z0 = std::min(-0.35, m.z0 + 0.45 * crush_m_ * dt * 6.0);
        m.stress_mpa = flow_mpa * 1.08;
        m.plastic_strain = std::clamp(crush_m_ / 0.35, 0.0, 0.75);
        m.buckled = (crush_m_ > 0.08);
      } else {
        m.stress_mpa = flow_mpa * 0.28;
      }
      if (m.buckled) ++buckled;
    }

    summary_.crush_distance_mm = crush_m_ * 1000.0;
    summary_.firewall_intrusion_mm = intrusion_mm;
    summary_.peak_decel_g = std::max(summary_.peak_decel_g, peak_g);
    summary_.hic15_score = std::max(summary_.hic15_score, hic15);
    summary_.absorbed_energy_kj = std::min(ke_total_kj, f_resist_kn * crush_m_);
    summary_.rail_mean_crush_kn = rail_pm_kn;
    summary_.buckled_members = buckled;
    summary_.ncap_stars = (hic15 < 500.0 && intrusion_mm < 55.0) ? 5
                        : (hic15 < 750.0 && intrusion_mm < 110.0) ? 4
                        : (hic15 < 1000.0 ? 3 : 2);
    summary_.status = (summary_.ncap_stars >= 4) ? "CABIN_CELL_INTACT" : "FIREWALL_INTRUSION_ALERT";
  } else {
    // Suspension Pothole Rainflow + Palmgren-Miner S-N Fatigue OR Curb Strike Buckling
    const double road_g = (cfg_.protocol == VehicleTestProtocol::CurbStrikeBuckling45) ? 6.5 : 2.6;
    const double arm_stress_mpa = (cfg_.vehicle_mass_kg / 1500.0) * road_g * 92.0 / (cfg_.rail_wall_mm / 2.2);
    // Basquin law N_f = 1e6 * (sigma_e / sigma_a)^b, b = 5.2
    const double n_cycles = std::max(1e3, cfg_.mileage_km * 12.0);
    const double nf = 1.0e6 * std::pow(endurance_mpa / std::max(20.0, arm_stress_mpa), 5.2);
    const double miner_d = n_cycles / std::max(100.0, nf);
    const double crack_km = cfg_.mileage_km / std::max(0.01, miner_d);
    int buckled = 0;
    for (auto& m : members_) {
      if (m.zone.find("wishbone") != std::string::npos) {
        m.stress_mpa = arm_stress_mpa;
        m.fatigue_damage_d = miner_d;
        m.buckled = (cfg_.protocol == VehicleTestProtocol::CurbStrikeBuckling45 && arm_stress_mpa > flow_mpa * 0.95) || (miner_d >= 1.0);
        if (m.buckled) ++buckled;
      } else {
        m.stress_mpa = arm_stress_mpa * 0.35;
      }
    }
    summary_.crush_distance_mm = (cfg_.protocol == VehicleTestProtocol::CurbStrikeBuckling45) ? 48.0 : 4.2;
    summary_.peak_decel_g = road_g;
    summary_.rail_mean_crush_kn = rail_pm_kn;
    summary_.wishbone_miner_damage = miner_d;
    summary_.predicted_crack_km = std::min(999999.0, crack_km);
    summary_.buckled_members = buckled;
    summary_.ncap_stars = (miner_d < 0.7 && buckled == 0) ? 5 : (miner_d < 1.0 ? 4 : 2);
    summary_.status = (buckled > 0) ? "WISHBONE_FATIGUE_OR_BUCKLE" : "SUSPENSION_FATIGUE_SAFE";
  }

  summary_.sim_time_s = time_s_;
  return summary_;
}

std::string VehicleChassisFatigue3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"crush_mm\":" << summary_.crush_distance_mm
    << ",\"intrusion_mm\":" << summary_.firewall_intrusion_mm
    << ",\"peak_g\":" << summary_.peak_decel_g
    << ",\"hic15\":" << summary_.hic15_score
    << ",\"pm_kn\":" << summary_.rail_mean_crush_kn
    << ",\"miner_d\":" << summary_.wishbone_miner_damage
    << ",\"crack_km\":" << summary_.predicted_crack_km
    << ",\"stars\":" << summary_.ncap_stars
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
