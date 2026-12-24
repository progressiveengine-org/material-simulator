// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class VehicleTestProtocol : std::uint8_t {
  EuroNcapOdb64 = 0,          // 64 km/h 40% Offset Deformable Barrier frontal crash
  EuroNcapSidePole32 = 1,     // 32 km/h Rigid Side Pole B-pillar & rocker impact
  SuspensionPotholeFatigue = 2,// 100,000 km Belgian Pave S-N Miner fatigue (wishbone + subframe welds)
  CurbStrikeBuckling45 = 3,   // 45 km/h oblique curb impact wheel hub & lower control arm buckling
};

enum class ChassisAlloyKind : std::uint8_t {
  Dp600AhssSteel = 0,
  Al6061Spaceframe = 1,
  CfrpMonocoque = 2,
  Chromoly4130Rollcage = 3,
};

struct VehicleChassisConfig {
  VehicleTestProtocol protocol = VehicleTestProtocol::EuroNcapOdb64;
  ChassisAlloyKind alloy = ChassisAlloyKind::Dp600AhssSteel;
  double vehicle_mass_kg = 1580.0;
  double impact_speed_kmh = 64.0;
  double rail_wall_mm = 2.2;
  double mileage_km = 100000.0;
  bool roll_cage_installed = true;
};

struct ChassisFrameMember3D {
  int id = 0;
  std::string zone;
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x1 = 0.0, y1 = 0.0, z1 = 0.0;
  double stress_mpa = 0.0;
  double plastic_strain = 0.0;
  double fatigue_damage_d = 0.0;
  bool buckled = false;
};

struct VehicleChassisSummary {
  double sim_time_s = 0.0;
  double crush_distance_mm = 0.0;
  double firewall_intrusion_mm = 0.0;
  double peak_decel_g = 0.0;
  double hic15_score = 0.0;
  double absorbed_energy_kj = 0.0;
  double rail_mean_crush_kn = 0.0;
  double wishbone_miner_damage = 0.0;
  double predicted_crack_km = 250000.0;
  int buckled_members = 0;
  int ncap_stars = 5;
  std::string status = "READY";
};

[[nodiscard]] VehicleTestProtocol parseVehicleTestProtocol(std::string_view name) noexcept;
[[nodiscard]] ChassisAlloyKind parseChassisAlloyKind(std::string_view name) noexcept;

/// Full-Vehicle 3D Chassis Subframe, Double-Wishbone Suspension Fatigue & Euro-NCAP Structural Lab:
/// Evaluates Abramowicz-Jones progressive rail folding, firewall intrusion, HIC-15 occupant deceleration,
/// side-pole rocker collapse, and Basquin/Palmgren-Miner suspension fatigue life.
class VehicleChassisFatigue3DSolver {
 public:
  explicit VehicleChassisFatigue3DSolver(const VehicleChassisConfig& cfg = {});

  void reset();
  [[nodiscard]] VehicleChassisSummary step(double dt_s);
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const VehicleChassisConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ChassisFrameMember3D>& members() const noexcept { return members_; }
  [[nodiscard]] const VehicleChassisSummary& summary() const noexcept { return summary_; }

  [[nodiscard]] static double analyticalRailCrushForceKn(
      double flow_stress_mpa, double wall_mm, double side_mm) noexcept;

 private:
  void buildChassisSkeleton();

  VehicleChassisConfig cfg_{};
  std::vector<ChassisFrameMember3D> members_;
  double time_s_ = 0.0;
  double cur_vel_m_s_ = 17.778;
  double crush_m_ = 0.0;
  VehicleChassisSummary summary_{};
};

}  // namespace ms
