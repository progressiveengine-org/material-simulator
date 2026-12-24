// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/metal_tube_shell_3d_solver.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Authentic roadside objects taken directly from drivesim-org/driving-simulator.cpp
/// (`signs.cpp`, `pedlights.cpp`, `props.cpp`, `stopmodels.cpp`, `levelcrossings.cpp`, `racetrack.cpp`).
enum class DriveSimPropKind : std::uint8_t {
  SignStvo205Yield = 0,       // r=30mm D=60mm H=2.8m galv steel tube + 0.9m StVO 205 Yield triangle
  SignStvo206StopDual = 1,    // r=30mm D=60mm H=3.0m galv steel tube + 0.9m STOP octagon + sub-plate
  TrafficLightCantilever = 2, // Tapered D=168->114mm H=5.8m mast + 3.2m arm + 3-aspect LED heads
  PedestrianLightPole = 3,    // pedlights.cpp: D=100->90mm H=2.6m pole + head at 2.25m + yellow box at 1.05m
  StreetLamp7m = 4,           // props.cpp: tapered D=150->100mm H=7.2m pole + 1.3m arm + glass luminaire
  BusTramShelterGlass = 5,    // stopmodels.cpp: D=76mm columns + 2.4m roof + 12 Voronoi tempered glass panes
  LevelCrossingBoom = 6,      // levelcrossings.cpp: D=110mm mast + 4.2m red/white striped Al boom + shear pin
  ArmcoGuardrailBollard = 7,  // racetrack.cpp/props.cpp: 3mm Armco W-beam on Sigma posts + red/white bollard
};

enum class PoleFoundationKind : std::uint8_t {
  RigidConcreteSocket = 0,    // Embedded 0.30-0.80m in concrete -> strong base Brazier kink
  En12767BreakawaySleeve = 1, // Passive-safety slip-base shear sleeve (EN 12767 HE/NE)
  FlangeAnchorBolts4M20 = 2,  // Baseplate bolted with 4xM20 Class 8.8 anchor bolts
  CorrodedRustedBase = 3,     // Salt-corroded 55% wall thinning at ground line -> jagged snap-off
};

enum class DriveSimVehiclePreset : std::uint8_t {
  Passat3bgSedan = 0,         // 1450 kg, bumper height 0.52 m
  VwT4SuvVan = 1,             // 2400 kg, bumper height 0.68 m
  ActrosHeavyTruck = 2,       // 18000 kg, bumper height 0.88 m
};

struct DriveSimRoadsideConfig {
  DriveSimPropKind prop = DriveSimPropKind::SignStvo205Yield;
  PoleFoundationKind foundation = PoleFoundationKind::RigidConcreteSocket;
  DriveSimVehiclePreset vehicle = DriveSimVehiclePreset::Passat3bgSedan;
  double impact_speed_kmh = 58.0;     // [15 .. 160 km/h]
  double impact_offset_m = 0.14;      // Eccentricity [0 .. 0.45 m] -> induces torsional twist!
  double bumper_height_m = 0.54;      // [0.40 .. 0.95 m]
};

struct RoadsideDebrisPiece {
  int id = 0;
  std::string label;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.4, sy = 0.4, sz = 0.04;
  std::uint32_t color_hex = 0xdc2626u;
  bool detached = false;
  bool is_glass_shard = false;
  bool is_spark = false;
};

struct DriveSimRoadsideSummary {
  double sim_time_s = 0.0;
  double vehicle_x_m = -2.2;
  double vehicle_speed_kmh = 58.0;
  double delta_v_kmh = 0.0;
  double peak_decel_g = 0.0;
  double en1317_asi = 0.0;             // EN 1317 Acceleration Severity Index (<=1.0 Class A, <=1.4 Class B)
  double pole_outer_d_mm = 60.0;
  double pole_wall_t_mm = 2.2;
  double pole_height_m = 2.80;
  double bumper_dent_mm = 0.0;
  double base_kink_deg = 0.0;
  double mid_kink_deg = 0.0;
  double torsional_twist_deg = 0.0;
  double pole_energy_absorbed_kj = 0.0;
  double base_bolt_utilization = 0.0;
  int detached_attachments = 0;
  int shattered_glass_shards = 0;
  int active_sparks = 0;
  bool base_sheared_off = false;
  bool pole_snapped = false;
  bool hit_occurred = false;
  std::string prop_name = "StVO 205 Yield Sign";
  std::string en12767_class = "HE";
  std::string status = "APPROACHING";
};

[[nodiscard]] DriveSimPropKind parseDriveSimPropKind(std::string_view name) noexcept;
[[nodiscard]] PoleFoundationKind parsePoleFoundationKind(std::string_view name) noexcept;
[[nodiscard]] DriveSimVehiclePreset parseDriveSimVehiclePreset(std::string_view name) noexcept;

/// DriveSim Roadside Infrastructure Impact & Tubular Destruction Solver.
/// Reuses `MetalTubeShell3DSolver` for real thin-walled pole denting, Brazier kinking,
/// cantilever-induced Donnell torsional twisting, foundation shear/bolt failure,
/// and flying detached sign plates / Voronoi shelter glass / electrical arc sparks.
class DriveSimRoadsideImpact3DSolver {
 public:
  explicit DriveSimRoadsideImpact3DSolver(const DriveSimRoadsideConfig& cfg = {});

  void reset();
  void setConfig(const DriveSimRoadsideConfig& cfg);
  [[nodiscard]] DriveSimRoadsideSummary step(double dt_s);
  [[nodiscard]] TubeShellMeshData buildDeformedPoleMesh(int n_axial = 30, int n_circ = 20) const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical EN 1317 / EN 12767 reference helper
  [[nodiscard]] static double analyticalEn1317Asi(double ax_g, double ay_g = 0.0, double az_g = 0.0) noexcept;

  [[nodiscard]] const DriveSimRoadsideConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const DriveSimRoadsideSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const MetalTubeShell3DSolver& poleTubeSolver() const noexcept { return tube_solver_; }
  [[nodiscard]] const std::vector<RoadsideDebrisPiece>& attachments() const noexcept { return pieces_; }

 private:
  void configurePropGeometry();

  DriveSimRoadsideConfig cfg_{};
  MetalTubeShell3DSolver tube_solver_{};
  DriveSimRoadsideSummary summary_{};
  std::vector<RoadsideDebrisPiece> pieces_;
  double time_s_ = 0.0;
  double veh_x_m_ = -2.0;
  double veh_v_ms_ = 16.0;
  double veh_mass_kg_ = 1450.0;
  double impact_t_s_ = -1.0;
  double pole_tilt_rad_ = 0.0;
  double pole_omega_ = 0.0;
  double pole_twist_rad_ = 0.0;
  double pole_base_shift_x_ = 0.0;
  double pole_base_shift_y_ = 0.0;
  double foundation_break_kn_ = 48.0;
  double cant_arm_len_m_ = 0.0;
  double cant_arm_mass_kg_ = 0.0;
};

}  // namespace ms
