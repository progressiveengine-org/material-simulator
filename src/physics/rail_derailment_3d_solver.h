// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 101 (Tab #57): 3D High-Speed Rail / Tram Consist Derailment --
// Nadal Flange-Climb Mechanics, Continuously Welded S54 Steel Rail Elastoplastic Buckling,
// B70 Concrete Sleeper Shatter, Live Catenary Wire Snap + 18,000 K Electric Arc Flash,
// Articulated 3-Car Jackknifing & Progressive Engine 0.3.0 PVB/ESG Glass Fracture!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class RailDerailScenario : std::uint8_t {
  CurveOverspeedJackknife = 0,  // 96 km/h curve overspeed (Y/Q > Nadal limit) -> flange climb, mast strike, arc flash & 3-car jackknife!
  ThermalSunKinkBuckle = 1,     // +64 C CWR sun-kink thermal compression (sigma_th = 101 MPa) -> violent S-buckle & bogie flip!
  TramSwitchSplit = 2,          // 64 km/h urban low-floor tram switch split -> bellows twist & broadside glass station canopy strike!
  BrokenRailFatigue = 3,        // 110 km/h transverse fatigue rail break -> bogie ballast drop, 18 sheared sleepers & coupler tear!
};

struct RailDerailConfig {
  RailDerailScenario scenario = RailDerailScenario::CurveOverspeedJackknife;
  double speed_kmh = 96.0;         // Consist entry speed [45 .. 130 km/h]
  double rail_temp_c = 34.0;       // S54 rail temperature [10 .. 72 C] (neutral T0 = 22 C)
  double curve_radius_m = 115.0;   // Effective curve radius [80 .. 450 m]
  double wheel_friction = 0.34;    // Flange steel-on-steel friction mu [0.18 .. 0.45]
};

struct RailCarState3D {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double yaw_rad = 0.0, pitch_rad = 0.0, roll_rad = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double vyaw = 0.0, vpitch = 0.0, vroll = 0.0;
  double length_m = 10.4;
  double width_m = 2.65;
  double height_m = 3.35;
  double crush_nose_m = 0.0;
  bool derailed = false;
  bool front_bogie_off = false;
  bool rear_bogie_off = false;
  bool windshield_cracked = false;
  bool side_glass_shattered = false;
  bool coupler_broken_aft = false;
};

struct RailTrackStation {
  double x = 0.0;
  double z_center = 0.0;      // Undeformed track centerline Z
  double yaw_center = 0.0;    // Track tangent angle
  double dz_left = 0.0;       // Live elastoplastic lateral shift of left (-Z) S54 rail
  double dz_right = 0.0;      // Live elastoplastic lateral shift of right (+Z) S54 rail
  double dy_left = 0.0;       // Vertical rail lift / twist
  double dy_right = 0.0;
  double twist_left = 0.0;    // Roll twist of rail head (rad)
  double twist_right = 0.0;
  double plastic_strain = 0.0;  // [0 .. 1] plastic yield indicator
  bool fractured = false;       // Transverse brittle fatigue gap
};

struct ConcreteSleeperState {
  double x = 0.0, y = 0.08, z = 0.0;
  double yaw = 0.0, pitch = 0.0, roll = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double vrx = 0.0, vry = 0.0, vrz = 0.0;
  bool damaged = false;
  bool dislodged = false;
};

struct CatenaryMastState {
  double x = 0.0, z = 0.0;
  double height_m = 6.4;
  double bend_x_rad = 0.0, bend_z_rad = 0.0;
  double plastic_x_rad = 0.0, plastic_z_rad = 0.0;
  double vbx = 0.0, vbz = 0.0;
  bool struck = false;
  bool wire_snapped = false;
};

struct CatenaryWireNode {
  double x = 0.0, y = 5.45, z = 0.0;
  double vy = 0.0, vz = 0.0;
  bool snapped = false;
};

struct StationCanopyState {
  double x = 10.5, z = 4.6;
  double bend_rad = 0.0;
  double vbend = 0.0;
  bool struck = false;
  bool glass_shattered = false;
};

struct RailDebrisParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double scale = 0.1;
  double age_s = 0.0;
  double max_age_s = 2.0;
  int kind = 0;  // 0=ballast_stone, 1=steel_grind_spark, 2=electric_arc_spark, 3=ballast_dust_plume, 4=glass_shard
  std::uint32_t color_hex = 0x64748bu;
  bool active = false;
};

struct RailMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct RailDerailSummary {
  double sim_time_s = 0.0;
  double lead_speed_kmh = 96.0;
  double nadal_yq_ratio = 0.0;
  double nadal_limit = 1.20;
  double thermal_stress_mpa = 0.0;
  double max_rail_buckle_m = 0.0;
  double max_jackknife_deg = 0.0;
  double max_car_roll_deg = 0.0;
  double max_mast_bend_deg = 0.0;
  double arc_flash_intensity = 0.0;
  double arc_x = 0.0, arc_y = 5.0, arc_z = 0.0;
  int sleepers_sheared = 0;
  int cars_derailed = 0;
  int broken_windows = 0;
  int active_particles = 0;
  bool derailed = false;
  bool catenary_snapped = false;
  bool canopy_struck = false;
  bool launched = false;
  std::string outcome = "CONSIST READY ON S54 TRACK";
};

[[nodiscard]] RailDerailScenario parseRailDerailScenario(std::string_view name) noexcept;

class RailDerailment3DSolver {
 public:
  static constexpr double kGaugeM = 1.435;
  static constexpr double kHalfGaugeM = 0.7175;
  static constexpr double kTrackMinX = -32.0;
  static constexpr double kTrackMaxX = +36.0;
  static constexpr int kRailStations = 68;
  static constexpr int kNumSleepers = 64;

  explicit RailDerailment3DSolver(const RailDerailConfig& cfg = {});

  void configure(const RailDerailConfig& cfg);
  void reset();
  void launch();
  [[nodiscard]] RailDerailSummary step(double dt_s);

  /// Builds live deformable 3D S54 Vignoles steel rail pair mesh (profiled foot+web+head + plastic buckle strain!)
  [[nodiscard]] RailMeshData buildRailPairMesh() const;

  /// Track nominal centerline Z(x) and heading angle yaw(x)
  [[nodiscard]] double trackNominalZ(double x) const noexcept;
  [[nodiscard]] double trackNominalYaw(double x) const noexcept;

  [[nodiscard]] const RailDerailConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const RailDerailSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<RailCarState3D>& cars() const noexcept { return cars_; }
  [[nodiscard]] const std::vector<RailTrackStation>& stations() const noexcept { return stations_; }
  [[nodiscard]] const std::vector<ConcreteSleeperState>& sleepers() const noexcept { return sleepers_; }
  [[nodiscard]] const std::vector<CatenaryMastState>& masts() const noexcept { return masts_; }
  [[nodiscard]] const std::vector<CatenaryWireNode>& wireNodes() const noexcept { return wire_nodes_; }
  [[nodiscard]] const StationCanopyState& canopy() const noexcept { return canopy_; }
  [[nodiscard]] const std::vector<RailDebrisParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] std::string statusJson() const;

  // Analytical wheel-rail & track buckling references
  [[nodiscard]] static double analyticalNadalLimit(double flange_angle_deg, double friction_mu) noexcept;
  [[nodiscard]] static double analyticalRailThermalStressMpa(double rail_temp_c, double neutral_temp_c = 22.0) noexcept;
  [[nodiscard]] static double analyticalCurveLateralYq(double speed_kmh, double curve_radius_m,
                                                       double cant_m = 0.10) noexcept;

 private:
  void spawnBallastAndSparks(double x, double y, double z, double vx_car, double vz_car, int n_ballast, int n_sparks);
  void spawnElectricArcBurst(double x, double y, double z, int count);
  void spawnGlassBurst(double x, double y, double z, double vx, double vz, int count);
  void spawnDustPuff(double x, double y, double z, double vx, double vz, int count);
  double nextRand() noexcept;
  int stationIndexForX(double x) const noexcept;

  RailDerailConfig cfg_{};
  RailDerailSummary summary_{};
  std::vector<RailCarState3D> cars_;
  std::vector<RailTrackStation> stations_;
  std::vector<ConcreteSleeperState> sleepers_;
  std::vector<CatenaryMastState> masts_;
  std::vector<CatenaryWireNode> wire_nodes_;
  StationCanopyState canopy_{};
  std::vector<RailDebrisParticle3D> particles_;

  double time_s_ = 0.0;
  double derail_x_ = -1.5;
  double emit_accum_ = 0.0;
  std::uint32_t rng_ = 0x54D3A119u;
};

}  // namespace ms
