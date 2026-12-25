// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/glass_fracture_3d_solver.h"
#include "physics/metal_tube_shell_3d_solver.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Procedural DriveSim transit stop layouts matching `drivesim-org/driving-simulator.cpp`
/// (`src/render/stopmodels.cpp` + `src/render/transit.cpp`).
enum class TransitStopVariant : std::uint8_t {
  CompactBusShelter26m = 0,  // width=2.6 m (4 corner 70x70 SHS posts), 0.16 m kerb, 1 back glass + side + vitrine
  StandardBusShelter38m = 1, // width=3.8 m (5 posts incl. rear center), 0.16 m kerb, 2 back glass panes + DFI + Zeichen 224 + bin
  TramHubShelter46m = 2,     // width=4.6 m (5 heavy S355 posts), 0.24 m tram kerb, full DFI board + stop lamp + catenary
  SimplePoleBenchStop = 3,   // No glass shelter: Zeichen 224 pole (D=76mm) + standalone wood/cast bench + litter bin + small DFI
};

enum class StopImpactAngleMode : std::uint8_t {
  ObliqueCorner35Deg = 0,    // Car skids at 35 deg over kerb into front corner & poster vitrine
  HeadOnFrontBay = 1,        // Direct perpendicular crash straight into shelter bay & rear glass wall
  BroadsideEndSwipe = 2,     // Side-swipe along kerb shearing front posts, Zeichen 224, bin & DFI sequentially
  RoofGlancingHigh = 3,      // High-bumper bus/truck impact directly into roof fascia & upper columns
};

enum class StopVehiclePreset : std::uint8_t {
  Passat3bg1500kg = 0,       // 1500 kg passenger sedan (bumper 0.52 m)
  VwT4Van2400kg = 1,         // 2400 kg van / SUV (bumper 0.68 m)
  CitaroBus14000kg = 2,      // 14000 kg city bus (bumper 0.80 m)
  ActrosTruck18000kg = 3,    // 18000 kg heavy truck (bumper 0.90 m)
};

enum class StopAnchorMount : std::uint8_t {
  Baseplate4xM12Bolts = 0,   // Standard urban stop baseplate anchored with 4xM12 Class 8.8 bolts
  CastInConcreteFooting = 1, // Rigid cast-in steel columns -> maximum column Brazier folding
  CorrodedUrbanSalt = 2,     // Salt-thinned (-50%) column bases -> early brittle snap-off
};

struct DriveSimTransitStopConfig {
  TransitStopVariant variant = TransitStopVariant::StandardBusShelter38m;
  StopImpactAngleMode angle_mode = StopImpactAngleMode::ObliqueCorner35Deg;
  StopVehiclePreset vehicle = StopVehiclePreset::Passat3bg1500kg;
  StopAnchorMount anchor = StopAnchorMount::Baseplate4xM12Bolts;
  double impact_speed_kmh = 52.0;  // [8 .. 140 km/h]
  double shelter_width_m = 3.80;   // [2.2 .. 4.6 m] (stopmodels.cpp: >3.0m adds 5th center rear post!)
  bool tempered_esg_walls = true;  // True: ESG tempered glass (Voronoi dice); False: laminated safety panes
};

struct StopColumnState {
  int id = 0;
  std::string label;
  double base_x = 0.0, base_z = 0.0;
  double height_m = 2.40;
  double width_mm = 70.0;       // 70x70 mm SHS (stopmodels.cpp p = 0.035 m) or D=76/100 mm round pole
  double wall_t_mm = 3.0;
  bool is_round_pole = false;
  double hit_time_s = -1.0;
  double kink_deg = 0.0;
  double twist_deg = 0.0;
  double dent_mm = 0.0;
  double damage_01 = 0.0;
  bool buckled = false;
  bool sheared_base = false;
  double shift_x = 0.0, shift_z = 0.0;
  double lean_dir_x = 0.0, lean_dir_z = 1.0;
};

struct StopGlassPaneState {
  int id = 0;
  std::string label;
  double cx = 0.0, cy = 1.22, cz = 0.0;
  double w = 1.6, h = 2.20, yaw = 0.0;
  bool is_laminated_roof = false;
  bool shattered = false;
  double crack_01 = 0.0;
  double shatter_time_s = -1.0;
};

struct StopVoronoiGlassShard {
  int pane_id = 0;
  double cx = 0.0, cy = 0.0, cz = 0.0;        // Rest world center on the glass pane (y relative to kerb)
  double px = 0.0, py = 0.0, pz = 0.0;        // Live 3D world center (including kerb height!)
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double base_yaw = 0.0;                      // Pane orientation (0 = rear wall, pi/2 = side wall)
  double frosted_band_01 = 0.0;               // stopmodels.cpp eye-level frosted safety stripe at y = 1.50 m!
  double arrival_s = 0.0;
  bool detached = false;
  std::vector<GlassPoly2D> local_poly;        // Exact convex 2D polygon in pane local (u, v) plane
};

struct StopDebrisObject {
  int id = 0;
  std::string label;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.2, sy = 0.2, sz = 0.04;
  std::uint32_t color_hex = 0x93c5fdu;
  bool active = true;
  bool detached = false;
  bool is_glass_shard = false;
};

struct StopRoofKinematics {
  double cx = 0.0, cy = 2.46, cz = -0.07;
  double width_m = 4.00, depth_m = 1.85;
  double pitch_rad = 0.0;  // Forward/backward tilt around X
  double roll_rad = 0.0;   // Side-to-side tilt around Z
  double yaw_rad = 0.0;
  double drop_m = 0.0;
  double mass_kg = 215.0;
  bool glass_cracked = false;
  bool collapsed_pancake = false;
};

struct DriveSimTransitStopSummary {
  double sim_time_s = 0.0;
  double vehicle_x_m = 0.0;
  double vehicle_y_m = 0.0;
  double vehicle_z_m = -3.0;
  double vehicle_yaw_rad = 0.0;
  double vehicle_pitch_rad = 0.0;  // Kerb-climb nose-up -> column-impact nose-dive pitch
  double vehicle_roll_rad = 0.0;   // Suspension body roll during oblique kerb impact
  double vehicle_speed_kmh = 52.0;
  double delta_v_kmh = 0.0;
  double peak_decel_g = 0.0;
  double kerb_vertical_g = 0.0;
  double en1317_asi = 0.0;
  double kerb_height_m = 0.16;
  double shelter_width_m = 3.80;
  double roof_drop_m = 0.0;
  double roof_tilt_deg = 0.0;
  double max_column_kink_deg = 0.0;
  double energy_absorbed_kj = 0.0;
  double frame_racking_mm = 0.0;
  int total_columns = 0;
  int buckled_columns = 0;
  int sheared_columns = 0;
  int total_glass_panes = 0;
  int shattered_glass_panes = 0;
  int flying_glass_shards = 0;
  int broken_bench_slats = 0;
  int active_sparks = 0;
  bool kerb_climbed = false;
  bool sign_224_knocked = false;
  bool dfi_board_knocked = false;
  bool roof_collapsed = false;
  bool windshield_cracked = false;
  bool bumper_detached = false;
  double hood_crush_01 = 0.0;
  double hood_impact_lat_m = 0.0;  // Lateral offset on vehicle front face where column indents the hood!
  int active_glass_spall = 0;
  std::string outcome_regime = "APPROACHING";
  std::string status = "READY";
};

[[nodiscard]] TransitStopVariant parseTransitStopVariant(std::string_view name) noexcept;
[[nodiscard]] StopImpactAngleMode parseStopImpactAngleMode(std::string_view name) noexcept;
[[nodiscard]] StopVehiclePreset parseStopVehiclePreset(std::string_view name) noexcept;
[[nodiscard]] StopAnchorMount parseStopAnchorMount(std::string_view name) noexcept;

/// Full-Assembly Procedural DriveSim Transit Stop Destruction Solver.
/// Reproduces exact `stopmodels.cpp` geometry: 4- or 5-column 70x70x3mm SHS steel shelter frame,
/// laminated VSG glass roof canopy, ESG tempered rear/side glass walls with frosted band,
/// illuminated Citylight poster vitrine, 3-slat wooden bench, steel litter bin, Zeichen 224 sign
/// post (D=76mm), DFI LED departure board (D=100mm), and 0.16/0.24 m kerb jump dynamics.
class DriveSimTransitStop3DSolver {
 public:
  explicit DriveSimTransitStop3DSolver(const DriveSimTransitStopConfig& cfg = {});

  void reset();
  void setConfig(const DriveSimTransitStopConfig& cfg);
  [[nodiscard]] DriveSimTransitStopSummary step(double dt_s);
  [[nodiscard]] TubeShellMeshData buildDeformedColumnMesh(std::size_t col_idx, int n_axial = 18, int n_circ = 12) const;
  [[nodiscard]] TubeShellMeshData buildDeformedRoofFrameMesh() const;
  [[nodiscard]] FracturedGlassMeshData buildDeformedRoofGlassMesh() const;
  [[nodiscard]] FracturedGlassMeshData buildOpticalStopGlassMesh() const;
  [[nodiscard]] bool isPointInsideCarHull(double wx, double wy, double wz, double shrink_m = 0.0) const noexcept;
  [[nodiscard]] double roofMaxBeamStretchFrac() const noexcept;
  [[nodiscard]] std::string statusJson() const;

  // Analytical reference solutions for Experimental V&V 7.0 (VV-166 .. VV-175)
  [[nodiscard]] static double analyticalShsPlasticMomentKnm(double sy_mpa, double b_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalPortalFrameCollapseForceKn(int n_cols, double mp_knm, double height_m) noexcept;
  [[nodiscard]] static double analyticalKerbClimbEnergyKj(double mass_kg, double kerb_h_m) noexcept;
  [[nodiscard]] static double analyticalEsgGlassRackingThresholdMm(double pane_h_m, double clearance_mm = 8.0) noexcept;

  [[nodiscard]] const DriveSimTransitStopConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const DriveSimTransitStopSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<StopColumnState>& columns() const noexcept { return columns_; }
  [[nodiscard]] const std::vector<StopGlassPaneState>& glassPanes() const noexcept { return panes_; }
  [[nodiscard]] const std::vector<StopDebrisObject>& debris() const noexcept { return debris_; }
  [[nodiscard]] const StopRoofKinematics& roof() const noexcept { return roof_; }

 private:
  void buildProceduralStopAssembly();
  void shatterPaneIntoVoronoiShards(StopGlassPaneState& pane, double imp_vx, double imp_vz);
  void worldToCarLocal(double wx, double wy, double wz, double& lx, double& ly, double& lz) const noexcept;
  void carLocalToWorld(double lx, double ly, double lz, double& wx, double& wy, double& wz) const noexcept;
  [[nodiscard]] double carProfileHeightAt(double lz) const noexcept;
  void resolvePointCarBounce(double& px, double& py, double& pz, double& vx, double& vy, double& vz,
                             double radius_m, double restitution) const noexcept;
  [[nodiscard]] double computeRoofGlobalLiftY() const noexcept;
  [[nodiscard]] std::array<double, 3> deformRoofWorldPt(double lx, double ly, double lz, float& strain_out,
                                                        double cached_lift_y = -1.0) const noexcept;

  DriveSimTransitStopConfig cfg_{};
  DriveSimTransitStopSummary summary_{};
  std::vector<StopColumnState> columns_;
  std::vector<StopGlassPaneState> panes_;
  std::vector<StopVoronoiGlassShard> voronoi_shards_;
  std::vector<GlassSpallParticle3D> glass_spall_;
  std::vector<StopDebrisObject> debris_;
  StopRoofKinematics roof_{};

  double time_s_ = 0.0;
  double veh_x_ = 0.0, veh_y_ = 0.0, veh_z_ = -3.4;
  double veh_vx_ = 0.0, veh_vy_ = 0.0, veh_vz_ = 0.0;
  double veh_yaw_ = 0.0;
  double veh_pitch_ = 0.0, veh_vpitch_ = 0.0;
  double veh_roll_ = 0.0, veh_vroll_ = 0.0;
  double veh_vyaw_ = 0.0;
  double veh_mass_kg_ = 1500.0;
  double veh_bumper_h_m_ = 0.52;
  double veh_half_w_m_ = 0.88;
  double veh_half_l_m_ = 2.25;
  double v0_ms_ = 14.4;
  int next_debris_id_ = 100;
};

}  // namespace ms
