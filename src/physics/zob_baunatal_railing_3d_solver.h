// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Authentic ZOB Baunatal platform railing layouts from DriveSim (build_z5_plaza_ground_v11.py).
enum class ZobRailingLayout : std::uint8_t {
  NorthPlatformChicane = 0,  // 4-run staggered red/white Umlaufsperre at ZOB North tram crossing (10 posts)
  SouthPlatformChicane = 1,  // 4-run ZOB South Umlaufsperre + 4 galvanized Fahrradstaender bike hoops
};

/// Real DriveSim GLB vehicle impactors (from drivesim-org/driving-simulator.blend).
enum class ZobVehicleKind : std::uint8_t {
  Passat3Bg = 0,  // VW Passat B5 GP 3BG (1550 kg, passat3bg_lod2.glb)
  BusCitaro = 1,  // Mercedes-Benz Citaro KVG City Bus (12200 kg, bus_citaro_lod2.glb)
  Golf4 = 2,      // VW Golf IV (1280 kg, golf4_lod2.glb)
};

/// Post foundation anchorage type on the ZOB concrete platform slab.
enum class ZobAnchorMode : std::uint8_t {
  CastInConcreteSleeve = 0,  // Authentic 0.65 m cast-in concrete embedment -> spalls concrete + folds at base hinge
  BoltedFlangeBaseplate = 1, // 4x M12 anchor bolts on steel flange -> bolts shear cleanly, uprooting entire post!
};

/// Impact trajectory presets matching DriveSim 3.2.0 proving scenarios.
enum class ZobImpactScenario : std::uint8_t {
  FrontalChicaneBreach = 0,   // Jumps Kasseler Sonderbord curb head-on into staggered Umlaufsperre chicane
  ObliqueSideswipeScrape = 1, // 32 deg glancing skid folding sequential trackside posts & showering sparks
  LowSpeedElasticBump = 2,    // 14 km/h parking/curb bump: elastic flex -> mild plastic dent, arrests car!
  HeavyBusSweep = 3,          // 12.2t Citaro KVG bus wide swing bulldozing entire chicane onto tramway tracks
  BusCanopyPillarCrash = 4,   // 12.2t Citaro bus (or car) slams directly into ZOB DB703 shelter canopy pillar -> column bends & roof collapses!
};

/// Single structural mass node inside the 3D corotational elastoplastic tubular frame graph.
struct RailingNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;  // Rest coordinates
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double inv_mass = 1.0;
  int run_id = 0;
  int post_id = -1;       // >=0 if part of a vertical post
  bool is_anchor = false; // Ground concrete embedded root node
  bool anchor_broken = false;
  bool is_weld_joint = false;
  bool is_bike_rack = false;
  bool is_canopy_pillar = false;
  bool is_sign_post = false;
  double concrete_spall_01 = 0.0;
  double plastic_kink_01 = 0.0;   // Permanent Brazier ovalization / local buckling [0..1]
  double paint_scrape_01 = 0.0;   // Scraped RAL 9016 / RAL 3020 powder coat exposing bare steel [0..1]
};

/// Single hollow circular steel tube segment (0.34 m white/red reflective stripe or vertical post band).
struct RailingTubeSeg3D {
  int a = 0;
  int b = 0;
  double rest_len_m = 0.34;
  double cur_rest_len_m = 0.34;
  double radius_m = 0.032;       // 64 mm OD top rail, 54 mm OD knee rail, 62 mm OD post, 48 mm bike hoop
  double wall_m = 0.0032;        // EN 10219 S235JR steel wall thickness [m]
  double plastic_strain = 0.0;
  double stress_ratio = 0.0;     // Von Mises / yield stress ratio [0..2+]
  double ovalization_01 = 0.0;   // Brazier cross-section flattening [0..1]
  double paint_scrape_01 = 0.0;
  int color_band = 0;            // 0=RAL9016 white, 1=RAL3020 crimson red, 2=galvanized silver, 3=DB703 anthracite canopy pillar
  bool is_post = false;
  bool is_canopy_pillar = false;
  bool is_sign_post = false;
  bool is_weld_end = false;
  bool broken = false;
};

/// Dynamic coupled state of the ZOB Baunatal cantilevered shelter canopy roof, (H) sign, and blue crossing sign.
struct ZobCanopyRoofState3D {
  double p0_top_x = 4.45, p0_top_y = 3.08, p0_top_z = -0.35;
  double p1_top_x = 9.95, p1_top_y = 3.08, p1_top_z = -0.35;
  double roof_cx = 7.20, roof_cy = 3.16, roof_cz = -0.35;
  double roof_pitch_x = 0.06;  // Natural slight roof rain-slope + collapse twist around X
  double roof_yaw_y = 0.0;     // Plan yaw deflection from bent pillar
  double roof_roll_z = 0.0;    // Collapse sag tilt around Z when West pillar buckles!
  double sign_x = 3.45, sign_y = 1.96, sign_z = 0.58;
  double sign_dir_x = 0.0, sign_dir_y = 1.0, sign_dir_z = 0.0;
};

/// Elastoplastic bending hinge connecting two adjacent tube segments (prev -> mid -> next).
struct RailingBendingHinge3D {
  int prev = 0;
  int mid = 0;
  int next = 0;
  double target_ux = 0.0, target_uy = 0.0, target_uz = 0.0;  // Plastic rest direction in (mid - prev) local frame!
  double rest_cos = 1.0;        // Initial cos(angle) between (mid-prev) and (next-mid): +1 collinear, 0 = 90 deg corner/T
  double plastic_angle_rad = 0.0;
  double yield_angle_rad = 0.038;
  double tear_angle_rad = 1.05;
  double moment_capacity_nm = 2750.0;
  bool is_weld_tjoint = false;
  bool broken = false;
};

/// Concrete spall chunks, sheared M12 anchor bolts, and detached debris flying on impact.
struct ZobDebris3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.04, sy = 0.03, sz = 0.04;
  double mass_kg = 0.15;
  std::uint32_t color_hex = 0x9ca3afu;
  int kind = 0;  // 0=concrete_spall, 1=anchor_bolt, 2=paint_flake_red, 3=blue_sign_plate
  bool active = false;
};

/// Incandescent steel-on-steel scraping & weld-rupture spark particle.
struct ZobSpark3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double age_s = 0.0;
  double max_age_s = 0.45;
  bool active = false;
};

/// Live bumper/hood localized dent zone transmitted to the real DriveSim vehicle GLB mesh!
struct VehicleGlbDentZone {
  double local_x = 0.0;  // In vehicle GLB frame (width)
  double local_y = 0.55; // Height above wheel contact
  double local_z = -2.3; // Front = -Z in DriveSim GLB convention!
  double radius_m = 0.35;
  double depth_m = 0.0;  // Permanent inward crumple depth [m]
};

struct ZobBaunatalRailingConfig {
  ZobRailingLayout layout = ZobRailingLayout::NorthPlatformChicane;
  ZobVehicleKind vehicle = ZobVehicleKind::Passat3Bg;
  ZobAnchorMode anchor = ZobAnchorMode::CastInConcreteSleeve;
  ZobImpactScenario scenario = ZobImpactScenario::FrontalChicaneBreach;
  double speed_kmh = 46.0;       // [10 .. 110 km/h] impact speed
  double steel_grade_mpa = 235.0; // [180 .. 460 MPa] S235JR / S355J2H / S460 steel yield strength
};

struct ZobBaunatalRailingSummary {
  double sim_time_s = 0.0;
  double veh_x = 0.0, veh_y = 0.0, veh_z = 4.2;
  double veh_heading_rad = -1.5707963267948966;  // Direction in XZ plane (cos, sin)
  double veh_vx = 0.0, veh_vz = 0.0;
  double veh_speed_kmh = 46.0;
  double veh_pitch_rad = 0.0;
  double veh_roll_rad = 0.0;
  double veh_heave_m = 0.0;
  double veh_half_w = 0.92;
  double veh_half_l = 2.34;
  double veh_height = 1.56;
  double peak_impact_kn = 0.0;
  double energy_absorbed_kj = 0.0;
  double max_kink_deg = 0.0;
  double max_ovalization_pct = 0.0;
  double max_veh_dent_mm = 0.0;
  double pillar_kink_deg = 0.0;
  double canopy_sag_m = 0.0;
  int posts_total = 10;
  int posts_bent = 0;
  int posts_uprooted = 0;
  int welds_broken = 0;
  int tubes_snapped = 0;
  int concrete_spalls = 0;
  bool shelter_glass_shattered = false;
  bool sign_bent = false;
  bool impacted = false;
  bool launched = false;
  std::string outcome = "ARMED";
};

[[nodiscard]] ZobRailingLayout parseZobRailingLayout(std::string_view name) noexcept;
[[nodiscard]] ZobVehicleKind parseZobVehicleKind(std::string_view name) noexcept;
[[nodiscard]] ZobAnchorMode parseZobAnchorMode(std::string_view name) noexcept;
[[nodiscard]] ZobImpactScenario parseZobImpactScenario(std::string_view name) noexcept;

/// Material Simulator 16.0 / DriveSim 3.2.0 Core Prototype (Scene 98):
/// Authentic 1:1 ZOB Baunatal Umlaufsperre Tubular Steel Pedestrian Railing Destruction Solver.
/// Couples a 3D corotational elastoplastic tubular beam-hinge graph (EN 10219 S235JR/S355J2H steel pipes,
/// Brazier ovalization local kinking, concrete base cone spalling / M12 flange bolt shear, welded T-joint
/// rupture) with 2-way rigid-body & live GLB bumper-denting contact against real DriveSim vehicle GLBs.
class ZobBaunatalRailing3DSolver {
 public:
  explicit ZobBaunatalRailing3DSolver(const ZobBaunatalRailingConfig& cfg = {});

  void configure(const ZobBaunatalRailingConfig& cfg);
  void setLiveParams(double speed_kmh, double steel_grade_mpa, ZobAnchorMode anchor);
  void armIntact();
  void launch();
  [[nodiscard]] ZobBaunatalRailingSummary step(double dt_s);

  // Analytical V&V structural mechanics reference laws (Eurocode 3 / EN 10219 / ACI 318)
  [[nodiscard]] static double analyticalTubePlasticMomentNm(
      double od_m, double wall_m, double fy_pa) noexcept;
  [[nodiscard]] static double analyticalBrazierCriticalMomentNm(
      double od_m, double wall_m, double e_pa, double nu = 0.30) noexcept;
  [[nodiscard]] static double analyticalWeldShearCapacityN(
      double od_m, double throat_m, double fu_pa) noexcept;
  [[nodiscard]] static double analyticalConcreteConeBreakoutN(
      double embed_depth_m, double fc_mpa) noexcept;

  [[nodiscard]] const ZobBaunatalRailingConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const ZobBaunatalRailingSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<RailingNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<RailingTubeSeg3D>& tubes() const noexcept { return tubes_; }
  [[nodiscard]] const std::vector<RailingBendingHinge3D>& hinges() const noexcept { return hinges_; }
  [[nodiscard]] const std::vector<ZobDebris3D>& debris() const noexcept { return debris_; }
  [[nodiscard]] const std::vector<ZobSpark3D>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const std::vector<VehicleGlbDentZone>& vehicleDents() const noexcept { return veh_dents_; }
  [[nodiscard]] const ZobCanopyRoofState3D& canopyState() const noexcept { return canopy_; }
  [[nodiscard]] double platformY() const noexcept { return 0.18; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildChicaneGraph();
  void addRailingRun(double x0, double z0, double x1, double z1, int run_id);
  void addBikeRackHoop(double cx, double cz, int run_id);
  void addCanopySupportPillar(double px, double pz, int run_id, int& top_node_out);
  void addCrossingSignPost(double px, double pz, int run_id);
  void substepPhysics(double dt_s);
  void resolveVehicleContacts(double dt_s);
  void solveTubularConstraints(double dt_s);
  void updateCanopyRoofAndGlass(double dt_s);
  void updateDebrisAndSparks(double dt_s);
  void spawnConcreteSpall(double x, double y, double z, int count, bool with_bolts);
  void spawnGlassShards(double x, double y, double z, double vx, double vz, int count);
  void spawnSparks(double x, double y, double z, double vx, double vy, double vz, int count);
  void addVehicleDent(double lx, double ly, double lz, double depth_m);
  double nextRand() noexcept;

  ZobBaunatalRailingConfig cfg_{};
  ZobBaunatalRailingSummary summary_{};
  ZobCanopyRoofState3D canopy_{};
  std::vector<RailingNode3D> nodes_;
  std::vector<RailingTubeSeg3D> tubes_;
  std::vector<RailingBendingHinge3D> hinges_;
  std::vector<ZobDebris3D> debris_;
  std::vector<ZobSpark3D> sparks_;
  std::vector<VehicleGlbDentZone> veh_dents_;
  int pillar0_top_node_ = -1;
  int pillar1_top_node_ = -1;
  int sign_top_node_ = -1;
  int sign_prev_node_ = -1;

  double time_s_ = 0.0;
  double veh_mass_kg_ = 1550.0;
  double veh_iyaw_ = 2850.0;
  double veh_omega_y_ = 0.0;
  double veh_vpitch_ = 0.0;
  double veh_vroll_ = 0.0;
  double veh_vheave_ = 0.0;
  double veh_initial_ke_j_ = 0.0;
  bool curb_hop_done_ = false;
  int next_post_id_ = 0;
  std::uint32_t rng_ = 0x50b32026u;
};

}  // namespace ms
