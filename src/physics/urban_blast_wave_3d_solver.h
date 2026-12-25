// SPDX-License-Identifier: AGPL-3.0-only
// Complex East-to-West Mega Blast Wave 3D Multiphysics Solver 2.0 (Scene 94 / Tab #50):
// True element-by-element & brick-by-brick structural fracture under a large supersonic
// Friedlander / Mach-Stem shock wave sweeping from the EAST (+X) toward the WEST (-X):
//   1. Brick Industrial Workshop #2: 112 staggered 6-DOF brick-masonry wall blocks with cohesive
//      mortar bonds (center-span envelope blowout -> jagged corner teeth + flying brick cascade!)
//   2. 26 m Industrial Smokestack: 72 hollow-core curved masonry segments (12 tiers x 6 arcs)
//      cracking on the windward tensile face and disintegrating mid-air into flying bricks & red dust!
//   3. 5-Story Residential Apartment Building: persistent inner RC floor slabs, interior rooms & rebar
//      skeleton clad in 64 individual precast wall panels, spandrels, piers, balcony slabs & 45 windows
//      (NO monolithic room-cubes — exterior walls blow off exposing rooms, slabs & bent rebar!)
//   4. 2-Story Timber Suburban House: 12-brick stove chimney + 42 individual roof tiles, rafters & planks!
//   5. Steel Industrial Hall #1: triangulated truss portal frames + yellow bridge crane + 34 crumpling
//      corrugated panels + brick plinth + heavy steel rail tank car derailing & rolling Westward!
//   6. Open 4-leg HV Lattice Pylon, 8 Streetlamps & 16 Genuine DriveSim High+ CC0 GLB Trees
//      (bend, Bark_branches shear, mid-trunk snap, flying dark bark, pale wood splinters, branches & leaves).
// References: Kingery & Bulmash (1984), Kinney & Graham (1985), Glasstone & Dolan (1977), UFC 3-340-02.
#pragma once

#include <string>
#include <vector>

#include "physics/tree_blast_wave_3d_solver.h"

namespace ms {

enum class UrbanBlastPreset {
  MegaAirburst15KtEast = 0,     // 15 kt Eastward Mach Stem (brick wall blowout, hollow chimney shatter, shed strip, 45 windows)
  ExtremeMach50KtEast = 1,      // 50 kt Extreme Mach Wave (5F residential exterior walls & floor slabs collapse exposing rooms/rebar!)
  PortPlantExplosion20tEast = 2 // 20 t Port/Plant Blast (steep spatial damage gradient E -> W)
};

[[nodiscard]] UrbanBlastPreset parseUrbanBlastPreset(const std::string& s) noexcept;
[[nodiscard]] const char* urbanBlastPresetLabel(UrbanBlastPreset p) noexcept;

struct UrbanBlastWaveConfig {
  UrbanBlastPreset preset = UrbanBlastPreset::MegaAirburst15KtEast;
  double yield_tons_tnt = 0.0;       // 0 = auto from preset (20 t, 15000 t = 15 kt, 50000 t = 50 kt)
  double east_standoff_m = 1100.0;   // Epicenter distance East (+X) of district center (m)
  double hob_m = 320.0;              // Height of burst (m; 0 = surface, >0 = Mach Stem airburst)
  double structural_strength = 1.0;  // Multiplier on building resistance [0.45 .. 1.85]
};

/// 6-DOF Detachable Sheet / Plank / Rafter / Tile with true physical mass (kg), inertia & projected area (m^2)!
struct UrbanCladdingPanel3D {
  int id = 0;
  int group = 0;          // 0=SteelHallWall, 1=SteelHallRoof, 2=BrickShopRoof, 3=TimberPlank, 4=TimberRoofTile, 5=AptParapet, 6=TimberRafter
  double hx = 1.5, hy = 1.5, hz = 0.08;
  double mass_kg = 95.0;  // Real physical mass from material density & sheet thickness
  double area_m2 = 8.0;   // Real face surface area for quadratic aerodynamic drag & lift
  double cd = 1.15;       // Flat-plate aerodynamic drag coefficient
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double fail_p_kpa = 14.0;
  double reflected_mul = 1.0;
  double crumple = 0.0;   // [0..1] plastic sheet bending/buckling once torn loose
  double scorch = 0.0;
  bool detached = false;
  bool grounded = false;
};

/// 6-DOF Individual Masonry Brick Block, Hollow Chimney Arc, Precast Wall Panel, Balcony Slab,
/// or RC Floor Slab — integrated by true F = m*a with material density (1900-2400 kg/m^3) & rubble stacking!
struct UrbanMasonryBlock3D {
  int id = 0;
  int kind = 0;           // 0=ChimneyArcBrick, 1=BrickWorkshopBlock, 2=AptExteriorWallPanel,
                          // 3=AptFloorSlab, 4=AptBalconySlab, 5=StoveChimneyBrick, 6=HallBrickPlinth
  int section = 0;
  int floor = 0;
  int variant = 0;
  double hx = 0.6, hy = 0.4, hz = 0.2;
  double mass_kg = 1200.0;  // Real SI mass: rho * 8*hx*hy*hz (brick 1900, RC concrete 2400 kg/m^3!)
  double area_m2 = 2.0;     // Cross-sectional area exposed to East->West blast flow
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double fail_p_kpa = 28.0;
  double reflected_mul = 1.35;
  double damage = 0.0;
  double scorch = 0.0;
  bool failed = false;
  bool grounded = false;
};

/// Individual Breakable Architectural Window Pane (sequential East-to-West blowout!).
struct UrbanWindowPane3D {
  int id = 0;
  int building = 0;       // 0=ApartmentBlock, 1=SteelHallSkylight, 2=BrickWorkshop
  int section = 0;
  int floor = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double w = 1.4, h = 1.5;
  double yaw_rad = 0.0;
  double normal_x = 0.0;
  double fail_p_kpa = 8.0;
  bool shattered = false;
};

/// Thin-Walled Steel Chemical Silo / Tank with East-face inward shell buckling + Westward lean!
struct UrbanSilo3D {
  double x = 0.0, z = 0.0;
  double radius_m = 3.0;
  double height_m = 12.5;
  double dent_east = 0.0;
  double tilt_west_rad = 0.0;
  double tilt_vel = 0.0;
  double scorch = 0.0;
};

/// Heavy Industrial Steel Rail Tank Car on the Eastern rail spur — derails & rolls Westward!
struct UrbanRailTankCar3D {
  double x = 35.0, y = 1.85, z = -22.7;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double roll_rad = 0.0;    // Rolls Westward/sideways off track
  double yaw_rad = 0.0;
  double roll_vel = 0.0;
  bool derailed = false;
};

/// Open 4-Leg HV Lattice Power Pylon or Boulevard Streetlamp bending plastically Westward!
struct UrbanPole3D {
  int kind = 0;             // 0=HV_LatticePylon, 1=StreetLamp
  double x = 0.0, z = 0.0;
  double height_m = 8.5;
  double bend_rad = 0.0;
  double bend_vel = 0.0;
  bool sparked = false;
};

/// 3D Debris & Multi-Material Dust Particle in Scene 94 (true mass & ballistic drag!).
struct UrbanDebrisParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double mass_kg = 4.0;
  double area_m2 = 0.06;
  double scale = 0.4;
  double age_s = 0.0;
  double max_age_s = 4.5;
  double scorch = 0.0;
  bool grounded = false;
  int dust_mat = 0;  // For kind==2 dust: 0=earth/tan, 1=red brick dust, 2=grey concrete dust, 3=dark soot/smoke
  int kind = 0;      // 0=sunlit leaf sprig, 1=pale wood splinter, 2=dust/smoke plume,
                     // 3=glass shard, 4=dark bark shard, 5=ember/spark,
                     // 6=flying individual red brick, 7=flying fractured concrete rubble chunk
};

struct UrbanBlastWaveSummary {
  double sim_time_s = 0.0;
  double blast_age_s = 0.0;
  double wavefront_x_m = 66.0;
  double wavefront_mach = 1.0;
  double east_peak_p_kpa = 0.0;
  double west_peak_p_kpa = 0.0;
  double peak_wind_west_ms = 0.0;
  double peak_suction_east_ms = 0.0;
  double thermal_flash = 0.0;
  double hall_frame_sway_rad = 0.0;
  int panels_total = 0;
  int panels_stripped = 0;
  int masonry_total = 0;
  int masonry_broken = 0;
  int chimney_bricks_fallen = 0;
  int chimney_bricks_total = 0;
  int workshop_bricks_fallen = 0;
  int windows_total = 0;
  int windows_shattered = 0;
  int apt_panels_blown = 0;
  int apt_slabs_collapsed = 0;
  int timber_pieces_lost = 0;
  int flying_bricks = 0;
  int flying_concrete = 0;
  int trees_total = 0;
  int trees_snapped = 0;
  int torn_branches = 0;
  int bark_shards = 0;
  int wood_splinters = 0;
  int glass_shards = 0;
  int airborne_leaves = 0;
  bool tank_car_derailed = false;
  int blast_phase = 0;  // 0=Armed, 1=ThermalFlash, 2=EastToWestMachSweep, 3=NegativeSuctionReversal, 4=Settling
  std::string status_label = "DISTRICT ARMED — LAUNCH EAST BLAST WAVE";
};

class UrbanBlastWave3DSolver {
 public:
  explicit UrbanBlastWave3DSolver(const UrbanBlastWaveConfig& cfg = {});

  void configure(const UrbanBlastWaveConfig& cfg);
  void setLiveParams(double yield_tons_tnt, double east_standoff_m, double structural_strength);
  void armIntactDistrict();
  void detonateFromEast();
  UrbanBlastWaveSummary step(double dt_s);

  [[nodiscard]] const UrbanBlastWaveConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<UrbanCladdingPanel3D>& panels() const noexcept { return panels_; }
  [[nodiscard]] const std::vector<UrbanMasonryBlock3D>& masonry() const noexcept { return masonry_; }
  [[nodiscard]] const std::vector<UrbanWindowPane3D>& windows() const noexcept { return windows_; }
  [[nodiscard]] const std::vector<UrbanSilo3D>& silos() const noexcept { return silos_; }
  [[nodiscard]] const UrbanRailTankCar3D& tankCar() const noexcept { return tank_car_; }
  [[nodiscard]] const std::vector<UrbanPole3D>& poles() const noexcept { return poles_; }
  [[nodiscard]] const std::vector<BlastTreeInstance3D>& trees() const noexcept { return trees_; }
  [[nodiscard]] const std::vector<BlastBranchChunk3D>& branches() const noexcept { return branches_; }
  [[nodiscard]] const std::vector<UrbanDebrisParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const UrbanBlastWaveSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildDistrict();
  void sampleWaveAtX(double x_m, double t_blast_s,
                     double& out_p_kpa, double& out_q_kpa, double& out_wind_x_ms,
                     double& out_rho_air) const noexcept;
  [[nodiscard]] double sampleRubbleFloorY(double x_m, double z_m) const noexcept;
  void depositRubbleHeight(double x_m, double z_m, double dh_m) noexcept;
  void spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                     double scale, double life_s, double scorch, int kind, int count,
                     int seed_base, int dust_mat = 0);
  void spawnTreeBranch(const BlastTreeInstance3D& tr, double wind_x_ms, int count);

  static constexpr int kRubbleNx = 64;
  static constexpr int kRubbleNz = 32;
  double rubble_h_[kRubbleNx * kRubbleNz] = {};  // 2D ground debris pile heightfield (m) over x in [-64,64], z in [-32,32]

  UrbanBlastWaveConfig cfg_{};
  double sim_time_s_ = 0.0;
  double blast_age_s_ = 0.0;
  bool detonated_ = false;
  double shock_speed_ms_ = 402.0;  // True Rankine-Hugoniot physical Mach shock speed U_s = M_s * c_0 (m/s)!
  double start_x_m_ = 66.0;
  double wavefront_x_m_ = 66.0;
  double hall_frame_sway_rad_ = 0.0;
  double hall_frame_sway_vel_ = 0.0;
  double peak_wind_west_seen_ = 0.0;
  double peak_suction_east_seen_ = 0.0;
  bool chimney_cracked_ = false;
  int dust_tick_ = 0;

  std::vector<UrbanCladdingPanel3D> panels_;
  std::vector<UrbanMasonryBlock3D> masonry_;
  std::vector<UrbanWindowPane3D> windows_;
  std::vector<UrbanSilo3D> silos_;
  UrbanRailTankCar3D tank_car_{};
  std::vector<UrbanPole3D> poles_;
  std::vector<BlastTreeInstance3D> trees_;
  std::vector<BlastBranchChunk3D> branches_;
  std::vector<UrbanDebrisParticle3D> particles_;
  UrbanBlastWaveSummary summary_{};
};

}  // namespace ms
