// SPDX-License-Identifier: AGPL-3.0-only
// 1-Kilometer Earth Rift & Directional Mega-Blast 3D Multiphysics Solver (Scene 96 / Tab #52):
// Simulates 4 real-world geophysical techniques capable of opening a ~1,000 m (1 km) linear rift/chasm:
//   1. Row-Charge Canal Excavation (Project Buggy / Taiga linear array of 7 buried charges + Mach-stem
//      constructive interference focusing ejecta perpendicularly into twin lateral ridges!)
//   2. Tectonic Fault Triggering (buried directional trigger charge breaking a critically stressed crustal
//      fault -> bilateral dynamic rupture unzipping a 1 km zigzag chasm with permanent normal-fault scarp!)
//   3. Mega Linear Shaped-Charge / V-Notch Directional Trenching (focused lateral gas wedge slicing a
//      steep-walled 1 km V-shaped granite gorge!)
//   4. Subterranean Karst / Mine-Gallery Chain Collapse (guided underground pressure pulse unzipping a
//      1 km buried limestone cavern roof straight downward into a collapse canyon!)
// Includes a multi-span Steel Truss Highway Bridge, Oil/Gas Pipeline, Brick Depot, HV Pylons & 20 DriveSim
// High+ GLB trees torn apart by true SI Newtonian 6-DOF ballistics (g = 9.81 m/s^2, semi-implicit quadratic
// aerodynamic drag & Coulomb dry friction — ZERO floating debris!).
#pragma once

#include <string>
#include <vector>

#include "physics/tree_blast_wave_3d_solver.h"

namespace ms {

enum class RiftBlastTechnique {
  RowChargeCanal1Km = 0,       // 7 x 15 kt synchronized/zippered buried row charges (Buggy / Taiga 1 km linear canal!)
  TectonicFaultTrigger = 1,    // 50 kt directional trigger unzipping a pre-stressed 1 km tectonic fault (+11 m scarp!)
  DirectionalShapedWedge = 2,  // 80 kt focused V-notch linear shaped charge slicing a steep 1 km granite gorge!
  KarstCavernCollapse = 3      // 25 kt guided underground shock unzipping a 1 km subterranean limestone cavern roof!
};

[[nodiscard]] RiftBlastTechnique parseRiftBlastTechnique(const std::string& s) noexcept;
[[nodiscard]] const char* riftBlastTechniqueLabel(RiftBlastTechnique t) noexcept;

struct KilometerRiftConfig {
  RiftBlastTechnique technique = RiftBlastTechnique::RowChargeCanal1Km;
  double total_yield_kt = 0.0;        // 0 = auto from technique (25..180 kt total energy)
  double target_rift_length_m = 1000.0;  // Target rift length (600 m .. 1100 m; default 1,000 m = 1 km!)
  double charge_dob_m = 62.0;         // Burial depth along rift axis (m)
  double zipper_delay_s = 0.14;       // Propagation delay between sequential charges / rupture pacing (0 = simultaneous!)
};

/// Individual subsurface charge station along the 1-km rift line (7 stations for Row-Charge, 1 trigger for Fault, etc.)
struct RiftChargeNode3D {
  int id = 0;
  double x = 0.0, y = -62.0, z = 0.0;
  double yield_kt = 15.0;
  double detonate_t_s = 0.0;
  double cavity_r_m = 0.0;
  double cavity_max_r_m = 26.0;
  double temp_k = 300.0;
  bool detonated = false;
};

/// 6-DOF Fractured Bedrock Megaboulder, Cliff-Slump Slab, or Bridge / Pipeline / Depot Structural Element!
struct RiftDebrisBody3D {
  int id = 0;
  int kind = 0;       // 0=RockBoulder, 1=CliffSlumpSlab, 2=BridgeDeckTruss, 3=BridgePier,
                      // 4=PipelineSegment, 5=DepotBrickWall, 6=DepotRoofSheet, 7=PylonTower
  int variant = 0;
  double hx = 2.0, hy = 1.5, hz = 2.0;
  double mass_kg = 12000.0;
  double area_m2 = 16.0;
  double cd = 1.10;
  bool flat_sheet = false;
  double init_x = 0.0, init_y = 0.0, init_z = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double launch_t_s = 0.0;
  bool active = true;
  bool detached = false;
  bool grounded = false;
};

/// 3D Dust Curtain, Incandescent Venting Plume, Pipeline Fire & Seismic Sparks!
struct RiftParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double scale = 1.0;
  double age_s = 0.0;
  double max_age_s = 5.0;
  double heat = 0.0;
  int kind = 0;       // 0=EjectaDustWall, 1=IncandescentGasJet, 2=PipelineFire, 3=RockSparks
};

struct KilometerRiftSummary {
  double sim_time_s = 0.0;
  double blast_age_s = 0.0;
  double total_yield_kt = 105.0;
  double active_rift_length_m = 0.0;     // Current unzipped length of the rift (0 -> ~1000 m!)
  double target_rift_length_m = 1000.0;
  double rift_max_width_m = 0.0;         // Rim-to-rim canyon width (m)
  double rift_max_depth_m = 0.0;         // Excavated chasm depth (m)
  double lateral_ridge_height_m = 0.0;   // Twin parallel ejecta ridge height (m)
  double fault_scarp_offset_m = 0.0;     // Permanent vertical tectonic drop across fault (m; >0 in Fault mode!)
  double excavated_volume_m3 = 0.0;      // Total displaced rock/earth volume (millions of m^3!)
  double seismic_mw = 5.2;               // Moment magnitude M_w
  double rupture_speed_ms = 0.0;         // Physical rupture / detonation zipper velocity (m/s)
  double p_wave_radius_m = 0.0;
  int charges_detonated = 0;
  int charges_total = 7;
  int boulders_airborne = 0;
  int boulders_landed = 0;
  int boulders_total = 180;
  int bridge_spans_collapsed = 0;
  int bridge_spans_total = 18;
  bool pipeline_ruptured = false;
  int trees_snapped = 0;
  int blast_phase = 0;  // 0=Armed, 1=ZipperRuptureAndDome, 2=LateralEjectaCurtains, 3=CliffSlumpAndCollapse, 4=KilometerCanyonSettled
  std::string technique_label = "ROW-CHARGE 1 KM CANAL EXCAVATION (BUGGY / TAIGA)";
  std::string status_label = "1-KM RIFT ARRAY ARMED — DETONATE DIRECTIONAL SEQUENCE";
};

class KilometerRift3DSolver {
 public:
  static constexpr int kNx = 88;
  static constexpr int kNz = 44;
  static constexpr double kHalfX = 600.0;     // 1,200 m (1.2 km) East-West crustal block!
  static constexpr double kHalfZ = 240.0;     // 480 m North-South width!
  static constexpr double kCutDepthM = 128.0; // 128 m deep geological cutaway strata!

  explicit KilometerRift3DSolver(const KilometerRiftConfig& cfg = {});

  void configure(const KilometerRiftConfig& cfg);
  void setLiveParams(double total_yield_kt, double target_rift_length_m, double charge_dob_m, double zipper_delay_s);
  void armIntactTerrain();
  void detonate();
  KilometerRiftSummary step(double dt_s);

  /// Stretched Z coordinate clustered densely near the 1-km rift (z = 0) for razor-sharp canyon walls!
  [[nodiscard]] static double gridZAt(int iz) noexcept;
  [[nodiscard]] static double gridXAt(int ix) noexcept;
  /// Analytical centerline Z(x) of the rift (straight for Shaped-Wedge, jagged zigzag for Tectonic Fault, etc.)
  [[nodiscard]] double riftCenterZ(double x_m) const noexcept;
  /// Local unzipped excavation progress [0..1] at longitudinal coordinate x_m
  [[nodiscard]] double riftProgressAtX(double x_m) const noexcept;
  /// Sample live 3D terrain elevation (m) at world (x, z)
  [[nodiscard]] double sampleTerrainY(double x_m, double z_m) const noexcept;
  /// Analytical moment magnitude M_w & expected 1-km trench dimensions
  [[nodiscard]] static double analyticalRiftMagnitudeMw(double total_yield_kt, RiftBlastTechnique tech) noexcept;

  [[nodiscard]] const KilometerRiftConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& terrainHeightGrid() const noexcept { return terrain_y_; }
  [[nodiscard]] const std::vector<RiftChargeNode3D>& charges() const noexcept { return charges_; }
  [[nodiscard]] const std::vector<RiftDebrisBody3D>& bodies() const noexcept { return bodies_; }
  [[nodiscard]] const std::vector<BlastTreeInstance3D>& trees() const noexcept { return trees_; }
  [[nodiscard]] const std::vector<RiftParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const KilometerRiftSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildSite();
  void computeParameters();
  void updateTerrainGrid();
  void spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                     double scale, double life_s, double heat, int kind, int count, int seed_base);

  KilometerRiftConfig cfg_{};
  double sim_time_s_ = 0.0;
  double blast_age_s_ = 0.0;
  bool detonated_ = false;
  bool pipeline_ruptured_ = false;
  double target_width_m_ = 138.0;
  double target_depth_m_ = 44.0;
  double target_ridge_m_ = 13.5;
  double target_scarp_m_ = 0.0;
  double phys_rupture_speed_ms_ = 2800.0;
  double p_wave_r_m_ = 0.0;
  int dust_tick_ = 0;

  std::vector<double> terrain_y_;      // kNx * kNz current elevation (m)
  std::vector<double> x_prog_;         // kNx current excavation progress [0..1] along the 1-km line
  std::vector<double> x_dome_;         // kNx transient upward dome heave (m) along the 1-km line
  std::vector<RiftChargeNode3D> charges_;
  std::vector<RiftDebrisBody3D> bodies_;
  std::vector<BlastTreeInstance3D> trees_;
  std::vector<RiftParticle3D> particles_;
  KilometerRiftSummary summary_{};
};

}  // namespace ms
