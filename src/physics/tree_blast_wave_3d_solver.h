// SPDX-License-Identifier: AGPL-3.0-only
// Real-Time 3D Blast Wave vs DriveSim High+ Trees Biomechanical Structural Solver:
//   - Exact Kingery-Bulmash / Kinney-Graham hemispherical & Mach-stem airburst scaling
//   - Rankine-Hugoniot shock jump velocity U_s, overpressure p_so, dynamic wind q_s
//   - Friedlander positive overpressure phase + authentic negative suction rebound phase
//   - Pre-shock thermal radiation flash scorching & canopy pyrolysis smoke wisps
//   - Per-tree 2-mode articulated cantilever trunk/crown dynamics + Vogel streamlining
//   - Fibrous mid-trunk splinter snap (6-DOF flying upper crown), root-plate uprooting,
//     dynamic leaf-card defoliation & 480-particle torn-leaf/splinter/dust cloud!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class TreeBlastPreset : int {
  Tnt500KgIndustrial = 0,     // 500 kg TNT surface industrial / artillery blast
  Thermobaric10tFuelAir = 1,  // 10 t TNT-eq thermobaric blast (strong negative suction rebound)
  Airburst1KtMachStem = 2,    // 1 kt airburst Mach stem (thermal flash smoke -> shock wave -> suction)
  RoadsideIed50KgDriveSim = 3 // 50 kg C4 DriveSim street-level roadside blast
};

enum class TreeBlastStandLayout : int {
  DriveSimMixedForest = 0,      // Mixed DriveSim High+ Broadleaf + Conifer + Shrub test corridor
  DriveSimRoadsideBoulevard = 1,// DriveSim 2-lane German asphalt road lined with avenue trees & hedges
  BroadleafOakGrove = 2,        // Pure DriveSim High+ Broadleaf (ph_tree_broadleaf_lod0) grove
  ConiferSpruceForest = 3       // Pure DriveSim High+ Conifer (ph_tree_conifer_lod0) timber stand
};

enum class TreeSpeciesKind : int {
  Broadleaf = 0,  // DriveSim High+ ph_tree_broadleaf_lod0 (Oak / Linden)
  Conifer = 1,    // DriveSim High+ ph_tree_conifer_lod0 (Fir / Spruce)
  Shrub = 2       // DriveSim High+ ph_shrub_lod0 (Dense Roadside Hedge / Shrub)
};

enum class TreeFailureState : int {
  Intact = 0,
  WhippedPlasticLean = 1,
  SnappedMidTrunk = 2,
  UprootedRootPlate = 3
};

[[nodiscard]] TreeBlastPreset parseTreeBlastPreset(std::string_view name) noexcept;
[[nodiscard]] TreeBlastStandLayout parseTreeBlastStandLayout(std::string_view name) noexcept;
[[nodiscard]] const char* treeBlastPresetLabel(TreeBlastPreset p) noexcept;
[[nodiscard]] const char* treeBlastStandLayoutLabel(TreeBlastStandLayout l) noexcept;

struct TreeBlastWaveConfig {
  TreeBlastPreset preset = TreeBlastPreset::Airburst1KtMachStem;
  TreeBlastStandLayout layout = TreeBlastStandLayout::DriveSimMixedForest;
  double tnt_yield_kg = 2500.0;     // Equivalent TNT mass in kg (25 kg .. 500,000 kg)
  double height_of_burst_m = 14.0;  // 0 = surface burst, >0 = airburst Mach stem
  double soil_firmness = 0.65;      // 0.15 = wet muddy uprooting .. 1.0 = rocky anchored snapping
  double blast_x = -26.0;           // Ground zero X (m)
  double blast_z = 0.0;             // Ground zero Z (m)
};

/// Single DriveSim High+ tree or shrub with full 2-mode cantilever flexure, defoliation & 6-DOF fracture!
struct BlastTreeInstance3D {
  int id = 0;
  TreeSpeciesKind species = TreeSpeciesKind::Broadleaf;
  double x = 0.0, z = 0.0;          // Root collar world position (y = 0)
  double height_m = 10.5;           // Full visual height in meters
  double trunk_diam_m = 0.36;       // Breast-height trunk diameter (m)
  double crown_radius_m = 3.2;      // Effective aerodynamic crown radius (m)
  double yaw_rad = 0.0;             // Base tree orientation around Y

  // Instantaneous blast direction unit vector (from detonation to tree in XZ plane)
  double blast_dir_x = 1.0;
  double blast_dir_z = 0.0;
  double dist_m = 25.0;             // Horizontal standoff from current detonation
  double arrival_time_s = 0.05;     // Shock front arrival time at this tree
  double peak_overpressure_kpa = 0.0;
  double peak_wind_ms = 0.0;
  double cur_overpressure_kpa = 0.0;
  double cur_wind_ms = 0.0;         // Signed: >0 outward positive phase, <0 inward negative suction!

  // 2-Mode Articulated Cantilever Beam + Canopy Dynamics
  double bend_rad = 0.0;            // Mode 1 trunk cantilever angle (rad, signed along blast_dir)
  double bend_vel = 0.0;            // Mode 1 angular velocity (rad/s)
  double plastic_lean_rad = 0.0;    // Permanent fiber compression lean (rad)
  double crown_whip_rad = 0.0;      // Mode 2 upper crown S-curve whiplash deflection (rad)
  double crown_whip_vel = 0.0;
  double flutter_amp = 0.0;         // Turbulent aerodynamic foliage/twig vibration amplitude

  // Canopy Defoliation, Branch Shearing, Thermal Flash Scorch & Structural Stress
  double leaf_keep = 1.0;           // Fraction of leaf cards still attached [0.04 .. 1.0]
  double branch_keep = 1.0;         // Fraction of primary/secondary boughs still attached [0.16 .. 1.0]
  double scorch = 0.0;              // Thermal flash scorching [0.0 .. 1.0]
  double stress_ratio = 0.0;        // sigma_b / MOR peak utilization
  double root_ratio = 0.0;          // M_base / M_root peak utilization
  int branches_lost = 0;            // Number of major limbs sheared off this tree
  bool shock_hit = false;
  bool thermal_smoke_emitted = false;
  TreeFailureState failure = TreeFailureState::Intact;

  // Mid-Trunk Fibrous Snap & 6-DOF Ballistic Upper Crown Flying Rigid Body!
  double snap_height_norm = 0.32;   // Normalized trunk break height y/H when SnappedMidTrunk
  double upper_x = 0.0, upper_y = 0.0, upper_z = 0.0;
  double upper_vx = 0.0, upper_vy = 0.0, upper_vz = 0.0;
  double upper_rx = 0.0, upper_ry = 0.0, upper_rz = 0.0;
  double upper_wx = 0.0, upper_wy = 0.0, upper_wz = 0.0;
  bool upper_grounded = false;

  // Root-Plate Uprooting Angle (0 -> ~1.46 rad = 84 deg fallen tree + upturned root ball!)
  double uproot_rad = 0.0;
  double uproot_vel = 0.0;
};

/// Real 6-DOF Sheared Forked Branch Limb with attached twigs & foliage tumbling in blast wind!
struct BlastBranchChunk3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double length_m = 2.4;
  double radius_m = 0.09;
  double leaf_frac = 0.75;   // Remaining attached leaves on this flying branch (strips down during flight!)
  double scorch = 0.0;
  TreeSpeciesKind species = TreeSpeciesKind::Broadleaf;
  bool grounded = false;
};

/// 3D Blast Particle: 0=torn leaf sprig, 1=pale wood splinter, 2=dust/smoke, 3=ember, 4=ripped bark shard!
struct TreeBlastParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double scale = 0.35;
  double age_s = 0.0;
  double max_age_s = 3.5;
  double scorch = 0.0;
  int kind = 0;  // 0=torn foliage leaf sprig, 1=pale wood splinter, 2=blast dust/thermal smoke, 3=fireball ember, 4=ripped bark shard
};

struct TreeBlastWaveSummary {
  double sim_time_s = 0.0;
  double blast_age_s = 0.0;
  double shock_radius_m = 0.8;
  double shock_mach = 1.0;
  double fireball_radius_m = 0.0;
  double fireball_y_m = 0.0;
  double fireball_intensity = 0.0;
  double thermal_flash_intensity = 0.0;
  double peak_overpressure_kpa = 0.0;
  double peak_wind_ms = 0.0;
  double min_suction_wind_ms = 0.0;
  double avg_leaf_retention_pct = 100.0;
  double avg_branch_retention_pct = 100.0;
  double max_bend_deg = 0.0;
  int total_trees = 0;
  int intact_trees = 0;
  int whipped_trees = 0;
  int snapped_trees = 0;
  int uprooted_trees = 0;
  int torn_branches = 0;
  int airborne_leaves = 0;
  int total_leaves_torn = 0;
  int bark_shards = 0;
  int wood_splinters = 0;
  int active_particles = 0;
  int blast_phase = 0;  // 0=Pre-Detonation, 1=Thermal Flash, 2=Positive Shock Wave, 3=Negative Suction Rebound, 4=Settling
  std::string status_label = "ARMED";
};

class TreeBlastWave3DSolver {
 public:
  explicit TreeBlastWave3DSolver(const TreeBlastWaveConfig& cfg = {});

  /// Analytical Kinney-Graham / Kingery-Bulmash incident peak overpressure (kPa) at standoff R (m) for W (kg TNT).
  [[nodiscard]] static double analyticalKingeryOverpressureKpa(double w_tnt_kg, double r_m,
                                                               double hob_m = 0.0) noexcept;
  /// Analytical Rankine-Hugoniot peak dynamic wind pressure q_s (kPa) from overpressure p_so (kPa).
  [[nodiscard]] static double analyticalRankineDynamicPressureKpa(double p_so_kpa) noexcept;
  /// Analytical circular green-timber bending rupture moment M_mor = (pi/32) * d^3 * MOR (kN*m).
  [[nodiscard]] static double analyticalTimberMorMomentKnm(double diam_m, double mor_mpa) noexcept;

  void configure(const TreeBlastWaveConfig& cfg);
  void setLiveParams(double tnt_yield_kg, double hob_m, double soil_firmness);
  void reset();
  /// Regrow all DriveSim High+ trees 100% intact and wait armed (no detonation yet).
  void armIntactForest();
  /// Detonate (or re-detonate live on existing forest stand!) at world (x, z).
  void detonateAt(double x, double z);
  TreeBlastWaveSummary step(double dt_s);

  [[nodiscard]] const TreeBlastWaveConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<BlastTreeInstance3D>& trees() const noexcept { return trees_; }
  [[nodiscard]] const std::vector<BlastBranchChunk3D>& branches() const noexcept { return branches_; }
  [[nodiscard]] const std::vector<TreeBlastParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const TreeBlastWaveSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  struct SpeciesProps {
    double e_gpa;
    double mor_mpa;
    double rho_wood;
    double cd0;
    double vogel_exp;
    double leaf_tear_wind_ms;
  };
  static SpeciesProps speciesProps(TreeSpeciesKind k) noexcept;

  void buildForestStand();
  void prepareBlastWaveParameters();
  void sampleBlastFieldAt(double r_m, double t_blast_s,
                          double& out_p_kpa, double& out_q_kpa, double& out_wind_ms,
                          double& out_t_arr, double& out_t_pos) const noexcept;
  void spawnLeafBurst(const BlastTreeInstance3D& tr, double wind_ms, int count);
  void spawnTornBranch(const BlastTreeInstance3D& tr, double wind_ms, int count);
  void spawnSplinterBurst(const BlastTreeInstance3D& tr, double snap_y, double wind_ms, int count);
  void spawnBarkBurst(const BlastTreeInstance3D& tr, double y_m, double wind_ms, int count);
  void spawnDustSmokeBurst(double x, double y, double z, double vx, double vy, double vz,
                           double scale, double life_s, int kind, int count);

  TreeBlastWaveConfig cfg_{};
  double sim_time_s_ = 0.0;
  double blast_age_s_ = 0.0;
  bool detonated_ = false;
  double shock_radius_m_ = 0.8;
  double shock_speed_ms_ = 340.3;
  double peak_wind_seen_ = 0.0;
  double min_suction_seen_ = 0.0;
  double peak_p_seen_ = 0.0;
  int total_leaves_torn_ = 0;
  std::vector<BlastTreeInstance3D> trees_;
  std::vector<BlastBranchChunk3D> branches_;
  std::vector<TreeBlastParticle3D> particles_;
  TreeBlastWaveSummary summary_{};
};

}  // namespace ms
