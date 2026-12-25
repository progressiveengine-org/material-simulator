// SPDX-License-Identifier: AGPL-3.0-only
// Complex East-to-West Mega Blast Wave 3D Multiphysics Solver (Scene 94 / Tab #50):
// Models a large supersonic Friedlander / Mach-Stem shock wave sweeping from the EAST (+X)
// toward the WEST (-X) across a mixed industrial & residential city quarter:
//   1. Steel Portal-Frame Industrial Hall #1 ("shed stripping" of corrugated wall/roof panels, bent steel trusses + overhead crane)
//   2. Brick Workshop #2 + 26 m 8-ring Industrial Smokestack (cantilever break at ~1/3 height) + 2 Steel Chemical Silos (shell buckling)
//   3. 5-Story Multi-Section Residential Apartment Block (40 sequential-shatter windows + 20 structural concrete bays)
//   4. 2-Story Timber House (Survival-Town style pyrolysis smoke -> roof lift-off -> wall fold)
//   5. HV Lattice Power Pylon & 8 German-Boulevard Streetlamps (plastic hinge bend Westward)
//   6. 16 Genuine DriveSim High+ CC0 GLB Trees (bend, limb shear, mid-trunk snap, flying bark/splinters/branches/leaves)
// References: Kingery & Bulmash (1984), Kinney & Graham (1985), Glasstone & Dolan (1977), UFC 3-340-02.
#pragma once

#include <string>
#include <vector>

#include "physics/tree_blast_wave_3d_solver.h"

namespace ms {

enum class UrbanBlastPreset {
  MegaAirburst15KtEast = 0,     // 15 kt Eastward Mach Stem (shed stripping, chimney snap, 40 windows, timber house collapse)
  ExtremeMach50KtEast = 1,      // 50 kt Extreme Mach Wave (progressive collapse of East apartment bays + full industrial ruin)
  PortPlantExplosion20tEast = 2 // 20 t Industrial Plant / Port Blast (steep spatial damage gradient E -> W)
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

/// 6-DOF Detachable Panel: corrugated steel hall cladding, workshop roof, timber house walls/roofs, apartment parapets.
struct UrbanCladdingPanel3D {
  int id = 0;
  int group = 0;          // 0=SteelHallWall, 1=SteelHallRoof, 2=BrickShopRoof, 3=TimberWall, 4=TimberRoof, 5=AptRoofParapet
  double hx = 1.5, hy = 1.5, hz = 0.08;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double fail_p_kpa = 14.0;
  double reflected_mul = 1.0;  // 2.2 on East windward faces, 1.0 on roofs/flanks, 0.75 on leeward faces
  double scorch = 0.0;
  bool detached = false;
  bool grounded = false;
};

/// 6-DOF Heavy Masonry / Reinforced Concrete Block: 8 chimney rings, brick shop upper walls, 20 apartment structural bays.
struct UrbanMasonryBlock3D {
  int id = 0;
  int kind = 0;           // 0=ChimneyRing, 1=BrickWorkshopBlock, 2=ApartmentBayCell
  int section = 0;        // Chimney ring index [0..7] or Apartment section [0..3] (3=Easternmost!)
  int floor = 0;          // Floor index [0..4]
  double hx = 2.5, hy = 1.5, hz = 2.5;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double fail_p_kpa = 52.0;
  double damage = 0.0;    // [0..1] cracking / spalling damage
  double scorch = 0.0;
  bool failed = false;
  bool grounded = false;
};

/// Individual Breakable Architectural Window Pane (sequential East-to-West glass blowout + suction pop-out!).
struct UrbanWindowPane3D {
  int id = 0;
  int building = 0;       // 0=ApartmentBlock, 1=SteelHallSkylight, 2=BrickWorkshop
  int section = 0;
  int floor = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double w = 1.4, h = 1.5;
  double yaw_rad = 0.0;   // 0=faces Z (South/North boulevard), pi/2=faces X (East/West gable)
  double normal_x = 0.0;  // +1 East gable, -1 West gable, 0 South/North facade
  double fail_p_kpa = 8.0;
  bool shattered = false;
};

/// Thin-Walled Steel Chemical Silo / Tank with East-face inward shell buckling + Westward lean!
struct UrbanSilo3D {
  double x = 0.0, z = 0.0;
  double radius_m = 3.0;
  double height_m = 12.5;
  double dent_east = 0.0;       // [0..1] windward East shell buckling crease
  double tilt_west_rad = 0.0;   // Plastic anchor-bolt lean Westward
  double tilt_vel = 0.0;
  double scorch = 0.0;
};

/// Lattice HV Power Pylon or Boulevard Streetlamp bending plastically Westward!
struct UrbanPole3D {
  int kind = 0;                 // 0=HV_LatticePylon, 1=StreetLamp
  double x = 0.0, z = 0.0;
  double height_m = 8.5;
  double bend_rad = 0.0;        // Westward (+bend -> leans toward -X)
  double bend_vel = 0.0;
  bool sparked = false;
};

/// 3D Debris & Atmospheric Particle in Scene 94.
struct UrbanDebrisParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double scale = 0.4;
  double age_s = 0.0;
  double max_age_s = 4.2;
  double scorch = 0.0;
  int kind = 0;  // 0=sunlit leaf sprig, 1=pale wood splinter, 2=dust/masonry plume, 3=glass shard, 4=dark bark shard, 5=ember/spark
};

struct UrbanBlastWaveSummary {
  double sim_time_s = 0.0;
  double blast_age_s = 0.0;
  double wavefront_x_m = 72.0;        // Current X position of East->West Mach shock wall (+68 -> -70 m)
  double wavefront_mach = 1.0;
  double east_peak_p_kpa = 0.0;
  double west_peak_p_kpa = 0.0;
  double peak_wind_west_ms = 0.0;     // Peak Westward (-X) wind magnitude (m/s)
  double peak_suction_east_ms = 0.0;  // Peak Eastward (+X) reverse suction wind (m/s)
  double thermal_flash = 0.0;
  double hall_frame_sway_rad = 0.0;
  int panels_total = 0;
  int panels_stripped = 0;
  int chimney_rings_fallen = 0;
  int windows_total = 0;
  int windows_shattered = 0;
  int apt_bays_collapsed = 0;
  int timber_panels_lost = 0;
  int trees_total = 0;
  int trees_snapped = 0;
  int torn_branches = 0;
  int bark_shards = 0;
  int wood_splinters = 0;
  int glass_shards = 0;
  int airborne_leaves = 0;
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
  [[nodiscard]] const std::vector<UrbanPole3D>& poles() const noexcept { return poles_; }
  [[nodiscard]] const std::vector<BlastTreeInstance3D>& trees() const noexcept { return trees_; }
  [[nodiscard]] const std::vector<BlastBranchChunk3D>& branches() const noexcept { return branches_; }
  [[nodiscard]] const std::vector<UrbanDebrisParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const UrbanBlastWaveSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildDistrict();
  void sampleWaveAtX(double x_m, double t_blast_s,
                     double& out_p_kpa, double& out_q_kpa, double& out_wind_x_ms) const noexcept;
  void spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                     double scale, double life_s, double scorch, int kind, int count, int seed_base);
  void spawnTreeBranch(const BlastTreeInstance3D& tr, double wind_x_ms, int count);

  UrbanBlastWaveConfig cfg_{};
  double sim_time_s_ = 0.0;
  double blast_age_s_ = 0.0;
  bool detonated_ = false;
  double visual_wave_speed_ms_ = 64.0;
  double start_x_m_ = 66.0;
  double wavefront_x_m_ = 66.0;
  double hall_frame_sway_rad_ = 0.0;
  double hall_frame_sway_vel_ = 0.0;
  double peak_wind_west_seen_ = 0.0;
  double peak_suction_east_seen_ = 0.0;
  bool chimney_snapped_ = false;
  int dust_tick_ = 0;

  std::vector<UrbanCladdingPanel3D> panels_;
  std::vector<UrbanMasonryBlock3D> masonry_;
  std::vector<UrbanWindowPane3D> windows_;
  std::vector<UrbanSilo3D> silos_;
  std::vector<UrbanPole3D> poles_;
  std::vector<BlastTreeInstance3D> trees_;
  std::vector<BlastBranchChunk3D> branches_;
  std::vector<UrbanDebrisParticle3D> particles_;
  UrbanBlastWaveSummary summary_{};
};

}  // namespace ms
