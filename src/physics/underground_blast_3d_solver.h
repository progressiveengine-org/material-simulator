// SPDX-License-Identifier: AGPL-3.0-only
// Powerful Underground Explosion 3D Multiphysics Solver (Scene 95 / Tab #51):
// Models subsurface cavity expansion, seismic P/S/Rayleigh waves, surface spall & dome swell,
// Nordyke (1962) / Plowshare throwout cratering, raised ejecta rim deposition, radial base surge,
// AND deep contained camouflet rubble-chimney collapse into a surface subsidence sinkhole!
// All flying rock boulders, spall slabs, chimney blocks & derrick debris obey true SI Newtonian
// mass (m = rho * V), strict 1.0 * 9.81 m/s^2 gravity, unconditionally stable semi-implicit
// quadratic aerodynamic drag, and Coulomb dry ground friction.
// References: Nordyke (1962), Terhune et al. (1970), Glasstone & Dolan (1977), Cooper (1996).
#pragma once

#include <string>
#include <vector>

#include "physics/tree_blast_wave_3d_solver.h"

namespace ms {

enum class UndergroundBlastPreset {
  OptimumCrater1Kt = 0,       // 1 kt @ 34 m Desert Alluvium/Sandstone (Plowshare/Sedan optimum throwout crater)
  GraniteSpall2Kt = 1,        // 2 kt @ 44 m Hard Granite Bedrock (5.4 km/s P-wave, 18-ton megaboulders, m_b 4.5)
  DeepSubsidence400t = 2,     // 400 t @ 72 m Layered Limestone (Contained Camouflet -> Chimney Collapse -> Sinkhole)
  ShallowVenting150t = 3      // 150 t @ 11 m Wet Clay/Alluvium (Violent shallow gas jet + strong surface airblast)
};

enum class UndergroundRockType {
  DesertAlluvium = 0,         // rho=1950 kg/m^3, cP=2400 m/s, softer cratering medium
  HardGranite = 1,            // rho=2700 kg/m^3, cP=5400 m/s, heavy fractured boulders & high seismic coupling
  LayeredLimestone = 2,       // rho=2350 kg/m^3, cP=3900 m/s, classic chimneying & subsidence geology
  WetClay = 3                 // rho=2050 kg/m^3, cP=1900 m/s, huge apparent crater & heavy base surge
};

enum class UndergroundFacilityKind {
  FactoryWorkshop = 0,          // 38 m x 18 m Brick & Steel Industrial Factory Hall + 22 m Boiler Smokestack + Crane + Machines over GZ!
  FactoryAndSubTunnel = 1,      // Industrial Factory Hall + Subsurface Reinforced Concrete Utility Tunnel at y = -18 m in cutaway!
  DrillingDerrick = 2           // Classic Test-Site Emplacement Drilling Derrick over Ground Zero
};

[[nodiscard]] UndergroundBlastPreset parseUndergroundBlastPreset(const std::string& s) noexcept;
[[nodiscard]] const char* undergroundBlastPresetLabel(UndergroundBlastPreset p) noexcept;
[[nodiscard]] UndergroundRockType parseUndergroundRockType(const std::string& s) noexcept;
[[nodiscard]] const char* undergroundRockTypeLabel(UndergroundRockType r) noexcept;
[[nodiscard]] UndergroundFacilityKind parseUndergroundFacilityKind(const std::string& s) noexcept;
[[nodiscard]] const char* undergroundFacilityKindLabel(UndergroundFacilityKind f) noexcept;

struct UndergroundBlastConfig {
  UndergroundBlastPreset preset = UndergroundBlastPreset::OptimumCrater1Kt;
  UndergroundRockType rock = UndergroundRockType::DesertAlluvium;
  UndergroundFacilityKind facility = UndergroundFacilityKind::FactoryWorkshop;
  double yield_tons_tnt = 0.0;       // 0 = auto from preset (150 t, 400 t, 1000 t = 1 kt, 2000 t = 2 kt)
  double depth_of_burial_m = 0.0;    // 0 = auto from preset (11 m .. 78 m)
};

/// 6-DOF Structural Piece of the Industrial Factory Hall / Boiler Smokestack / Subsurface Tunnel over Ground Zero!
/// Integrated strictly by true SI volumetric/areal mass (kg), g = 9.81 m/s^2, semi-implicit quadratic drag & Coulomb friction.
struct UndergroundFactoryPiece3D {
  int id = 0;
  int kind = 0;          // 0=RCFoundationSlab, 1=BrickWallBlock, 2=SteelPortalFrame, 3=CorrugatedSteelSheet,
                         // 4=HeavyMachineOrCrane, 5=FactorySmokestackArc, 6=FactoryWindowPane, 7=SubsurfaceTunnelArch
  int variant = 0;       // Visual variant (0=red brick/grey steel, 1=white stripe/yellow crane, 2=green machine)
  double hx = 1.0, hy = 0.6, hz = 0.25;
  double mass_kg = 1600.0;
  double area_m2 = 4.0;
  double cd = 1.10;
  bool flat_sheet = false;
  double init_x = 0.0, init_y = 0.0, init_z = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double fail_heave_m = 1.2;    // Ground heave/drop or differential tilt threshold to break anchor/mortar bond
  double fail_slope = 0.12;
  double damage = 0.0;
  bool detached = false;
  bool grounded = false;
};

/// 6-DOF Fractured Rock Boulder, Spall Slab, Chimney Collapse Block, or Surface Derrick/Bunker Fragment!
struct UndergroundRockBlock3D {
  int id = 0;
  int kind = 0;          // 0=ThrowoutRockBoulder, 1=SpallBedrockSlab, 2=ChimneyCollapseBlock, 3=DerrickSteelPiece, 4=BunkerConcreteBlock
  double hx = 0.6, hy = 0.5, hz = 0.6;
  double mass_kg = 1200.0;
  double area_m2 = 1.6;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double launch_t_s = 0.0;  // Scheduled release time (e.g. dome breach or progressive chimney roof collapse)
  double heat = 0.0;        // [0..1] incandescent thermal glow for deep cavity/chimney blocks
  int stratum = 0;          // 0=Topsoil, 1=Sandstone, 2=Limestone, 3=Granite
  bool active = false;      // Visible / spawned
  bool launched = false;    // Released into ballistic 6-DOF integration
  bool grounded = false;    // Landed on crater rim / cavity floor via Coulomb friction
};

/// Surface Reinforced Concrete Instrumentation Bunker or Seismic Telemetry Mast responding to PGA & Spall!
struct UndergroundSurfaceStruct3D {
  int id = 0;
  int kind = 0;          // 0=DrillingDerrick, 1=ConcreteBunker, 2=SeismicMast
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double damage = 0.0;
  bool collapsed = false;
  bool swallowed = false;  // Swallowed into crater or subsidence sinkhole!
};

/// 3D Dust, Base-Surge, Venting Steam/Plasma & Tree Debris Particle!
struct UndergroundParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double mass_kg = 1.0;
  double area_m2 = 0.1;
  double scale = 1.0;
  double age_s = 0.0;
  double max_age_s = 5.0;
  double heat = 0.0;
  bool grounded = false;
  int kind = 0;          // 0=BaseSurgeDust, 1=VentingGasPlume, 2=MoltenSparksEmbers, 3=SmallRockChip, 4=LeafSprig, 5=WoodSplinter
};

struct UndergroundBlastSummary {
  double sim_time_s = 0.0;
  double blast_age_s = 0.0;
  double yield_tons_tnt = 1000.0;
  double depth_of_burial_m = 34.0;
  double scaled_dob_m_kt13 = 34.0;      // DOB / W_kt^(1/3) in m / kt^(1/3)
  bool is_contained_camouflet = false;  // True when sDOB > 78 m/kt^(1/3) -> chimney collapse & subsidence sinkhole!
  double cavity_radius_m = 0.0;         // Current underground vaporized cavity radius (m)
  double cavity_max_radius_m = 18.0;    // Final hydrostatic cavity radius R_c (m)
  double cavity_temp_k = 300.0;         // Cavity plasma/melt temperature (K)
  double p_wave_radius_m = 0.0;         // Expanding compressive seismic P-wave radius (m)
  double s_wave_radius_m = 0.0;         // Expanding shear seismic S-wave radius (m)
  double rayleigh_radius_m = 0.0;       // Expanding surface Rayleigh ground-roll wave radius (m)
  double dome_peak_lift_m = 0.0;        // Peak surface dome upheaval before breach/slap-down (m)
  double crater_radius_m = 0.0;         // Current apparent crater / subsidence sinkhole radius (m)
  double crater_depth_m = 0.0;          // Current apparent crater / sinkhole depth (m)
  double ejecta_lip_height_m = 0.0;     // Raised overturned-strata rim height (m)
  double chimney_top_y_m = 0.0;         // Current apex of underground rubble chimney (-depth -> 0 m)
  double seismic_mb = 4.0;              // Body-wave Richter seismic magnitude m_b
  double peak_ground_accel_g = 0.0;     // Peak surface ground acceleration at r = 45 m (g)
  double peak_particle_vel_ms = 0.0;    // Peak ground particle velocity at r = 45 m (m/s)
  double base_surge_radius_m = 0.0;     // Expanding toroidal base-surge dust ring radius (m)
  int boulders_total = 0;
  int boulders_airborne = 0;
  int boulders_landed = 0;
  int chimney_blocks_fallen = 0;
  int factory_total = 0;
  int factory_collapsed = 0;
  int factory_airborne = 0;
  int factory_in_crater = 0;
  int trees_snapped = 0;
  int blast_phase = 0;  // 0=Armed, 1=SubsurfaceShockAndDome, 2=VentingAndEjectaCurtain, 3=ChimneySubsidence, 4=BaseSurgeAndSettling
  std::string regime_label = "OPTIMUM THROWOUT CRATERING";
  std::string status_label = "SUBSURFACE CHARGE ARMED — DETONATE UNDERGROUND";
};

class UndergroundBlast3DSolver {
 public:
  static constexpr int kGridN = 56;       // 56x56 dynamic 3D terrain heightfield over [-96 m, +96 m]
  static constexpr double kHalfExtentM = 96.0;
  static constexpr double kCutDepthM = 88.0;

  explicit UndergroundBlast3DSolver(const UndergroundBlastConfig& cfg = {});

  void configure(const UndergroundBlastConfig& cfg);
  void setLiveParams(double yield_tons_tnt, double depth_of_burial_m, UndergroundRockType rock,
                     UndergroundFacilityKind facility = UndergroundFacilityKind::FactoryWorkshop);
  void armIntactSite();
  void detonate();
  UndergroundBlastSummary step(double dt_s);

  /// Analytical Nordyke (1962) / Plowshare apparent crater radius & depth (m) for given yield (t), DOB (m), rock type.
  static void analyticalCraterDimensions(double yield_tons, double dob_m, UndergroundRockType rock,
                                         double& out_ra_m, double& out_da_m, double& out_rc_m,
                                         double& out_lip_m, bool& out_contained) noexcept;
  /// Analytical underground seismic body-wave magnitude m_b = C_rock + 0.75 * log10(W_kt).
  [[nodiscard]] static double analyticalSeismicMagnitudeMb(double yield_tons, UndergroundRockType rock) noexcept;
  /// Sample dynamic terrain surface height (m) at world (x, z) including dome swell, crater bowl, sinkhole, Rayleigh wave & landed ejecta lip!
  [[nodiscard]] double sampleTerrainY(double x_m, double z_m) const noexcept;
  /// Sample landed boulder/ejecta rim deposition height at (x, z) (m).
  [[nodiscard]] double sampleEjectaDepositY(double x_m, double z_m) const noexcept;
  /// Rock bulk density (kg/m^3) and P-wave velocity (m/s).
  [[nodiscard]] double rockDensityKgM3() const noexcept;
  [[nodiscard]] double rockPWaveSpeedMs() const noexcept;

  [[nodiscard]] const UndergroundBlastConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& terrainHeightGrid() const noexcept { return terrain_y_; }
  [[nodiscard]] const std::vector<double>& ejectaDepositGrid() const noexcept { return ejecta_dep_; }
  [[nodiscard]] const std::vector<UndergroundRockBlock3D>& blocks() const noexcept { return blocks_; }
  [[nodiscard]] const std::vector<UndergroundFactoryPiece3D>& factoryPieces() const noexcept { return factory_pieces_; }
  [[nodiscard]] const std::vector<UndergroundSurfaceStruct3D>& structures() const noexcept { return structs_; }
  [[nodiscard]] const std::vector<BlastTreeInstance3D>& trees() const noexcept { return trees_; }
  [[nodiscard]] const std::vector<UndergroundParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const UndergroundBlastSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildSite();
  void computeScaling();
  void depositEjecta(double x_m, double z_m, double dh_m) noexcept;
  void updateTerrainGrid();
  void spawnParticle(double x, double y, double z, double vx, double vy, double vz,
                     double scale, double life_s, double heat, int kind, int count, int seed_base);

  UndergroundBlastConfig cfg_{};
  double sim_time_s_ = 0.0;
  double blast_age_s_ = 0.0;
  bool detonated_ = false;
  bool vented_ = false;
  bool chimney_triggered_ = false;

  // Derived real physical scaling quantities
  double scaled_dob_ = 34.0;
  double target_ra_m_ = 46.0;
  double target_da_m_ = 24.0;
  double target_rc_m_ = 16.0;
  double target_lip_m_ = 5.2;
  bool contained_camouflet_ = false;
  double t_spall_s_ = 0.04;
  double t_vent_s_ = 0.68;
  double dome_max_m_ = 16.0;
  double cur_dome_m_ = 0.0;
  double cur_crater_frac_ = 0.0;
  double cur_subsidence_frac_ = 0.0;
  double cur_cavity_r_m_ = 0.0;
  double cur_chimney_top_y_ = -50.0;
  double base_surge_r_m_ = 0.0;
  double p_wave_r_m_ = 0.0;
  double s_wave_r_m_ = 0.0;
  double rayleigh_r_m_ = 0.0;
  int dust_tick_ = 0;

  std::vector<double> terrain_y_;     // kGridN * kGridN current surface elevation (m)
  std::vector<double> ejecta_dep_;    // kGridN * kGridN deposited landed rock/soil height (m)
  std::vector<UndergroundRockBlock3D> blocks_;
  std::vector<UndergroundFactoryPiece3D> factory_pieces_;
  std::vector<UndergroundSurfaceStruct3D> structs_;
  std::vector<BlastTreeInstance3D> trees_;
  std::vector<UndergroundParticle3D> particles_;
  UndergroundBlastSummary summary_{};
};

}  // namespace ms
