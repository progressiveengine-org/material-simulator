// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 100 (Tab #56): 3D Pressurized Rail Tanker Rupture --
// Coupled Thin-Shell "Fish-Mouth" Plastic Petalling + 3D FSI Fluid/Vapor Jet +
// Rocketing Torispherical End-Cap + Rising BLEVE Fireball & Trackside Blast!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class TankBleveScenario : std::uint8_t {
  LpgBleveFireball = 0,   // 42t LPG tanker (2.8 MPa, pool-fire crown) -> fish-mouth tear + rocketing dome + 1650 K BLEVE mushroom!
  HydroWaterHammer = 1,   // High-pressure water vessel side puncture (2.2 MPa) -> steel petalling + gleaming 3D jet + tank tip-over!
  CryoLn2Boiloff = 2,     // Cryogenic liquid nitrogen (-196 C, 1.8 MPa) -> brittle axial unzip + dense ground-hugging cold fog!
  CrudeOilPuncture = 3,   // Heavy rail coupler side-ram puncture (1.4 MPa) -> inward hull dent + outward lips + crude gusher & pool!
};

struct TankBleveConfig {
  TankBleveScenario scenario = TankBleveScenario::LpgBleveFireball;
  double pressure_mpa = 2.8;        // Internal gauge pressure [0.6 .. 4.5 MPa]
  double wall_thickness_mm = 12.0;  // EN 10028 P355GH vessel shell thickness [6 .. 24 mm]
  double wall_temp_c = 540.0;       // Crown/hotspot wall temperature [-196 .. 720 C]
  double fill_level_01 = 0.72;      // Liquid fill fraction [0.25 .. 0.92]
  double steel_yield_mpa = 355.0;   // Ambient steel yield strength f_y [235 .. 500 MPa]
};

struct TankFluidParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double radius_m = 0.12;
  double temp_k = 300.0;
  double age_s = 0.0;
  double max_age_s = 3.0;
  int kind = 0;  // 0=liquid_jet, 1=flash_vapor_fog, 2=bleve_fireball_core, 3=soot_smoke, 4=shattered_glass_debris
  std::uint32_t color_hex = 0x38bdf8u;
  bool active = false;
};

struct TankShellMeshData {
  std::vector<float> positions;       // 3 * Nv (deformable 28x36 openable cylindrical shell with curling fish-mouth lips!)
  std::vector<float> normals;         // 3 * Nv
  std::vector<float> colors;          // 3 * Nv (per-vertex thermal/plastic-strain heat coloring along torn edges!)
  std::vector<std::uint32_t> indices;
};

struct TracksidePoleState {
  double x = 0.0, z = 0.0;
  double height_m = 6.2;
  double bend_x_rad = 0.0;
  double bend_z_rad = 0.0;
  double plastic_bend_x_rad = 0.0;
  double plastic_bend_z_rad = 0.0;
  double vbx = 0.0, vbz = 0.0;
};

struct TankBleveSummary {
  double sim_time_s = 0.0;
  double pressure_mpa = 2.8;
  double initial_pressure_mpa = 2.8;
  double hoop_stress_mpa = 0.0;
  double effective_yield_mpa = 355.0;
  double folias_factor = 1.0;
  double stress_intensity_k1 = 0.0;
  double crack_length_m = 0.0;
  double petal_open_deg = 0.0;
  double jet_velocity_ms = 0.0;
  double recoil_thrust_kn = 0.0;
  double mass_flow_kg_s = 0.0;
  double spilled_mass_kg = 0.0;
  double spill_pool_radius_m = 0.0;
  double fireball_radius_m = 0.0;
  double fireball_center_y_m = 2.5;
  double peak_temp_k = 300.0;
  double thermal_flux_kw_m2 = 0.0;
  double shock_radius_m = 0.0;
  double peak_overpressure_kpa = 0.0;

  // 6-DOF tank car recoil & rocketing end-cap dome
  double tank_x = 0.0, tank_y = 0.0, tank_z = 0.0;
  double tank_roll_rad = 0.0, tank_pitch_rad = 0.0, tank_yaw_rad = 0.0;
  bool dome_detached = false;
  double dome_x = 5.7, dome_y = 2.38, dome_z = 0.0;
  double dome_rx = 0.0, dome_ry = 0.0, dome_rz = 0.0;
  double dome_speed_ms = 0.0;

  // Coupler ram (CrudeOilPuncture scenario)
  double ram_x = 0.0, ram_z = 7.5;
  bool ram_active = false;

  // Trackside collateral damage
  bool signal_glass_shattered = false;
  double max_pole_bend_deg = 0.0;

  int active_particles = 0;
  bool ruptured = false;
  bool bleve_ignited = false;
  bool triggered = false;
  std::string outcome = "PRESSURIZED ARMED";
};

[[nodiscard]] TankBleveScenario parseTankBleveScenario(std::string_view name) noexcept;

class PressurizedTankBleve3DSolver {
 public:
  static constexpr double kRadiusM = 1.50;
  static constexpr double kBarrelLenM = 11.4;
  static constexpr double kAxisRestYM = 2.38;
  static constexpr int kNu = 28;  // Axial shell divisions
  static constexpr int kNv = 36;  // Circumferential shell divisions

  explicit PressurizedTankBleve3DSolver(const TankBleveConfig& cfg = {});

  void configure(const TankBleveConfig& cfg);
  void armIntact();
  void triggerRupture();
  [[nodiscard]] TankBleveSummary step(double dt_s);

  /// Builds the live 3D openable cylindrical pressure-vessel shell mesh with outward-curling
  /// "fish-mouth" plastic petals, inward ram denting, and thermal/plastic-strain vertex colors!
  [[nodiscard]] TankShellMeshData buildShellMesh() const;

  [[nodiscard]] const TankBleveConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const TankBleveSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<TankFluidParticle3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] const std::vector<TracksidePoleState>& poles() const noexcept { return poles_; }
  [[nodiscard]] double breachX() const noexcept { return breach_x_; }
  [[nodiscard]] double breachTheta() const noexcept { return breach_theta_; }
  [[nodiscard]] double crackHalfLenM() const noexcept { return crack_half_len_m_; }
  [[nodiscard]] double petalOpenRad() const noexcept { return petal_open_rad_; }
  [[nodiscard]] double fireballAgeS() const noexcept { return fireball_age_s_; }
  [[nodiscard]] std::string statusJson() const;

  // Analytical pressure-vessel fracture references
  [[nodiscard]] static double analyticalHoopStressMpa(double p_mpa, double r_m, double t_mm) noexcept;
  [[nodiscard]] static double analyticalFoliasFactor(double half_crack_m, double r_m, double t_mm) noexcept;
  [[nodiscard]] static double analyticalSteelYieldFactor(double temp_c) noexcept;

 private:
  void spawnFluidPlume(double dt_s);
  void spawnBleveFireballBurst(int count);
  void spawnSignalGlassShards();
  double nextRand() noexcept;

  TankBleveConfig cfg_{};
  TankBleveSummary summary_{};
  std::vector<TankFluidParticle3D> particles_;
  std::vector<TracksidePoleState> poles_;

  double time_s_ = 0.0;
  double breach_x_ = 0.0;          // Axial breach center along barrel [-2 .. +2 m]
  double breach_theta_ = 1.5708;   // Circumferential breach meridian (pi/2 = crown, 0.28 = +Z right flank)
  double breach_dent_m_ = 0.0;     // Localized inward dent (CrudeOilPuncture coupler ram)
  double crack_half_len_m_ = 0.0;
  double petal_open_rad_ = 0.0;
  double remaining_fluid_kg_ = 28000.0;
  double initial_fluid_kg_ = 28000.0;

  double tank_vx_ = 0.0, tank_vy_ = 0.0, tank_vz_ = 0.0;
  double tank_vroll_ = 0.0, tank_vpitch_ = 0.0, tank_vyaw_ = 0.0;
  double dome_vx_ = 0.0, dome_vy_ = 0.0, dome_vz_ = 0.0;
  double dome_wx_ = 0.0, dome_wy_ = 0.0, dome_wz_ = 0.0;
  double ram_vz_ = 0.0;
  double fireball_age_s_ = 0.0;
  double emit_accum_ = 0.0;
  std::uint32_t rng_ = 0xB1E7E100u;
};

}  // namespace ms
