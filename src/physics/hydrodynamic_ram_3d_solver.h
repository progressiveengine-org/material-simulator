// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 105 (Tab #61): 3D Hydrodynamic Ram (HRAM), Rayleigh-Plesset Cavitation Collapse
// & Self-Sealing Elastomer Fuel Tank!
//
// Governing Physics:
//   - Phase 1 (Shock): Water-hammer / hemispherical acoustic compression wave (P_s ~ rho*c*v)
//     racing across the fluid at acoustic speed c_f (1250 m/s Jet-A1 / 1482 m/s Water)
//   - Phase 2 (Drag & Supercavitation): Quadratic hydrodynamic drag (dv/dt = -0.5*Cd*rho*A*v^2/m)
//     driving a 36-slice axial Rayleigh-Plesset vapor cavity R(x, t) behind the projectile
//   - Phase 3 (Hydraulic Overpressure & Wall Rupture): Displaced cavity volume V_cav(t) pressurizes
//     liquid against air ullage (1 - fill_frac) and tank compliance, driving live 28x28 elastoplastic
//     front & rear tank wall deformation, reverse entry petalling, rear hydraulic blowout & 128-droplet geyser
//   - Phase 4 (Self-Sealing Rubber & Reticulated Foam): Compliant braided rubber bladder cuts hydraulic
//     peak by >65% while hydrocarbon-swelling elastomer visibly pinches punctures shut (>95% leak arrest!)
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class HramTankKind : std::uint8_t {
  AlWingTank = 0,         // Rigid 3 mm Al 2024-T3 aircraft wing fuel tank -- catastrophic HRAM rear wall burst!
  SteelFuelDrum = 1,      // 6 mm armored vehicle mild steel fuel cell -- severe bulging & hydraulic seam split at 100% fill
  SelfSealingRubber = 2,  // Military self-sealing rubber + swelling sealant + Kevlar bladder -- absorbs pulse & seals holes!
  FoamBaffledTank = 3,    // Reticulated explosion-suppressant polyurethane foam + elastomer tank -- damps shock & cavity!
};

enum class HramFluidKind : std::uint8_t {
  JetA1Fuel = 0,  // Aviation kerosene Jet-A1 (rho = 804 kg/m3, c = 1250 m/s, K = 1.26 GPa)
  Water = 1,      // Freshwater (rho = 998 kg/m3, c = 1482 m/s, K = 2.19 GPa -- stronger water-hammer!)
  Diesel = 2,     // Armored vehicle diesel (rho = 840 kg/m3, c = 1310 m/s, K = 1.44 GPa)
};

struct HramConfig {
  HramTankKind tank = HramTankKind::AlWingTank;
  HramFluidKind fluid = HramFluidKind::JetA1Fuel;
  double proj_speed_ms = 1150.0;  // Entry velocity [450 .. 1700 m/s]
  double proj_caliber_mm = 20.0;  // Projectile caliber [10 .. 35 mm]
  double fill_level_pct = 95.0;   // Liquid fill percentage [45 .. 100 %] (air ullage = 100 - fill)
  double wall_thick_mm = 3.5;     // Nominal metallic/composite wall thickness [1.5 .. 12 mm]
  bool cutaway_mode = true;       // z <= 0 aquarium cross-section cutaway (shows cavity, shock & sealing live!)
};

struct HramDroplet3D {
  double x = 0.0, y = 1.60, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double radius_m = 0.014;
  bool active = false;
  bool from_rear = true;
};

struct HramMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct HramPressureSample {
  double time_ms = 0.0;
  double wall_pressure_mpa = 0.0;
  double cavity_radius_mm = 0.0;
};

struct HramSummary {
  double sim_time_ms = 0.0;
  std::string tank_name = "Al 2024-T3 Wing Tank";
  std::string fluid_name = "Jet-A1 Aviation Fuel";
  std::string phase_label = "ARMED";
  std::string outcome = "HRAM BALLISTIC FUEL TANK RIG ARMED";

  double fill_level_pct = 95.0;
  double proj_x = -0.88;
  double proj_speed_ms = 1150.0;
  double proj_exit_speed_ms = 0.0;
  bool proj_arrested_in_fluid = false;
  bool proj_exited_rear = false;

  double shock_radius_m = 0.0;
  double peak_shock_mpa = 0.0;
  double current_wall_pressure_mpa = 0.0;
  double peak_wall_pressure_mpa = 0.0;
  double wall_burst_limit_mpa = 15.0;

  double max_cavity_radius_mm = 0.0;
  double current_cavity_radius_mm = 0.0;
  double cavity_volume_liters = 0.0;
  bool cavity_collapsed = false;

  double front_bulge_mm = 0.0;
  double rear_bulge_mm = 0.0;
  bool rear_wall_ruptured = false;
  int torn_rear_cells = 0;

  double self_seal_pct = 0.0;        // 0..100% swelling elastomer aperture closure (SelfSealingRubber)
  double puncture_hole_mm = 0.0;     // Current open puncture aperture diameter (mm)
  double leak_rate_lps = 0.0;        // Current fluid outflow leak rate (liters/sec)
  double fluid_lost_liters = 0.0;    // Cumulative spilled fluid (liters)
  bool cutaway_mode = true;
};

[[nodiscard]] HramTankKind parseHramTankKind(std::string_view name) noexcept;
[[nodiscard]] HramFluidKind parseHramFluidKind(std::string_view name) noexcept;

class HydrodynamicRam3DSolver {
 public:
  static constexpr int kWallN = 28;            // 28x28 live dynamic elastoplastic front & rear tank walls
  static constexpr int kCavSlices = 36;        // 36 axial slices along the tank for Rayleigh-Plesset cavity R(x,t)
  static constexpr double kTankHalfX = 0.60;   // Tank length = 1.20 m (x in [-0.60, +0.60])
  static constexpr double kTankCenterY = 1.60;
  static constexpr double kTankHalfY = 0.56;   // Tank height = 1.12 m (y in [1.04, 2.16])
  static constexpr double kTankHalfZ = 0.52;   // Tank width  = 1.04 m (z in [-0.52, +0.52])
  static constexpr double kMaxSimMs = 11.5;

  explicit HydrodynamicRam3DSolver(const HramConfig& cfg = {});

  void configure(const HramConfig& cfg);
  void setCutawayMode(bool enabled) noexcept { cfg_.cutaway_mode = enabled; summary_.cutaway_mode = enabled; }
  void reset();
  void fire();
  [[nodiscard]] HramSummary step(double dt_s);

  // Live 3D cutaway meshes: front & rear dynamic walls (with petalling & self-sealing hole closure!),
  // Rayleigh-Plesset 3D cavitation bubble surface, and sloshing liquid volume!
  [[nodiscard]] HramMeshData buildWallMesh(bool is_rear) const;
  [[nodiscard]] HramMeshData buildCavityMesh() const;
  [[nodiscard]] HramMeshData buildFluidVolumeMesh() const;

  [[nodiscard]] const HramConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const HramSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<HramDroplet3D>& droplets() const noexcept { return droplets_; }
  [[nodiscard]] const std::vector<HramPressureSample>& pressureHistory() const noexcept { return history_; }
  [[nodiscard]] double liquidSurfaceY() const noexcept;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string pressureJson() const;

 private:
  struct FluidProps {
    double rho = 804.0;
    double c_sound = 1250.0;
    double bulk_gpa = 1.26;
  };
  struct TankProps {
    double yield_mpa = 325.0;
    double burst_pressure_mpa = 14.5;
    double compliance_factor = 1.0;   // <1 reduces hydraulic pressure via wall expansion
    double shock_atten = 1.0;         // Foam attenuation of acoustic shock
    double cavity_damp = 1.0;         // Foam/rubber damping of cavity expansion
    double max_bulge_scale = 1.0;
    bool self_sealing = false;
  };

  [[nodiscard]] FluidProps fluidProps() const noexcept;
  [[nodiscard]] TankProps tankProps() const noexcept;
  double nextRand() noexcept;
  void spawnSprayBurst(bool from_rear, int count, double speed_scale);

  HramConfig cfg_{};
  HramSummary summary_{};

  // Axial Rayleigh-Plesset cavitation bubble state along x in [-kTankHalfX, +kTankHalfX]
  std::vector<double> cav_r_;       // Cavity radius R(i) [m]
  std::vector<double> cav_vr_;      // Radial velocity dR/dt [m/s (visual)]
  std::vector<double> cav_rmax_;    // Local peak radius
  std::vector<std::uint8_t> cav_init_;

  // Live 28x28 dynamic displacement fields for Front (-X outward) and Rear (+X outward) walls
  std::vector<double> front_u_;
  std::vector<double> rear_u_;
  std::vector<double> rear_strain_;
  std::vector<std::uint8_t> rear_torn_;  // (kWallN-1)^2 torn hydraulic blowout cells

  std::vector<HramDroplet3D> droplets_;
  std::vector<HramPressureSample> history_;

  bool launched_ = false;
  bool entered_tank_ = false;
  double time_ms_ = 0.0;
  double entry_time_ms_ = 0.0;
  double collapse_pulse_mpa_ = 0.0;
  double surface_rise_m_ = 0.0;
  double proj_x_ = -0.88;
  double proj_v_ms_ = 1150.0;
  std::uint32_t rng_ = 0x4852414Du;
};

}  // namespace ms
