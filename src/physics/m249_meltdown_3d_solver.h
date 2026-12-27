// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 121 (Tab #77): 3D M249 SAW 700+ Round Rapid-Fire & Suppressor Meltdown Lab
//   (4150 CMV Barrel Creep Droop, Inconel 718 / 17-4PH / Ti-6Al-4V Suppressor Baffle Erosion & Rupture,
//    Backpressure Cyclic Surge, Polymer Handguard Ignition & Volumetric Gunsmoke!)
//
// Governing Thermomechanics & Ordnance Metallurgy:
//   1. 48-Node Axial 1D Finite-Difference Heat Conduction + Stefan-Boltzmann Radiation + Convection:
//        - Nodes 0..29: 4150 Cr-Mo-V steel barrel (465 mm, chrome-lined bore, gas port at node 18)
//        - Nodes 30..47: Suppressor mount, blast chamber (nodes 32..35 peak impingement), 6 baffles & endcap (175 mm)
//        - Each 5.56x45mm M855 round deposits ~1.22 kJ into barrel/gas/suppressor; suppressor traps gas (+26% heat!)
//   2. High-Temperature Metallurgy & Creep Softening:
//        - 4150 CMV steel crosses A_c1 (727 C): yield strength drops 960 -> 165 MPa, E(T) drops 205 -> 105 GPa
//        - Cantilever barrel + 580 g muzzle suppressor -> permanent downward thermal-creep barrel droop (mm)
//        - Alloy failure hierarchy: Ti-6Al-4V (~285 rds, pyrophoric sparks) < 17-4PH (~425 rds, tube split) < Inconel 718 (~720+ rds)
//   3. Secondary Rapid-Fire Consequences:
//        - Suppressor backpressure raises cyclic rate from 780 RPM -> ~900 RPM
//        - Polymer handguard pyrolysis (>260 C smoke, >385 C open flaming melt/drips)
//        - Chrome flaking & throat erosion -> group dispersion balloons from 2.5 MOA -> 20+ MOA keyholing
//        - Open-bolt chamber cook-off timer (<3 s when chamber > 420 C) & gas-tube glow/rupture
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class M249ScenarioKind : std::uint8_t {
  Inconel700Belt = 0,          // M249 + MIL-SPEC Inconel 718 can: full 750-round incandescent meltdown & barrel droop
  SteelCanBlowout = 1,         // M249 + 17-4PH stainless rifle can: thermal tube split & side-jet rupture (~425 rds)
  TitaniumSparkCatastrophe = 2,// M249 + Ti-6Al-4V titanium can: rapid blast-baffle overheat & white spark blowout (~285 rds)
  BareUnsuppressedRef = 3,     // Unsuppressed bare M249 flash hider (control: 750 rds, ~260 C cooler, minimal droop!)
};

enum class SuppressorAlloyKind : std::uint8_t {
  Inconel718 = 0,
  Stainless174PH = 1,
  Titanium6Al4V = 2,
  NoneBareMuzzle = 3,
};

struct M249MeltdownConfig {
  M249ScenarioKind scenario = M249ScenarioKind::Inconel700Belt;
  SuppressorAlloyKind alloy = SuppressorAlloyKind::Inconel718;
  double target_rounds = 750.0;    // Continuous rapid-fire belt length (200..1000 rounds)
  double base_rpm = 800.0;         // Unsuppressed baseline M249 cyclic rate (650..950 RPM)
  double fire_speed_mul = 3.5;     // Simulation time compression so 750 rds unfolds dramatically (~14 s real time!)
  double ambient_wind_ms = 1.2;    // Crosswind blowing gunsmoke & handguard flames across range bench (m/s)
  bool cutaway_baffles = false;    // Section suppressor outer tube to expose glowing/eroding internal baffles!
};

struct M249SparkParticle3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float life = 0.0f;
  float temp_c = 1100.0f;
  bool is_titanium = false;
  bool active = false;
};

struct M249BrassCasing3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float rx = 0, ry = 0, rz = 0;
  float age = 0.0f;
  bool active = false;
};

struct M249MeltdownSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "M249 SAW + Inconel 718 Suppressor: 750-Round Rapid-Fire Meltdown";
  std::string alloy_name = "Inconel 718 (Ni-Cr Superalloy)";
  std::string failure_stage = "HEATING — PARKERIZED STEEL TEMPERING";
  std::string outcome = "CONTINUOUS BELT DUMP ACTIVE — MONITOR BARREL DROOP, GAS TUBE & BAFFLE STRESS!";

  int rounds_fired = 0;
  int target_rounds = 750;
  double effective_rpm = 890.0;
  bool firing_active = true;

  // Thermal & Blackbody states (C)
  double chamber_temp_c = 24.0;
  double barrel_peak_temp_c = 24.0;
  double gas_tube_temp_c = 24.0;
  double suppressor_peak_temp_c = 24.0;
  double handguard_temp_c = 24.0;
  bool handguard_burning = false;

  // Metallurgy & Structural Failure states
  double barrel_yield_mpa = 960.0;
  double barrel_yield_pct = 100.0;
  double suppressor_yield_mpa = 1030.0;
  double suppressor_hoop_mpa = 0.0;
  double barrel_droop_mm = 0.0;       // Permanent + elastic downward muzzle sag under suppressor cantilever (mm)
  double tube_bulge_mm = 0.0;         // Suppressor radial creep ballooning (mm)
  double baffle_erosion_pct = 0.0;    // Blast-baffle aperture erosion / melting (%)
  double dispersion_moa = 2.5;        // Accuracy degradation (2.5 MOA fresh -> 25+ MOA keyholing!)
  double cookoff_time_s = 999.0;      // Estimated seconds to chambered-round cook-off if stoppage occurs

  bool suppressor_ruptured = false;
  int rupture_round = 0;
  bool gas_tube_failed = false;
  int gas_fail_round = 0;
  bool baffle_strike = false;
};

[[nodiscard]] M249ScenarioKind parseM249Scenario(std::string_view name) noexcept;
[[nodiscard]] SuppressorAlloyKind defaultAlloyForScenario(M249ScenarioKind s) noexcept;

class M249Meltdown3DSolver {
 public:
  static constexpr int kAxialNodes = 48;    // 0..29 = 4150 CMV barrel (0.465 m), 30..47 = suppressor (0.175 m)
  static constexpr int kBarrelNodes = 30;
  static constexpr int kMaxSparks = 96;
  static constexpr int kMaxCasings = 36;
  static constexpr int kSmokeNx = 24;
  static constexpr int kSmokeNy = 20;
  static constexpr int kSmokeNz = 16;

  explicit M249Meltdown3DSolver(const M249MeltdownConfig& cfg = {});

  void reset(const M249MeltdownConfig& cfg);
  void updateLiveControls(const M249MeltdownConfig& cfg);
  void triggerExtraBurst(int extra_rounds = 150);

  [[nodiscard]] M249MeltdownSummary step(double dt_s);

  [[nodiscard]] const M249MeltdownConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const M249MeltdownSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<float>& axialRgba32f() const noexcept { return axial_rgba32f_; }
  [[nodiscard]] const std::vector<double>& nodeTempC() const noexcept { return node_temp_c_; }
  [[nodiscard]] const std::vector<double>& nodeDroopM() const noexcept { return node_droop_m_; }
  [[nodiscard]] const std::vector<M249SparkParticle3D>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const std::vector<M249BrassCasing3D>& casings() const noexcept { return casings_; }
  [[nodiscard]] const std::vector<std::uint8_t>& smokeRgba3D() const noexcept { return smoke_rgba3d_; }
  [[nodiscard]] double muzzleFlashIntensity() const noexcept { return muzzle_flash_; }
  [[nodiscard]] double recoilKickM() const noexcept { return recoil_kick_; }
  [[nodiscard]] double boltCyclePhase() const noexcept { return bolt_phase_; }
  [[nodiscard]] double beltAdvancePhase() const noexcept { return belt_phase_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  void applyShotEnergy();
  void stepThermalAndCreep(double dt_phys);
  void stepParticlesAndSmoke(double dt_vis);
  void updateSummary();

  M249MeltdownConfig cfg_{};
  M249MeltdownSummary summary_{};

  std::vector<double> node_temp_c_;     // kAxialNodes temperatures (C)
  std::vector<double> node_creep_bulge_;// kAxialNodes radial creep bulge (m)
  std::vector<double> node_damage_;     // kAxialNodes erosion/rupture damage (0..1)
  std::vector<double> node_droop_m_;    // kAxialNodes vertical droop deflection (m, negative = down)
  std::vector<float> axial_rgba32f_;    // kAxialNodes * 4 for GPU GL_RGBA32F (T_C, bulge_mm, damage, creep)

  std::vector<M249SparkParticle3D> sparks_;
  std::vector<M249BrassCasing3D> casings_;
  std::vector<float> smoke_dens_;       // kSmokeNx * kSmokeNy * kSmokeNz
  std::vector<float> smoke_heat_;       // kSmokeNx * kSmokeNy * kSmokeNz (flame/glow temperature)
  std::vector<std::uint8_t> smoke_rgba3d_;

  double sim_time_s_ = 0.0;
  double shot_accum_ = 0.0;
  int rounds_fired_ = 0;
  double gas_tube_temp_c_ = 24.0;
  double handguard_temp_c_ = 24.0;
  double handguard_char_ = 0.0;
  double creep_droop_tip_m_ = 0.0;
  double baffle_erosion_ = 0.0;
  double muzzle_flash_ = 0.0;
  double recoil_kick_ = 0.0;
  double bolt_phase_ = 0.0;
  double belt_phase_ = 0.0;
  bool suppressor_ruptured_ = false;
  int rupture_round_ = 0;
  bool gas_tube_failed_ = false;
  int gas_fail_round_ = 0;
  bool baffle_strike_ = false;
  int next_spark_ = 0;
  int next_casing_ = 0;
  std::uint32_t rng_ = 0x2495A771u;
};

}  // namespace ms
