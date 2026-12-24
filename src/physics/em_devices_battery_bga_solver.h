// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class EmDeviceMode : std::uint8_t {
  RelativisticCyclotron = 0, // 3D relativistic Boris pusher in oscillating RF Dees + dipole B_z
  MagnetronCavity = 1,       // Crossed E_r x B_z 8-cavity resonant magnetron electron spokes (Hull cutoff)
  LiIonThermalRunaway = 2,   // 4-stage Arrhenius SEI/Anode/Cathode/Electrolyte thermal runaway & gas vent
  PcbBgaSolderFatigue = 3,   // 5x5 SAC305 BGA solder ball CTE-mismatch Darveaux/Engelmaier thermal fatigue
};

struct ChargedParticleTrail3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double speed_c = 0.0;      // |v| / c
  double gamma = 1.0;        // Relativistic Lorentz factor
  double energy_mev = 0.0;
};

struct BatteryCellNode3D {
  int ix = 0, iy = 0, iz = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double temperature_k = 298.15;
  double sei_frac = 0.15;      // Remaining SEI metastable fraction
  double anode_frac = 0.75;    // Remaining lithiated graphite
  double cathode_conv = 0.04;  // Cathode decomposition conversion alpha
  double swelling_mm = 0.0;
};

struct BgaSolderBall3D {
  int row = 0, col = 0;
  double x_mm = 0.0, y_mm = 0.0;
  double dnp_mm = 0.0;           // Distance from neutral point
  double shear_strain = 0.0;     // Cyclic thermal mismatch shear strain
  double creep_energy_mpa = 0.0; // Darveaux viscoplastic strain energy density dW [MJ/m^3 = MPa]
  double cycles_to_fail = 1.0e6;
  double crack_ratio = 0.0;      // [0..1] solder joint fracture progression
  bool failed = false;
};

struct EmDeviceConfig {
  EmDeviceMode mode = EmDeviceMode::RelativisticCyclotron;
  double field_b_tesla = 1.45;      // Magnetic field B_z [T] (Cyclotron / Magnetron)
  double voltage_kv = 65.0;         // RF Dee / Anode voltage [kV]
  double ambient_or_abuse_k = 425.0;// Thermal abuse heater / high-T soak [K] (Battery / BGA)
  double short_resistance_ohm = 0.045; // Internal nail-penetration short resistance [Ohm] (Battery)
  double bga_delta_t_k = 140.0;     // JEDEC thermal cycle swing dT [K] (e.g. -40 C to +100 C)
  int bga_cycles_applied = 1800;    // Accumulated thermal cycles
};

struct EmDeviceSummary {
  double sim_time_s = 0.0;
  // Particle accelerator / magnetron metrics
  double final_energy_mev = 0.0;
  double peak_gamma = 1.0;
  double orbit_radius_m = 0.0;
  double hull_cutoff_b_tesla = 0.0;
  bool magnetron_oscillating = false;
  // Li-ion thermal runaway metrics
  double battery_core_temp_k = 298.15;
  double battery_peak_dT_dt = 0.0;   // [K/s]
  double battery_heat_power_w = 0.0;
  double battery_gas_pressure_mpa = 0.1013;
  bool battery_vented = false;
  bool battery_runaway = false;
  // PCB/BGA SAC305 fatigue metrics
  double bga_max_dnp_mm = 0.0;
  double bga_max_shear_pct = 0.0;
  double bga_min_life_cycles = 0.0;
  int bga_failed_balls = 0;
  double bga_max_crack_ratio = 0.0;
};

[[nodiscard]] EmDeviceMode parseEmDeviceMode(std::string_view name) noexcept;

/// First-Principles Physical Devices & Electronics Multiphysics Solver:
///   - Relativistic 3D Boris particle pusher (Cyclotron & 8-cavity Magnetron)
///   - 4-stage Arrhenius Li-ion battery thermal runaway, swelling & safety vent dynamics
///   - 5x5 BGA SAC305 CTE-mismatch solder joint creep-fatigue & corner crack prediction
class EmDevicesBatteryBgaSolver {
 public:
  explicit EmDevicesBatteryBgaSolver(const EmDeviceConfig& cfg = {});

  void configure(const EmDeviceConfig& cfg);
  void reset();
  [[nodiscard]] EmDeviceSummary step(double dt_s);

  [[nodiscard]] const EmDeviceConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ChargedParticleTrail3D>& trail() const noexcept { return trail_; }
  [[nodiscard]] const std::vector<BatteryCellNode3D>& batteryNodes() const noexcept { return batt_; }
  [[nodiscard]] const std::vector<BgaSolderBall3D>& bgaBalls() const noexcept { return bga_; }
  [[nodiscard]] const EmDeviceSummary& lastSummary() const noexcept { return summary_; }

 private:
  void runRelativisticBoris(int substeps, double sub_dt_s);
  void stepLiIonRunaway(double dt_s);
  void evaluateBgaSolderArray();

  EmDeviceConfig cfg_;
  double time_s_ = 0.0;
  // Live relativistic particle state (position [m], proper velocity u = gamma * v [m/s])
  std::array<double, 3> p_pos_{0.015, 0.0, 0.0};
  std::array<double, 3> p_u_{0.0, 2.0e6, 0.0};
  double charge_c_ = 1.602176634e-19;
  double mass_kg_ = 1.67262192369e-27;
  double rf_omega_ = 0.0;

  // Battery gas & reaction state
  double gas_moles_ = 0.0025;
  double elec_frac_ = 1.0;

  std::vector<ChargedParticleTrail3D> trail_;
  std::vector<BatteryCellNode3D> batt_;
  std::vector<BgaSolderBall3D> bga_;
  EmDeviceSummary summary_{};
};

}  // namespace ms
