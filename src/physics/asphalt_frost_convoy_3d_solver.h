// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 5: 3D Multi-Layer Asphalt Pavement, Frost-Thaw Heave
// & Heavy 40t-240t Convoy Rutting / Alligator Cracking / Loose Aggregate Spall Solver
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class HeavyConvoyType : std::uint8_t {
  SemiTruck40t = 0,
  HeavyLowLoader120t = 1,
  MiningHauler240t = 2,
  TrackedTank68t = 3,
};

struct AsphaltTile3D {
  int ix = 0;
  int iz = 0;
  double x = 0.0;
  double z = 0.0;
  double rut_depth_mm = 0.0;
  double frost_heave_mm = 0.0;
  double alligator_damage_01 = 0.0;
  double temp_c = 22.0;
  bool pothole_spalled = false;
};

struct AsphaltSpallChip3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  bool active = false;
};

struct AsphaltFrostConfig {
  HeavyConvoyType convoy = HeavyConvoyType::HeavyLowLoader120t;
  double pavement_temp_c = 42.0;   // -30 C (frost) .. +60 C (soft viscoplastic rutting)
  double water_table_01 = 0.65;    // Subgrade moisture saturation -> frost heave & thaw weakening
  int freeze_thaw_cycles = 18;
  bool emergency_braking = false;  // High longitudinal shear -> shoving & tearing
  double speed_kmh = 45.0;
};

struct AsphaltFrostSummary {
  double sim_time_s = 0.0;
  double vehicle_x_m = -4.5;
  double dynamic_modulus_mpa = 2800.0;
  double max_rut_mm = 0.0;
  double frost_heave_mm = 0.0;
  double alligator_crack_pct = 0.0;
  int pothole_tiles = 0;
  int flying_chips = 0;
  double axle_load_kn = 150.0;
  double modal_freq_hz = 165.0;
  double fracture_impulse = 0.0;
  std::string status = "PAVEMENT INTACT";
};

class AsphaltFrostConvoy3DSolver {
 public:
  explicit AsphaltFrostConvoy3DSolver(const AsphaltFrostConfig& cfg = {});

  void configure(const AsphaltFrostConfig& cfg);
  /// Adjusts live temperature / convoy load / braking without wiping accumulated ruts & potholes!
  void updateLiveTraffic(double pavement_temp_c, bool emergency_braking, double speed_kmh);
  void reset();
  AsphaltFrostSummary step(double dt_s);

  [[nodiscard]] const AsphaltFrostConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const AsphaltFrostSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<AsphaltTile3D>& tiles() const noexcept { return tiles_; }
  [[nodiscard]] const std::vector<AsphaltSpallChip3D>& chips() const noexcept { return chips_; }
  [[nodiscard]] std::string statusJson() const;

  /// Exact WLF time-temperature shifted asphalt dynamic modulus E*(T, f) [MPa].
  [[nodiscard]] static double analyticalWlfAsphaltModulusMpa(double temp_c, double freq_hz) noexcept;

 private:
  void initTiles();

  AsphaltFrostConfig cfg_{};
  AsphaltFrostSummary summary_{};
  std::vector<AsphaltTile3D> tiles_;
  std::vector<AsphaltSpallChip3D> chips_;
  double time_s_ = 0.0;
};

[[nodiscard]] HeavyConvoyType parseHeavyConvoyType(std::string_view name) noexcept;

}  // namespace ms
