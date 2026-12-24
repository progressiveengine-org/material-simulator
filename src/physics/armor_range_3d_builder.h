// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ArmorLayerMaterial : std::uint8_t {
  RhaSteel = 0,
  HhaSteel = 1,
  SicCeramic = 2,
  B4cCeramic = 3,
  NeraSandwich = 4,
  EraExplosive = 5,
  Ti6Al4V = 6,
  UhmwpeDyneema = 7,
  BallisticGlass = 8,
  UhpcConcrete = 9,
  AirGap = 10,
};

enum class ArmorProjectileType : std::uint8_t {
  Pistol9mmFmj = 0,
  Rifle762Ap = 1,
  Heavy127Api = 2,
  AutoCannon30Apds = 3,
  Tank120WhaApfsds = 4,
  Tank120DuApfsds = 5,
  TandemHeatAtgm = 6,
  Artillery155HeFrag = 7,
};

struct ArmorRangeLayerSpec {
  ArmorLayerMaterial material = ArmorLayerMaterial::RhaSteel;
  double thickness_mm = 60.0;
};

struct ArmorLayerState {
  ArmorLayerMaterial material = ArmorLayerMaterial::RhaSteel;
  double x0_m = 0.0;
  double thickness_m = 0.06;
  double eroded_m = 0.0;
  double damage_01 = 0.0;
  double temp_c = 22.0;
  bool perforated = false;
  bool era_detonated = false;
};

struct ArmorShard3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double size_m = 0.012;
  double temp_k = 900.0;
  int kind = 0;  // 0=ceramic_dust, 1=steel_spall, 2=incandescent_spark, 3=era_flyer_plate
};

struct ArmorRangeConfig {
  int preset_id = 0;  // 0=MBT Composite, 1=NIJ IV Vest, 2=ERA+HHA Turret, 3=Glass+UHPC Bunker, 4=Custom
  ArmorProjectileType projectile = ArmorProjectileType::Tank120DuApfsds;
  double obliquity_deg = 30.0;       // 0..68 deg
  double velocity_override_m_s = 0.0;  // <=0 uses authentic muzzle/impact speed
  std::vector<ArmorRangeLayerSpec> layers;  // Up to 6 custom layers
};

struct ArmorRangeSummary {
  double sim_time_us = 0.0;
  double proj_x_m = -0.35;
  double proj_len_m = 0.45;
  double proj_vel_m_s = 1650.0;
  double residual_vel_m_s = 0.0;
  double total_rha_equiv_mm = 0.0;
  double predicted_pen_mm = 0.0;
  double penetrated_mm = 0.0;
  double areal_density_kg_m2 = 0.0;
  double peak_pressure_gpa = 0.0;
  double dwell_time_us = 0.0;
  int spall_count = 0;
  bool perforated = false;
  bool stopped = false;
  std::string status = "IN FLIGHT";
};

[[nodiscard]] ArmorLayerMaterial parseArmorLayerMaterial(std::string_view name) noexcept;
[[nodiscard]] ArmorProjectileType parseArmorProjectileType(std::string_view name) noexcept;
[[nodiscard]] const char* armorLayerMaterialName(ArmorLayerMaterial mat) noexcept;
[[nodiscard]] const char* armorProjectileName(ArmorProjectileType proj) noexcept;
[[nodiscard]] std::vector<ArmorRangeLayerSpec> defaultArmorPresetLayers(int preset_id);

/// Interactive Custom Multi-Layer Armor Stack Builder & 10,000 fps 3D Cutaway Ballistics Range.
class ArmorRange3DBuilder {
 public:
  explicit ArmorRange3DBuilder(const ArmorRangeConfig& cfg = {});

  void configure(const ArmorRangeConfig& cfg);
  void setCustomStack(const std::vector<ArmorRangeLayerSpec>& layers);
  void reset();
  [[nodiscard]] ArmorRangeSummary step(double dt_us);

  /// Analytical Lanz-Odermatt semi-empirical APFSDS RHA penetration [mm].
  [[nodiscard]] static double analyticalLanzOdermattRhaMm(
      double l_rod_mm,
      double d_rod_mm,
      double rho_p_kg_m3,
      double v_m_s,
      double obliquity_deg,
      double bhn_target = 300.0) noexcept;

  /// Analytical ceramic interface dwell duration before tensile back-face cone cracking [us].
  [[nodiscard]] static double analyticalCeramicDwellUs(
      double ceramic_thickness_mm,
      double c_sound_m_s,
      double v_impact_m_s) noexcept;

  [[nodiscard]] const ArmorRangeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ArmorLayerState>& layers() const noexcept { return layers_; }
  [[nodiscard]] const std::vector<ArmorShard3D>& shards() const noexcept { return shards_; }
  [[nodiscard]] const ArmorRangeSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void initProjectileProps();
  void spawnSpallBurst(double x, double y, double z, double speed, int count, int kind, double temp_k);

  ArmorRangeConfig cfg_;
  double time_us_ = 0.0;
  double proj_x_m_ = -0.35;
  double proj_len_m_ = 0.48;
  double proj_diam_m_ = 0.025;
  double proj_vel_m_s_ = 1650.0;
  double proj_v0_m_s_ = 1650.0;
  double proj_rho_ = 19050.0;
  double dwell_rem_us_ = 0.0;
  double total_dwell_us_ = 0.0;
  double stack_start_x_ = 0.0;
  double stack_end_x_ = 0.35;
  bool is_shaped_charge_ = false;
  std::uint32_t rng_state_ = 0x51a7c3u;
  std::vector<ArmorLayerState> layers_;
  std::vector<ArmorShard3D> shards_;
  ArmorRangeSummary summary_{};
};

}  // namespace ms
