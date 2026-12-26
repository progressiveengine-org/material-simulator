// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 103 (Tab #59): 3D Shaped-Charge (HEAT) / EFP Liner Collapse, Jet Particulation,
// Physical ERA Flyer-Plate Slicing & Multi-Layer Composite Armor (Chobham / NERA / Spaced)
//
// Governing Terminal-Ballistics & Explosive-Hydrodynamics Physics:
//   - Birkhoff-MacDougall-Pugh-Eichelberger-Rostoker (PER) unsteady liner collapse (cone 36..150 deg)
//   - Continuous physical transition: sharp HEAT cone (42 deg -> 8.5 km/s jet + slow slug) vs
//     wide EFP dish (134 deg -> coherent 2.1 km/s tantalum/copper explosively formed penetrator)
//   - Gurney plate-projection velocity & Held oblique ERA flyer-plate jet-disruption law
//   - Allison-Vitali jet stretching, volume-preserving necking & particulation breakup time t_b
//   - Tate-Alekseevskii hydrodynamic cavity penetration into sloped monolithic RHA / Chobham / NERA
//   - Tandem-warhead precursor charge neutralizing Kontakt-5 ERA ahead of main 152 mm jet!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ShapedChargePreset : std::uint8_t {
  HeatPg7v = 0,        // 85 mm single-stage HEAT (42 deg Cu cone, ~8.4 km/s tip, ~380 mm RHA)
  HeatTandemAtgm = 1,  // 152 mm Tandem ATGM (45 mm ERA precursor + 152 mm 46 deg main Cu cone, ~860 mm RHA)
  EfpTantalum = 2,     // 120 mm EFP (134 deg Ta/Cu dish -> single coherent ~2.15 km/s penetrator, immune to standoff!)
  CustomCone = 3,      // Free cone-angle sweep 36..150 deg (continuous HEAT <-> EFP transition!)
};

enum class ShapedArmorArrayKind : std::uint8_t {
  MonolithicRha = 0,   // Solid MIL-DTL-12560 RHA 300 HB steel block
  EraKontakt5 = 1,     // Heavy oblique Explosive Reactive Armor (15mm + 8mm steel flyers + 4S22 HE) + main RHA
  ChobhamCeramic = 2,  // Multi-layer steel + SiC/Al2O3 brittle armor ceramic + Kevlar backing + main RHA
  NeraBulging = 3,     // 3-module slanted Non-Energetic Reactive Armor (steel-elastomer-steel bulging plates) + RHA
  SpacedWhipple = 4,   // High-standoff outer steel screen + wide 400 mm air gap inducing HEAT jet breakup + RHA
};

struct ShapedChargeConfig {
  ShapedChargePreset preset = ShapedChargePreset::HeatPg7v;
  ShapedArmorArrayKind armor_array = ShapedArmorArrayKind::EraKontakt5;
  double caliber_mm = 105.0;          // Charge diameter D [60 .. 160 mm]
  double cone_angle_deg = 44.0;       // Full apex angle 2*alpha [36 .. 150 deg] (<=95 HEAT, >=105 EFP)
  double standoff_calibers = 2.6;     // Standoff distance in calibers [0.5 .. 8.0 D]
  double armor_thickness_mm = 380.0;  // Main RHA steel backing thickness [120 .. 650 mm]
  double obliquity_deg = 25.0;        // Main armor obliquity from horizontal ray [0 .. 60 deg]
  bool cutaway_section = true;        // Live 3/4 metallurgical cutaway (z <= 0) showing liner, HE, ERA & cavity!
};

struct ShapedChargeEval {
  bool is_efp_regime = false;
  bool is_tandem = false;
  double detonation_vel_ms = 8450.0;    // Comp B / Octol CJ detonation velocity (m/s)
  double gurney_collapse_ms = 2350.0;   // Liner collapse velocity V_p (m/s)
  double jet_tip_vel_ms = 8400.0;       // Peak tip velocity v_tip (m/s)
  double jet_tail_vel_ms = 2200.0;      // Tail velocity v_tail (m/s)
  double slug_vel_ms = 720.0;           // Rear copper slug velocity (m/s)
  double jet_mass_frac = 0.21;          // Birkhoff jet mass fraction sin^2(beta/2)
  double breakup_time_us = 135.0;       // Allison-Vitali jet particulation breakup time (us)
  double standoff_mm = 273.0;           // Physical standoff (mm)
  double baseline_rha_pen_mm = 420.0;   // Unobstructed RHA penetration at this standoff (mm)
  double array_disruption_pct = 0.0;    // Penetration loss caused by ERA / Chobham / NERA / Spaced (%)
  double effective_pen_mm = 420.0;      // Final penetration depth into main RHA (mm)
  double main_armor_los_mm = 419.0;     // Line-of-sight thickness of main RHA plate (mm)
  bool main_armor_perforated = false;
  double residual_jet_vel_ms = 0.0;     // Behind-armor residual tip speed (m/s)
};

struct JetSegment3D {
  double x = 0.0, y = 1.65, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double length_m = 0.04;
  double radius_m = 0.012;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double temp_k = 1150.0;
  double vel_ms = 6000.0;
  bool active = false;
  bool disrupted = false;     // Sliced / deflected laterally by ERA flyer plate or NERA bulge!
  bool consumed = false;      // Eroded hydrodynamically at bottom of main armor cavity
  bool is_precursor = false;  // Part of tandem precursor charge jet
  bool is_efp_body = false;   // Coherent EFP projectile body
};

struct ShapedDebris3D {
  double x = 0.0, y = 1.65, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double scale = 0.03;
  double age_s = 0.0;
  double max_age_s = 1.2;
  int kind = 0;  // 0=copper/plasma spark, 1=steel/ceramic spall chunk, 2=detonation smoke, 3=molten copper jet spray
  std::uint32_t color_hex = 0xf97316u;
  bool active = false;
};

struct ShapedMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct StandoffCurvePoint {
  double standoff_d = 1.0;
  double heat_rha_pen_mm = 0.0;
  double heat_era_pen_mm = 0.0;
  double efp_rha_pen_mm = 0.0;
};

struct ShapedChargeSummary {
  double sim_time_us = 0.0;           // Microseconds since initiation [0 .. 380 us]
  double progress_01 = 0.0;
  std::string phase_label = "ARMED";
  std::string regime_code = "HEAT_JET";
  std::string outcome = "SHAPED CHARGE ARMED";

  double caliber_mm = 105.0;
  double cone_angle_deg = 44.0;
  double standoff_calibers = 2.6;
  double armor_thickness_mm = 380.0;
  double obliquity_deg = 25.0;
  double main_los_mm = 419.0;

  double jet_tip_vel_ms = 8400.0;
  double slug_vel_ms = 720.0;
  double breakup_time_us = 135.0;
  double current_pen_mm = 0.0;
  double max_pen_mm = 0.0;
  double disruption_pct = 0.0;
  double residual_vel_ms = 0.0;
  int segments_disrupted = 0;
  int active_segments = 0;
  int active_particles = 0;

  // Live kinematic positions for 3D scene elements (world coordinates, axis at y = kAxisY)
  double det_front_x = -1.2;
  bool det_active = false;
  double warhead_base_x = -1.0;
  double armor_front_x = 0.55;
  double armor_vis_thick_m = 0.44;
  double era_center_x = 0.16;

  bool era_triggered = false;
  double era_trigger_us = -1.0;
  double era_front_plate_dx = 0.0;
  double era_front_plate_dy = 0.0;
  double era_rear_plate_dx = 0.0;
  double era_rear_plate_dy = 0.0;
  double era_flash_01 = 0.0;
  double nera_bulge_01 = 0.0;
  double ceramic_damage_01 = 0.0;

  bool slug_active = false;
  double slug_x = -0.8;
  bool main_perforated = false;
  bool jet_particulated = false;
  bool cutaway_section = true;
};

[[nodiscard]] ShapedChargePreset parseShapedChargePreset(std::string_view name) noexcept;
[[nodiscard]] ShapedArmorArrayKind parseShapedArmorArrayKind(std::string_view name) noexcept;

class ShapedChargeEra3DSolver {
 public:
  static constexpr double kAxisY = 1.65;
  static constexpr double kArmorHeightM = 1.36;
  static constexpr double kArmorWidthM = 1.36;
  static constexpr double kMaxSimUs = 380.0;

  explicit ShapedChargeEra3DSolver(const ShapedChargeConfig& cfg = {});

  void configure(const ShapedChargeConfig& cfg);
  void setCutawaySection(bool enabled) noexcept { cfg_.cutaway_section = enabled; }
  void reset();
  void detonate();
  [[nodiscard]] ShapedChargeSummary step(double dt_real_s);

  [[nodiscard]] static ShapedChargeEval evaluatePoint(const ShapedChargeConfig& cfg) noexcept;
  [[nodiscard]] std::vector<StandoffCurvePoint> computeStandoffCurve() const;

  // Dynamic 3D meshes rebuilt live during collapse, jet erosion & cavity growth!
  [[nodiscard]] ShapedMeshData buildWarheadAndLinerMesh() const;
  [[nodiscard]] ShapedMeshData buildMainArmorMesh() const;

  [[nodiscard]] const ShapedChargeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const ShapedChargeEval& evaluation() const noexcept { return eval_; }
  [[nodiscard]] const ShapedChargeSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<JetSegment3D>& segments() const noexcept { return segments_; }
  [[nodiscard]] const std::vector<ShapedDebris3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string curveJson() const;

 private:
  void spawnBurst(double wx, double wy, double wz, int kind_mode, int n_sparks, int n_chunks, int n_smoke);
  double nextRand() noexcept;
  double visArmorThicknessM() const noexcept;
  double visWarheadBaseX() const noexcept;
  double visChargeRadiusM() const noexcept;
  double visChargeLengthM() const noexcept;

  ShapedChargeConfig cfg_{};
  ShapedChargeEval eval_{};
  ShapedChargeSummary summary_{};
  std::vector<JetSegment3D> segments_;
  std::vector<ShapedDebris3D> particles_;

  bool launched_ = false;
  double time_us_ = 0.0;
  bool precursor_fired_ = false;
  bool main_fired_ = false;
  bool behind_burst_fired_ = false;
  std::uint32_t rng_ = 0x5EED103Au;
};

}  // namespace ms
