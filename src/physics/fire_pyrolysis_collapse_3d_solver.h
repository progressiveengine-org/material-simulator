// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 114 (Tab #70): 2-Way Coupled Fire, Buoyant Smoke Plume, Timber Pyrolysis,
// Concrete Moisture Spalling & Eurocode 3 Structural Steel Thermal Collapse
//
// Governing Physics:
//   1. Eurocode 3 (EN 1993-1-2) Steel Thermal Retention Curves k_y(T) & k_E(T):
//        - Exact piecewise retention from 20 C to 1200 C (k_y = 0.47 @ 600 C, 0.23 @ 700 C;
//          k_E = 0.70 @ 400 C, 0.31 @ 600 C) + thermal expansion alpha = 1.2e-5 /K.
//   2. Compartment Fire Dynamics, Flashover & Ventilation Control (Kawagoe Law):
//        - Radiant + convective net heat flux q'' = h_c*(T_g - T_s) + eps*sigma*(T_g^4 - T_s^4)
//        - 2-way coupling: glass facade thermal shatter & structural sag boost O2 ventilation -> Flashover!
//   3. SFRM / Intumescent Fireproofing Insulation (EN 1993-1-2 eq. 4.27):
//        - Spray-applied insulation thickness d_p (0..40 mm) attenuates conductive flux lambda_p / d_p.
//   4. Eurocode 2 Explosive Concrete Pore-Steam Spalling (> 320 C) & Eurocode 5 Timber Charring
//      (Arrhenius pyrolysis beta_0 = 0.65 mm/min feeding volatile gas HRR into fire!).
//   5. Multi-Segment Elastic-Plastic Thermal Sag, Catenary Column Pull-In & Progressive Collapse
//      + Interactive Overhead Water Sprinkler Deluge Suppression!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class FireCollapseScenario : std::uint8_t {
  BareSteelWarehouse = 0,   // Unprotected S355 steel portal frame vs 18 MW hydrocarbon pool fire -> dramatic collapse!
  SfrmProtectedFrame = 1,   // Same 18 MW fire with 25 mm SFRM fireproofing -> survives > 90 min (A/B comparison!)
  ConcreteSpallTunnel = 2,  // High-moisture C50/60 RC beams vs 1100 C tunnel fire -> explosive spalling + rebar exposure!
  MassTimberCltFrame = 3,   // CLT timber portal frame -> real Arrhenius black char front + pyrolysis gas feedback!
};

struct FireCollapseConfig {
  FireCollapseScenario scenario = FireCollapseScenario::BareSteelWarehouse;
  double fire_hrr_mw = 18.0;            // Peak burner heat release rate [4 .. 45 MW]
  double fireproofing_mm = 0.0;         // SFRM / intumescent insulation thickness [0 .. 40 mm]
  double live_load_ratio = 0.55;        // Structural utilization ratio mu_0 = M_Ed / M_Rd(20C) [0.20 .. 0.85]
  double ventilation_factor = 0.65;     // Window / facade ventilation opening factor [0.20 .. 1.00]
  double timelapse_min_per_s = 3.2;     // Fire acceleration [0.5 .. 10.0 fire minutes per real second]
  bool sprinklers_active = false;       // Overhead water deluge suppression system
};

struct FireStructuralMember3D {
  int id = 0;
  bool is_column = false;
  bool is_slab = false;
  int bay_index = 0;         // 0 = west fire bay, 1 = east adjacent bay
  int seg_index = 0;         // 0..4 segments along beam for smooth catenary thermal sag!
  float x0 = 0, y0 = 0, z0 = 0;
  float x = 0, y = 0, z = 0;
  float rx = 0, ry = 0, rz = 0;
  float sx = 1, sy = 1, sz = 1;
  float temp_c = 20.0f;
  float char_depth_mm = 0.0f;   // Timber pyrolysis char depth or concrete spall depth (mm)
  float strength_frac = 1.0f;   // Remaining k_y(T) * A_eff/A_0
  float sag_m = 0.0f;
  float vy = 0.0f;
  bool buckled = false;
  bool collapsed = false;
};

struct FirePlumeParticle3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float temp_norm = 0.0f;  // 0 = dark soot smoke, 0.5 = orange flame, 1.0 = incandescent yellow core
  float age_s = 0.0f;
  float max_age_s = 1.2f;
  bool is_smoke = false;
  bool is_water_mist = false;
};

struct FireDebrisChip3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float rx = 0, ry = 0, rz = 0;
  float size = 0.08f;
  float glow = 0.0f;       // Incandescent ember/spall glow [0..1]
  bool is_glass = false;
  bool active = false;
};

struct FireHistorySample {
  double time_min = 0.0;
  double gas_temp_c = 20.0;
  double core_temp_c = 20.0;
  double strength_pct = 100.0;
};

struct FireCollapseSummary {
  double fire_minutes = 0.0;
  std::string scenario_name = "Bare S355 Steel Frame vs 18 MW Hydrocarbon Fire";
  std::string fire_stage = "GROWTH & THERMAL PLUME";
  std::string outcome = "COMPARTMENT FIRE DEVELOPING -- MONITORING EUROCODE 3 RETENTION";

  double gas_temp_c = 20.0;
  double peak_member_temp_c = 20.0;
  double current_hrr_mw = 0.0;
  double radiant_flux_kw_m2 = 0.0;
  double eurocode_ky_pct = 100.0;
  double eurocode_ke_pct = 100.0;
  double max_beam_sag_mm = 0.0;
  double max_char_or_spall_mm = 0.0;
  double thermal_expansion_mm = 0.0;
  double collapse_time_min = -1.0;
  int members_buckled = 0;
  int members_collapsed = 0;
  int spall_chunks_ejected = 0;
  int glass_panes_intact = 6;
  bool flashover_reached = false;
  bool structural_collapsed = false;
  bool fire_suppressed = false;
};

// Reusable exact Eurocode 3 / Eurocode 2 / Eurocode 5 engineering functions
[[nodiscard]] double eurocode3SteelKy(double temp_c) noexcept;
[[nodiscard]] double eurocode3SteelKe(double temp_c) noexcept;
[[nodiscard]] double eurocode2ConcreteKc(double temp_c) noexcept;
[[nodiscard]] double iso834StandardFireTempC(double minutes) noexcept;
[[nodiscard]] FireCollapseScenario parseFireCollapseScenario(std::string_view name) noexcept;

class FirePyrolysisCollapse3DSolver {
 public:
  static constexpr int kFlameParticles = 540;
  static constexpr int kSmokeParticles = 420;
  static constexpr int kWaterParticles = 240;
  static constexpr int kMaxDebris = 140;

  explicit FirePyrolysisCollapse3DSolver(const FireCollapseConfig& cfg = {});

  void reset(const FireCollapseConfig& cfg);
  void updateLiveControls(const FireCollapseConfig& cfg);
  void triggerFlashoverSurge();
  [[nodiscard]] FireCollapseSummary step(double dt_real_s);

  [[nodiscard]] const FireCollapseConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const FireCollapseSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<FireStructuralMember3D>& members() const noexcept { return members_; }
  [[nodiscard]] const std::vector<FirePlumeParticle3D>& flames() const noexcept { return flames_; }
  [[nodiscard]] const std::vector<FirePlumeParticle3D>& smoke() const noexcept { return smoke_; }
  [[nodiscard]] const std::vector<FirePlumeParticle3D>& mist() const noexcept { return mist_; }
  [[nodiscard]] const std::vector<FireDebrisChip3D>& debris() const noexcept { return debris_; }
  [[nodiscard]] const std::array<bool, 6>& glassIntact() const noexcept { return glass_intact_; }
  [[nodiscard]] const std::vector<FireHistorySample>& history() const noexcept { return history_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string historyJson() const;

 private:
  void buildStructure();
  void spawnDebrisBurst(float ox, float oy, float oz, int count, bool is_glass, float glow);
  void stepPlumesAndDebris(double dt_real_s);
  void updateSummary();

  FireCollapseConfig cfg_{};
  FireCollapseSummary summary_{};
  std::vector<FireStructuralMember3D> members_;
  std::vector<FirePlumeParticle3D> flames_;
  std::vector<FirePlumeParticle3D> smoke_;
  std::vector<FirePlumeParticle3D> mist_;
  std::vector<FireDebrisChip3D> debris_;
  std::array<bool, 6> glass_intact_{true, true, true, true, true, true};
  std::vector<FireHistorySample> history_;

  double fire_min_ = 0.0;
  double gas_temp_c_ = 20.0;
  double current_hrr_mw_ = 1.0;
  double flashover_boost_ = 0.0;
  double collapse_time_min_ = -1.0;
  int spall_count_ = 0;
  std::uint32_t rng_ = 0xF17E3C03u;
};

}  // namespace ms
