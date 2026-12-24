// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class FormingSpecimenPreset : std::uint8_t {
  BearingCrush = 0,          // AISI 52100 steel ball bearing elastic-brittle sudden shatter under 500t press
  TemperedGlassExplode = 1,  // Tempered glass compressive buckling -> catastrophic residual-stress crumb explosion
  PaperStackShear = 2,       // Dense book / stacked cellulose paper anisotropic layer shear & delamination
  HoneycombAlCrush = 3,      // Gibson-Ashby aluminum honeycomb progressive buckling plateau energy absorption
  HotForgingFlash = 4,       // Closed-die hot forging of 1050 C steel billet with flash extrusion
  AluminumExtrusionDie = 5,  // Direct extrusion of Al 6061 through shaped profile die (ram pressure = sigma*ln R)
  VacuumThermoform = 6,      // Heated ABS/PMMA sheet stretched over 3D mold cavity under vacuum (thinning map)
  HpdcShrinkageWarp = 7,     // HPDC 2.0: AlSi9Cu3 die casting Niyama shrinkage porosity & post-ejection warpage
};

struct FormingCell3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sx = 0.02, sy = 0.02, sz = 0.02;
  double stress_mpa = 0.0;
  double temp_k = 293.15;
  double damage = 0.0;       // 0..1 (1 = shattered/exploded/void)
  double thinning_pct = 0.0; // For vacuum thermoforming wall-thinning
  bool detached = false;
};

struct FormingStudioConfig {
  FormingSpecimenPreset preset = FormingSpecimenPreset::HoneycombAlCrush;
  double press_tonnage_limit_t = 500.0;  // 50..2000 metric tons
  double speed_or_ratio = 25.0;          // Platen speed [mm/s] OR extrusion ratio R [4..40]
  double process_temp_c = 20.0;          // Ambient or hot forging / thermoforming temp [C]
};

struct FormingStudioSummary {
  double sim_time_s = 0.0;
  double stroke_pct = 0.0;
  double force_tons = 0.0;
  double peak_stress_mpa = 0.0;
  double plateau_stress_mpa = 0.0;   // Gibson-Ashby honeycomb plateau stress [MPa]
  double energy_absorbed_kj = 0.0;
  double max_thinning_pct = 0.0;     // Vacuum thermoforming worst corner thinning [%]
  double niyama_shrinkage_pct = 0.0; // HPDC 2.0 shrinkage porosity [%]
  double warpage_mm = 0.0;
  int shattered_cells = 0;
  bool catastrophic_shatter = false;
  bool stalled_at_limit = false;
};

[[nodiscard]] FormingSpecimenPreset parseFormingSpecimenPreset(std::string_view name) noexcept;

/// Forming, Forging, Extrusion & Vacuum Thermoforming 2.0 Studio (500-2000t press + die processes).
class FormingForgingStudioSolver {
 public:
  explicit FormingForgingStudioSolver(const FormingStudioConfig& cfg = {});

  void configure(const FormingStudioConfig& cfg);
  void reset();
  [[nodiscard]] FormingStudioSummary step(double dt_s);

  [[nodiscard]] const FormingStudioConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<FormingCell3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] double platenY() const noexcept { return platen_y_; }
  [[nodiscard]] const FormingStudioSummary& lastSummary() const noexcept { return summary_; }

 private:
  FormingStudioConfig cfg_;
  double time_s_ = 0.0;
  double platen_y_ = 0.16;
  double initial_h_ = 0.16;
  std::vector<FormingCell3D> cells_;
  FormingStudioSummary summary_{};
};

}  // namespace ms
