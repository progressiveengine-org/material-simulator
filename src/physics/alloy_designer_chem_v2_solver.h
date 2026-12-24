// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class AlloyChemV2Mode : std::uint8_t {
  AlloyDesignerCalphad = 0,  // Interactive Fe-C-Cr-Ni-Mo steel designer -> CCT phases, HRC, yield -> MaterialSpec!
  HydrogenEmbrittlement = 1, // Fickian H diffusion to crack tip + decohesion dropping K_Ic & SCC threshold
  ConcreteHydrationCure = 2, // Exothermic Portland cement hydration heat + core-surface thermal shrinkage cracks!
};

struct AlloyPhaseCell3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  int phase_id = 0;  // 0=Ferrite/Pearlite, 1=Bainite, 2=Martensite, 3=Hydrated/H-rich crack tip
  double field_val = 0.0;
};

struct AlloyChemV2Config {
  AlloyChemV2Mode mode = AlloyChemV2Mode::AlloyDesignerCalphad;
  double carbon_wt_pct = 0.42;    // C [0.05..1.10 wt%]
  double cr_ni_wt_pct = 2.2;      // Combined Cr+Ni+Mo alloy content [0..12 wt%]
  double cooling_rate_k_s = 65.0; // Quench rate [1..400 K/s] OR Hydrogen ppm [0..12] OR Concrete pour thickness [m*100]
};

struct AlloyChemV2Summary {
  // CALPHAD Alloy Designer
  double ms_temp_c = 320.0;
  double martensite_pct = 0.0;
  double bainite_pct = 0.0;
  double pearlite_pct = 0.0;
  double hardness_hrc = 0.0;
  double yield_mpa = 0.0;
  double fracture_kic_mpa_rtm = 0.0;
  // Hydrogen Embrittlement
  double h_conc_ppm = 0.0;
  double kic_degraded_mpa_rtm = 0.0;
  double embrittlement_pct = 0.0;
  // Concrete Exothermic Hydration
  double core_temp_c = 20.0;
  double thermal_delta_t_c = 0.0;
  double hydration_degree_pct = 0.0;
  bool thermal_crack_risk = false;
};

[[nodiscard]] AlloyChemV2Mode parseAlloyChemV2Mode(std::string_view name) noexcept;

/// Interactive Alloy Designer (CALPHAD/CCT -> Exportable MaterialSpec), Hydrogen Embrittlement & Concrete Hydration.
class AlloyDesignerChemV2Solver {
 public:
  explicit AlloyDesignerChemV2Solver(const AlloyChemV2Config& cfg = {});

  void configure(const AlloyChemV2Config& cfg);
  [[nodiscard]] AlloyChemV2Summary evaluate();

  /// Builds a ready-to-simulate `MaterialSpec` from the user's custom alloy chemistry!
  [[nodiscard]] MaterialSpec exportCustomMaterialSpec() const;

  [[nodiscard]] const AlloyChemV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<AlloyPhaseCell3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] const AlloyChemV2Summary& lastSummary() const noexcept { return summary_; }

 private:
  AlloyChemV2Config cfg_;
  std::vector<AlloyPhaseCell3D> cells_;
  AlloyChemV2Summary summary_{};
};

}  // namespace ms
