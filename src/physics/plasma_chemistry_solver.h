// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class PlasmaChemistryMode : std::uint8_t {
  DetonationThermochemistry = 0, // Chapman-Jouguet D_CJ, P_CJ, adiabatic flame T & product equilibrium (TNT/RDX/HMX/Thermite)
  GalvanicElectrochemistry = 1,  // Butler-Volmer bimetallic galvanic corrosion (Steel-in-Al) & Faraday electroplating
  PlasmaArcLichtenberg = 2,      // TIG welding plasma arc (Saha ionization) + 3D Dielectric Breakdown Lichtenberg tree
};

struct LichtenbergBranch3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x1 = 0.0, y1 = 0.0, z1 = 0.0;
  double radius = 0.004;
  int generation = 0;
};

struct PlasmaChemistryConfig {
  PlasmaChemistryMode mode = PlasmaChemistryMode::PlasmaArcLichtenberg;
  // Detonation / Thermite preset: 0=TNT, 1=RDX, 2=HMX, 3=Thermite (Fe2O3+2Al)
  int energetic_preset = 1;
  // Galvanic / Electroplating parameters
  double salinity_mol_l = 0.60;    // Seawater NaCl ~ 0.6 M
  double plating_current_a_dm2 = 4.5;
  double exposure_hours = 720.0;
  // Plasma Arc / Lichtenberg parameters
  double voltage_kv = 48.0;        // Dielectric breakdown voltage [kV] or Arc current [A*0.2]
  double arc_current_a = 180.0;    // TIG arc current [A]
};

struct PlasmaChemistrySummary {
  // Detonation / Thermochemistry
  double cj_velocity_m_s = 0.0;
  double cj_pressure_gpa = 0.0;
  double flame_temp_k = 0.0;
  double reaction_energy_mj_kg = 0.0;
  // Galvanic & Electroplating
  double galvanic_potential_v = 0.0;  // Mixed corrosion potential E_corr [V vs SHE]
  double galvanic_current_ma_cm2 = 0.0;
  double anode_loss_mm_yr = 0.0;      // Al block corrosion rate coupled to Steel bolt [mm/yr]
  double plating_thick_um = 0.0;      // Faraday Ni/Cr electroplated thickness [um]
  // Plasma Arc & Lichtenberg Breakdown
  double plasma_core_temp_k = 0.0;
  double saha_ionization_pct = 0.0;
  double weld_penetration_mm = 0.0;
  int lichtenberg_branches = 0;
  double fractal_dimension = 1.72;
  bool breakdown_triggered = false;
};

[[nodiscard]] PlasmaChemistryMode parsePlasmaChemistryMode(std::string_view name) noexcept;

/// Deep Chemistry, Electrochemistry & Plasma Physics Solver:
///   - Chapman-Jouguet Detonation & Thermite Thermochemistry (TNT, RDX, HMX, Fe2O3+2Al)
///   - Butler-Volmer Mixed-Potential Galvanic Corrosion (Steel-in-Al) & Faraday Electroplating
///   - TIG Welding Plasma Arc (Saha ionization) & 3D Dielectric Breakdown Lichtenberg Fractal Tree
class PlasmaChemistrySolver {
 public:
  explicit PlasmaChemistrySolver(const PlasmaChemistryConfig& cfg = {});

  void configure(const PlasmaChemistryConfig& cfg);
  [[nodiscard]] PlasmaChemistrySummary evaluate();

  [[nodiscard]] const PlasmaChemistryConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<LichtenbergBranch3D>& branches() const noexcept { return branches_; }
  [[nodiscard]] const PlasmaChemistrySummary& lastSummary() const noexcept { return summary_; }

 private:
  void growLichtenbergTree3D();

  PlasmaChemistryConfig cfg_;
  std::vector<LichtenbergBranch3D> branches_;
  PlasmaChemistrySummary summary_{};
};

}  // namespace ms
