// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class QuantumCalphadMode : std::uint8_t {
  SlaterKosterCrystal = 0, // 3D Tight-Binding bands + Born elastic tensor (C11,C12,C44) -> VRH macro constants
  CalphadSteelQuench = 1,  // Fe-C TTT/CCT JMAK + Koistinen-Marburger quench/temper -> HRC + residual stress + MaterialSpec
};

enum class CrystalSystemSpec : std::uint8_t {
  BccIron = 0,        // alpha-Fe (BCC)
  FccCopper = 1,      // Cu (FCC)
  FccAluminum = 2,    // Al (FCC)
  DiamondSilicon = 3, // Si (Diamond cubic)
  ZincblendeSiC = 4,  // 3C-SiC (Zincblende)
};

struct BandStructurePoint {
  double k_coord = 0.0;              // Normalized Brillouin-zone path coordinate [0..1]
  std::array<double, 4> energies_ev{}; // 4 lowest Slater-Koster sp3/sd bands [eV]
};

struct CrystalAtom3D {
  double x = 0.0, y = 0.0, z = 0.0;  // Atomic coordinates [Angstrom]
  double strain_energy_ev = 0.0;
  double charge_density = 1.0;
  int species = 0;                   // 0 = primary atom (Fe/Cu/Al/Si), 1 = secondary (C in SiC)
};

struct QuenchRadialShell {
  int index = 0;
  double r_mm = 0.0;
  double peak_cool_rate_k_s = 0.0;
  double martensite_frac = 0.0;
  double bainite_frac = 0.0;
  double pearlite_ferrite_frac = 0.0;
  double retained_austenite = 0.0;
  double hardness_hrc = 20.0;
  double residual_hoop_mpa = 0.0;    // Transformation + thermal residual hoop stress [MPa]
};

struct QuantumCalphadConfig {
  QuantumCalphadMode mode = QuantumCalphadMode::SlaterKosterCrystal;
  CrystalSystemSpec crystal = CrystalSystemSpec::BccIron;
  double applied_strain = 0.025;     // Macroscopic uniaxial strain for lattice distortion & band shift
  // CALPHAD Steel Quench & Temper parameters
  double carbon_wt_pct = 0.40;       // Carbon content [wt%] (0.15..1.10)
  double alloy_cr_mn_pct = 1.80;     // Combined Cr + Mn + Mo hardenability wt% (AISI 4340 ~ 1.8-2.6)
  double bar_diameter_mm = 40.0;     // Round steel bar diameter [mm]
  double quench_h_w_m2k = 3800.0;    // Quenchant HTC: Air ~ 80, Oil ~ 1400, Agitated Water ~ 4200
  double temper_temp_k = 473.15;     // Post-quench tempering temperature [K] (200 C = 473 K; 300 K = as-quenched)
};

struct QuantumCalphadSummary {
  // Slater-Koster / Ab-Initio Elastic Tensor outputs
  double lattice_a_angstrom = 2.866;
  double cohesive_energy_ev = 4.28;
  double band_gap_ev = 0.0;
  double c11_gpa = 0.0;
  double c12_gpa = 0.0;
  double c44_gpa = 0.0;
  double bulk_b0_gpa = 0.0;
  double shear_g_vrh_gpa = 0.0;
  double youngs_e_vrh_gpa = 0.0;
  double poisson_nu_vrh = 0.0;
  double pugh_ratio_b_g = 0.0;       // > 1.75 ductile, < 1.75 brittle
  double ideal_cleavage_gpa = 0.0;
  bool born_stable = false;
  // CALPHAD Quench/Temper outputs
  double ms_temp_c = 0.0;            // Martensite start temperature M_s [C]
  double surface_martensite_pct = 0.0;
  double core_martensite_pct = 0.0;
  double surface_hrc = 0.0;
  double core_hrc = 0.0;
  double surface_residual_mpa = 0.0;
  double core_residual_mpa = 0.0;
  double quench_crack_risk = 0.0;    // >= 1.0 high quench-cracking danger
  double exported_yield_mpa = 0.0;
  double exported_uts_mpa = 0.0;
};

[[nodiscard]] QuantumCalphadMode parseQuantumCalphadMode(std::string_view name) noexcept;
[[nodiscard]] CrystalSystemSpec parseCrystalSystemSpec(std::string_view name) noexcept;

/// Quantum-Atomistic Tight-Binding & CALPHAD Thermochemical Bridge:
///   - 3D Slater-Koster Tight-Binding electronic band structure + Born elastic tensor (C11, C12, C44)
///     upscaled via Voigt-Reuss-Hill homogenization directly to a calibrated macro `MaterialSpec`.
///   - Fe-C CALPHAD / TTT-CCT JMAK diffusional + Koistinen-Marburger athermal martensite quenching
///     & Hollomon-Jaffe tempering solver predicting surface-to-core HRC, residual stress, and crack risk.
class QuantumDftbCalphadSolver {
 public:
  explicit QuantumDftbCalphadSolver(const QuantumCalphadConfig& cfg = {});

  void configure(const QuantumCalphadConfig& cfg);
  [[nodiscard]] QuantumCalphadSummary solve();

  /// Returns a freshly calibrated macroscopic `MaterialSpec` derived directly from the
  /// quantum VRH elastic constants or CALPHAD quenched/tempered steel microstructure.
  [[nodiscard]] MaterialSpec buildCalibratedMaterialSpec() const noexcept;

  [[nodiscard]] const QuantumCalphadConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<BandStructurePoint>& bands() const noexcept { return bands_; }
  [[nodiscard]] const std::vector<CrystalAtom3D>& atoms() const noexcept { return atoms_; }
  [[nodiscard]] const std::vector<QuenchRadialShell>& quenchShells() const noexcept { return shells_; }
  [[nodiscard]] const QuantumCalphadSummary& lastSummary() const noexcept { return summary_; }

 private:
  void solveSlaterKosterCrystal();
  void solveCalphadQuench();

  QuantumCalphadConfig cfg_;
  std::vector<BandStructurePoint> bands_;
  std::vector<CrystalAtom3D> atoms_;
  std::vector<QuenchRadialShell> shells_;
  QuantumCalphadSummary summary_{};
  MaterialSpec calibrated_mat_{};
};

}  // namespace ms
