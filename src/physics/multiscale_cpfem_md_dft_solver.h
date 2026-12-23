// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace ms {

// ============================================================================
// 1. Crystal Plasticity FEM (CPFEM) FCC Polycrystal Aggregate Homogenization
// ============================================================================

struct CpfemPolycrystalSpec {
  int num_grains = 24;              // Randomly oriented 3D FCC crystal grains
  double youngs_pa = 70.0e9;        // Polycrystal elastic modulus [Pa]
  double crss_init_pa = 45.0e6;     // Initial critical resolved shear stress g_0 [Pa]
  double crss_sat_pa = 140.0e6;     // Voce saturation slip resistance g_sat [Pa]
  double h0_hardening_pa = 280.0e6; // Initial slip hardening slope h_0 [Pa]
  double rate_sensitivity_m = 0.05; // Viscoplastic strain-rate sensitivity m [-]
  double gamma_dot0_s1 = 0.001;     // Reference slip rate [1/s]
  double target_strain = 0.05;      // Macroscopic uniaxial tensile strain [-]
  double strain_rate_s1 = 0.001;    // Applied macroscopic strain rate [1/s]
};

struct CpfemPolycrystalResult {
  double taylor_factor_m = 0.0;        // Effective polycrystal Taylor factor (FCC ~ 3.06)
  double yield_stress_pa = 0.0;        // Macroscopic 0.2% offset yield stress [Pa]
  double final_flow_stress_pa = 0.0;   // Macroscopic hardened axial stress [Pa]
  double mean_accumulated_slip = 0.0;  // Mean total shear slip across all grains [-]
  double mean_crss_final_pa = 0.0;     // Mean hardened slip resistance [Pa]
};

/// Homogenizes 12 FCC {111}<110> crystallographic slip systems across `num_grains`
/// 3D orientations under Taylor iso-strain compatibility with Voce latent hardening.
[[nodiscard]] CpfemPolycrystalResult evaluateCpfemPolycrystal(const CpfemPolycrystalSpec& spec) noexcept;

// ============================================================================
// 2. Classical Molecular Dynamics (MD) Velocity-Verlet Atomic Crystal Lattice
// ============================================================================

struct MdAtom2D {
  double x = 0.0, y = 0.0;
  double vx = 0.0, vy = 0.0;
  double fx = 0.0, fy = 0.0;
  bool pinned_left = false;
  bool pulled_right = false;
};

struct MdLatticeSummary {
  int step_count = 0;
  double initial_total_energy = 0.0; // Initial NVE total energy (before integration)
  double kinetic_energy = 0.0;       // Reduced LJ units
  double potential_energy = 0.0;
  double total_energy = 0.0;
  double virial_stress_xx = 0.0;     // Macroscopic atomic Virial tensile stress
  double applied_strain = 0.0;
  std::size_t intact_bonds = 0;
  std::size_t broken_bonds = 0;
  bool nanocrack_nucleated = false;
};

/// 2D hexagonal close-packed atomic crystal using a smooth shifted-force Lennard-Jones
/// pair potential and symplectic Velocity-Verlet time integration (NVE energy conservation
/// and atomic bond-cleavage nanocrack fracture).
class MolecularDynamicsLatticeSolver {
 public:
  MolecularDynamicsLatticeSolver(int nx = 8, int ny = 6, bool with_central_notch = false);

  /// Runs free NVE symplectic Velocity-Verlet dynamics with small thermal velocity kick.
  MdLatticeSummary runNveRelaxation(int steps, double dt = 0.004, double init_temp = 0.02);

  /// Quasi-statically stretches the crystal lattice via gripped right-edge atoms until
  /// atomic Virial stress reaches theoretical cleavage strength and bonds snap.
  MdLatticeSummary stretchToFracture(double max_strain = 0.24, int increments = 24, int relax_steps = 40);

  [[nodiscard]] const std::vector<MdAtom2D>& atoms() const noexcept { return atoms_; }
  [[nodiscard]] double initialLength() const noexcept { return init_length_; }

 private:
  void computePairForces(double& out_pe, double& out_virial_xx, std::size_t& out_bonds) noexcept;

  std::vector<MdAtom2D> atoms_;
  double init_length_ = 1.0;
  double init_height_ = 1.0;
  double current_strain_ = 0.0;
  std::size_t initial_bonds_ = 0;
  int step_count_ = 0;
};

// ============================================================================
// 3. Ab-Initio DFT Cubic Stiffness -> Continuum VRH & Quantum Debye Phonon Bridge
// ============================================================================

struct DftCubicCrystalSpec {
  double c11_gpa = 168.4;         // DFT cubic stiffness C11 [GPa] (Copper default)
  double c12_gpa = 121.4;         // DFT cubic stiffness C12 [GPa]
  double c44_gpa = 75.4;          // DFT cubic stiffness C44 [GPa]
  double density_kg_m3 = 8960.0;  // Crystal density [kg/m^3]
  double molar_mass_kg_mol = 0.063546;  // Atomic molar mass [kg/mol]
  double temperature_k = 300.0;   // Evaluation temperature for Debye heat capacity [K]
};

struct DftUpscaledContinuumResult {
  bool born_stable = false;       // Exact Born cubic stability criteria
  double bulk_modulus_vrh_gpa = 0.0;
  double shear_modulus_vrh_gpa = 0.0;
  double youngs_modulus_vrh_gpa = 0.0;
  double poissons_ratio_vrh = 0.0;
  double zener_anisotropy = 0.0;  // A_Z = 2*C44 / (C11 - C12)
  double pugh_ductility_ratio = 0.0; // K / G (> 1.75 ductile, < 1.75 brittle)
  double v_longitudinal_m_s = 0.0;
  double v_transverse_m_s = 0.0;
  double debye_temp_k = 0.0;      // Acoustic Debye temperature Theta_D [K]
  double cv_molar_j_molk = 0.0;   // Quantum Debye molar heat capacity C_v(T) [J/(mol*K)]
  double cp_mass_j_kgk = 0.0;     // Specific heat capacity C_v(T) / M [J/(kg*K)]
};

/// Upscales ab-initio DFT cubic elastic constants `(C11, C12, C44)` into continuum
/// Voigt-Reuss-Hill moduli, Born stability, Pugh ductility, sound speeds, acoustic
/// Debye temperature, and quantum Debye phonon heat capacity `C_v(T)`.
[[nodiscard]] DftUpscaledContinuumResult upscaleDftCubicTensor(const DftCubicCrystalSpec& spec) noexcept;

}  // namespace ms
