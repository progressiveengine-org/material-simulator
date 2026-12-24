// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

enum class AtomisticPotentialKind : std::uint8_t {
  EamFinnisSinclairFe = 0,  // BCC Iron (Finnis-Sinclair 1984 many-body EAM metal potential)
  EamFinnisSinclairAl = 1,  // FCC Aluminum (EAM ductile metal potential)
  EamFinnisSinclairCu = 2,  // FCC Copper (EAM ductile metal potential)
  TersoffCovalentSiC = 3,   // 3C-SiC Silicon Carbide (Tersoff 3-body bond-order tetrahedral covalent potential)
};

struct Atom3D {
  double x = 0.0, y = 0.0, z = 0.0;      // Position [Angstrom]
  double vx = 0.0, vy = 0.0, vz = 0.0;   // Velocity [Angstrom / ps]
  double fx = 0.0, fy = 0.0, fz = 0.0;   // Force [eV / Angstrom]
  double pe_ev = 0.0;                    // Per-atom potential energy [eV]
  double rho_eam = 0.0;                  // Local host electron density (EAM) or coordination (Tersoff)
  int species = 0;                       // 0 = primary (Fe/Al/Cu/Si), 1 = secondary (C in SiC)
};

struct AtomisticMd3DConfig {
  AtomisticPotentialKind potential = AtomisticPotentialKind::EamFinnisSinclairFe;
  int nx = 4;                            // Unit cells along X (tensile pull axis)
  int ny = 3;                            // Unit cells along Y
  int nz = 3;                            // Unit cells along Z
  double target_temp_k = 300.0;          // Nose-Hoover NVT thermostat setpoint [K]
  double engineering_strain_rate = 0.0;  // Strain increment per ps when stretching
  bool pre_notched = false;              // Optional surface nano-notch for Mode-I cleavage study
  double dt_ps = 0.002;                  // Velocity-Verlet timestep [ps] (2 fs)
};

struct AtomisticMd3DSummary {
  std::size_t atom_count = 0;
  double time_ps = 0.0;
  double temperature_k = 300.0;
  double potential_energy_ev_atom = 0.0;
  double kinetic_energy_ev_atom = 0.0;
  double virial_stress_xx_gpa = 0.0;
  double applied_strain_xx = 0.0;
  double measured_youngs_gpa = 0.0;
  double peak_cohesive_stress_gpa = 0.0;
  double fracture_energy_gc_j_m2 = 0.0;
  double nose_hoover_zeta = 0.0;
  bool cleaved = false;
};

/// True 3D Molecular Dynamics Solver with:
///   - Finnis-Sinclair EAM many-body metallic potential (Fe / Al / Cu)
///   - Tersoff 3-body angular covalent bond-order potential (3C-SiC)
///   - O(N) 3D Spatial Cell-List neighbor acceleration
///   - Nose-Hoover canonical NVT thermostat & full Virial stress tensor.
class AtomisticMd3DSolver {
 public:
  explicit AtomisticMd3DSolver(const AtomisticMd3DConfig& cfg = {});

  void configure(const AtomisticMd3DConfig& cfg);
  void reset();

  /// Advances `n_steps` Velocity-Verlet + Nose-Hoover integration steps (with optional axial strain increment).
  AtomisticMd3DSummary step(int n_steps = 25, double strain_increment = 0.0);

  /// Runs a complete automated virtual tensile test (elastic modulus + cohesive strength + fracture energy).
  AtomisticMd3DSummary runVirtualTensileCalibration(int strain_stages = 16, double max_strain = 0.16);

  /// Packs 3D atom positions (in nm), per-atom stress/energy scalar, and species (5 floats/atom).
  [[nodiscard]] std::size_t packAtomsForRender(float* out_buf, std::size_t max_atoms) const noexcept;

  [[nodiscard]] const AtomisticMd3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<Atom3D>& atoms() const noexcept { return atoms_; }
  [[nodiscard]] double boxLxA() const noexcept { return lx_; }
  [[nodiscard]] double boxLyA() const noexcept { return ly_; }
  [[nodiscard]] double boxLzA() const noexcept { return lz_; }
  [[nodiscard]] const AtomisticMd3DSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  void computeForcesAndVirial();
  void computeEamForces(const std::vector<std::vector<int>>& neighbors);
  void computeTersoffForces(const std::vector<std::vector<int>>& neighbors);
  [[nodiscard]] std::vector<std::vector<int>> buildCellListNeighbors(double cutoff_a) const;
  [[nodiscard]] AtomisticMd3DSummary summarize() const noexcept;

  AtomisticMd3DConfig cfg_;
  double a0_ = 2.8665;        // Lattice constant [Angstrom]
  double mass_amu_ = 55.845;  // Atomic mass [amu]
  double lx_ = 12.0, ly_ = 9.0, lz_ = 9.0;
  double lx0_ = 12.0;
  double time_ps_ = 0.0;
  double zeta_nh_ = 0.0;      // Nose-Hoover thermostat friction variable [1/ps]
  double stress_xx_gpa_ = 0.0;
  double peak_stress_gpa_ = 0.0;
  double elastic_e_gpa_ = 0.0;
  double work_fracture_j_m2_ = 0.0;
  double prev_strain_ = 0.0;
  double prev_stress_gpa_ = 0.0;
  std::vector<Atom3D> atoms_;
  AtomisticMd3DSummary last_summary_{};
};

/// 3D Spectral FFT-CPFEM Polycrystal RVE (Moulinec-Suquet Lippmann-Schwinger Green's Operator
/// using pure C++26 3D radix-2 Cooley-Tukey FFT + 12-slip crystal plasticity per Voronoi grain).
struct FftCpfem3DConfig {
  int grid_n = 8;                     // Power-of-2 3D spectral RVE (8x8x8 = 512 voxels)
  int grain_count = 12;               // Number of randomly oriented 3D Voronoi crystal grains
  double c11_gpa = 231.4;             // Single-crystal cubic elastic constants [GPa]
  double c12_gpa = 134.7;
  double c44_gpa = 116.4;
  double crss_tau0_mpa = 115.0;       // Initial critical resolved shear stress [MPa]
  double hardening_h0_mpa = 280.0;    // Voce slip hardening modulus [MPa]
  double applied_strain_xx = 0.04;    // Macroscopic uniaxial tensile strain
  std::uint32_t seed = 42u;
};

struct FftCpfem3DSummary {
  int grid_n = 8;
  int grain_count = 12;
  double homogenized_youngs_gpa = 0.0;
  double homogenized_poissons = 0.30;
  double homogenized_yield_mpa = 0.0;
  double peak_local_mises_mpa = 0.0;
  double stress_heterogeneity_ratio = 1.0;  // peak_local / macro_avg Mises (grain-boundary stress concentration!)
  double effective_taylor_factor = 3.06;
  int fft_iterations = 0;
  double fft_equilibrium_residual = 0.0;
};

class FftCpfemPolycrystal3DSolver {
 public:
  explicit FftCpfemPolycrystal3DSolver(const FftCpfem3DConfig& cfg = {});

  FftCpfem3DSummary solveHomogenization();

  /// Packs 3D grain voxel coordinates + local Mises MPa + grain ID (5 floats/voxel).
  [[nodiscard]] std::size_t packVoxelsForRender(float* out_buf, std::size_t max_voxels) const noexcept;

  [[nodiscard]] const FftCpfem3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<int>& grainIds() const noexcept { return grain_id_; }
  [[nodiscard]] const std::vector<double>& voxelMisesMpa() const noexcept { return voxel_mises_mpa_; }
  [[nodiscard]] const FftCpfem3DSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  void generateVoronoiGrains();

  FftCpfem3DConfig cfg_;
  std::vector<int> grain_id_;
  std::vector<std::array<double, 9>> grain_rot_;   // SO(3) orientation matrix per grain
  std::vector<double> voxel_mises_mpa_;
  std::vector<double> voxel_slip_;
  FftCpfem3DSummary last_summary_{};
};

/// Automated Multiscale Upscaling Bridge: combines 3D Atomistic MD (EAM/Tersoff) +
/// 3D Spectral FFT-CPFEM polycrystal homogenization into a verified continuum `MaterialSpec`
/// ready for direct injection into FEM / MPM / Architecture / Ballistics solvers!
struct UpscaledMaterialResult {
  MaterialSpec spec{};
  AtomisticMd3DSummary md_summary{};
  FftCpfem3DSummary cpfem_summary{};
  double upscaling_confidence_pct = 0.0;
};

[[nodiscard]] UpscaledMaterialResult runFullMultiscaleUpscaling(
    AtomisticPotentialKind potential,
    double target_temp_k = 300.0);

[[nodiscard]] AtomisticPotentialKind parseAtomisticPotential(std::string_view id) noexcept;

}  // namespace ms
