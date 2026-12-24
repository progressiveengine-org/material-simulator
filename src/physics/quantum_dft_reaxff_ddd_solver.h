// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class QuantumV2Mode : std::uint8_t {
  KohnShamDftScf = 0,       // Real-space radial Self-Consistent Field (SCF) Kohn-Sham DFT (LDA Slater + PZ)
  ReaxFfReactiveMd = 1,     // ReaxFF continuous bond-order reactive MD (bond breaking & formation)
  DislocationDynamics3D = 2,// 3D Discrete Dislocation Dynamics (Frank-Read bowing + grain-boundary Hall-Petch!)
};

struct ReaxAtom3D {
  int id = 0;
  int element = 0;           // 0 = Carbon, 1 = Oxygen, 2 = Hydrogen / Metal
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double total_bond_order = 0.0;
};

struct DislocationNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double stress_mpa = 0.0;
  bool pinned = false;       // Frank-Read pinning endpoints
};

struct QuantumV2Config {
  QuantumV2Mode mode = QuantumV2Mode::DislocationDynamics3D;
  // Kohn-Sham DFT SCF (atomic number Z = 2 He, 6 C, 13 Al, 14 Si, 26 Fe)
  int atomic_z = 14;
  double compression_ratio = 1.0;  // V / V_0 for Birch-Murnaghan P(V) EOS [0.80..1.15]
  // ReaxFF Reactive MD
  double temperature_k = 1450.0;   // Thermal pyrolysis / oxidation temperature [K]
  // 3D Dislocation Dynamics (Frank-Read source + Hall-Petch grain diameter)
  double applied_shear_mpa = 180.0;
  double grain_size_um = 25.0;     // Grain diameter d [um] -> Hall-Petch yield sigma_y = sigma_0 + k_y / sqrt(d)
};

struct QuantumV2Summary {
  double sim_time_ps = 0.0;
  // Kohn-Sham DFT SCF
  int scf_iterations = 0;
  double total_energy_ha = 0.0;    // Total Kohn-Sham energy [Hartree]
  double homo_lumo_gap_ev = 0.0;
  double eos_pressure_gpa = 0.0;
  bool scf_converged = false;
  // ReaxFF Reactive MD
  int intact_bonds = 0;
  int broken_bonds = 0;
  int formed_bonds = 0;
  double mean_bond_order = 0.0;
  // 3D Discrete Dislocation Dynamics (DDD)
  double frank_read_crit_mpa = 0.0;  // Critical Orowan bowing stress tau_c = G*b / L
  double max_bow_nm = 0.0;
  int loops_emitted = 0;
  double hall_petch_yield_mpa = 0.0; // Derived from grain-boundary dislocation pileup!
};

[[nodiscard]] QuantumV2Mode parseQuantumV2Mode(std::string_view name) noexcept;

/// Quantum & Atomistic 2.0 First-Principles Multiscale Solver:
///   - Self-Consistent Field (SCF) Real-Space Kohn-Sham DFT (LDA exchange-correlation) + P(V) EOS
///   - ReaxFF Continuous Bond-Order Reactive Molecular Dynamics (bond rupture & cross-link formation)
///   - 3D Discrete Dislocation Dynamics (Frank-Read source bowing, loop emission & Hall-Petch pileup)
class QuantumDftReaxffDddSolver {
 public:
  explicit QuantumDftReaxffDddSolver(const QuantumV2Config& cfg = {});

  void configure(const QuantumV2Config& cfg);
  void reset();
  [[nodiscard]] QuantumV2Summary step(double dt_ps);

  [[nodiscard]] const QuantumV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& dftRadialDensity() const noexcept { return rho_r_; }
  [[nodiscard]] const std::vector<ReaxAtom3D>& reaxAtoms() const noexcept { return reax_; }
  [[nodiscard]] const std::vector<DislocationNode3D>& dislocationLine() const noexcept { return disloc_; }
  [[nodiscard]] const QuantumV2Summary& lastSummary() const noexcept { return summary_; }

 private:
  void runKohnShamScf();
  void stepReaxFf(double dt_ps);
  void stepDislocationDynamics(double dt_ps);

  QuantumV2Config cfg_;
  double time_ps_ = 0.0;
  int initial_bonds_ = 0;
  std::vector<double> rho_r_;
  std::vector<ReaxAtom3D> reax_;
  std::vector<DislocationNode3D> disloc_;
  QuantumV2Summary summary_{};
};

}  // namespace ms
