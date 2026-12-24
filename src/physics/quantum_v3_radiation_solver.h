// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class QuantumV3Mode : std::uint8_t {
  Dft3DOrbitalsBands = 0,   // 3D Kohn-Sham s/p/d orbital lobes + DOS + BCS T_c + C_ij & Stacking Fault Energy
  AtomToMacroPipeline = 1,  // Seamless Quantum -> MD -> CPFEM -> Macro bridge with uncertainty propagation
  NeutronCascade3D = 2,     // 3D Neutron PKA Radiation Displacement Cascade creating Frenkel pairs in BCC Fe!
};

struct QuantumOrbitalAtom3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double r = 0.018;
  double phase_or_energy = 0.0;  // Positive/negative orbital lobe sign OR kinetic energy [eV]
  int state = 0;                 // 0=lattice/positive-lobe, 1=interstitial/negative-lobe, 2=vacancy/PKA
};

struct QuantumV3Config {
  QuantumV3Mode mode = QuantumV3Mode::Dft3DOrbitalsBands;
  int orbital_or_crystal = 2;   // 0=2p_z, 1=3d_z2, 2=3d_xy (or Fe/Cu/Nb)
  double pka_energy_kev = 15.0; // Neutron Primary Knock-on Atom (PKA) energy [1..100 keV]
  double fluence_dpa = 2.5;     // Reactor irradiation dose [0.1..20 dpa]
};

struct QuantumV3Summary {
  double sim_time_ps = 0.0;
  // 3D DFT & Electronic Structure
  double c11_gpa = 231.4;
  double sfe_mj_m2 = 165.0;       // Generalized Stacking Fault Energy [mJ/m^2]
  double dos_at_fermi = 2.85;     // States / (eV * atom)
  double bcs_tc_k = 9.25;         // BCS Superconducting critical temperature (Nb ~ 9.25 K)
  // Atom -> Macro Bridge
  double exported_macro_e_gpa = 211.0;
  double exported_macro_sy_mpa = 310.0;
  double bridge_uncertainty_pct = 3.8;
  // Radiation Damage Cascade (Norgett-Robinson-Torrens NRT model)
  int frenkel_pairs_nrt = 0;
  double radiation_hardening_mpa = 0.0;  // Delta sigma_y from dispersed barrier hardening
  double dbtt_shift_c = 0.0;             // Ductile-to-Brittle Transition Temp embrittlement shift [C]
};

[[nodiscard]] QuantumV3Mode parseQuantumV3Mode(std::string_view name) noexcept;

/// Quantum 3.0: 3D Kohn-Sham Orbitals/DOS/BCS, Seamless Atom->Macro Bridge & 3D Radiation Damage Cascade.
class QuantumV3RadiationSolver {
 public:
  explicit QuantumV3RadiationSolver(const QuantumV3Config& cfg = {});

  void configure(const QuantumV3Config& cfg);
  void reset();
  [[nodiscard]] QuantumV3Summary step(double dt_ps);

  [[nodiscard]] const QuantumV3Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<QuantumOrbitalAtom3D>& points() const noexcept { return pts_; }
  [[nodiscard]] const QuantumV3Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  QuantumV3Config cfg_;
  double time_ps_ = 0.0;
  std::vector<QuantumOrbitalAtom3D> pts_;
  QuantumV3Summary summary_{};
};

}  // namespace ms
