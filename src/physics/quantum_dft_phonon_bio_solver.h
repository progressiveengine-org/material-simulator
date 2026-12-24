// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class QuantumBioV4Mode : std::uint8_t {
  PlaneWaveDftPhonon = 0, // 3D Plane-Wave DFT band structure + Phonon Dispersion + Debye Cv(T) -> MaterialSpec export!
  DislocationMd10k = 1,   // Atomistic Dislocation & Grain Boundary MD -> C_ij, SFE & gamma_s export!
  HgoBioSoftTissue = 2,   // Anisotropic Holzapfel-Gasser-Ogden (HGO) collagen fiber soft tissue (Aorta/Skin/Tendon)!
  NonNewtonianCapillary = 3, // Carreau-Yasuda blood / Bingham concrete / Dilatant cornstarch + Capillary droplet phase-change!
};

struct QuantumBioNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.02, sy = 0.02, sz = 0.02;
  double val = 0.0;
  int kind = 0;  // 0=lattice/fiber/fluid, 1=dislocation/band-peak/droplet, 2=grain-boundary/ice/bubble
};

struct QuantumBioV4Config {
  QuantumBioV4Mode mode = QuantumBioV4Mode::PlaneWaveDftPhonon;
  int crystal_or_fluid = 0;  // DFT: 0=Fe,1=Cu,2=Al,3=Si | Bio: 0=Aorta,1=Skin,2=Tendon | Fluid: 0=Blood,1=Concrete,2=Cornstarch
  double temp_or_stretch = 300.0; // T [K] OR stretch lambda*100 [100..180] OR shear rate [1/s]
};

struct QuantumBioV4Summary {
  double sim_time = 0.0;
  // Quantum DFT + Phonon + MD Bridge
  double c11_gpa = 231.4, c12_gpa = 134.7, c44_gpa = 116.4;
  double vrh_young_gpa = 211.0;
  double debye_temp_k = 470.0;
  double debye_cv_j_molk = 23.8;
  double max_phonon_thz = 9.8;
  double sfe_mj_m2 = 210.0;
  double surface_energy_j_m2 = 2.45;
  int md_atom_count = 10240;
  // HGO Biological Soft Tissue
  double hgo_stress_kpa = 0.0;
  double fiber_anisotropy_ratio = 1.0;
  // Non-Newtonian Rheology & Capillary Droplet
  double apparent_visc_pa_s = 0.0;
  double capillary_contact_deg = 65.0;
  double weber_number = 0.0;
};

[[nodiscard]] QuantumBioV4Mode parseQuantumBioV4Mode(std::string_view name) noexcept;

/// Quantum Plane-Wave DFT + Phonon Dispersion + 10k-Atom Dislocation MD (with 1-Click MaterialSpec Export),
/// Anisotropic HGO Soft Tissue, Non-Newtonian Rheology (Carreau-Yasuda / Bingham / Dilatant) & Capillary Phase-Change.
class QuantumDftPhononBioSolver {
 public:
  explicit QuantumDftPhononBioSolver(const QuantumBioV4Config& cfg = {});

  void configure(const QuantumBioV4Config& cfg);
  [[nodiscard]] QuantumBioV4Summary step(double dt);
  [[nodiscard]] MaterialSpec exportAbInitioMaterialSpec() const;

  [[nodiscard]] const QuantumBioV4Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<QuantumBioNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const QuantumBioV4Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  QuantumBioV4Config cfg_;
  double time_ = 0.0;
  std::vector<QuantumBioNode3D> nodes_;
  QuantumBioV4Summary summary_{};
};

}  // namespace ms
