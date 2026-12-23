// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/multiscale_cpfem_md_dft_solver.h"

namespace {

void testCpfemFccPolycrystal() {
  ms::CpfemPolycrystalSpec spec;
  spec.num_grains = 24;
  spec.crss_init_pa = 45.0e6;
  spec.crss_sat_pa = 140.0e6;
  spec.h0_hardening_pa = 280.0e6;
  spec.target_strain = 0.05;

  const auto res = ms::evaluateCpfemPolycrystal(spec);
  // Classic FCC Taylor factor is ~3.06; polycrystal hardens significantly over 5% strain
  assert(res.taylor_factor_m > 2.75 && res.taylor_factor_m < 3.35);
  assert(res.final_flow_stress_pa > res.yield_stress_pa * 1.25);
  assert(res.mean_accumulated_slip > 0.10);

  std::printf("[PASS] CPFEM 24-Grain FCC Polycrystal (Taylor M=%.3f, yield=%.1f MPa -> 5%% flow=%.1f MPa)\n",
              res.taylor_factor_m, res.yield_stress_pa * 1e-6, res.final_flow_stress_pa * 1e-6);
}

void testMolecularDynamicsNveAndNanocrack() {
  // 1. Symplectic Velocity-Verlet NVE energy conservation over 300 steps
  ms::MolecularDynamicsLatticeSolver nve(6, 5, false);
  const auto r_nve = nve.runNveRelaxation(300, 0.004, 0.02);
  const double drift = std::abs(r_nve.total_energy - r_nve.initial_total_energy) /
                       std::max(1e-6, std::abs(r_nve.initial_total_energy));
  assert(drift < 1e-3);

  // 2. Atomic bond cleavage & nanocrack fracture of notched crystal under tension
  ms::MolecularDynamicsLatticeSolver frac(8, 6, true);
  const auto r_frac = frac.stretchToFracture(0.26, 26, 35);
  assert(r_frac.nanocrack_nucleated);
  assert(r_frac.broken_bonds >= 5);

  std::printf("[PASS] MD Velocity-Verlet Atomic Crystal (NVE drift=%.2e, tensile broken_bonds=%zu, nanocrack=%d)\n",
              drift, r_frac.broken_bonds, r_frac.nanocrack_nucleated ? 1 : 0);
}

void testDftVrhAndQuantumDebyeBridge() {
  // Ab-initio DFT cubic stiffness tensor for Copper (C11=168.4, C12=121.4, C44=75.4 GPa)
  ms::DftCubicCrystalSpec cu_300k{168.4, 121.4, 75.4, 8960.0, 0.063546, 300.0};
  const auto r300 = ms::upscaleDftCubicTensor(cu_300k);
  assert(r300.born_stable);
  assert(r300.bulk_modulus_vrh_gpa > 135.0 && r300.bulk_modulus_vrh_gpa < 140.0);
  assert(r300.youngs_modulus_vrh_gpa > 122.0 && r300.youngs_modulus_vrh_gpa < 132.0);
  assert(r300.pugh_ductility_ratio > 2.5);  // Ductile FCC metal
  assert(r300.debye_temp_k > 320.0 && r300.debye_temp_k < 365.0);  // Experimental Cu ~ 343 K
  assert(r300.cp_mass_j_kgk > 350.0 && r300.cp_mass_j_kgk < 400.0);

  // Quantum cryogenic Debye T^3 drop at 30 K
  ms::DftCubicCrystalSpec cu_30k = cu_300k;
  cu_30k.temperature_k = 30.0;
  const auto r30 = ms::upscaleDftCubicTensor(cu_30k);
  assert(r30.cv_molar_j_molk < 0.15 * r300.cv_molar_j_molk);

  // Unstable hypothetical crystal violates Born criteria
  ms::DftCubicCrystalSpec unstable{100.0, 120.0, 50.0, 5000.0, 0.05, 300.0};
  assert(!ms::upscaleDftCubicTensor(unstable).born_stable);

  std::printf("[PASS] DFT->VRH->Debye Quantum Bridge (Cu E=%.1f GPa, K/G=%.2f, Theta_D=%.1f K, Cv300=%.1f vs Cv30=%.2f J/molK)\n",
              r300.youngs_modulus_vrh_gpa, r300.pugh_ductility_ratio,
              r300.debye_temp_k, r300.cv_molar_j_molk, r30.cv_molar_j_molk);
}

}  // namespace

int main() {
  testCpfemFccPolycrystal();
  testMolecularDynamicsNveAndNanocrack();
  testDftVrhAndQuantumDebyeBridge();
  return 0;
}
