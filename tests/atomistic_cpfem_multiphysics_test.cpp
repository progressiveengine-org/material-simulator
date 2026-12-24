// SPDX-License-Identifier: AGPL-3.0-only
// Verification tests for Mega-Sprint 3:
//   5. 3D Molecular Dynamics (Finnis-Sinclair EAM Fe/Al/Cu + Tersoff 3-body covalent 3C-SiC,
//      O(N) 3D spatial cell-list, Nose-Hoover NVT thermostat, virial stress) +
//      3D Spectral FFT-CPFEM Polycrystal Homogenization + Automated Upscaling to MaterialSpec -> 3D FEM.
//   6. Unified 4-Way Coupled Multiphysics Kernel (EM Joule <-> Thermal <-> Mechanical <-> Damage)
//      + A-Posteriori Real-Time vs High-Precision Richardson Error Estimator.

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"
#include "render/pe_scene_bridge.h"

int main() {
  // 1. Verify Finnis-Sinclair EAM BCC Iron 3D MD with cell-list & Nose-Hoover NVT thermostat
  {
    ms::AtomisticMd3DConfig cfg;
    cfg.potential = ms::AtomisticPotentialKind::EamFinnisSinclairFe;
    cfg.nx = 3;
    cfg.ny = 3;
    cfg.nz = 3;
    cfg.target_temp_k = 300.0;
    ms::AtomisticMd3DSolver md_fe(cfg);
    const auto sum = md_fe.runVirtualTensileCalibration(12, 0.14);
    std::cout << "[TEST] 3D Finnis-Sinclair EAM Fe MD: atoms=" << sum.atom_count
              << ", T=" << sum.temperature_k << " K, PE=" << sum.potential_energy_ev_atom
              << " eV/at, E_md=" << sum.measured_youngs_gpa
              << " GPa, sigma_peak=" << sum.peak_cohesive_stress_gpa
              << " GPa, Gc=" << sum.fracture_energy_gc_j_m2 << " J/m^2\n";
    assert(sum.atom_count == 54);
    assert(std::isfinite(sum.temperature_k) && sum.temperature_k > 40.0 && sum.temperature_k < 1500.0);
    assert(sum.potential_energy_ev_atom < -1.0);
    assert(sum.peak_cohesive_stress_gpa > 1.0);
    assert(sum.fracture_energy_gc_j_m2 > 0.1);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto ape = ms::buildAtomisticMd3DPEScene(md_fe);
    assert(ape.scene != nullptr && ape.atom_cloud != nullptr);
    ms::syncAtomisticMd3DPEScene(ape, md_fe);
#endif
  }

  // 2. Verify Tersoff 3-Body Angular Covalent Bond-Order Potential for 3C-SiC
  {
    ms::AtomisticMd3DConfig cfg;
    cfg.potential = ms::AtomisticPotentialKind::TersoffCovalentSiC;
    cfg.nx = 2;
    cfg.ny = 2;
    cfg.nz = 2;
    cfg.target_temp_k = 300.0;
    ms::AtomisticMd3DSolver md_sic(cfg);
    const auto sum = md_sic.runVirtualTensileCalibration(10, 0.12);
    std::cout << "[TEST] 3D Tersoff Covalent 3C-SiC MD: atoms=" << sum.atom_count
              << ", T=" << sum.temperature_k << " K, PE=" << sum.potential_energy_ev_atom
              << " eV/at, sigma_peak=" << sum.peak_cohesive_stress_gpa << " GPa\n";
    assert(sum.atom_count == 64);
    assert(std::isfinite(sum.potential_energy_ev_atom) && sum.potential_energy_ev_atom < -1.0);
    assert(sum.peak_cohesive_stress_gpa > 1.0);

    std::vector<float> abuf(sum.atom_count * 5, 0.0f);
    assert(md_sic.packAtomsForRender(abuf.data(), sum.atom_count) == sum.atom_count);
  }

  // 3. Verify 3D Spectral FFT-CPFEM Polycrystal Homogenization (Moulinec-Suquet + 3D Cooley-Tukey FFT)
  {
    ms::FftCpfem3DConfig cfg;
    cfg.grid_n = 8;
    cfg.grain_count = 12;
    cfg.applied_strain_xx = 0.04;
    ms::FftCpfemPolycrystal3DSolver cpfem(cfg);
    const auto sum = cpfem.solveHomogenization();
    std::cout << "[TEST] 3D Spectral FFT-CPFEM Polycrystal (8x8x8, 12 grains): E_hom="
              << sum.homogenized_youngs_gpa << " GPa, yield=" << sum.homogenized_yield_mpa
              << " MPa, peak_local=" << sum.peak_local_mises_mpa
              << " MPa, hetero=" << sum.stress_heterogeneity_ratio
              << "x, Taylor_M=" << sum.effective_taylor_factor
              << ", fft_res=" << sum.fft_equilibrium_residual << "\n";
    assert(sum.homogenized_youngs_gpa > 150.0 && sum.homogenized_youngs_gpa < 260.0);
    assert(sum.homogenized_yield_mpa > 150.0);
    assert(sum.stress_heterogeneity_ratio > 1.01);
    assert(sum.effective_taylor_factor > 1.8 && sum.effective_taylor_factor < 4.5);

    std::vector<float> vbuf(512 * 5, 0.0f);
    assert(cpfem.packVoxelsForRender(vbuf.data(), 512) == 512);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto cpe = ms::buildFftCpfem3DPEScene(cpfem);
    assert(cpe.scene != nullptr && !cpe.voxel_meshes.empty());
#endif
  }

  // 4. Verify End-to-End Automated Multiscale Upscaling: Atoms (EAM) + 3D FFT-CPFEM -> MaterialSpec -> 3D Implicit FEM!
  {
    const auto up = ms::runFullMultiscaleUpscaling(ms::AtomisticPotentialKind::EamFinnisSinclairAl, 300.0);
    std::cout << "[TEST] Multiscale Upscaling (Al): E=" << up.spec.youngs_modulus_pa * 1e-9
              << " GPa, sy=" << up.spec.yield_strength_pa * 1e-6
              << " MPa, Gc=" << up.spec.fracture_energy_j_m2
              << " J/m^2, conf=" << up.upscaling_confidence_pct << "%\n";
    assert(up.spec.validateInvariants());
    assert(up.spec.youngs_modulus_pa > 50.0e9 && up.spec.youngs_modulus_pa < 95.0e9);
    assert(up.spec.yield_strength_pa > 150.0e6);
    assert(up.upscaling_confidence_pct > 75.0);

    // Feed atomistically upscaled MaterialSpec directly into Macro 3D Implicit Hex8 Phase-Field FEM!
    ms::ImplicitFem3DConfig fcfg;
    fcfg.preset = ms::ImplicitFemPreset3D::CantileverBeam3D;
    fcfg.nx = 8;
    fcfg.ny = 3;
    fcfg.nz = 2;
    fcfg.applied_load_n = 4000.0;
    fcfg.load_steps = 2;
    ms::ImplicitFemPhaseField3DSolver macro_fem(up.spec, fcfg);
    const auto fsum = macro_fem.solveIncremental(1.0);
    std::cout << "[TEST] End-to-End Atoms->CPFEM->3D Macro FEM (Al): disp=" << fsum.max_displacement_mm
              << " mm, Mises=" << fsum.max_von_mises_mpa << " MPa\n";
    assert(fsum.max_displacement_mm > 0.005 && std::isfinite(fsum.max_von_mises_mpa));
  }

  // 5. Verify Unified 4-Way Coupled Multiphysics Kernel + A-Posteriori Real-Time <-> High-Precision Error Estimator
  {
    const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
    assert(steel != nullptr);
    ms::UnifiedMultiphysicsConfig mcfg;
    mcfg.em_power_w = 2400.0;
    mcfg.mechanical_load_mpa = 380.0;
    mcfg.total_time_s = 0.45;
    const auto rep = ms::evaluateMultiphysicsErrorBounds(*steel, mcfg);
    std::cout << "[TEST] Unified 4-Way Multiphysics RT<->HP Error Bounds: "
              << "T_rt=" << rep.realtime_state.peak_temp_k
              << " K, T_hp=" << rep.precision_state.peak_temp_k
              << " K, T_rich=" << rep.richardson_extrapolated_temp_k
              << " K, err_T=" << rep.temp_rel_error_pct
              << "%, err_sig=" << rep.stress_rel_error_pct
              << "%, max_dmg=" << rep.precision_state.max_damage
              << ", tier=" << rep.confidence_tier << "\n";
    assert(rep.realtime_state.peak_temp_k > 315.0);
    assert(rep.precision_state.peak_temp_k > 315.0);
    assert(std::isfinite(rep.richardson_extrapolated_temp_k));
    assert(rep.temp_rel_error_pct < 25.0);
    assert(rep.stress_rel_error_pct < 25.0);
    assert(rep.precision_state.total_em_energy_j > 50.0);
  }

  std::cout << "ALL Mega-Sprint 3 (EAM/Tersoff 3D MD + 3D FFT-CPFEM + Unified 4-Way Multiphysics Error Bounds) tests PASSED.\n";
  return 0;
}
