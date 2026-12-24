// SPDX-License-Identifier: AGPL-3.0-only
// Verification tests for Mega-Sprint 1:
//   1. Implicit Nonlinear 3D Hex8 FEM (Sparse CSR + Jacobi-PCG) + Variational
//      3D Phase-Field Fracture (Miehe/Amor AT2) + ASCII/Binary STL & Wavefront OBJ voxelizer.
//   2. True 3D Multi-Material Continuum MLS-MPM (exact 3x3 Jacobi SVD + 3D Mie-Gruneisen
//      Shock EOS + 3D J2 Johnson-Cook + 3D JH-2 ceramic/glass shatter).

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"
#include "render/pe_scene_bridge.h"

namespace {

std::string buildSyntheticBinaryStlBox(double lx, double ly, double lz) {
  // 12 triangles covering [0,lx] x [0,ly] x [0,lz]
  const float x0 = 0.0f, x1 = static_cast<float>(lx);
  const float y0 = 0.0f, y1 = static_cast<float>(ly);
  const float z0 = 0.0f, z1 = static_cast<float>(lz);
  struct Tri { float v[3][3]; };
  const Tri tris[12] = {
      {{{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}}},
      {{{x0, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}},
      {{{x0, y0, z1}, {x1, y1, z1}, {x1, y0, z1}}},
      {{{x0, y0, z1}, {x0, y1, z1}, {x1, y1, z1}}},
      {{{x0, y0, z0}, {x0, y1, z0}, {x0, y1, z1}}},
      {{{x0, y0, z0}, {x0, y1, z1}, {x0, y0, z1}}},
      {{{x1, y0, z0}, {x1, y1, z1}, {x1, y1, z0}}},
      {{{x1, y0, z0}, {x1, y0, z1}, {x1, y1, z1}}},
      {{{x0, y0, z0}, {x1, y0, z1}, {x1, y0, z0}}},
      {{{x0, y0, z0}, {x0, y0, z1}, {x1, y0, z1}}},
      {{{x0, y1, z0}, {x1, y1, z0}, {x1, y1, z1}}},
      {{{x0, y1, z0}, {x1, y1, z1}, {x0, y1, z1}}},
  };
  std::string out(84 + 12 * 50, '\0');
  const char hdr[] = "MaterialSimulatorBinarySTLTest";
  std::memcpy(out.data(), hdr, sizeof(hdr) - 1);
  const std::uint32_t count = 12;
  std::memcpy(out.data() + 80, &count, 4);
  for (int i = 0; i < 12; ++i) {
    char* p = out.data() + 84 + i * 50;
    // normal stays 0,0,0; write 3 vertices
    std::memcpy(p + 12, tris[i].v, 36);
  }
  return out;
}

std::string buildSyntheticObjBox() {
  return
      "v 0.0 0.0 0.0\n"
      "v 0.20 0.0 0.0\n"
      "v 0.20 0.08 0.0\n"
      "v 0.0 0.08 0.0\n"
      "v 0.0 0.0 0.06\n"
      "v 0.20 0.0 0.06\n"
      "v 0.20 0.08 0.06\n"
      "v 0.0 0.08 0.06\n"
      "f 1 2 3 4\n"
      "f 5 8 7 6\n"
      "f 1 5 6 2\n"
      "f 2 6 7 3\n"
      "f 3 7 8 4\n"
      "f 4 8 5 1\n";
}

}  // namespace

int main() {
  // 1. Verify Sparse CSR Jacobi-PCG solver accuracy on SPD 1D Laplacian system
  {
    ms::CsrMatrix A;
    A.n = 6;
    A.row_ptr.push_back(0);
    for (int i = 0; i < A.n; ++i) {
      if (i > 0) { A.col_idx.push_back(i - 1); A.values.push_back(-1.0); }
      A.col_idx.push_back(i); A.values.push_back(2.5);
      if (i + 1 < A.n) { A.col_idx.push_back(i + 1); A.values.push_back(-1.0); }
      A.row_ptr.push_back(static_cast<int>(A.col_idx.size()));
    }
    const std::vector<double> b = {1.5, 0.5, 0.5, 0.5, 0.5, 1.5};
    std::vector<double> x(6, 0.0);
    const auto res = ms::solveCsrPcg(A, b, x, 200, 1e-10);
    assert(res.converged);
    assert(res.relative_residual < 1e-9);
    for (double xi : x) {
      assert(std::isfinite(xi) && xi > 0.5);
    }
    std::cout << "[TEST] CSR Jacobi-PCG: iters=" << res.iterations
              << " rel_res=" << res.relative_residual << "\n";
  }

  // 2. Verify Implicit 3D Hex8 FEM Cantilever Beam vs Euler-Bernoulli / Timoshenko analytical deflection
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* concrete = ms::findSeedMaterial("concrete_c30_37");
  assert(steel != nullptr && concrete != nullptr);
  {
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = ms::ImplicitFemPreset3D::CantileverBeam3D;
    cfg.domain_lx_m = 0.24;
    cfg.domain_ly_m = 0.08;
    cfg.domain_lz_m = 0.06;
    cfg.nx = 12;
    cfg.ny = 4;
    cfg.nz = 3;
    cfg.applied_load_n = 5000.0;
    cfg.enable_phase_field = true;
    cfg.load_steps = 2;
    ms::ImplicitFemPhaseField3DSolver fem(*steel, cfg);
    const auto sum = fem.solveIncremental(1.0);

    // Analytical Euler-Bernoulli + Timoshenko shear deflection: w = F*L^3/(3*E*I) + F*L/(kappa*G*A)
    const double I = cfg.domain_lz_m * std::pow(cfg.domain_ly_m, 3) / 12.0;
    const double A_cs = cfg.domain_ly_m * cfg.domain_lz_m;
    const double G = steel->youngs_modulus_pa / (2.0 * (1.0 + steel->poissons_ratio));
    const double w_ana_mm = 1000.0 * (
        (cfg.applied_load_n * std::pow(cfg.domain_lx_m, 3)) / (3.0 * steel->youngs_modulus_pa * I)
        + (cfg.applied_load_n * cfg.domain_lx_m) / ((5.0 / 6.0) * G * A_cs));

    std::cout << "[TEST] Implicit 3D Hex8 Cantilever (AISI 4340): disp=" << sum.max_displacement_mm
              << " mm (analytical=" << w_ana_mm << " mm), Mises=" << sum.max_von_mises_mpa
              << " MPa, d_max=" << sum.max_phase_field_d << ", pcg_iters=" << sum.total_pcg_iters << "\n";
    assert(sum.element_count == 144);
    assert(std::isfinite(sum.max_displacement_mm) && sum.max_displacement_mm > 0.55 * w_ana_mm
           && sum.max_displacement_mm < 1.35 * w_ana_mm);
    assert(sum.max_phase_field_d < 0.05);
  }

  // 3. Verify 3D Phase-Field Fracture (Miehe/Amor AT2) on Notched Concrete Beam & L-Bracket
  {
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = ms::ImplicitFemPreset3D::NotchedBeam3D;
    cfg.applied_load_n = 24000.0;
    cfg.enable_phase_field = true;
    ms::ImplicitFemPhaseField3DSolver fem(*concrete, cfg);
    const auto sum = fem.solveIncremental(1.0);
    std::cout << "[TEST] 3D Phase-Field SENB (Concrete C30/37): disp=" << sum.max_displacement_mm
              << " mm, Mises=" << sum.max_von_mises_mpa << " MPa, d_max=" << sum.max_phase_field_d
              << ", cracked=" << sum.cracked_elements << "/" << sum.element_count << "\n";
    assert(sum.max_phase_field_d > 0.55);
    assert(sum.cracked_elements >= 2);

    ms::ImplicitFem3DConfig lcfg;
    lcfg.preset = ms::ImplicitFemPreset3D::LBracket3D;
    lcfg.applied_load_n = 18000.0;
    ms::ImplicitFemPhaseField3DSolver lfem(*concrete, lcfg);
    const auto lsum = lfem.solveIncremental(1.0);
    std::cout << "[TEST] 3D Phase-Field L-Bracket: d_max=" << lsum.max_phase_field_d
              << ", cracked=" << lsum.cracked_elements << "/" << lsum.element_count << "\n";
    assert(lsum.element_count >= 60);
    assert(lsum.max_phase_field_d > 0.40);

    // Gear tooth preset
    ms::ImplicitFem3DConfig gcfg;
    gcfg.preset = ms::ImplicitFemPreset3D::DifferentialGearTooth3D;
    gcfg.applied_load_n = 28000.0;
    ms::ImplicitFemPhaseField3DSolver gfem(*steel, gcfg);
    const auto gsum = gfem.solveIncremental(1.0);
    std::cout << "[TEST] 3D Differential Gear Tooth: Mises=" << gsum.max_von_mises_mpa
              << " MPa, SF=" << gsum.min_safety_factor << ", elems=" << gsum.element_count << "\n";
    assert(gsum.element_count >= 50 && gsum.max_von_mises_mpa > 10.0);

    // Render packing check
    std::vector<float> buf(sum.element_count * 8, 0.0f);
    assert(fem.packElementsForRender(buf.data(), sum.element_count) == sum.element_count);
  }

  // 4. Verify Binary .STL & Wavefront .OBJ Moller-Trumbore parity voxelizer + Implicit Solve
  {
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = ms::ImplicitFemPreset3D::CustomStlObjMesh;
    cfg.applied_load_n = 12000.0;
    ms::ImplicitFemPhaseField3DSolver fem_stl(*steel, cfg);
    const std::string bin_stl = buildSyntheticBinaryStlBox(0.22, 0.08, 0.06);
    assert(fem_stl.loadCustomStlOrObj(bin_stl, 8));
    const auto s_stl = fem_stl.solveIncremental(1.0);
    std::cout << "[TEST] Binary .STL Voxelizer + Implicit FEM: elems=" << s_stl.element_count
              << ", disp=" << s_stl.max_displacement_mm << " mm, Mises=" << s_stl.max_von_mises_mpa << " MPa\n";
    assert(s_stl.element_count >= 40 && s_stl.max_displacement_mm > 0.001 && std::isfinite(s_stl.max_von_mises_mpa));

    ms::ImplicitFemPhaseField3DSolver fem_obj(*concrete, cfg);
    assert(fem_obj.loadCustomStlOrObj(buildSyntheticObjBox(), 8));
    const auto s_obj = fem_obj.solveIncremental(1.0);
    std::cout << "[TEST] Wavefront .OBJ Voxelizer + Implicit FEM: elems=" << s_obj.element_count
              << ", disp=" << s_obj.max_displacement_mm << " mm, d_max=" << s_obj.max_phase_field_d << "\n";
    assert(s_obj.element_count >= 40 && s_obj.max_displacement_mm > 0.005);
  }

  // 5. Verify exact 3x3 Jacobi SVD reconstruction & right-handed determinants
  {
    const std::array<double, 9> F = {
        1.25, -0.32,  0.14,
        0.41,  0.88, -0.27,
       -0.19,  0.52,  1.12,
    };
    const auto svd = ms::computeSvd3x3(F);
    auto det3 = [](const std::array<double, 9>& M) {
      return M[0] * (M[4] * M[8] - M[5] * M[7])
           - M[1] * (M[3] * M[8] - M[5] * M[6])
           + M[2] * (M[3] * M[7] - M[4] * M[6]);
    };
    assert(std::abs(det3(svd.U) - 1.0) < 1e-10);
    assert(std::abs(det3(svd.V) - 1.0) < 1e-10);
    double max_err = 0.0;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        double rec = 0.0;
        for (int k = 0; k < 3; ++k) rec += svd.U[i * 3 + k] * svd.sigma[k] * svd.V[j * 3 + k];
        max_err = std::max(max_err, std::abs(rec - F[i * 3 + j]));
      }
    }
    std::cout << "[TEST] 3x3 Jacobi SVD: sigma=(" << svd.sigma[0] << "," << svd.sigma[1]
              << "," << svd.sigma[2] << ") max_err=" << max_err << "\n";
    assert(max_err < 1e-10);
  }

  // 6. Verify True 3D Multi-Material Continuum MLS-MPM across Armor, Glass & Taylor Anvil presets
  {
    ms::Mpm3DConfig acfg;
    acfg.preset = ms::Mpm3DPreset::Armor3DPerforation;
    acfg.impact_velocity_m_s = 1600.0;
    acfg.obliquity_deg = 20.0;
    ms::MlsMpm3DContinuumSolver arm(acfg);
    const auto asum = arm.step(140.0e-6);
    std::cout << "[TEST] 3D MLS-MPM Armor Perforation: particles=" << asum.particle_count
              << ", P_peak=" << asum.peak_pressure_gpa << " GPa, T_peak=" << asum.peak_temperature_k
              << " K, damaged=" << asum.damaged_particles << ", spall3d=" << asum.spall_3d_fragments
              << ", spread_mm=" << asum.max_radial_spread_mm << "\n";
    assert(asum.particle_count >= 500);
    assert(std::isfinite(asum.peak_pressure_gpa) && asum.peak_pressure_gpa > 5.0);
    assert(asum.damaged_particles >= 15);
    assert(asum.peak_temperature_k > 310.0 && asum.peak_temperature_k <= 2200.0);

    ms::Mpm3DConfig gcfg;
    gcfg.preset = ms::Mpm3DPreset::Glass3DShatter;
    gcfg.impact_velocity_m_s = 900.0;
    ms::MlsMpm3DContinuumSolver gl(gcfg);
    const auto gsum = gl.step(140.0e-6);
    std::cout << "[TEST] 3D MLS-MPM JH-2 Glass Shatter: particles=" << gsum.particle_count
              << ", damaged=" << gsum.damaged_particles << ", spall3d=" << gsum.spall_3d_fragments
              << ", spread_mm=" << gsum.max_radial_spread_mm << "\n";
    assert(gsum.particle_count >= 400);
    assert(gsum.damaged_particles >= 20);

    ms::Mpm3DConfig tcfg;
    tcfg.preset = ms::Mpm3DPreset::Taylor3DCrush;
    tcfg.impact_velocity_m_s = 360.0;
    ms::MlsMpm3DContinuumSolver tay(tcfg);
    const auto tsum = tay.step(160.0e-6);
    std::cout << "[TEST] 3D MLS-MPM Taylor Crush (Al 6061-T6): eps_p=" << tsum.max_plastic_strain
              << ", T_peak=" << tsum.peak_temperature_k << " K, radial_spread=" << tsum.max_radial_spread_mm << " mm\n";
    assert(tsum.max_plastic_strain > 0.08);
    assert(tsum.peak_temperature_k > 305.0 && tsum.peak_temperature_k <= 926.0);
    assert(tsum.max_radial_spread_mm > 24.0);

    std::vector<float> pbuf(asum.particle_count * 5, 0.0f);
    assert(arm.packParticlesForRender(pbuf.data(), asum.particle_count) == asum.particle_count);

#if MS_HAS_PROGRESSIVE_ENGINE
    ms::ImplicitFemPhaseField3DSolver pe_fem(*concrete);
    (void)pe_fem.solveIncremental(1.0);
    auto fem_pe = ms::buildImplicitFem3DPEScene(pe_fem);
    assert(fem_pe.scene != nullptr && fem_pe.hex_meshes.size() == pe_fem.elements().size());
    ms::syncImplicitFem3DPEScene(fem_pe, pe_fem, 10.0);

    auto mpm_pe = ms::buildMpm3DContinuumPEScene(arm);
    assert(mpm_pe.scene != nullptr && mpm_pe.particle_cloud != nullptr);
    ms::syncMpm3DContinuumPEScene(mpm_pe, arm);
#endif
  }

  std::cout << "ALL Mega-Sprint 1 (Implicit 3D Phase-Field FEM + STL/OBJ + 3D MLS-MPM) tests PASSED.\n";
  return 0;
}
