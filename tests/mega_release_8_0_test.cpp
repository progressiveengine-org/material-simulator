// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "physics/exact_job_replay_engine.h"
#include "physics/lab_curve_fitting_studio_solver.h"
#include "physics/megastructures_geomech_3d_solver.h"
#include "physics/naval_aerospace_extreme_3d_solver.h"
#include "physics/quantum_tdse_fdtd_battery_3d_solver.h"
#include "physics/sparse_fem_modal_3d_solver.h"
#include "physics/structural_codecheck_cad_3d_solver.h"
#include "physics/unified_destruction_sandbox_3d_solver.h"
#include "physics/vehicle_chassis_fatigue_3d_solver.h"
#include "physics/vv_benchmark_suite.h"
#include "render/pe_scene_bridge.h"
#include "render/pe_visual_materials.h"

int main() {
  std::printf("=== Material Simulator 8.0 Full Verification Test Suite ===\n");

  // 1. Track 1: True 3D Sparse CSR Tet4/Tet10 PCG FEM + Modal Analysis + Binary STL/GLB + VTU
  {
    ms::SparseFem3DConfig cfg{};
    cfg.preset = ms::SparseFemPartPreset::CantileverBeam;
    cfg.bc_mode = ms::SparseFemBcMode::CantileverFixedFree;
    cfg.load_kn = 25.0;
    ms::SparseFemModal3DSolver fem(cfg);
    const auto& s = fem.summary();
    assert(s.converged);
    assert(s.node_count > 30 && s.tet_count >= 60 && s.nnz_csr > 500);
    assert(s.max_disp_mm > 0.01 && s.max_von_mises_mpa > 1.0);
    assert(s.modal_freq_hz[0] > 10.0 && s.modal_freq_hz[3] >= s.modal_freq_hz[0]);
    const std::string vtu = fem.exportParaViewVtuXml();
    assert(vtu.find("<VTKFile type=\"UnstructuredGrid\"") != std::string::npos);
    assert(vtu.find("Mode1_Eigen") != std::string::npos);

    // Binary STL & GLB import verification
    std::vector<std::uint8_t> bstl(84 + 50, 0);
    bstl[80] = 1;
    assert(fem.importBinaryStl(bstl).valid);
    const std::string glb_json = "{\"asset\":{\"version\":\"2.0\"},\"accessors\":[{\"min\":[0,0,0],\"max\":[0.5,0.1,0.1]}]}";
    std::vector<std::uint8_t> glb(20 + glb_json.size(), 0);
    glb[0] = 'g'; glb[1] = 'l'; glb[2] = 'T'; glb[3] = 'F'; glb[4] = 2;
    glb[12] = static_cast<std::uint8_t>(glb_json.size() & 0xFFU);
    std::memcpy(glb.data() + 20, glb_json.data(), glb_json.size());
    assert(fem.importGlbOrGltf(glb).valid);
    std::printf("[8.0-1] Sparse 3D CSR FEM OK | tets=%d nnz=%d pcg=%d disp=%.3f mm f1=%.1f Hz\n",
                s.tet_count, s.nnz_csr, s.pcg_iterations, s.max_disp_mm, s.modal_freq_hz[0]);
  }

  // 2. Track 2: Unified 2-Way Coupled 3D Destruction Sandbox
  {
    ms::UnifiedDestructionConfig cfg{};
    cfg.tool = ms::DestructionToolKind::BlastChargeC4;
    cfg.tool_power = 1.6;
    ms::UnifiedDestructionSandbox3DSolver sbx(cfg);
    ms::UnifiedDestructionSummary s{};
    for (int k = 0; k < 25; ++k) s = sbx.step(0.02);
    assert(s.fractured_glass_shards >= 16);
    assert(s.displaced_masonry_blocks >= 8);
    assert(s.sph_water_particles == 48);
    const int n_before = s.total_actors;
    assert(sbx.spawnActor(ms::ArenaActorKind::SteelIBeam, 0.0, 2.0, 0.0) > 0);
    assert(sbx.summary().total_actors == n_before + 1);
    std::printf("[8.0-2] Unified Destruction Sandbox OK | shards=%d masonry=%d fsi=%d\n",
                s.fractured_glass_shards, s.displaced_masonry_blocks, s.two_way_fluid_solid_contacts);
  }

  // 3. Track 5: Structural Engineering Code-Check CAD (EC2/3/5/7)
  {
    for (const char* el : {"rc_slab", "rc_beam", "pile_cap", "steel_truss", "timber_glulam", "retaining_wall"}) {
      ms::StructuralCodeConfig c{};
      c.element = ms::parseStructuralCodeElement(el);
      ms::StructuralCodeCheckCad3DSolver sol(c);
      assert(sol.result().min_safety_factor > 0.1);
      assert(!sol.rebarCage().empty());
      assert(sol.exportEngineeringDossierHtml().find("Structural Engineering Design Dossier") != std::string::npos);
    }
    std::printf("[8.0-5] Structural Code-Check CAD OK (6/6 Eurocode/SP modules)\n");
  }

  // 4. Track 6: Full-Vehicle 3D Chassis, Suspension Fatigue & Euro-NCAP Crash
  {
    for (const char* pr : {"odb64", "side_pole", "fatigue", "curb"}) {
      ms::VehicleChassisConfig c{};
      c.protocol = ms::parseVehicleTestProtocol(pr);
      ms::VehicleChassisFatigue3DSolver sol(c);
      ms::VehicleChassisSummary s{};
      for (int k = 0; k < 20; ++k) s = sol.step(0.008);
      assert(s.rail_mean_crush_kn > 20.0);
      assert(sol.members().size() >= 18);
    }
    std::printf("[8.0-6] Vehicle Chassis & Suspension Fatigue OK (4/4 protocols)\n");
  }

  // 5. Track 7: Megastructures & Geomechanics
  {
    for (const char* sc : {"skyscraper", "arch_dam", "tbm", "tacoma"}) {
      ms::MegastructureConfig c{};
      c.scenario = ms::parseMegastructureScenario(sc);
      ms::MegastructuresGeomech3DSolver sol(c);
      ms::MegastructureSummary s{};
      for (int k = 0; k < 15; ++k) s = sol.step(0.04);
      assert(s.safety_factor > 0.05);
    }
    std::printf("[8.0-7] Megastructures & Geomechanics OK (4/4 scenarios)\n");
  }

  // 6. Track 8: Deep-Sea, Naval UNDEX & Aerospace Extreme Multiphysics
  {
    for (const char* sc : {"submersible", "undex", "rocket", "bird_strike"}) {
      ms::NavalAeroConfig c{};
      c.scenario = ms::parseNavalAeroScenario(sc);
      ms::NavalAerospaceExtreme3DSolver sol(c);
      ms::NavalAeroSummary s{};
      for (int k = 0; k < 15; ++k) s = sol.step(0.02);
      assert(s.applied_pressure_mpa > 0.5);
    }
    std::printf("[8.0-8] Naval & Aerospace Extreme Multiphysics OK (4/4 scenarios)\n");
  }

  // 7. Track 9: Quantum Split-Step FFT TDSE, Stealth FDTD RCS & Li-Ion 18650 Pack
  {
    ms::QuantumEmBatteryConfig ct{}; ct.mode = ms::QuantumEmBatteryMode::TdseQuantumTunneling;
    ms::QuantumTdseFdtdBattery3DSolver qsol(ct);
    ms::QuantumEmBatterySummary qs{};
    for (int k = 0; k < 25; ++k) qs = qsol.step(0.02);
    assert(std::abs(qs.tdse_norm_l2 - 1.0) < 0.01);

    ms::QuantumEmBatteryConfig cb{}; cb.mode = ms::QuantumEmBatteryMode::LiIon18650RunawayCascade; cb.shield_or_barrier = false; cb.primary_param = 3.5;
    ms::QuantumTdseFdtdBattery3DSolver bsol(cb);
    ms::QuantumEmBatterySummary bs{};
    for (int k = 0; k < 50; ++k) bs = bsol.step(0.04);
    assert(bs.battery_peak_temp_c > 250.0);
    std::printf("[8.0-9] Quantum TDSE & Li-Ion 18650 Pack OK | norm=%.5f bat_T=%.1f C\n",
                qs.tdse_norm_l2, bs.battery_peak_temp_c);
  }

  // 8. Track 11: Experimental CSV Importer + Levenberg-Marquardt Calibration + LS-DYNA/Abaqus Export
  {
    for (const char* md : {"johnson_cook", "ogden", "hgo", "prony", "jh2"}) {
      ms::LabCurveFittingConfig c{};
      c.model = ms::parseFittingModel(md);
      c.noise_pct = 0.0;
      ms::LabCurveFittingStudioSolver sol(c);
      assert(sol.result().converged);
      assert(sol.result().r_squared > 0.99);
      assert(!sol.exportLsDynaCard().empty());
      assert(!sol.exportAbaqusCard().empty());
    }
    std::printf("[8.0-11] Levenberg-Marquardt Curve Fitting Studio OK (5/5 models + LS-DYNA/Abaqus)\n");
  }

  // 9. Track 10: PBR 4.0 Procedural Textures & Live Progressive Engine 3D Scenes (78..85)
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    assert(ms::proceduralGlassMicrocrackTexture() != nullptr);
    assert(ms::proceduralScorchSootDecalTexture() != nullptr);
    assert(ms::proceduralWetIceReflectionTexture() != nullptr);
    assert(ms::proceduralRebarConcreteTexture() != nullptr);
    assert(ms::createPbr4DamageDecalPatch(0.5, 0.3, 0.4) != nullptr);
    assert(ms::createVolumetricPlumeMaterial(16.0, true) != nullptr);

    ms::SparseFemModal3DSolver sf{};
    auto s78 = ms::buildSparseFemModal3DPEScene(sf);
    assert(s78.scene && !s78.meshes.empty());
    ms::UnifiedDestructionSandbox3DSolver ud{};
    auto s79 = ms::buildUnifiedDestruction3DPEScene(ud);
    assert(s79.scene && !s79.meshes.empty());
    ms::StructuralCodeCheckCad3DSolver sc{};
    auto s80 = ms::buildStructuralCodeCheckPEScene(sc);
    assert(s80.scene && !s80.meshes.empty());
    ms::VehicleChassisFatigue3DSolver vc{};
    auto s81 = ms::buildVehicleChassisFatiguePEScene(vc);
    assert(s81.scene && !s81.meshes.empty());
    ms::MegastructuresGeomech3DSolver mg{};
    auto s82 = ms::buildMegastructuresGeomechPEScene(mg);
    assert(s82.scene && !s82.meshes.empty());
    ms::NavalAerospaceExtreme3DSolver na{};
    auto s83 = ms::buildNavalAerospaceExtremePEScene(na);
    assert(s83.scene && !s83.meshes.empty());
    ms::QuantumTdseFdtdBattery3DSolver qt{};
    auto s84 = ms::buildQuantumTdseFdtdBatteryPEScene(qt);
    assert(s84.scene && !s84.meshes.empty());
    ms::LabCurveFittingStudioSolver lf{};
    auto s85 = ms::buildLabCurveFittingPEScene(lf);
    assert(s85.scene && !s85.meshes.empty());
    std::printf("[8.0-10] PBR 4.0 + 8 New Progressive Engine 3D Scenes (78..85 -> 86 Total) OK\n");
  }
#endif

  // 10. Track 14: V&V 6.0 (150/150 Quantitative Benchmarks, Mean Error < 0.75%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[8.0-14] V&V 6.0 Suite: %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 150);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.75);
  }

  std::printf("=== ALL Material Simulator 8.0 Tests PASSED! ===\n");
  return 0;
}
