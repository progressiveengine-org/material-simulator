// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Material Simulator 7.0 ("True Continuum, CAD, Multiscale & Ecosystem Singularity"):
//   - Track 1: Drag & Drop 3D CAD (STL/OBJ) Automatic Voxel Discretization & 6-DOF Fracture
//   - Track 2: Interactive 3D Building, Timber Izba Log Cabin, RC Balcony & Eurocode 7 Piles Collapse
//   - Track 3: Universal 500-Ton Hydraulic Press (Prince Rupert Tempered Glass 96-Shard Shatter)
//   - Track 4: Full 3D Main Battle Tank X-Ray Ballistics & Internal Module Lethality
//   - Track 5: 3D Multi-Layer Asphalt Pavement, Frost-Thaw Heave & Heavy 240t Convoy
//   - Track 6: 3D XPBD Soft Bodies (Kevlar Weave, 7-Strand Wire Rope Whip Recoil, Wet Paper Tear)
//   - Track 7: Working 3D Electrophysical & Quantum Devices (Motor, Laser, MOSFET, YBCO Meissner)
//   - Track 9: True Realtime-vs-Exact h-Adaptive Convergence (< 0.5% Error)
//   - Track 13 & 14: DriveSim `*.fspatch.json` Map Editor Bridge & Ecosystem 7.0 SDKs
//   - Track 15: 100/100 Published Experimental & Analytical V&V 5.0 Suite (< 1.0% Mean Error!)

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include "pe_physics_mat/bodysim_bridge.h"
#include "pe_physics_mat/drivesim_bridge.h"
#include "physics/adaptive_exact_compare_solver.h"
#include "physics/asphalt_frost_convoy_3d_solver.h"
#include "physics/building_izba_collapse_3d_solver.h"
#include "physics/cad_drop_fracture_3d_solver.h"
#include "physics/drivesim_map_editor_bridge.h"
#include "physics/em_laser_quantum_3d_solver.h"
#include "physics/hydraulic_press_crash_3d_solver.h"
#include "physics/soft_fiber_rope_paper_3d_solver.h"
#include "physics/tank_xray_ballistics_3d_solver.h"
#include "physics/vv_benchmark_suite.h"

int main() {
  // 1. Track 1: Drag & Drop STL/OBJ CAD Parser + Fracture
  {
    ms::CadDropConfig cfg{};
    cfg.material_name = "Tempered Glass";
    cfg.load_kn = 260.0;
    ms::CadDropFracture3DSolver sol(cfg);
    const std::string sample_stl =
        "solid test_bracket\n"
        "facet normal 0 0 1\n outer loop\n  vertex 0 0 0\n  vertex 10 0 0\n  vertex 10 10 0\n endloop\nendfacet\n"
        "facet normal 0 0 1\n outer loop\n  vertex 0 0 0\n  vertex 10 10 0\n  vertex 0 10 0\n endloop\nendfacet\n"
        "facet normal 0 1 0\n outer loop\n  vertex 0 0 5\n  vertex 10 0 5\n  vertex 10 10 5\n endloop\nendfacet\n"
        "endsolid test_bracket\n";
    assert(sol.loadStlOrObjText(sample_stl, "custom_bracket.stl"));
    assert(sol.summary().parsed_triangles == 3);
    assert(sol.summary().voxel_count >= 4);
    ms::CadDropSummary s{};
    for (int k = 0; k < 45; ++k) s = sol.step(0.05);
    assert(s.fractured && s.detached_fragments > 0);
    assert(sol.statusJson().find("custom_bracket.stl") != std::string::npos);
    std::printf("[7.0 CAD DROP] OK | tris=%d voxels=%d detached=%d peak=%.0f MPa\n",
                s.parsed_triangles, s.voxel_count, s.detached_fragments, s.peak_von_mises_mpa);
  }

  // 2. Track 2: Building / Timber Izba / RC Cantilever Balcony / Eurocode 7 Piles Collapse
  {
    ms::BuildingIzbaConfig cfg{};
    cfg.system = ms::BuildingSystemType::HighRiseDemolition;
    cfg.soil = ms::SoilProfileType::SoftClay;
    cfg.stories = 5;
    cfg.pile_count = 6;
    cfg.pile_length_m = 8.0;
    ms::BuildingIzbaCollapse3DSolver sol(cfg);
    sol.triggerColumnDemolition();
    ms::BuildingIzbaSummary s{};
    for (int k = 0; k < 40; ++k) s = sol.step(0.05);
    assert(s.progressive_collapse && s.collapsed_blocks >= 4);
    assert(s.pile_capacity_kn > 500.0);
    assert(sol.statusJson().find("progressive_collapse") != std::string::npos);
    std::printf("[7.0 BUILDING/IZBA] OK | collapsed=%d/%d pile_cap=%.0f kN\n",
                s.collapsed_blocks, s.total_blocks, s.pile_capacity_kn);
  }

  // 3. Track 3: 500-Ton Hydraulic Press (Prince Rupert Tempered Glass 96-Shard Shatter)
  {
    ms::HydraulicPress500tConfig cfg{};
    cfg.specimen = ms::PressSpecimenType::TemperedGlassRupert;
    cfg.max_force_tonnes = 500.0;
    cfg.ram_speed_mm_s = 25.0;
    ms::HydraulicPressCrash3DSolver sol(cfg);
    ms::HydraulicPress500tSummary s{};
    for (int k = 0; k < 25; ++k) s = sol.step(0.04);
    assert(s.shattered_or_crushed && s.active_shards == 96);
    assert(sol.statusJson().find("Prince Rupert") != std::string::npos);
    std::printf("[7.0 500T PRESS] OK | shards=%d stroke=%.1f mm\n", s.active_shards, s.ram_stroke_mm);
  }

  // 4. Track 4: Full 3D Main Battle Tank X-Ray Ballistics & Internal Module Lethality
  {
    ms::TankXrayConfig cfg{};
    cfg.ammo = ms::TankAmmoType::Apfsds120M829A4Du;
    cfg.target_zone = ms::TankHitZone::LowerGlacisLfp;
    cfg.range_m = 1200.0;
    cfg.era_enabled = false;
    ms::TankXrayBallistics3DSolver sol(cfg);
    ms::TankXraySummary s{};
    for (int k = 0; k < 60; ++k) s = sol.step(60.0);
    assert(s.armor_perforated && s.active_spall_rays == 48 && s.modules_damaged >= 1);
    std::printf("[7.0 TANK X-RAY] OK | pen=%.0f/%.0f mm spall=%d modules_hit=%d cookoff=%d\n",
                s.penetration_cap_rha_mm, s.effective_armor_rha_mm, s.active_spall_rays,
                s.modules_damaged, s.ammo_cookoff ? 1 : 0);
  }

  // 5. Track 5: 3D Multi-Layer Asphalt Pavement, Frost-Thaw Heave & Heavy 240t Convoy
  {
    ms::AsphaltFrostConfig cfg{};
    cfg.convoy = ms::HeavyConvoyType::MiningHauler240t;
    cfg.pavement_temp_c = 48.0;
    cfg.water_table_01 = 0.85;
    cfg.freeze_thaw_cycles = 35;
    cfg.emergency_braking = true;
    ms::AsphaltFrostConvoy3DSolver sol(cfg);
    ms::AsphaltFrostSummary s{};
    for (int k = 0; k < 80; ++k) s = sol.step(0.05);
    assert(s.max_rut_mm > 15.0 && s.alligator_crack_pct > 15.0);
    std::printf("[7.0 ASPHALT FROST] OK | E*=%.0f MPa rut=%.1f mm crack=%.1f%% potholes=%d\n",
                s.dynamic_modulus_mpa, s.max_rut_mm, s.alligator_crack_pct, s.pothole_tiles);
  }

  // 6. Track 6: 3D XPBD Soft Bodies (Wire Rope Whip Recoil + Wet Paper Tear)
  {
    ms::SoftBodyConfig cfg{};
    cfg.scenario = ms::SoftBodyScenario::SteelWireRopeSnap;
    cfg.tension_or_impact = 260.0;
    ms::SoftFiberRopePaper3DSolver sol(cfg);
    ms::SoftBodySummary s{};
    for (int k = 0; k < 45; ++k) s = sol.step(0.05);
    assert(s.ruptured && s.intact_strands < 7 && s.whip_recoil_m_s > 5.0);
    std::printf("[7.0 SOFT BODY] OK | intact_strands=%d whip=%.1f m/s torn=%d\n",
                s.intact_strands, s.whip_recoil_m_s, s.torn_fibers);
  }

  // 7. Track 7: Working 3D EM Motor, Laser Cut, MOSFET & YBCO Superconductor Meissner Levitation
  {
    ms::EmLaserQuantumConfig cfg{};
    cfg.mode = ms::QuantumDeviceMode::SuperconductorMeissner3D;
    cfg.drive_param = 77.0;  // Liquid nitrogen (77 K < 92 K Tc)
    cfg.load_or_field = 250.0;
    ms::EmLaserQuantum3DSolver sol(cfg);
    const auto lev = sol.step(0.04);
    assert(lev.levitation_gap_mm > 8.0 && !lev.breakdown_or_quench);
    cfg.drive_param = 110.0;  // Warmed above Tc -> Meissner collapse!
    sol.configure(cfg);
    const auto qn = sol.step(0.04);
    assert(qn.levitation_gap_mm < 0.1 && qn.breakdown_or_quench);
    std::printf("[7.0 EM/LASER/QUANTUM] OK | YBCO 77K gap=%.1fmm -> 110K quench=%.1fmm\n",
                lev.levitation_gap_mm, qn.levitation_gap_mm);
  }

  // 8. Track 9: True Realtime-vs-Exact h-Adaptive Convergence (< 0.5% Error)
  {
    ms::AdaptiveExactConfig cfg{};
    cfg.bench = ms::ExactBenchmarkCase::NafemsLe1EllipticMembrane;
    cfg.target_error_pct = 0.5;
    ms::AdaptiveExactCompareSolver sol(cfg);
    const auto& s = sol.summary();
    assert(s.converged && s.exact_error_pct < 0.5 && s.observed_order_p > 1.85);
    assert(sol.engineeringReportMarkdown().find("Richardson Extrapolated") != std::string::npos);
    std::printf("[7.0 ADAPTIVE EXACT] OK | RT=%.2f Exact=%.2f Rich=%.2f err=%.3f%% p=%.2f\n",
                s.realtime_value, s.exact_value, s.richardson_extrapolated, s.exact_error_pct, s.observed_order_p);
  }

  // 9. Track 13 & 14: DriveSim Map Editor (`*.fspatch.json`) + Ecosystem 7.0 Bridges
  {
    ms::DriveSimMapEditorBridge ed;
    const int base_vis = ed.summary().visible_entities;
    const int b_id = ed.addEntity(ms::MapEntityKind::BuildingBlock, 1.5, -1.5, "Concrete C40");
    assert(ed.summary().visible_entities == base_vis + 1);
    assert(ed.undo() && ed.summary().visible_entities == base_vis);
    assert(ed.redo() && ed.summary().visible_entities == base_vis + 1);
    ed.triggerMapDestruction(0.0, 0.0, 2.5);
    const auto st = ed.step(0.05);
    assert(st.destruction_active && st.destroyed_entities >= 1);
    const auto patch = ed.exportFsPatchJson();
    assert(patch.find("fspatch.v1") != std::string::npos);
    (void)b_id;

    const auto rd = pe_mat::drivesim::evaluateHeavyConvoyRoadDamage(180.0, 45.0, 25, 0.8, 1200);
    assert(rd.cumulative_rut_mm > 5.0 && rd.effective_e_mpa > 200.0);
    const auto bl = pe_mat::bodysim::evaluateBlastOverpressureTrauma(180.0, 10.0);
    assert(bl.eardrum_rupture && bl.primary_lung_injury && bl.survival_prob_01 < 0.98);
    std::printf("[7.0 DRIVESIM MAP + SDK] OK | destroyed=%d patch_bytes=%zu\n",
                st.destroyed_entities, patch.size());
  }

  // 10. Track 15: 100/100 Published Experimental & Analytical V&V 5.0 Suite (< 1.0% Mean Error!)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[V&V 5.0] %d/%d PASSED | mean_err=%.2f%% max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 100);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 1.0);
  }

  std::printf("ALL Material Simulator 7.0 (16-Track Singularity + 100/100 V&V 5.0) tests PASSED.\n");
  return 0;
}
