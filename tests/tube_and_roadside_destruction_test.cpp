// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/metal_tube_shell_3d_solver.h"
#include "physics/drivesim_roadside_impact_3d_solver.h"
#include "physics/vv_benchmark_suite.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
  std::printf("=== Thin-Walled Metal Tube Shell & DriveSim Roadside Destruction Tests ===\n");

  // 1. All 7 Nonlinear Thin-Walled Metal Tube Shell Loading Modes + Real Deformable 32x24 3D Mesh
  {
    const ms::TubeLoadingMode modes[] = {
        ms::TubeLoadingMode::PureBendingBrazierKink,
        ms::TubeLoadingMode::TorsionDonnellHelicalTwist,
        ms::TubeLoadingMode::CombinedBendTwistAxial,
        ms::TubeLoadingMode::AxialCrushConcertinaDiamond,
        ms::TubeLoadingMode::TransverseDentImpact,
        ms::TubeLoadingMode::PressurizedHydroBend,
        ms::TubeLoadingMode::CompleteDuctileTearSnap,
    };
    for (const auto m : modes) {
      ms::MetalTubeConfig c{};
      c.mode = m;
      c.outer_diameter_mm = 70.0;
      c.wall_thickness_mm = 2.0;
      c.load_intensity_01 = 1.25;
      c.twist_ratio = 0.7;
      ms::MetalTubeShell3DSolver sol(c);
      const auto s = sol.step(1.40);
      const auto mesh = sol.buildDeformedShellMesh(32, 24);
      assert(mesh.positions.size() == 32u * 24u * 3u);
      assert(mesh.colors.size() == mesh.positions.size());
      assert(!mesh.indices.empty());
      assert(s.energy_absorbed_kj > 0.01);
      assert(!sol.statusJson().empty());
      if (m == ms::TubeLoadingMode::CompleteDuctileTearSnap) {
        assert(s.fractured_split);
        assert(mesh.split_s_frac > 0.1);
      }
      if (m == ms::TubeLoadingMode::TorsionDonnellHelicalTwist) {
        assert(s.max_twist_angle_deg > 90.0);
        assert(s.buckle_lobe_count >= 3);
      }
    }
    std::printf("[TUBE-1] All 7 Thin-Walled Tube Shell Modes + 32x24 Deformable Mesh + Tear Split OK\n");
  }

  // 2. All 8 DriveSim Roadside Infrastructure Presets (signs, traffic lights, lamp, shelter, boom, Armco)
  {
    const ms::DriveSimPropKind props[] = {
        ms::DriveSimPropKind::SignStvo205Yield,
        ms::DriveSimPropKind::SignStvo206StopDual,
        ms::DriveSimPropKind::TrafficLightCantilever,
        ms::DriveSimPropKind::PedestrianLightPole,
        ms::DriveSimPropKind::StreetLamp7m,
        ms::DriveSimPropKind::BusTramShelterGlass,
        ms::DriveSimPropKind::LevelCrossingBoom,
        ms::DriveSimPropKind::ArmcoGuardrailBollard,
    };
    for (const auto p : props) {
      ms::DriveSimRoadsideConfig c{};
      c.prop = p;
      c.impact_speed_kmh = 72.0;
      c.impact_offset_m = 0.22;
      ms::DriveSimRoadsideImpact3DSolver sol(c);
      ms::DriveSimRoadsideSummary s{};
      for (int k = 0; k < 45; ++k) s = sol.step(0.025);
      const auto mesh = sol.buildDeformedPoleMesh(30, 20);
      assert(s.hit_occurred);
      assert(s.bumper_dent_mm > 2.0);
      assert(s.base_kink_deg > 10.0);
      assert(s.en1317_asi > 0.01);
      assert(mesh.positions.size() == 30u * 20u * 3u);
      assert(!sol.statusJson().empty());
      if (p == ms::DriveSimPropKind::BusTramShelterGlass) {
        assert(s.shattered_glass_shards >= 12);
      }
      if (p == ms::DriveSimPropKind::TrafficLightCantilever) {
        assert(s.torsional_twist_deg > 10.0);
      }
    }
    std::printf("[TUBE-2] All 8 DriveSim Roadside Infrastructure Impact Presets OK\n");
  }

  // 3. EN 12767 Passive Breakaway vs Rigid Concrete Socket & Corroded Base
  {
    ms::DriveSimRoadsideConfig c_rig{};
    c_rig.prop = ms::DriveSimPropKind::StreetLamp7m;
    c_rig.foundation = ms::PoleFoundationKind::RigidConcreteSocket;
    c_rig.impact_speed_kmh = 85.0;
    ms::DriveSimRoadsideConfig c_brk = c_rig;
    c_brk.foundation = ms::PoleFoundationKind::En12767BreakawaySleeve;
    ms::DriveSimRoadsideImpact3DSolver s_rig(c_rig), s_brk(c_brk);
    ms::DriveSimRoadsideSummary r_rig{}, r_brk{};
    for (int k = 0; k < 45; ++k) {
      r_rig = s_rig.step(0.025);
      r_brk = s_brk.step(0.025);
    }
    assert(r_brk.base_sheared_off);
    assert(r_brk.en1317_asi < r_rig.en1317_asi);
    std::printf("[TUBE-3] EN 12767 Breakaway ASI=%.2f < Rigid ASI=%.2f OK\n",
                r_brk.en1317_asi, r_rig.en1317_asi);
  }

#if MS_HAS_PROGRESSIVE_ENGINE
  // 4. Progressive Engine Live 3D Scenes 86 & 87 (88 Total PE 3D Scenes)
  {
    ms::MetalTubeShell3DSolver ts{};
    (void)ts.step(1.2);
    auto s86 = ms::buildMetalTubeShell3DPEScene(ts);
    assert(s86.scene && s86.tube_shell_mesh && s86.actuator_mesh);
    ms::syncMetalTubeShell3DPEScene(s86, ts);

    ms::DriveSimRoadsideImpact3DSolver rs{};
    for (int k = 0; k < 35; ++k) (void)rs.step(0.025);
    auto s87 = ms::buildDriveSimRoadsideImpactPEScene(rs);
    assert(s87.scene && s87.pole_shell_mesh && s87.vehicle_group && !s87.attachment_meshes.empty());
    ms::syncDriveSimRoadsideImpactPEScene(s87, rs);
    std::printf("[TUBE-4] Progressive Engine 3D Deformable Tube Scenes (86..87 -> 88 Total) OK\n");
  }
#endif

  // 5. Full Experimental V&V 6.5 Suite (165/165 Quantitative Benchmarks, Mean Error < 0.70%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[TUBE-5] V&V 6.5 Suite: %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 165);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.70);
  }

  std::printf("=== ALL Thin-Walled Tube & DriveSim Roadside Destruction Tests PASSED! ===\n");
  return 0;
}
